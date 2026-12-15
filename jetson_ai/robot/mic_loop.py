#!/usr/bin/env python3
"""
Robot nghe bằng MIC THẬT (ReSpeaker Mic Array 2.0) khi BẤM NÚT, trả lời ra loa — dịch vụ robot-mic, chạy khi bật máy.

  bấm nút -> "bíp" -> mic nghe tới khi khách im (hoặc thả nút / bấm lần nữa) -> /stt -> /converse (LLM, đọc từng câu) -> loa
  Bấm lúc robot đang nói -> robot im ngay và nghe câu mới.

Nút ở đâu cũng được, tất cả gọi vào cùng một chỗ (dịch vụ này, 127.0.0.1:8003):
  - trang web https://<IP>:8443  -> nút "Mic robot" (bấm = nghe tới khi im; giữ = nói, thả ra là gửi)
  - phím Enter khi chạy tay `aimic` trong terminal
  - nút cứng / ROS / script:  curl -X POST localhost:8003/toggle     (/listen, /stop, GET /state)
Chế độ ROS (mic.yaml handoff_url): câu nghe được KHÔNG gọi /converse mà chuyển cho node ROS ivastbot_voice
  (ROSCUBE session_node lọc câu, dẫn đường...). Node đó gửi tiếng lại qua POST /play?turn=N (WAV) để phát ra loa này.
  Node ROS không chạy -> tự quay về /converse như cũ.
Lệnh tay (dừng dịch vụ trước: sudo systemctl stop robot-mic):
  aimic                 như dịch vụ; Enter = bấm nút
  aimic --always        không cần nút, nghe mọi câu (dễ lẫn chuyện người xung quanh)
  aimic --stt [--ref "câu mẫu"]   chỉ thử nhận dạng;  aimic --levels  mức âm 4 mic;  --list / --out N  chọn loa
ReSpeaker v2.0 (6 kênh): 0 = tiếng đã xử lý trên chip (beamforming, khử ồn, khử vọng loa, AGC), 1-4 = mic thô, 5 = loa tham chiếu.
"""
import argparse, base64, io, json, os, queue, re, sys, threading, time, urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import numpy as np, requests, sounddevice as sd, soundfile as sf, scipy.signal, yaml

HERE = os.path.dirname(os.path.abspath(__file__))
AI = os.environ.get("AI_URL", "http://127.0.0.1:8000")
SR, BLOCK = 16000, 512                                   # 32 ms mỗi khối
CFG = {"mode": "button", "port": 8003, "wait_start_sec": 6, "max_sec": 15, "hang_ms": 700, "beep": True, "channel": 0,
       "input": "ReSpeaker", "output": "ReSpeaker", "min_speech_sec": 0.4, "session": "mic", "session_idle_sec": 120,
       "handoff_url": ""}


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def find_dev(name, kind):
    for i, d in enumerate(sd.query_devices()):
        if name.lower() in d["name"].lower() and d[f"max_{kind}_channels"] > 0: return i
    return None


def speech_ok(audio):
    """Silero VAD (đi kèm faster-whisper): có ít nhất 0,25 s tiếng NGƯỜI nói, không phải quạt / gõ phím."""
    try:
        from faster_whisper.vad import get_speech_timestamps, VadOptions
        ts = get_speech_timestamps(audio, VadOptions(min_speech_duration_ms=200))
        return sum(t["end"] - t["start"] for t in ts) / SR >= 0.25
    except Exception:
        return True


class Control:
    """Trạng thái chung giữa NÚT (web / Enter / HTTP) và vòng nghe."""
    def __init__(self):
        self.go = threading.Event()                       # có người bấm "nói"
        self.stop = threading.Event()                     # thả nút / bấm lần nữa khi đang nghe -> gửi luôn
        self.lock = threading.Lock()
        self.state = {"phase": "idle", "seq": 0, "khach": "", "robot": "", "ms": {}, "note": ""}
        self.barge = lambda: None                         # main gán: im loa + cắt luồng trả lời đang chạy
        self.resp = None
        self.turn = 0                                     # tăng mỗi lần bấm; /play của lượt cũ bị bỏ

    def set(self, **kw):
        with self.lock: self.state.update(kw, t=time.time())

    def listen(self):
        if self.state["phase"] == "listening": return
        self.turn += 1
        self.stop.clear(); self.go.set()
        self.barge()                                      # bấm chen ngang -> robot im NGAY (cả tiếng do ROS gửi tới)

    def toggle(self):
        if self.state["phase"] == "listening": self.stop.set()
        else: self.listen()


class Listener:
    """Ghi liên tục (để luôn biết độ ồn nền của phòng); chỉ cắt câu khi được bấm nút."""
    def __init__(self, dev, channel, nch, hang_ms, show=False):
        self.q = queue.Queue(maxsize=400); self.hang = hang_ms / 1000; self.mute_until = 0; self.show = show
        def cb(d, n, t, s):
            try: self.q.put_nowait(d[:, channel].copy())
            except queue.Full: pass
        self.stream = sd.InputStream(samplerate=SR, channels=nch, dtype="float32", blocksize=BLOCK, device=dev, callback=cb)
        self.stream.start()
        self.floor = float(np.median([np.sqrt((self.q.get() ** 2).mean()) for _ in range(int(0.8 * SR / BLOCK))]))
        self.capturing = False
        threading.Thread(target=self._track_floor, daemon=True).start()

    def _track_floor(self):                               # lúc rảnh: đọc bỏ luồng mic, cập nhật ồn nền
        while True:
            if self.capturing: time.sleep(0.05); continue
            try: x = self.q.get(timeout=0.5)
            except queue.Empty: continue
            if self.capturing:                            # vừa bấm nút: trả khối này lại cho capture
                try: self.q.put_nowait(x)
                except queue.Full: pass
                continue
            if time.time() < self.mute_until: continue
            r = float(np.sqrt((x ** 2).mean()))
            self.floor = 0.98 * self.floor + 0.02 * min(r, self.floor * 1.5)

    def mute(self, sec):
        self.mute_until = max(self.mute_until, time.time() + sec)

    def capture(self, ctl=None, wait_start=6, max_sec=15):
        """Nghe MỘT câu: chờ khách bắt đầu nói (<= wait_start s), dừng khi im hang_ms hoặc khi ctl.stop (thả nút).
        -> (audio, lúc kết thúc) hoặc (None, lý do)."""
        self.capturing = True
        try:
            pre, frames, loud, speaking, last_voice, t0 = [], [], 0, False, 0, time.time()
            while True:
                try: x = self.q.get(timeout=0.5)
                except queue.Empty: continue
                if time.time() < self.mute_until: t0 = time.time(); continue   # đang bíp / robot đang nói
                start_th, cont_th = max(0.02, self.floor * 3.0), max(0.012, self.floor * 1.8)
                r = float(np.sqrt((x ** 2).mean()))
                if self.show: print(f"\r  🎤 {'█' * int(min(40, r / start_th * 20)):<40} ", end="", flush=True)
                stopped = ctl is not None and ctl.stop.is_set()
                if not speaking:
                    pre.append(x); pre = pre[-10:]               # giữ ~300 ms trước khi phát hiện tiếng
                    loud = loud + 1 if r > start_th else 0
                    if loud >= 2: speaking, frames, last_voice = True, list(pre), time.time()
                    elif stopped or time.time() - t0 > wait_start:
                        if self.show: print("\r" + " " * 50 + "\r", end="")
                        return None, "không nghe thấy gì"
                    continue
                frames.append(x)
                if r > cont_th: last_voice = time.time()
                if stopped or time.time() - last_voice > self.hang or time.time() - t0 > max_sec:
                    if self.show: print("\r" + " " * 50 + "\r", end="")
                    return np.concatenate(frames), time.time()
        finally:
            self.capturing = False


class Player:
    """Phát tiếng ra loa. MỘT luồng âm thanh mở sẵn, CHỈ thread của Player được ghi vào (ghi từng khúc 40 ms).
    cancel() chỉ tăng số thế hệ -> khúc tiếp theo tự dừng. Không gọi sd.stop()/sd.play() từ thread khác:
    PortAudio không an toàn đa luồng -> bấm ngắt 2 lần liền từng làm chương trình chết (core dump), 6/10/2026."""
    def __init__(self, dev, listener):
        self.dev, self.listener, self.q, self.first_at, self.gen = dev, listener, queue.Queue(), None, 0
        info = sd.query_devices(dev if dev is not None else sd.default.device[1])
        self.rate, self.nch = int(info["default_samplerate"]), min(2, info["max_output_channels"])
        self.stream = sd.OutputStream(samplerate=self.rate, channels=self.nch, dtype="float32", device=dev, latency="low")
        self.stream.start()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        blk = int(self.rate * 0.04)
        while True:
            gen, pcm, sr = self.q.get()
            try:
                if gen != self.gen: continue                      # mảnh của câu đã bị huỷ
                if sr != self.rate:
                    g = np.gcd(sr, self.rate); pcm = scipy.signal.resample_poly(pcm, self.rate // g, sr // g).astype(np.float32)
                pcm = np.ascontiguousarray(np.stack([pcm] * self.nch, 1) if self.nch > 1 else pcm.reshape(-1, 1), dtype=np.float32)
                if self.first_at is None: self.first_at = time.time()
                for i in range(0, len(pcm), blk):
                    if gen != self.gen: break                     # khách bấm ngắt
                    self.listener.mute(0.04 + 0.3)                # không nghe chính mình (+ đuôi vang)
                    self.stream.write(pcm[i:i + blk])
            except Exception as e:
                log(f"[loa] lỗi: {e}")
            finally:
                self.q.task_done()

    def add_pcm(self, pcm, sr): self.q.put((self.gen, pcm, sr))

    def add(self, wav):
        a, sr = sf.read(io.BytesIO(wav), dtype="float32")
        self.add_pcm(a if a.ndim == 1 else a.mean(1), sr)

    def busy(self): return self.q.unfinished_tasks > 0

    def cancel(self):                                         # gọi từ thread nào cũng được: chỉ đổi số, không đụng thiết bị
        self.gen += 1
        self.listener.mute_until = 0

    def beep(self):
        t = np.arange(int(0.12 * self.rate)) / self.rate
        tone = (0.25 * np.sin(2 * np.pi * 880 * t) * np.minimum(1, (0.12 - t) * 60)).astype(np.float32)
        self.add_pcm(tone, self.rate); self.q.join()


def wav_bytes(audio):
    b = io.BytesIO(); sf.write(b, audio, SR, format="WAV", subtype="PCM_16"); return b.getvalue()


def wer(ref, hyp):
    norm = lambda s: re.sub(r"[^\w\s]", " ", s.lower()).split()
    r, h = norm(ref), norm(hyp)
    d = [[i + j if i * j == 0 else 0 for j in range(len(h) + 1)] for i in range(len(r) + 1)]
    for i in range(1, len(r) + 1):
        for j in range(1, len(h) + 1):
            d[i][j] = min(d[i - 1][j] + 1, d[i][j - 1] + 1, d[i - 1][j - 1] + (r[i - 1] != h[j - 1]))
    return d[-1][-1] / max(1, len(r))


def serve(ctl, port, player):
    """Nút qua HTTP (chỉ trong máy): POST /listen /stop /toggle, GET /state. Trang web 8443 chuyển tiếp vào đây.
    POST /play?turn=N&text=... (thân = WAV): node ROS nhờ phát tiếng; turn khác lượt hiện tại -> bỏ (khách đã bấm chen ngang),
    không có turn -> phát luôn (câu báo của dẫn đường: "Đã đến ...")."""
    class H(BaseHTTPRequestHandler):
        def _send(self, obj, code=200):
            b = json.dumps(obj, ensure_ascii=False).encode()
            self.send_response(code); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
        def do_GET(self):
            if self.path.startswith("/state"):
                with ctl.lock: st = dict(ctl.state)
                return self._send(dict(st, turn=ctl.turn, playing=player.busy()))
            self._send({"error": "not found"}, 404)
        def do_POST(self):
            p, _, qs = self.path.partition("?")
            if p == "/play":
                q = urllib.parse.parse_qs(qs)
                wav = self.rfile.read(int(self.headers.get("Content-Length") or 0))
                turn = q.get("turn", [""])[0]
                if turn and int(turn) != ctl.turn: return self._send({"ok": False, "dropped": "stale turn"})
                try: player.add(wav)
                except Exception as e: return self._send({"ok": False, "error": str(e)}, 400)
                if q.get("text"):
                    with ctl.lock: ctl.state["robot"] = (ctl.state["robot"] + " " + q["text"][0]).strip()
                return self._send({"ok": True})
            if p == "/listen": ctl.listen()
            elif p == "/stop": ctl.stop.set()
            elif p == "/toggle": ctl.toggle()
            else: return self._send({"error": "not found"}, 404)
            with ctl.lock: self._send({"ok": True, "phase": ctl.state["phase"]})
        def log_message(self, *a): pass
    srv = ThreadingHTTPServer(("127.0.0.1", port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()


def list_lines(r, ctl):
    """Đọc từng dòng NDJSON; trả về generator dừng êm khi khách bấm chen ngang (luồng bị đóng)."""
    try:
        for line in r.iter_lines():
            if ctl.go.is_set(): return
            yield line
    except Exception:
        if not ctl.go.is_set(): raise


def converse(player, ctl, session, text):
    """Gửi câu đã nhận dạng tới /converse, phát từng mảnh ngay khi về. Khách bấm chen ngang -> dừng ngay."""
    said, t, cat = [], {}, None
    with requests.post(f"{AI}/converse", params={"session": session, "text": text}, data=b"", stream=True, timeout=180) as r:
        ctl.resp = r                                              # để nút bấm chen ngang đóng được luồng này
        try:
            for line in list_lines(r, ctl):
                if not line: continue
                d = json.loads(line)
                if d["type"] == "say":
                    if ctl.state["phase"] != "speaking": ctl.set(phase="speaking")
                    player.add(base64.b64decode(d["audio"]))
                    if d.get("text"): said.append(d["text"])
                elif d["type"] == "done":
                    t, cat = d.get("timings", {}), d.get("category")
                    if not said and d.get("reply"): said.append(d["reply"])
        finally:
            ctl.resp = None
    return " ".join(said), t, cat


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stt", action="store_true"); ap.add_argument("--ref"); ap.add_argument("--always", action="store_true")
    ap.add_argument("--levels", action="store_true"); ap.add_argument("--list", action="store_true")
    ap.add_argument("--in", dest="indev", type=int); ap.add_argument("--out", dest="outdev", type=int)
    ap.add_argument("--hang", type=int); ap.add_argument("--service", action="store_true", help="chạy dưới systemd")
    a = ap.parse_args()
    cfg = dict(CFG)
    try: cfg.update(yaml.safe_load(open(os.path.join(HERE, "mic.yaml"), encoding="utf-8")) or {})
    except FileNotFoundError: pass
    if a.hang: cfg["hang_ms"] = a.hang
    always = a.always or cfg["mode"] == "always"
    if a.list: print(sd.query_devices()); return

    while True:                                          # dịch vụ: chờ mic + robot-ai (lúc mới bật máy)
        dev = a.indev if a.indev is not None else find_dev(cfg["input"], "input")
        try: ok = requests.get(f"{AI}/health", timeout=3).json().get("ok")
        except Exception: ok = False
        if dev is not None and ok: break
        if not a.service: sys.exit("Chưa thấy mic ReSpeaker." if dev is None else "robot-ai chưa chạy (aistart).")
        time.sleep(5); sd._terminate(); sd._initialize()   # cắm mic sau khi bật máy vẫn nhận

    nch = sd.query_devices(dev)["max_input_channels"]
    if a.levels:
        print("Cột 0 = kênh đã xử lý, 1-4 = mic thô. Ctrl+C để dừng.")
        with sd.InputStream(samplerate=SR, channels=nch, dtype="float32", blocksize=1600, device=dev) as s:
            while True:
                x, _ = s.read(1600); r = np.sqrt((x ** 2).mean(0))
                print("\r  " + "  ".join(f"{c}:{'█' * int(min(12, v * 300)):<12}" for c, v in enumerate(r[:5])), end="", flush=True)

    out = a.outdev if a.outdev is not None else find_dev(cfg["output"], "output")
    lis = Listener(dev, cfg["channel"], nch, cfg["hang_ms"], show=not a.service)
    player = Player(out, lis)
    ctl = Control()
    def barge():
        player.cancel()
        try:
            if ctl.resp is not None: ctl.resp.close()
        except Exception: pass
    ctl.barge = barge
    try: serve(ctl, cfg["port"], player)
    except OSError as e: log(f"[nút] không mở được cổng {cfg['port']} ({e}) — chỉ dùng được Enter")
    if not a.service and sys.stdin.isatty() and not always:
        def keys():
            while True:
                sys.stdin.readline(); ctl.toggle()
        threading.Thread(target=keys, daemon=True).start()
    log(f"mic {sd.query_devices(dev)['name']} kênh {cfg['channel']} | ồn nền {lis.floor:.4f} | "
        f"loa {sd.query_devices(out)['name'] if out is not None else 'mặc định'} | "
        f"{'nghe liên tục' if always else 'BẤM NÚT để nói'}")
    if not always:
        log("Nút: trang https://<IP>:8443 (Mic robot)" + (" hoặc phím Enter" if not a.service else "") +
            f" | curl -X POST localhost:{cfg['port']}/toggle")

    session, last_turn = cfg["session"], 0.0
    while True:
        try:
            if not always:
                ctl.set(phase="idle"); ctl.go.wait(); ctl.go.clear(); player.cancel()
                ctl.set(phase="listening", note="")
                if cfg["beep"]: player.beep()
                if not a.service: log("🎤 đang nghe... (Enter lần nữa để gửi luôn)")
            audio, t_end = lis.capture(None if always else ctl, wait_start=1e9 if always else cfg["wait_start_sec"],
                                       max_sec=cfg["max_sec"])
            if audio is None:
                ctl.set(note=t_end); log(f"({t_end})"); continue
            if len(audio) / SR < cfg["min_speech_sec"] or not speech_ok(audio):
                ctl.set(note="không nghe rõ"); log("(không nghe rõ tiếng người)"); continue
            ctl.set(phase="thinking")
            t = time.perf_counter()
            text = requests.post(f"{AI}/stt", data=wav_bytes(audio), timeout=60).json()["text"].strip()
            ms_stt = round((time.perf_counter() - t) * 1000)
            if not text:
                ctl.set(note="không nghe rõ"); log("(không nghe rõ)"); continue
            if a.stt:
                extra = f" | sai {wer(a.ref, text) * 100:.0f}% so với câu mẫu" if a.ref else ""
                log(f"[nghe {len(audio) / SR:.1f}s] {text}   (STT {ms_stt} ms{extra})"); continue
            log(f"[khách] {text}   (STT {ms_stt} ms)")
            ctl.set(khach=text, robot="")
            if cfg["handoff_url"] and not a.stt:              # chế độ ROS: session_node quyết định, node ROS gửi tiếng về /play
                try:
                    requests.post(cfg["handoff_url"], json={"text": text, "turn": ctl.turn, "stt_ms": ms_stt,
                                                            "audio_sec": round(len(audio) / SR, 2)}, timeout=2).raise_for_status()
                    with ctl.lock: ctl.state["seq"] += 1
                    ctl.set(ms={"stt": ms_stt}); continue
                except Exception as e:
                    log(f"[ROS] không chuyển được ({type(e).__name__}) -> tự trả lời bằng /converse")
            player.first_at = None; t_send = time.time()
            if time.time() - last_turn > cfg["session_idle_sec"]:   # lâu không ai hỏi -> coi là khách mới, phiên mới
                session = f"{cfg['session']}-{time.strftime('%H%M%S')}"
            last_turn = time.time()
            reply, tm, cat = converse(player, ctl, session, text)
            ctl.set(robot=reply)
            log(f"[robot] {reply}")
            while player.busy() and not ctl.go.is_set(): time.sleep(0.05)   # chờ nói xong (hoặc bị bấm chen ngang)
            ms = {"stt": ms_stt}
            if player.first_at:
                ms.update(first_audio=round((player.first_at - t_end) * 1000), ttft=tm.get("ttft_ms"))
                log(f"⏱  ngừng nói → nghe tiếng đầu ≈ {ms['first_audio'] + (0 if ctl.stop.is_set() else cfg['hang_ms'])} ms "
                    f"(STT {ms_stt} + {(player.first_at - t_send) * 1000:.0f} ms LLM/TTS) | nhãn {cat}")
            with ctl.lock: ctl.state["seq"] += 1
            ctl.set(ms=ms)
        except KeyboardInterrupt:
            raise
        except Exception as e:                            # robot-ai restart, mạng... -> nghỉ chút rồi nghe tiếp
            log(f"[lỗi] {type(e).__name__}: {e}"); ctl.set(phase="idle", note=f"lỗi: {e}"); time.sleep(2)


if __name__ == "__main__":
    try: main()
    except KeyboardInterrupt: print("\nThoát.")
