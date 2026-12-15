#!/usr/bin/env python3
"""
HTTP API cho ROSCUBE / node ROS bridge gọi sang Jetson. Mọi câu chat đi qua Harness (guard.py).
  POST /stt    body: wav bytes                      -> {"text": ...}
  POST /chat   json: {"text", "session"}            -> {"reply", "category", "blocked", "timings"}  (không có session -> người camera đang lock, không thì "nolock")
  POST /tts    json: {"text"}                       -> audio/wav 22.05k
  POST /say    json: {"text"}                       -> TTS + phát ra loa Jetson
  POST /reset  json: {"session"}                    -> xoá lịch sử phiên
  GET  /stats                                       -> thống kê phân loại
  --- thị giác / bộ nhớ khách ---
  POST /vision/event  json: {"type": lock|unlock, "person_id", "seen_before"} -> chào / tạm biệt (từ vision.py)
  POST /vision/state  json: trạng thái lock hiện tại (vision.py gửi ~5 Hz)
  GET  /vision/state                                -> trạng thái mới nhất
  GET  /events?since=N                              -> sự kiện (greeting, farewell, intent) cho ROS bridge
  GET  /people                                      -> khách đang được nhớ (30 phút)
  GET  /health
Chạy: systemd robot-ai.service  (hoặc: uvicorn ai_server:app --host 0.0.0.0 --port 8000)
"""
import io, os, re, json, queue, asyncio, threading, time, numpy as np, soundfile as sf, scipy.signal
from fastapi import FastAPI, Request
from fastapi.responses import Response, StreamingResponse
from piper import PiperVoice
from guard import Harness
from models import M

PIPER = M["tts"]["voice"]
STT = M["stt"]

app = FastAPI()
harness = Harness()
vision_state = {"locked": False, "person_id": None, "ts": 0}
speak_lock = threading.Lock()
tts_lock = threading.Lock()
voice = PiperVoice.load(PIPER)                      # nạp 1 lần (~1.6 s); gọi `piper` CLI mỗi câu tốn 2 s khởi động
SR_TTS = getattr(voice.config, "sample_rate", M["tts"]["sample_rate"])
PIPER_EN = os.path.expanduser(M["tts"].get("voice_en") or "")
if PIPER_EN and not os.path.isabs(PIPER_EN): PIPER_EN = os.path.join(os.path.dirname(os.path.abspath(__file__)), PIPER_EN)
voice_en = PiperVoice.load(PIPER_EN) if PIPER_EN and os.path.exists(PIPER_EN) else None   # giọng Anh cho khách nước ngoài

from pronounce import load_pron, say_text, lang_of, set_has_en
set_has_en(voice_en is not None)


def _stt_hints():
    """stt_hints.yaml: câu mồi tên riêng cho Whisper + bảng sửa lỗi nghe hay gặp."""
    import yaml
    f = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stt_hints.yaml")
    try: d = yaml.safe_load(open(f, encoding="utf-8")) or {}
    except FileNotFoundError: d = {}
    return {"prompt": (d.get("prompt") or "").strip(),
            "fix": [(re.compile(p, re.I), r) for p, r in (d.get("fix") or [])]}


def load_stt():
    """Trả về hàm transcribe(float32 16k) -> str.
    engine=transformers (mặc định, Jetson/GPU) hoặc faster-whisper (CTranslate2 int8, nhanh hơn nhiều trên CPU laptop)."""
    if STT.get("engine", "transformers") == "faster-whisper":
        from faster_whisper import WhisperModel
        m = WhisperModel(STT["model"], device=STT["device"], compute_type=STT.get("compute_type", "int8"))
        def run(audio):
            lang = STT.get("lang_code") or None
            segs, _ = m.transcribe(audio, language=None if lang == "auto" else lang, beam_size=STT.get("beam_size", 1))
            return " ".join(x.text for x in segs).strip()
        return run
    import torch
    from transformers import WhisperForConditionalGeneration, WhisperProcessor
    # Đo 6/10/2026 (11 câu): pipeline() ~760 ms -> gọi thẳng generate ~512 ms -> encoder 1 lần + chỉ so vi/en + static cache ~300 ms.
    dtype = getattr(torch, STT["dtype"]); dev = STT["device"]
    proc = WhisperProcessor.from_pretrained(STT["model"]); tok = proc.tokenizer
    model = WhisperForConditionalGeneration.from_pretrained(STT["model"], dtype=dtype, attn_implementation="sdpa").to(dev).eval()
    gk = {"task": "transcribe", "max_new_tokens": 160}
    if STT.get("language") and STT["language"] != "auto": gk["language"] = STT["language"]
    hints = _stt_hints()
    if hints["prompt"] and STT.get("use_prompt", True):     # câu mồi tên riêng (stt_hints.yaml)
        gk["prompt_ids"] = proc.get_prompt_ids(hints["prompt"], return_tensors="pt").to(dev)
    langs = list(STT.get("languages") or ["vi", "en"])
    lang_ids = [tok.convert_tokens_to_ids(f"<|{l}|>") for l in langs]
    sot = torch.tensor([[model.generation_config.decoder_start_token_id]], device=dev)
    lock = threading.Lock()

    def one(chunk):
        f = proc(chunk, sampling_rate=16000, return_tensors="pt").input_features.to(dev, dtype)
        with torch.inference_mode():
            enc = model.get_encoder()(f)                     # encoder chạy MỘT lần (để thư viện tự nhận tiếng thì nó chạy 2 lần, +160 ms)
            kw = dict(gk)
            if "language" not in kw:                         # tự nhận tiếng nhưng CHỈ chọn trong stt.languages
                logits = model(encoder_outputs=enc, decoder_input_ids=sot).logits[0, -1]
                kw["language"] = langs[int(torch.argmax(logits[lang_ids]))]
            ids = model.generate(encoder_outputs=enc, cache_implementation="static", **kw)
        return tok.batch_decode(ids, skip_special_tokens=True)[0].strip()

    pwords = re.findall(r"\w+", hints["prompt"].lower())

    def echo_of_prompt(text):
        """Whisper nghe tiếng ồn / tiếng nói xa thì hay CHÉP LẠI câu mồi ("Viện trưởng Đinh Văn Trung, thầy Ngô Mạnh Tiến,
        robot IVASTBOT...") -> coi như không nghe thấy gì. Tính phần chữ nằm trong các đoạn >= 3 từ liên tiếp của câu mồi."""
        w = re.findall(r"\w+", text.lower())
        if not w or not pwords: return False
        covered = [False] * len(w)
        for i in range(len(w)):
            for j in range(len(pwords)):
                k = 0
                while i + k < len(w) and j + k < len(pwords) and w[i + k] == pwords[j + k]: k += 1
                if k >= 3:
                    for x in range(i, i + k): covered[x] = True
        return sum(covered) / len(w) >= 0.85                 # 0,7 còn bắt nhầm "Viện Vật lý ở số 10 Đào Tấn phải không?"

    def looping(text):
        """"Viện, Viện, Viện, ..." / một cụm lặp >= 4 lần liền = Whisper bị lặp, không phải lời thật."""
        return bool(re.search(r"(\b[\w ]{1,20}?\b)(?:[ ,.]+\1\b){3,}", text.lower()))

    def run(audio):
        step = 16000 * 28                                    # Whisper nghe tối đa 30 s/lần -> đoạn dài cắt khúc 28 s
        sec = len(audio) / 16000
        gk["max_new_tokens"] = int(min(160, 12 + 14 * sec))  # tiếng Việt ~6-8 token/giây; trần theo độ dài -> lặp không kéo dài
        with lock:
            text = " ".join(one(audio[i:i + step]) for i in range(0, max(len(audio), 1), step)).strip()
        if echo_of_prompt(text) or looping(text):
            print(f"[stt] bỏ (Whisper ảo giác): {text[:80]}")
            return ""
        for rx, rep in hints["fix"]:
            text = rx.sub(rep, text)
        return text

    run(np.zeros(16000, dtype=np.float32))                   # làm nóng CUDA ngay lúc khởi động
    return run


transcribe = load_stt()


def _kb_stamp():
    """Mốc thay đổi của knowledge.md, models.yaml và ~/ai/knowledge/**/*.md."""
    files = [os.path.join(os.path.dirname(os.path.abspath(__file__)), f) for f in ("knowledge.md", "models.yaml")]
    m = max(os.path.getmtime(f) for f in files if os.path.exists(f))
    return max(m, harness.kb.mtime() if harness.kb else 0)

def _auto_reload(period=10):
    """Sửa ghi chú trong ~/ai/knowledge (hoặc knowledge.md / models.yaml) -> tự nạp lại sau <= period giây, không cần restart."""
    last = _kb_stamp()
    while True:
        time.sleep(period)
        try:
            cur = _kb_stamp()
            if cur != last:
                time.sleep(2)                                # chờ người dùng lưu xong
                r = harness.reload_knowledge(); last = _kb_stamp()
                print(f"[auto-reload] kiến thức đã nạp lại: {r['chunks']} đoạn, models {r['models']['chat']}")
        except Exception as e:
            print(f"[auto-reload] lỗi: {e}")

threading.Thread(target=_auto_reload, daemon=True).start()


TTS_ENGINE = M["tts"].get("engine", "piper")         # piper (nhanh nhất) | vieneu (VieNeu-TTS v3 Turbo, dễ nghe hơn hẳn)
VIENEU_URL = M["tts"].get("vieneu_url", "http://127.0.0.1:8002")
VIENEU_VOICE = M["tts"].get("vieneu_voice") or None


def piper_raw(text: str, lang: str = None) -> np.ndarray:
    lang = lang or lang_of(text)
    v = voice_en if (lang == "en" and voice_en) else voice
    with tts_lock:                                   # 1 phiên onnxruntime, không gọi song song
        pcm = b"".join(c.audio_int16_bytes for c in v.synthesize(say_text(text, lang, engine="piper")))
    return np.frombuffer(pcm, dtype=np.int16).astype(np.float32) / 32768


def _vieneu(path, text):
    import requests
    return requests.post(f"{VIENEU_URL}/{path}", json={"text": say_text(text, "vi", engine="vieneu"),
                                                       "voice": VIENEU_VOICE}, timeout=180, stream=(path == "stream"))


def synth_stream(text: str, lang: str = None):
    """Sinh tiếng theo TỪNG MẢNH -> (pcm float32, sample_rate). VieNeu: mảnh đầu ~370 ms rồi chảy tiếp;
    Piper: một mảnh duy nhất (~150 ms). Lỗi dịch vụ VieNeu -> tự quay về Piper."""
    if TTS_ENGINE == "vieneu":
        try:
            import base64
            r = _vieneu("stream", text); r.raise_for_status()
            got = False
            for line in r.iter_lines():
                if not line: continue
                d = json.loads(line)
                if d.get("done"): break
                got = True
                yield np.frombuffer(base64.b64decode(d["pcm"]), dtype=np.int16).astype(np.float32) / 32768, 48000
            if got: return
            print("[tts] VieNeu không trả mảnh nào -> dùng Piper")
        except Exception as e:
            print(f"[tts] VieNeu lỗi ({e}) -> dùng Piper")
    yield piper_raw(text, lang), SR_TTS


def synth(text: str, lang: str = None):
    """Cả câu -> (pcm, sample_rate)."""
    parts = [(p, sr) for p, sr in synth_stream(text, lang)]
    sr = parts[0][1]
    return np.concatenate([p for p, _ in parts]), sr


@app.get("/health")
def health(): return {"ok": True, "warm": harness.warm, "llm": harness.m["chat"]["model"], "classifier": harness.m["classifier"]["model"],
                      "stt": STT["model"], "tts": os.path.basename(PIPER),
                      "tts_en": os.path.basename(PIPER_EN) if voice_en else None, "tts_engine": TTS_ENGINE}

@app.post("/reload")
def reload_knowledge():
    """Đọc lại ngay models.yaml (phần Ollama), knowledge.md và ~/ai/knowledge/**/*.md (bình thường tự nạp sau <=10 s). Sửa prompt.py / guard.yaml / stt / tts vẫn cần restart."""
    r = harness.reload_knowledge(); r["pronounce"] = load_pron(); return r

@app.get("/stats")
def stats(): return {"categories": dict(harness.stats), "sessions": len(harness.sessions)}

@app.post("/stt")
async def stt(req: Request):
    audio, sr = sf.read(io.BytesIO(await req.body()), dtype="float32")
    if audio.ndim > 1: audio = audio.mean(1)
    if sr != 16000: audio = scipy.signal.resample_poly(audio, 16000, sr).astype(np.float32)
    return {"text": transcribe(audio)}

def _wav_b64(pcm, sr=None):
    import base64
    buf = io.BytesIO(); sf.write(buf, pcm, sr or SR_TTS, format="WAV", subtype="PCM_16")
    return base64.b64encode(buf.getvalue()).decode()


def _too_quiet(audio):
    """Chặn im lặng/nhiễu trước khi đưa vào Whisper: Whisper hay 'bịa' lời quảng cáo YouTube khi nghe im lặng."""
    return float(np.abs(audio).max()) < 0.02 or float(np.sqrt((audio ** 2).mean())) < 0.003


HALLU_RX = re.compile(r"(subscribe|ghiền mì gõ|đăng ký kênh|cảm ơn các bạn đã theo dõi|hẹn gặp lại các bạn|"
                      r"thanks? for watching|like and subscribe)", re.I)


@app.post("/converse")
async def converse(req: Request):
    """Một lượt hội thoại dạng DÒNG (NDJSON): nghe -> trả lời -> đọc TỪNG CÂU ngay khi LLM vừa sinh xong câu đó,
    nên loa bắt đầu nói sau ~0.6 s thay vì chờ hết câu trả lời (2-5 s).
      {"type":"stt","text":...}  ->  {"type":"say","text":...,"audio":wav b64}(nhiều lần)  ->  {"type":"done",...}"""
    body = await req.body()
    session = req.query_params.get("session") or None
    given = req.query_params.get("text")                 # đã nhận dạng sẵn (dịch vụ mic lọc tên gọi trước) -> bỏ qua STT

    def gen():
        t0 = time.perf_counter(); ms = {}
        if given is not None:
            text = given.strip(); ms["stt"] = 0
        else:
            audio, sr = sf.read(io.BytesIO(body), dtype="float32")
            if audio.ndim > 1: audio = audio.mean(1)
            if sr != 16000: audio = scipy.signal.resample_poly(audio, 16000, sr).astype(np.float32)
            if _too_quiet(audio):
                yield json.dumps({"type": "done", "empty": True, "stt": "", "reply": "", "ms": {}}, ensure_ascii=False) + "\n"; return
            text = transcribe(audio); ms["stt"] = round((time.perf_counter() - t0) * 1000)
        if not text or HALLU_RX.search(text):
            yield json.dumps({"type": "done", "empty": True, "stt": text, "reply": "", "ms": ms}, ensure_ascii=False) + "\n"; return
        lang = lang_of(text)                                 # giọng chọn theo NGÔN NGỮ KHÁCH NÓI, giữ nguyên cả lượt
        yield json.dumps({"type": "stt", "text": text, "lang": lang, "ms": ms["stt"]}, ensure_ascii=False) + "\n"

        q, res = queue.Queue(), {}
        def run():
            try: res["r"] = harness.handle(text, session, on_sentence=q.put)
            except Exception as e: res["err"] = f"{type(e).__name__}: {e}"
            finally: q.put(None)
        threading.Thread(target=run, daemon=True).start()
        said, first_audio = [], None
        while True:
            sent = q.get()
            if sent is None: break
            said.append(sent)
            for k, (pcm, sr) in enumerate(synth_stream(sent, lang)):       # mảnh nào xong phát mảnh đó
                if first_audio is None: first_audio = round((time.perf_counter() - t0) * 1000); ms["first_audio"] = first_audio
                yield json.dumps({"type": "say", "text": sent if k == 0 else "", "audio": _wav_b64(pcm, sr)},
                                 ensure_ascii=False) + "\n"
        r = res.get("r") or {"reply": "", "category": "error", "timings": {}, "error": res.get("err")}
        rest = r.get("reply", "")
        if not said and rest:                                    # câu soạn sẵn / chuyện cười / chế độ vui: không stream sẵn
            for k, (pcm, sr) in enumerate(synth_stream(rest, lang)):
                if first_audio is None: first_audio = round((time.perf_counter() - t0) * 1000); ms["first_audio"] = first_audio
                yield json.dumps({"type": "say", "text": rest if k == 0 else "", "audio": _wav_b64(pcm, sr)},
                                 ensure_ascii=False) + "\n"
        ms["total"] = round((time.perf_counter() - t0) * 1000)
        yield json.dumps({"type": "done", "stt": text, "reply": rest, "category": r.get("category"),
                          "blocked": r.get("blocked"), "timings": r.get("timings", {}), "ms": ms},
                         ensure_ascii=False) + "\n"

    return StreamingResponse(gen(), media_type="application/x-ndjson",
                             headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})


@app.post("/chat")
async def chat(req: Request):
    j = await req.json()
    return harness.handle(j.get("text", ""), j.get("session") or None, debug=bool(j.get("debug")))


def speak_async(text):
    threading.Thread(target=_speak_blocking, args=(text,), daemon=True).start()


@app.post("/vision/event")
async def vision_event(req: Request):
    j = await req.json()
    r = harness.on_person(j.get("type"), j.get("person_id"), j)
    text = r.get("greeting") or r.get("farewell")
    if text and j.get("speak", True): speak_async(text)
    return r

_mismatch = {"n": 0}

@app.post("/vision/state")
async def vision_state_post(req: Request):
    """Nhận state ~5 Hz. Đồng thời đối chiếu với harness: nếu sự kiện lock/unlock bị rơi (mạng, restart),
    3 lần liên tiếp lệch nhau -> tự tổng hợp lại sự kiện còn thiếu."""
    st = await req.json(); vision_state.update(st); vision_state["recv"] = time.time()
    cam_pid = st.get("person_id") if st.get("locked") else None
    if cam_pid != harness.current_person:
        _mismatch["n"] += 1
        if _mismatch["n"] >= 3:
            if harness.current_person and cam_pid != harness.current_person:
                harness.on_person("unlock", harness.current_person, {"say_farewell": False})
            if cam_pid:
                r = harness.on_person("lock", cam_pid, {"seen_before": st.get("seen_before")})
                if r.get("greeting"): speak_async(r["greeting"])
            _mismatch["n"] = 0
    else:
        _mismatch["n"] = 0
    return {"ok": True}

@app.get("/vision/state")
def vision_state_get():
    stale = time.time() - vision_state.get("recv", 0) > 3
    return vision_state | {"stale": stale}

@app.get("/events")
def events(since: int = 0): return {"events": harness.pop_events(since)}

@app.get("/people")
def people(): return {"people": harness.people(), "current": harness.current_person}

@app.post("/reset")
async def reset(req: Request):
    j = await req.json(); harness.reset(j.get("session", "nolock")); return {"ok": True}

@app.post("/tts")
async def tts(req: Request):
    j = await req.json()
    pcm, sr = await asyncio.get_running_loop().run_in_executor(None, synth, j["text"], j.get("lang"))
    buf = io.BytesIO(); sf.write(buf, pcm, sr, format="WAV", subtype="PCM_16")
    return Response(content=buf.getvalue(), media_type="audio/wav")

def _speak_blocking(text):
    """Piper + phát loa, giữ speak_lock để lời chào và câu trả lời không nói đè nhau."""
    with speak_lock:
        pcm, sr = synth(text)
        try:
            import sounddevice as sd
            sd.play(pcm, samplerate=sr, blocking=True)
            return {"ok": True, "seconds": round(len(pcm) / sr, 2)}
        except Exception as e:
            return {"ok": False, "error": f"no speaker: {e}", "seconds": round(len(pcm) / sr, 2)}


@app.post("/say")
async def say(req: Request):
    """TTS rồi phát ra loa Jetson; chạy trong thread pool nên KHÔNG chặn các request khác (vision/bridge)."""
    text = (await req.json())["text"]
    return await asyncio.get_running_loop().run_in_executor(None, _speak_blocking, text)
