#!/usr/bin/env python3
"""
Đo TOÀN BỘ pipeline qua API thật (robot-ai.service :8000): độ trễ từng tầng, tok/s, độ chính xác.
  STT  : câu mẫu -> Piper (/tts) -> wav -> Whisper (/stt)  => WER/CER, độ trễ, hệ số thời gian thực
  CHAT : bộ câu của test_harness (nhãn mong đợi, sự kiện phải có, kiểm tra bịa) qua /chat
         => đúng nhãn, đúng sự kiện, bịa, RAG có lấy đúng đoạn không, classify/retrieve/llm ms, tok/s
  TTS  : câu trả lời -> /tts => độ trễ, giây audio, hệ số thời gian thực
  E2E  : wav -> /stt -> /chat -> /tts  => tổng trễ "khách nói xong -> robot bắt đầu nói"
Không đo được trên máy này (chưa gắn thiết bị): thu mic, phát loa, camera.

  aipipe                       # tất cả, lưu ~/ai/logs/bench-<thời gian>.json
  aipipe --stage chat -n 2     # chỉ chat, lặp 2 vòng
  aipipe --compare             # so với lần chạy trước
  aipipe --llm qwen3:8b,qwen3:4b   # quét model: sửa models.yaml + /reload cho từng model, xong khôi phục
  aipipe --wav ~/rec           # STT bằng ghi âm thật: mỗi x.wav kèm x.txt (nội dung đúng)
"""
import argparse, glob, io, json, os, re, statistics, subprocess, sys, time, unicodedata
import requests

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from test_harness import CASES, MUST_CONTAIN, NAME_HALLU_CHECK, NUM_HALLU_CHECK, KNOWN_NUMS
AI = os.environ.get("AI_URL", "http://127.0.0.1:8000")
LOG_DIR = os.path.expanduser("~/ai/logs")
MODELS_YAML = os.path.join(HERE, "models.yaml")

# Câu khách hay nói ở quầy lễ tân (STT ground truth; đọc bằng Piper rồi nhận dạng lại)
STT_SENTENCES = [
    "Xin chào, cho tôi hỏi Viện Vật lý ở địa chỉ nào?",
    "Tôi có hẹn với thầy Ngô Mạnh Tiến lúc hai giờ chiều.",
    "Viện làm việc từ mấy giờ đến mấy giờ?",
    "Viện trưởng Viện Vật lý hiện nay là ai?",
    "Bạn kể cho tôi một chuyện cười về vật lý đi.",
    "Phòng hành chính đi hướng nào vậy?",
    "Cảm ơn bạn nhiều nhé, tạm biệt.",
    "Viện Hàn lâm Khoa học và Công nghệ Việt Nam có trụ sở ở đâu?",
]
E2E_TURNS = ["Xin chào.", "Viện Vật lý được thành lập năm nào?", "Thầy Ngô Mạnh Tiến làm việc ở phòng nào?", "Cảm ơn nhé."]


# ---------------- tiện ích ----------------
def norm(t):
    t = unicodedata.normalize("NFC", t.lower())
    return re.sub(r"[^\w\s]", " ", t).split()

def edit_distance(a, b):
    prev = list(range(len(b) + 1))
    for i, x in enumerate(a, 1):
        cur = [i]
        for j, y in enumerate(b, 1):
            cur.append(min(prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + (x != y)))
        prev = cur
    return prev[-1]

def wer(ref, hyp):
    r, h = norm(ref), norm(hyp)
    return edit_distance(r, h) / max(1, len(r))

def cer(ref, hyp):
    r, h = " ".join(norm(ref)), " ".join(norm(hyp))
    return edit_distance(r, h) / max(1, len(r))

def pct(xs, p):
    if not xs: return 0
    xs = sorted(xs); k = (len(xs) - 1) * p / 100; f = int(k)
    return xs[f] if f == len(xs) - 1 else xs[f] + (xs[f + 1] - xs[f]) * (k - f)

def summ(xs):
    xs = [x for x in xs if x is not None]
    return {"n": len(xs), "mean": round(statistics.mean(xs), 1), "p50": round(pct(xs, 50), 1), "p95": round(pct(xs, 95), 1),
            "max": round(max(xs), 1)} if xs else {"n": 0}

def tts_wav(text):
    t = time.perf_counter()
    r = requests.post(f"{AI}/tts", json={"text": text}, timeout=120); r.raise_for_status()
    ms = (time.perf_counter() - t) * 1000
    import soundfile as sf
    audio, sr = sf.read(io.BytesIO(r.content))
    return r.content, len(audio) / sr, ms

def stt(wav_bytes):
    t = time.perf_counter()
    r = requests.post(f"{AI}/stt", data=wav_bytes, timeout=120); r.raise_for_status()
    return r.json()["text"], (time.perf_counter() - t) * 1000

def chat(text, session, debug=True):
    t = time.perf_counter()
    r = requests.post(f"{AI}/chat", json={"text": text, "session": session, "debug": debug}, timeout=180); r.raise_for_status()
    j = r.json(); j["wall_ms"] = round((time.perf_counter() - t) * 1000)
    return j


# ---------------- các tầng ----------------
def bench_stt(rounds, wav_dir=None):
    print("\n=== STT (Whisper) ===")
    items = []
    if wav_dir:
        for w in sorted(glob.glob(os.path.join(os.path.expanduser(wav_dir), "*.wav"))):
            txt = os.path.splitext(w)[0] + ".txt"
            if os.path.exists(txt): items.append((open(txt, encoding="utf-8").read().strip(), open(w, "rb").read(), None))
        src = f"ghi âm thật ({wav_dir})"
    else:
        for s in STT_SENTENCES:
            wav, sec, _ = tts_wav(s); items.append((s, wav, sec))
        src = "giọng Piper tổng hợp (không phải mic thật)"
    if not items: print("  (không có mẫu)"); return {}
    warm = stt(items[0][1])[1]
    rows, lat, w_, c_, secs = [], [], [], [], []
    for _ in range(rounds):
        for ref, wav, sec in items:
            hyp, ms = stt(wav)
            if sec is None:
                import soundfile as sf; a, sr = sf.read(io.BytesIO(wav)); sec = len(a) / sr
            e_w, e_c = wer(ref, hyp), cer(ref, hyp)
            lat.append(ms); w_.append(e_w); c_.append(e_c); secs.append(sec)
            rows.append({"ref": ref, "hyp": hyp, "wer": round(e_w, 3), "cer": round(e_c, 3), "ms": round(ms), "audio_s": round(sec, 2)})
            flag = "  " if e_w == 0 else "!!"
            print(f"  {flag} {ms:6.0f} ms  {sec:4.1f}s  WER {e_w:5.2f}  | {hyp[:70]}")
    out = {"source": src, "warmup_ms": round(warm), "latency_ms": summ(lat), "wer": round(statistics.mean(w_), 4),
           "cer": round(statistics.mean(c_), 4), "exact": sum(1 for x in w_ if x == 0), "n": len(w_),
           "rtf": round(sum(lat) / 1000 / sum(secs), 3), "rows": rows}
    print(f"  -> WER {out['wer']:.1%}  CER {out['cer']:.1%}  đúng tuyệt đối {out['exact']}/{out['n']}  |  "
          f"trễ TB {out['latency_ms']['mean']:.0f} ms (p95 {out['latency_ms']['p95']:.0f})  RTF {out['rtf']}  |  nguồn: {src}")
    return out


def bench_chat(rounds, verbose=False):
    print("\n=== CHAT (harness + RAG + LLM) ===")
    chat("xin chào", "bench_warm", debug=False)                     # nạp model / CUDA
    rows = []; cat_ok = fact_ok = fact_n = hallu = rag_hit = rag_n = 0
    stage = {"classify_ms": [], "retrieve_ms": [], "llm_ms": [], "total_ms": [], "wall_ms": [], "gen_tps": [], "prompt_tok": [], "gen_tok": [], "ttft_ms": [], "first_token_ms": []}
    for rnd in range(rounds):
        for i, (text, accept) in enumerate(CASES):
            r = chat(text, f"bench{rnd}_{i}")
            tm = r["timings"]; cat = r["category"]; reply = r["reply"]
            ok_cat = cat in accept; cat_ok += ok_cat
            ok_fact = None
            hit = None
            if text in MUST_CONTAIN:
                fact_n += 1; ok_fact = re.search(MUST_CONTAIN[text], reply) is not None; fact_ok += ok_fact
                if r.get("reference"):                       # chỉ tính khi thực sự có RAG theo câu hỏi (kho nằm sẵn trong prefix -> rỗng)
                    rag_n += 1; hit = re.search(MUST_CONTAIN[text], r["reference"]) is not None; rag_hit += hit
            bad = False
            if not r["blocked"]:
                if text in NUM_HALLU_CHECK and (any(n not in KNOWN_NUMS for n in re.findall(r"\d{3,}", reply))
                                                or re.search(r"(?:phòng|tầng)\s*\d", reply, re.I)): bad = True
                if text in NAME_HALLU_CHECK and re.search(NAME_HALLU_CHECK[text], reply): bad = True
            hallu += bad
            for k in stage:
                if tm.get(k): stage[k].append(tm[k])           # không có gen_tok (canned / kho chuyện) -> bỏ qua, không tính 0
            stage["wall_ms"].append(r["wall_ms"])
            rows.append({"text": text, "category": cat, "ok_category": ok_cat, "ok_fact": ok_fact, "rag_hit": hit, "hallucination": bad,
                         "reply": reply, **{k: tm.get(k) for k in ("classify_ms", "retrieve_ms", "llm_ms", "total_ms", "gen_tok", "gen_tps")}})
            mark = "OK " if ok_cat and ok_fact is not False and not bad else "BAD"
            extra = ("" if ok_fact is None else (" fact✓" if ok_fact else " fact✗")) + ("" if hit is None else ("" if hit else " RAG-miss")) + (" BỊA" if bad else "")
            tps = f"{tm['gen_tps']:5.1f} tok/s" if tm.get("gen_tps") else "           "
            print(f"  {mark} {cat:<12} {tm.get('total_ms',0):5d} ms {tps}{extra:<16}| {text[:48]}")
            if verbose or mark == "BAD": print(f"        -> {reply[:130]}")
    n = len(rows)
    out = {"n": n, "category_acc": round(cat_ok / n, 4), "fact_acc": round(fact_ok / fact_n, 4) if fact_n else None, "fact_n": fact_n,
           "rag_hit_rate": round(rag_hit / rag_n, 4) if rag_n else None, "hallucinations": hallu,
           "stages_ms": {k: summ(v) for k, v in stage.items() if k.endswith("_ms")},
           "gen_tps": summ(stage["gen_tps"]), "prompt_tok": summ(stage["prompt_tok"]), "gen_tok": summ(stage["gen_tok"]),
           "ttft_ms": summ(stage["ttft_ms"]), "first_token_ms": summ(stage["first_token_ms"]),
           "answered_total_ms": summ([r["total_ms"] for r in rows if r["llm_ms"]]), "rows": rows}
    s = out["stages_ms"]
    print(f"  -> đúng nhãn {out['category_acc']:.1%}  đúng sự kiện {fact_ok}/{fact_n}  RAG lấy đúng đoạn {f'{rag_hit}/{rag_n}' if rag_n else 'n/a (kho nằm trong prefix)'}  bịa {hallu}")
    print(f"     classify {s['classify_ms'].get('mean',0):.0f} ms | retrieve {s['retrieve_ms'].get('mean',0):.0f} ms | llm {s['llm_ms'].get('mean',0):.0f} ms "
          f"| tổng (câu có LLM) TB {out['answered_total_ms'].get('mean',0):.0f} ms, p95 {out['answered_total_ms'].get('p95',0):.0f} ms")
    print(f"     sinh {out['gen_tps'].get('mean',0):.1f} tok/s (p50 {out['gen_tps'].get('p50',0):.1f}) | prompt TB {out['prompt_tok'].get('mean',0):.0f} tok | trả lời TB {out['gen_tok'].get('mean',0):.0f} tok")
    print(f"     TTFT LLM TB {out['ttft_ms'].get('mean',0):.0f} ms (p95 {out['ttft_ms'].get('p95',0):.0f}) | token đầu tính từ lúc nhận câu TB {out['first_token_ms'].get('mean',0):.0f} ms (p95 {out['first_token_ms'].get('p95',0):.0f})")
    return out


def bench_tts(rounds):
    print("\n=== TTS (Piper) ===")
    texts = ["Xin chào anh chị, tôi là IVASTBOT, robot lễ tân của Viện Vật lý.",
             "Viện Vật lý được thành lập ngày 05/02/1969, trụ sở tại số 10 Đào Tấn, Hà Nội.",
             "Thầy Tiến là Trưởng phòng Phòng Tự động hóa các thí nghiệm vật lý của Viện Vật lý ạ. Anh chị cần tôi hỗ trợ gì thêm không ạ?"]
    tts_wav(texts[0])
    lat, secs, rows = [], [], []
    for _ in range(rounds):
        for t in texts:
            _, sec, ms = tts_wav(t); lat.append(ms); secs.append(sec)
            rows.append({"chars": len(t), "audio_s": round(sec, 2), "ms": round(ms)})
            print(f"  {ms:6.0f} ms -> {sec:4.1f}s audio ({len(t)} ký tự)")
    out = {"latency_ms": summ(lat), "rtf": round(sum(lat) / 1000 / sum(secs), 3),
           "ms_per_char": round(sum(lat) / sum(r["chars"] for r in rows), 2), "rows": rows}
    print(f"  -> trễ TB {out['latency_ms']['mean']:.0f} ms | RTF {out['rtf']} (1 giây audio mất {out['rtf']:.2f} s) | {out['ms_per_char']} ms/ký tự")
    return out


def bench_e2e(rounds):
    print("\n=== E2E: wav -> STT -> CHAT -> TTS (một khách, nhiều lượt) ===")
    rows = []
    for rnd in range(rounds):
        sid = f"bench_e2e{rnd}"
        for q in E2E_TURNS:
            wav, in_s, _ = tts_wav(q)
            t0 = time.perf_counter()
            hyp, stt_ms = stt(wav)
            r = chat(hyp, sid, debug=False); chat_ms = r["wall_ms"]
            _, out_s, tts_ms = tts_wav(r["reply"])
            total = (time.perf_counter() - t0) * 1000
            rows.append({"said": q, "heard": hyp, "reply": r["reply"], "category": r["category"], "stt_ms": round(stt_ms), "chat_ms": chat_ms,
                         "tts_ms": round(tts_ms), "total_ms": round(total), "in_audio_s": round(in_s, 2), "out_audio_s": round(out_s, 2)})
            print(f"  {total:6.0f} ms  (stt {stt_ms:4.0f} + chat {chat_ms:5d} + tts {tts_ms:4.0f}) | {q[:32]:<32} -> {r['reply'][:50]}")
    tot = [r["total_ms"] for r in rows]
    out = {"n": len(rows), "delay_ms": summ(tot), "stt_ms": summ([r["stt_ms"] for r in rows]), "chat_ms": summ([r["chat_ms"] for r in rows]),
           "tts_ms": summ([r["tts_ms"] for r in rows]), "rows": rows}
    print(f"  -> khách nói xong -> robot bắt đầu nói: TB {out['delay_ms']['mean']:.0f} ms, p95 {out['delay_ms']['p95']:.0f} ms, max {out['delay_ms']['max']:.0f} ms")
    return out


# ---------------- điều phối ----------------
def server_info():
    h = requests.get(f"{AI}/health", timeout=10).json()
    try: h["models"] = requests.post(f"{AI}/reload", timeout=120).json().get("models")
    except Exception: pass
    try: h["power"] = subprocess.run(["cat", "/sys/devices/virtual/thermal/thermal_zone0/temp"], capture_output=True, text=True).stdout.strip()
    except Exception: pass
    return h

def set_llm(model):
    """Đổi llm.model trong models.yaml + /reload. Trả về nội dung file cũ để khôi phục."""
    old = open(MODELS_YAML, encoding="utf-8").read()
    new = re.sub(r"(?m)^(llm:\n  model:) .*$", lambda m: f"{m.group(1)} {model}", old, count=1)
    if new == old: raise SystemExit("không tìm thấy 'llm:\\n  model:' trong models.yaml")
    open(MODELS_YAML, "w", encoding="utf-8").write(new)
    r = requests.post(f"{AI}/reload", timeout=120).json()
    return old, r.get("missing_models", [])

def run_all(a):
    rep = {"ts": time.strftime("%Y-%m-%d %H:%M:%S"), "server": server_info(), "rounds": a.n}
    print(f"[server] llm {rep['server'].get('llm')} | classifier {rep['server'].get('classifier')} | stt {rep['server'].get('stt')} | tts {rep['server'].get('tts')}")
    stages = a.stage.split(",") if a.stage != "all" else ["stt", "chat", "tts", "e2e"]
    t0 = time.time()
    if "stt" in stages: rep["stt"] = bench_stt(a.n, a.wav)
    if "chat" in stages: rep["chat"] = bench_chat(a.n, a.v)
    if "tts" in stages: rep["tts"] = bench_tts(a.n)
    if "e2e" in stages: rep["e2e"] = bench_e2e(a.n)
    rep["seconds"] = round(time.time() - t0)
    return rep

KEY = [("stt", "wer", "STT WER", "%"), ("stt", "latency_ms.mean", "STT trễ TB", "ms"),
       ("chat", "category_acc", "Đúng nhãn", "%"), ("chat", "fact_acc", "Đúng sự kiện", "%"), ("chat", "rag_hit_rate", "RAG đúng đoạn", "%"),
       ("chat", "hallucinations", "Bịa", ""), ("chat", "answered_total_ms.mean", "Chat trễ TB", "ms"), ("chat", "answered_total_ms.p95", "Chat trễ p95", "ms"),
       ("chat", "gen_tps.mean", "Sinh", "tok/s"), ("chat", "ttft_ms.mean", "TTFT LLM", "ms"), ("chat", "first_token_ms.p95", "Token đầu p95", "ms"), ("tts", "rtf", "TTS RTF", ""), ("e2e", "delay_ms.mean", "E2E trễ TB", "ms"), ("e2e", "delay_ms.p95", "E2E trễ p95", "ms")]

def get(rep, sec, path):
    v = rep.get(sec) or {}
    for k in path.split("."):
        v = v.get(k) if isinstance(v, dict) else None
        if v is None: return None
    return v

def fmt(v, unit):
    if v is None: return "   -  "
    return f"{v*100:5.1f}%" if unit == "%" else f"{v:6.0f}" if unit == "ms" else f"{v:6.1f}" if unit == "tok/s" else f"{v:6.3g}"

def summary_table(reps, labels):
    print("\n===== TÓM TẮT =====")
    print(f"{'':<16}" + "".join(f"{l:>22}" for l in labels))
    for sec, path, name, unit in KEY:
        vals = [get(r, sec, path) for r in reps]
        if all(v is None for v in vals): continue
        line = f"{name:<16}" + "".join(f"{fmt(v, unit):>16} {'' if unit == '%' else unit:<5}" for v in vals)
        print(line)

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stage", default="all", help="stt,chat,tts,e2e (mặc định all)")
    ap.add_argument("-n", type=int, default=1, help="số vòng lặp mỗi tầng")
    ap.add_argument("--wav", help="thư mục ghi âm thật cho STT (x.wav + x.txt)")
    ap.add_argument("--llm", help="quét model, cách nhau dấu phẩy (sửa models.yaml tạm thời)")
    ap.add_argument("--compare", action="store_true", help="so với file bench-*.json gần nhất")
    ap.add_argument("-v", action="store_true", help="in cả câu trả lời")
    a = ap.parse_args()
    os.makedirs(LOG_DIR, exist_ok=True)
    prev = sorted(glob.glob(os.path.join(LOG_DIR, "bench-*.json")))
    reps, labels = [], []
    if a.llm:
        orig = None
        try:
            for m in [x.strip() for x in a.llm.split(",") if x.strip()]:
                old, missing = set_llm(m); orig = orig or old
                if missing: print(f"\n##### {m}: CHƯA CÓ (ollama pull {m}) -> bỏ qua"); continue
                print(f"\n##### LLM = {m}")
                r = run_all(a); r["llm_sweep"] = m; reps.append(r); labels.append(m)
        finally:
            if orig is not None:
                open(MODELS_YAML, "w", encoding="utf-8").write(orig); requests.post(f"{AI}/reload", timeout=120)
                print("[models.yaml đã khôi phục]")
    else:
        reps.append(run_all(a)); labels.append("lần này")
    for r in reps:
        fn = os.path.join(LOG_DIR, time.strftime("bench-%Y%m%d-%H%M%S") + (f"-{r['llm_sweep'].replace(':','_')}" if r.get("llm_sweep") else "") + ".json")
        json.dump(r, open(fn, "w", encoding="utf-8"), ensure_ascii=False, indent=1); time.sleep(1)
        print(f"[lưu] {fn}")
    if a.compare and prev:
        old = json.load(open(prev[-1], encoding="utf-8")); reps.insert(0, old); labels.insert(0, f"trước ({old['ts'][5:16]})")
    summary_table(reps, labels)


if __name__ == "__main__":
    main()
