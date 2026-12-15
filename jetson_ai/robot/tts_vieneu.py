#!/usr/bin/env python3
"""
Dịch vụ TTS VieNeu-TTS v3 Turbo (48 kHz, đọc được cả tiếng Việt lẫn tiếng Anh trong cùng một câu).

Chạy trong venv RIÊNG (~/ai/venvs-vieneu) để không đụng vào thư viện của robot-ai:
    systemd robot-tts.service   ·   nghe ở 127.0.0.1:8002

  POST /tts     {"text","voice"}     -> WAV 48k (cả câu)
  POST /stream  {"text","voice"}     -> NDJSON từng mảnh {"pcm": base64 int16 48k}  (mảnh đầu ~300 ms)
  GET  /voices                       -> danh sách giọng có sẵn
  GET  /health
Model: ~/ai/models/vieneu (onnx int8 + codec), tải sẵn nên KHÔNG cần mạng.
"""
import base64, io, json, os, threading, time
import numpy as np, soundfile as sf
from pathlib import Path
from fastapi import FastAPI, Request
from fastapi.responses import Response, StreamingResponse

ROOT = Path(os.environ.get("VIENEU_DIR", os.path.expanduser("~/ai/models/vieneu")))
VOICE = os.environ.get("VIENEU_VOICE", "Ngọc Huyền")   # Nữ · Bắc · giọng đọc tự nhiên (xem GET /voices)
THREADS = int(os.environ.get("VIENEU_THREADS", "8"))
SR = 48000

import vieneu._v3_turbo_engine.onnx_runtime_lite as _L      # ORT 1.30 chặn file .data nằm ngoài thư mục model
_orig = _L.OnnxV3LiteEngine._fetch                          # -> trỏ thẳng vào thư mục đã tải sẵn
_L.OnnxV3LiteEngine._fetch = lambda self, repo, files, sub: ROOT / "codec" if "MOSS" in repo else _orig(self, repo, files, sub)
from vieneu import Vieneu

app = FastAPI()
lock = threading.Lock()                                     # 1 phiên ONNX, không gọi song song
t0 = time.perf_counter()
tts = Vieneu(onnx_dir=str(ROOT / "onnx"), precision="int8", threads=THREADS)
try:
    tts.save_voices(str(ROOT / "voices")) if False else None
except Exception:
    pass
print(f"[vieneu] nạp xong sau {time.perf_counter()-t0:.1f}s, giọng mặc định {VOICE}", flush=True)


def _pcm(a):
    a = np.asarray(a).squeeze().astype(np.float32)
    return (np.clip(a, -1, 1) * 32767).astype(np.int16)


@app.get("/health")
def health(): return {"ok": True, "engine": "vieneu-v3-turbo-int8", "sample_rate": SR, "voice": VOICE}

@app.get("/voices")
def voices():
    try: return {"voices": [{"id": v[0], "label": v[1]} for v in tts.list_preset_voices()]}
    except Exception as e: return {"error": str(e)}

@app.post("/tts")
async def tts_full(req: Request):
    j = await req.json()
    with lock:
        a = tts.infer(j["text"], voice=j.get("voice") or VOICE)
    buf = io.BytesIO(); sf.write(buf, _pcm(a), SR, format="WAV", subtype="PCM_16")
    return Response(content=buf.getvalue(), media_type="audio/wav")

@app.post("/stream")
async def tts_stream(req: Request):
    j = await req.json(); text = j["text"]; voice = j.get("voice") or VOICE
    def gen():
        t = time.perf_counter()
        with lock:
            for i, ch in enumerate(tts.infer_stream(text, voice=voice)):
                yield json.dumps({"i": i, "ms": round((time.perf_counter() - t) * 1000),
                                  "pcm": base64.b64encode(_pcm(ch).tobytes()).decode()}) + "\n"
        yield json.dumps({"done": True, "ms": round((time.perf_counter() - t) * 1000)}) + "\n"
    return StreamingResponse(gen(), media_type="application/x-ndjson",
                             headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})
