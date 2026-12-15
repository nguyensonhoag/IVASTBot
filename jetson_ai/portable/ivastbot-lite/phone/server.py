#!/usr/bin/env python3
"""
Thử robot bằng MIC VÀ LOA CỦA ĐIỆN THOẠI (không cần cắm mic/loa vào Jetson).

  điện thoại (trình duyệt)  --wav-->  server này (HTTPS 8443)  -->  robot-ai :8000
                            <--wav--                            <-- /stt /chat /tts

Chạy:  aiphone                      (hoặc: python ~/ai/phone/server.py)
Mở:    https://<IP-Jetson>:8443/    trên điện thoại cùng WiFi -> bấm "Chấp nhận rủi ro / Advanced -> Proceed"
       (trình duyệt chỉ cho dùng mic khi trang chạy HTTPS, nên phải có chứng chỉ tự ký)

Không đụng gì tới robot-ai.service (giữ nguyên KV cache đang nóng).
"""
import argparse, base64, io, os, socket, subprocess, sys, time
import requests
from fastapi import FastAPI, Request
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse

HERE = os.path.dirname(os.path.abspath(__file__))
AI_URL = os.environ.get("AI_URL", "http://127.0.0.1:8000")
CERT_DIR = os.path.join(HERE, "cert")
app = FastAPI()


def ips():
    out = []
    try:
        out = [x for x in subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
               if not x.startswith(("172.17.", "127."))]
    except Exception:
        pass
    return out or ["127.0.0.1"]


def ensure_cert():
    """Chứng chỉ tự ký, có sẵn mọi IP LAN trong SAN (điện thoại cần HTTPS mới cho dùng mic)."""
    os.makedirs(CERT_DIR, exist_ok=True)
    crt, key = os.path.join(CERT_DIR, "cert.pem"), os.path.join(CERT_DIR, "key.pem")
    stamp = os.path.join(CERT_DIR, "san.txt")
    san = "DNS:localhost,IP:127.0.0.1," + ",".join(f"IP:{i}" for i in ips())
    have = os.path.exists(crt) and os.path.exists(key) and os.path.exists(stamp)
    if have and open(stamp, encoding="utf-8").read() == san:          # IP không đổi -> dùng lại (khỏi phải chấp nhận lại trên điện thoại)
        return crt, key
    subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "3650",
                    "-keyout", key, "-out", crt, "-subj", "/CN=IVASTBOT", "-addext", f"subjectAltName={san}"],
                   check=True, capture_output=True)
    open(stamp, "w", encoding="utf-8").write(san)
    print(f"[phone] đã tạo chứng chỉ tự ký cho: {san}")
    return crt, key


def to_wav(data: bytes) -> bytes:
    """Điện thoại ghi bằng app riêng (m4a/webm/ogg) -> chuyển sang wav 16k mono bằng ffmpeg.
    Trang web gửi sẵn wav nên đường này chỉ dùng cho nút 'chọn file ghi âm'."""
    if data[:4] == b"RIFF":
        return data
    p = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-i", "pipe:0",
                        "-ac", "1", "-ar", "16000", "-f", "wav", "pipe:1"], input=data, capture_output=True)
    if p.returncode != 0: raise RuntimeError(p.stderr.decode()[:300])
    return p.stdout


@app.get("/")
def index(): return FileResponse(os.path.join(HERE, "index.html"))

@app.get("/api/health")
def health():
    try: return requests.get(f"{AI_URL}/health", timeout=5).json()
    except Exception as e: return JSONResponse({"ok": False, "error": str(e)}, 503)

@app.post("/api/reset")
async def reset(req: Request):
    j = await req.json()
    requests.post(f"{AI_URL}/reset", json={"session": j.get("session", "phone")}, timeout=10)
    return {"ok": True}

def _tts(text: str):
    t = time.perf_counter()
    r = requests.post(f"{AI_URL}/tts", json={"text": text}, timeout=120); r.raise_for_status()
    return r.content, round((time.perf_counter() - t) * 1000)

def _chat(text: str, session: str):
    t = time.perf_counter()
    r = requests.post(f"{AI_URL}/chat", json={"text": text, "session": session}, timeout=120); r.raise_for_status()
    return r.json(), round((time.perf_counter() - t) * 1000)

@app.post("/api/tts")
async def tts(req: Request):
    j = await req.json()
    wav, _ = _tts(j["text"])
    return Response(content=wav, media_type="audio/wav")

@app.post("/api/converse")
async def converse(req: Request):
    """Chuyển thẳng dòng NDJSON của robot-ai về điện thoại (mỗi câu một dòng, có sẵn wav) — KHÔNG đọc/ghép lại,
    để câu đầu tới tai khách ngay khi máy vừa đọc xong câu đó."""
    session = req.query_params.get("session", "phone")
    audio = to_wav(await req.body())
    def pipe():
        with requests.post(f"{AI_URL}/converse", params={"session": session}, data=audio, stream=True, timeout=180) as r:
            r.raise_for_status()
            for chunk in r.iter_content(chunk_size=None):
                if chunk: yield chunk
    return StreamingResponse(pipe(), media_type="application/x-ndjson",
                             headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})


@app.post("/api/voice")
async def voice(req: Request):
    """Một vòng: audio -> STT -> chat -> TTS. Trả về cả văn bản, số đo và wav (base64) cho điện thoại phát."""
    session = req.query_params.get("session", "phone")
    speak_jetson = req.query_params.get("jetson") == "1"
    audio = to_wav(await req.body())
    t = time.perf_counter()
    r = requests.post(f"{AI_URL}/stt", data=audio, timeout=180); r.raise_for_status()
    text = r.json()["text"]; ms_stt = round((time.perf_counter() - t) * 1000)
    if not text.strip():
        return {"stt": "", "reply": "", "ms": {"stt": ms_stt}, "empty": True}
    return _answer(text, session, speak_jetson, {"stt": ms_stt})

@app.post("/api/chat")
async def chat(req: Request):
    j = await req.json()
    return _answer(j["text"], j.get("session", "phone"), bool(j.get("jetson")), {})

def _answer(text, session, speak_jetson, ms):
    err = None
    try:
        j, ms["chat"] = _chat(text, session)
    except Exception as e:                             # không có LLM (chế độ --no-llm) -> vẫn đọc lại câu vừa nghe
        j, ms["chat"], err = {"reply": text, "category": "echo"}, 0, str(e)[:200]
    if speak_jetson:                                   # phát ở loa Jetson (khi đã cắm loa) thay vì loa điện thoại
        requests.post(f"{AI_URL}/say", json={"text": j["reply"]}, timeout=120)
        wav, ms["tts"] = b"", 0
    else:
        wav, ms["tts"] = _tts(j["reply"])
    ms["total"] = sum(ms.values())
    return {"stt": text, "reply": j["reply"], "category": j.get("category"), "blocked": j.get("blocked"), "error": err,
            "timings": j.get("timings", {}), "ms": ms, "audio": base64.b64encode(wav).decode() if wav else ""}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=int(os.environ.get("PHONE_PORT", 8443)))
    ap.add_argument("--http", action="store_true", help="không dùng HTTPS (chỉ hợp khi mở ở localhost trên chính máy này)")
    a = ap.parse_args()
    import uvicorn
    proto, kw = "http", {}
    if not a.http:
        crt, key = ensure_cert(); proto, kw = "https", {"ssl_certfile": crt, "ssl_keyfile": key}
    print(f"\n  Mở trên điện thoại (cùng WiFi với Jetson):")
    for i in ips(): print(f"     {proto}://{i}:{a.port}/")
    print(f"  Robot AI: {AI_URL}\n")
    uvicorn.run(app, host="0.0.0.0", port=a.port, log_level="warning", **kw)
