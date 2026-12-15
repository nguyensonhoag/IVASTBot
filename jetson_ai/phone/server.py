#!/usr/bin/env python3
"""
Trang NÚT BẤM ĐỂ NÓI cho robot (robot-phone.service, HTTPS :8443).

  điện thoại / laptop / màn hình robot  --bấm-->  trang này  -->  robot-mic (127.0.0.1:8003)
                                                                   mic ReSpeaker nghe -> robot trả lời ra LOA CỦA ROBOT
Trang chỉ là cái nút + hiện nội dung hội thoại; không thu tiếng qua điện thoại nữa (bỏ 6/10/2026, chỉ dùng mic chính).
Chạy:  systemd robot-phone.service   (hoặc: aiphone)      Mở: https://<IP-Jetson>:8443/
"""
import argparse, os, subprocess
import requests
from fastapi import FastAPI, Request
from fastapi.responses import FileResponse, JSONResponse

HERE = os.path.dirname(os.path.abspath(__file__))
AI_URL = os.environ.get("AI_URL", "http://127.0.0.1:8000")
MIC_URL = os.environ.get("MIC_URL", "http://127.0.0.1:8003")       # dịch vụ robot-mic
FACE_URL = os.environ.get("FACE_URL", "http://127.0.0.1:8010")     # mặt robot (ivastbot.sh) -> chat chữ + phụ đề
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


@app.get("/")
def index(): return FileResponse(os.path.join(HERE, "index.html"))

@app.get("/api/health")
def health():
    try: return requests.get(f"{AI_URL}/health", timeout=5).json()
    except Exception as e: return JSONResponse({"ok": False, "error": str(e)}, 503)

@app.get("/api/mic/state")
def mic_state():
    try: return requests.get(f"{MIC_URL}/state", timeout=2).json()
    except Exception as e: return JSONResponse({"phase": "off", "error": str(e)}, 503)

@app.post("/api/mic/{cmd}")
def mic_cmd(cmd: str):
    if cmd not in ("listen", "stop", "toggle"): return JSONResponse({"error": "lệnh lạ"}, 400)
    try: return requests.post(f"{MIC_URL}/{cmd}", timeout=2).json()
    except Exception as e: return JSONResponse({"phase": "off", "error": str(e)}, 503)

@app.post("/api/chat")
async def chat(req: Request):
    """Gõ chữ thay cho nói: -> mặt robot -> ivastbot_voice /heard (đi đúng đường như câu nói, trả lời ra loa robot)."""
    try: return requests.post(f"{FACE_URL}/chat", json=await req.json(), timeout=5).json()
    except Exception as e: return JSONResponse({"ok": False, "error": f"chưa chạy ivastbot.sh? ({e})"}, 503)

@app.get("/api/face/state")
def face_state():
    try: return requests.get(f"{FACE_URL}/state", timeout=2).json()
    except Exception as e: return JSONResponse({"lines": [], "error": str(e)}, 503)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=int(os.environ.get("PHONE_PORT", 8443)))
    ap.add_argument("--http", action="store_true", help="không dùng HTTPS")
    a = ap.parse_args()
    import uvicorn
    proto, kw = "http", {}
    if not a.http:
        crt, key = ensure_cert(); proto, kw = "https", {"ssl_certfile": crt, "ssl_keyfile": key}
    print("\n  Nút bấm để nói (mở trên điện thoại / laptop / màn hình robot, cùng mạng):")
    for i in ips(): print(f"     {proto}://{i}:{a.port}/")
    uvicorn.run(app, host="0.0.0.0", port=a.port, log_level="warning", **kw)
