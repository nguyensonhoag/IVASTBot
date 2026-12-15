#!/usr/bin/env python3
"""
Chạy bản nhẹ trên laptop: bật robot-ai (STT/LLM/TTS) rồi mở trang web dùng MIC + LOA CỦA LAPTOP.

    python run.py                 -> http://localhost:8080
    python run.py --no-llm        -> chỉ thử STT/TTS, không cần Ollama
    python run.py --lan           -> cho máy khác trong mạng vào (HTTPS 8443, chứng chỉ tự ký)

Lần chạy đầu tải model STT (~500 MB) nên lâu; các lần sau ~15 s.
"""
import argparse, os, subprocess, sys, time, threading, webbrowser
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT, PHONE = os.path.join(HERE, "robot"), os.path.join(HERE, "phone")

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=8080)
ap.add_argument("--ai-port", type=int, default=8000)
ap.add_argument("--lan", action="store_true", help="mở cho điện thoại/máy khác (HTTPS + chứng chỉ tự ký)")
ap.add_argument("--no-llm", action="store_true", help="không gọi LLM (chỉ thử STT + TTS)")
ap.add_argument("--no-browser", action="store_true")
a = ap.parse_args()

env = dict(os.environ)
env["PYTHONPATH"] = ROBOT + os.pathsep + env.get("PYTHONPATH", "")
env["AI_LOG_DIR"] = os.path.join(HERE, "logs")
env["PYTHONUTF8"] = "1"                                     # Windows mặc định cp1252 -> đọc file tiếng Việt lỗi
env["AI_URL"] = f"http://127.0.0.1:{a.ai_port}"
env.setdefault("KB_DIR", os.path.join(HERE, "knowledge"))
if a.no_llm: env["OLLAMA_URL"] = "http://127.0.0.1:1"       # cố tình hỏng -> bỏ qua LLM, STT/TTS vẫn chạy

print("[1/2] bật robot-ai (nạp Whisper + Piper, lần đầu tải model ~500 MB)...")
ai = subprocess.Popen([sys.executable, "-m", "uvicorn", "ai_server:app", "--host", "127.0.0.1",
                       "--port", str(a.ai_port), "--log-level", "warning"], cwd=ROBOT, env=env)
url = f"{env['AI_URL']}/health"
for i in range(600):
    if ai.poll() is not None: sys.exit("robot-ai thoát sớm – xem lỗi ở trên")
    try:
        urllib.request.urlopen(url, timeout=2).read(); break
    except Exception: time.sleep(1)
else: sys.exit("robot-ai không lên sau 10 phút")
print("[2/2] robot-ai sẵn sàng.")

sys.path.insert(0, PHONE)
import server as phone                                       # dùng chung trang web với bản trên Jetson
phone.AI_URL = env["AI_URL"]
import uvicorn
kw, proto, port = {}, "http", a.port
if a.lan:
    crt, key = phone.ensure_cert(); kw = {"ssl_certfile": crt, "ssl_keyfile": key}; proto, port = "https", 8443
    print("\n  Trên điện thoại (cùng WiFi), mở:")
    for i in phone.ips(): print(f"     https://{i}:{port}/    (bấm Nâng cao -> Tiếp tục)")
else:
    print(f"\n  Mở trên chính laptop này: http://localhost:{port}/")
    if not a.no_browser: threading.Timer(1.5, lambda: webbrowser.open(f"http://localhost:{port}/")).start()
print("  Ctrl+C để dừng.\n")
try:
    uvicorn.run(phone.app, host="0.0.0.0" if a.lan else "127.0.0.1", port=port, log_level="warning", **kw)
finally:
    ai.terminate()
