#!/usr/bin/env python3
"""
Mặt robot IVASTBOT 2.0 (chạy trên Jetson, mở bằng Firefox kiosk trên màn robot).

  GET  /            face.html
  GET  /events      SSE: trạng thái mặt mỗi khi đổi (+ nhịp giữ kết nối)
  GET  /state       trạng thái hiện tại (JSON) + vài dòng hội thoại gần nhất
  POST /face        {"emotion": "happy", "ms": 2500}            biểu cảm tạm thời
                    {"sticky": "guiding", "label": "→ Phòng PLC"} giữ tới khi {"sticky": null}
                    {"say": "..."} / {"heard": "..."}            phụ đề (robot nói / khách nói)
  POST /chat        {"text": "..."}  gõ chữ thay cho nói -> ivastbot_voice :8004/heard

Phụ đề do ivastbot_voice gửi (say/heard). Tự đọc: mic_loop :8003/state (idle/listening/thinking/speaking, loa đang phát),
        robot-ai :8000/vision/state (có người, vị trí khuôn mặt -> hướng nhìn).
Ưu tiên: biểu cảm tạm thời > sticky (dẫn đường / đang di chuyển) > hội thoại > camera > idle/sleepy.
Chạy:  ~/ai/bin/python ~/ai/face/face_server.py [--port 8010]
"""
import argparse, asyncio, json, os, threading, time

import requests
from fastapi import FastAPI, Request
from fastapi.responses import FileResponse, JSONResponse, StreamingResponse

HERE = os.path.dirname(os.path.abspath(__file__))
AI_URL = os.environ.get("AI_URL", "http://127.0.0.1:8000")
MIC_URL = os.environ.get("MIC_URL", "http://127.0.0.1:8003")
VOICE_URL = os.environ.get("VOICE_URL", "http://127.0.0.1:8004")
CAM_W = float(os.environ.get("FACE_CAM_W", 1280))
SLEEP_SEC = float(os.environ.get("FACE_SLEEP_SEC", 150))      # im lặng + không ai trước camera -> buồn ngủ
EMOTIONS = {"idle", "sleepy", "listening", "thinking", "speaking", "happy", "laugh", "love", "sorry",
            "confused", "stern", "annoyed", "surprised", "guiding", "moving", "arrived"}

app = FastAPI()


class Face:
    def __init__(self):
        self.lock = threading.Lock()
        self.cond_version = 0
        self.flash = None            # (emotion, until, label)
        self.sticky = None           # (emotion, label)
        self.phase, self.playing, self.mic_ok = "idle", False, False
        self.person, self.gaze, self.vision_ok = False, None, False
        self.last_activity = time.time()
        self.lines = []              # [{"who": "robot"|"khach", "text", "t"}]
        self.mode = os.environ.get("IVASTBOT_MODE", "")
        self.out = {}

    def compute(self):
        now = time.time()
        if self.flash and now > self.flash[1]: self.flash = None
        label = ""
        if self.flash:
            emo, label = self.flash[0], self.flash[2]
        elif self.sticky:
            emo, label = self.sticky
        elif self.phase in ("listening", "thinking", "speaking"):
            emo = self.phase
        elif self.playing:
            emo = "speaking"
        elif not self.person and now - self.last_activity > SLEEP_SEC:
            emo = "sleepy"
        else:
            emo = "idle"
        cap = [l for l in self.lines if now - l["t"] < 12][-2:]
        return {"emotion": emo, "label": label,
                "talking": bool(self.playing or self.phase == "speaking"),
                "listening": self.phase == "listening",
                "person": self.person, "gaze": self.gaze,
                "mic": self.mic_ok, "camera": self.vision_ok, "mode": self.mode,
                "captions": [{"who": l["who"], "text": l["text"]} for l in cap]}

    def add_line(self, who, text):
        """Trong lock. Câu robot nói dần (mỗi lần dài thêm) -> cập nhật dòng cuối thay vì thêm dòng."""
        now = time.time()
        if self.lines and self.lines[-1]["who"] == who and who == "robot" and text.startswith(self.lines[-1]["text"]) \
                and now - self.lines[-1]["t"] < 30:
            self.lines[-1].update(text=text, t=now)
        else:
            self.lines.append({"who": who, "text": text, "t": now}); self.lines = self.lines[-20:]

    def touch(self):
        """Gọi trong lock khi có gì thay đổi."""
        self.last_activity = time.time()

    def publish(self):
        with self.lock:
            out = self.compute()
            if out != self.out:
                self.out = out; self.cond_version += 1


face = Face()


def poll_loop():
    s = requests.Session()
    last_lock_pid = None
    while True:
        try:
            st = s.get(f"{MIC_URL}/state", timeout=0.4).json()
            with face.lock:
                ph, pl = st.get("phase", "idle"), bool(st.get("playing"))
                if (ph, pl) != (face.phase, face.playing): face.touch()
                face.phase, face.playing, face.mic_ok = ph, pl, True
        except Exception:                                   # chưa có ReSpeaker -> robot-mic chưa mở cổng
            with face.lock: face.mic_ok = False; face.playing = False; face.phase = "idle"
        try:
            v = s.get(f"{AI_URL}/vision/state", timeout=0.4).json()
            with face.lock:
                face.vision_ok = not v.get("stale", True)
                person = bool(face.vision_ok and v.get("locked") and v.get("visible", True))
                cx = v.get("cx")
                face.gaze = None if not person or cx is None else max(-1.0, min(1.0, (cx / (1.0 if cx <= 1 else CAM_W)) * 2 - 1))
                pid = v.get("person_id") if person else None
                if pid and pid != last_lock_pid:            # người mới đứng trước robot -> mừng
                    face.flash = ("happy", time.time() + 2.2, ""); face.touch()
                last_lock_pid = pid
                if person: face.touch()
                face.person = person
        except Exception:
            with face.lock: face.vision_ok = False; face.person = False; face.gaze = None
        face.publish()
        time.sleep(0.15)


@app.get("/")
def index(): return FileResponse(os.path.join(HERE, "face.html"), headers={"Cache-Control": "no-store"})


@app.get("/state")
def state():
    with face.lock:
        return dict(face.compute(), perf=getattr(face, "perf", None), lines=[{"who": l["who"], "text": l["text"]} for l in face.lines[-10:]])


@app.post("/face")
async def set_face(req: Request):
    j = await req.json()
    now = time.time()
    with face.lock:
        if "sticky" in j:
            face.sticky = (j["sticky"], j.get("label", "")) if j["sticky"] in EMOTIONS else None
        if j.get("emotion") in EMOTIONS:
            face.flash = (j["emotion"], now + max(0.3, min(30.0, float(j.get("ms", 2500)) / 1000)), j.get("label", ""))
        elif j.get("emotion") is None and "emotion" in j:
            face.flash = None
        for who, key in (("robot", "say"), ("khach", "heard")):
            if j.get(key): face.add_line(who, j[key])
        if j.get("mode") is not None: face.mode = j["mode"]
        face.touch()
    face.publish()
    return {"ok": True}


@app.post("/perf")
async def perf(req: Request):
    """Trang mặt tự báo FPS mỗi vài giây (để biết màn có giật không)."""
    face.perf = dict(await req.json(), t=time.time()); return {"ok": True}


@app.post("/chat")
async def chat(req: Request):
    text = ((await req.json()).get("text") or "").strip()
    if not text: return JSONResponse({"ok": False, "error": "trống"}, 400)
    try:                                                    # phụ đề câu khách do ivastbot_voice gửi lại (heard)
        r = await asyncio.to_thread(requests.post, f"{VOICE_URL}/heard", json={"text": text}, timeout=3)
        return r.json()
    except Exception as e:
        return JSONResponse({"ok": False, "error": f"ivastbot_voice chưa chạy ({e})"}, 503)


@app.get("/events")
async def events(req: Request):
    async def gen():
        seen = -1; last = 0.0
        while not await req.is_disconnected():
            if face.cond_version != seen:
                seen = face.cond_version; last = time.time()
                yield f"data: {json.dumps(face.out, ensure_ascii=False)}\n\n"
            elif time.time() - last > 10:
                last = time.time(); yield ": ping\n\n"
            await asyncio.sleep(0.05)
    return StreamingResponse(gen(), media_type="text/event-stream", headers={"Cache-Control": "no-store"})


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=int(os.environ.get("FACE_PORT", 8010)))
    ap.add_argument("--host", default="0.0.0.0")
    a = ap.parse_args()
    face.publish()
    threading.Thread(target=poll_loop, daemon=True).start()
    import uvicorn
    print(f"[face] http://localhost:{a.port}/   (POST /face, /chat; SSE /events)")
    uvicorn.run(app, host=a.host, port=a.port, log_level="warning")
