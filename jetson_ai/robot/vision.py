#!/usr/bin/env python3
"""
Module thị giác cho robot lễ tân: camera -> phát hiện mặt (SCRFD) -> embedding (ArcFace) -> Attention/Gallery
-> gửi trạng thái & sự kiện lock/unlock sang robot-ai.service (http://127.0.0.1:8000).

  python vision.py                      # camera mặc định (tự dò /dev/video*, hoặc CSI)
  python vision.py --source 2           # /dev/video2
  python vision.py --source clip.mp4    # test bằng video
  python vision.py --source csi         # camera CSI qua nvarguscamerasrc
  python vision.py --dry --verbose      # không gửi sang server, in ra màn hình

Riêng tư: không lưu khung hình, không ghi embedding ra đĩa; gallery chỉ trong RAM, tự quên sau TTL.
"""
import argparse, glob, os, sys, time, json, threading, uuid
import numpy as np, cv2, requests
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vision_logic import Face, Gallery, Attention
from models import M

AI_URL = os.environ.get("AI_URL", "http://127.0.0.1:8000")


def open_source(src, width, height):
    if src == "csi":
        gst = (f"nvarguscamerasrc ! video/x-raw(memory:NVMM),width={width},height={height},framerate=30/1 ! "
               "nvvidconv ! video/x-raw,format=BGRx ! videoconvert ! video/x-raw,format=BGR ! appsink drop=1")
        return cv2.VideoCapture(gst, cv2.CAP_GSTREAMER)
    if src is None or src == "auto":
        for dev in sorted(glob.glob("/dev/video*")):
            cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
            if cap.isOpened():
                ok, _ = cap.read()
                if ok: print(f"[cam] using {dev}"); src = dev; break
            cap.release()
        else:
            sys.exit("[cam] không tìm thấy camera USB (/dev/video*). Cắm camera hoặc dùng --source file.mp4 / csi")
    if str(src).isdigit(): src = int(src)
    cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if isinstance(src, int) or str(src).startswith("/dev/") else cv2.VideoCapture(src)
    if isinstance(src, int) or str(src).startswith("/dev/"):
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


class Detector:
    def __init__(self, pack="buffalo_s", det_size=416, ctx_id=-1):
        from insightface.app import FaceAnalysis
        self.app = FaceAnalysis(name=pack, allowed_modules=["detection", "recognition"],
                                providers=["CPUExecutionProvider"])
        self.app.prepare(ctx_id=ctx_id, det_size=(det_size, det_size))
        self.rec = self.app.models.get("recognition")
        self.det = self.app.models["detection"]

    def detect(self, frame, embed_min_h=0.08, max_embed=2):
        H, W = frame.shape[:2]
        bboxes, kpss = self.det.detect(frame, max_num=0, metric="default")
        faces = []
        for i in range(bboxes.shape[0]):
            x1, y1, x2, y2, sc = bboxes[i]
            kps = kpss[i] if kpss is not None else None
            f = Face((x1 / W, y1 / H, x2 / W, y2 / H), kps=(kps / [W, H]) if kps is not None else None, score=float(sc))
            f._kps_px = kps; faces.append(f)
        # chỉ embed vài mặt lớn nhất (ứng viên nói chuyện) để tiết kiệm CPU
        big = sorted([f for f in faces if f.h >= embed_min_h], key=lambda f: -f.area)[:max_embed]
        for f in big:
            if f._kps_px is not None and self.rec is not None:
                from insightface.utils import face_align
                aimg = face_align.norm_crop(frame, landmark=f._kps_px, image_size=self.rec.input_size[0])
                f.emb = self.rec.get_feat(aimg).flatten()
        return faces


class Reporter:
    """Gửi state (throttle) và events (ngay) sang ai_server; im lặng nếu server chưa lên."""
    def __init__(self, url, dry=False, state_hz=5):
        self.url, self.dry, self.period = url, dry, 1.0 / state_hz
        self.last_state_t = 0.0; self.ok = True

    def _post(self, path, data):
        if self.dry: return
        try:
            requests.post(f"{self.url}{path}", json=data, timeout=2); self.ok = True
        except Exception:
            if self.ok: print(f"[report] không kết nối được {self.url} (sẽ thử lại)")
            self.ok = False

    def state(self, st, force=False):
        now = time.time()
        if force or now - self.last_state_t >= self.period:
            self.last_state_t = now; self._post("/vision/state", st)

    def event(self, ev):
        """Sự kiện quan trọng: thử lại 3 lần (server có thể bận vài trăm ms)."""
        if self.dry: return
        for _ in range(3):
            try:
                requests.post(f"{self.url}/vision/event", json=ev, timeout=3); self.ok = True; return
            except Exception:
                time.sleep(0.3)
        print(f"[report] MẤT sự kiện {ev.get('type')} (server sẽ tự đồng bộ qua /vision/state)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default=os.environ.get("CAM_SOURCE", "auto"))
    ap.add_argument("--width", type=int, default=1280); ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=float, default=8, help="tốc độ xử lý mục tiêu")
    ap.add_argument("--det-size", type=int, default=M["vision"]["det_size"]); ap.add_argument("--pack", default=M["vision"]["pack"])
    ap.add_argument("--flip", action="store_true", help="lật ngang (camera gương)")
    ap.add_argument("--min-face-h", type=float, default=0.10, help="mặt cao >= tỉ lệ này của khung mới coi là đứng gần")
    ap.add_argument("--grace", type=float, default=4.0); ap.add_argument("--engage", type=float, default=1.0)
    ap.add_argument("--match", type=float, default=0.55, help="ngưỡng cosine nhận lại người cũ (cao = khắt khe)")
    ap.add_argument("--ttl", type=int, default=1800)
    ap.add_argument("--dry", action="store_true"); ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--realtime", action="store_true", help="với video file: chạy theo thời gian thật")
    ap.add_argument("--loop", type=int, default=1, help="với video file: phát lại N lần (test nhận diện lại)")
    a = ap.parse_args()

    det = Detector(a.pack, a.det_size, M["vision"]["ctx_id"])
    run_tag = uuid.uuid4().hex[:4]            # id người = <run>_<n>: không trùng id giữa các lần khởi động vision
    gallery = Gallery(ttl_sec=a.ttl, match_thresh=a.match, prefix=f"{run_tag}_")
    att = Attention(min_face_h=a.min_face_h, grace_sec=a.grace, engage_sec=a.engage)
    rep = Reporter(AI_URL, dry=a.dry)
    cap = open_source(a.source, a.width, a.height)
    if not cap.isOpened(): sys.exit(f"[cam] không mở được nguồn {a.source}")
    is_file = isinstance(a.source, str) and os.path.isfile(a.source)
    src_fps = cap.get(cv2.CAP_PROP_FPS) or 30
    step = max(1, int(round(src_fps / a.fps))) if is_file else 1
    print(f"[vision] source={a.source} src_fps={src_fps:.0f} step={step} det={a.det_size} pack={a.pack} dry={a.dry}")

    n = 0; t_last = 0.0; times = []; last_state = None; vt = 0.0; loops = 0; t_base = 1000.0
    while True:
        ok, frame = cap.read()
        if not ok:
            if is_file:
                loops += 1
                if loops >= a.loop: break
                t_base += n / src_fps + 30; n = 0; cap.release(); cap = open_source(a.source, a.width, a.height)
                print(f"[vision] ---- phát lại lần {loops+1} (gallery giữ nguyên, +30s) ----"); continue
            time.sleep(0.05); continue
        n += 1
        if is_file:
            vt = n / src_fps
            if n % step: continue
            now = t_base + vt                      # đồng hồ theo video (để test không phụ thuộc tốc độ xử lý)
        else:
            now = time.time()
            if now - t_last < 1.0 / a.fps: continue
            t_last = now
        if a.flip: frame = cv2.flip(frame, 1)
        t0 = time.perf_counter()
        faces = det.detect(frame, embed_min_h=a.min_face_h * 0.8)
        gallery.clock = lambda now=now: now; att.clock = gallery.clock
        st, events = att.update(faces, gallery, now)
        times.append(time.perf_counter() - t0)
        st["ts"] = now; st["gallery"] = len(gallery.people)
        for ev in events:
            ev["ts"] = now; rep.event(ev)
            print(f"[{vt:6.1f}s] EVENT {json.dumps(ev, ensure_ascii=False)}")
        changed = last_state is None or st["locked"] != last_state["locked"] or st["person_id"] != last_state["person_id"]
        rep.state(st, force=changed); last_state = st
        if a.verbose and n % (step * 8) == 0:
            print(f"[{vt:6.1f}s] faces={st['n_faces']} cand={st['n_candidates']} locked={st['person_id']} "
                  f"face_h={st['face_h'] and round(st['face_h'],2)} gallery={st['gallery']} {np.mean(times[-8:])*1000:.0f} ms/frame")
        if is_file and a.realtime: time.sleep(step / src_fps)
    if times:
        print(f"[vision] done. {len(times)} frames, mean {np.mean(times)*1000:.0f} ms/frame, gallery={len(gallery.people)}")


if __name__ == "__main__":
    main()
