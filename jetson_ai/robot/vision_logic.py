#!/usr/bin/env python3
"""
Logic thuần (không phụ thuộc camera) cho robot lễ tân:
  - Gallery      : nhận diện lại người trong 30 phút bằng embedding khuôn mặt (RAM, tự quên theo TTL).
  - Attention    : quyết định "đang nói chuyện với ai" (LOCK) dựa trên hình học + thời gian, có hysteresis.

Đầu vào mỗi khung: list Face(bbox chuẩn hoá 0..1, kps 5 điểm tuỳ chọn, emb tuỳ chọn). Đầu ra: state + events.
Toàn bộ test được bằng track giả lập (xem test_vision.py).
"""
from dataclasses import dataclass, field
from typing import Optional
import itertools, math, time
import numpy as np


@dataclass
class Face:
    bbox: tuple                      # (x1, y1, x2, y2) chuẩn hoá theo khung 0..1
    kps: Optional[np.ndarray] = None # 5x2 chuẩn hoá: mắt trái, mắt phải, mũi, mép trái, mép phải
    emb: Optional[np.ndarray] = None # 512-d ArcFace (đã hoặc chưa chuẩn hoá)
    score: float = 1.0

    @property
    def h(self): return self.bbox[3] - self.bbox[1]
    @property
    def w(self): return self.bbox[2] - self.bbox[0]
    @property
    def cx(self): return (self.bbox[0] + self.bbox[2]) / 2
    @property
    def cy(self): return (self.bbox[1] + self.bbox[3]) / 2
    @property
    def area(self): return max(0.0, self.w) * max(0.0, self.h)

    def frontal(self) -> float:
        """1.0 = nhìn thẳng, giảm dần khi quay đầu (ước lượng yaw từ vị trí mũi giữa 2 mắt)."""
        if self.kps is None: return 1.0
        le, re_, nose = self.kps[0], self.kps[1], self.kps[2]
        eye_d = float(np.linalg.norm(re_ - le)) + 1e-6
        mid = (le + re_) / 2
        yaw = abs(float(nose[0] - mid[0])) / eye_d          # 0 = thẳng, ~0.5+ = nghiêng nhiều
        return float(max(0.0, 1.0 - yaw / 0.6))


def iou(a, b):
    ix1, iy1, ix2, iy2 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


# ============================================================ re-ID
class Gallery:
    """Bộ nhớ khuôn mặt ngắn hạn. Ngưỡng bất đối xứng: phải RẤT giống mới coi là người cũ, còn lại -> người mới.
    (Nhầm người lạ thành khách cũ tệ hơn nhiều so với quên một khách quay lại.)"""

    def __init__(self, ttl_sec=1800, match_thresh=0.55, max_embs=5, clock=time.time, prefix="p"):
        self.ttl, self.thresh, self.max_embs, self.clock, self.prefix = ttl_sec, match_thresh, max_embs, clock, prefix
        self.people: dict[str, dict] = {}
        self._ids = itertools.count(1)

    @staticmethod
    def _norm(e):
        e = np.asarray(e, dtype=np.float32); n = np.linalg.norm(e)
        return e / n if n > 0 else e

    def expire(self):
        now = self.clock()
        for pid in [p for p, d in self.people.items() if now - d["last_seen"] > self.ttl]:
            del self.people[pid]

    def match(self, emb):
        """-> (person_id, similarity) của người giống nhất hoặc (None, best_sim)."""
        self.expire()
        e = self._norm(emb); best, best_sim = None, -1.0
        for pid, d in self.people.items():
            sim = max(float(np.dot(e, x)) for x in d["embs"])
            if sim > best_sim: best, best_sim = pid, sim
        return (best, best_sim) if best_sim >= self.thresh else (None, best_sim)

    def identify(self, emb):
        """-> (person_id, seen_before). Người mới được cấp id mới."""
        pid, sim = self.match(emb)
        now = self.clock(); e = self._norm(emb)
        if pid is None:
            pid = f"{self.prefix}{next(self._ids):04d}"
            self.people[pid] = {"embs": [e], "first_seen": now, "last_seen": now, "visits": 0}
            return pid, False
        d = self.people[pid]; d["last_seen"] = now
        if sim < 0.9 and len(d["embs"]) < self.max_embs:      # thêm góc mặt mới, tránh trùng
            d["embs"].append(e)
        return pid, True

    def touch(self, pid):
        if pid in self.people: self.people[pid]["last_seen"] = self.clock()


# ============================================================ attention / lock
@dataclass
class Track:
    tid: int
    face: Face
    first_t: float
    last_t: float
    pid: Optional[str] = None
    seen_before: bool = False
    engaged_since: Optional[float] = None
    score: float = 0.0
    misses: int = 0


class Attention:
    """Máy trạng thái IDLE <-> LOCKED.
    Điều kiện lock: mặt đủ lớn (đủ gần) + tương đối giữa khung + tương đối chính diện, liên tục >= engage_sec,
                    và đã có person_id (embedding). Người qua đường (nhỏ / nghiêng / lướt qua) không bao giờ lock.
    Giữ lock: mất dấu <= grace_sec vẫn giữ (che khuất, quay đầu). Quá grace -> unlock (người đã đi).
    Đổi người: người khác phải có điểm >= steal_margin × người đang lock liên tục >= steal_sec mới cướp được lock."""

    def __init__(self, min_face_h=0.10, min_frontal=0.45, min_central=0.25, engage_sec=1.0,
                 grace_sec=4.0, steal_margin=1.5, steal_sec=2.5, iou_thresh=0.3, max_misses=15, clock=time.time):
        self.p = dict(min_face_h=min_face_h, min_frontal=min_frontal, min_central=min_central, engage_sec=engage_sec,
                      grace_sec=grace_sec, steal_margin=steal_margin, steal_sec=steal_sec, iou_thresh=iou_thresh,
                      max_misses=max_misses)
        self.clock = clock
        self.tracks: dict[int, Track] = {}
        self._tid = itertools.count(1)
        self.locked: Optional[Track] = None
        self.locked_pid: Optional[str] = None
        self.locked_last_seen = 0.0
        self.challenger: Optional[tuple] = None   # (tid, since)

    # ---- điểm "đang muốn nói chuyện" ----
    def engagement(self, f: Face):
        p = self.p
        if f.h < p["min_face_h"]: return 0.0
        central = max(0.0, 1.0 - abs(f.cx - 0.5) / 0.5)          # 1 giữa khung, 0 sát mép
        if central < p["min_central"]: return 0.0
        fr = f.frontal()
        if fr < p["min_frontal"]: return 0.0
        size = min(1.0, f.h / 0.35)                                # bão hoà khi mặt ~35% chiều cao khung
        return size * (0.5 + 0.5 * central) * (0.5 + 0.5 * fr)

    # ---- gán mặt vào track theo IoU ----
    def _associate(self, faces, now):
        used = set()
        for tid, tr in sorted(self.tracks.items(), key=lambda kv: -kv[1].face.area):
            best, best_iou = None, self.p["iou_thresh"]
            for i, f in enumerate(faces):
                if i in used: continue
                v = iou(tr.face.bbox, f.bbox)
                if v > best_iou: best, best_iou = i, v
            if best is not None:
                used.add(best); f = faces[best]
                if f.emb is None and tr.face.emb is not None: f.emb = tr.face.emb   # giữ emb cũ nếu khung này không embed
                tr.face, tr.last_t, tr.misses = f, now, 0
            else:
                tr.misses += 1
        for i, f in enumerate(faces):
            if i not in used:
                tid = next(self._tid); self.tracks[tid] = Track(tid, f, now, now)
        for tid in [t for t, tr in self.tracks.items() if tr.misses > self.p["max_misses"]]:
            del self.tracks[tid]

    def update(self, faces: list, gallery: Gallery, now=None):
        """-> (state: dict, events: list[dict])"""
        now = self.clock() if now is None else now
        p = self.p; events = []
        self._associate(faces, now)

        # điểm + nhận diện (chỉ track đủ điều kiện mới cần id)
        for tr in self.tracks.values():
            visible = tr.misses == 0
            tr.score = self.engagement(tr.face) if visible else 0.0
            if tr.score > 0 and tr.pid is None and tr.face.emb is not None:
                tr.pid, tr.seen_before = gallery.identify(tr.face.emb)
            if tr.score > 0:
                tr.engaged_since = tr.engaged_since or now
            else:
                tr.engaged_since = None

        # ---- LOCKED ----
        if self.locked is not None:
            lt = self.locked
            if lt.tid in self.tracks and lt.misses == 0:
                self.locked_last_seen = now; gallery.touch(lt.pid)
            else:
                # người lock biến mất: thử tìm track khác cùng pid (re-ID sau khi che khuất)
                same = next((t for t in self.tracks.values() if t.misses == 0 and t.pid == lt.pid and t is not lt), None)
                if same is not None:
                    self.locked = lt = same; self.locked_last_seen = now
                elif now - self.locked_last_seen > p["grace_sec"]:
                    events.append({"type": "unlock", "person_id": lt.pid, "reason": "left"})
                    self.locked = None; self.locked_pid = None; self.challenger = None
            # kẻ thách thức
            if self.locked is not None:
                lt = self.locked
                best = max((t for t in self.tracks.values() if t is not lt and t.misses == 0 and t.pid), key=lambda t: t.score, default=None)
                if best and best.score >= p["steal_margin"] * max(lt.score, 0.05) and best.score > 0:
                    if self.challenger is None or self.challenger[0] != best.tid:
                        self.challenger = (best.tid, now)
                    elif now - self.challenger[1] >= p["steal_sec"]:
                        events.append({"type": "unlock", "person_id": lt.pid, "reason": "switched"})
                        events.append({"type": "lock", "person_id": best.pid, "seen_before": best.seen_before})
                        self.locked, self.locked_pid, self.locked_last_seen, self.challenger = best, best.pid, now, None
                else:
                    self.challenger = None
        # ---- IDLE ----
        if self.locked is None:
            cands = [t for t in self.tracks.values() if t.misses == 0 and t.score > 0 and t.pid
                     and t.engaged_since is not None and now - t.engaged_since >= p["engage_sec"]]
            if cands:
                best = max(cands, key=lambda t: t.score)
                self.locked, self.locked_pid, self.locked_last_seen = best, best.pid, now
                events.append({"type": "lock", "person_id": best.pid, "seen_before": best.seen_before})

        lt = self.locked
        state = {"locked": lt is not None, "person_id": lt.pid if lt else None,
                 "bbox": list(map(float, lt.face.bbox)) if lt else None,
                 "cx": lt.face.cx if lt else None, "cy": lt.face.cy if lt else None,
                 "face_h": lt.face.h if lt else None,
                 "visible": bool(lt and lt.misses == 0),
                 "n_faces": sum(1 for t in self.tracks.values() if t.misses == 0),
                 "n_candidates": sum(1 for t in self.tracks.values() if t.misses == 0 and t.score > 0)}
        return state, events
