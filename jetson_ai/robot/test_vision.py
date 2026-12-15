#!/usr/bin/env python3
"""Test logic lock / re-ID bằng track giả lập (không cần camera). Chạy: aivision-test"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vision_logic import Face, Gallery, Attention

rng = np.random.default_rng(0)
def emb_for(seed):  # embedding "danh tính" ổn định
    return np.random.default_rng(seed).standard_normal(512).astype(np.float32)
def noisy(e, sigma=0.35):  # cùng người, khác góc / ánh sáng
    return e + rng.standard_normal(512).astype(np.float32) * sigma
def face(cx, cy, h, yaw=0.0, emb=None):
    w = h * 0.75; kps = np.array([[cx - 0.2*w, cy - 0.1*h], [cx + 0.2*w, cy - 0.1*h], [cx + yaw*0.4*w, cy + 0.1*h],
                                  [cx - 0.15*w, cy + 0.3*h], [cx + 0.15*w, cy + 0.3*h]])
    return Face((cx - w/2, cy - h/2, cx + w/2, cy + h/2), kps=kps, emb=emb)

FPS = 10
class Sim:
    def __init__(self):
        self.t = [1000.0]; clk = lambda: self.t[0]
        self.g = Gallery(clock=clk); self.a = Attention(clock=clk); self.events = []
    def run(self, seconds, faces_fn):
        for i in range(int(seconds * FPS)):
            self.t[0] += 1 / FPS
            st, ev = self.a.update(faces_fn(i / FPS), self.g, self.t[0]); self.events += ev
        return st
    def skip(self, seconds): self.t[0] += seconds

results = []
def check(name, cond, info=""):
    results.append(cond); print(f"[{'PASS' if cond else 'FAIL'}] {name} {info}")

A, B = emb_for(1), emb_for(2)

# 1. Người qua đường: mặt nhỏ, lướt ngang -> không lock
s = Sim(); st = s.run(3, lambda t: [face(0.1 + t * 0.27, 0.5, 0.06, emb=noisy(A))])
check("người qua đường (nhỏ, lướt) không lock", not st["locked"] and not s.events)

# 2. Người nghiêng mặt đứng gần -> không lock
s = Sim(); st = s.run(3, lambda t: [face(0.5, 0.5, 0.2, yaw=1.0, emb=noisy(A))])
check("mặt nghiêng (không nhìn robot) không lock", not st["locked"])

# 3. Khách tiến lại, nhìn thẳng -> lock sau ~1s; đi mất -> unlock sau grace; quay lại sau 10' -> seen_before
s = Sim(); st = s.run(0.7, lambda t: [face(0.5, 0.5, 0.2, emb=noisy(A))])
check("chưa đủ 1s -> chưa lock", not st["locked"])
st = s.run(0.5, lambda t: [face(0.5, 0.5, 0.2, emb=noisy(A))])
check("đủ 1s -> lock", st["locked"] and s.events[-1]["type"] == "lock" and not s.events[-1]["seen_before"], s.events[-1:])
pid = st["person_id"]
st = s.run(2.0, lambda t: [])          # che khuất 2s
check("mất dấu 2s (trong grace) vẫn giữ lock", st["locked"] and not st["visible"])
st = s.run(3.0, lambda t: [])          # tổng 5s > grace 4s
check("mất dấu >4s -> unlock (người đã đi)", not st["locked"] and s.events[-1] == {"type": "unlock", "person_id": pid, "reason": "left"})
s.skip(10 * 60)
st = s.run(1.5, lambda t: [face(0.45, 0.5, 0.22, emb=noisy(A))])
check("quay lại sau 10 phút -> cùng person_id, seen_before=True", st["person_id"] == pid and s.events[-1]["seen_before"], s.events[-1:])
s.run(0.1, lambda t: []); s.run(5, lambda t: []); s.skip(31 * 60)
st = s.run(1.5, lambda t: [face(0.5, 0.5, 0.22, emb=noisy(A))])
check("quay lại sau 31 phút -> đã quên, id mới", st["locked"] and st["person_id"] != pid and not s.events[-1]["seen_before"])

# 4. Không nhầm người: B khác A -> id khác, seen_before False
s = Sim(); s.run(1.5, lambda t: [face(0.5, 0.5, 0.2, emb=noisy(A))]); pa = s.a.locked_pid
s.run(6, lambda t: []); st = s.run(1.5, lambda t: [face(0.5, 0.5, 0.2, emb=noisy(B))])
check("người khác (B) không bị nhận nhầm là A", st["person_id"] != pa and not s.events[-1]["seen_before"])
g = Gallery(); ids = set()
for k in range(50): ids.add(g.identify(emb_for(100 + k))[0])
check("50 người lạ -> 50 id riêng (không false-merge)", len(ids) == 50, f"{len(ids)} ids")
g = Gallery(); p0 = g.identify(A)[0]; same = sum(g.identify(noisy(A))[0] == p0 for _ in range(30))
check("cùng người, 30 góc nhiễu -> nhận lại", same >= 27, f"{same}/30")

# 5. Hysteresis: người khác to hơn thoáng qua không cướp lock; đứng lâu thì đổi
s = Sim(); s.run(1.5, lambda t: [face(0.5, 0.5, 0.18, emb=noisy(A))]); pa = s.a.locked_pid
st = s.run(1.5, lambda t: [face(0.5, 0.5, 0.18, emb=noisy(A)), face(0.62, 0.5, 0.34, emb=noisy(B))])
check("người khác to hơn 1.5s -> chưa cướp lock", st["person_id"] == pa)
st = s.run(2.0, lambda t: [face(0.5, 0.5, 0.18, emb=noisy(A)), face(0.62, 0.5, 0.34, emb=noisy(B))])
check("người khác to hơn >2.5s -> đổi lock", st["person_id"] != pa and s.events[-1]["type"] == "lock", [e["type"] for e in s.events[-2:]])

# 6. Đám đông phía sau không ảnh hưởng
s = Sim(); st = s.run(2, lambda t: [face(0.5, 0.5, 0.2, emb=noisy(A))] + [face(0.2 + 0.15*k, 0.4, 0.05) for k in range(4)])
check("4 người nhỏ phía sau, vẫn lock đúng khách trước mặt", st["locked"] and st["n_faces"] == 5)

n = sum(results); print(f"\n===== {n}/{len(results)} PASS")
sys.exit(0 if n == len(results) else 1)
