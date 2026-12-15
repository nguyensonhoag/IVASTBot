"""Test cả pipeline dẫn đường mà robot KHÔNG di chuyển.

Node này tự làm Nav2 giả trên /fake_navigate_to_pose (guide_node phải được launch với
navigate_action:=/fake_navigate_to_pose), rồi kiểm tra:

  A. Trên ROSCUBE: StartGuide(<tên phòng>) -> guide_node -> goal Nav2 đúng tọa độ waypoint.
  B. Qua Jetson:   SttFinal "dẫn tôi đến phòng PLC" -> session_node -> Jetson ivastbot_voice
                   -> StartGuide (gọi từ Jetson) -> guide_node -> goal; câu hỏi thường -> Jetson trả LlmFinal;
                   "tạm biệt" -> robot quay về điểm đón khách.
     B kiểm luôn msg/srv conversation_msgs đi được giữa Humble (ROSCUBE) và Jazzy (Jetson).

  python3 pipeline_test.py            # A + B
  python3 pipeline_test.py --local    # chỉ A (không cần Jetson)
"""
import argparse
import math
import queue
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav2_msgs.action import NavigateToPose

from conversation_msgs.msg import GuideState, LlmFinal, LlmToken, SessionState, SttFinal
from conversation_msgs.srv import StartGuide, StartSession, StopSession
from conversation_pipeline.waypoint_matcher import (
    WaypointMatcher, resolve_aliases_path, resolve_waypoints_path,
)

_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)

LOCAL_CASES = [
    ('phòng thực hành', 'phong_robot'),
    ('phòng PLC', 'phong_plc'),
    ('phòng thầy Tiến', 'phong_thay_tien'),
    ('nhà vệ sinh', 'nha_ve_sinh'),
    ('điểm đón khách', 'diem_don_khach'),
]

results = []


def check(name, ok, detail=''):
    results.append(ok)
    mark = '\033[32mPASS\033[0m' if ok else '\033[31mFAIL\033[0m'
    print(f'  [{mark}] {name}' + (f' — {detail}' if detail else ''), flush=True)
    return ok


def need(name, ok, hint):
    """Như check() nhưng hint chỉ in khi FAIL."""
    results.append(ok)
    mark = '\033[32mPASS\033[0m' if ok else '\033[31mFAIL\033[0m'
    print(f'  [{mark}] {name}' + ('' if ok else f' — {hint}'), flush=True)
    return ok


class Tester(Node):
    def __init__(self):
        super().__init__('pipeline_test')
        cb = ReentrantCallbackGroup()
        self.goals = queue.Queue()
        self.finals = queue.Queue()
        self.spoken = []
        self.guide_state = ''
        self.session_active = False
        ActionServer(self, NavigateToPose, '/fake_navigate_to_pose', self._execute,
                     cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=cb)
        self.cli_guide = self.create_client(StartGuide, '/conversation/guide/start', callback_group=cb)
        self.cli_start = self.create_client(StartSession, '/conversation/session/start', callback_group=cb)
        self.cli_stop = self.create_client(StopSession, '/conversation/session/stop', callback_group=cb)
        self.pub_stt = self.create_publisher(SttFinal, '/conversation/stt/final', 10)
        self.create_subscription(LlmFinal, '/conversation/llm/final', self.finals.put, 10, callback_group=cb)
        self.create_subscription(LlmToken, '/conversation/llm/tokens', self._on_token, 100, callback_group=cb)
        self.create_subscription(GuideState, '/conversation/guide/state',
                                 lambda m: setattr(self, 'guide_state', m.state), _LATCHED, callback_group=cb)
        self.create_subscription(SessionState, '/conversation/session/state',
                                 lambda m: setattr(self, 'session_active', m.active), _LATCHED, callback_group=cb)

    def _execute(self, g):
        ps = g.request.pose
        self.goals.put(ps)
        p = ps.pose.position
        print(f'      fake Nav2 nhận goal: frame={ps.header.frame_id} x={p.x} y={p.y}', flush=True)
        for _ in range(20):                                 # "đi" 2 s
            if g.is_cancel_requested:
                g.canceled()
                return NavigateToPose.Result()
            time.sleep(0.1)
        g.succeed()
        return NavigateToPose.Result()

    def _on_token(self, m):
        if m.is_first and m.is_last and m.delta.strip():
            self.spoken.append(m.delta.strip())

    # ---------- helpers ----------
    def call(self, cli, req, timeout=10.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        ev, box = threading.Event(), {}
        fut = cli.call_async(req)
        fut.add_done_callback(lambda f: (box.update(r=f.result()), ev.set()))
        return box.get('r') if ev.wait(timeout) else None

    def say(self, text):
        m = SttFinal()
        m.stamp = self.get_clock().now().to_msg()
        m.text, m.duration_s, m.audio_path, m.doa_deg = text, 1.5, '', 0
        self.pub_stt.publish(m)

    def wait(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if cond():
                return True
            time.sleep(0.1)
        return False

    def drain(self, q):
        while not q.empty():
            q.get_nowait()


def same_pose(ps, wp):
    p, o = ps.pose.position, ps.pose.orientation
    return (ps.header.frame_id == 'map'
            and math.isclose(p.x, float(wp['x']), abs_tol=1e-4)
            and math.isclose(p.y, float(wp['y']), abs_tol=1e-4)
            and math.isclose(o.z, float(wp.get('qz', 0.0)), abs_tol=1e-4)
            and math.isclose(o.w, float(wp.get('qw', 1.0)), abs_tol=1e-4))


def expect_goal(t, key, wps, timeout):
    try:
        ps = t.goals.get(timeout=timeout)
    except queue.Empty:
        return False, 'không có goal nào tới Nav2'
    p = ps.pose.position
    ok = same_pose(ps, wps[key])
    return ok, f'goal ({p.x:.4f}, {p.y:.4f})' + ('' if ok else f' ≠ waypoint {key} ({wps[key]["x"]}, {wps[key]["y"]})')


def wait_guide_done(t, timeout=10):
    return t.wait(lambda: t.guide_state in ('ARRIVED', 'IDLE', 'FAILED', 'CANCELLED'), timeout)


def part_a(t, wps):
    print('\n== A. ROSCUBE: StartGuide -> guide_node -> Nav2 (giả)')
    if not need('service /conversation/guide/start có', t.cli_guide.wait_for_service(timeout_sec=10),
                 'chưa chạy guide_node? (test.sh fake tự launch)'):
        return
    for phrase, key in LOCAL_CASES:
        t.drain(t.goals)
        res = t.call(t.cli_guide, StartGuide.Request(room_name=phrase))
        if not check(f'"{phrase}" được nhận', bool(res and res.ok), res.message if res else 'service không trả lời'):
            continue
        ok, detail = expect_goal(t, key, wps, 8)
        check(f'"{phrase}" -> {key}', ok, detail)
        wait_guide_done(t)
    res = t.call(t.cli_guide, StartGuide.Request(room_name='phòng hóa sinh'))
    check('"phòng hóa sinh" (không có) bị từ chối, không gửi goal',
          bool(res and not res.ok) and t.goals.empty(), res.message if res else 'service không trả lời')


def part_b(t, wps):
    print('\n== B. Qua Jetson (ivastbot_voice): nói -> Jetson -> dẫn đường')
    seen = t.wait(lambda: 'ivastbot_voice' in t.get_node_names(), 15)
    if not need('thấy node /ivastbot_voice của Jetson', seen,
                 'Jetson chưa chạy ivastbot_voice / khác ROS_DOMAIN_ID / DDS không qua được LAN'):
        print('      node đang thấy:', sorted(set(t.get_node_names())))
        return
    t.call(t.cli_stop, StopSession.Request(), timeout=5)
    t.wait(lambda: not t.session_active, 3)
    res = t.call(t.cli_start, StartSession.Request())
    check('StartSession', bool(res and res.ok), res.message if res else 'service không trả lời')
    if not need('phiên hội thoại bật (cần Jetson báo stt/llm/tts ready)', t.wait(lambda: t.session_active, 15),
                 'Jetson chưa báo ready (robot-ai trên Jetson có chạy không?)'):
        return
    time.sleep(6)                                           # để câu chào đọc xong

    t.drain(t.finals)
    q = 'Viện Vật lý ở đâu?'
    t.say(q)
    try:
        f = t.finals.get(timeout=60)
        check('hỏi đáp: Jetson trả LlmFinal về ROSCUBE', f.user_text == q and bool(f.bot_text.strip()),
              f'"{f.bot_text[:70]}"')
    except queue.Empty:
        check('hỏi đáp: Jetson trả LlmFinal về ROSCUBE', False, 'không nhận được LlmFinal trong 60 s')
    time.sleep(4)

    t.drain(t.goals)
    t.say('Dẫn tôi đến phòng PLC')
    ok, detail = expect_goal(t, 'phong_plc', wps, 20)
    check('"Dẫn tôi đến phòng PLC" -> Jetson gọi StartGuide -> goal phong_plc', ok, detail)
    wait_guide_done(t)
    time.sleep(4)

    t.drain(t.goals)
    t.say('Tạm biệt')
    ok, detail = expect_goal(t, 'diem_don_khach', wps, 15)
    check('"Tạm biệt" -> quay về diem_don_khach', ok, detail)
    wait_guide_done(t)
    check('phiên hội thoại tắt', t.wait(lambda: not t.session_active, 10))
    if t.spoken:
        print('      câu robot nói (gửi Jetson đọc):')
        for s in t.spoken:
            print('        -', s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--local', action='store_true', help='chỉ test phần trên ROSCUBE')
    args = ap.parse_args()

    wps = WaypointMatcher.from_files(resolve_waypoints_path(''), resolve_aliases_path('')).waypoints
    rclpy.init()
    t = Tester()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        part_a(t, wps)
        if not args.local:
            part_b(t, wps)
    finally:
        ex.shutdown()
        rclpy.try_shutdown()
    n_ok = sum(results)
    print(f'\n== Kết quả: {n_ok}/{len(results)} PASS')
    sys.exit(0 if results and all(results) else 1)


if __name__ == '__main__':
    main()
