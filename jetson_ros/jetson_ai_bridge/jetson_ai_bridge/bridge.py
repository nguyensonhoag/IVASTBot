#!/usr/bin/env python3
"""
Cầu nối ROS 2 <-> AI server (http://127.0.0.1:8000).

Topics (std_msgs/String):
  sub /ai/ask      : câu hỏi (text) -> LLM (qua harness) -> pub /ai/reply, rồi đọc TTS
  sub /ai/say      : đọc text bằng TTS (không qua LLM)
  pub /ai/reply    : câu trả lời / lời chào chủ động của robot
  pub /ai/status   : idle | thinking | speaking
  pub /ai/person   : JSON trạng thái camera: {"locked", "person_id", "cx", "cy", "face_h", "visible", "n_faces"} (~5 Hz)
  pub /ai/event    : JSON sự kiện: greeting (khách mới/quay lại), farewell, intent
  pub /ai/intent   : JSON ý định hành động: {"intent":"guide","destination":...} | {"intent":"call_staff","who":...}
Params: ai_url, session ("" = theo người camera đang lock), speak_reply (true), poll_hz (5)
"""
import json, threading, time, requests, rclpy
from rclpy.node import Node
from std_msgs.msg import String


class AiBridge(Node):
    def __init__(self):
        super().__init__('jetson_ai_bridge')
        self.declare_parameter('ai_url', 'http://127.0.0.1:8000')
        self.declare_parameter('session', '')
        self.declare_parameter('speak_reply', True)
        self.declare_parameter('poll_hz', 5.0)
        self.url = self.get_parameter('ai_url').value
        self.pub_reply = self.create_publisher(String, '/ai/reply', 10)
        self.pub_status = self.create_publisher(String, '/ai/status', 10)
        self.pub_person = self.create_publisher(String, '/ai/person', 10)
        self.pub_event = self.create_publisher(String, '/ai/event', 10)
        self.pub_intent = self.create_publisher(String, '/ai/intent', 10)
        self.create_subscription(String, '/ai/ask', self.on_ask, 10)
        self.create_subscription(String, '/ai/say', self.on_say, 10)
        self.lock = threading.Lock()
        self.last_event = 0
        self.create_timer(1.0 / self.get_parameter('poll_hz').value, self.poll)
        self.set_status('idle')
        self.get_logger().info(f'AI bridge ready, server = {self.url}')

    def set_status(self, s): self.pub_status.publish(String(data=s))
    def _js(self, pub, obj): pub.publish(String(data=json.dumps(obj, ensure_ascii=False)))

    # ---------- poll server: trạng thái camera + sự kiện ----------
    def poll(self):
        try:
            st = requests.get(f'{self.url}/vision/state', timeout=1).json()
            self._js(self.pub_person, {k: st.get(k) for k in ('locked', 'person_id', 'cx', 'cy', 'face_h', 'visible', 'n_faces', 'stale')})
            ev = requests.get(f'{self.url}/events', params={'since': self.last_event}, timeout=1).json()['events']
        except Exception:
            return
        for e in ev:
            self.last_event = max(self.last_event, e['id'])
            self._js(self.pub_event, e)
            if e['type'] in ('greeting', 'farewell') and e.get('text'):
                self.pub_reply.publish(String(data=e['text']))
                self.get_logger().info(f"{e['type']}: {e['text']!r} (returning={e.get('returning')})")
            elif e['type'] == 'intent':
                self._js(self.pub_intent, {k: e.get(k) for k in ('intent', 'destination', 'who', 'person_id', 'text')})
                self.get_logger().info(f"intent: {e}")

    # ---------- hội thoại ----------
    def on_ask(self, msg): threading.Thread(target=self.handle_ask, args=(msg.data,), daemon=True).start()
    def on_say(self, msg): threading.Thread(target=self.handle_say, args=(msg.data,), daemon=True).start()

    def handle_ask(self, text):
        with self.lock:
            self.set_status('thinking')
            try:
                body = {'text': text}
                if self.get_parameter('session').value: body['session'] = self.get_parameter('session').value
                r = requests.post(f'{self.url}/chat', json=body, timeout=90).json()
                reply, cat = r['reply'], r.get('category')
            except Exception as e:
                self.get_logger().error(f'chat failed: {e}'); reply, cat = 'Xin lỗi, hệ thống đang gặp sự cố.', 'error'
            self.get_logger().info(f'ask: {text!r} -> [{cat}] {reply!r}')
            self.pub_reply.publish(String(data=reply))
            if self.get_parameter('speak_reply').value: self._say(reply)
            self.set_status('idle')

    def handle_say(self, text):
        with self.lock: self._say(text); self.set_status('idle')

    def _say(self, text):
        self.set_status('speaking')
        try: requests.post(f'{self.url}/say', json={'text': text}, timeout=60)
        except Exception as e: self.get_logger().error(f'say failed: {e}')


def main():
    rclpy.init(); node = AiBridge()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
