#!/usr/bin/env python3
"""
Jetson = phần hội thoại của IVASTBot (thay laptop + OpenAI): STT + LLM local + TTS, nói chuyện với
session_node / guide_node trên ROSCUBE qua đúng các topic/service của gói conversation_msgs.

  mic_loop (nút bấm, ReSpeaker, Whisper) --HTTP /heard--> node này --/conversation/stt/final--> session_node
  session_node --/conversation/stt/filtered_final--> node này --/converse (guard + Qwen local + Piper)-->
      tiếng: POST mic_loop /play          chữ: /conversation/llm/tokens + /conversation/llm/final
  Khách muốn được dẫn đi (động từ dẫn/đưa/... + tên phòng khớp waypoint_aliases.yaml)
      -> gọi /conversation/guide/start, KHÔNG để LLM trả lời (guide_node tự nói câu xác nhận).
  Câu một-token của guide_node / session_node ("Đã đến ...", lời chào, lời tạm biệt) -> Piper -> loa Jetson.
  Loa đang phát hay không -> /conversation/tts/status (session_node đổi đèn LED).
  Giữ vai stt/llm/tts: publish /conversation/{stt,llm,tts}/ready (latched) để session_node chịu kích hoạt.

Không có session_node (ROSCUBE chưa nối) -> vẫn trả lời bằng AI local, chỉ không dẫn đường được.
Mặt robot (~/ai/face, :8010): node này đẩy phụ đề, cảm xúc theo loại câu trả lời và trạng thái dẫn đường.
Param mode (ivastbot.sh): prod = bình thường | teleop = debug tay cầm (không dẫn đường)
  | motion = debug, thêm lệnh "tiến 10 cm / lùi 5 cm / quay trái 30 độ / dừng" (motion_cmd.py) chạy thẳng /cmd_vel,
    nhiều lệnh một câu ("lên 10 cm, xoay trái 15 độ và tiến tiếp 20 cm"), lưu tạm tối đa 5 điểm theo odom
    ("lưu vị trí là cửa" ... "về cửa", "các điểm đã lưu", "xóa điểm cửa").
Bỏ qua /conversation/stt/mute: mic chỉ nghe khi bấm nút, bấm lúc robot đang nói = ngắt lời (có chủ ý).
"""
import base64, json, math, os, re, threading, time, urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import requests, rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from conversation_msgs.msg import GuideState, LlmFinal, LlmToken, SessionState, SttFinal, TtsStatus
from conversation_msgs.srv import StartGuide, StartSession
from conversation_pipeline.waypoint_matcher import WaypointMatcher

from jetson_ai_bridge import motion_cmd

_TRANSIENT_LOCAL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1)

# Khách muốn ĐƯỢC DẪN tới (không phải chỉ hỏi "ở đâu"). "hướng dẫn" không tính.
_GUIDE_RE = re.compile(
    r"(?<!hướng )\b(dẫn|đưa|chở)\b|chỉ đường|chỉ giúp đường|"
    r"\b(muốn|cần) (đi|tới|đến|qua|sang|ra|vào)\b|\bđi (tới|đến|ra|vào|qua|sang|về|phòng|nhà)\b|"
    r"\bcho (tôi|mình|em|tớ|cháu|chúng tôi) (đi|tới|đến|về|ra|vào|qua|sang)\b|"
    r"\b(về|quay về) (lại )?(sảnh|chỗ|điểm|vị trí)\b|"
    r"\b(take|bring|guide) me\b", re.I)

_NO_NAV = 'Xin lỗi, mình chưa kết nối được với hệ thống dẫn đường.'
_NO_ROOM = 'Xin lỗi, mình chưa rõ bạn muốn đến phòng nào, bạn nói lại giúp mình nhé.'
_AI_DOWN = 'Xin lỗi, tôi đang gặp sự cố khi xử lý yêu cầu của bạn.'
_DEBUG_NO_NAV = 'Mình đang ở chế độ thử nghiệm nên chưa dẫn đường được.'

# loại câu trả lời (guard) -> biểu cảm trên mặt
_CAT_FACE = {'joke': 'laugh', 'fun': 'happy', 'smalltalk': 'happy', 'in_scope': 'happy',
             'off_topic': 'sorry', 'blocked': 'stern', 'rate_limited': 'sorry', 'injection': 'stern', 'manipulation': 'stern'}
_THANKS_RE = re.compile(r'\b(cảm ơn|cám ơn|thank|giỏi quá|dễ thương|đáng yêu|tuyệt vời|hay quá|xinh)\b', re.I)
_MOTION_MSG = {'obstacle': 'Có vật cản ở {where} nên mình không đi tiếp.', 'no_base': 'Mình chưa nối được với bánh xe, '
               'bạn kiểm tra phần bringup trên ROSCUBE nhé.', 'busy': 'Mình đang di chuyển, bạn chờ chút nhé.',
               'timeout': 'Mình đi chưa tới, bạn kiểm tra lại bánh xe nhé.', 'odom_lost': 'Mình mất tín hiệu bánh xe nên đã dừng.'}


class IvastbotVoice(Node):
    def __init__(self):
        super().__init__('ivastbot_voice')
        home = os.path.expanduser('~')
        self.declare_parameter('ai_url', 'http://127.0.0.1:8000')
        self.declare_parameter('mic_url', 'http://127.0.0.1:8003')
        self.declare_parameter('listen_port', 8004)
        self.declare_parameter('waypoints_file', f'{home}/IVASTBot-main/navigation/maps/my_map_waypoints.yaml')
        self.declare_parameter('aliases_file', f'{home}/IVASTBot-main/conversation_pipeline/config/waypoint_aliases.yaml')
        self.declare_parameter('session_idle_sec', 120.0)
        self.declare_parameter('session_wait_sec', 3.0)
        self.declare_parameter('mode', 'prod')
        self.declare_parameter('face_url', 'http://127.0.0.1:8010')
        p = lambda n: self.get_parameter(n).value
        self.ai, self.mic = p('ai_url'), p('mic_url')
        self.idle_sec, self.wait_sec = p('session_idle_sec'), p('session_wait_sec')
        self.mode, self.face_url = p('mode'), p('face_url')
        self.matcher = WaypointMatcher.from_files(p('waypoints_file'), p('aliases_file'))
        self.get_logger().info(f'Rooms: {sorted(self.matcher.waypoints)}')

        self.session_active, self.session_seen = False, 0.0
        self.session_on = threading.Event()
        self.ai_session, self.last_turn_t = None, 0.0
        self.turn = 0                                      # lượt bấm nút mới nhất (mic_loop) — lượt cũ đang nói thì dừng
        self.playing = None

        cb = ReentrantCallbackGroup()
        self.pub_stt = self.create_publisher(SttFinal, '/conversation/stt/final', 10)
        self.pub_tok = self.create_publisher(LlmToken, '/conversation/llm/tokens', 100)
        self.pub_final = self.create_publisher(LlmFinal, '/conversation/llm/final', 10)
        self.pub_tts = self.create_publisher(TtsStatus, '/conversation/tts/status', 10)
        self.pub_ready = {w: self.create_publisher(Bool, f'/conversation/{w}/ready', _TRANSIENT_LOCAL)
                          for w in ('stt', 'llm', 'tts')}
        self.create_subscription(SessionState, '/conversation/session/state', self.on_session, _TRANSIENT_LOCAL,
                                 callback_group=cb)
        self.create_subscription(SttFinal, '/conversation/stt/filtered_final',
                                 lambda m: self.spawn(self.reply, m.text, self.turn), 10, callback_group=cb)
        self.create_subscription(LlmToken, '/conversation/llm/tokens', self.on_token, 100, callback_group=cb)
        self.cli_start = self.create_client(StartSession, '/conversation/session/start', callback_group=cb)
        self.cli_guide = self.create_client(StartGuide, '/conversation/guide/start', callback_group=cb)
        self.create_subscription(GuideState, '/conversation/guide/state', self.on_guide, _TRANSIENT_LOCAL, callback_group=cb)
        self.guide_last = None
        self.mover = motion_cmd.Mover(self, cb) if self.mode == 'motion' else None
        self.marks = {}                                    # điểm lưu tạm (mode motion): tên -> (x, y, yaw) khung odom, mất khi tắt

        self.ready = False
        self.create_timer(2.0, self.heartbeat, callback_group=cb)
        self.create_timer(0.1, self.poll_speaker, callback_group=cb)
        self.serve(p('listen_port'))
        self.face(mode=self.mode)
        self.get_logger().info(f'IVASTBot voice ready (mode={self.mode}): AI {self.ai}, mic {self.mic}, '
                               f'face {self.face_url}, /heard on :{p("listen_port")}')

    @staticmethod
    def spawn(fn, *a):
        threading.Thread(target=fn, args=a, daemon=True).start()

    def face(self, **kw):
        """Đẩy sang mặt robot; không chờ, mặt chết thì giọng vẫn chạy."""
        def go():
            try: requests.post(f'{self.face_url}/face', json=kw, timeout=0.3)
            except Exception: pass
        self.spawn(go)

    # ---------- dẫn đường -> mặt ----------
    def on_guide(self, msg):
        if (msg.state, msg.room_name) == self.guide_last: return
        self.guide_last = (msg.state, msg.room_name)
        try: from conversation_pipeline.guide_node import _friendly_name     # cùng tên gọi guide_node đang nói
        except Exception: _friendly_name = lambda k: k.replace('_', ' ')
        name = _friendly_name(msg.room_name or '')
        name = name[:1].upper() + name[1:]
        if msg.state in ('NAVIGATING', 'RETURNING'):
            self.face(sticky='guiding', label=('↩ Về sảnh' if msg.state == 'RETURNING' else f'→ {name}'))
        elif msg.state == 'ARRIVED':
            self.face(sticky=None, emotion='arrived', ms=3500)
        elif msg.state in ('FAILED', 'CANCELLED'):
            self.face(sticky=None, emotion='sorry', ms=3000)
        else:
            self.face(sticky=None)

    # ---------- mode motion: lệnh chuyển động ngắn, chuỗi lệnh, điểm lưu tạm ----------
    def motion_seq(self, cmds, text):
        """cmds từ motion_cmd.parse_all: làm lần lượt; lỗi / "dừng" thì bỏ các bước sau."""
        self.get_logger().info(f'motion {[str(c) for c in cmds]} <- "{text}"')
        n = len(cmds)
        if n > 1:
            self.spawn(self.say, f'Mình làm {n} bước: ' + ', '.join(c.speak().rstrip('.').replace('Mình ', '') for c in cmds) + '.')
        for i, c in enumerate(cmds):
            if not self.motion_step(c, f'{i + 1}/{n} ' if n > 1 else '', speak=n == 1):
                return
        if n > 1:
            self.face(emotion='happy', ms=1500); self.say('Xong rồi.')

    def find_mark(self, name):
        """Tên điểm -> khóa đã lưu: đúng tên, rồi bỏ dấu (Whisper hay sai dấu), rồi chứa nhau nếu chỉ khớp 1 điểm."""
        if name in self.marks: return name
        a = motion_cmd.strip_accents(name)
        for k in self.marks:
            if motion_cmd.strip_accents(k) == a: return k
        hits = [k for k in self.marks if a and (a in motion_cmd.strip_accents(k) or motion_cmd.strip_accents(k) in a)]
        return hits[0] if len(hits) == 1 else None

    def marks_text(self):
        return ', '.join(self.marks) if self.marks else 'chưa có điểm nào'

    def motion_step(self, cmd, tag, speak):
        """Một lệnh. -> True nếu xong để làm tiếp bước sau."""
        k = cmd.kind
        if k == 'stop':
            self.mover.stop(); self.face(sticky=None); self.say(cmd.speak()); return False
        if k == 'list':
            self.say(f'Mình đang nhớ {len(self.marks)} điểm: {self.marks_text()}.'); return True
        if k == 'delete':
            if not cmd.name: self.marks.clear(); self.say('Mình đã xóa hết các điểm đã lưu.'); return True
            key = self.find_mark(cmd.name)
            if key is None: self.say(f'Mình không có điểm {cmd.name}. Các điểm đang nhớ: {self.marks_text()}.'); return False
            del self.marks[key]; self.say(f'Đã xóa điểm {key}.'); return True
        here = self.mover.here()
        if here is None or not self.mover.ready():
            self.face(emotion='sorry', ms=3000); self.say(_MOTION_MSG['no_base']); return False
        if k == 'save':
            name = cmd.name or next(f'điểm {i}' for i in range(1, 99) if f'điểm {i}' not in self.marks)
            key = self.find_mark(name) if cmd.name else None
            if key is None and len(self.marks) >= motion_cmd.MAX_MARKS:
                self.face(emotion='sorry', ms=2500)
                self.say(f'Mình chỉ nhớ tối đa {motion_cmd.MAX_MARKS} điểm: {self.marks_text()}. Bạn xóa bớt một điểm nhé.')
                return False
            key = key or name
            self.marks[key] = here
            self.get_logger().info(f'mark "{key}" = x={here[0]:.3f} y={here[1]:.3f} yaw={math.degrees(here[2]):.1f}')
            self.face(emotion='happy', ms=2000, label=f'📍 {key}')
            self.say(f'Đã lưu điểm {key}, mình đang nhớ {len(self.marks)} trên {motion_cmd.MAX_MARKS} điểm.')
            return True
        if k == 'goto':
            key = self.find_mark(cmd.name)
            if key is None:
                self.face(emotion='confused', ms=2500)
                self.say(f'Mình chưa lưu điểm {cmd.name}. Các điểm đang nhớ: {self.marks_text()}.'); return False
            x, y, yaw = self.marks[key]
            d = math.hypot(x - here[0], y - here[1])
            if speak: self.spawn(self.say, f'Mình về điểm {key}, cách khoảng {d:.1f} mét.'.replace('.', ',', 1) if d >= 0.1 else f'Mình về điểm {key}.')
            self.face(sticky='moving', label=f'{tag}📍 về {key}')
            ok, why, left = self.mover.goto(x, y, yaw)
            self.face(sticky=None)
            now = self.mover.here() or (x, y, yaw)
            self.get_logger().info(f'goto "{key}" {"OK" if ok else why}: lệch {left * 100:.1f} cm, '
                                   f'{math.degrees(motion_cmd._wrap(now[2] - yaw)):+.1f}°')
            if ok:
                self.face(emotion='arrived', ms=2500)
                if speak: self.say(f'Đã về điểm {key}.')
                return True
            if why == 'aborted': return False
            self.face(emotion='surprised' if why == 'obstacle' else 'sorry', ms=3000)
            msg = {'too_far': f'Điểm {key} xa quá {motion_cmd.MAX_GOTO:.0f} mét, mình không tự về được.'}.get(why) or \
                  _MOTION_MSG.get(why, 'Mình đã dừng lại.').format(where='phía trước')
            self.say(msg); return False
        # move / turn
        if speak:
            note = ' Mỗi lần mình chỉ đi một đoạn ngắn cho an toàn.' if cmd.capped else ''
            self.spawn(self.say, cmd.speak() + note)
        self.face(sticky='moving', label=tag + cmd.label())
        ok, why, done = self.mover.run(cmd)
        self.face(sticky=None)
        unit = f'{done * 100:.1f} cm' if k == 'move' else f'{math.degrees(done):.0f}°'
        self.get_logger().info(f'motion {"OK" if ok else why}: {unit}')
        if ok:
            if speak: self.face(emotion='happy', ms=1500)
            return True
        if why != 'aborted':
            self.face(emotion='surprised' if why == 'obstacle' else 'sorry', ms=3000)
            self.say(_MOTION_MSG.get(why, 'Mình đã dừng lại.').format(where='phía trước' if cmd.value > 0 else 'phía sau'))
        return False

    # ---------- vai stt/llm/tts: báo sẵn sàng khi robot-ai sống ----------
    def heartbeat(self):
        try: ok = bool(requests.get(f'{self.ai}/health', timeout=1).json().get('ok'))
        except Exception: ok = False
        if ok != self.ready: self.get_logger().info(f'robot-ai {"ready" if ok else "DOWN"}')
        self.ready = ok
        for pub in self.pub_ready.values(): pub.publish(Bool(data=ok))   # lặp lại: TRANSIENT_LOCAL qua mạng không chắc

    def poll_speaker(self):
        try: playing = bool(requests.get(f'{self.mic}/state', timeout=0.3).json().get('playing'))
        except Exception: return
        if playing != self.playing:
            self.playing = playing
            m = TtsStatus(); m.stamp = self.get_clock().now().to_msg(); m.state = 'speaking' if playing else 'idle'
            self.pub_tts.publish(m)

    # ---------- phiên ----------
    def on_session(self, msg):
        if self.session_active and not msg.active:
            self.ai_session = None                         # khách sau bắt đầu lịch sử mới
            self.get_logger().info(f'Session ended ({msg.reason}).')
        self.session_active, self.session_seen = msg.active, time.time()
        (self.session_on.set if msg.active else self.session_on.clear)()

    def session_alive(self):
        """session_node phát lại state mỗi 2 s khi đang active; im > 6 s hoặc không còn ai nghe stt/final
        = ROSCUBE mất kết nối / session_node chết -> coi như không có phiên (trả lời local, không câm)."""
        if self.session_active and (time.time() - self.session_seen > 6 or self.pub_stt.get_subscription_count() == 0):
            self.get_logger().warn('session_node went silent -> local replies until it is back')
            self.session_active = False; self.session_on.clear()
        return self.session_active

    def session_id(self):
        now = time.time()
        if self.ai_session is None or now - self.last_turn_t > self.idle_sec:
            self.ai_session = f'ros-{time.strftime("%H%M%S")}'
        self.last_turn_t = now
        return self.ai_session

    # ---------- mic_loop -> ROS ----------
    def serve(self, port):
        node = self
        class H(BaseHTTPRequestHandler):
            def do_POST(self):
                if self.path.split('?')[0] != '/heard':
                    self.send_response(404); self.end_headers(); return
                j = json.loads(self.rfile.read(int(self.headers.get('Content-Length') or 0)) or b'{}')
                node.turn = int(j.get('turn', node.turn))
                node.spawn(node.heard, (j.get('text') or '').strip(), node.turn, float(j.get('audio_sec', 0)))
                b = b'{"ok": true}'
                self.send_response(200); self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)
            def log_message(self, *a): pass
        srv = ThreadingHTTPServer(('127.0.0.1', port), H)
        threading.Thread(target=srv.serve_forever, daemon=True).start()

    def heard(self, text, turn, audio_sec):
        if not text: return
        self.face(heard=text)
        if self.mover is not None:                         # mode motion: lệnh di chuyển chạy ngay, không qua session_node / LLM
            cmds = motion_cmd.parse_all(text)
            if cmds and len(cmds) == 1 and cmds[0].kind == 'goto' and self.find_mark(cmds[0].name) is None \
                    and not self.marks and not re.search(r'\b(điểm|vị trí)\b', text.lower()):
                cmds = None                                # "đến giờ ăn trưa chưa" lúc chưa lưu điểm nào -> câu hỏi thường
            if cmds:
                if cmds[0].kind == 'stop': self.mover.stop()      # dừng ngay, kể cả khi đang chạy chuỗi khác
                return self.motion_seq(cmds, text)
        if not self.session_alive() and self.cli_start.service_is_ready():
            self.cli_start.call_async(StartSession.Request())
            self.session_on.wait(self.wait_sec)
        if not self.session_active:                        # chưa có ROSCUBE/session_node -> trả lời local
            self.get_logger().info(f'(no session_node) "{text}" -> local reply')
            return self.reply(text, turn)
        m = SttFinal(); m.stamp = self.get_clock().now().to_msg(); m.text = text
        m.duration_s = audio_sec; m.audio_path = ''; m.doa_deg = 0
        self.pub_stt.publish(m)                            # session_node lọc: tạm biệt / xin chào / hủy / đang chạy
        self.get_logger().info(f'heard: "{text}"')

    # ---------- trả lời ----------
    def reply(self, text, turn):
        room = self.matcher.find(text) if _GUIDE_RE.search(text) else None
        if room and self.mode != 'prod':
            self.token('', 0, True); self.final(text, _DEBUG_NO_NAV); self.face(emotion='sorry', ms=2500)
            return self.say(_DEBUG_NO_NAV)
        if room:
            return self.guide(text, room)
        cat = None
        guiding = bool(self.guide_last and self.guide_last[0] in ('NAVIGATING', 'RETURNING'))
        if not guiding: self.face(sticky='thinking')         # tới câu đầu tiên (chat chữ không có phase của mic); đang dẫn đường thì giữ nhãn
        seq, said, sid = 0, [], self.session_id()
        try:
            with requests.post(f'{self.ai}/converse', params={'session': sid, 'text': text}, data=b'',
                               stream=True, timeout=120) as r:
                for line in r.iter_lines():
                    if turn != self.turn:
                        self.get_logger().info('barge-in -> stop reply'); break
                    if not line: continue
                    d = json.loads(line)
                    if d['type'] == 'say':
                        if d.get('text'):
                            self.token(d['text'] + ' ', seq, False); seq += 1; said.append(d['text'])
                            self.face(say=' '.join(said), **({'sticky': None} if len(said) == 1 and not guiding else {}))
                        self.play(base64.b64decode(d['audio']), turn, d.get('text', ''))
                    elif d['type'] == 'done':
                        cat = d.get('category')
                        if not said and d.get('reply'): said.append(d['reply']); self.face(say=d['reply'])
        except Exception as e:
            self.get_logger().error(f'/converse failed: {e}')
            if not said: self.say(_AI_DOWN); said.append(_AI_DOWN)
        if (not said or seq == 0) and not guiding: self.face(sticky=None)
        emo = 'love' if _THANKS_RE.search(text) and cat not in ('blocked', 'injection') else _CAT_FACE.get(cat)
        if emo: self.face(emotion=emo, ms=4000)
        self.token('', seq, True)                           # hết câu (như llm_worker cũ)
        self.final(text, ' '.join(said))
        self.get_logger().info(f'reply: "{text}" -> "{" ".join(said)[:80]}"')

    def guide(self, text, room):
        self.token('', 0, True); self.final(text, '')
        if not self.cli_guide.service_is_ready():
            self.get_logger().warn(f'guide "{room}" requested but guide_node is not reachable')
            return self.say(_NO_NAV)
        self.get_logger().info(f'navigate_to_room({room}) <- "{text}"')
        req = StartGuide.Request(); req.room_name = room
        def done(f):
            try: res = f.result()
            except Exception as e: return self.get_logger().error(f'StartGuide failed: {e}')
            if not res.ok:
                self.get_logger().warn(f'guide refused: {res.message}')
                if res.message.startswith('no waypoint matched'): self.say(_NO_ROOM)
        self.cli_guide.call_async(req).add_done_callback(done)   # guide_node tự nói "Mình sẽ dẫn bạn đến ..."

    # ---------- nói ----------
    def on_token(self, msg):
        # câu một-token của guide_node / session_node. Token của chính node này không bao giờ vừa first vừa last mà có chữ.
        if msg.is_first and msg.is_last and msg.delta.strip():
            self.spawn(self.say, msg.delta.strip())

    def say(self, text):
        try:
            self.face(say=text)
            wav = requests.post(f'{self.ai}/tts', json={'text': text}, timeout=30).content
            self.play(wav, None, text)
        except Exception as e:
            self.get_logger().error(f'say failed: {e}')

    def play(self, wav, turn, text=''):
        q = {'text': text} if text else {}
        if turn is not None: q['turn'] = turn
        try: requests.post(f'{self.mic}/play?{urllib.parse.urlencode(q)}', data=wav, timeout=5)
        except Exception as e: self.get_logger().error(f'speaker (mic_loop /play) failed: {e}')

    def token(self, delta, seq, last):
        t = LlmToken(); t.stamp = self.get_clock().now().to_msg(); t.delta = delta
        t.seq, t.is_first, t.is_last = seq, seq == 0, last
        self.pub_tok.publish(t)

    def final(self, user, bot):
        f = LlmFinal(); f.stamp = self.get_clock().now().to_msg(); f.user_text = user; f.bot_text = bot
        self.pub_final.publish(f)


def main():
    rclpy.init(); node = IvastbotVoice()
    ex = MultiThreadedExecutor(num_threads=4); ex.add_node(node)
    try: ex.spin()
    except KeyboardInterrupt: pass
    finally:
        ex.shutdown(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
