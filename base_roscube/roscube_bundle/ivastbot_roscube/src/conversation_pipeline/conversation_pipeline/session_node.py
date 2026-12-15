import re
import threading

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import Bool, ColorRGBA
from std_srvs.srv import Trigger

from conversation_msgs.msg import GuideState, LlmToken, SessionState, SttFinal, TtsStatus
from conversation_msgs.srv import StartGuide, StartSession, StopSession


_TRANSIENT_LOCAL = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    depth=1,
)

_GREETING_TEXT = (
    'Chào bạn, tôi là IVASTBOT 2.0, robot lễ tân của Viện Vật lý. '
    'Rất vui được gặp bạn.'
)
_FAREWELL_TEXT = (
    'Cảm ơn bạn đã ghé thăm và trò chuyện cùng mình. '
    'Tạm biệt và hẹn gặp lại bạn nhé.'
)

_EXIT_PHRASES = ('tạm biệt', 'tam biet', 'goodbye', 'bye')

# Words that may surround "xin chào" in a bare greeting ("xin chào robot ạ").
# Anything else means the guest also asked something, so the utterance must
# reach the LLM instead of being swallowed by the canned greeting.
_GREETING_RE = re.compile(r'xin ch[àa]o')
_GREETING_FILLER = {
    'bạn', 'ban', 'robot', 'rô', 'bốt', 'ivastbot', '2', '0', 'anh', 'chị', 'chi',
    'em', 'ạ', 'a', 'à', 'nhé', 'nhe', 'nha', 'ơi', 'oi', 'mình', 'tôi', 'các',
    'mọi', 'người', 'buổi', 'sáng', 'chiều', 'tối', 'cô', 'chú', 'bác',
}

# Said while the robot is navigating to abort the current trip. Kept as a
# keyword shortcut because the LLM is suppressed during NAVIGATING/RETURNING,
# so cancel cannot go through tool-calling.
_CANCEL_PHRASES = (
    'dừng lại', 'dung lai', 'dừng đi', 'dung di', 'thôi', 'thoi',
    'hủy', 'huy', 'không đi nữa', 'khong di nua', 'quay lại',
)

# Session FSM
_S_INACTIVE = 'INACTIVE'
_S_LISTENING = 'LISTENING'
_S_NAVIGATING = 'NAVIGATING'
_S_AT_DESTINATION = 'AT_DESTINATION'
_S_RETURNING = 'RETURNING'

# Guide FSM (mirrored from guide_node)
_G_IDLE = 'IDLE'
_G_NAVIGATING = 'NAVIGATING'
_G_ARRIVED = 'ARRIVED'
_G_RETURNING = 'RETURNING'

# LED colors (r, g, b, a)
_LED_LOADING    = (1.0, 0.6, 0.0, 1.0)   # yellow/amber — workers still loading
_LED_LISTENING  = (0.0, 1.0, 0.0, 1.0)   # green — listening for guest
_LED_THINKING   = (0.0, 0.0, 1.0, 1.0)   # blue  — LLM streaming
_LED_SPEAKING   = (1.0, 0.0, 1.0, 1.0)   # magenta — TTS playing
_LED_NAVIGATING = (0.0, 1.0, 1.0, 1.0)   # cyan — Nav2 in motion
_LED_OFF        = (1.0, 0.0, 0.0, 1.0)   # red — session inactive

_WORKER_NAMES = ('stt', 'llm', 'tts')


def _matches_any(text: str, phrases) -> bool:
    return any(p in text for p in phrases)


def _is_bare_greeting(text: str) -> bool:
    """True for "xin chào (robot ạ)", False for "xin chào, phòng PLC ở đâu"."""
    if not _GREETING_RE.search(text):
        return False
    rest = re.findall(r'\w+', _GREETING_RE.sub(' ', text))
    return all(w in _GREETING_FILLER for w in rest)


class SessionNode(Node):
    def __init__(self):
        super().__init__('session_node')

        self._state = _S_INACTIVE
        self._lock = threading.Lock()
        self._unmute_timer: threading.Timer | None = None
        self._TTS_UNMUTE_DELAY = 1.5  # seconds after TTS idle before unmuting STT

        # Worker readiness tracking — pipeline is ready when all are True.
        self._workers_ready = {name: False for name in _WORKER_NAMES}
        self._pipeline_ready = False
        # Set when a Start service call arrives before the pipeline is ready,
        # so the session auto-activates the moment every worker finishes loading.
        self._pending_start = False

        cb = ReentrantCallbackGroup()
        self._cb = cb

        # ── Publishers ─────────────────────────────────────────────────────────
        self._pub_state = self.create_publisher(
            SessionState, '/conversation/session/state', _TRANSIENT_LOCAL
        )
        self._pub_filtered = self.create_publisher(
            SttFinal, '/conversation/stt/filtered_final', 10
        )
        self._pub_tokens = self.create_publisher(
            LlmToken, '/conversation/llm/tokens', 100
        )
        self._pub_led = self.create_publisher(ColorRGBA, '/status_led', 1)
        self._pub_stt_mute = self.create_publisher(Bool, '/conversation/stt/mute', 1)
        self._pub_pipeline_ready = self.create_publisher(
            Bool, '/conversation/pipeline/ready', _TRANSIENT_LOCAL
        )
        self._pub_pipeline_ready.publish(Bool(data=False))

        # ── Services (servers) ─────────────────────────────────────────────────
        self.create_service(
            StartSession, '/conversation/session/start',
            self._handle_start, callback_group=cb,
        )
        self.create_service(
            StopSession, '/conversation/session/stop',
            self._handle_stop, callback_group=cb,
        )

        # ── Service clients for guide_node ────────────────────────────────────
        self._cli_guide_start = self.create_client(
            StartGuide, '/conversation/guide/start', callback_group=cb,
        )
        self._cli_guide_cancel = self.create_client(
            Trigger, '/conversation/guide/cancel', callback_group=cb,
        )

        # ── Subscriptions ──────────────────────────────────────────────────────
        self.create_subscription(
            SttFinal, '/conversation/stt/final',
            self._on_stt_final, 10, callback_group=cb,
        )
        self.create_subscription(
            TtsStatus, '/conversation/tts/status',
            self._on_tts_status, 10, callback_group=cb,
        )
        self.create_subscription(
            LlmToken, '/conversation/llm/tokens',
            self._on_llm_token, 100, callback_group=cb,
        )
        self.create_subscription(
            GuideState, '/conversation/guide/state',
            self._on_guide_state, _TRANSIENT_LOCAL, callback_group=cb,
        )
        for name in _WORKER_NAMES:
            self.create_subscription(
                Bool, f'/conversation/{name}/ready',
                lambda msg, w=name: self._on_worker_ready(w, msg.data),
                _TRANSIENT_LOCAL, callback_group=cb,
            )

        # Publish initial inactive state so late-joining workers get it
        self._publish_state(active=False, reason='init')
        # Yellow on boot — workers are still loading their models.
        self._set_led(*_LED_LOADING)
        self.get_logger().info('Session node ready. Waiting for workers to load…')

        # Periodic heartbeat so cross-machine subscribers (e.g. RViz panel on
        # a laptop) receive current state even when TRANSIENT_LOCAL cache
        # delivery is unreliable across DDS domains / network interfaces.
        self._heartbeat_timer = self.create_timer(2.0, self._heartbeat)

    # ── Helpers: state predicates ───────────────────────────────────────────

    def _is_active(self) -> bool:
        return self._state != _S_INACTIVE

    def _is_conversational(self) -> bool:
        return self._state in (_S_LISTENING, _S_AT_DESTINATION)

    def _is_navigating(self) -> bool:
        return self._state in (_S_NAVIGATING, _S_RETURNING)

    # ── Service handlers ────────────────────────────────────────────────────────

    def _handle_start(self, request, response):
        with self._lock:
            if self._is_active():
                response.ok = True
                response.message = f'already active ({self._state})'
                return response
            if self._pipeline_ready:
                self._state = _S_LISTENING
                activate_now = True
            else:
                self._pending_start = True
                activate_now = False

        response.ok = True
        if activate_now:
            self._publish_state(active=True, reason='start_service')
            self._set_led(*_LED_LISTENING)
            self.get_logger().info('Session started.')
            response.message = 'ok'
        else:
            self._publish_state(active=False, reason='waiting_pipeline')
            self._set_led(*_LED_LOADING)
            missing = [n for n, ok in self._workers_ready.items() if not ok]
            self.get_logger().info(
                f'Start queued — waiting for workers: {", ".join(missing) or "?"}'
            )
            response.message = 'waiting for pipeline'
        return response

    def _handle_stop(self, request, response):
        self._end_session_gracefully(reason='stop_service')
        response.ok = True
        response.message = 'ok'
        return response

    # ── STT final handler ────────────────────────────────────────────────────────

    def _on_stt_final(self, msg: SttFinal) -> None:
        if not self._is_active():
            return

        text_lower = msg.text.lower().strip()
        if not text_lower:
            return

        # ── Navigation phase: only listen for the cancel keyword ────────────
        if self._is_navigating():
            if _matches_any(text_lower, _CANCEL_PHRASES):
                self.get_logger().info(f'Cancel during nav: "{msg.text}"')
                self._request_guide_cancel()
            # Drop everything else while the robot is moving.
            return

        # ── Conversational phase (LISTENING or AT_DESTINATION) ──────────────

        is_exit = _matches_any(text_lower, _EXIT_PHRASES)
        is_greeting = _is_bare_greeting(text_lower)

        # 1) Guest says goodbye (anywhere) → thank them, send the robot back to
        # the pickup point, and end the session.
        if is_exit:
            self.get_logger().info(f'Exit phrase: "{msg.text}"')
            self._end_session_gracefully(reason='exit_phrase')
            return

        # 2) Greeting shortcut — only when the guest said nothing but hello;
        # "xin chào, <question>" falls through to the LLM.
        if is_greeting:
            self.get_logger().info(f'Greeting: "{msg.text}"')
            self._speak_shortcut(_GREETING_TEXT)
            return

        # 3) Normal utterance — let the LLM answer. The LLM owns nav intent
        # detection via the `navigate_to_room` tool; it'll call /conversation/guide/start
        # directly when the guest asks to be guided somewhere.
        self._pub_filtered.publish(msg)

    # ── Guide bridge ────────────────────────────────────────────────────────────

    def _request_guide_start(self, room: str) -> None:
        if not self._cli_guide_start.service_is_ready():
            self.get_logger().warn('Guide service not ready — cannot dispatch.')
            self._speak_shortcut(
                'Xin lỗi, mình chưa kết nối được với hệ thống dẫn đường.'
            )
            return
        req = StartGuide.Request()
        req.room_name = room
        future = self._cli_guide_start.call_async(req)
        future.add_done_callback(self._on_guide_start_response)

    def _on_guide_start_response(self, future) -> None:
        try:
            res = future.result()
        except Exception as e:
            self.get_logger().error(f'StartGuide call failed: {e}')
            return
        if not res.ok:
            self.get_logger().warn(f'Guide refused: {res.message}')
            # Only re-prompt when we genuinely didn't understand the room.
            # If Nav2 is down ('nav2 unavailable') or a trip is already running
            # ('already busy'), stay silent and send nothing — no error speech.
            if res.message.startswith('no waypoint matched'):
                self._speak_shortcut(
                    'Xin lỗi, mình chưa rõ bạn muốn đến phòng nào, bạn nói lại giúp mình nhé.'
                )

    def _request_guide_cancel(self) -> None:
        if not self._cli_guide_cancel.service_is_ready():
            return
        self._cli_guide_cancel.call_async(Trigger.Request())

    # ── Guide state subscription ────────────────────────────────────────────────

    def _on_guide_state(self, msg: GuideState) -> None:
        if not self._is_active():
            return

        new_state = None
        if msg.state == _G_NAVIGATING:
            new_state = _S_NAVIGATING
        elif msg.state == _G_RETURNING:
            new_state = _S_RETURNING
        elif msg.state == _G_ARRIVED:
            new_state = _S_AT_DESTINATION
        elif msg.state == _G_IDLE:
            # Returning home succeeded, or transient idle → back to LISTENING.
            new_state = _S_LISTENING
        else:
            # FAILED / CANCELLED — guest can keep talking; LLM idles.
            new_state = _S_LISTENING

        with self._lock:
            if self._state == new_state or self._state == _S_INACTIVE:
                return
            self._state = new_state

        self.get_logger().info(f'Session state → {new_state}')
        # LED switches to cyan during motion, green otherwise.
        if new_state in (_S_NAVIGATING, _S_RETURNING):
            self._set_led(*_LED_NAVIGATING)
        else:
            self._set_led(*_LED_LISTENING)

    # ── TTS / LLM status → LED ───────────────────────────────────────────────────

    def _on_tts_status(self, msg: TtsStatus) -> None:
        if not self._is_active():
            return
        if msg.state == 'speaking':
            # Cancel any pending unmute — robot is speaking again
            if self._unmute_timer is not None:
                self._unmute_timer.cancel()
                self._unmute_timer = None
            self._set_stt_mute(True)
            self._set_led(*_LED_SPEAKING)
        elif msg.state == 'idle':
            # Restore the colour that matches the current phase.
            if self._is_navigating():
                self._set_led(*_LED_NAVIGATING)
            else:
                self._set_led(*_LED_LISTENING)
            if self._unmute_timer is not None:
                self._unmute_timer.cancel()
            self._unmute_timer = threading.Timer(self._TTS_UNMUTE_DELAY, self._do_unmute)
            self._unmute_timer.daemon = True
            self._unmute_timer.start()

    def _do_unmute(self) -> None:
        self._unmute_timer = None
        self._set_stt_mute(False)

    def _on_llm_token(self, msg: LlmToken) -> None:
        if not self._is_active():
            return
        # Only flash "thinking" blue when the LLM is actually streaming a reply.
        # Shortcut tokens (is_first AND is_last) and tokens during navigation
        # are routed through the same topic but shouldn't change the LED.
        if msg.is_first and not msg.is_last and self._is_conversational():
            self._set_led(*_LED_THINKING)

    # ── Worker readiness ────────────────────────────────────────────────────────

    def _on_worker_ready(self, name: str, ready: bool) -> None:
        with self._lock:
            if self._workers_ready.get(name) == ready:
                return
            self._workers_ready[name] = ready
            all_ready = all(self._workers_ready.values())
            became_ready = all_ready and not self._pipeline_ready
            if became_ready:
                self._pipeline_ready = True
            consume_pending = became_ready and self._pending_start
            if consume_pending:
                self._pending_start = False
                self._state = _S_LISTENING

        self.get_logger().info(f'Worker "{name}" ready={ready}.')
        if became_ready:
            self._pub_pipeline_ready.publish(Bool(data=True))
            self.get_logger().info('All workers ready — pipeline online.')
            if consume_pending:
                self._publish_state(active=True, reason='pipeline_ready')
                self._set_led(*_LED_LISTENING)
                self.get_logger().info('Session auto-started (deferred start).')
            else:
                # Idle but ready — switch from yellow to red.
                self._set_led(*_LED_OFF)

    # ── Heartbeat ────────────────────────────────────────────────────────────────

    def _heartbeat(self) -> None:
        """Re-publish current state so cross-machine subscribers converge quickly."""
        with self._lock:
            pipeline_ready = self._pipeline_ready
            active = self._is_active()
        self._pub_pipeline_ready.publish(Bool(data=pipeline_ready))
        if active:
            # Re-broadcast session-active so a late-joining panel shows green.
            self._publish_state(active=True, reason='heartbeat')

    # ── Helpers ──────────────────────────────────────────────────────────────────

    def _speak_shortcut(self, text: str) -> None:
        """Route a shortcut reply through the TTS worker via a single LlmToken."""
        token = LlmToken()
        token.stamp = self.get_clock().now().to_msg()
        token.seq = 0
        token.delta = text
        token.is_first = True
        token.is_last = True
        self._pub_tokens.publish(token)

    def _end_session_gracefully(self, reason: str) -> None:
        """Say goodbye + thanks, drive back to the pickup point, then end.

        guide_node + Nav2 carry the robot home on their own action client, so
        the return trip completes even after the session goes INACTIVE here.
        """
        was_active = self._is_active()
        was_navigating = self._is_navigating()
        if not was_active:
            self._stop_session(reason=reason)
            return

        # Speak the farewell first; guide_node will then announce the return.
        self._speak_shortcut(_FAREWELL_TEXT)

        # If the robot is mid-trip, cancel that goal so the return-home request
        # is not refused as "already busy".
        if was_navigating:
            self._request_guide_cancel()

        self._request_guide_start('diem_don_khach')
        self._stop_session(reason=reason)

    def _stop_session(self, reason: str) -> None:
        with self._lock:
            had_pending = self._pending_start
            self._pending_start = False
            if not self._is_active() and not had_pending:
                return
            self._state = _S_INACTIVE
            pipeline_ready = self._pipeline_ready
        self._publish_state(active=False, reason=reason)
        # If the pipeline finished loading, we go to red (idle but ready);
        # otherwise stay yellow until the workers finish.
        self._set_led(*(_LED_OFF if pipeline_ready else _LED_LOADING))
        self.get_logger().info(f'Session stopped ({reason}).')

    def _publish_state(self, active: bool, reason: str) -> None:
        msg = SessionState()
        msg.active = active
        msg.reason = reason
        self._pub_state.publish(msg)

    def _set_stt_mute(self, muted: bool) -> None:
        self._pub_stt_mute.publish(Bool(data=muted))

    def _set_led(self, r: float, g: float, b: float, a: float) -> None:
        msg = ColorRGBA()
        msg.r = r
        msg.g = g
        msg.b = b
        msg.a = a
        self._pub_led.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SessionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
