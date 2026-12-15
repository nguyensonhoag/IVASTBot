#!/usr/bin/env python3
"""
chatbot_ui_node.py — PyQt5 kiosk UI for iVASTBot.

Status indicator (top-right circle):
  Yellow  — pipeline loading / waiting for session_node
  Green   — session active, listening
  Blue    — LLM thinking
  Magenta — TTS speaking
  Red     — session inactive or error

Chat box streams conversation token by token like ChatGPT:
  User messages  → right-aligned blue bubble
  Bot messages   → left-aligned dark bubble, streamed live

Buttons:
  "Bắt đầu trò chuyện" → /conversation/session/start
  "Kết thúc"           → /conversation/session/stop

Run:
  ros2 run conversation_pipeline chatbot_ui
"""

import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import Bool

from conversation_msgs.msg import LlmToken, SessionState, SttFinal, SttPartial, TtsStatus
from conversation_msgs.srv import StartSession, StopSession

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QVBoxLayout, QHBoxLayout, QFrame,
    QPushButton, QLabel, QTextBrowser,
)
from PyQt5.QtCore import Qt, pyqtSignal, QObject
from PyQt5.QtGui import QFont, QTextCursor


# ── QoS ───────────────────────────────────────────────────────────────────────
_TRANSIENT_LOCAL = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    depth=1,
)

# ── Color palette ─────────────────────────────────────────────────────────────
_C = {
    'bg':         '#0f0f1a',
    'header':     '#16213e',
    'user_bubble':'#1565c0',
    'bot_bubble': '#1e1e2e',
    'text':       '#e8e8f0',
    'subtext':    '#7070a0',
    'border':     '#2a2a4a',
    'btn_start':  '#2e7d32',
    'btn_stop':   '#b71c1c',
    'btn_dis':    '#333',
    'ind': {
        'yellow':  '#f9a825',
        'green':   '#43a047',
        'blue':    '#1e88e5',
        'magenta': '#ab47bc',
        'red':     '#e53935',
    },
}


# ── Cross-thread signal bus ───────────────────────────────────────────────────
class _Signals(QObject):
    ready           = pyqtSignal()
    pipeline_ready  = pyqtSignal(bool)             # all workers loaded
    session_changed = pyqtSignal(bool, str)        # active, reason
    stt_partial     = pyqtSignal(str)              # status_vi
    stt_final       = pyqtSignal(str)              # transcribed user text
    llm_token       = pyqtSignal(str, bool, bool)  # delta, is_first, is_last
    tts_status      = pyqtSignal(str)              # 'speaking' | 'idle'


# ── ROS2 node (spins on background thread) ────────────────────────────────────
class ChatbotUiNode(Node):
    def __init__(self, sig: _Signals):
        super().__init__('chatbot_ui')
        self._sig = sig
        cb = ReentrantCallbackGroup()

        self._start_cli = self.create_client(StartSession, '/conversation/session/start')
        self._stop_cli  = self.create_client(StopSession,  '/conversation/session/stop')
        self._ready_timer = self.create_timer(0.5, self._poll_ready)
        self._services_ready = False

        self.create_subscription(
            SessionState, '/conversation/session/state',
            lambda m: sig.session_changed.emit(m.active, m.reason),
            _TRANSIENT_LOCAL, callback_group=cb,
        )
        self.create_subscription(
            SttPartial, '/conversation/stt/partial',
            lambda m: sig.stt_partial.emit(m.status_vi),
            10, callback_group=cb,
        )
        self.create_subscription(
            SttFinal, '/conversation/stt/final',
            lambda m: sig.stt_final.emit(m.text),
            10, callback_group=cb,
        )
        self.create_subscription(
            LlmToken, '/conversation/llm/tokens',
            lambda m: sig.llm_token.emit(m.delta, m.is_first, m.is_last),
            100, callback_group=cb,
        )
        self.create_subscription(
            TtsStatus, '/conversation/tts/status',
            lambda m: sig.tts_status.emit(m.state),
            10, callback_group=cb,
        )
        self.create_subscription(
            Bool, '/conversation/pipeline/ready',
            lambda m: sig.pipeline_ready.emit(m.data),
            _TRANSIENT_LOCAL, callback_group=cb,
        )

    def _poll_ready(self):
        if not self._services_ready and self._start_cli.service_is_ready():
            self._services_ready = True
            self._sig.ready.emit()
            self._ready_timer.cancel()

    def start_session(self):
        if self._start_cli.service_is_ready():
            self._start_cli.call_async(StartSession.Request())

    def stop_session(self):
        if self._stop_cli.service_is_ready():
            self._stop_cli.call_async(StopSession.Request())


# ── Chat display widget ───────────────────────────────────────────────────────
class ChatDisplay(QTextBrowser):
    """Scrollable chat area that renders conversation as styled HTML bubbles."""

    def __init__(self):
        super().__init__()
        self.setReadOnly(True)
        self.setOpenLinks(False)
        self._messages: list[dict] = []  # {'role': 'user'|'bot', 'text': str}
        self._streaming = False
        self.setStyleSheet(
            f'QTextBrowser {{'
            f'  background: {_C["bg"]}; border: none; padding: 16px;'
            f'}}'
            f'QScrollBar:vertical {{'
            f'  background: {_C["header"]}; width: 6px; margin: 0;'
            f'}}'
            f'QScrollBar::handle:vertical {{'
            f'  background: #444; border-radius: 3px; min-height: 30px;'
            f'}}'
            f'QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{'
            f'  height: 0px;'
            f'}}'
        )
        self._render()

    def add_user(self, text: str) -> None:
        self._messages.append({'role': 'user', 'text': text})
        self._streaming = False
        self._render()

    def start_bot(self) -> None:
        self._messages.append({'role': 'bot', 'text': ''})
        self._streaming = True
        self._render()

    def append_token(self, delta: str) -> None:
        if self._streaming and self._messages:
            self._messages[-1]['text'] += delta
            self._render()

    def finalize_bot(self) -> None:
        self._streaming = False
        self._render()

    def clear_chat(self) -> None:
        self._messages.clear()
        self._streaming = False
        self._render()

    def _render(self) -> None:
        lines = [
            f'<html><body style="'
            f'background:{_C["bg"]}; color:{_C["text"]}; '
            f'font-family:Arial,sans-serif; font-size:13pt; margin:0; padding:4px;">'
        ]
        for msg in self._messages:
            text = self._esc(msg['text'])
            if msg['role'] == 'user':
                lines.append(
                    f'<div style="text-align:right; margin:10px 0;">'
                    f'<span style="display:inline-block; background:{_C["user_bubble"]}; '
                    f'color:#fff; padding:10px 16px; border-radius:18px 18px 4px 18px; '
                    f'max-width:68%; text-align:left; word-break:break-word;">'
                    f'<span style="font-size:10pt; opacity:0.75;">Bạn</span><br>{text}'
                    f'</span></div>'
                )
            else:
                cursor = '<span style="opacity:0.6;">▌</span>' if (
                    self._streaming and msg is self._messages[-1]
                ) else ''
                lines.append(
                    f'<div style="text-align:left; margin:10px 0;">'
                    f'<span style="display:inline-block; background:{_C["bot_bubble"]}; '
                    f'color:{_C["text"]}; padding:10px 16px; '
                    f'border-radius:18px 18px 18px 4px; border:1px solid {_C["border"]}; '
                    f'max-width:68%; word-break:break-word;">'
                    f'<span style="font-size:10pt; opacity:0.75;">🤖 iVASTBot</span>'
                    f'<br>{text}{cursor}'
                    f'</span></div>'
                )
        lines.append('</body></html>')

        bar = self.verticalScrollBar()
        at_bottom = bar.value() >= bar.maximum() - 40

        self.setHtml(''.join(lines))

        if at_bottom or self._streaming:
            bar.setValue(bar.maximum())

    @staticmethod
    def _esc(s: str) -> str:
        return (s.replace('&', '&amp;')
                 .replace('<', '&lt;')
                 .replace('>', '&gt;')
                 .replace('\n', '<br>'))


# ── Main window ───────────────────────────────────────────────────────────────
class ChatWindow(QMainWindow):
    def __init__(self, node: ChatbotUiNode, sig: _Signals):
        super().__init__()
        self._node = node
        self._session_active = False
        self._pipeline_ready = False
        self._setup_ui()
        self._connect(sig)

    def _setup_ui(self):
        self.setWindowTitle('iVASTBot')
        self.setMinimumSize(900, 640)

        root = QWidget()
        root.setStyleSheet(f'background: {_C["bg"]};')
        self.setCentralWidget(root)
        vbox = QVBoxLayout(root)
        vbox.setContentsMargins(0, 0, 0, 0)
        vbox.setSpacing(0)

        # ── Header ────────────────────────────────────────────────────────────
        header = QFrame()
        header.setFixedHeight(68)
        header.setStyleSheet(
            f'background: {_C["header"]}; '
            f'border-bottom: 1px solid {_C["border"]};'
        )
        hdr = QHBoxLayout(header)
        hdr.setContentsMargins(24, 0, 24, 0)

        title = QLabel('🤖  iVASTBot')
        title.setStyleSheet(
            f'color: {_C["text"]}; font-size: 20pt; font-weight: bold; background: transparent;'
        )
        hdr.addWidget(title)
        hdr.addStretch()

        self._ind_label = QLabel('Đang tải...')
        self._ind_label.setStyleSheet(
            f'color: {_C["subtext"]}; font-size: 11pt; background: transparent; margin-right: 8px;'
        )
        self._indicator = QLabel('●')
        self._indicator.setStyleSheet(
            f'color: {_C["ind"]["yellow"]}; font-size: 26pt; background: transparent;'
        )
        hdr.addWidget(self._ind_label)
        hdr.addWidget(self._indicator)

        vbox.addWidget(header)

        # ── Chat display ──────────────────────────────────────────────────────
        self._chat = ChatDisplay()
        vbox.addWidget(self._chat, stretch=1)

        # ── Status bar ────────────────────────────────────────────────────────
        self._status = QLabel('Đang kết nối đến pipeline...')
        self._status.setAlignment(Qt.AlignCenter)
        self._status.setFixedHeight(34)
        self._status.setStyleSheet(
            f'color: {_C["subtext"]}; font-size: 10pt; '
            f'background: {_C["header"]}; border-top: 1px solid {_C["border"]};'
        )
        vbox.addWidget(self._status)

        # ── Button bar ────────────────────────────────────────────────────────
        btn_bar = QFrame()
        btn_bar.setFixedHeight(68)
        btn_bar.setStyleSheet(
            f'background: {_C["header"]}; border-top: 1px solid {_C["border"]};'
        )
        btns = QHBoxLayout(btn_bar)
        btns.setContentsMargins(24, 12, 24, 12)
        btns.setSpacing(16)

        self._btn_start = QPushButton('▶   Bắt đầu trò chuyện')
        self._btn_stop  = QPushButton('■   Kết thúc')

        for btn in (self._btn_start, self._btn_stop):
            btn.setFixedHeight(44)
            btn.setFont(QFont('Arial', 12, QFont.Bold))
            btn.setCursor(Qt.PointingHandCursor)

        self._btn_start.setStyleSheet(self._btn_css(_C['btn_start']))
        self._btn_stop.setStyleSheet(self._btn_css(_C['btn_stop']))
        self._btn_start.setEnabled(False)   # disabled until pipeline ready
        self._btn_stop.setEnabled(False)

        self._btn_start.clicked.connect(self._on_start)
        self._btn_stop.clicked.connect(self._on_stop)

        btns.addStretch()
        btns.addWidget(self._btn_start)
        btns.addWidget(self._btn_stop)
        btns.addStretch()

        vbox.addWidget(btn_bar)

    @staticmethod
    def _btn_css(color: str) -> str:
        return (
            f'QPushButton {{'
            f'  background: {color}; color: white; border: none;'
            f'  border-radius: 8px; padding: 0 28px;'
            f'}}'
            f'QPushButton:hover {{ background: {color}cc; }}'
            f'QPushButton:pressed {{ background: {color}99; }}'
            f'QPushButton:disabled {{ background: {_C["btn_dis"]}; color: #666; }}'
        )

    def _connect(self, sig: _Signals):
        sig.ready.connect(self._on_ready)
        sig.pipeline_ready.connect(self._on_pipeline_ready)
        sig.session_changed.connect(self._on_session_changed)
        sig.stt_partial.connect(self._on_stt_partial)
        sig.stt_final.connect(self._on_stt_final)
        sig.llm_token.connect(self._on_llm_token)
        sig.tts_status.connect(self._on_tts_status)

    # ── Slot handlers (always GUI thread via Qt signal dispatch) ──────────────

    def _on_ready(self):
        # session_node service is reachable — let the user press Start even if
        # other workers are still loading; session_node will defer activation.
        self._btn_start.setEnabled(True)
        if self._pipeline_ready:
            self._set_indicator('green', 'Sẵn sàng')
            self._status.setText('Nhấn "Bắt đầu trò chuyện" để bắt đầu')
        else:
            self._set_indicator('yellow', 'Xin chờ một xíu')
            self._status.setText('Xin lỗi bạn chờ một xíu nhé')

    def _on_pipeline_ready(self, ready: bool):
        self._pipeline_ready = ready
        if ready and not self._session_active:
            self._set_indicator('green', 'Sẵn sàng')
            self._status.setText('Nhấn "Bắt đầu trò chuyện" để bắt đầu')

    def _on_session_changed(self, active: bool, reason: str):
        self._session_active = active
        if active:
            self._set_indicator('green', 'Đang lắng nghe')
            self._status.setText('Đang lắng nghe...')
            self._btn_start.setEnabled(False)
            self._btn_stop.setEnabled(True)
            return
        if reason == 'waiting_pipeline':
            self._set_indicator('yellow', 'Xin chờ một xíu')
            self._status.setText('Xin lỗi bạn chờ một xíu nhé')
            self._btn_start.setEnabled(False)
            self._btn_stop.setEnabled(False)
            return
        if reason in ('init', 'heartbeat'):
            # Initial broadcast / periodic keep-alive — preserve loading state.
            return
        self._set_indicator('red', 'Đã dừng')
        self._status.setText('Phiên hội thoại đã kết thúc')
        self._btn_start.setEnabled(True)
        self._btn_stop.setEnabled(False)

    def _on_stt_partial(self, status_vi: str):
        if self._session_active:
            self._status.setText(status_vi)

    def _on_stt_final(self, text: str):
        self._chat.add_user(text)
        self._status.setText('Đang suy nghĩ...')

    def _on_llm_token(self, delta: str, is_first: bool, is_last: bool):
        if is_first:
            self._chat.start_bot()
            self._set_indicator('blue', 'Đang suy nghĩ')
        if delta:
            self._chat.append_token(delta)
        if is_last:
            self._chat.finalize_bot()

    def _on_tts_status(self, state: str):
        if state == 'speaking':
            self._set_indicator('magenta', 'Đang nói')
            self._status.setText('iVASTBot đang nói...')
        elif state == 'idle' and self._session_active:
            self._set_indicator('green', 'Đang lắng nghe')
            self._status.setText('Đang lắng nghe...')

    def _on_start(self):
        self._btn_start.setEnabled(False)
        self._chat.clear_chat()
        self._node.start_session()

    def _on_stop(self):
        self._btn_stop.setEnabled(False)
        self._node.stop_session()
        self._chat.clear_chat()

    def _set_indicator(self, color: str, label: str):
        hex_c = _C['ind'].get(color, '#888')
        self._indicator.setStyleSheet(
            f'color: {hex_c}; font-size: 26pt; background: transparent;'
        )
        self._ind_label.setText(label)

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Escape:
            self.close()


# ── Entry point ───────────────────────────────────────────────────────────────
def main(args=None):
    rclpy.init(args=args)
    app = QApplication(sys.argv)
    app.setStyle('Fusion')

    sig = _Signals()
    node = ChatbotUiNode(sig)

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    window = ChatWindow(node, sig)
    window.showMaximized()

    rc = app.exec_()
    executor.shutdown()
    rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
