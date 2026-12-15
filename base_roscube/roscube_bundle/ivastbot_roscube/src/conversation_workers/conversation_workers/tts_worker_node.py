import queue
import threading

import numpy as np
import sounddevice as sd

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import Bool

from conversation_msgs.msg import LlmToken, TtsStatus

from vieneu import Vieneu


# VieNeu always emits 24 kHz mono waveforms.
_SAMPLE_RATE = 24000

_TRANSIENT_LOCAL = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    depth=1,
)

# Sentinel pushed onto the queue to stop the playback thread on shutdown
_STOP_SENTINEL = object()


class TtsWorkerNode(Node):
    def __init__(self):
        super().__init__('tts_worker')

        # 'turbo' is the CPU-friendly GGUF/ONNX backend; 'standard' needs a GPU.
        self.declare_parameter('tts_mode', 'turbo')
        self.declare_parameter('emotion', 'natural')
        # Optional preset voice id (see `Vieneu.list_preset_voices()`); empty = model default.
        self.declare_parameter('voice_preset', '')
        # Optional 3–5 s reference WAV for zero-shot voice cloning; wins over voice_preset.
        self.declare_parameter('ref_audio_path', '')
        self.declare_parameter('tts_min_chunk_chars', 40)

        self._min_chunk_chars = self.get_parameter('tts_min_chunk_chars').value

        mode = self.get_parameter('tts_mode').value
        emotion = self.get_parameter('emotion').value
        self.get_logger().info(f'Loading VieNeu (mode={mode}, emotion={emotion})…')
        self._tts = Vieneu(mode=mode, emotion=emotion)
        self._voice = self._resolve_voice()
        self._warmup()

        # Per-response token accumulation buffer
        self._token_buf = ''

        # Playback queue — strings (one chunk each) or _STOP_SENTINEL
        self._play_queue: queue.Queue = queue.Queue()
        self._playback_thread = threading.Thread(
            target=self._playback_loop, daemon=True, name='tts_playback'
        )
        self._playback_thread.start()

        # ── Publishers ─────────────────────────────────────────────────────────
        self._pub_status = self.create_publisher(TtsStatus, '/conversation/tts/status', 10)

        # ── Subscriptions ──────────────────────────────────────────────────────
        cb = ReentrantCallbackGroup()
        self.create_subscription(
            LlmToken,
            '/conversation/llm/tokens',
            self._on_token,
            100,
            callback_group=cb,
        )

        # Latched readiness signal — session_node holds the pipeline in
        # "waiting" until every worker has published ready=True.
        self._pub_ready = self.create_publisher(
            Bool, '/conversation/tts/ready', _TRANSIENT_LOCAL
        )
        self._pub_ready.publish(Bool(data=True))
        self.get_logger().info('TTS worker ready.')

    # ── Voice + warmup ──────────────────────────────────────────────────────────

    def _resolve_voice(self):
        ref_path = self.get_parameter('ref_audio_path').value
        if ref_path:
            self.get_logger().info(f'Cloning voice from reference audio: {ref_path}')
            return self._tts.encode_reference(ref_path)

        preset = self.get_parameter('voice_preset').value
        if preset:
            self.get_logger().info(f'Using preset voice: {preset}')
            return self._tts.get_preset_voice(preset)

        return None

    def _warmup(self) -> None:
        # First inference JIT-loads the ONNX/GGUF graphs; do it now so the first
        # real utterance is not delayed by several seconds.
        try:
            kwargs = {'text': 'Xin chào.'}
            if self._voice is not None:
                kwargs['voice'] = self._voice
            self._tts.infer(**kwargs)
            self.get_logger().info('VieNeu warmup complete.')
        except Exception as e:
            self.get_logger().warn(f'VieNeu warmup failed (will retry on first utterance): {e}')

    # ── Token accumulation (runs in ROS callback — no blocking allowed) ──────────

    def _on_token(self, msg: LlmToken) -> None:
        if msg.is_first:
            self._token_buf = ''

        self._token_buf += msg.delta

        # Flush when a sentence boundary is reached at sufficient length,
        # or unconditionally when the LLM signals end-of-response.
        flush = (msg.is_last and self._token_buf.strip()) or (
            self._token_buf.rstrip().endswith('.')
            and len(self._token_buf) >= self._min_chunk_chars
        )

        if flush:
            chunk = self._token_buf.strip()
            self._token_buf = ''
            if chunk:
                self._play_queue.put(chunk)

    # ── Dedicated playback thread ────────────────────────────────────────────────
    # sd.wait() is blocking — it must never run inside a ROS executor callback.

    def _playback_loop(self) -> None:
        while True:
            item = self._play_queue.get()
            if item is _STOP_SENTINEL:
                break
            try:
                self._speak(item)
            except Exception as e:
                self.get_logger().error(f'TTS error: {e}')
                self._publish_status('error', '')
            finally:
                self._play_queue.task_done()

    def _speak(self, text: str) -> None:
        self.get_logger().info(f'TTS speaking: "{text[:50]}..."')
        self._publish_status('speaking', text)
        try:
            kwargs = {'text': text}
            if self._voice is not None:
                kwargs['voice'] = self._voice
            audio = self._tts.infer(**kwargs)
            audio = np.asarray(audio, dtype=np.float32).squeeze()
            sd.play(audio, samplerate=_SAMPLE_RATE)
            sd.wait()
        finally:
            self._publish_status('idle', '')

    def _publish_status(self, state: str, chunk_text: str) -> None:
        msg = TtsStatus()
        msg.stamp = self.get_clock().now().to_msg()
        msg.state = state
        msg.chunk_text = chunk_text
        self._pub_status.publish(msg)

    def destroy_node(self) -> None:
        self._play_queue.put(_STOP_SENTINEL)
        self._playback_thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TtsWorkerNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
