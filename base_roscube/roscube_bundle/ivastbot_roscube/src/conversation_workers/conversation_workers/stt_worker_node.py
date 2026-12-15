import os
import threading
import time

import numpy as np
import soundfile as sf
import torch
from transformers import (
    AutoFeatureExtractor,
    AutoModelForSpeechSeq2Seq,
    AutoTokenizer,
    pipeline,
)

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from audio_common_msgs.msg import AudioData
from std_msgs.msg import Bool, Int32

from conversation_msgs.msg import SessionState, SttFinal, SttPartial


_TRANSIENT_LOCAL = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    depth=1,
)


class SttWorkerNode(Node):
    def __init__(self):
        super().__init__('stt_worker')

        self.declare_parameter('whisper_model', 'vinai/PhoWhisper-base')
        self.declare_parameter('sample_rate', 16000)
        self.declare_parameter('enable_software_denoise', False)
        self.declare_parameter('energy_threshold', 1000.0)
        self.declare_parameter(
            'ws_root',
            os.environ.get('WS_ROOT', os.path.expanduser('~/Documents/conversation_ws')),
        )

        model_name = self.get_parameter('whisper_model').value
        self._sample_rate = self.get_parameter('sample_rate').value
        self._ws_root = self.get_parameter('ws_root').value
        self._energy_threshold = self.get_parameter('energy_threshold').value

        self._session_active = False
        self._muted = False
        self._latest_doa = -1
        self._lock = threading.Lock()

        # ── Load model ─────────────────────────────────────────────────────────
        self.get_logger().info(f'Loading {model_name}...')
        device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        # Use half precision on the GPU: ~2x faster and ~half the VRAM, which
        # lets the larger PhoWhisper models fit comfortably on an 8 GB card.
        # CPU stays in float32 (no fp16 kernels there).
        torch_dtype = torch.float16 if device == 'cuda:0' else torch.float32
        self.get_logger().info(f'Device: {device} (dtype={torch_dtype})')

        model = AutoModelForSpeechSeq2Seq.from_pretrained(
            model_name, torch_dtype=torch_dtype
        ).to(device)
        tokenizer = AutoTokenizer.from_pretrained(model_name)
        feature_extractor = AutoFeatureExtractor.from_pretrained(model_name)
        hf_device = 0 if device == 'cuda:0' else -1
        self._transcriber = pipeline(
            'automatic-speech-recognition',
            model=model,
            tokenizer=tokenizer,
            feature_extractor=feature_extractor,
            torch_dtype=torch_dtype,
            device=hf_device,
        )

        # JIT warmup — ensures first real utterance is fast
        self.get_logger().info('Warming up PhoWhisper...')
        dummy = np.zeros(self._sample_rate, dtype=np.int16)
        warmup_path = '/tmp/stt_warmup.wav'
        sf.write(warmup_path, dummy, self._sample_rate, subtype='PCM_16')
        self._transcriber(warmup_path)
        self.get_logger().info('PhoWhisper ready.')

        # ── Publishers ─────────────────────────────────────────────────────────
        self._pub_partial = self.create_publisher(SttPartial, '/conversation/stt/partial', 10)
        self._pub_final = self.create_publisher(SttFinal, '/conversation/stt/final', 10)

        # ── Subscriptions ──────────────────────────────────────────────────────
        cb = ReentrantCallbackGroup()

        self.create_subscription(
            SessionState,
            '/conversation/session/state',
            self._on_session_state,
            _TRANSIENT_LOCAL,
            callback_group=cb,
        )
        self.create_subscription(
            Bool,
            '/vad',
            self._on_vad,
            _TRANSIENT_LOCAL,
            callback_group=cb,
        )
        self.create_subscription(
            Int32,
            '/doa_raw',
            self._on_doa,
            _TRANSIENT_LOCAL,
            callback_group=cb,
        )
        self.create_subscription(
            Bool,
            '/conversation/stt/mute',
            self._on_mute,
            10,
            callback_group=cb,
        )
        self.create_subscription(
            AudioData,
            '/speech_audio',
            self._on_speech_audio,
            10,
            callback_group=cb,
        )

        # Latched readiness signal — session_node holds the pipeline in
        # "waiting" until every worker has published ready=True.
        self._pub_ready = self.create_publisher(
            Bool, '/conversation/stt/ready', _TRANSIENT_LOCAL
        )
        self._pub_ready.publish(Bool(data=True))
        self.get_logger().info('STT worker ready.')

    # ── Callbacks ───────────────────────────────────────────────────────────────

    def _on_session_state(self, msg: SessionState) -> None:
        self._session_active = msg.active

    def _on_mute(self, msg: Bool) -> None:
        self._muted = msg.data
        state = 'MUTED' if msg.data else 'UNMUTED'
        self.get_logger().info(f'STT {state} (TTS echo guard)')

    def _on_vad(self, msg: Bool) -> None:
        partial = SttPartial()
        partial.stamp = self.get_clock().now().to_msg()
        partial.speaking = msg.data
        partial.status_vi = 'Đang nghe...' if msg.data else 'Đang xử lý...'
        self._pub_partial.publish(partial)

    def _on_doa(self, msg: Int32) -> None:
        self._latest_doa = msg.data

    def _on_speech_audio(self, msg: AudioData) -> None:
        if not self._session_active or self._muted:
            return

        # Non-blocking acquire — drop the utterance if inference is already running
        if not self._lock.acquire(blocking=False):
            busy = SttPartial()
            busy.stamp = self.get_clock().now().to_msg()
            busy.speaking = False
            busy.status_vi = 'Đang xử lý...'
            self._pub_partial.publish(busy)
            return

        try:
            self._transcribe(bytes(msg.data))
        finally:
            self._lock.release()

    # ── Transcription ───────────────────────────────────────────────────────────

    def _transcribe(self, raw_bytes: bytes) -> None:
        audio = np.frombuffer(raw_bytes, dtype=np.int16)

        rms = float(np.sqrt(np.mean(audio.astype(np.float32) ** 2)))
        if rms < self._energy_threshold:
            self.get_logger().debug(f'RMS {rms:.1f} below threshold — skipping.')
            return

        ts = int(time.time() * 1000)
        req_dir = os.path.join(self._ws_root, 'requests', str(ts))
        os.makedirs(req_dir, exist_ok=True)
        audio_path = os.path.join(req_dir, 'utt.wav')
        sf.write(audio_path, audio, self._sample_rate, subtype='PCM_16')

        t0 = time.time()
        result = self._transcriber(audio_path)
        elapsed = time.time() - t0

        text = result['text'].strip()
        if not text:
            self.get_logger().debug('Empty transcript — skipping publish.')
            return

        final = SttFinal()
        final.stamp = self.get_clock().now().to_msg()
        final.text = text
        final.duration_s = float(elapsed)
        final.audio_path = audio_path
        final.doa_deg = self._latest_doa
        self._pub_final.publish(final)

        self.get_logger().info(f'STT [rms={rms:.0f}]: "{text}" ({elapsed:.2f}s)')


def main(args=None):
    rclpy.init(args=args)
    node = SttWorkerNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
