#!/usr/bin/env python3
"""
blink500_node.py — ROS2 driver for Saramonic Blink500 B2+ USB wireless microphone.

Drop-in replacement for respeaker_ros. Publishes the identical interface so
stt_worker works without any changes:
  /vad          (std_msgs/Bool)               — True while speech is detected
  /doa_raw      (std_msgs/Int32)              — always 0 (no DOA on single mic)
  /speech_audio (audio_common_msgs/AudioData) — complete utterance after speech ends

The Blink500 B2+ receiver (RXD) is a stereo USB device:
  channel 0 = left  = Transmitter A (TX1)
  channel 1 = right = Transmitter B (TX2)

Startup prints all available input devices to help identify the device index.

Parameters:
  device              (str,   '')      Name substring to match (e.g. 'USB PnP').
                                       Empty = auto-detect first USB input device.
  sample_rate         (int,   16000)   Output sample rate expected by stt_worker.
  capture_rate        (int,   0)       Device capture rate. 0 = same as sample_rate.
                                       Set to 48000 if device does not support 16kHz;
                                       scipy resampling is applied automatically.
  channel             (int,   0)       Which receiver channel to use (0=TX1, 1=TX2).
  energy_threshold    (float, 300.0)   RMS amplitude VAD threshold (int16 scale).
                                       Lower = more sensitive, higher = less sensitive.
  speech_prefetch     (float, 0.5)     Seconds of pre-speech audio to prepend.
  speech_continuation (float, 0.5)     Seconds of silence before utterance is closed.
  speech_min_duration (float, 0.3)     Utterances shorter than this are dropped.
  speech_max_duration (float, 10.0)    Utterances are trimmed to this length.
"""

import queue
import threading
import numpy as np
import sounddevice as sd

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from std_msgs.msg import Bool, Int32
from audio_common_msgs.msg import AudioData


class Blink500Node(Node):
    def __init__(self):
        super().__init__('blink500_node')

        # ── Parameters ────────────────────────────────────────────────────────
        self.declare_parameter('device', '')
        self.declare_parameter('sample_rate', 16000)
        self.declare_parameter('capture_rate', 0)
        self.declare_parameter('channel', 0)
        self.declare_parameter('energy_threshold', 300.0)
        self.declare_parameter('speech_prefetch', 0.5)
        self.declare_parameter('speech_continuation', 0.5)
        self.declare_parameter('speech_min_duration', 0.3)
        self.declare_parameter('speech_max_duration', 10.0)

        self._target_rate  = self.get_parameter('sample_rate').value
        cap_rate           = self.get_parameter('capture_rate').value
        self._capture_rate = cap_rate if cap_rate > 0 else self._target_rate
        self._channel      = self.get_parameter('channel').value
        self._threshold    = self.get_parameter('energy_threshold').value
        self._prefetch_sec = self.get_parameter('speech_prefetch').value
        self._cont_sec     = self.get_parameter('speech_continuation').value
        self._min_dur      = self.get_parameter('speech_min_duration').value
        self._max_dur      = self.get_parameter('speech_max_duration').value
        device_hint        = self.get_parameter('device').value

        # ── List devices at startup ───────────────────────────────────────────
        self._log_devices()
        self._device_index = self._find_device(device_hint)

        # ── VAD timing ───────────────────────────────────────────────────────
        self._frame_ms      = 30   # ms per processing frame
        self._frame_samples = int(self._capture_rate * self._frame_ms / 1000)
        self._cont_frames   = max(1, int(self._cont_sec   * 1000 / self._frame_ms))
        self._prefetch_max  = max(1, int(self._prefetch_sec * 1000 / self._frame_ms))

        # ── Resampler (only created if capture_rate != target_rate) ───────────
        self._resample_fn  = None
        self._resamp_up    = 1
        self._resamp_dn    = 1
        if self._capture_rate != self._target_rate:
            from scipy.signal import resample_poly
            import math
            g = math.gcd(self._target_rate, self._capture_rate)
            self._resamp_up   = self._target_rate // g
            self._resamp_dn   = self._capture_rate // g
            self._resample_fn = resample_poly
            self.get_logger().info(
                f'Resampling {self._capture_rate} → {self._target_rate} Hz '
                f'(up={self._resamp_up}, down={self._resamp_dn})'
            )

        # ── Publishers (latching QoS matches respeaker_ros) ───────────────────
        latch = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_vad   = self.create_publisher(Bool,      'vad',          latch)
        self._pub_doa   = self.create_publisher(Int32,     'doa_raw',      latch)
        self._pub_audio = self.create_publisher(AudioData, 'speech_audio', 10)

        # Seed latching DOA once — no direction info available
        self._pub_doa.publish(Int32(data=0))

        # ── Audio frame queue + processing thread ─────────────────────────────
        self._q = queue.Queue(maxsize=500)
        self._proc_thread = threading.Thread(
            target=self._process_loop, daemon=True, name='blink500_proc'
        )
        self._proc_thread.start()

        # ── Open audio stream ─────────────────────────────────────────────────
        n_ch = max(self._channel + 1, 1)
        self._stream = sd.InputStream(
            device=self._device_index,
            samplerate=self._capture_rate,
            channels=n_ch,
            dtype='float32',   # PortAudio converts from device native (e.g. S24_3LE)
            blocksize=self._frame_samples,
            callback=self._audio_callback,
        )
        self._stream.start()

        self.get_logger().info(
            f'Blink500 ready — device={self._device_index}, '
            f'capture={self._capture_rate} Hz, STT={self._target_rate} Hz, '
            f'channel={self._channel}, threshold={self._threshold}'
        )

    # ── Device helpers ────────────────────────────────────────────────────────

    def _log_devices(self) -> None:
        self.get_logger().info('Available audio input devices:')
        for i, dev in enumerate(sd.query_devices()):
            if dev['max_input_channels'] > 0:
                self.get_logger().info(
                    f'  [{i}] {dev["name"]}  '
                    f'(max_in={dev["max_input_channels"]}, '
                    f'default_rate={int(dev["default_samplerate"])} Hz)'
                )

    def _find_device(self, hint: str) -> 'int | None':
        keywords = ('usb', 'saramonic', 'blink', 'pnp', 'wireless')
        for i, dev in enumerate(sd.query_devices()):
            if dev['max_input_channels'] < 1:
                continue
            name = dev['name'].lower()
            if hint and hint.lower() in name:
                self.get_logger().info(f'Using device [{i}]: {dev["name"]}')
                return i
            if not hint and any(k in name for k in keywords):
                self.get_logger().info(f'Auto-selected device [{i}]: {dev["name"]}')
                return i
        self.get_logger().warn(
            'No USB audio device found — using system default input.\n'
            'Set the "device" parameter to a substring of your device name '
            '(see device list above).'
        )
        return None

    # ── Audio callback (sounddevice real-time thread — keep minimal) ──────────

    def _audio_callback(
        self, indata: np.ndarray, frames: int, time, status
    ) -> None:
        if status:
            self.get_logger().warn(f'Stream status: {status}', throttle_duration_sec=5.0)
        ch = self._channel if indata.shape[1] > self._channel else 0
        try:
            self._q.put_nowait(indata[:, ch].copy())
        except queue.Full:
            pass  # drop frame under load rather than block the audio thread

    # ── Processing loop (dedicated thread) ────────────────────────────────────

    def _process_loop(self) -> None:
        prefetch: list  = []   # ring buffer of frames before speech starts
        speech_buf: list = []  # accumulates frames during an utterance
        speaking         = False
        silence_frames   = 0

        while True:
            try:
                frame: np.ndarray = self._q.get(timeout=1.0)
            except queue.Empty:
                continue

            # Resample to STT rate if capture rate differs (still float32)
            if self._resample_fn is not None:
                frame = self._resample_fn(
                    frame, self._resamp_up, self._resamp_dn
                ).astype(np.float32)

            # Convert float32 [-1.0, 1.0] → int16 for STT and RMS calculation
            frame = (frame * 32767).clip(-32768, 32767).astype(np.int16)

            rms = float(np.sqrt(np.mean(frame.astype(np.float64) ** 2)))
            is_speech = rms > self._threshold

            if is_speech:
                silence_frames = 0
                if not speaking:
                    speaking = True
                    # Prepend pre-speech audio so the beginning of words isn't clipped
                    speech_buf = list(prefetch)
                    prefetch = []
                    self._pub_vad.publish(Bool(data=True))
                    self.get_logger().debug(f'Speech START rms={rms:.0f}')
                speech_buf.append(frame.tobytes())

            else:  # silence
                if speaking:
                    silence_frames += 1
                    speech_buf.append(frame.tobytes())  # keep trailing silence
                    if silence_frames >= self._cont_frames:
                        speaking = False
                        silence_frames = 0
                        self._pub_vad.publish(Bool(data=False))
                        self._flush(speech_buf)
                        speech_buf = []
                else:
                    # Update pre-speech ring buffer
                    prefetch.append(frame.tobytes())
                    if len(prefetch) > self._prefetch_max:
                        prefetch.pop(0)

    def _flush(self, buf: list) -> None:
        """Validate utterance duration and publish to /speech_audio."""
        audio = np.frombuffer(b''.join(buf), dtype=np.int16)
        duration = len(audio) / self._target_rate

        if duration < self._min_dur:
            self.get_logger().debug(
                f'Utterance {duration:.2f}s < min {self._min_dur}s — dropped'
            )
            return

        if duration > self._max_dur:
            audio = audio[:int(self._max_dur * self._target_rate)]
            duration = self._max_dur

        self.get_logger().info(f'Speech: {duration:.2f}s → /speech_audio')
        msg = AudioData(data=audio.view(np.uint8).tolist())
        self._pub_audio.publish(msg)

    # ── Lifecycle ─────────────────────────────────────────────────────────────

    def destroy_node(self) -> None:
        self._stream.stop()
        self._stream.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Blink500Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
