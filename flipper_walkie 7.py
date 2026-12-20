#!/usr/bin/env python3
"""
Flipper Walkie: a push to talk radio for Meshtastic.

Hold a button and talk. Your voice is squeezed down with Codec2, sent over LoRa
as tiny checksummed packets, and played back on the other end with a short
roger beep when you let go.

Install:
    pip install numpy pycodec2 sounddevice rich
    pip install meshtastic pypubsub        (for the real radio)
    pip install pynput                     (optional: hold space in any window)
    sudo apt install libportaudio2         (Linux, if PortAudio is missing)

Run on the Flipper One itself (no screen or keyboard needed):
    python flipper_walkie.py --headless
    python flipper_walkie.py --install-service     (start it automatically at boot)

Run:
    python flipper_walkie.py --test
    python flipper_walkie.py --port /dev/ttyACM0
    python flipper_walkie.py --configure-radio
    python flipper_walkie.py --ptt-button /dev/input/event3
    python flipper_walkie.py --list-devices

Made for Linux, including ARM boards like the Flipper One. If something doesn't
work on a fresh install, run this first and it will tell you what's missing:
    python flipper_walkie.py --doctor

Wear headphones in test mode so the speaker doesn't feed back into the mic.
"""
from __future__ import annotations

import argparse
import glob
import heapq
import importlib
import inspect
import json
import itertools
import logging
import math
import os
import queue
import random
import select
import signal
import struct
import sys
import threading
import time
from collections import deque
from collections.abc import Callable
from pathlib import Path
from typing import Any, NamedTuple

# --------------------------------------------------------------------------- #
# Platform and dependency checks
# --------------------------------------------------------------------------- #
try:
    import termios
    import tty
except ImportError:
    sys.stderr.write(
        "Flipper Walkie needs a Unix style terminal, so it runs on Linux and macOS "
        "but not on Windows.\n"
    )
    raise SystemExit(1)

_DEP_ERRORS: dict[str, str] = {}


def _optional(name: str) -> Any:
    """Import a library if it's there. A missing library is recorded, not fatal, so --doctor still runs."""
    try:
        return importlib.import_module(name)
    except (ImportError, OSError) as exc:  # OSError: PortAudio shared library missing
        _DEP_ERRORS[name] = str(exc)
        return None


np: Any = _optional("numpy")
pycodec2: Any = _optional("pycodec2")
sd: Any = _optional("sounddevice")
MISSING_DEPS = [n for n, m in (("numpy", np), ("pycodec2", pycodec2), ("sounddevice", sd)) if m is None]


def dependency_help() -> str:
    lines = ["Flipper Walkie can't start yet. These libraries are missing or broken:"]
    for name in MISSING_DEPS:
        lines.append(f"    {name}: {_DEP_ERRORS.get(name, 'not installed')}")
    lines.append("")
    lines.append("Install the essentials with:")
    lines.append("    pip install numpy pycodec2 sounddevice")
    if "sounddevice" in MISSING_DEPS:
        lines.append("If PortAudio is the problem on Debian based systems: sudo apt install libportaudio2")
    lines.append("Run python flipper_walkie.py --doctor to see the full picture.")
    return "\n".join(lines)

try:
    from rich.console import Console, Group
    from rich.live import Live
    from rich.panel import Panel
    from rich.table import Table
    from rich.text import Text
    HAVE_RICH = True
except ImportError:
    HAVE_RICH = False

try:
    import contacts as contact_book  # contacts.py sits beside this file
except ImportError:
    contact_book = None

# --------------------------------------------------------------------------- #
# Constants
# --------------------------------------------------------------------------- #
APP_NAME = "FLIPPER WALKIE"

SAMPLE_RATE = 8000
PRIVATE_APP_PORTNUM = 256
TEXT_MESSAGE_PORTNUM = 1
NODEINFO_PORTNUM = 4

# Wire protocol (big-endian): MAGIC | TYPE | SEQ(u16) | PAYLOAD | CRC16(u16)
MAGIC = 0xF1
PKT_VOICE = 0x01
PKT_EOT = 0x02
HEADER_LEN = 4
MIN_PACKET_LEN = 6
CRC_POLY = 0x1021
CRC_INIT = 0xFFFF

# Packetisation / gate
FRAMES_PER_PACKET = 5
DEFAULT_THRESHOLD = 300.0
HANGOVER_S = 0.30
EOT_REPEATS = 2
EOT_SPACING_S = 0.060

# Jitter buffer
JB_PREFILL = 2
JB_MAX_DEPTH = 16
JB_SESSION_TIMEOUT_S = 3.0
JB_HOLE_FACTOR = 1.5
JB_NEW_SESSION_GAP = 64       # a forward jump larger than this is a new transmission
JB_REORDER_WINDOW = 64        # a backward jump up to this is a late/duplicate packet
JB_ANCHOR_OFFSET = 0x4000     # heap key headroom for packets older than the first one seen

# PTT
PTT_RELEASE_HOLDOFF_S = 0.120
TERM_INITIAL_HOLD_S = 0.80
TERM_REPEAT_HOLD_S = 0.15
PYNPUT_RECENT_S = 1.0

# Roger beep
BEEP_HZ = 1000.0
BEEP_S = 0.080
BEEP_AMPLITUDE = 0.45
BEEP_FADE_S = 0.005

# UI
UI_HZ = 10
METER_SEGMENTS = 10
METER_FLOOR_DB = -60.0
ERROR_SHOW_S = 15.0

# Radio auto-configuration
RECONNECT_ATTEMPTS = 25
RECONNECT_FIRST_WAIT_S = 5.0
RECONNECT_POLL_S = 2.0

# Embedded sound chips often refuse 8000 Hz, so we fall back to a whole multiple of it
# and convert in software.
AUDIO_RATES = (8000, 16000, 48000, 32000, 24000, 96000)

# Hardware push to talk button (Linux input events)
EV_KEY = 1
BUTTON_NAME_HINTS = ("flipper", "ptt", "push-to-talk", "push to talk")
BUTTON_LOOSE_HINTS = BUTTON_NAME_HINTS + ("gpio-keys", "gpio_keys", "gpio keys")
KEY_NAMES = {
    "KEY_ENTER": 28, "KEY_SPACE": 57, "KEY_VOLUMEDOWN": 114, "KEY_VOLUMEUP": 115,
    "KEY_PROG1": 148, "KEY_PROG2": 149, "KEY_PROG3": 202, "KEY_PROG4": 203,
    "BTN_0": 256, "BTN_1": 257, "BTN_A": 304, "BTN_B": 305,
}
KEY_NAMES.update({f"KEY_F{n}": 183 + (n - 13) for n in range(13, 25)})

log = logging.getLogger("flipper_walkie")


# --------------------------------------------------------------------------- #
# CRC-16/CCITT-FALSE and packet framing
# --------------------------------------------------------------------------- #
def _build_crc_table() -> tuple[int, ...]:
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ CRC_POLY) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
        table.append(crc)
    return tuple(table)


_CRC_TABLE = _build_crc_table()


def crc16_ccitt(data: bytes, crc: int = CRC_INIT) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), table driven."""
    table = _CRC_TABLE
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ table[((crc >> 8) ^ b) & 0xFF]
    return crc


class Packet(NamedTuple):
    ptype: int
    seq: int
    payload: bytes


class PacketError(Exception):
    """Raised by parse_packet. kind is one of: short, magic, crc, type, payload."""

    def __init__(self, kind: str, message: str) -> None:
        super().__init__(message)
        self.kind = kind


def build_packet(ptype: int, seq: int, payload: bytes = b"") -> bytes:
    body = struct.pack(">BBH", MAGIC, ptype, seq & 0xFFFF) + payload
    return body + struct.pack(">H", crc16_ccitt(body))


def parse_packet(data: bytes, bytes_per_frame: int) -> Packet:
    if not data:
        raise PacketError("short", "empty packet")
    if data[0] != MAGIC:
        # Almost certainly another application on PRIVATE_APP: not a protocol error.
        raise PacketError("magic", f"bad magic 0x{data[0]:02X}")
    if len(data) < MIN_PACKET_LEN:
        raise PacketError("short", f"packet too short ({len(data)} bytes)")
    (rx_crc,) = struct.unpack(">H", data[-2:])
    if crc16_ccitt(data[:-2]) != rx_crc:
        raise PacketError("crc", "CRC mismatch")
    _magic, ptype, seq = struct.unpack(">BBH", data[:HEADER_LEN])
    payload = bytes(data[HEADER_LEN:-2])
    if ptype == PKT_VOICE:
        if not payload:
            raise PacketError("payload", "empty voice payload")
        if len(payload) % bytes_per_frame:
            raise PacketError(
                "payload",
                f"voice payload {len(payload)} B is not a multiple of {bytes_per_frame} B/frame "
                "(bitrate mismatch with sender?)",
            )
    elif ptype == PKT_EOT:
        if payload:
            raise PacketError("payload", "EOT packet must have an empty payload")
    else:
        raise PacketError("type", f"unknown packet type 0x{ptype:02X}")
    return Packet(ptype, seq, payload)


# --------------------------------------------------------------------------- #
# Stats shared across threads
# --------------------------------------------------------------------------- #
class Stats:
    COUNTERS = ("tx_packets", "rx_packets", "gated", "dropped", "crc_errors", "format_errors", "tx_errors")

    def __init__(self) -> None:
        self._lock = threading.Lock()
        for name in self.COUNTERS:
            setattr(self, name, 0)
        self.rssi: float | None = None
        self.snr: float | None = None
        self.error = ""
        self.error_at = 0.0

    def inc(self, name: str, n: int = 1) -> None:
        with self._lock:
            setattr(self, name, getattr(self, name) + n)

    def set_link(self, rssi: float | None, snr: float | None) -> None:
        with self._lock:
            if rssi is not None:
                self.rssi = float(rssi)
            if snr is not None:
                self.snr = float(snr)

    def set_error(self, message: str) -> None:
        with self._lock:
            self.error = message
            self.error_at = time.monotonic()

    def snapshot(self) -> dict:
        with self._lock:
            data = {name: getattr(self, name) for name in self.COUNTERS}
            data.update(rssi=self.rssi, snr=self.snr, error=self.error, error_at=self.error_at)
            return data


class UiLogHandler(logging.Handler):
    """Routes WARNING+ log records into the dashboard instead of corrupting the screen."""

    def __init__(self, stats: Stats) -> None:
        super().__init__(level=logging.WARNING)
        self._stats = stats

    def emit(self, record: logging.LogRecord) -> None:
        try:
            self._stats.set_error(record.getMessage())
        except Exception:
            pass


# --------------------------------------------------------------------------- #
# Codec2 wrapper
# --------------------------------------------------------------------------- #
class CodecError(RuntimeError):
    pass


class VoiceCodec:
    """Stateful Codec2 wrapper with separate encoder/decoder instances."""

    DEFAULT_SAMPLES_PER_FRAME = {1200: 320, 2400: 160}

    def __init__(self, bitrate: int) -> None:
        if bitrate not in self.DEFAULT_SAMPLES_PER_FRAME:
            raise CodecError(f"unsupported bitrate {bitrate} (use 1200 or 2400)")
        self.bitrate = bitrate
        self._enc_mode: str | None = None   # "ndarray" or "bytes" once discovered
        self._dec_mode: str | None = None
        self.enc = self._new_instance()
        self.dec = self._new_instance()
        self.samples_per_frame = self._probe_samples_per_frame()
        self.bytes_per_frame = self._probe_bytes_per_frame()
        # Probing dirtied codec state: start both from scratch.
        self.enc = self._new_instance()
        self.dec = self._new_instance()

    # -- construction / probing ------------------------------------------------
    def _new_instance(self):
        try:
            return pycodec2.Codec2(self.bitrate)
        except Exception as exc:
            raise CodecError(f"cannot create Codec2 instance at {self.bitrate} bps: {exc}") from exc

    def _probe_samples_per_frame(self) -> int:
        default = self.DEFAULT_SAMPLES_PER_FRAME[self.bitrate]
        attr = getattr(self.enc, "samples_per_frame", None)
        try:
            value = attr() if callable(attr) else attr
            value = int(value)
            if value > 0:
                return value
        except Exception:
            pass
        return default

    def _probe_bytes_per_frame(self) -> int:
        silent = np.zeros(self.samples_per_frame, dtype=np.int16)
        encoded = self._encode_with(self.enc, silent)
        bpf = len(encoded)
        if bpf <= 0:
            raise CodecError("Codec2 probe frame encoded to zero bytes")
        decoded = self._decode_with(self.dec, encoded)
        if len(decoded) != self.samples_per_frame:
            raise CodecError(
                f"Codec2 probe mismatch: decoded {len(decoded)} samples, expected {self.samples_per_frame}"
            )
        return bpf

    # -- raw calls tolerant of pycodec2 API differences -----------------------
    @staticmethod
    def _to_bytes(out) -> bytes:
        if isinstance(out, np.ndarray):
            return out.tobytes()
        return bytes(out)

    def _encode_with(self, enc, frame: np.ndarray) -> bytes:
        modes = ("ndarray", "bytes") if self._enc_mode is None else (self._enc_mode,)
        last: Exception | None = None
        for mode in modes:
            try:
                out = enc.encode(frame if mode == "ndarray" else frame.tobytes())
            except Exception as exc:
                last = exc
                continue
            self._enc_mode = mode
            return self._to_bytes(out)
        raise CodecError(f"Codec2 encode failed: {last}")

    def _decode_with(self, dec, data: bytes) -> np.ndarray:
        modes = ("ndarray", "bytes") if self._dec_mode is None else (self._dec_mode,)
        last: Exception | None = None
        for mode in modes:
            try:
                out = dec.decode(np.frombuffer(data, dtype=np.uint8) if mode == "ndarray" else data)
            except Exception as exc:
                last = exc
                continue
            self._dec_mode = mode
            if isinstance(out, (bytes, bytearray, memoryview)):
                return np.frombuffer(out, dtype=np.int16)
            arr = np.asarray(out)
            return arr if arr.dtype == np.int16 else arr.astype(np.int16)
        raise CodecError(f"Codec2 decode failed: {last}")

    # -- public API -----------------------------------------------------------
    def reset_encoder(self) -> None:
        """Fresh predictor state for a new PTT transmission."""
        self.enc = self._new_instance()

    def encode_frame(self, frame: np.ndarray) -> bytes:
        if frame.dtype != np.int16 or frame.ndim != 1 or len(frame) != self.samples_per_frame:
            raise CodecError("encode_frame needs exactly one int16 mono frame")
        return self._encode_with(self.enc, np.ascontiguousarray(frame))

    def decode_frame(self, data: bytes) -> np.ndarray:
        if len(data) != self.bytes_per_frame:
            raise CodecError(f"decode_frame needs {self.bytes_per_frame} bytes, got {len(data)}")
        return self._decode_with(self.dec, data)


def down_k(x: np.ndarray, k: int) -> np.ndarray:
    """Average every k samples into one (a gentle low pass plus decimation)."""
    if k == 1:
        return x
    n = len(x) // k * k
    return (x[:n].reshape(-1, k).astype(np.int32).sum(axis=1) // k).astype(np.int16)


def up_k(x: np.ndarray, k: int) -> np.ndarray:
    """Stretch audio to k times as many samples with linear interpolation."""
    if k == 1 or len(x) == 0:
        return x
    n = len(x)
    return np.interp(np.arange(n * k) / k, np.arange(n), x).astype(np.int16)


def make_roger_beep() -> np.ndarray:
    """1 kHz, 80 ms, 0.45 amplitude sine with 5 ms linear fades (no click/pop)."""
    n = int(round(BEEP_S * SAMPLE_RATE))
    t = np.arange(n, dtype=np.float64) / SAMPLE_RATE
    wave = BEEP_AMPLITUDE * np.sin(2.0 * math.pi * BEEP_HZ * t)
    fade = max(1, int(round(BEEP_FADE_S * SAMPLE_RATE)))
    env = np.ones(n, dtype=np.float64)
    env[:fade] = np.linspace(0.0, 1.0, fade)
    env[-fade:] = np.linspace(1.0, 0.0, fade)
    return np.clip(wave * env * 32767.0, -32768, 32767).astype(np.int16)


def make_chirp() -> np.ndarray:
    """A soft, short blip so you know the mic is live when there is no screen to look at."""
    n = int(round(0.050 * SAMPLE_RATE))
    t = np.arange(n, dtype=np.float64) / SAMPLE_RATE
    wave = 0.30 * np.sin(2.0 * math.pi * 1500.0 * t)
    fade = int(round(0.004 * SAMPLE_RATE))
    env = np.ones(n, dtype=np.float64)
    env[:fade] = np.linspace(0.0, 1.0, fade)
    env[-fade:] = np.linspace(1.0, 0.0, fade)
    return np.clip(wave * env * 32767.0, -32768, 32767).astype(np.int16)


# --------------------------------------------------------------------------- #
# Jitter buffer (16-bit wrap-around safe)
# --------------------------------------------------------------------------- #
class JitterBuffer:
    """
    Reorders voice/EOT packets. All sequence maths is modulo 2**16.

    poll() returns events: ("voice", payload) | ("lost", n_packets) | ("eot", None).
    Heap keys are (seq - anchor) & 0xFFFF where the anchor sits JB_ANCHOR_OFFSET
    behind the first packet of a session, so ordering stays correct across 65535 -> 0.
    """

    def __init__(
        self,
        packet_duration_s: float,
        prefill: int = JB_PREFILL,
        max_depth: int = JB_MAX_DEPTH,
        session_timeout_s: float = JB_SESSION_TIMEOUT_S,
    ) -> None:
        self._lock = threading.Lock()
        self._hole_timeout = JB_HOLE_FACTOR * packet_duration_s
        self._start_timeout = max(1.0, 3.0 * packet_duration_s)
        self._prefill = prefill
        self._max_depth = max_depth
        self._session_timeout = session_timeout_s
        self._events: list[tuple[str, object]] = []
        self._last_arrival = 0.0
        self._reset_locked()

    # -- internals (lock held) --------------------------------------------------
    def _reset_locked(self) -> None:
        self._heap: list[tuple[int, int, int, bytes]] = []
        self._queued: set[int] = set()
        self._anchor = 0
        self._next_seq: int | None = None
        self._started = False
        self._ended = False
        self._eot_seq: int | None = None
        self._eot_queued = False
        self._hole_since: float | None = None
        self._first_arrival = 0.0

    def _begin_locked(self, seq: int, now: float) -> None:
        self._anchor = (seq - JB_ANCHOR_OFFSET) & 0xFFFF
        self._next_seq = seq
        self._first_arrival = now

    def _key(self, seq: int) -> int:
        return (seq - self._anchor) & 0xFFFF

    def _flush_locked(self) -> None:
        """Release whatever is queued, in order, ignoring holes (session switch)."""
        while self._heap:
            _key, seq, ptype, payload = heapq.heappop(self._heap)
            self._events.append(("eot", None) if ptype == PKT_EOT else ("voice", payload))

    def _evict_oldest_locked(self) -> None:
        _key, seq, ptype, _payload = heapq.heappop(self._heap)
        self._queued.discard(seq)
        gap = (seq - self._next_seq) & 0xFFFF  # type: ignore[operator]
        self._started = True
        if ptype == PKT_EOT:
            if gap:
                self._events.append(("lost", gap))
            self._events.append(("eot", None))
            self._heap.clear()
            self._queued.clear()
            self._ended = True
            self._eot_seq = seq
        else:
            self._events.append(("lost", gap + 1))
        self._next_seq = (seq + 1) & 0xFFFF
        self._hole_since = None

    # -- public API ---------------------------------------------------------------
    def push(self, ptype: int, seq: int, payload: bytes, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        with self._lock:
            if self._next_seq is not None and now - self._last_arrival > self._session_timeout:
                self._reset_locked()
            self._last_arrival = now

            if self._ended:
                if ptype == PKT_EOT and seq == self._eot_seq:
                    return  # duplicate EOT: ignore silently
                self._reset_locked()

            if self._next_seq is None:
                self._begin_locked(seq, now)
            else:
                if seq in self._queued:
                    return  # duplicate
                ahead = (seq - self._next_seq) & 0xFFFF
                behind = (self._next_seq - seq) & 0xFFFF
                if ahead <= JB_NEW_SESSION_GAP:
                    pass
                elif behind <= JB_REORDER_WINDOW:
                    if self._started:
                        return  # late or duplicate: slot already played or declared lost
                    self._next_seq = seq  # earlier packet reordered before playback began
                else:
                    self._flush_locked()   # a different transmission started
                    self._reset_locked()
                    self._begin_locked(seq, now)

            if len(self._heap) >= self._max_depth:
                self._evict_oldest_locked()
                if self._ended:
                    return
            heapq.heappush(self._heap, (self._key(seq), seq, ptype, payload))
            self._queued.add(seq)
            if ptype == PKT_EOT:
                self._eot_queued = True

    def poll(self, now: float | None = None) -> list[tuple[str, object]]:
        now = time.monotonic() if now is None else now
        with self._lock:
            events, self._events = self._events, []
            if self._next_seq is None or self._ended:
                return events
            if not self._heap:
                if now - self._last_arrival > self._session_timeout:
                    self._reset_locked()
                return events

            if not self._started:
                if (
                    len(self._heap) >= self._prefill
                    or self._eot_queued
                    or now - self._first_arrival >= self._start_timeout
                ):
                    self._started = True
                else:
                    return events

            while self._heap:
                _key, seq, ptype, payload = self._heap[0]
                if seq == self._next_seq:
                    heapq.heappop(self._heap)
                    self._queued.discard(seq)
                    self._next_seq = (seq + 1) & 0xFFFF
                    self._hole_since = None
                    if ptype == PKT_EOT:
                        events.append(("eot", None))
                        self._ended = True
                        self._eot_seq = seq
                        self._heap.clear()
                        self._queued.clear()
                        break
                    events.append(("voice", payload))
                    continue
                # Head of the heap is ahead of what we need: there is a hole.
                if self._hole_since is None:
                    self._hole_since = now
                if now - self._hole_since >= self._hole_timeout:
                    missing = (seq - self._next_seq) & 0xFFFF  # type: ignore[operator]
                    events.append(("lost", missing))
                    self._next_seq = seq
                    self._hole_since = None
                    continue
                break
            return events


# --------------------------------------------------------------------------- #
# Push-to-talk controller
# --------------------------------------------------------------------------- #
class PushToTalk:
    """
    Global key capture (pynput) with a terminal key-repeat estimator as fallback.
    Terminals report key repeat but never key release, so the fallback holds PTT
    for a short adaptive window after each SPACE byte.
    """

    def __init__(self, use_global: bool) -> None:
        self._use_global = use_global
        self._lock = threading.Lock()
        self._listener = None
        self._space_key = None
        self._global_down = False
        self._global_release_at = 0.0
        self._global_last_event = 0.0
        self._term_until = 0.0
        self._btn_down = False
        self._btn_release_at = 0.0
        self.button_name = ""
        self.note = ""

    @property
    def global_active(self) -> bool:
        return self._listener is not None

    def start(self) -> None:
        if not self._use_global:
            self.note = "global key capture disabled (--terminal-keys)"
            return
        if sys.platform.startswith("linux") and not (
            os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
        ):
            self.note = "no display server found: using terminal keys"
            return
        try:
            from pynput import keyboard  # lazy: optional dependency
            self._space_key = keyboard.Key.space
            listener = keyboard.Listener(on_press=self._on_press, on_release=self._on_release)
            listener.daemon = True
            listener.start()
            self._listener = listener
        except ImportError:
            self.note = "pynput not installed (pip install pynput): using terminal keys"
        except Exception as exc:  # X/Wayland/permission problems
            self.note = f"pynput unavailable ({exc.__class__.__name__}): using terminal keys"

    def stop(self) -> None:
        listener, self._listener = self._listener, None
        if listener is not None:
            try:
                listener.stop()
            except Exception:
                pass

    # -- pynput callbacks (listener thread) ---------------------------------------
    def _on_press(self, key) -> None:
        if key != self._space_key:
            return
        now = time.monotonic()
        with self._lock:
            self._global_down = True
            self._global_last_event = now
            self._term_until = 0.0

    def _on_release(self, key) -> None:
        if key != self._space_key:
            return
        now = time.monotonic()
        with self._lock:
            self._global_down = False
            self._global_last_event = now
            self._global_release_at = now + PTT_RELEASE_HOLDOFF_S
            self._term_until = 0.0

    # -- terminal path (main thread) --------------------------------------------
    # -- hardware button (watcher thread) ---------------------------------------
    def button_event(self, down: bool) -> None:
        now = time.monotonic()
        with self._lock:
            self._btn_down = down
            if not down:
                self._btn_release_at = now + PTT_RELEASE_HOLDOFF_S
            self._term_until = 0.0

    def feed_terminal_space(self, now: float) -> None:
        with self._lock:
            if self._listener is not None and (
                self._global_down or now - self._global_last_event < PYNPUT_RECENT_S
            ):
                return  # pynput is delivering events; the terminal copy is redundant
            if now < self._term_until:
                self._term_until = now + TERM_REPEAT_HOLD_S      # key-repeat tick
            else:
                self._term_until = now + TERM_INITIAL_HOLD_S     # initial press

    def is_active(self, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else now
        with self._lock:
            return (
                self._global_down or now < self._global_release_at
                or self._btn_down or now < self._btn_release_at
                or now < self._term_until
            )


def find_button_device(loose: bool = False) -> str | None:
    """Look through /proc/bus/input/devices for something that sounds like a PTT button."""
    try:
        with open("/proc/bus/input/devices") as fh:
            text = fh.read()
    except OSError:
        return None
    hints = BUTTON_LOOSE_HINTS if loose else BUTTON_NAME_HINTS
    for block in text.split("\n\n"):
        name = ""
        handlers = ""
        for line in block.splitlines():
            if line.startswith("N: Name="):
                name = line.split("=", 1)[1].strip().strip('"').lower()
            elif line.startswith("H: Handlers="):
                handlers = line.split("=", 1)[1]
        if name and any(h in name for h in hints):
            for token in handlers.split():
                if token.startswith("event"):
                    return f"/dev/input/{token}"
    return None


class ButtonWatcher:
    """
    Watches a Linux input device for button presses and releases. A GPIO button wired
    through gpio-keys, a USB macro key, or anything else under /dev/input will do.
    Unlike a terminal, a real button tells us exactly when you let go.
    """

    _EVENT = struct.Struct("llHHi")

    def __init__(self, path: str, key_code: int | None, ptt: PushToTalk) -> None:
        self.path = path
        self._key_code = key_code
        self._ptt = ptt
        self._fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="walkie-button", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def _run(self) -> None:
        size = self._EVENT.size
        pending = b""
        try:
            while not self._stop.is_set():
                ready, _, _ = select.select([self._fd], [], [], 0.2)
                if not ready:
                    continue
                try:
                    chunk = os.read(self._fd, size * 32)
                except BlockingIOError:
                    continue
                if not chunk:
                    break
                pending += chunk
                while len(pending) >= size:
                    _sec, _usec, etype, code, value = self._EVENT.unpack(pending[:size])
                    pending = pending[size:]
                    if etype != EV_KEY:
                        continue
                    if self._key_code is not None and code != self._key_code:
                        continue
                    if value == 1:
                        self._ptt.button_event(True)
                    elif value == 0:
                        self._ptt.button_event(False)
        except OSError as exc:
            log.warning("The push to talk button stopped responding: %s", exc)
        finally:
            self._ptt.button_event(False)

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        try:
            os.close(self._fd)
        except OSError:
            pass


class TerminalGuard:
    """cbreak + no-echo stdin, restored on exit, exceptions and SIGTERM."""

    def __init__(self, fd: int, on_sigterm: Callable[[], None] | None = None) -> None:
        self._fd = fd
        self._on_sigterm = on_sigterm
        self._saved = None
        self._prev_handler = None

    def __enter__(self) -> "TerminalGuard":
        self._saved = termios.tcgetattr(self._fd)
        try:
            tty.setcbreak(self._fd)
            attrs = termios.tcgetattr(self._fd)
            attrs[3] &= ~(termios.ECHO | termios.ICANON)
            termios.tcsetattr(self._fd, termios.TCSADRAIN, attrs)
        except Exception:
            self.restore()
            raise
        self._prev_handler = signal.signal(signal.SIGTERM, self._handle_term)
        return self

    def _handle_term(self, signum, frame) -> None:
        self.restore()
        if self._on_sigterm is not None:
            self._on_sigterm()

    def restore(self) -> None:
        if self._saved is not None:
            try:
                termios.tcsetattr(self._fd, termios.TCSAFLUSH, self._saved)
            except (termios.error, OSError):
                pass

    def __exit__(self, exc_type, exc, tb) -> bool:
        if self._prev_handler is not None:
            try:
                signal.signal(signal.SIGTERM, self._prev_handler)
            except (ValueError, TypeError):
                pass
        self.restore()
        return False


# --------------------------------------------------------------------------- #
# Transports: simulated LoRa (loopback) and live Meshtastic
# --------------------------------------------------------------------------- #
RxCallback = Callable[[bytes, "float | None", "float | None"], None]
TextCallback = Callable[[str, str, "float | None", "float | None", bool], None]
SeenCallback = Callable[[str, "float | None", "float | None", bool], None]
NodeInfoCallback = Callable[[str, str, "float | None", "float | None"], None]


class RadioError(RuntimeError):
    pass


class LoopbackTransport:
    """Simulated LoRa air interface: latency, jitter, optional loss, Gaussian RSSI/SNR."""

    kind = "TEST"

    def __init__(
        self,
        on_rx: RxCallback,
        latency_s: float = 0.045,
        jitter_s: float = 0.012,
        loss: float = 0.0,
    ) -> None:
        self._on_rx = on_rx
        self._latency = latency_s
        self._jitter = jitter_s
        self._loss = loss
        self._heap: list[tuple[float, int, bytes, float, float]] = []
        self._counter = itertools.count()
        self._cv = threading.Condition()
        self._closed = False
        self._thread: threading.Thread | None = None
        self.on_text: TextCallback | None = None
        self.summary = "915 MHz US, spreading factor 7, 125 kHz, coding 4/5, 17 dBm, no hops"
        self.location = (
            f"simulated air with {self._latency * 1000:.0f} ms of delay "
            f"and {self._jitter * 1000:.0f} ms of jitter"
            + (f", {self._loss * 100:.0f}% of packets lost" if self._loss > 0 else "")
        )

    def connect(self) -> None:
        self._thread = threading.Thread(target=self._run, name="loopback-air", daemon=True)
        self._thread.start()

    def configure(self, notify: Callable[[str], None]) -> None:
        notify("Skipping radio setup, there's no real radio in test mode.")

    def send_text(self, text: str, destination_id: str = "^all") -> None:
        if self.on_text is None:
            return
        group = destination_id == "^all"
        # A direct text is answered by the contact it was sent to; a group text by a stranger.
        peer = "!5eed0001" if group else destination_id
        reply = f"copy: {text}"
        timer = threading.Timer(self._latency, self.on_text, args=(peer, reply, -90.0, 6.0, group))
        timer.daemon = True
        timer.start()

    def send(self, data: bytes, destination_id: str = "^all") -> None:
        # The simulated air has no addressing, so every packet reaches the one listener.
        if self._loss > 0 and random.random() < self._loss:
            return
        delay = max(0.0, self._latency + random.uniform(-self._jitter, self._jitter))
        rssi = max(-120.0, min(-40.0, random.gauss(-92.0, 4.0)))
        snr = max(-20.0, min(15.0, random.gauss(6.5, 2.0)))
        with self._cv:
            heapq.heappush(self._heap, (time.monotonic() + delay, next(self._counter), bytes(data), rssi, snr))
            self._cv.notify()

    def _run(self) -> None:
        while True:
            with self._cv:
                while not self._closed:
                    if self._heap:
                        wait = self._heap[0][0] - time.monotonic()
                        if wait <= 0:
                            break
                        self._cv.wait(timeout=wait)
                    else:
                        self._cv.wait(timeout=0.5)
                if self._closed:
                    return
                _due, _n, data, rssi, snr = heapq.heappop(self._heap)
            try:
                self._on_rx(data, rssi, snr)
            except Exception:
                log.exception("loopback delivery failed")

    def close(self) -> None:
        with self._cv:
            self._closed = True
            self._cv.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=1.0)


class MeshtasticTransport:
    """Meshtastic serial radio. SDK is imported lazily so --test works without it."""

    kind = "LIVE"

    def __init__(
        self,
        port: str | None,
        on_rx: RxCallback,
        on_text: TextCallback | None = None,
        on_nodeinfo: NodeInfoCallback | None = None,
        on_seen: SeenCallback | None = None,
    ) -> None:
        self.port = port
        self._on_rx = on_rx
        self._on_text = on_text
        self._on_nodeinfo = on_nodeinfo
        self._on_seen = on_seen
        self._closing = False
        self._configuring = False
        self._reconnecting = False
        self._reconnect_lock = threading.Lock()
        self._iface = None
        self._serial_mod = None
        self._pub = None
        self._config_pb2 = None
        self._portnums_pb2 = None
        self._subscribed = False
        self.summary = "unknown"

    # -- SDK / connection -------------------------------------------------------------
    def _load_sdk(self) -> None:
        try:
            import meshtastic.serial_interface as serial_interface
            from pubsub import pub
        except ImportError as exc:
            raise RadioError(
                f"Meshtastic SDK not installed ({exc}).\n    pip install meshtastic pypubsub"
            ) from exc
        try:
            from meshtastic.protobuf import config_pb2, portnums_pb2  # newer layout
        except ImportError:
            try:
                from meshtastic import config_pb2, portnums_pb2  # older layout
            except ImportError as exc:
                raise RadioError(f"Meshtastic protobuf modules not found: {exc}") from exc
        self._serial_mod = serial_interface
        self._pub = pub
        self._config_pb2 = config_pb2
        self._portnums_pb2 = portnums_pb2

    def _open(self):
        try:
            iface = self._serial_mod.SerialInterface(devPath=self.port)
        except (Exception, SystemExit) as exc:  # the SDK may call sys.exit when no port is found
            raise RadioError(
                f"cannot open Meshtastic serial interface ({self.port or 'auto-detect'}): {exc}"
            ) from exc
        if iface is None:
            raise RadioError("Meshtastic serial interface returned no device")
        return iface

    def connect(self) -> None:
        self._load_sdk()
        if not self._subscribed:
            self._pub.subscribe(self._on_receive, "meshtastic.receive.data")
            try:
                self._pub.subscribe(self._on_lost, "meshtastic.connection.lost")
            except Exception:
                pass
            self._subscribed = True
        try:
            self._iface = self._open()
        except RadioError as first:
            if self.port is not None:
                raise
            self._iface = self._open_any(first)
        self.refresh_summary()

    @staticmethod
    def candidate_ports() -> list[str]:
        found: list[str] = []
        seen: set[str] = set()
        for pattern in ("/dev/serial/by-id/*", "/dev/ttyACM*", "/dev/ttyUSB*", "/dev/flipper*", "/dev/ttyFLIPPER*"):
            for path in sorted(glob.glob(pattern)):
                real = os.path.realpath(path)
                if real not in seen:
                    seen.add(real)
                    found.append(path)
        return found

    def _open_any(self, first: Exception):
        """Auto-detect found nothing; try the serial ports a board like the Flipper One would expose."""
        for path in self.candidate_ports():
            self.port = path
            try:
                return self._open()
            except RadioError:
                continue
        self.port = None
        raise RadioError(
            f"{first}\nNo radio turned up on the usual serial ports either. "
            "If it's wired to a UART, pass it with --port, for example --port /dev/ttyS2."
        )

    @property
    def location(self) -> str:
        dev = getattr(self._iface, "devPath", None) or self.port or "auto-detect"
        return str(dev)

    def _on_lost(self, interface=None) -> None:
        log.warning("Lost the connection to the radio. Trying to reconnect...")
        self._start_reconnect()

    def _start_reconnect(self) -> None:
        with self._reconnect_lock:
            if self._reconnecting or self._closing or self._configuring:
                return
            self._reconnecting = True
        threading.Thread(target=self._reconnect_loop, name="radio-reconnect", daemon=True).start()

    def _reconnect_loop(self) -> None:
        try:
            while not self._closing:
                time.sleep(RECONNECT_POLL_S)
                if self._closing:
                    return
                try:
                    self._close_iface()
                    self._iface = self._open()
                    self.refresh_summary()
                    log.warning("The radio is back.")
                    return
                except RadioError:
                    continue
        finally:
            with self._reconnect_lock:
                self._reconnecting = False

    def _on_receive(self, packet, interface=None) -> None:
        try:
            decoded = packet.get("decoded") or {}
            port = decoded.get("portnum")
            rssi = packet.get("rxRssi")
            snr = packet.get("rxSnr")
            sender = str(packet.get("fromId") or "")
            to = str(packet.get("toId") or "")
            if port in ("PRIVATE_APP", PRIVATE_APP_PORTNUM):
                payload = decoded.get("payload")
                if isinstance(payload, (bytes, bytearray)):
                    self._on_rx(bytes(payload), rssi, snr)
                    if self._on_seen is not None and sender:
                        self._on_seen(sender, rssi, snr, to in ("", "^all", "!ffffffff"))
            elif port in ("TEXT_MESSAGE_APP", TEXT_MESSAGE_PORTNUM):
                text = decoded.get("text")
                if self._on_text is not None and isinstance(text, str) and sender:
                    to_group = to in ("", "^all", "!ffffffff")
                    self._on_text(sender, text, rssi, snr, to_group)
            elif port in ("NODEINFO_APP", NODEINFO_PORTNUM):
                user = decoded.get("user") or {}
                if self._on_nodeinfo is not None and sender:
                    name = str(user.get("longName") or user.get("shortName") or sender)
                    self._on_nodeinfo(sender, name, rssi, snr)
        except Exception:
            log.exception("error handling Meshtastic packet")

    # -- radio summary / configuration ---------------------------------------------------
    @staticmethod
    def _enum_name(msg, field: str) -> str:
        try:
            enum_type = msg.DESCRIPTOR.fields_by_name[field].enum_type
            return enum_type.values_by_number[getattr(msg, field)].name
        except Exception:
            return str(getattr(msg, field, "?"))

    def refresh_summary(self) -> None:
        try:
            lora = self._iface.localNode.localConfig.lora
            region = self._enum_name(lora, "region")
            region_txt = "915 MHz US" if region == "US" else region
            if lora.use_preset:
                modem = f"{self._enum_name(lora, 'modem_preset').replace('_', ' ').lower()} preset"
            else:
                modem = f"spreading factor {lora.spread_factor}, {lora.bandwidth} kHz, coding 4/{lora.coding_rate}"
            power = f"{lora.tx_power} dBm" if lora.tx_power else "default power"
            hops = "no hops" if lora.hop_limit == 0 else f"{lora.hop_limit} hops"
            self.summary = f"{region_txt}, {modem}, {power}, {hops}"
        except Exception as exc:
            self.summary = "Radio settings unavailable"

    def _lora_matches_voice_profile(self, lora) -> bool:
        us = self._config_pb2.Config.LoRaConfig.RegionCode.US
        return (
            lora.region == us
            and not lora.use_preset
            and lora.spread_factor == 7
            and lora.bandwidth == 125
            and lora.coding_rate == 5
            and lora.hop_limit == 0
            and lora.tx_power == 17
            and lora.tx_enabled
        )

    def configure(self, notify: Callable[[str], None]) -> None:
        node = self._iface.localNode
        lora = node.localConfig.lora
        if self._lora_matches_voice_profile(lora):
            notify("The radio is already tuned for voice.")
            return
        notify("Tuning the radio for voice. It will restart, so hang on a moment.")
        lora.region = self._config_pb2.Config.LoRaConfig.RegionCode.US
        lora.use_preset = False
        lora.spread_factor = 7
        lora.bandwidth = 125
        lora.coding_rate = 5
        lora.hop_limit = 0
        lora.tx_power = 17
        lora.tx_enabled = True
        try:
            node.writeConfig("lora")
        except Exception as exc:
            raise RadioError(f"writing LoRa config failed: {exc}") from exc
        self._configuring = True
        try:
            self._reconnect_after_reboot(notify)
        finally:
            self._configuring = False

    def _reconnect_after_reboot(self, notify: Callable[[str], None]) -> None:
        self._close_iface()
        notify("Waiting for the radio to restart...")
        time.sleep(RECONNECT_FIRST_WAIT_S)
        last: Exception | None = None
        for attempt in range(1, RECONNECT_ATTEMPTS + 1):
            notify(f"Looking for the radio again, try {attempt} of {RECONNECT_ATTEMPTS}...")
            try:
                self._iface = self._open()
                _ = self._iface.localNode.localConfig.lora  # make sure config is loaded
                self.refresh_summary()
                notify("The radio is back.")
                return
            except Exception as exc:
                last = exc
                self._close_iface()
                time.sleep(RECONNECT_POLL_S)
        raise RadioError(f"the radio didn't come back after restarting ({last})")

    def _close_iface(self) -> None:
        iface, self._iface = self._iface, None
        if iface is not None:
            try:
                iface.close()
            except Exception:
                pass

    # -- data path ------------------------------------------------------------------------
    def send(self, data: bytes, destination_id: str = "^all") -> None:
        iface = self._iface
        if iface is None:
            raise RadioError("the radio isn't connected")
        kwargs = dict(
            destinationId=destination_id,
            portNum=self._portnums_pb2.PortNum.PRIVATE_APP,
            wantAck=False,
        )
        if self._accepts_hop_limit(iface):
            iface.sendData(data, hopLimit=0, **kwargs)
        else:
            iface.sendData(data, **kwargs)  # older SDK without per-packet hopLimit

    @staticmethod
    def _accepts_hop_limit(iface) -> bool:
        try:
            return "hopLimit" in inspect.signature(iface.sendData).parameters
        except (TypeError, ValueError):
            return False

    def send_text(self, text: str, destination_id: str = "^all") -> None:
        iface = self._iface
        if iface is None:
            raise RadioError("the radio isn't connected")
        iface.sendText(text, destinationId=destination_id, wantAck=False)

    def close(self) -> None:
        self._closing = True
        if self._subscribed and self._pub is not None:
            for listener, topic in (
                (self._on_receive, "meshtastic.receive.data"),
                (self._on_lost, "meshtastic.connection.lost"),
            ):
                try:
                    self._pub.unsubscribe(listener, topic)
                except Exception:
                    pass
            self._subscribed = False
        closer = threading.Thread(target=self._close_iface, daemon=True)
        closer.start()
        closer.join(timeout=2.0)


# --------------------------------------------------------------------------- #
# Audio playback (real-time safe: no locks, no allocation beyond slicing)
# --------------------------------------------------------------------------- #
class VoiceSmoother:
    """
    Softens low-bitrate speech on playback: drops rumble below about 120 Hz and
    the harsh top end above about 3.4 kHz. It only changes how incoming voice
    sounds; the radio protocol, bitrate and packet sizes are untouched.
    Keeps its state between packets so the sound stays continuous.
    """

    LOW_CUT_HZ = 3400.0
    HIGH_CUT_HZ = 120.0

    def __init__(self) -> None:
        self._a_low = 1.0 - math.exp(-2.0 * math.pi * self.LOW_CUT_HZ / SAMPLE_RATE)
        self._a_high = 1.0 - math.exp(-2.0 * math.pi * self.HIGH_CUT_HZ / SAMPLE_RATE)
        self._lp = 0.0
        self._hp_lp = 0.0

    def process(self, pcm: np.ndarray) -> np.ndarray:
        x = pcm.astype(np.float64)
        out = np.empty(len(x), dtype=np.float64)
        lp, slow = self._lp, self._hp_lp
        a_low, a_high = self._a_low, self._a_high
        for i in range(len(x)):
            lp += a_low * (x[i] - lp)
            slow += a_high * (lp - slow)
            out[i] = lp - slow
        self._lp, self._hp_lp = lp, slow
        return np.clip(np.round(out), -32768, 32767).astype(np.int16)


def _close_quietly(stream: Any) -> None:
    if stream is None:
        return
    try:
        stream.stop()
    except Exception:
        pass
    try:
        stream.close()
    except Exception:
        pass


class Player:
    def __init__(self) -> None:
        self._queue: deque[np.ndarray] = deque(maxlen=100)  # stalled audio can't grow without limit
        self._cur = np.zeros(0, dtype=np.int16)
        self._pos = 0
        self.factor = 1     # how many times faster than 8 kHz the speaker runs
        self.channels = 1
        self.wake: Callable[[], None] | None = None  # set by the app: opens the speaker when audio arrives

    def push(self, pcm: np.ndarray) -> None:
        self._queue.append(up_k(pcm, self.factor))
        if self.wake is not None:
            self.wake()

    def busy(self) -> bool:
        return bool(self._queue) or self._pos < len(self._cur)

    def callback(self, outdata, frames, time_info, status) -> None:
        out = outdata[:, 0]
        n = 0
        while n < frames:
            if self._pos >= len(self._cur):
                try:
                    self._cur = self._queue.popleft()
                except IndexError:
                    break
                self._pos = 0
                continue
            take = min(frames - n, len(self._cur) - self._pos)
            out[n:n + take] = self._cur[self._pos:self._pos + take]
            n += take
            self._pos += take
        if n < frames:
            out[n:] = 0
        if self.channels > 1:
            outdata[:, 1:] = outdata[:, :1]


# --------------------------------------------------------------------------- #
# Application
# --------------------------------------------------------------------------- #
def level_bar(db: float) -> Text:
    frac = max(0.0, min(1.0, (db - METER_FLOOR_DB) / -METER_FLOOR_DB))
    filled = int(round(frac * METER_SEGMENTS))
    bar = Text()
    for i in range(METER_SEGMENTS):
        color = "green" if i < 6 else ("yellow" if i < 8 else "red")
        if i < filled:
            bar.append("\u2588", style=color)
        else:
            bar.append("\u2591", style="grey30")
    return bar


def _tally(parts: list[tuple[int, str]], style: str = "grey62") -> Text:
    text = Text()
    for i, (count, word) in enumerate(parts):
        if i:
            text.append("    ")
        text.append(str(count), style="bold")
        text.append(f" {word}", style=style)
    return text


class WalkieApp:
    def __init__(self, args: argparse.Namespace, codec: VoiceCodec, stats: Stats) -> None:
        self.args = args
        self.codec = codec
        self.stats = stats
        self.stop = threading.Event()
        self.ptt = PushToTalk(use_global=not args.terminal_keys)
        self.player = Player()
        self.beep = make_roger_beep()
        self.chirp = make_chirp()
        self.chirp_on = bool(args.headless) and not args.no_chirp
        self.chirp_frames = math.ceil(0.20 * SAMPLE_RATE / codec.samples_per_frame)

        self.packet_samples = FRAMES_PER_PACKET * codec.samples_per_frame
        self.packet_duration_s = self.packet_samples / SAMPLE_RATE
        self.jb = JitterBuffer(self.packet_duration_s)
        self.hang_frames = math.ceil(HANGOVER_S * SAMPLE_RATE / codec.samples_per_frame)

        self._mic_q: queue.SimpleQueue[np.ndarray] = queue.SimpleQueue()
        self._out_q: queue.Queue[tuple[bytes, bool, float, str]] = queue.Queue(maxsize=64)
        self._threads: list[threading.Thread] = []
        self._in_stream = None
        self._out_stream = None

        # UI-visible state (single writer each, plain attribute reads elsewhere)
        self.tx_active = False
        self.level_db = METER_FLOOR_DB
        self.gate_open = False
        self.last_rx_at = 0.0
        self.mic_overflows = 0
        self.button: ButtonWatcher | None = None
        self.in_factor = 1
        self.smoother = None if getattr(args, "raw_audio", False) else VoiceSmoother()
        self._audio_lock = threading.Lock()
        self._last_play = 0.0
        self._mic_retry_at = 0.0
        self._in_rate = SAMPLE_RATE
        self._in_channels = 1
        self._out_rate = SAMPLE_RATE
        self._out_channels = 1
        self.player.wake = self._ensure_output
        self.tx_target = "^all"   # where the next transmission goes (set by the UI)
        self._tx_dest = "^all"    # where the transmission in progress is going

        self._init_contacts()
        if args.test:
            self.transport = LoopbackTransport(
                self.handle_rx,
                latency_s=args.sim_latency_ms / 1000.0,
                jitter_s=args.sim_jitter_ms / 1000.0,
                loss=args.sim_loss,
            )
        else:
            self.transport = MeshtasticTransport(
                args.port,
                self.handle_rx,
                on_text=self.handle_text,
                on_nodeinfo=self.handle_nodeinfo,
                on_seen=self.handle_seen,
            )

    # -- contacts and messages -------------------------------------------------------------
    def _init_contacts(self) -> None:
        self.contacts = None
        self.messages = None
        if contact_book is None:
            return
        try:
            self.contacts = contact_book.ContactStore()
            self.messages = contact_book.MessageStore(contacts=self.contacts)
        except OSError as exc:
            self.stats.set_error(f"Couldn't open saved contacts: {exc}")

    def handle_seen(self, node_id: str, rssi: float | None, snr: float | None, to_group: bool = False) -> None:
        if self.contacts is not None:
            self.contacts.record_node_seen(node_id, None, rssi, snr)

    def handle_nodeinfo(self, node_id: str, name: str, rssi: float | None, snr: float | None) -> None:
        if self.contacts is not None:
            self.contacts.record_node_seen(node_id, name, rssi, snr)

    def handle_text(self, sender: str, text: str, rssi: float | None, snr: float | None, to_group: bool) -> None:
        self.handle_seen(sender, rssi, snr)
        name = self.contacts.resolve_name(sender) if self.contacts is not None else sender
        if self.messages is not None:
            thread = contact_book.GROUP_ID if to_group else sender
            try:
                self.messages.add_message(thread, sender, name, text, outgoing=False, rssi=rssi, snr=snr)
            except ValueError:
                return  # empty or malformed; nothing worth keeping
        if self.args.headless:
            print(f"{time.strftime('%H:%M:%S')}  {name}: {text}", flush=True)

    # -- startup / shutdown ---------------------------------------------------------------
    def open_radio(self, notify: Callable[[str], None]) -> None:
        notify("Setting up the simulated radio..." if self.args.test else "Connecting to your radio...")
        self.transport.connect()
        if self.args.configure_radio:
            self.transport.configure(notify)
        notify(self.transport.summary)

    def open_audio(self) -> None:
        """Find settings this device accepts. Streams open later, only when they're needed."""
        self._in_rate, self._in_channels = self._probe_input()
        self._out_rate, self._out_channels = self._probe_output()
        self.in_factor = self._in_rate // SAMPLE_RATE
        self.player.factor = self._out_rate // SAMPLE_RATE
        self.player.channels = self._out_channels

    def _probe_input(self) -> tuple[int, int]:
        for rate in AUDIO_RATES:
            for channels in (1, 2):
                if _device_accepts(sd.check_input_settings, self.args.input_device, rate, channels):
                    return rate, channels
        raise RuntimeError(
            "Couldn't find a microphone setting this device accepts.\n"
            "Try --list-devices, then pick one with --input-device."
        )

    def _probe_output(self) -> tuple[int, int]:
        for rate in AUDIO_RATES:
            for channels in (1, 2):
                if _device_accepts(sd.check_output_settings, self.args.output_device, rate, channels):
                    return rate, channels
        raise RuntimeError(
            "Couldn't find a speaker setting this device accepts.\n"
            "Try --list-devices, then pick one with --output-device."
        )

    def _start_input(self) -> None:
        if self._in_stream is not None:
            return
        stream = sd.InputStream(
            samplerate=self._in_rate,
            channels=self._in_channels,
            dtype="int16",
            blocksize=self.codec.samples_per_frame * self.in_factor,
            device=self.args.input_device,
            callback=self._mic_callback,
        )
        stream.start()
        self._in_stream = stream

    def _stop_input(self) -> None:
        stream, self._in_stream = self._in_stream, None
        _close_quietly(stream)
        while True:
            try:
                self._mic_q.get_nowait()
            except queue.Empty:
                break

    def _follow_ptt_for_mic(self, in_tx: bool) -> None:
        """The mic is only open while you're holding PTT, which saves power on battery."""
        if self.ptt.is_active():
            if self._in_stream is None and time.monotonic() >= self._mic_retry_at:
                try:
                    self._start_input()
                except Exception as exc:
                    self._mic_retry_at = time.monotonic() + 1.0
                    self.stats.set_error(f"Couldn't open the mic: {exc}")
        elif self._in_stream is not None and not in_tx:
            self._stop_input()

    def _ensure_output(self) -> None:
        """Start the speaker when there's something to play."""
        with self._audio_lock:
            self._last_play = time.monotonic()
            if self._out_stream is not None:
                return
            try:
                k = self._out_rate // SAMPLE_RATE
                stream = sd.OutputStream(
                    samplerate=self._out_rate,
                    channels=self._out_channels,
                    dtype="int16",
                    blocksize=160 * k,
                    device=self.args.output_device,
                    callback=self.player.callback,
                )
                stream.start()
            except Exception as exc:
                self.stats.set_error(f"Couldn't open the speaker: {exc}")
                return
            self._out_stream = stream

    def _stop_output_if_idle(self, now: float) -> None:
        """Stop the speaker after two seconds with nothing left to play."""
        if self._out_stream is None:
            return
        with self._audio_lock:
            if self._out_stream is None or self.player.busy() or now - self._last_play < 2.0:
                return
            stream, self._out_stream = self._out_stream, None
        _close_quietly(stream)

    def close_audio(self) -> None:
        self._stop_input()
        with self._audio_lock:
            stream, self._out_stream = self._out_stream, None
        _close_quietly(stream)

    def start_threads(self) -> None:
        for name, target in (("tx", self._tx_loop), ("rx", self._rx_loop), ("sender", self._sender_loop)):
            t = threading.Thread(target=target, name=f"walkie-{name}", daemon=True)
            t.start()
            self._threads.append(t)

    def shutdown(self) -> None:
        self.stop.set()
        self.ptt.stop()
        if self.button is not None:
            self.button.stop()
        for t in self._threads:
            t.join(timeout=1.5)
        self.close_audio()
        try:
            self.transport.close()
        except Exception:
            pass

    def start_button(self) -> None:
        """Hook up a hardware push to talk button if there is one."""
        if self.args.no_button or not sys.platform.startswith("linux"):
            return
        asked = self.args.ptt_button or ("auto" if self.args.headless else None)
        if asked and asked != "auto":
            path = asked
        else:
            path = find_button_device(loose=(asked == "auto"))
        if not path:
            if asked:
                self.stats.set_error("Couldn't find a push to talk button. Pass its path with --ptt-button.")
            return
        try:
            watcher = ButtonWatcher(path, self.args.ptt_key, self.ptt)
        except PermissionError:
            self.stats.set_error(f"Not allowed to read {path}. Add yourself to the input group, then log in again.")
            return
        except OSError as exc:
            self.stats.set_error(f"Couldn't open the button at {path}: {exc}")
            return
        watcher.start()
        self.button = watcher
        self.ptt.button_name = path

    # -- real-time audio callback ---------------------------------------------------------------
    def _mic_callback(self, indata, frames, time_info, status) -> None:
        if status:
            self.mic_overflows += 1
        if self._mic_q.qsize() < 200:
            self._mic_q.put(indata[:, 0].copy())

    # -- RX path ----------------------------------------------------------------------------------
    def handle_rx(self, data: bytes, rssi: float | None, snr: float | None) -> None:
        """Called from the radio/loopback thread for every PRIVATE_APP payload."""
        try:
            pkt = parse_packet(data, self.codec.bytes_per_frame)
        except PacketError as err:
            if err.kind == "crc":
                self.stats.inc("crc_errors")
            elif err.kind != "magic":
                self.stats.inc("format_errors")
            return
        self.stats.set_link(rssi, snr)
        if pkt.ptype == PKT_VOICE:
            self.stats.inc("rx_packets")
        self.last_rx_at = time.monotonic()
        self.jb.push(pkt.ptype, pkt.seq, pkt.payload)

    def _rx_loop(self) -> None:
        bpf = self.codec.bytes_per_frame
        while not self.stop.is_set():
            try:
                self._stop_output_if_idle(time.monotonic())
                events = self.jb.poll()
                if not events:
                    self.stop.wait(0.010)
                    continue
                for kind, value in events:
                    if kind == "voice":
                        payload: bytes = value  # type: ignore[assignment]
                        pcm = np.concatenate(
                            [self.codec.decode_frame(payload[i:i + bpf]) for i in range(0, len(payload), bpf)]
                        )
                        if self.smoother is not None:
                            pcm = self.smoother.process(pcm)
                        self.player.push(pcm)
                        self.last_rx_at = time.monotonic()
                    elif kind == "lost":
                        n = int(value)  # type: ignore[arg-type]
                        self.stats.inc("dropped", n)
                        self.player.push(np.zeros(min(n, 3) * self.packet_samples, dtype=np.int16))
                    elif kind == "eot":
                        self.player.push(self.beep)
                        self.last_rx_at = time.monotonic()
            except Exception as exc:
                self.stats.set_error(f"Couldn't play incoming audio: {exc}")
                self.stop.wait(0.05)

    # -- TX path ----------------------------------------------------------------------------------
    def _enqueue(self, data: bytes, counts_as_sent: bool, post_delay: float = 0.0) -> None:
        try:
            self._out_q.put_nowait((data, counts_as_sent, post_delay, self._tx_dest))
        except queue.Full:
            self.stats.inc("tx_errors")
            self.stats.set_error("The radio can't keep up, so a packet was skipped.")

    def _sender_loop(self) -> None:
        while not self.stop.is_set():
            try:
                data, counts, post_delay, dest = self._out_q.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                self.transport.send(data, dest)
                if counts:
                    self.stats.inc("tx_packets")
            except Exception as exc:
                self.stats.inc("tx_errors")
                self.stats.set_error(f"Couldn't send: {exc}")
            if post_delay > 0:
                self.stop.wait(post_delay)

    def _tx_loop(self) -> None:
        spf = self.codec.samples_per_frame
        threshold = self.args.threshold
        acc = np.zeros(0, dtype=np.int16)
        hang_left = 0
        in_tx = False
        frames: list[bytes] = []
        flags: list[bool] = []
        voice_packets = 0
        seq = 0
        silent_frame = np.zeros(spf, dtype=np.int16)
        mute_left = 0
        native_rem = np.zeros(0, dtype=np.int16)

        def emit_group() -> None:
            nonlocal seq, voice_packets, frames, flags
            if frames:
                if any(flags):
                    self._enqueue(build_packet(PKT_VOICE, seq, b"".join(frames)), True)
                    seq = (seq + 1) & 0xFFFF
                    voice_packets += 1
                else:
                    self.stats.inc("gated")
            frames, flags = [], []

        def finish_tx() -> None:
            nonlocal in_tx
            if frames:  # pad the partial group with silence so it forms a full packet
                while len(frames) < FRAMES_PER_PACKET:
                    frames.append(self.codec.encode_frame(silent_frame))
                    flags.append(False)
                emit_group()
            if voice_packets > 0:
                eot = build_packet(PKT_EOT, seq, b"")
                for i in range(EOT_REPEATS):
                    self._enqueue(eot, False, EOT_SPACING_S if i < EOT_REPEATS - 1 else 0.0)
            in_tx = False
            self.tx_active = False
            self._stop_input()

        while not self.stop.is_set():
            try:
                self._follow_ptt_for_mic(in_tx)
                try:
                    block = self._mic_q.get(timeout=0.05)
                    if self.in_factor > 1:
                        block = np.concatenate((native_rem, block))
                        usable = len(block) // self.in_factor * self.in_factor
                        native_rem = block[usable:]
                        block = down_k(block[:usable], self.in_factor)
                    acc = block if acc.size == 0 else np.concatenate((acc, block))
                except queue.Empty:
                    pass

                while len(acc) >= spf:
                    frame, acc = acc[:spf], acc[spf:]
                    wide = frame.astype(np.int32)
                    rms = float(np.sqrt(np.mean(wide * wide)))
                    peak = int(np.max(np.abs(wide)))

                    # meter: fast attack, slow release
                    db = 20.0 * math.log10(max(peak, 1) / 32768.0)
                    self.level_db = max(db, self.level_db - 2.0)

                    # noise gate with hangover
                    if rms >= threshold:
                        hang_left = self.hang_frames
                        voice = True
                    elif hang_left > 0:
                        hang_left -= 1
                        voice = True
                    else:
                        voice = False
                    if mute_left > 0:  # don't transmit our own talk chirp
                        mute_left -= 1
                        hang_left = 0
                        voice = False
                    self.gate_open = voice

                    ptt = self.ptt.is_active()
                    if ptt and not in_tx:
                        self._tx_dest = self.tx_target
                        if self._rx_active(time.monotonic()):
                            # Warn, but still transmit: the user decides whether to talk over the other station.
                            self.stats.set_error("Channel busy, receiving. Transmitting anyway.")
                        self.codec.reset_encoder()
                        seq = random.getrandbits(16)
                        frames, flags = [], []
                        voice_packets = 0
                        in_tx = True
                        self.tx_active = True
                        if self.chirp_on:
                            self.player.push(self.chirp)
                            mute_left = self.chirp_frames
                    elif not ptt and in_tx:
                        finish_tx()

                    if in_tx:
                        # Always encode, even when gated, to keep Codec2 predictor state continuous.
                        frames.append(self.codec.encode_frame(frame))
                        flags.append(voice)
                        if len(frames) >= FRAMES_PER_PACKET:
                            emit_group()

                if in_tx and not self.ptt.is_active():
                    finish_tx()  # PTT released while the mic was momentarily silent/stalled
            except Exception as exc:
                self.stats.set_error(f"Trouble with the mic: {exc}")
                in_tx = False
                self.tx_active = False
                frames, flags = [], []
                self.stop.wait(0.05)

        if in_tx:
            self.tx_active = False

    # -- UI ----------------------------------------------------------------------------------------
    def _rx_active(self, now: float) -> bool:
        return now - self.last_rx_at < 0.6 or self.player.busy()

    def render(self) -> Panel:
        now = time.monotonic()
        snap = self.stats.snapshot()
        tx = self.tx_active
        rx = (not tx) and self._rx_active(now)

        if tx:
            border, status = "red", Text(" TRANSMITTING ", style="bold white on red")
        elif rx:
            border, status = "green", Text(" RECEIVING ", style="bold black on green")
        else:
            border, status = "blue", Text(" STANDING BY ", style="dim blue")

        c = self.codec
        frame_ms = 1000.0 * c.samples_per_frame / SAMPLE_RATE
        payload_len = FRAMES_PER_PACKET * c.bytes_per_frame

        where = Text()
        if self.args.test:
            where.append("Test mode", style="bold yellow")
            where.append(f", {self.transport.location}")
        else:
            where.append("Live", style="bold green")
            where.append(f" on {self.transport.location}")

        mic = level_bar(self.level_db)
        mic.append(f"  {self.level_db:5.0f} dB  ")
        if self.gate_open:
            mic.append("hearing you", style="bold green")
        else:
            mic.append("quiet", style="dim")

        counts = _tally([
            (snap["tx_packets"], "sent"),
            (snap["rx_packets"], "received"),
            (snap["gated"], "skipped as silence"),
            (snap["dropped"], "lost"),
        ])
        problems = [
            (snap["crc_errors"], "bad checksums"),
            (snap["format_errors"], "malformed"),
            (snap["tx_errors"], "failed sends"),
        ]
        if any(n for n, _ in problems):
            trouble = _tally([p for p in problems if p[0]], style="yellow")
        else:
            trouble = Text("Everything is clean", style="dim")

        if snap["rssi"] is None:
            signal_line = Text("Waiting to hear another radio", style="dim")
        else:
            signal_line = Text(f"Signal {snap['rssi']:.0f} dBm", style="bold")
            if snap["snr"] is not None:
                signal_line.append(f", {snap['snr']:.1f} dB over the noise", style="grey62")

        footer = Text()
        if self.ptt.button_name:
            footer.append("Hold the Flipper button to talk, or the space bar.\n", style="bold")
        elif self.ptt.global_active:
            footer.append("Hold the space bar to talk, from any window.\n", style="bold")
        else:
            footer.append("Hold the space bar to talk.\n", style="bold")
            if self.ptt.note:
                footer.append(f"{self.ptt.note}\n", style="grey50")
        footer.append("Press Q when you're done.", style="grey50")
        if self.args.test:
            footer.append("\nHeadphones help in test mode.", style="yellow")
        if snap["error"] and now - snap["error_at"] < ERROR_SHOW_S:
            footer.append(f"\n{snap['error']}", style="bold red")

        body = Group(
            status,
            Text(""),
            where,
            Text(self.transport.summary, style="grey62"),
            Text(f"Codec2 at {c.bitrate} bps, {c.bytes_per_frame} bytes a frame", style="grey62"),
            Text(
                f"{FRAMES_PER_PACKET} frames per packet, {self.packet_duration_s * 1000:.0f} ms of voice, "
                f"{payload_len} byte payload, {payload_len + MIN_PACKET_LEN} on air",
                style="grey62",
            ),
            Text(""),
            mic,
            Text(""),
            counts,
            trouble,
            signal_line,
            Text(""),
            footer,
        )
        return Panel(body, title=APP_NAME, border_style=border, padding=(1, 2))


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #
def device_arg(value: str) -> int | str:
    return int(value) if value.strip().lstrip("-").isdigit() else value


CONFIG_KEYS = (
    "port", "bitrate", "threshold", "input_device", "output_device",
    "ptt_button", "ptt_key", "raw_audio", "no_chirp",
)
CONFIG_FILE = Path.home() / ".config" / "flipper-walkie" / "config.json"


def _read_json_file(path: Path) -> Any:
    """Read a JSON file. A corrupt one is moved aside, never deleted."""
    if not path.exists():
        return None
    try:
        with open(path, encoding="utf-8") as fh:
            return json.load(fh)
    except (OSError, ValueError):
        try:
            os.replace(path, path.with_name(f"{path.name}.bad-{int(time.time())}"))
        except OSError:
            pass
        return None


def _write_json_atomic(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=2)
        fh.write("\n")
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def _valid_config_value(key: str, value: Any) -> bool:
    if key == "bitrate":
        return value in (1200, 2400)
    if key == "threshold":
        return isinstance(value, (int, float)) and not isinstance(value, bool) and value >= 0
    if key in ("raw_audio", "no_chirp"):
        return isinstance(value, bool)
    if key in ("input_device", "output_device"):
        return value is None or (isinstance(value, (int, str)) and not isinstance(value, bool))
    if key == "ptt_key":
        return value is None or (isinstance(value, int) and not isinstance(value, bool))
    return value is None or isinstance(value, str)  # port, ptt_button


def load_config(path: Path | None = None) -> dict[str, Any]:
    """Saved defaults from config.json. Anything unreadable or out of range is ignored."""
    raw = _read_json_file(path or CONFIG_FILE)
    if not isinstance(raw, dict):
        return {}
    settings: dict[str, Any] = {}
    for key, value in raw.items():
        if key in CONFIG_KEYS and _valid_config_value(key, value):
            settings[key] = float(value) if key == "threshold" else value
    return settings


def save_config(args: argparse.Namespace) -> Path:
    """Write the active settings to config.json, atomically."""
    values: dict[str, Any] = {key: getattr(args, key) for key in CONFIG_KEYS}
    values["threshold"] = float(values["threshold"])
    _write_json_atomic(CONFIG_FILE, {"version": 1, **values})
    print(f"Saved your settings to {CONFIG_FILE}")
    return CONFIG_FILE


def _device_accepts(check, device: Any, rate: int, channels: int) -> bool:
    try:
        check(device=device, samplerate=rate, channels=channels, dtype="int16")
        return True
    except Exception:
        return False


def run_calibrate(args: argparse.Namespace) -> int:
    """Listen to the room for three seconds and suggest a noise gate threshold."""
    device = args.input_device
    choice = next(
        ((rate, ch) for rate in AUDIO_RATES for ch in (1, 2)
         if _device_accepts(sd.check_input_settings, device, rate, ch)),
        None,
    )
    if choice is None:
        print("Couldn't open the microphone at any usable setting. Try --list-devices, then --input-device.",
              file=sys.stderr)
        return 1
    rate, channels = choice
    seconds = 3
    print("Stay quiet for a moment while I listen to the room.", flush=True)
    frames = sd.rec(seconds * rate, samplerate=rate, channels=channels, dtype="int16", device=device)
    for n in range(seconds, 0, -1):
        print(f"  {n}...", flush=True)
        time.sleep(1.0)
    sd.wait()

    mono = np.asarray(frames)[:, 0].astype(np.int16)
    k = rate // SAMPLE_RATE
    if k > 1:
        mono = down_k(mono, k)
    block = SAMPLE_RATE // 50  # 20 ms blocks
    usable = len(mono) // block * block
    blocks = mono[:usable].astype(np.float64).reshape(-1, block)
    rms = np.sqrt(np.mean(blocks * blocks, axis=1))
    floor = float(np.mean(rms))
    peak = float(np.max(rms))
    threshold = max(150.0, peak * 1.35)

    print(f"The room averages {floor:.0f} and peaks at {peak:.0f}.")
    print(f"Recommended threshold: {threshold:.0f}. Use --threshold {threshold:.0f} to apply it.")
    args.threshold = threshold
    if args.save_config:
        save_config(args)
    return 0


def key_arg(value: str) -> int:
    name = value.strip().upper()
    if name in KEY_NAMES:
        return KEY_NAMES[name]
    try:
        return int(value, 0)
    except ValueError:
        raise argparse.ArgumentTypeError(
            f"unknown key {value!r}; use a number or one of {', '.join(sorted(KEY_NAMES))}"
        )


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="flipper_walkie.py",
        description="A push to talk radio for Meshtastic.",
    )
    p.add_argument("--test", "--loopback", dest="test", action="store_true",
                   help="try everything on this machine with a simulated radio")
    p.add_argument("--port", default=None, help="serial port of your Meshtastic node (default: find it automatically)")
    p.add_argument("--bitrate", type=int, choices=(1200, 2400), default=1200,
                   help="Codec2 bitrate (1200 goes farthest, 2400 sounds clearer)")
    p.add_argument("--configure-radio", action="store_true",
                   help="tune the node for voice (US 915 MHz, SF7, 125 kHz, 4/5, 17 dBm, no hops), then carry on")
    p.add_argument("--threshold", type=float, default=DEFAULT_THRESHOLD,
                   help=f"how loud you need to be before audio is sent (default {DEFAULT_THRESHOLD:.0f})")
    p.add_argument("--input-device", type=device_arg, default=None, help="audio input device index or name")
    p.add_argument("--output-device", type=device_arg, default=None, help="audio output device index or name")
    p.add_argument("--list-devices", action="store_true", help="list audio devices and exit")
    p.add_argument("--terminal-keys", "--no-global-key", dest="terminal_keys", action="store_true",
                   help="skip global key capture and listen for the space bar in this window only")
    dev = p.add_argument_group("running on the Flipper One itself")
    dev.add_argument("--headless", "--on-device", dest="headless", action="store_true",
                     help="no screen or keyboard needed: talk with the hardware button, hear it through the speaker")
    dev.add_argument("--doctor", action="store_true",
                     help="check what this machine has (audio, radio, button, permissions) and what's missing")
    dev.add_argument("--no-chirp", action="store_true",
                     help="don't play the little blip when you start talking")
    dev.add_argument("--install-service", action="store_true",
                     help="set Flipper Walkie to start by itself whenever the Flipper One boots")
    p.add_argument("--raw-audio", action="store_true",
                   help="play incoming voice exactly as decoded, without the smoothing filter")
    btn = p.add_argument_group("hardware push to talk button (Linux)")
    btn.add_argument("--ptt-button", nargs="?", const="auto", default=None, metavar="DEVICE",
                     help="use a button from /dev/input, for example /dev/input/event3; "
                          "with no value, look for one, including gpio-keys buttons")
    btn.add_argument("--ptt-key", type=key_arg, default=None, metavar="KEY",
                     help="only react to this key or button code (a number, or a name like KEY_PROG1)")
    btn.add_argument("--no-button", action="store_true", help="ignore hardware buttons entirely")
    sim = p.add_argument_group("loopback simulation (--test)")
    sim.add_argument("--sim-latency-ms", type=float, default=45.0, help="simulated air time (default 45)")
    sim.add_argument("--sim-jitter-ms", type=float, default=12.0, help="simulated jitter either way (default 12)")
    sim.add_argument("--sim-loss", type=float, default=0.0, help="chance of losing a packet, from 0 to 1 (default 0)")
    p.add_argument("--calibrate", action="store_true",
                   help="listen to the room for 3 seconds and suggest a noise gate threshold")
    p.add_argument("--save-config", action="store_true",
                   help="save the active settings to ~/.config/flipper-walkie/config.json and exit")
    p.set_defaults(**load_config())
    return p


def _selfcheck() -> None:
    if crc16_ccitt(b"123456789") != 0x29B1:
        raise SystemExit("The checksum routine is giving wrong answers; refusing to start.")
    probe = build_packet(PKT_EOT, 0xFFFF)
    if parse_packet(probe, 6) != Packet(PKT_EOT, 0xFFFF, b""):
        raise SystemExit("Packet framing failed its own test; refusing to start.")


def run_doctor(args: argparse.Namespace) -> int:
    """Say plainly what this machine has and what it's missing."""
    import platform
    import shutil

    def line(ok: bool | None, text: str) -> None:
        mark = {True: "ok     ", False: "missing", None: "note   "}[ok]
        print(f"  {mark}  {text}")

    pretty = platform.system()
    try:
        with open("/etc/os-release") as fh:
            for row in fh:
                if row.startswith("PRETTY_NAME="):
                    pretty = row.split("=", 1)[1].strip().strip('"')
    except OSError:
        pass
    print(f"\nThis machine: {pretty}, {platform.machine()}, Python {platform.python_version()}\n")

    print("Voice codec")
    if pycodec2 is None or np is None:
        line(False, "numpy or pycodec2 is missing (pip install numpy pycodec2)")
    else:
        try:
            codec = VoiceCodec(args.bitrate)
            line(True, f"Codec2 works at {args.bitrate} bps ({codec.bytes_per_frame} bytes a frame)")
        except CodecError as exc:
            line(False, str(exc))

    print("\nAudio")
    if sd is None:
        line(False, "sounddevice is missing (pip install sounddevice)")
    else:
        try:
            devices = sd.query_devices()
            ins = [d["name"] for d in devices if d["max_input_channels"] > 0]
            outs = [d["name"] for d in devices if d["max_output_channels"] > 0]
            line(bool(ins), f"{len(ins)} microphone(s): " + (", ".join(ins[:3]) or "none found"))
            line(bool(outs), f"{len(outs)} speaker(s): " + (", ".join(outs[:3]) or "none found"))
        except Exception as exc:
            line(False, f"couldn't list audio devices ({exc})")

    print("\nRadio")
    try:
        import meshtastic  # noqa: F401
        line(True, "Meshtastic library is installed")
    except ImportError:
        line(False, "Meshtastic library is missing (pip install meshtastic pypubsub)")
    ports = MeshtasticTransport.candidate_ports()
    line(bool(ports), "serial ports: " + (", ".join(ports) if ports else "none yet; plug the radio in, or pass --port for a UART"))

    print("\nPush to talk button")
    strict = find_button_device()
    loose = find_button_device(loose=True)
    if strict:
        line(True, f"found one at {strict}")
    elif loose:
        line(None, f"found a possible button at {loose}; use --ptt-button to pick it")
    else:
        line(False, "no button device found; check /proc/bus/input/devices, then use --ptt-button PATH")

    print("\nStarting at boot")
    line(shutil.which("systemctl") is not None, "systemd is available" if shutil.which("systemctl") else "no systemd (--install-service will give you a cron line)")

    print("\nPermissions")
    try:
        import grp
        mine = {grp.getgrgid(g).gr_name for g in os.getgroups()}
        for group, why in (("dialout", "serial radio"), ("input", "hardware button"), ("audio", "mic and speaker")):
            line(group in mine, f"{group} group ({why})")
    except Exception:
        line(None, "couldn't check groups")

    print("\nDashboard")
    line(HAVE_RICH, "rich is installed" if HAVE_RICH else "rich is missing; fine for --headless, otherwise pip install rich")
    print()
    return 0


def install_service(args: argparse.Namespace) -> int:
    """Write a systemd user service so the radio comes up on its own after boot."""
    import shlex
    from pathlib import Path

    if not sys.platform.startswith("linux"):
        print("The auto start service is for Linux, which is what the Flipper One runs.", file=sys.stderr)
        return 1
    script = Path(sys.argv[0]).resolve() if sys.argv[0].endswith(".pyz") else Path(__file__).resolve()
    cmd = [sys.executable, str(script), "--headless", "--bitrate", str(args.bitrate),
           "--threshold", f"{args.threshold:g}"]
    if args.test:
        cmd.append("--test")
    if args.port:
        cmd += ["--port", args.port]
    if args.input_device is not None:
        cmd += ["--input-device", str(args.input_device)]
    if args.output_device is not None:
        cmd += ["--output-device", str(args.output_device)]
    if args.ptt_button and args.ptt_button != "auto":
        cmd += ["--ptt-button", args.ptt_button]
    elif args.ptt_button == "auto":
        cmd.append("--ptt-button")
    if args.ptt_key is not None:
        cmd += ["--ptt-key", str(args.ptt_key)]
    if args.no_chirp:
        cmd.append("--no-chirp")

    import shutil
    if shutil.which("systemctl") is None:
        print("This system doesn't use systemd, so use cron instead. Run crontab -e and add this line:\n")
        print(f"    @reboot sleep 15 && {shlex.join(cmd)} >> ~/flipper-walkie.log 2>&1\n")
        print("Or start it by hand whenever you like:")
        print(f"    nohup {shlex.join(cmd)} > ~/flipper-walkie.log 2>&1 &")
        return 0

    unit = (
        "[Unit]\n"
        "Description=Flipper Walkie push to talk radio\n"
        "After=sound.target\n\n"
        "[Service]\n"
        f"ExecStart={shlex.join(cmd)}\n"
        "Restart=on-failure\n"
        "RestartSec=3\n\n"
        "[Install]\n"
        "WantedBy=default.target\n"
    )
    target = Path.home() / ".config" / "systemd" / "user" / "flipper-walkie.service"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(unit)
    print(f"Saved {target}\n")
    print("To switch it on:")
    print("    systemctl --user daemon-reload")
    print("    systemctl --user enable --now flipper-walkie")
    print("    sudo loginctl enable-linger $USER      # so it starts at boot, before anyone logs in\n")
    print("To watch what it's doing:")
    print("    journalctl --user -u flipper-walkie -f\n")
    print("If it can't reach the radio or the button, add yourself to the right groups and log in again:")
    print("    sudo usermod -aG dialout,input,audio $USER")
    return 0


def run_headless(app: WalkieApp) -> None:
    """No screen: print a quiet line whenever something changes, stop on Ctrl+C or SIGTERM."""
    def stamp(msg: str) -> None:
        print(f"{time.strftime('%H:%M:%S')}  {msg}", flush=True)

    def halt(signum, frame) -> None:
        app.stop.set()

    signal.signal(signal.SIGINT, halt)
    signal.signal(signal.SIGTERM, halt)

    if app.button is not None:
        stamp("Ready. Hold the button and talk.")
    else:
        stamp("Ready, but there's no push to talk button yet.")
    last_state = ""
    last_error_at = 0.0
    while not app.stop.wait(0.1):
        now = time.monotonic()
        if app.tx_active:
            state = "Transmitting"
        elif app._rx_active(now):
            state = "Receiving"
        else:
            state = "Standing by"
        if state != last_state:
            stamp(state)
            last_state = state
        snap = app.stats.snapshot()
        if snap["error"] and snap["error_at"] > last_error_at:
            stamp(snap["error"])
            last_error_at = snap["error_at"]


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if MISSING_DEPS and not (args.doctor or args.install_service):
        print(dependency_help(), file=sys.stderr)
        return 1
    if args.calibrate:
        return run_calibrate(args)
    if args.save_config:
        save_config(args)
        return 0
    if args.list_devices:
        print(sd.query_devices())
        return 0
    if args.threshold < 0:
        print("--threshold can't be negative.", file=sys.stderr)
        return 2
    if not 0.0 <= args.sim_loss <= 1.0:
        print("--sim-loss has to be between 0 and 1.", file=sys.stderr)
        return 2
    if args.doctor:
        return run_doctor(args)
    if args.install_service:
        return install_service(args)
    if args.headless:
        args.terminal_keys = True  # there is no display or keyboard to listen to
    if not args.headless and not HAVE_RICH:
        print("The dashboard needs the rich library: pip install rich\n"
              "Or skip the dashboard with --headless.", file=sys.stderr)
        return 1
    if not args.headless and not (sys.stdin.isatty() and sys.stdout.isatty()):
        print("Flipper Walkie needs to run in a real terminal window.", file=sys.stderr)
        return 2

    _selfcheck()

    stats = Stats()
    if args.headless:
        logging.basicConfig(level=logging.WARNING, format="%(message)s", force=True)
    else:
        logging.basicConfig(level=logging.WARNING, handlers=[UiLogHandler(stats)], force=True)

    try:
        codec = VoiceCodec(args.bitrate)
    except CodecError as exc:
        print(f"Codec2 trouble: {exc}", file=sys.stderr)
        return 1

    app = WalkieApp(args, codec, stats)

    def say(msg: str) -> None:
        print(msg, flush=True)

    code = 0
    try:
        try:
            app.open_radio(say)
        except RadioError as exc:
            print(f"\nCouldn't reach the radio: {exc}\n\nYou can still try everything with --test.", file=sys.stderr)
            return 1
        try:
            app.open_audio()
        except RuntimeError as exc:
            print(f"\n{exc}", file=sys.stderr)
            return 1

        app.ptt.start()
        app.start_button()
        app.start_threads()

        if args.headless:
            run_headless(app)
            print("Signing off.", flush=True)
            return 0

        signal.signal(signal.SIGINT, signal.default_int_handler)
        fd = sys.stdin.fileno()
        console = Console()
        try:
            with TerminalGuard(fd, on_sigterm=app.stop.set):
                with Live(
                    get_renderable=app.render, console=console, screen=True,
                    refresh_per_second=UI_HZ, redirect_stdout=False, redirect_stderr=False,
                ):
                    while not app.stop.is_set():
                        readable, _, _ = select.select([fd], [], [], 0.05)
                        if not readable:
                            continue
                        data = os.read(fd, 256)
                        if not data:
                            break  # stdin closed
                        now = time.monotonic()
                        for byte in data:
                            if byte == 0x20:
                                app.ptt.feed_terminal_space(now)
                            elif byte in (0x71, 0x51):  # q / Q
                                app.stop.set()
        except KeyboardInterrupt:
            pass
    except Exception as exc:
        print(f"Something went wrong: {exc}", file=sys.stderr)
        code = 1
    finally:
        app.shutdown()
    print("Signing off.")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
