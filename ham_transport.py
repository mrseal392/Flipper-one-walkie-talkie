#!/usr/bin/env python3
"""
Ham transport for Flipper Walkie: voice over 2 m (145 MHz) and 70 cm (440 MHz) amateur radio.

Two ways to connect:
    kiss    a KISS packet TNC on a serial port (Direwolf, Mobilinkd, or similar)
    sa818   an SA818-V (2 m) or SA818-U (70 cm) module, set up over its UART, with the
            packets sent through a KISS TNC on --data-port

The same Codec2 voice, CRC-16 packet framing and jitter buffer from flipper_walkie.py
are used on the air. Each packet is wrapped in an AX.25 UI frame inside KISS, so any
standard TNC can carry it.

Amateur radio rules: you need a license that covers the frequency you use. Each
transmission carries your callsign in plain text, and a station ID goes out at least
every ten minutes, and at the end of a transmission when one is due (FCC Part 97).
Nothing is encrypted.

Live use needs pyserial and rich:
    pip install pyserial rich

Keep this file in the same folder as flipper_walkie.py.

Examples:
    python3 ham_transport.py --test --callsign N0CALL
    python3 ham_transport.py --mode kiss --port /dev/ttyUSB0 --callsign N0CALL --freq 145.500
    python3 ham_transport.py --mode sa818 --port /dev/ttyUSB0 --data-port /dev/ttyUSB1 \
        --callsign N0CALL --freq 446.000 --squelch 4
    python3 ham_transport.py --doctor --callsign N0CALL
"""
from __future__ import annotations

import argparse
import glob
import logging
import os
import platform
import re
import select
import shutil
import signal
import sys
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

try:
    import flipper_walkie as fw
except ImportError as exc:
    sys.stderr.write(
        "ham_transport.py needs flipper_walkie.py in the same folder.\n"
        f"    {exc}\n"
        "Put ham_transport.py next to flipper_walkie.py and contacts.py, then try again.\n"
    )
    raise SystemExit(1)

try:
    from rich.console import Console
    from rich.live import Live

    HAVE_LIVE = True
except ImportError:
    HAVE_LIVE = False

log = logging.getLogger("ham_transport")

MAGIC = fw.MAGIC
PKT_EOT = fw.PKT_EOT

# KISS framing
KISS_FEND = 0xC0
KISS_FESC = 0xDB
KISS_TFEND = 0xDC
KISS_TFESC = 0xDD
KISS_MAX_FRAME = 1024

# AX.25 UI frames
AX25_CONTROL_UI = 0x03
AX25_PID_NO_LAYER3 = 0xF0
DEST_CALL = ("WALKIE", 0)

# Station identification
ID_INTERVAL_MAX_S = 600.0  # FCC Part 97: no longer than ten minutes
DEFAULT_ID_INTERVAL_S = 600.0

# Bands and modules
VHF_AMATEUR = (144.0, 148.0)
UHF_AMATEUR = (420.0, 450.0)
SA818_V_RANGE = (134.0, 174.0)
SA818_U_RANGE = (400.0, 480.0)
SA818_BANDWIDTHS = (12.5, 25.0)
SA818_CONTROL_BAUD = 9600
AT_TIMEOUT_S = 2.0
DEFAULT_FREQ_MHZ = 145.500

CALLSIGN_RE = re.compile(r"^([A-Z0-9]{3,6})(?:-([0-9]{1,2}))?$")


# --------------------------------------------------------------------------- #
# Callsigns, frequencies and modules
# --------------------------------------------------------------------------- #
def parse_callsign(text: str) -> tuple[str, int]:
    """Return (callsign, ssid). Accepts N0CALL or N0CALL-1."""
    match = CALLSIGN_RE.match(text.strip().upper())
    if match is None or not (re.search(r"[A-Z]", match.group(1)) and re.search(r"[0-9]", match.group(1))):
        raise ValueError(f"{text!r} doesn't look like a callsign. Use something like N0CALL or N0CALL-1.")
    ssid = int(match.group(2) or 0)
    if ssid > 15:
        raise ValueError("the number after the dash must be between 0 and 15")
    return match.group(1), ssid


def band_for(freq: float) -> str:
    """Return "2m" or "70cm", or raise ValueError for anything outside the bands this app supports."""
    if VHF_AMATEUR[0] <= freq <= VHF_AMATEUR[1]:
        return "2m"
    if UHF_AMATEUR[0] <= freq <= UHF_AMATEUR[1]:
        return "70cm"
    raise ValueError(
        f"{freq:g} MHz isn't in a supported band. Use 144.0 to 148.0 MHz (2 m) "
        "or 420.0 to 450.0 MHz (70 cm)."
    )


def module_for(freq: float) -> str:
    return "v" if band_for(freq) == "2m" else "u"


def check_module_covers(freq: float, module: str) -> None:
    low, high = SA818_V_RANGE if module == "v" else SA818_U_RANGE
    if not low <= freq <= high:
        raise ValueError(
            f"the SA818-{module.upper()} module covers {low:.0f} to {high:.0f} MHz, not {freq:g} MHz"
        )


def station_id_text(callsign: str) -> bytes:
    return f"DE {callsign.upper()}".encode("ascii")


# --------------------------------------------------------------------------- #
# KISS and AX.25 framing
# --------------------------------------------------------------------------- #
def kiss_encode(frame: bytes) -> bytes:
    out = bytearray((KISS_FEND, 0x00))  # port 0, data frame
    for b in frame:
        if b == KISS_FEND:
            out += bytes((KISS_FESC, KISS_TFEND))
        elif b == KISS_FESC:
            out += bytes((KISS_FESC, KISS_TFESC))
        else:
            out.append(b)
    out.append(KISS_FEND)
    return bytes(out)


class KissDecoder:
    """Turns a stream of KISS bytes into complete data frames. Oversized frames are dropped."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._escaped = False
        self._overflow = False

    def feed(self, data: bytes) -> list[bytes]:
        frames: list[bytes] = []
        for b in data:
            if b == KISS_FEND:
                if len(self._buf) > 1 and (self._buf[0] & 0x0F) == 0 and not self._overflow:
                    frames.append(bytes(self._buf[1:]))
                self._buf.clear()
                self._escaped = False
                self._overflow = False
                continue
            if self._escaped:
                self._escaped = False
                if b == KISS_TFEND:
                    b = KISS_FEND
                elif b == KISS_TFESC:
                    b = KISS_FESC
            elif b == KISS_FESC:
                self._escaped = True
                continue
            if len(self._buf) < KISS_MAX_FRAME:
                self._buf.append(b)
            else:
                self._overflow = True
        return frames


def _ax25_address(call: str, ssid: int, last: bool) -> bytes:
    padded = call.ljust(6)[:6]
    shifted = bytes(ord(c) << 1 for c in padded)
    return shifted + bytes([0x60 | ((ssid & 0x0F) << 1) | (0x01 if last else 0)])


def ax25_ui_frame(dest: tuple[str, int], src: tuple[str, int], info: bytes) -> bytes:
    return (
        _ax25_address(dest[0], dest[1], last=False)
        + _ax25_address(src[0], src[1], last=True)
        + bytes((AX25_CONTROL_UI, AX25_PID_NO_LAYER3))
        + info
    )


def ax25_info(frame: bytes) -> bytes | None:
    """The information field of an AX.25 UI frame, or None for anything else."""
    pos = 0
    for _ in range(10):  # two addresses plus up to eight digipeaters
        if len(frame) < pos + 7:
            return None
        last = frame[pos + 6] & 0x01
        pos += 7
        if last:
            break
    else:
        return None
    if len(frame) < pos + 2 or frame[pos] != AX25_CONTROL_UI:
        return None
    return frame[pos + 2:]


def deliver_kiss(decoder: KissDecoder, chunk: bytes, on_rx: Callable[..., None]) -> None:
    """Pass each voice packet from a KISS stream to the radio layer. Other traffic is ignored."""
    for frame in decoder.feed(chunk):
        info = ax25_info(frame)
        if info and info[:1] == bytes((MAGIC,)):
            on_rx(info, None, None)


# --------------------------------------------------------------------------- #
# Station identification
# --------------------------------------------------------------------------- #
class Packetizer:
    """
    Sends radio packets as AX.25 inside KISS and sends the station ID when it's due.

    The ID goes out before the first packet of a transmission if one is due, and at the
    end of a transmission if one is due. "Due" means the last ID is older than the interval
    (or none has been sent yet). It never goes longer than ten minutes without an ID.
    """

    def __init__(self, callsign: str, id_interval_s: float, write: Callable[[bytes], None]) -> None:
        self.callsign = callsign.upper()
        self.call, self.ssid = parse_callsign(callsign)
        if not 1.0 <= id_interval_s <= ID_INTERVAL_MAX_S:
            raise ValueError(
                "the station ID interval must be between 1 and 600 seconds "
                "(FCC Part 97 allows no more than ten minutes)"
            )
        self.id_interval_s = id_interval_s
        self._write = write
        self._lock = threading.Lock()
        self._last_id: float | None = None
        self.ids_sent = 0

    def id_due(self, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else now
        return self._last_id is None or now - self._last_id >= self.id_interval_s

    def _frame(self, info: bytes) -> bytes:
        return kiss_encode(ax25_ui_frame(DEST_CALL, (self.call, self.ssid), info))

    def send_station_id(self) -> None:
        frame = self._frame(station_id_text(self.callsign))
        with self._lock:
            self._write(frame)
            self._last_id = time.monotonic()
            self.ids_sent += 1

    def send_packet(self, packet: bytes) -> None:
        is_eot = len(packet) > 1 and packet[1] == PKT_EOT
        if not is_eot and self.id_due():
            self.send_station_id()
        frame = self._frame(packet)
        with self._lock:
            self._write(frame)
        if is_eot and self.id_due():
            self.send_station_id()


# --------------------------------------------------------------------------- #
# Serial helpers
# --------------------------------------------------------------------------- #
def open_serial(port: str, baud: int, timeout: float) -> Any:
    try:
        import serial  # pyserial, imported here so --test works without it
    except ImportError as exc:
        raise fw.RadioError("pyserial isn't installed. Run: pip install pyserial") from exc
    try:
        return serial.Serial(port, baud, timeout=timeout)
    except Exception as exc:
        raise fw.RadioError(f"couldn't open {port}: {exc}") from exc


# --------------------------------------------------------------------------- #
# Transports
# --------------------------------------------------------------------------- #
class HamLink:
    """Shared part of the live ham transports: packets out as KISS, packets in from KISS."""

    kind = "LIVE"

    def __init__(self, on_rx: Callable[..., None], callsign: str, id_interval_s: float) -> None:
        self._on_rx = on_rx
        self._callsign = callsign
        self._id_interval_s = id_interval_s
        self.packetizer: Packetizer | None = None
        self._serial: Any = None
        self._reader: threading.Thread | None = None
        self._closing = False
        self.summary = ""
        self.location = ""

    def send(self, data: bytes, destination_id: str = "^all") -> None:
        if self.packetizer is None:
            raise fw.RadioError("the ham link isn't connected")
        self.packetizer.send_packet(data)

    def _start_reader(self, port: Any) -> None:
        self._reader = threading.Thread(target=self._read_loop, args=(port,), name="ham-reader", daemon=True)
        self._reader.start()

    def _read_loop(self, port: Any) -> None:
        decoder = KissDecoder()
        while not self._closing:
            try:
                chunk = port.read(256)
            except Exception as exc:
                if not self._closing:
                    log.warning("Lost the TNC: %s", exc)
                return
            if chunk:
                deliver_kiss(decoder, chunk, self._on_rx)

    def _close_port(self, port: Any) -> None:
        if port is None:
            return
        try:
            port.close()
        except Exception:
            pass

    def close(self) -> None:
        self._closing = True
        port, self._serial = self._serial, None
        self._close_port(port)
        if self._reader is not None:
            self._reader.join(timeout=1.0)


class KissTransport(HamLink):
    """A KISS TNC (Direwolf, Mobilinkd or similar) on a serial port."""

    def __init__(
        self,
        on_rx: Callable[..., None],
        callsign: str,
        id_interval_s: float,
        port: str | None,
        baud: int,
        freq: float,
        opener: Callable[..., Any] = open_serial,
    ) -> None:
        super().__init__(on_rx, callsign, id_interval_s)
        self._port_name = port
        self._baud = baud
        self._opener = opener
        self._freq = freq
        self.location = port or "no port"

    def connect(self, notify: Callable[[str], None]) -> None:
        if not self._port_name:
            raise fw.RadioError("choose the TNC's serial port with --port, for example --port /dev/ttyUSB0")
        notify(f"Opening the TNC on {self._port_name}...")
        self._serial = self._opener(self._port_name, self._baud, 0.2)
        self.packetizer = Packetizer(self._callsign, self._id_interval_s, lambda b: self._serial.write(b))
        self._start_reader(self._serial)
        band = band_for(self._freq)
        self.summary = f"{self._freq:.3f} MHz ({band}), KISS TNC, station {self._callsign.upper()}"


class Sa818Transport(HamLink):
    """
    An SA818-V or SA818-U module, set up over its UART with AT commands. Packets go out
    through a KISS TNC on --data-port, which does the modem work. The module's audio
    pins connect to the sound card, and the TNC keys the radio.
    """

    def __init__(
        self,
        on_rx: Callable[..., None],
        callsign: str,
        id_interval_s: float,
        control_port: str | None,
        data_port: str | None,
        data_baud: int,
        freq: float,
        module: str,
        bandwidth: float,
        squelch: int,
        volume: int,
        opener: Callable[..., Any] = open_serial,
    ) -> None:
        super().__init__(on_rx, callsign, id_interval_s)
        self._control_name = control_port
        self._data_name = data_port
        self._data_baud = data_baud
        self._freq = freq
        self._module = module
        self._bandwidth = bandwidth
        self._squelch = squelch
        self._volume = volume
        self._opener = opener
        self._control: Any = None
        self.location = f"{control_port or 'no UART'} / {data_port or 'no TNC'}"

    def connect(self, notify: Callable[[str], None]) -> None:
        if not self._control_name or not self._data_name:
            raise fw.RadioError(
                "SA818 mode needs --port for the module's UART and --data-port for the KISS TNC "
                "that makes the packets"
            )
        notify(f"Setting up the SA818-{self._module.upper()} on {self._control_name}...")
        self._control = self._opener(self._control_name, SA818_CONTROL_BAUD, AT_TIMEOUT_S)
        try:
            self._setup_module()
        except Exception:
            self._close_port(self._control)
            self._control = None
            raise
        self._close_port(self._control)
        self._control = None

        notify(f"Opening the TNC on {self._data_name}...")
        self._serial = self._opener(self._data_name, self._data_baud, 0.2)
        self.packetizer = Packetizer(self._callsign, self._id_interval_s, lambda b: self._serial.write(b))
        self._start_reader(self._serial)
        self.summary = (
            f"SA818-{self._module.upper()} at {self._freq:.4f} MHz, {self._bandwidth:g} kHz, "
            f"squelch {self._squelch}, station {self._callsign.upper()}"
        )

    def _setup_module(self) -> None:
        self._at("AT+DMOCONNECT")
        gbw = 1 if self._bandwidth == 25.0 else 0
        freq = f"{self._freq:.4f}"
        self._at(f"AT+DMOSETGROUP={gbw},{freq},{freq},0000,{self._squelch},0000")
        self._at(f"AT+DMOSETVOLUME={self._volume}")
        self._at("AT+DMOSETFILTER=1,1,1")  # pre-emphasis, high-pass and low-pass filters on

    def _at(self, command: str) -> None:
        self._control.reset_input_buffer()
        self._control.write((command + "\r\n").encode("ascii"))
        reply = self._read_reply()
        if not any(line.endswith(":0") for line in reply):
            got = "; ".join(reply) if reply else "nothing"
            raise fw.RadioError(f"the SA818 didn't accept {command.split('=')[0]} (it replied: {got})")

    def _read_reply(self) -> list[str]:
        deadline = time.monotonic() + AT_TIMEOUT_S
        lines: list[str] = []
        buf = b""
        while time.monotonic() < deadline:
            chunk = self._control.read(64)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode("ascii", "replace").strip()
                if text:
                    lines.append(text)
                    if text.startswith("+"):
                        return lines
        return lines


class HamLoopback(fw.LoopbackTransport):
    """
    A simulated packet radio for --test. Each packet goes through the real KISS and AX.25
    framing on its way across, so the framing is tested as well as the voice.
    """

    kind = "TEST"

    def __init__(
        self,
        on_rx: Callable[..., None],
        callsign: str,
        id_interval_s: float,
        freq: float,
        latency_s: float,
        jitter_s: float,
        loss: float,
    ) -> None:
        super().__init__(on_rx, latency_s=latency_s, jitter_s=jitter_s, loss=loss)
        self.packetizer = Packetizer(callsign, id_interval_s, self._air_bytes)
        self.summary = f"{freq:.3f} MHz ({band_for(freq)}) simulated packet link, station {callsign.upper()}"
        self.location = "simulated air"

    def _air_bytes(self, kiss_bytes: bytes) -> None:
        for frame in KissDecoder().feed(kiss_bytes):
            info = ax25_info(frame)
            if info and info[:1] == bytes((MAGIC,)):
                fw.LoopbackTransport.send(self, info)

    def connect(self, notify: Callable[[str], None] | None = None) -> None:
        if notify is not None:
            notify("Simulated packet link ready.")
        fw.LoopbackTransport.connect(self)

    def send(self, data: bytes, destination_id: str = "^all") -> None:
        if self.packetizer is None:
            raise fw.RadioError("the ham link isn't connected")
        self.packetizer.send_packet(data)


# --------------------------------------------------------------------------- #
# Application
# --------------------------------------------------------------------------- #
class HamApp(fw.WalkieApp):
    """The regular Walkie-Talkie app, with a ham transport in place of the Meshtastic radio."""

    def __init__(
        self,
        args: argparse.Namespace,
        codec: fw.VoiceCodec,
        stats: fw.Stats,
        make_transport: Callable[[Callable[..., None]], Any],
    ) -> None:
        super().__init__(args, codec, stats)
        self.transport = make_transport(self.handle_rx)

    def open_radio(self, notify: Callable[[str], None]) -> None:
        notify("Starting the simulated packet link..." if self.args.test else "Starting the ham link...")
        self.transport.connect(notify)
        notify(self.transport.summary)


def run_live(app: HamApp) -> None:
    fd = sys.stdin.fileno()
    console = Console()
    with fw.TerminalGuard(fd, on_sigterm=app.stop.set):
        with Live(
            get_renderable=app.render,
            console=console,
            screen=True,
            refresh_per_second=fw.UI_HZ,
            redirect_stdout=False,
            redirect_stderr=False,
        ):
            while not app.stop.is_set():
                ready, _, _ = select.select([fd], [], [], 0.05)
                if not ready:
                    continue
                data = os.read(fd, 256)
                if not data:
                    break
                for byte in data:
                    if byte == 0x20:
                        app.ptt.feed_terminal_space(time.monotonic())
                    elif byte in (0x71, 0x51):  # q or Q
                        app.stop.set()


# --------------------------------------------------------------------------- #
# Diagnostics
# --------------------------------------------------------------------------- #
def _selftest() -> None:
    payload = bytes([MAGIC, 0x01, 0x00, 0x07, KISS_FEND, KISS_FESC, 0x41])
    frame = ax25_ui_frame(DEST_CALL, ("N0CALL", 1), payload)
    frames = KissDecoder().feed(kiss_encode(frame))
    assert frames == [frame], "KISS round trip failed"
    assert ax25_info(frames[0]) == payload, "AX.25 round trip failed"
    assert ax25_info(b"\x00" * 3) is None, "short frame accepted"


def run_doctor(args: argparse.Namespace) -> int:
    def line(ok: bool | None, text: str) -> None:
        mark = {True: "ok", False: "missing", None: "note"}[ok]
        print(f"  {mark:<8} {text}")

    print(f"\nThis machine: {platform.system()} {platform.machine()}, Python {platform.python_version()}\n")

    print("Packet framing")
    try:
        _selftest()
        line(True, "KISS and AX.25 framing round trip")
    except AssertionError as exc:
        line(False, str(exc))
    line(True, "voice codec, CRC-16 framing and jitter buffer come from flipper_walkie.py")

    print("\nDependencies")
    line(not fw.MISSING_DEPS, "numpy, pycodec2 and sounddevice" if not fw.MISSING_DEPS
         else "not installed: " + ", ".join(fw.MISSING_DEPS))
    line(fw.HAVE_RICH, "rich (the dashboard)" if fw.HAVE_RICH else "rich is missing: pip install rich")
    try:
        import serial  # noqa: F401

        line(True, "pyserial (the TNC and the SA818)")
    except ImportError:
        line(False, "pyserial is missing: pip install pyserial")

    print("\nSerial ports")
    ports = sorted(set(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/serial/by-id/*")))
    line(bool(ports), ", ".join(ports) if ports else "none yet; plug in the TNC or the SA818, or pass --port")

    print("\nStation")
    if args.callsign:
        try:
            call, ssid = parse_callsign(args.callsign)
            line(True, f"callsign {call}" + (f"-{ssid}" if ssid else ""))
        except ValueError as exc:
            line(False, str(exc))
    else:
        line(False, "no callsign yet: add --callsign N0CALL")
    try:
        freq = args.freq if args.freq is not None else DEFAULT_FREQ_MHZ
        line(True, f"frequency {freq:.3f} MHz is in the {band_for(freq)} band")
    except ValueError as exc:
        line(False, str(exc))
    line(True, f"station ID every {args.id_interval:g} seconds at most (limit is 600)")

    print("\nPermissions")
    try:
        import grp

        mine = {grp.getgrgid(g).gr_name for g in os.getgroups()}
        line("dialout" in mine, "dialout group (serial ports)")
    except Exception:
        line(None, "couldn't check groups")

    print("\nTerminal")
    cols, rows = shutil.get_terminal_size((80, 24))
    line(True, f"{cols} by {rows} characters")
    print()
    return 0


# --------------------------------------------------------------------------- #
# Command line
# --------------------------------------------------------------------------- #
def build_parser() -> argparse.ArgumentParser:
    parser = fw.build_parser()
    parser.set_defaults(port=None)  # the saved Meshtastic port doesn't apply to a TNC
    ham = parser.add_argument_group("amateur radio (2 m and 70 cm)")
    ham.add_argument("--mode", choices=("kiss", "sa818"), default="kiss",
                     help="kiss: a KISS packet TNC; sa818: an SA818 module set up over its UART (default kiss)")
    ham.add_argument("--callsign", default=None,
                     help="your callsign, for example N0CALL or N0CALL-1 (required for live use)")
    ham.add_argument("--freq", type=float, default=None,
                     help=f"frequency in MHz: 144.0 to 148.0 or 420.0 to 450.0 (default {DEFAULT_FREQ_MHZ:.3f})")
    ham.add_argument("--module", choices=("v", "u"), default=None,
                     help="SA818 module: v for 2 m (134 to 174 MHz), u for 70 cm (400 to 480 MHz); "
                          "worked out from --freq if left out")
    ham.add_argument("--data-port", default=None,
                     help="serial port of the KISS TNC that carries the packets (SA818 mode)")
    ham.add_argument("--baud", type=int, default=9600, help="baud rate of the TNC (default 9600)")
    ham.add_argument("--bandwidth", type=float, default=12.5, choices=SA818_BANDWIDTHS,
                     help="SA818 channel width in kHz (default 12.5)")
    ham.add_argument("--squelch", type=int, default=4, help="SA818 squelch from 0 to 8 (default 4)")
    ham.add_argument("--volume", type=int, default=4, help="SA818 volume from 1 to 8 (default 4)")
    ham.add_argument("--id-interval", type=float, default=DEFAULT_ID_INTERVAL_S,
                     help="seconds between station IDs, at most 600 (default 600, the Part 97 limit)")
    return parser


def main(argv: list[str] | None = None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    args = build_parser().parse_args(raw)

    if args.doctor:
        return run_doctor(args)
    if fw.MISSING_DEPS:
        print(fw.dependency_help(), file=sys.stderr)
        return 1
    if not fw.HAVE_RICH or not HAVE_LIVE:
        print("The dashboard needs the rich library: pip install rich", file=sys.stderr)
        return 1

    if args.test and not args.callsign:
        args.callsign = "N0CALL"
    if args.freq is None:
        args.freq = DEFAULT_FREQ_MHZ
    try:
        if not args.callsign:
            raise ValueError("ham use needs your callsign, for example: --callsign N0CALL")
        parse_callsign(args.callsign)
        band_for(args.freq)
        if args.mode == "sa818":
            args.module = args.module or module_for(args.freq)
            check_module_covers(args.freq, args.module)
        if not 0 <= args.squelch <= 8:
            raise ValueError("--squelch must be between 0 and 8")
        if not 1 <= args.volume <= 8:
            raise ValueError("--volume must be between 1 and 8")
        if not 1.0 <= args.id_interval <= ID_INTERVAL_MAX_S:
            raise ValueError("--id-interval must be between 1 and 600 seconds")
    except ValueError as exc:
        print(str(exc), file=sys.stderr)
        return 2
    if not args.test and not (sys.stdin.isatty() and sys.stdout.isatty()):
        print("The ham link needs to run in a real terminal window.", file=sys.stderr)
        return 2

    fw._selfcheck()
    _selftest()
    stats = fw.Stats()
    logging.basicConfig(level=logging.WARNING, handlers=[fw.UiLogHandler(stats)], force=True)
    try:
        codec = fw.VoiceCodec(args.bitrate)
    except fw.CodecError as exc:
        print(f"Codec2 trouble: {exc}", file=sys.stderr)
        return 1

    if args.test:
        def make_transport(on_rx: Callable[..., None]) -> Any:
            return HamLoopback(
                on_rx, args.callsign, args.id_interval, args.freq,
                latency_s=args.sim_latency_ms / 1000.0,
                jitter_s=args.sim_jitter_ms / 1000.0,
                loss=args.sim_loss,
            )
    elif args.mode == "sa818":
        def make_transport(on_rx: Callable[..., None]) -> Any:
            return Sa818Transport(
                on_rx, args.callsign, args.id_interval, args.port, args.data_port, args.baud,
                args.freq, args.module, args.bandwidth, args.squelch, args.volume,
            )
    else:
        def make_transport(on_rx: Callable[..., None]) -> Any:
            return KissTransport(on_rx, args.callsign, args.id_interval, args.port, args.baud, args.freq)

    app = HamApp(args, codec, stats, make_transport)

    def say(msg: str) -> None:
        print(msg, flush=True)

    code = 0
    try:
        try:
            app.open_radio(say)
        except fw.RadioError as exc:
            print(f"\nCouldn't start the ham link: {exc}\n\nYou can still try everything with --test.", file=sys.stderr)
            return 1
        try:
            app.open_audio()
        except RuntimeError as exc:
            print(f"\n{exc}", file=sys.stderr)
            return 1
        app.ptt.start()
        app.start_button()
        app.start_threads()
        signal.signal(signal.SIGINT, signal.default_int_handler)
        run_live(app)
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
