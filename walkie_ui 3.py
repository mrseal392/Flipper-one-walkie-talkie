#!/usr/bin/env python3
"""
Flipper Walkie, the complete app: voice, contacts and text chat on one screen.

Start it:
    python walkie_ui.py --test                    try it with a simulated radio
    python walkie_ui.py --port /dev/ttyACM0       use a real Meshtastic node

Other things it can do:
    python walkie_ui.py --headless                no screen, hardware button only
    python walkie_ui.py --bundle                  pack everything into flipper-walkie.pyz
    python walkie_ui.py --install-menu            add Walkie-Talkie to the desktop menu

Keys:
    hold SPACE, or the hardware button   talk to the selected contact
    W / S or UP / DOWN                   choose a contact
    T or ENTER                           type a text message (ENTER sends, ESC stops typing)
    A                                    add a contact: type "a1b2c3d4 Pete", then ENTER
    D, pressed twice                     delete the selected contact
    Q                                    quit

Needs flipper_walkie.py and contacts.py in the same folder.
"""
from __future__ import annotations

import logging
import os
import select
import shlex
import shutil
import signal
import sys
import tempfile
import time
import zipapp
from pathlib import Path
from typing import Any

import flipper_walkie as fw
from contacts import GROUP_ID, GROUP_NAME

try:
    from rich.console import Console, Group
    from rich.layout import Layout
    from rich.live import Live
    from rich.panel import Panel
    from rich.table import Table
    from rich.text import Text

    HAVE_RICH = True
except ImportError:
    HAVE_RICH = False

HERE = Path(__file__).resolve().parent
APP_NAME = "Walkie-Talkie"
BUNDLE_FILES = ("flipper_walkie.py", "contacts.py", "walkie_ui.py")
BUNDLE_NAME = "flipper-walkie.pyz"
HUD_ROWS = 9
CONTACTS_WIDTH = 30
ONLINE_WINDOW_S = 120.0
NOTICE_SHOW_S = 6.0
MAX_TEXT = 200
MAX_CONTACT_ENTRY = 60


class UiApp(fw.WalkieApp):
    """The walkie app with a screen: contacts, text chat and a live status panel."""

    def __init__(self, args: Any, codec: fw.VoiceCodec, stats: fw.Stats) -> None:
        super().__init__(args, codec, stats)
        self.mode = "nav"  # nav, type (writing a text) or add (writing a contact)
        self.buf = ""
        self.selected = GROUP_ID
        self.notice = ""
        self.notice_at = 0.0
        self.delete_armed: str | None = None
        self.rx_peer: tuple[str, float, bool] | None = None
        if isinstance(self.transport, fw.LoopbackTransport):
            self.transport.on_text = self.handle_text

    # -- names and selection -----------------------------------------------------------
    def name_of(self, node_id: str) -> str:
        if node_id == GROUP_ID:
            return GROUP_NAME
        return self.contacts.resolve_name(node_id) if self.contacts is not None else node_id

    def contact_ids(self) -> list[str]:
        if self.contacts is None:
            return [GROUP_ID]
        return [c.node_id for c in self.contacts.list_contacts()]

    def select(self, node_id: str) -> None:
        self.selected = node_id
        self.tx_target = node_id  # the next push to talk goes here
        self.delete_armed = None
        if self.contacts is not None:
            self.contacts.clear_unread(node_id)

    def move_selection(self, step: int) -> None:
        if self.mode != "nav":
            return
        ids = self.contact_ids()
        index = ids.index(self.selected) if self.selected in ids else 0
        self.select(ids[(index + step) % len(ids)])

    def keep_selected_read(self) -> None:
        if self.contacts is not None:
            self.contacts.clear_unread(self.selected)

    def tell(self, text: str) -> None:
        self.notice = text
        self.notice_at = time.monotonic()

    # -- radio events (these run on radio threads) ----------------------------------------
    def handle_seen(self, node_id: str, rssi: float | None, snr: float | None, to_group: bool = False) -> None:
        super().handle_seen(node_id, rssi, snr, to_group)
        self.rx_peer = (node_id, time.monotonic(), to_group)

    def handle_text(self, sender: str, text: str, rssi: float | None, snr: float | None, to_group: bool) -> None:
        super().handle_text(sender, text, rssi, snr, to_group)
        self.rx_peer = (sender, time.monotonic(), to_group)

    # -- keys ----------------------------------------------------------------------------------
    def on_key(self, byte: int) -> None:
        if self.mode == "type":
            self._typing_key(byte)
        elif self.mode == "add":
            self._adding_key(byte)
        else:
            self._nav_key(byte)

    def on_escape(self) -> None:
        if self.mode != "nav":
            self.mode = "nav"
            self.buf = ""
            self.tell("")

    def _nav_key(self, byte: int) -> None:
        ch = chr(byte) if 32 <= byte < 127 else ""
        if byte == 0x20:
            self.ptt.feed_terminal_space(time.monotonic())
        elif ch in ("q", "Q"):
            self.stop.set()
        elif ch in ("w", "W"):
            self.move_selection(-1)
        elif ch in ("s", "S"):
            self.move_selection(1)
        elif ch in ("t", "T") or byte in (10, 13):
            self.mode = "type"
            self.buf = ""
            self.tell("Type your message. Enter sends, Esc stops.")
        elif ch in ("a", "A"):
            self.mode = "add"
            self.buf = ""
            self.tell("Type a node ID, a space, then a name. Enter saves, Esc cancels.")
        elif ch in ("d", "D"):
            self._delete_key()

    def _typing_key(self, byte: int) -> None:
        if byte in (10, 13):
            text = self.buf.strip()
            self.buf = ""
            if text:
                self.send_text(text)
        elif byte in (8, 127):
            self.buf = self.buf[:-1]
        elif 32 <= byte < 127 and len(self.buf) < MAX_TEXT:
            self.buf += chr(byte)

    def _adding_key(self, byte: int) -> None:
        if byte in (10, 13):
            self._save_contact()
        elif byte in (8, 127):
            self.buf = self.buf[:-1]
        elif 32 <= byte < 127 and len(self.buf) < MAX_CONTACT_ENTRY:
            self.buf += chr(byte)

    def _save_contact(self) -> None:
        parts = self.buf.strip().split(None, 1)
        self.buf = ""
        self.mode = "nav"
        if not parts:
            return
        if self.contacts is None:
            self.tell("Contacts aren't available on this machine.")
            return
        try:
            contact = self.contacts.add_or_update_contact(parts[0], parts[1] if len(parts) > 1 else "")
        except ValueError as exc:
            self.tell(str(exc))
            return
        self.select(contact.node_id)
        self.tell(f"Saved {contact.name}.")

    def _delete_key(self) -> None:
        if self.selected == GROUP_ID:
            self.tell("The group channel can't be deleted.")
            return
        if self.delete_armed != self.selected:
            self.delete_armed = self.selected
            self.tell(f"Press D again to delete {self.name_of(self.selected)}.")
            return
        name = self.name_of(self.selected)
        if self.contacts is not None:
            self.contacts.remove_contact(self.selected)
        self.select(GROUP_ID)
        self.tell(f"Deleted {name}.")

    def send_text(self, text: str) -> None:
        dest = self.selected
        try:
            self.transport.send_text(text, dest)
        except Exception as exc:
            self.stats.set_error(f"Couldn't send that text: {exc}")
            return
        if self.messages is not None:
            try:
                self.messages.add_message(dest, "", "You", text, outgoing=True)
            except ValueError:
                pass

    # -- screen ----------------------------------------------------------------------------------
    def render_ui(self) -> Layout:
        height = shutil.get_terminal_size((100, 30)).lines
        layout = Layout()
        layout.split_column(
            Layout(name="top", ratio=1),
            Layout(name="hud", size=HUD_ROWS),
        )
        layout["top"].split_row(
            Layout(name="contacts", size=CONTACTS_WIDTH),
            Layout(name="chat", ratio=1),
        )
        layout["contacts"].update(self._contacts_panel())
        layout["chat"].update(self._chat_panel(max(3, height - HUD_ROWS - 4)))
        layout["hud"].update(self._hud_panel())
        return layout

    def _contacts_panel(self) -> Panel:
        now = time.time()
        rows = self.contacts.list_contacts() if self.contacts is not None else []
        grid = Table.grid(padding=(0, 1))
        grid.add_column(width=1)
        grid.add_column(ratio=1, no_wrap=True, overflow="ellipsis")
        grid.add_column(justify="right", no_wrap=True)
        for c in rows:
            active = c.node_id == self.selected
            if c.is_group:
                dot = Text("#", style="bold cyan")
            elif c.last_seen is not None and now - c.last_seen < ONLINE_WINDOW_S:
                dot = Text("●", style="green")
            else:
                dot = Text("○", style="grey50")
            name = Text(c.name, style="bold reverse" if active else ("bold" if c.unread else ""))
            if not c.is_group and c.last_rssi is not None:
                name.append(f"  {c.last_rssi:.0f}", style="grey50")
            count = Text(f"{c.unread}", style="bold yellow") if c.unread else Text("")
            grid.add_row(dot, name, count)
        grid.add_row(Text(""), Text("A  add a contact", style="grey62"), Text(""))
        return Panel(grid, title="Contacts", border_style="blue")

    def _chat_panel(self, rows: int) -> Panel:
        lines: list[Text] = []
        if self.messages is not None:
            for m in self.messages.get_messages(self.selected, limit=rows):
                stamp = time.strftime("%H:%M", time.localtime(m.timestamp))
                who = "You" if m.outgoing else (m.sender_name or m.sender_id or "?")
                line = Text(no_wrap=True, overflow="ellipsis")
                line.append(f"{stamp} ", style="grey62")
                line.append(f"{who}: ", style="bold cyan" if m.outgoing else "bold green")
                line.append(m.text)
                lines.append(line)
        if not lines and self.mode == "nav":
            lines.append(Text("No messages yet. Press T to say something.", style="grey50"))

        prompt = None
        if self.mode == "type":
            prompt = Text(f"> {self.buf}_", style="bold")
        elif self.mode == "add":
            prompt = Text(f"new contact: {self.buf}_", style="bold yellow")
        room = rows - (1 if prompt is not None else 0)
        if len(lines) > room:
            lines = lines[len(lines) - max(room, 0):]
        if prompt is not None:
            lines.append(prompt)
        return Panel(Group(*lines), title=self.name_of(self.selected), border_style="magenta")

    def _hud_panel(self) -> Panel:
        now = time.monotonic()
        snap = self.stats.snapshot()
        if self.tx_active:
            border = "red"
            badge = Text(" TRANSMITTING ", style="bold white on red")
            detail = Text(f"to {self.name_of(self._tx_dest)}", style="bold")
        elif self._rx_active(now):
            border = "green"
            badge = Text(" RECEIVING ", style="bold black on green")
            peer_id, _, to_group = self.rx_peer or ("", 0.0, False)
            who = self.name_of(peer_id) if peer_id else "someone"
            detail = Text(f"from {who}, {'group' if to_group else 'direct'}", style="bold")
        else:
            border = "blue"
            badge = Text(" STANDING BY ", style="dim blue")
            detail = Text(f"ready for {self.name_of(self.selected)}", style="grey62")

        mic = fw.level_bar(self.level_db)
        mic.append(f"  {self.level_db:5.0f} dB   ", style="grey62")
        mic.append("hearing you" if self.gate_open else "quiet", style="bold green" if self.gate_open else "grey50")

        counts = Text()
        for label, value in (
            ("sent", snap["tx_packets"]),
            ("received", snap["rx_packets"]),
            ("dropped", snap["dropped"]),
            ("bad checksums", snap["crc_errors"]),
        ):
            if counts.plain:
                counts.append("    ")
            counts.append(f"{value} ", style="bold")
            counts.append(label, style="grey62")

        if snap["rssi"] is not None:
            signal_line = Text(f"signal {snap['rssi']:.0f} dBm", style="bold")
            if snap["snr"] is not None:
                signal_line.append(f", {snap['snr']:.1f} dB", style="grey62")
        else:
            signal_line = Text("waiting to hear another radio", style="grey50")

        alert = Text()
        if snap["error"] and now - snap["error_at"] < fw.ERROR_SHOW_S:
            alert = Text(snap["error"], style="bold red")
        elif self.notice and now - self.notice_at < NOTICE_SHOW_S:
            alert = Text(self.notice, style="grey62")

        talk = "hold the button or SPACE" if self.ptt.button_name else "hold SPACE"
        keys = Text(f"{talk} to talk   W/S pick   T type   A add   D delete   Q quit", style="grey50")

        body = Group(
            Text.assemble(badge, "  ", detail),
            mic,
            counts,
            signal_line,
            alert,
            keys,
        )
        return Panel(body, title=APP_NAME, border_style=border, padding=(0, 1))


def process_keys(app: UiApp, data: bytes) -> None:
    """Feed raw terminal bytes to the app, recognising arrow keys and a lone Esc."""
    i = 0
    while i < len(data):
        byte = data[i]
        if byte == 0x1B:
            if i + 2 < len(data) and data[i + 1] == 0x5B:  # ESC [ x  is an arrow key
                code = data[i + 2]
                if code == 0x41:
                    app.move_selection(-1)
                elif code == 0x42:
                    app.move_selection(1)
                i += 3
                continue
            app.on_escape()
            i += 1
            continue
        app.on_key(byte)
        i += 1


def run_ui(app: UiApp) -> None:
    fd = sys.stdin.fileno()
    console = Console()
    with fw.TerminalGuard(fd, on_sigterm=app.stop.set):
        with Live(
            get_renderable=app.render_ui,
            console=console,
            screen=True,
            refresh_per_second=fw.UI_HZ,
            redirect_stdout=False,
            redirect_stderr=False,
        ):
            while not app.stop.is_set():
                ready, _, _ = select.select([fd], [], [], 0.05)
                if ready:
                    data = os.read(fd, 256)
                    if not data:
                        break
                    process_keys(app, data)
                app.keep_selected_read()


# --------------------------------------------------------------------------- #
# Bundling and the desktop menu
# --------------------------------------------------------------------------- #
def bundle() -> int:
    """Pack the three files into one runnable flipper-walkie.pyz."""
    missing = [name for name in BUNDLE_FILES if not (HERE / name).exists()]
    if missing:
        print(f"Can't bundle yet, these files are missing: {', '.join(missing)}", file=sys.stderr)
        return 1
    target = HERE / BUNDLE_NAME
    with tempfile.TemporaryDirectory() as tmp:
        staging = Path(tmp)
        for name in BUNDLE_FILES:
            shutil.copy2(HERE / name, staging / name)
        (staging / "__main__.py").write_text(
            '"""Entry point for the Flipper Walkie bundle."""\n'
            "import walkie_ui\n\n"
            "raise SystemExit(walkie_ui.main())\n",
            encoding="utf-8",
        )
        zipapp.create_archive(staging, target=target, interpreter="/usr/bin/env python3", compressed=True)
    target.chmod(0o755)
    print(f"Bundled everything into {target}")
    print(f"Run it with: python3 {BUNDLE_NAME} --test")
    return 0


def install_menu(raw: list[str]) -> int:
    """Add a Walkie-Talkie entry to the desktop menu, carrying over the radio flags given."""
    if not sys.platform.startswith("linux"):
        print("Menu entries are for Linux desktops.", file=sys.stderr)
        return 1
    if sys.argv[0].endswith(".pyz"):
        script = Path(sys.argv[0]).resolve()
    else:
        script = HERE / "walkie_ui.py"
    extra = [a for a in raw if a != "--install-menu"]
    exec_line = shlex.join([sys.executable, str(script), *extra])
    entry = (
        "[Desktop Entry]\n"
        "Type=Application\n"
        f"Name={APP_NAME}\n"
        "Comment=Push to talk over Meshtastic LoRa\n"
        f"Exec={exec_line}\n"
        "Terminal=true\n"
        "Categories=Network;Utility;\n"
        "Keywords=walkie;talkie;lora;meshtastic;radio;\n"
    )
    target = Path.home() / ".local" / "share" / "applications" / "flipper-walkie.desktop"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(entry, encoding="utf-8")
    print(f"Added {APP_NAME} to the menu: {target}")
    print("If it doesn't show up right away, run: update-desktop-database ~/.local/share/applications")
    return 0


# --------------------------------------------------------------------------- #
# Entry point
# --------------------------------------------------------------------------- #
def main(argv: list[str] | None = None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    parser = fw.build_parser()
    parser.add_argument("--bundle", action="store_true",
                        help="pack the whole app into flipper-walkie.pyz")
    parser.add_argument("--install-menu", action="store_true",
                        help="add Walkie-Talkie to the desktop menu")
    args = parser.parse_args(raw)

    if args.bundle:
        return bundle()
    if args.install_menu:
        return install_menu(raw)
    if args.headless or args.doctor or args.install_service or args.list_devices or args.calibrate or args.save_config:
        return fw.main(raw)

    if fw.MISSING_DEPS:
        print(fw.dependency_help(), file=sys.stderr)
        return 1
    if not HAVE_RICH:
        print("The screen needs the rich library: pip install rich\n"
              "Or run with --headless for the hardware button only.", file=sys.stderr)
        return 1
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        print("Walkie-Talkie needs to run in a real terminal window.", file=sys.stderr)
        return 2
    if args.threshold < 0:
        print("--threshold can't be negative.", file=sys.stderr)
        return 2
    if not 0.0 <= args.sim_loss <= 1.0:
        print("--sim-loss has to be between 0 and 1.", file=sys.stderr)
        return 2

    fw._selfcheck()
    stats = fw.Stats()
    logging.basicConfig(level=logging.WARNING, handlers=[fw.UiLogHandler(stats)], force=True)
    try:
        codec = fw.VoiceCodec(args.bitrate)
    except fw.CodecError as exc:
        print(f"Codec2 trouble: {exc}", file=sys.stderr)
        return 1

    app = UiApp(args, codec, stats)

    def say(msg: str) -> None:
        print(msg, flush=True)

    code = 0
    try:
        try:
            app.open_radio(say)
        except fw.RadioError as exc:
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
        signal.signal(signal.SIGINT, signal.default_int_handler)
        run_ui(app)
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
