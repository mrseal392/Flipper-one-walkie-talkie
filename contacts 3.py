#!/usr/bin/env python3
"""
Contacts and text message history for Flipper Walkie.

Two small JSON files live in ~/.config/flipper-walkie/:
    contacts.json   the people and nodes you've heard from or saved, with signal readings and unread counts
    messages.json   LoRa text conversations, keeping the last 200 messages per thread

Both stores are safe to use from radio receive threads and the UI at the same time.
Standard library only.

Run the self-test:
    python contacts.py
"""
from __future__ import annotations

import json
import os
import re
import tempfile
import threading
import time
import uuid
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Any

GROUP_ID = "^all"
GROUP_NAME = "Group Channel (Broadcast)"
MAX_MESSAGES_PER_THREAD = 200
MAX_NAME_LENGTH = 40
CONFIG_DIR = Path.home() / ".config" / "flipper-walkie"
CONTACTS_FILE = "contacts.json"
MESSAGES_FILE = "messages.json"
FORMAT_VERSION = 1

_HEX8 = re.compile(r"[0-9a-fA-F]{8}")


def normalize_node_id(raw: str) -> str:
    """
    Return "^all", or "!" followed by 8 lowercase hex digits.
    Both "a1b2c3d4" and "!A1B2C3D4" are accepted. Anything else raises ValueError.
    """
    text = raw.strip()
    if text.lower() == GROUP_ID:
        return GROUP_ID
    if text.startswith("!"):
        text = text[1:]
    if not _HEX8.fullmatch(text):
        raise ValueError(f"not a Meshtastic node ID: {raw!r} (expected 8 hex digits, like a1b2c3d4)")
    return "!" + text.lower()


def _clean_name(raw: str | None) -> str:
    return " ".join((raw or "").split())[:MAX_NAME_LENGTH]


def _opt_float(value: Any) -> float | None:
    return None if value is None else float(value)


def _atomic_write_json(path: Path, data: Any) -> None:
    """Write to a temporary file, flush it to disk, then swap it into place."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=2)
        fh.write("\n")
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def _load_json(path: Path) -> Any | None:
    """Return the parsed file, or None if it's missing. A corrupt file is moved aside, never deleted."""
    if not path.exists():
        return None
    try:
        with open(path, encoding="utf-8") as fh:
            return json.load(fh)
    except (OSError, ValueError):
        aside = path.with_name(f"{path.name}.bad-{int(time.time())}")
        try:
            os.replace(path, aside)
        except OSError:
            pass
        return None


# --------------------------------------------------------------------------- #
# Contacts
# --------------------------------------------------------------------------- #
@dataclass
class Contact:
    node_id: str
    name: str
    last_seen: float | None = None
    last_rssi: float | None = None
    last_snr: float | None = None
    unread: int = 0
    pinned: bool = False

    @property
    def is_group(self) -> bool:
        return self.node_id == GROUP_ID


def _contact_from_dict(row: dict[str, Any]) -> Contact:
    node_id = normalize_node_id(str(row["node_id"]))
    return Contact(
        node_id=node_id,
        name=_clean_name(str(row.get("name") or node_id)) or node_id,
        last_seen=_opt_float(row.get("last_seen")),
        last_rssi=_opt_float(row.get("last_rssi")),
        last_snr=_opt_float(row.get("last_snr")),
        unread=max(0, int(row.get("unread") or 0)),
        pinned=bool(row.get("pinned", False)),
    )


class ContactStore:
    """Thread-safe, persistent contact book. Every change is saved straight away."""

    def __init__(self, directory: Path | None = None) -> None:
        self._dir = Path(directory) if directory is not None else CONFIG_DIR
        self._path = self._dir / CONTACTS_FILE
        self._lock = threading.Lock()
        self._contacts: dict[str, Contact] = {}

        data = _load_json(self._path)
        if isinstance(data, dict):
            for row in data.get("contacts", []):
                try:
                    contact = _contact_from_dict(row)
                except (KeyError, TypeError, ValueError):
                    continue
                self._contacts[contact.node_id] = contact
        self._ensure_group_locked()

    # -- internals (lock held) ---------------------------------------------------
    def _ensure_group_locked(self) -> None:
        group = self._contacts.get(GROUP_ID)
        if group is None:
            self._contacts[GROUP_ID] = Contact(GROUP_ID, GROUP_NAME, pinned=True)
        else:
            group.name = GROUP_NAME
            group.pinned = True

    def _save_locked(self) -> None:
        payload = {
            "version": FORMAT_VERSION,
            "contacts": [asdict(c) for c in self._contacts.values()],
        }
        _atomic_write_json(self._path, payload)

    def _get_or_create_locked(self, node_id: str, name: str = "") -> Contact:
        contact = self._contacts.get(node_id)
        if contact is None:
            contact = Contact(node_id, name or node_id)
            self._contacts[node_id] = contact
        return contact

    # -- public API ----------------------------------------------------------------
    def list_contacts(self) -> list[Contact]:
        """The group channel first, then saved contacts, most recently active first, then by name."""
        with self._lock:
            copies = [replace(c) for c in self._contacts.values()]
        group = [c for c in copies if c.is_group]
        others = [c for c in copies if not c.is_group]
        others.sort(key=lambda c: c.name.lower())
        others.sort(key=lambda c: c.last_seen or 0.0, reverse=True)
        return group + others

    def add_or_update_contact(self, node_id: str, name: str) -> Contact:
        """Add a contact, or rename an existing one. The group channel can't be renamed."""
        nid = normalize_node_id(node_id)
        clean = _clean_name(name)
        with self._lock:
            if nid == GROUP_ID:
                return replace(self._contacts[GROUP_ID])
            contact = self._get_or_create_locked(nid, clean)
            if clean:
                contact.name = clean
            self._save_locked()
            return replace(contact)

    def remove_contact(self, node_id: str) -> bool:
        """Delete a contact. Returns False for the group channel, bad IDs, or unknown contacts."""
        try:
            nid = normalize_node_id(node_id)
        except ValueError:
            return False
        if nid == GROUP_ID:
            return False
        with self._lock:
            if self._contacts.pop(nid, None) is None:
                return False
            self._save_locked()
            return True

    def resolve_name(self, node_id: str) -> str:
        """The saved nickname, or the node ID itself if nothing is saved."""
        try:
            nid = normalize_node_id(node_id)
        except ValueError:
            return node_id
        with self._lock:
            contact = self._contacts.get(nid)
            return contact.name if contact is not None else nid

    def record_node_seen(
        self,
        node_id: str,
        long_name: str | None,
        rssi: float | None,
        snr: float | None,
        auto_add: bool = True,
    ) -> None:
        """
        Note that a node was just heard. Updates last_seen and signal readings.
        Unknown nodes are added unless auto_add is False. A contact still named by its ID
        takes the radio's own name when one arrives.
        """
        try:
            nid = normalize_node_id(node_id)
        except ValueError:
            return
        if nid == GROUP_ID:
            return
        name = _clean_name(long_name)
        now = time.time()
        with self._lock:
            contact = self._contacts.get(nid)
            if contact is None:
                if not auto_add:
                    return
                contact = self._get_or_create_locked(nid, name)
            elif name and contact.name == contact.node_id:
                contact.name = name
            contact.last_seen = now
            if rssi is not None:
                contact.last_rssi = float(rssi)
            if snr is not None:
                contact.last_snr = float(snr)
            self._save_locked()

    def bump_unread(self, node_id: str) -> None:
        """Count one more unread message for this contact or the group channel."""
        nid = normalize_node_id(node_id)
        with self._lock:
            contact = self._get_or_create_locked(nid)
            contact.unread += 1
            self._save_locked()

    def clear_unread(self, node_id: str) -> None:
        try:
            nid = normalize_node_id(node_id)
        except ValueError:
            return
        with self._lock:
            contact = self._contacts.get(nid)
            if contact is not None and contact.unread:
                contact.unread = 0
                self._save_locked()


# --------------------------------------------------------------------------- #
# Text messages
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class Message:
    id: str
    thread_id: str
    sender_id: str
    sender_name: str
    text: str
    outgoing: bool
    timestamp: float
    rssi: float | None = None
    snr: float | None = None


def _message_from_dict(row: dict[str, Any]) -> Message:
    return Message(
        id=str(row["id"]),
        thread_id=normalize_node_id(str(row["thread_id"])),
        sender_id=str(row.get("sender_id", "")),
        sender_name=str(row.get("sender_name", "")),
        text=str(row["text"]),
        outgoing=bool(row.get("outgoing", False)),
        timestamp=float(row["timestamp"]),
        rssi=_opt_float(row.get("rssi")),
        snr=_opt_float(row.get("snr")),
    )


class MessageStore:
    """
    Thread-safe, persistent text history, one thread per conversation.
    Use "^all" as the thread for group messages, or the other node's ID for direct messages.
    Incoming messages raise that contact's unread count, if a ContactStore is given.
    """

    def __init__(self, directory: Path | None = None, contacts: ContactStore | None = None) -> None:
        self._dir = Path(directory) if directory is not None else CONFIG_DIR
        self._path = self._dir / MESSAGES_FILE
        self._contacts = contacts
        self._lock = threading.Lock()
        self._threads: dict[str, list[Message]] = {}

        data = _load_json(self._path)
        if isinstance(data, dict):
            for thread_id, rows in (data.get("threads") or {}).items():
                messages: list[Message] = []
                for row in rows or []:
                    try:
                        messages.append(_message_from_dict(row))
                    except (KeyError, TypeError, ValueError):
                        continue
                if messages:
                    tid = normalize_node_id(thread_id) if thread_id.lower() != GROUP_ID else GROUP_ID
                    self._threads.setdefault(tid, []).extend(messages)
            for tid in list(self._threads):
                self._threads[tid] = self._threads[tid][-MAX_MESSAGES_PER_THREAD:]

    def _save_locked(self) -> None:
        payload = {
            "version": FORMAT_VERSION,
            "threads": {tid: [asdict(m) for m in msgs] for tid, msgs in self._threads.items()},
        }
        _atomic_write_json(self._path, payload)

    def add_message(
        self,
        thread_id: str,
        sender_id: str,
        sender_name: str,
        text: str,
        outgoing: bool,
        rssi: float | None = None,
        snr: float | None = None,
    ) -> Message:
        tid = normalize_node_id(thread_id)
        body = text.strip()
        if not body:
            raise ValueError("can't store an empty message")
        message = Message(
            id=uuid.uuid4().hex[:12],
            thread_id=tid,
            sender_id=sender_id,
            sender_name=_clean_name(sender_name) or sender_id,
            text=body,
            outgoing=outgoing,
            timestamp=time.time(),
            rssi=None if rssi is None else float(rssi),
            snr=None if snr is None else float(snr),
        )
        with self._lock:
            msgs = self._threads.setdefault(tid, [])
            msgs.append(message)
            if len(msgs) > MAX_MESSAGES_PER_THREAD:
                del msgs[:-MAX_MESSAGES_PER_THREAD]
            self._save_locked()
        if not outgoing and self._contacts is not None:
            self._contacts.bump_unread(tid)
        return message

    def get_messages(self, thread_id: str, limit: int = 50) -> list[Message]:
        """The newest `limit` messages in this thread, oldest first."""
        if limit <= 0:
            return []
        tid = normalize_node_id(thread_id)
        with self._lock:
            return list(self._threads.get(tid, [])[-limit:])

    def mark_read(self, thread_id: str) -> None:
        if self._contacts is not None:
            self._contacts.clear_unread(thread_id)


# --------------------------------------------------------------------------- #
# Self-test
# --------------------------------------------------------------------------- #
def _self_test() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp)

        # contacts: group channel is always there, first, and can't be removed
        contacts = ContactStore(base)
        assert [c.node_id for c in contacts.list_contacts()] == [GROUP_ID]
        assert contacts.list_contacts()[0].name == GROUP_NAME
        assert contacts.remove_contact(GROUP_ID) is False
        assert contacts.remove_contact("^all") is False

        # normalizing IDs
        pete = contacts.add_or_update_contact("a1b2c3d4", "Pete")
        assert pete.node_id == "!a1b2c3d4" and pete.name == "Pete"
        assert contacts.add_or_update_contact("!A1B2C3D4", "Peter").name == "Peter"
        try:
            contacts.add_or_update_contact("hello", "x")
        except ValueError:
            pass
        else:
            raise AssertionError("a bad node ID should be rejected")
        assert contacts.resolve_name("!a1b2c3d4") == "Peter"
        assert contacts.resolve_name("!deadbeef") == "!deadbeef"

        # hearing a node: auto-add, signal readings, and taking its own name
        contacts.record_node_seen("!deadbeef", None, -101.0, None)
        contacts.record_node_seen("!deadbeef", "Sam's Flipper", -95.0, 4.5)
        sam = next(c for c in contacts.list_contacts() if c.node_id == "!deadbeef")
        assert sam.name == "Sam's Flipper"
        assert sam.last_rssi == -95.0 and sam.last_snr == 4.5 and sam.last_seen is not None
        contacts.record_node_seen("!cafe0001", None, None, None, auto_add=False)
        assert all(c.node_id != "!cafe0001" for c in contacts.list_contacts())
        assert contacts.list_contacts()[0].node_id == GROUP_ID

        # messages: unread counts, mark read, ordering
        messages = MessageStore(base, contacts)
        messages.add_message(GROUP_ID, "!deadbeef", "Sam's Flipper", "hello group", outgoing=False)
        messages.add_message("!deadbeef", "!deadbeef", "Sam's Flipper", "hi direct", outgoing=False)
        messages.add_message("!deadbeef", "", "me", "hey", outgoing=True)
        unread = {c.node_id: c.unread for c in contacts.list_contacts()}
        assert unread[GROUP_ID] == 1 and unread["!deadbeef"] == 1, unread

        messages.mark_read("!deadbeef")
        unread = {c.node_id: c.unread for c in contacts.list_contacts()}
        assert unread["!deadbeef"] == 0 and unread[GROUP_ID] == 1, unread

        thread = messages.get_messages("!deadbeef")
        assert [m.text for m in thread] == ["hi direct", "hey"], thread
        assert thread[1].outgoing and not thread[0].outgoing

        # saving and reloading from disk
        contacts2 = ContactStore(base)
        messages2 = MessageStore(base, contacts2)
        assert contacts2.resolve_name("!a1b2c3d4") == "Peter"
        assert contacts2.resolve_name("!deadbeef") == "Sam's Flipper"
        assert [m.text for m in messages2.get_messages(GROUP_ID)] == ["hello group"]
        assert messages2.get_messages("!deadbeef", limit=1)[0].text == "hey"

        # the 200-message cap
        for i in range(205):
            messages2.add_message(GROUP_ID, "!deadbeef", "Sam's Flipper", f"m{i}", outgoing=True)
        capped = messages2.get_messages(GROUP_ID, limit=500)
        assert len(capped) == MAX_MESSAGES_PER_THREAD, len(capped)
        assert capped[0].text == "m5" and capped[-1].text == "m204", (capped[0].text, capped[-1].text)

        # a corrupt contacts file is moved aside and the store starts fresh
        (base / CONTACTS_FILE).write_text("{not json", encoding="utf-8")
        fresh = ContactStore(base)
        assert [c.node_id for c in fresh.list_contacts()] == [GROUP_ID]
        assert any(p.name.startswith(CONTACTS_FILE + ".bad") for p in base.iterdir())

    print("contacts.py self-test passed!")


if __name__ == "__main__":
    _self_test()
