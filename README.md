# Flipper One Walkie-Talkie

Push-to-talk Codec2 voice radio and text messenger over Meshtastic LoRa for Linux and the Flipper One.

## Features
- **Low-Bitrate Voice:** Compresses speech with Codec2 (1200 or 2400 bps) into CRC-16 checksummed packets.
- **Jitter Buffer & Roger Beep:** Handles out-of-order packets, dropouts, and plays a 1 kHz roger beep on end-of-transmission.
- **Hardware & Terminal PTT:** Supports Linux `/dev/input` GPIO buttons, global spacebar capture, or headless systemd boot mode.
- **Contacts & Messaging:** Saves node IDs, signal readings (RSSI/SNR), and text message threads locally.

## Quick Setup
Rename the downloaded files in the same folder before running:
- `flipper_walkie 7.py` → `flipper_walkie.py`
- `contacts 3.py` → `contacts.py`
- Export `walkie_ui 2.pages` as plain text into `walkie_ui.py` (optional, for the full terminal UI)

### Install & Test
```bash
pip install numpy pycodec2 sounddevice rich meshtastic pypubsub
python3 flipper_walkie.py --doctor
python3 flipper_walkie.py --test
```

## Disclaimer
Unofficial community project for the Flipper One and Meshtastic. Uses standard Meshtastic regional radio settings (such as the US 915 MHz ISM band) on user-supplied hardware.
