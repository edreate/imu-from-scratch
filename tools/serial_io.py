#!/usr/bin/env python3
"""Shared serial-port helpers for the tools in this folder.

Two things every tool needs and neither should reimplement:

* `autodetect()` — find the board's USB port without asking the user.
* `open_port()` — open it, and (unless told not to) restart the board first.

The restart matters because the ESP32-C3 talks over native USB-CDC: opening
the port does *not* reboot the chip the way a classic USB-UART bridge would.
Without the RTS pulse a tool joins the stream midway and misses the boot
banner and the CSV header line.
"""

from __future__ import annotations

import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    sys.exit("pyserial is missing — run `make setup`")

ESPRESSIF_VID = 0x303A  # native USB-CDC / JTAG on the ESP32-C3


def autodetect() -> str:
    """Prefer an Espressif port; other USB modems (monitors, phones) are noise."""
    ports = list(list_ports.comports())
    espressif = [p.device for p in ports if p.vid == ESPRESSIF_VID]
    if len(espressif) == 1:
        return espressif[0]
    candidates = espressif or [p.device for p in ports if "usbmodem" in p.device or "usbserial" in p.device]
    if not candidates:
        sys.exit("no serial port found — is the board plugged in?")
    sys.exit("several ports found, pick one with --port: " + ", ".join(candidates))


def open_port(port: str, baud: int, reset: bool = True) -> serial.Serial:
    """Open `port`, optionally pulsing RTS so the board restarts cleanly.

    The short timeout keeps readline() loops responsive to Ctrl-C and to
    stop flags checked between reads.
    """
    ser = serial.Serial(port, baud, timeout=0.2)
    if reset:
        ser.dtr = False
        ser.rts = True
        time.sleep(0.1)
        ser.rts = False
        ser.reset_input_buffer()
    return ser
