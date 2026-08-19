#!/usr/bin/env python3
"""Timestamped serial monitor for the ESP32-C3 board.

`pio device monitor` is fine for a quick look; this one is for capturing runs:
every line gets a millisecond timestamp and (with --log) is mirrored into
logs/serial-<timestamp>.log so a session can be replayed or plotted later.

    python tools/serial_monitor.py --log
    python tools/serial_monitor.py --port /dev/cu.usbmodem2101 --baud 115200
"""

from __future__ import annotations

import argparse
import datetime as dt
import pathlib
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    sys.exit("pyserial is missing — run `make setup`")

DEFAULT_BAUD = 115200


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


def open_log():
    logs = pathlib.Path("logs")
    logs.mkdir(exist_ok=True)
    path = logs / f"serial-{dt.datetime.now():%Y%m%d-%H%M%S}.log"
    return path, path.open("w", encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial device (default: autodetect)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    ap.add_argument("--log", action="store_true", help="also write logs/serial-*.log")
    ap.add_argument("--raw", action="store_true", help="no timestamp prefix")
    ap.add_argument("--no-reset", action="store_true", help="attach without restarting the board")
    args = ap.parse_args()

    port = args.port or autodetect()
    sink = None
    if args.log:
        path, sink = open_log()
        print(f"# logging to {path}")

    print(f"# {port} @ {args.baud} — Ctrl-C to quit")
    try:
        # The board reboots when the CDC port opens; a short timeout keeps
        # Ctrl-C responsive while we wait for that first line.
        with serial.Serial(port, args.baud, timeout=0.2) as ser:
            if not args.no_reset:
                # Opening the native USB-CDC port does not restart the chip, so
                # pulse RTS to catch the boot banner instead of joining midway.
                ser.setDTR(False)
                ser.setRTS(True)
                time.sleep(0.1)
                ser.setRTS(False)
                ser.reset_input_buffer()
            start = dt.datetime.now()
            while True:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                if args.raw:
                    out = line
                else:
                    elapsed = (dt.datetime.now() - start).total_seconds()
                    out = f"[{elapsed:9.3f}] {line}"
                print(out, flush=True)
                if sink:
                    sink.write(out + "\n")
                    sink.flush()
    except KeyboardInterrupt:
        print("\n# stopped")
    except serial.SerialException as exc:
        sys.exit(f"serial error: {exc}")
    finally:
        if sink:
            sink.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
