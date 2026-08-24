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

try:
    import serial
except ImportError:  # pragma: no cover
    sys.exit("pyserial is missing — run `make setup`")

from serial_io import autodetect, open_port

DEFAULT_BAUD = 115200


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
        with open_port(port, args.baud, reset=not args.no_reset) as ser:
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
