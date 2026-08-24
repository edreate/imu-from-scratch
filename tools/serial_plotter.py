#!/usr/bin/env python3
"""Live plotter for the BMI160 serial stream.

The firmware announces its columns (`ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps`) and
then prints one CSV row per sample. This reads that stream and scrolls every
signal in real time, so a tap on the board is something you can see rather
than something you read off a wall of numbers.

Each signal gets its own subplot. Signals that share a unit line up in one
column — acceleration in g, angular rate in °/s — and share that column's
y-axis so they stay comparable.

    python tools/serial_plotter.py                        # port autodetected
    python tools/serial_plotter.py --window 20            # 20 s of history
    python tools/serial_plotter.py --port /dev/ttyACM0

When the six raw channels are present, the complementary filter in
`complementary_filter.py` runs on the host and appends `roll_deg,pitch_deg`,
so an Orientation column appears next to the raw ones. `--alpha` sets its
blend and `--no-fusion` turns it off.

Space pauses the view; closing the window quits. Nothing is written to disk.
"""

from __future__ import annotations

import argparse
import collections
import queue
import re
import sys
import threading
import time

try:
    import serial
except ImportError:  # pragma: no cover
    sys.exit("pyserial is missing — run `make setup`")

try:
    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
except ImportError:  # pragma: no cover
    sys.exit("matplotlib is missing — run `make setup`")

from complementary_filter import INPUTS, OUTPUTS, ComplementaryFilter
from serial_io import autodetect, open_port

DEFAULT_BAUD = 115200
DEFAULT_COLUMNS = ("ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps")

MAX_POINTS = 6000   # ring-buffer depth per signal
FPS = 25            # redraw rate
SETTLE_S = 1.0      # stillness used to measure the gyro bias
WAIT_S = 15.0       # how long to wait for the first CSV row

# A column's unit suffix decides which group of subplots it joins and how the
# group's y-axes are labelled. Unknown suffixes fall through to a generic
# group, so a future stage printing a new column still gets plotted.
UNITS = {
    "g": ("Accelerometer", "acceleration (g)"),
    "dps": ("Gyroscope", "angular rate (°/s)"),
    "deg": ("Orientation", "angle (°)"),
}
GENERIC_GROUP = ("Signals", "value")

IDENTIFIER = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")


# ----------------------------------------------------------------- parsing --

def split_unit(column: str) -> tuple[str, str | None]:
    """`ax_g` -> ('ax', 'g'). Unknown or absent suffix -> (column, None)."""
    base, _, suffix = column.rpartition("_")
    if base and suffix.lower() in UNITS:
        return base, suffix.lower()
    return column, None


def group_of(column: str) -> tuple[str, str]:
    _, unit = split_unit(column)
    return UNITS.get(unit, GENERIC_GROUP)


def signal_groups(columns):
    """Ordered {group title: (ylabel, [columns])}, first appearance wins."""
    groups: dict[str, tuple[str, list[str]]] = {}
    for column in columns:
        title, ylabel = group_of(column)
        groups.setdefault(title, (ylabel, []))[1].append(column)
    return groups


def parse_line(line: str):
    """('row', [floats]) | ('header', [names]) | None for banners and noise."""
    parts = [p.strip() for p in line.split(",")]
    if len(parts) < 2:
        return None
    try:
        return "row", [float(p) for p in parts]
    except ValueError:
        if all(IDENTIFIER.match(p) for p in parts):
            return "header", parts
        return None


def name_columns(count: int):
    """Column names when the firmware never printed a header."""
    if count == len(DEFAULT_COLUMNS):
        return list(DEFAULT_COLUMNS)
    return [f"ch{i + 1}" for i in range(count)]


def fusion_columns(columns):
    """Indices of the filter's inputs in the stream, or None if it can't run."""
    bases = [split_unit(c)[0] for c in columns]
    try:
        indices = [bases.index(name) for name in INPUTS]
    except ValueError:
        return None
    # atan2 cares about the ratio of the accel axes, so their unit is free —
    # but the gyro is integrated as-is, so its unit has to be the one we assume.
    if split_unit(columns[indices[3]])[1] != "dps":
        return None
    return indices


# ------------------------------------------------------------------ buffers --

class Traces:
    """Ring buffers: one for time, one per column, all the same length."""

    def __init__(self, columns, max_points: int = MAX_POINTS):
        self.columns = list(columns)
        self.t: collections.deque[float] = collections.deque(maxlen=max_points)
        self.series = {c: collections.deque(maxlen=max_points) for c in self.columns}

    def append(self, t: float, values) -> None:
        self.t.append(t)
        for column, value in zip(self.columns, values):
            self.series[column].append(value)

    def __len__(self) -> int:
        return len(self.t)

    def rate_hz(self, over: int = 60) -> float:
        if len(self.t) < 2:
            return 0.0
        window = list(self.t)[-over:]
        span = window[-1] - window[0]
        return (len(window) - 1) / span if span > 0 else 0.0

    def window(self, seconds: float | None):
        """(times, {column: values}) trimmed to the last `seconds`."""
        times = list(self.t)
        start = 0
        if seconds and times:
            cutoff = times[-1] - seconds
            # Samples are monotonic, so a scan back from the end is enough.
            start = len(times)
            while start > 0 and times[start - 1] >= cutoff:
                start -= 1
        return times[start:], {c: list(v)[start:] for c, v in self.series.items()}


# ------------------------------------------------------------------- serial --

class SerialSource:
    """Reads lines on a background thread so the GUI never blocks on the port."""

    def __init__(self, port: str, baud: int, reset: bool):
        self.port, self.baud, self.reset = port, baud, reset
        self.lines: queue.Queue[str] = queue.Queue(maxsize=20000)
        self.error: str | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _run(self) -> None:
        try:
            with open_port(self.port, self.baud, reset=self.reset) as ser:
                while not self._stop.is_set():
                    raw = ser.readline()
                    if not raw:
                        continue
                    line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                    try:
                        self.lines.put_nowait(line)
                    except queue.Full:
                        pass  # the plot is behind; dropping the oldest view is fine
        except serial.SerialException as exc:
            self.error = f"serial error: {exc}"


# -------------------------------------------------------------------- chart --

class Chart:
    """One subplot per signal, arranged in a column per unit.

    Columns that share a unit also share a y-scale, which is what keeps them
    comparable: scaled apart, ax's noise would look as large as az's gravity.
    """

    def __init__(self, columns, title: str, subtitle: str):
        self.groups = signal_groups(columns)
        self.limits: dict[str, tuple[float, float]] = {}

        ncols = len(self.groups)
        nrows = max(len(cols) for _, cols in self.groups.values())
        self.fig, grid = plt.subplots(
            nrows, ncols, sharex=True, squeeze=False,
            figsize=(max(8, 3.6 * ncols), 1.6 + 1.5 * nrows),
            layout="constrained",
        )
        self.fig.canvas.manager.set_window_title("imu-from-scratch — serial plotter")
        self.fig.suptitle(f"{title}\n{subtitle}", fontsize=11)
        self.status = self.fig.text(0.99, 0.005, "", ha="right", fontsize=8, color="gray")

        self.lines: dict[str, object] = {}
        self.titles: dict[str, object] = {}
        self.axes: dict[str, object] = {}
        self.bases = {c: split_unit(c)[0] for c in columns}

        for col, (group, (ylabel, group_columns)) in enumerate(self.groups.items()):
            for row in range(nrows):
                ax = grid[row][col]
                if row >= len(group_columns):
                    ax.set_visible(False)  # a short group leaves the cell empty
                    continue
                column = group_columns[row]
                self.axes[column] = ax
                ax.grid(True, alpha=0.3)
                ax.set_ylabel(ylabel, fontsize=8)
                ax.axhline(0, color="gray", lw=0.8)  # zero is the reference line
                self.titles[column] = ax.set_title(
                    self.bases[column], loc="left", fontsize=10)
                if row == 0:
                    ax.annotate(group, xy=(0, 1), xycoords="axes fraction",
                                xytext=(0, 22), textcoords="offset points",
                                fontsize=11, fontweight="semibold")
                self.lines[column], = ax.plot([], [], lw=1.5)
                if row == len(group_columns) - 1:
                    # sharex hides labels above the last grid row, which is the
                    # wrong row for a column that stops short of the bottom.
                    ax.tick_params(labelbottom=True)
                    ax.set_xlabel("time (s)", fontsize=9)

    def _ylim(self, group: str, values) -> tuple[float, float]:
        """Padded limits that only ever grow, so the plot never swims."""
        low, high = min(values), max(values)
        pad = max((high - low) * 0.15, 1e-3)
        held = self.limits.get(group, (low - pad, high + pad))
        target = (min(held[0], low - pad), max(held[1], high + pad))
        self.limits[group] = target
        return target

    def update(self, times, series, window: float | None, freeze_x: bool = False) -> None:
        if not times:
            return
        for group, (_, group_columns) in self.groups.items():
            shared = [v for c in group_columns for v in series[c]]
            limits = self._ylim(group, shared) if shared else None
            for column in group_columns:
                values = series[column]
                ax = self.axes[column]
                self.lines[column].set_data(times, values)
                self.titles[column].set_text(
                    f"{self.bases[column]}   {values[-1]:+.2f}")
                if limits:
                    ax.set_ylim(*limits)
                if not freeze_x:
                    if window:
                        ax.set_xlim(max(0.0, times[-1] - window), max(times[-1], window))
                    else:
                        ax.set_xlim(times[0], max(times[-1], times[0] + 1e-3))

    def set_status(self, text: str) -> None:
        self.status.set_text(text)


# --------------------------------------------------------------------- live --

def run_live(args) -> int:
    port = args.port or autodetect()
    source = SerialSource(port, args.baud, reset=not args.no_reset)
    source.start()
    print(f"# {port} @ {args.baud} — waiting for data (Ctrl-C to quit)")

    # Wait for the header line (or a first numeric row) before building the UI.
    columns, pending = None, []
    deadline = time.monotonic() + WAIT_S
    while columns is None:
        if source.error:
            sys.exit(source.error)
        if time.monotonic() > deadline:
            source.stop()
            sys.exit(f"no CSV rows within {WAIT_S:.0f}s — is the IMU streaming? "
                     "(`make monitor` shows what the board is actually saying)")
        try:
            line = source.lines.get(timeout=0.2)
        except queue.Empty:
            continue
        parsed = parse_line(line)
        if parsed is None:
            print(f"# {line}", file=sys.stderr)  # banner, I2C scan, warnings
        elif parsed[0] == "header":
            columns = parsed[1]
        else:
            columns = name_columns(len(parsed[1]))
            pending.append(parsed[1])

    print("# columns: " + ", ".join(columns))

    # The filter's outputs are appended as two more columns, so they reach the
    # chart through the same unit-suffix routing as everything else.
    inputs = None if args.no_fusion else fusion_columns(columns)
    plotted = list(columns)
    fusion = None
    if inputs:
        fusion = ComplementaryFilter(args.alpha, SETTLE_S)
        plotted += list(OUTPUTS)
        print(f"# fusion: complementary filter, alpha={args.alpha} "
              f"— hold the board still for {SETTLE_S:.0f}s to zero the gyro")
    elif not args.no_fusion:
        print("# fusion: off — needs ax,ay,az and gx,gy in °/s")

    traces = Traces(plotted)
    subtitle = f"{port} @ {args.baud} bd"
    if fusion:
        subtitle += f" · complementary filter α={args.alpha}"
    chart = Chart(plotted, "IMU serial stream", subtitle)

    state = {"paused": False, "t0": None, "dropped": 0}

    def on_key(event):
        if event.key == " ":
            state["paused"] = not state["paused"]

    chart.fig.canvas.mpl_connect("key_press_event", on_key)

    def ingest(values) -> None:
        now = time.monotonic()
        if state["t0"] is None:
            state["t0"] = now
        t = now - state["t0"]
        if len(values) != len(columns):
            state["dropped"] += 1
            return
        if fusion:
            values = values + list(fusion.update(t, *(values[i] for i in inputs)))
        traces.append(t, values)

    for values in pending:
        ingest(values)

    def frame(_):
        if source.error:
            chart.set_status(source.error)
            return
        # Bounded per-frame drain: a burst can't stall the GUI thread.
        for _ in range(2000):
            try:
                line = source.lines.get_nowait()
            except queue.Empty:
                break
            parsed = parse_line(line)
            if parsed is None:
                print(f"# {line}", file=sys.stderr)
            elif parsed[0] == "row":
                ingest(parsed[1])
        times, series = traces.window(args.window)
        chart.update(times, series, args.window, freeze_x=state["paused"])
        status = f"{len(traces)} samples · {traces.rate_hz():.1f} Hz"
        if fusion and fusion.calibrating:
            status += " · measuring gyro bias — hold still"
        if state["dropped"]:
            status += f" · {state['dropped']} malformed"
        if state["paused"]:
            status += " · PAUSED (space)"
        chart.set_status(status)

    animation = FuncAnimation(chart.fig, frame, interval=int(1000 / FPS),
                              cache_frame_data=False)
    chart.fig._imu_animation = animation  # keep a reference alive for the GUI
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        source.stop()
    print("# stopped")
    return 0


# --------------------------------------------------------------------- main --

def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial device (default: autodetect)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    ap.add_argument("--window", type=float, default=10.0,
                    help="seconds of history on screen (0 = keep everything)")
    ap.add_argument("--alpha", type=float, default=0.98,
                    help="complementary filter blend: 1 = gyro only, 0 = accel only")
    ap.add_argument("--no-fusion", action="store_true",
                    help="plot the raw channels only, without roll/pitch")
    ap.add_argument("--no-reset", action="store_true",
                    help="attach without restarting the board")
    args = ap.parse_args()

    if args.window <= 0:
        args.window = None
    if not 0.0 <= args.alpha <= 1.0:
        sys.exit("--alpha is a blend weight and has to sit between 0 and 1")
    if matplotlib.get_backend().lower() == "agg":
        sys.exit("matplotlib has no display backend (Agg) — this needs a GUI; "
                 "try MPLBACKEND=TkAgg or run it outside a headless session")

    return run_live(args)


if __name__ == "__main__":
    raise SystemExit(main())
