#!/usr/bin/env python3
"""Live plotter for the BMI160 serial stream.

The firmware announces its columns (`ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps`) and
then prints one CSV row per sample. This reads that stream, splits the columns
into one panel per physical unit — acceleration in g, angular rate in deg/s —
and scrolls them in real time, so a tap on the board is something you can see
rather than something you read off a wall of numbers.

    python tools/serial_plotter.py                    # port autodetected
    python tools/serial_plotter.py --window 20        # 20 s of history on screen
    python tools/serial_plotter.py --port /dev/cu.usbmodem2101 --theme dark
    python tools/serial_plotter.py --alpha 0.95       # trust gravity a bit more

Column names carry their unit as a suffix, which is what puts a signal on the
right panel with the right axis label. Later stages get their panels for free:
print `roll_deg,pitch_deg,yaw_deg` and an orientation panel appears.

When the stream carries the six raw channels, that is exactly what happens
here: a complementary filter runs on the host and appends `roll_deg,pitch_deg`,
so an Orientation panel shows up under the raw ones. It integrates the gyro for
the fast changes and leans on gravity for the slow truth — `--alpha` sets the
blend, `--no-fusion` turns it off. This is the estimate the firmware will grow
into; running it here first means you can watch it work before flashing it.

Space pauses the view and `q` quits. Nothing is written to disk — this is a
window onto the port, not a recorder.
"""

from __future__ import annotations

import argparse
import collections
import math
import queue
import re
import sys
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    sys.exit("pyserial is missing — run `make setup`")

try:
    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
except ImportError:  # pragma: no cover
    sys.exit("matplotlib is missing — run `make setup` (or `pip install matplotlib`)")

DEFAULT_BAUD = 115200
DEFAULT_COLUMNS = ("ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps")
ESPRESSIF_VID = 0x303A  # native USB-CDC / JTAG on the ESP32-C3

# A column's unit suffix decides which panel it lands on and how that panel's
# y-axis is labelled. Unknown suffixes fall through to a generic panel.
UNITS = {
    "g": ("Accelerometer", "acceleration (g)"),
    "mps2": ("Accelerometer", "acceleration (m/s²)"),
    "dps": ("Gyroscope", "angular rate (°/s)"),
    "rads": ("Gyroscope", "angular rate (rad/s)"),
    "deg": ("Orientation", "angle (°)"),
    "rad": ("Orientation", "angle (rad)"),
    "ut": ("Magnetometer", "flux density (µT)"),
    "c": ("Temperature", "temperature (°C)"),
}
GENERIC_PANEL = ("Signals", "value")

# Categorical slots 1-3, stepped per surface. Three hues is the most this
# palette carries safely when every pair can appear together; a fourth axis on
# one panel would need re-validating, not just the next colour.
THEMES = {
    "light": {
        "page": "#f9f9f7", "surface": "#fcfcfb",
        "ink": "#0b0b0b", "ink2": "#52514e", "muted": "#898781",
        "grid": "#e1e0d9", "axis": "#c3c2b7",
        "series": ("#2a78d6", "#eb6834", "#1baf7a"),
    },
    "dark": {
        "page": "#0d0d0d", "surface": "#1a1a19",
        "ink": "#ffffff", "ink2": "#c3c2b7", "muted": "#898781",
        "grid": "#2c2c2a", "axis": "#383835",
        "series": ("#3987e5", "#d95926", "#199e70"),
    },
}

IDENTIFIER = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")


# ----------------------------------------------------------------- parsing --

def split_unit(column: str) -> tuple[str, str | None]:
    """`ax_g` -> ('ax', 'g'). Unknown or absent suffix -> (column, None)."""
    base, _, suffix = column.rpartition("_")
    if base and suffix.lower() in UNITS:
        return base, suffix.lower()
    return column, None


def panel_of(column: str) -> tuple[str, str]:
    _, unit = split_unit(column)
    return UNITS.get(unit, GENERIC_PANEL)


def group_panels(columns):
    """Ordered {panel title: (ylabel, [columns])}, first appearance wins."""
    panels: dict[str, tuple[str, list[str]]] = {}
    for column in columns:
        title, ylabel = panel_of(column)
        panels.setdefault(title, (ylabel, []))[1].append(column)
    return panels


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


def spread(positions, gap: float, lo: float = 0.0, hi: float = 1.0):
    """Push overlapping labels apart, keeping their order and their bounds.

    Two signals sitting on top of each other (ax and ay while the board rests)
    would otherwise print their readouts in the same place.
    """
    if not positions:
        return []
    gap = min(gap, (hi - lo) / len(positions))
    out = [min(max(y, lo), hi) for y in positions]
    for i in range(1, len(out)):
        out[i] = max(out[i], out[i - 1] + gap)
    overflow = out[-1] - hi
    if overflow > 0:
        out = [y - overflow for y in out]
    for i in range(len(out) - 2, -1, -1):
        out[i] = min(out[i], out[i + 1] - gap)
    return out


def name_columns(count: int, override=None):
    """Column names when the firmware never printed a header."""
    if override:
        return list(override)
    if count == len(DEFAULT_COLUMNS):
        return list(DEFAULT_COLUMNS)
    return [f"ch{i + 1}" for i in range(count)]


# ------------------------------------------------------------------- fusion --

# The five channels the filter needs. `gz` is absent on purpose: yaw does not
# tilt the gravity vector, so an accelerometer cannot anchor it and integrating
# gz alone would only produce a number that drifts away in silence.
FUSION_INPUTS = ("ax", "ay", "az", "gx", "gy")
FUSION_OUTPUTS = ("roll_deg", "pitch_deg")


def wrap180(angle: float) -> float:
    """Fold an angle into [-180, 180) so ±180° is one place and not two."""
    return (angle + 180.0) % 360.0 - 180.0


def fusion_inputs(columns):
    """Indices of ax..gy in the stream, or None if this stream can't be fused."""
    bases = [split_unit(c)[0] for c in columns]
    try:
        indices = [bases.index(name) for name in FUSION_INPUTS]
    except ValueError:
        return None
    # atan2 cares about the ratio of the accel axes, so g or m/s² both work —
    # but the gyro is integrated as-is, so its unit has to be the one we assume.
    if split_unit(columns[indices[3]])[1] != "dps":
        return None
    return indices


class ComplementaryFilter:
    """Roll and pitch in degrees: integrate the gyro, anchor to gravity.

    The accelerometer says where down is — correct on average, but jumpy, and
    any real acceleration fakes a tilt. The gyro says how fast the angle is
    changing — smooth, but its small bias integrates into an error that grows
    without bound. Blending them with a weight `alpha` near 1 keeps the gyro's
    motion and lets gravity pull the estimate back by the remaining
    (1 - alpha) every step, so neither the noise nor the drift takes over.

    Two limits come with the simplicity. Yaw is missing, because turning about
    the vertical axis leaves gravity where it was and nothing here can see it.
    And gravity stops distinguishing roll near ±90° of pitch, where the axis
    it would measure roll around is the one it points along.
    """

    def __init__(self, alpha: float = 0.98, settle: float = 1.0):
        self.alpha = alpha
        self.settle = settle  # seconds of stillness used to measure the bias
        self.roll = self.pitch = 0.0
        self.bias = (0.0, 0.0)
        self._sums = [0.0, 0.0]
        self._samples = 0
        self._t0 = self._t = None

    @property
    def calibrating(self) -> bool:
        return self._t is not None and self._t - self._t0 < self.settle

    def update(self, t: float, ax: float, ay: float, az: float,
               gx: float, gy: float) -> tuple[float, float]:
        # Where gravity puts "down" in the sensor frame.
        roll_acc = math.degrees(math.atan2(ay, az))
        pitch_acc = math.degrees(math.atan2(-ax, math.hypot(ay, az)))

        if self._t is None:
            # Initial alignment: the first gravity reading is the starting angle,
            # so the trace opens at the true tilt instead of ramping up from zero.
            self._t0 = self._t = t
            self.roll, self.pitch = roll_acc, pitch_acc
            return self.roll, self.pitch

        dt, self._t = t - self._t, t

        if self.calibrating:
            # Hold the board still. A gyro at rest still reports a small rate,
            # and integrating that offset is precisely what makes an estimate
            # drift — so average it now and subtract it from here on.
            self._sums[0] += gx
            self._sums[1] += gy
            self._samples += 1
            self.bias = (self._sums[0] / self._samples, self._sums[1] / self._samples)
            self.roll, self.pitch = roll_acc, pitch_acc
            return self.roll, self.pitch

        # Gyro path: integrate the de-biased rate over the elapsed time.
        roll = self.roll + (gx - self.bias[0]) * dt
        pitch = self.pitch + (gy - self.bias[1]) * dt

        # Fuse. This is alpha*gyro + (1-alpha)*accel, written as a nudge from
        # the gyro estimate toward gravity so the roll term can take the short
        # way round: blending +179° with -179° directly would swing 358°.
        self.roll = wrap180(roll + (1 - self.alpha) * wrap180(roll_acc - roll))
        self.pitch = pitch + (1 - self.alpha) * (pitch_acc - pitch)
        return self.roll, self.pitch


# ------------------------------------------------------------------ buffers --

class Traces:
    """Ring buffers: one for time, one per column, all the same length."""

    def __init__(self, columns, max_points: int):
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
            # A short timeout keeps the thread responsive to stop().
            with serial.Serial(self.port, self.baud, timeout=0.2) as ser:
                if self.reset:
                    # Opening the native USB-CDC port does not restart the chip,
                    # so pulse RTS to catch the header line instead of joining
                    # the stream midway.
                    ser.setDTR(False)
                    ser.setRTS(True)
                    time.sleep(0.1)
                    ser.setRTS(False)
                    ser.reset_input_buffer()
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
    """One panel per unit, three lines per panel, direct labels at the right."""

    def __init__(self, columns, theme: str, title: str, subtitle: str):
        self.style = THEMES[theme]
        self.panels = group_panels(columns)
        self.limits: dict[str, tuple[float, float]] = {}

        matplotlib.rcParams.update({
            "font.size": 9,
            "figure.facecolor": self.style["page"],
            "savefig.facecolor": self.style["page"],
        })
        height = 1.4 + 2.3 * len(self.panels)
        self.fig, axes = plt.subplots(
            len(self.panels), 1, sharex=True, figsize=(10.5, height),
            gridspec_kw={"hspace": 0.28},
        )
        self.fig.canvas.manager.set_window_title("imu-from-scratch — serial plotter")
        axes = list(axes) if len(self.panels) > 1 else [axes]

        # The figure grows with the panel count, so the header is placed in
        # inches-from-the-top rather than a fixed fraction that would drift.
        title_y, subtitle_y = 1 - 0.28 / height, 1 - 0.52 / height
        self.fig.suptitle(title, x=0.045, y=title_y, ha="left",
                          color=self.style["ink"], fontsize=13, fontweight="semibold")
        self.fig.text(0.045, subtitle_y, subtitle, ha="left",
                      color=self.style["ink2"], fontsize=9)
        self.status = self.fig.text(0.955, subtitle_y, "", ha="right",
                                    color=self.style["muted"], fontsize=9)

        self.lines: dict[str, object] = {}
        self.dots: dict[str, object] = {}
        self.labels: dict[str, object] = {}
        self.leaders: dict[str, object] = {}
        self.axes: dict[str, object] = {}

        for ax, (panel, (ylabel, panel_columns)) in zip(axes, self.panels.items()):
            self.axes[panel] = ax
            self._style_axis(ax)
            ax.set_ylabel(ylabel, color=self.style["ink2"], fontsize=9.5)
            ax.set_title(panel, loc="left", color=self.style["ink"],
                         fontsize=10.5, fontweight="semibold", pad=6)
            # Zero is the reference every one of these signals is read against.
            ax.axhline(0, color=self.style["axis"], lw=1, zorder=1)
            for slot, column in enumerate(panel_columns):
                color = self.style["series"][slot % len(self.style["series"])]
                if slot >= len(self.style["series"]):
                    # Past the validated three, colour alone stops separating
                    # the lines; the direct labels are what keeps them readable.
                    print(f"# note: {column} reuses a series colour", file=sys.stderr)
                base, _ = split_unit(column)
                self.lines[column], = ax.plot(
                    [], [], lw=2, color=color, label=base,
                    solid_capstyle="round", solid_joinstyle="round", zorder=3)
                self.dots[column], = ax.plot(
                    [], [], marker="o", ms=5.5, color=color, zorder=4,
                    markeredgecolor=self.style["surface"], markeredgewidth=1.5,
                    clip_on=False)  # the newest sample sits on the right edge
                # Identity never rests on colour alone: the line ends in a dot
                # beside its name, and the reading rides along in muted ink.
                # Placed in axes fractions, not data units, so update() can
                # nudge a label off its own value to clear its neighbour.
                self.labels[column] = ax.text(
                    1.022, 0, "", transform=ax.transAxes, va="center", ha="left",
                    color=self.style["ink2"], fontsize=9)
                # Leader back to the line end, drawn only when the label moved.
                self.leaders[column], = ax.plot(
                    [], [], transform=ax.transAxes, lw=0.8,
                    color=self.style["axis"], zorder=2, clip_on=False)
            legend = ax.legend(loc="upper left", ncol=len(panel_columns),
                               frameon=False, fontsize=9, handlelength=1.4,
                               columnspacing=1.4, borderaxespad=0.2,
                               bbox_to_anchor=(0, 1.0))
            for text in legend.get_texts():
                text.set_color(self.style["ink2"])

        axes[-1].set_xlabel("time (s)", color=self.style["ink2"], fontsize=9.5)
        self.fig.subplots_adjust(left=0.075, right=0.865,
                                 top=1 - 0.80 / height, bottom=0.60 / height)

    def _style_axis(self, ax) -> None:
        ax.set_facecolor(self.style["surface"])
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(self.style["axis"])
            ax.spines[side].set_linewidth(1)
        ax.tick_params(colors=self.style["muted"], labelsize=8.5, length=3, width=1)
        ax.grid(True, color=self.style["grid"], lw=0.8, zorder=0)
        ax.set_axisbelow(True)

    def _ylim(self, panel: str, values) -> tuple[float, float]:
        """Padded limits, held steady until the data actually outgrows them."""
        low, high = min(values), max(values)
        span = high - low
        pad = max(span * 0.15, abs(high) * 0.05, 1e-3)
        target = (low - pad, high + pad)
        held = self.limits.get(panel)
        if held and held[0] <= low and high <= held[1]:
            # Only shrink once the data has fallen well inside the old window,
            # otherwise every frame rescales and the plot swims.
            if (high - low) > 0.55 * (held[1] - held[0]):
                return held
        self.limits[panel] = target
        return target

    def _label_gap(self, ax) -> float:
        """Minimum spacing between two readouts, as a fraction of the panel."""
        height_pt = self.fig.get_figheight() * ax.get_position().height * 72
        return 12.2 / height_pt if height_pt > 0 else 0.12

    def update(self, times, series, window: float | None, freeze_x: bool = False) -> None:
        if not times:
            return
        for panel, (_, panel_columns) in self.panels.items():
            ax = self.axes[panel]
            for column in panel_columns:
                values = series[column]
                self.lines[column].set_data(times, values)
                self.dots[column].set_data([times[-1]], [values[-1]])
            values = [v for c in panel_columns for v in series[c]]
            if values:
                ax.set_ylim(*self._ylim(panel, values))
            if not freeze_x:
                if window:
                    ax.set_xlim(max(0.0, times[-1] - window), max(times[-1], window))
                else:
                    ax.set_xlim(times[0], max(times[-1], times[0] + 1e-3))
            self._place_labels(ax, panel_columns, series)

    def _place_labels(self, ax, panel_columns, series) -> None:
        low, high = ax.get_ylim()
        span = (high - low) or 1.0
        # Sort by height so the spread keeps the labels in the same vertical
        # order as the lines they belong to.
        latest = sorted(((c, series[c][-1]) for c in panel_columns if series[c]),
                        key=lambda item: item[1])
        anchors = [(value - low) / span for _, value in latest]
        for (column, value), anchor, y in zip(latest, anchors,
                                              spread(anchors, self._label_gap(ax))):
            base, _ = split_unit(column)
            self.labels[column].set_position((1.022, y))
            self.labels[column].set_text(f"{base}  {value:+.2f}")
            # A displaced label gets a leader so it still reads as that line's.
            if abs(y - anchor) > 0.004:
                self.leaders[column].set_data([1.002, 1.016], [anchor, y])
            else:
                self.leaders[column].set_data([], [])

    def set_status(self, text: str) -> None:
        self.status.set_text(text)


# --------------------------------------------------------------------- live --

def run_live(args) -> int:
    port = args.port or autodetect()
    source = SerialSource(port, args.baud, reset=not args.no_reset)
    source.start()
    print(f"# {port} @ {args.baud} — waiting for data (Ctrl-C to quit)")

    columns, pending = None, []
    deadline = time.monotonic() + args.wait
    while columns is None:
        if source.error:
            sys.exit(source.error)
        if time.monotonic() > deadline:
            source.stop()
            sys.exit(f"no CSV rows within {args.wait:.0f}s — is the IMU streaming? "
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
            columns = name_columns(len(parsed[1]), args.columns)
            pending.append(parsed[1])

    print("# columns: " + ", ".join(columns))

    # The filter's own columns are appended to the stream's, so they reach the
    # chart through the same unit-suffix routing as everything else and land on
    # their own Orientation panel with no special case anywhere below.
    inputs = None if args.no_fusion else fusion_inputs(columns)
    plotted = list(columns)
    fusion = None
    if inputs:
        fusion = ComplementaryFilter(args.alpha, args.settle)
        plotted += list(FUSION_OUTPUTS)
        print(f"# fusion: complementary filter, alpha={args.alpha} "
              f"— hold the board still for {args.settle:.0f}s to zero the gyro")
    elif not args.no_fusion:
        print("# fusion: off — needs ax,ay,az in g or m/s² and gx,gy in °/s")

    traces = Traces(plotted, args.max_points)

    subtitle = f"{port} @ {args.baud} bd · {'rolling ' + str(args.window) + ' s window' if args.window else 'full run'}"
    if fusion:
        subtitle += f" · complementary filter α={args.alpha}"
    chart = Chart(plotted, args.theme, "IMU serial stream", subtitle)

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

    animation = FuncAnimation(chart.fig, frame, interval=int(1000 / args.fps),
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
    ap.add_argument("--max-points", type=int, default=6000,
                    help="ring-buffer depth per signal")
    ap.add_argument("--fps", type=float, default=25.0, help="redraw rate")
    ap.add_argument("--theme", choices=sorted(THEMES), default="light")
    ap.add_argument("--alpha", type=float, default=0.98,
                    help="complementary filter blend: 1 = gyro only, 0 = accel only")
    ap.add_argument("--settle", type=float, default=1.0,
                    help="seconds of stillness used to measure the gyro bias")
    ap.add_argument("--no-fusion", action="store_true",
                    help="plot the raw channels only, without roll/pitch")
    ap.add_argument("--columns", type=lambda s: s.split(","),
                    help="column names if the board prints no header")
    ap.add_argument("--no-reset", action="store_true",
                    help="attach without restarting the board")
    ap.add_argument("--wait", type=float, default=15.0,
                    help="seconds to wait for the first CSV row")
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
