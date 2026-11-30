#!/usr/bin/env python3
"""Plot and summarize an IMU log written by src/sensing.py (Logs/imu_<timestamp>.csv, one per run of src/main.py).

Every IMU read during zeroing, compressions and pause is one row (see sensing.IMU_LOG_COLUMNS). This prints a summary
(rate, gaps, repeated samples, kneel check failures, and accelerometer statistics per mode, for choosing the kneel
check's limits) and plots the three accelerometer axes and the plunger position against time.

Usage, from the "Raspberry Pi code" folder:
    python scripts/plot_imu_log.py                         # newest Logs/imu_*.csv
    python scripts/plot_imu_log.py Logs/imu_<timestamp>.csv
    python scripts/plot_imu_log.py --start 30 --end 45     # only 30-45 s after the first read
    python scripts/plot_imu_log.py --save run.png          # write a PNG instead of opening a window
    python scripts/plot_imu_log.py --summary               # summary only, no plot

The summary needs only the standard library, so it runs on the Pi as is. Plotting needs matplotlib
(pip install -r requirements-dev.txt). With no display (e.g. over SSH), the plot is saved as a PNG next to the CSV.
"""
import argparse
import csv
import math
import os
import statistics
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

LOG_DIR: Path = Path(__file__).resolve().parent.parent / "Logs"

LOOP_TICK_SEC: float = 0.05  # main.py's tick. While logging, rows come one per tick
GAP_SEC: float = 2 * LOOP_TICK_SEC  # a longer wait between rows in the same segment counts as a gap
SEGMENT_BREAK_SEC: float = 0.5  # a longer wait between rows starts a new segment (and breaks the plotted line)
LABEL_MIN_FRACTION: float = 0.04  # mode names are only drawn over segments at least this wide a fraction of the plot

# Reference data-viz palette, light mode. x, y and z are categorical slots 1-3, which validate as a set; each panel
# also names its axis, so identity never rests on color alone. Kneel failures use the status "critical" color, always
# with a legend label
AXIS_COLORS: dict[str, str] = {"ax": "#257de0", "ay": "#f47230", "az": "#00b894"}
MOTOR_COLOR: str = "#191919"
KNEEL_FAIL_COLOR: str = "#dc3c3d"
TEXT_PRIMARY: str = "#191919"
TEXT_SECONDARY: str = "#666666"
GRID_COLOR: str = "#e7e7e7"
AXIS_LINE_COLOR: str = "#c2c2c2"
LOGGED_WASH: str = "#f4f4f4"  # behind every logged segment, so blank stretches show when nothing was logged


@dataclass
class Row:
    t: float  # seconds since the first row in the file
    t_unix: float
    mode: str
    kneel_fail: bool
    kneel_enforced: bool
    ax: float
    ay: float
    az: float
    motor_pos_m: float | None
    motor_iq_a: float | None

    @property
    def accel_magnitude(self) -> float:
        return math.sqrt(self.ax ** 2 + self.ay ** 2 + self.az ** 2)


def newest_log() -> Path:
    """The most recently written Logs/imu_*.csv."""
    logs = sorted(LOG_DIR.glob("imu_*.csv"), key=lambda path: path.stat().st_mtime)
    if not logs:
        sys.exit(f"No imu_*.csv in {LOG_DIR}. Pass the CSV's path instead.")
    return logs[-1]


def _optional_float(text: str) -> float | None:
    return float(text) if text.strip() else None


def load(path: Path) -> tuple[list[Row], int]:
    """Read the log. Returns its rows and how many rows were skipped as malformed (e.g. a last line cut off by a
    power cut)."""
    rows: list[Row] = []
    skipped = 0
    t0: float | None = None
    with open(path, newline="") as log_file:
        for record in csv.DictReader(log_file):
            try:
                t_mono = float(record["t_mono"])
                if t0 is None:
                    t0 = t_mono
                rows.append(Row(
                    t=t_mono - t0,
                    t_unix=float(record["t_unix"]),
                    mode=record["mode"],
                    kneel_fail=record["kneel_check"] == "fail",
                    kneel_enforced=record["kneel_enforced"] == "1",
                    ax=float(record["ax"]),
                    ay=float(record["ay"]),
                    az=float(record["az"]),
                    motor_pos_m=_optional_float(record["motor_pos_m"]),
                    motor_iq_a=_optional_float(record["motor_iq_a"]),
                ))
            except (KeyError, TypeError, ValueError):
                skipped += 1
    return rows, skipped


def split_segments(rows: list[Row]) -> list[list[Row]]:
    """Runs of rows in one mode with no wait longer than SEGMENT_BREAK_SEC between them."""
    segments: list[list[Row]] = []
    for row in rows:
        if segments and row.mode == segments[-1][-1].mode and row.t - segments[-1][-1].t <= SEGMENT_BREAK_SEC:
            segments[-1].append(row)
        else:
            segments.append([row])
    return segments


def kneel_fail_spans(segment: list[Row]) -> list[tuple[float, float]]:
    """(start, end) times of each stretch of failing kneel checks in a segment. A single failing row spans one tick."""
    spans: list[tuple[float, float]] = []
    start: float | None = None
    for previous, row in zip([None, *segment], segment):
        if row.kneel_fail and start is None:
            start = row.t
        elif not row.kneel_fail and start is not None:
            spans.append((start, max(previous.t, start + LOOP_TICK_SEC) if previous else start + LOOP_TICK_SEC))
            start = None
    if start is not None:
        spans.append((start, max(segment[-1].t, start + LOOP_TICK_SEC)))
    return spans


def _stats(values: list[float]) -> str:
    spread = statistics.stdev(values) if len(values) > 1 else 0.0
    return f"{statistics.fmean(values):8.3f} ± {spread:6.3f}  [{min(values):8.3f}, {max(values):8.3f}]"


def summarize(path: Path, rows: list[Row], skipped: int) -> str:
    """Plain-text summary of the log."""
    segments = split_segments(rows)
    intervals = [b.t - a.t for segment in segments for a, b in zip(segment, segment[1:])]
    gaps = [interval for interval in intervals if interval > GAP_SEC]
    repeats = sum(
        (a.ax, a.ay, a.az) == (b.ax, b.ay, b.az) for segment in segments for a, b in zip(segment, segment[1:])
    )
    fail_rows = sum(row.kneel_fail for row in rows)
    fail_spans = [span for segment in segments for span in kneel_fail_spans(segment)]
    enforced = {row.kneel_enforced for row in rows}

    lines = [
        f"{path.name}",
        f"  started      {datetime.fromtimestamp(rows[0].t_unix):%Y-%m-%d %H:%M:%S}",
        f"  rows         {len(rows)}"
        + (f"  ({skipped} malformed row{'' if skipped == 1 else 's'} skipped)" if skipped else ""),
        f"  span         {rows[-1].t - rows[0].t:.1f} s, {sum(s[-1].t - s[0].t for s in segments):.1f} s of it logging",
    ]
    if intervals:
        lines.append(f"  rate         {1 / statistics.median(intervals):.1f} Hz (median interval "
                     f"{1000 * statistics.median(intervals):.0f} ms)")
        lines.append(f"  gaps         {len(gaps)} over {1000 * GAP_SEC:.0f} ms within a segment"
                     + (f", longest {1000 * max(gaps):.0f} ms" if gaps else ""))
        lines.append(f"  repeats      {repeats} rows ({100 * repeats / len(intervals):.1f}%) identical to the row "
                     f"before (usually the IMU hadn't reported a new sample yet)")
    lines.append(f"  kneel check  {'enforced' if enforced == {True} else 'log only' if enforced == {False} else 'mixed'}"
                 f", {fail_rows} failing rows in {len(fail_spans)} stretch{'' if len(fail_spans) == 1 else 'es'}"
                 + (f", first at {fail_spans[0][0]:.2f} s" if fail_spans else ""))

    lines.append("")
    lines.append("  segments")
    for segment in segments:
        fails = sum(row.kneel_fail for row in segment)
        lines.append(f"    {segment[0].t:8.2f} - {segment[-1].t:8.2f} s  {segment[0].mode:<14} {len(segment):5d} rows"
                     + (f", {fails} failing kneel check" if fails else ""))

    lines.append("")
    lines.append("  accel by mode, m/s^2: mean ± std  [min, max]")
    for mode in dict.fromkeys(row.mode for row in rows):
        mode_rows = [row for row in rows if row.mode == mode]
        lines.append(f"    {mode} ({len(mode_rows)} rows)")
        for name in ("ax", "ay", "az"):
            lines.append(f"      {name}   {_stats([getattr(row, name) for row in mode_rows])}")
        lines.append(f"      |a|  {_stats([row.accel_magnitude for row in mode_rows])}")
    return "\n".join(lines)


def plot(path: Path, rows: list[Row], save: Path | None) -> Path | None:
    """Plot the log, opening a window, or saving a PNG if save is given or there's no display. Returns the PNG's
    path if one was saved."""
    headless = sys.platform.startswith("linux") and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    if save is None and headless:
        save = path.with_suffix(".png")
        print("No display, saving the plot instead")

    import matplotlib
    if save is not None:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch

    segments = split_segments(rows)
    span = max(rows[-1].t - rows[0].t, LOOP_TICK_SEC)
    has_motor = any(row.motor_pos_m is not None for row in rows)
    panels: list[tuple[str, str, str]] = [
        ("ax", "Accel x (m/s²)", AXIS_COLORS["ax"]),
        ("ay", "Accel y (m/s²)", AXIS_COLORS["ay"]),
        ("az", "Accel z (m/s²)", AXIS_COLORS["az"]),
    ]
    if has_motor:
        panels.append(("motor_pos_m", "Plunger position\n(m down from start)", MOTOR_COLOR))

    # A thin lane on top for the kneel check, so its failures never cover data, then one panel per measure
    fig, axes = plt.subplots(len(panels) + 1, 1, sharex=True, figsize=(12, 2.2 * len(panels) + 1.5),
                             height_ratios=[0.3] + [1] * len(panels), constrained_layout=True)
    fig.patch.set_facecolor("#ffffff")
    lane, data_axes = axes[0], axes[1:]

    for axis in axes:
        # Logged segments on a light wash, mode changes as hairlines
        for segment in segments:
            axis.axvspan(segment[0].t, max(segment[-1].t, segment[0].t + LOOP_TICK_SEC), color=LOGGED_WASH,
                         lw=0, zorder=0)
            axis.axvline(segment[0].t, color=AXIS_LINE_COLOR, lw=0.8, zorder=1)
        axis.tick_params(colors=TEXT_SECONDARY, labelsize=8, length=3)
        for side in ("top", "right"):
            axis.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            axis.spines[side].set_color(AXIS_LINE_COLOR)
        axis.set_facecolor("#ffffff")

    for segment in segments:
        for start, end in kneel_fail_spans(segment):
            lane.axvspan(start, end, ymin=0.15, ymax=0.85, color=KNEEL_FAIL_COLOR, lw=0, zorder=2)
    lane.set_yticks([])
    lane.set_ylabel("Kneel check\nfailing", color=TEXT_SECONDARY, fontsize=9, rotation=0, ha="right", va="center")

    for axis, (field, label, color) in zip(data_axes, panels):
        for segment in segments:
            times = [row.t for row in segment if getattr(row, field) is not None]
            values = [getattr(row, field) for row in segment if getattr(row, field) is not None]
            axis.plot(times, values, color=color, lw=1.5, solid_joinstyle="round", zorder=2)
        axis.set_ylabel(label, color=TEXT_SECONDARY, fontsize=9)
        axis.grid(axis="y", color=GRID_COLOR, lw=0.8)
        axis.set_axisbelow(True)

    # Mode names over the segments wide enough to hold one
    for segment in segments:
        if (segment[-1].t - segment[0].t) / span >= LABEL_MIN_FRACTION:
            lane.text((segment[0].t + segment[-1].t) / 2, 1.08, segment[0].mode, transform=lane.get_xaxis_transform(),
                      ha="center", va="bottom", fontsize=8, color=TEXT_SECONDARY)

    axes[-1].set_xlabel("Time since first IMU read (s)", color=TEXT_SECONDARY, fontsize=9)
    axes[-1].set_xlim(rows[0].t, rows[-1].t)

    enforced = all(row.kneel_enforced for row in rows)
    fig.legend(
        handles=[
            Patch(color=LOGGED_WASH, label="Logging (mode names above)"),
            Patch(color=KNEEL_FAIL_COLOR, label=f"Kneel check failing ({'enforced' if enforced else 'log only'})"),
        ],
        loc="outside upper right", frameon=False, fontsize=8, labelcolor=TEXT_SECONDARY, ncols=2,
    )
    fig.suptitle(path.name, x=0.01, ha="left", fontsize=11, color=TEXT_PRIMARY)

    if save is not None:
        fig.savefig(save, dpi=150, facecolor="#ffffff")
        plt.close(fig)
        return save
    plt.show()
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description="Plot and summarize a HeartBridge IMU log (Logs/imu_*.csv).")
    parser.add_argument("csv", nargs="?", type=Path, help="IMU log to read (default: the newest Logs/imu_*.csv)")
    parser.add_argument("--start", type=float, help="only from this many seconds after the first read")
    parser.add_argument("--end", type=float, help="only up to this many seconds after the first read")
    parser.add_argument("--save", type=Path, help="save the plot to this PNG instead of opening a window")
    parser.add_argument("--summary", action="store_true", help="print the summary only, no plot")
    args = parser.parse_args()

    path: Path = args.csv or newest_log()
    rows, skipped = load(path)
    rows = [row for row in rows
            if (args.start is None or row.t >= args.start) and (args.end is None or row.t <= args.end)]
    if not rows:
        print(f"{path.name}: no IMU reads" + (" in that time range" if args.start or args.end else ""))
        return 1

    print(summarize(path, rows, skipped))
    if args.summary:
        return 0

    try:
        saved = plot(path, rows, args.save)
    except ImportError:
        print("\nPlotting needs matplotlib: pip install -r requirements-dev.txt", file=sys.stderr)
        return 1
    if saved is not None:
        print(f"\nPlot saved to {saved}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
