#!/usr/bin/env python3
"""Plot and summarize an IMU log written by src/sensing.py (Logs/imu_<timestamp>.csv, one per run of src/main.py).

Every IMU read during zeroing, compressions and pause is one row (see sensing.IMU_LOG_COLUMNS). This prints a summary
(rate, gaps, repeated samples, tilt check failures and shoves, and tilt, shove and accelerometer statistics per mode,
for choosing the tilt and shove checks' limits) and plots against time: the accelerometer along each device axis, the
tilt since the frame was placed, the shove, and the plunger position. Logs from before the tilt check (no dev_* or
tilt_* columns) plot the IMU's own axes instead, and logs from before the shove check have no shove. Logs from when tilt
was logged along device_x and device_z (tilt_x_deg, tilt_z_deg) show the two combined into one angle.

Usage, from the "Raspberry Pi code" folder:
    python scripts/plot_imu_log.py                         # newest Logs/imu_*.csv
    python scripts/plot_imu_log.py Logs/imu_<timestamp>.csv
    python scripts/plot_imu_log.py --start 30 --end 45     # only 30-45 s after the first read
    python scripts/plot_imu_log.py --tilt-limit 5          # mark 5 deg on the tilt panel
    python scripts/plot_imu_log.py --shove-limit 1.5       # mark +-1.5 m/s^2 on the shove panel
    python scripts/plot_imu_log.py --save run.png          # write a PNG instead of opening a window
    python scripts/plot_imu_log.py --summary               # summary only, no plot

The summary needs only the standard library, so it runs on the Pi as is. Plotting needs matplotlib
(pip install -r requirements-dev.txt). With no display (e.g. over SSH), the plot is saved as a PNG next to the CSV.
"""
import argparse
import csv
import io
import math
import os
import statistics
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

LOG_DIR: Path = Path(__file__).resolve().parent.parent / "Logs"

LOOP_TICK_SEC: float = 0.02  # main.py's tick. While logging, rows come one per tick
GAP_SEC: float = 2 * LOOP_TICK_SEC  # a longer wait between rows in the same segment counts as a gap
SEGMENT_BREAK_SEC: float = 0.5  # a longer wait between rows starts a new segment (and breaks the plotted line)
LABEL_MIN_FRACTION: float = 0.04  # mode names are only drawn over segments at least this wide a fraction of the plot
SHOVE_MERGE_SEC: float = 0.3  # failing stretches closer than this are one shove (push and stop)

# Reference data-viz palette, light mode. x, y and z are categorical slots 1-3, which validate as a set; each panel
# also names its axis, so identity never rests on color alone. Color follows the axis: the shove along device_x has
# device_x's color. The tilt is in no one direction, so like the plunger position it's drawn in ink. Tilt check failures use
# the status "critical" color and shoves "warning", each in its own labeled lane
AXIS_COLORS: dict[str, str] = {"ax": "#257de0", "ay": "#f47230", "az": "#00b894",
                               "dev_x": "#257de0", "dev_y": "#f47230", "dev_z": "#00b894",
                               "shove_x": "#257de0", "shove_z": "#00b894"}
LIMIT_COLOR: str = "#898989"  # the --tilt-limit and --shove-limit reference lines
MOTOR_COLOR: str = "#191919"
TILT_COLOR: str = "#191919"
TILT_FAIL_COLOR: str = "#dc3c3d"
SHOVE_COLOR: str = "#fbb315"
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
    tilt_fail: bool
    tilt_wait: bool  # no tilt yet, the baseline was being taken
    kneel_enforced: bool
    ax: float
    ay: float
    az: float
    dev_x: float | None  # the reading in device axes. None in logs from before the tilt check
    dev_y: float | None
    dev_z: float | None
    tilt: float | None  # degrees since the baseline, in any direction. None while it was taken, and in older logs
    shove_fail: bool  # the shove check's verdict, False in logs from before it
    shove_x: float | None  # m/s^2. None while the tilt baseline was taken, and in older logs
    shove_z: float | None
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


def _optional_float(text: str | None) -> float | None:
    """A column that can be blank, or missing from older logs."""
    return float(text) if text is not None and text.strip() else None


def _negated(text: str | None) -> str | None:
    """A CSV number with its sign flipped, keeping blanks (and anything unreadable) as they are."""
    try:
        return repr(-float(text)) if text else text
    except ValueError:
        return text


def _tilt_from(record: dict) -> float | None:
    """The tilt_deg column. Logs from when tilt was logged along device_x and device_z have hypot(tilt_x_deg,
    tilt_z_deg) instead, close to the angle in any direction (exact for a lean along one axis from a level start)."""
    if "tilt_deg" in record:
        return _optional_float(record["tilt_deg"])
    tilt_x, tilt_z = _optional_float(record.get("tilt_x_deg")), _optional_float(record.get("tilt_z_deg"))
    return None if tilt_x is None or tilt_z is None else math.hypot(tilt_x, tilt_z)


def load(path: Path) -> tuple[list[Row], int, int, bool]:
    """Read the log. Logs from before the device axes were renamed (tilt_y_deg and shove_y_mps2 columns, with dev_y
    across to the left and dev_z up) are turned into the current axes: device_y up, device_z across to the right.

    Returns:
        tuple[list[Row], int, int, bool]: Its rows, how many rows were skipped as malformed (e.g. a last line cut off by
        a power cut), how many NUL bytes were removed (a power cut can leave NULs where the end of the file never
        reached the SD card), and whether it had the old axis names
    """
    raw: bytes = path.read_bytes()
    nul_bytes: int = raw.count(b"\x00")
    text: str = raw.replace(b"\x00", b"").decode("utf-8", errors="replace")
    rows: list[Row] = []
    skipped = 0
    t0: float | None = None
    reader = csv.DictReader(io.StringIO(text, newline=""))
    old_axes: bool = "tilt_y_deg" in (reader.fieldnames or [])
    for record in reader:
        if old_axes:
            # Old dev_y pointed left and dev_z up; now dev_y is up and dev_z points right
            record["dev_y"], record["dev_z"] = record.get("dev_z"), _negated(record.get("dev_y"))
            record["tilt_z_deg"] = _negated(record.get("tilt_y_deg"))
            record["shove_z_mps2"] = _negated(record.get("shove_y_mps2"))
        tilt_check = record.get("tilt_check", record.get("kneel_check"))  # older logs named it kneel_check
        try:
            t_mono = float(record["t_mono"])
            if t0 is None:
                t0 = t_mono
            rows.append(Row(
                t=t_mono - t0,
                t_unix=float(record["t_unix"]),
                mode=record["mode"],
                tilt_fail=tilt_check == "fail",
                tilt_wait=tilt_check == "wait",
                kneel_enforced=record["kneel_enforced"] == "1",
                ax=float(record["ax"]),
                ay=float(record["ay"]),
                az=float(record["az"]),
                dev_x=_optional_float(record.get("dev_x")),
                dev_y=_optional_float(record.get("dev_y")),
                dev_z=_optional_float(record.get("dev_z")),
                tilt=_tilt_from(record),
                shove_fail=record.get("shove_check") == "fail",
                shove_x=_optional_float(record.get("shove_x_mps2")),
                shove_z=_optional_float(record.get("shove_z_mps2")),
                motor_pos_m=_optional_float(record["motor_pos_m"]),
                motor_iq_a=_optional_float(record["motor_iq_a"]),
            ))
        except (KeyError, TypeError, ValueError):
            skipped += 1
    return rows, skipped, nul_bytes, old_axes


def split_segments(rows: list[Row]) -> list[list[Row]]:
    """Runs of rows in one mode with no wait longer than SEGMENT_BREAK_SEC between them."""
    segments: list[list[Row]] = []
    for row in rows:
        if segments and row.mode == segments[-1][-1].mode and row.t - segments[-1][-1].t <= SEGMENT_BREAK_SEC:
            segments[-1].append(row)
        else:
            segments.append([row])
    return segments


def fail_spans(segment: list[Row], field: str = "tilt_fail") -> list[tuple[float, float]]:
    """(start, end) times of each stretch of rows with field (tilt_fail or shove_fail) set in a segment. A single
    failing row spans one tick."""
    spans: list[tuple[float, float]] = []
    start: float | None = None
    for previous, row in zip([None, *segment], segment):
        if getattr(row, field) and start is None:
            start = row.t
        elif not getattr(row, field) and start is not None:
            spans.append((start, max(previous.t, start + LOOP_TICK_SEC) if previous else start + LOOP_TICK_SEC))
            start = None
    if start is not None:
        spans.append((start, max(segment[-1].t, start + LOOP_TICK_SEC)))
    return spans


def shove_spans(segments: list[list[Row]]) -> list[tuple[float, float]]:
    """(start, end) times of each shove: failing stretches less than SHOVE_MERGE_SEC apart are one shove, since a push
    and its stop read opposite ways with a pass or two between."""
    shoves: list[tuple[float, float]] = []
    for segment in segments:
        for start, end in fail_spans(segment, "shove_fail"):
            if shoves and start - shoves[-1][1] < SHOVE_MERGE_SEC:
                shoves[-1] = (shoves[-1][0], end)
            else:
                shoves.append((start, end))
    return shoves


def has_shove(rows: list[Row]) -> bool:
    """Whether the log has the shove check (logs from before it don't)."""
    return any(row.shove_x is not None for row in rows)


def _stats(values: list[float]) -> str:
    spread = statistics.stdev(values) if len(values) > 1 else 0.0
    return f"{statistics.fmean(values):8.3f} ± {spread:6.3f}  [{min(values):8.3f}, {max(values):8.3f}]"


def has_device_axes(rows: list[Row]) -> bool:
    """Whether the log has readings in device axes (logs from before the tilt check don't)."""
    return all(row.dev_x is not None for row in rows)


def summarize(path: Path, rows: list[Row], skipped: int, nul_bytes: int = 0) -> str:
    """Plain-text summary of the log."""
    segments = split_segments(rows)
    intervals = [b.t - a.t for segment in segments for a, b in zip(segment, segment[1:])]
    gaps = [interval for interval in intervals if interval > GAP_SEC]
    repeats = sum(
        (a.ax, a.ay, a.az) == (b.ax, b.ay, b.az) for segment in segments for a, b in zip(segment, segment[1:])
    )
    fail_rows = sum(row.tilt_fail for row in rows)
    tilt_spans = [span for segment in segments for span in fail_spans(segment)]
    enforced = {row.kneel_enforced for row in rows}

    lines = [
        f"{path.name}",
        f"  started      {datetime.fromtimestamp(rows[0].t_unix):%Y-%m-%d %H:%M:%S}",
        f"  rows         {len(rows)}"
        + (f"  ({skipped} malformed row{'' if skipped == 1 else 's'} skipped)" if skipped else "")
        + (f"  ({nul_bytes} NUL bytes removed: the end of the file was lost, likely in a power cut)"
           if nul_bytes else ""),
        f"  span         {rows[-1].t - rows[0].t:.1f} s, {sum(s[-1].t - s[0].t for s in segments):.1f} s of it logging",
    ]
    if intervals:
        lines.append(f"  rate         {1 / statistics.median(intervals):.1f} Hz (median interval "
                     f"{1000 * statistics.median(intervals):.0f} ms)")
        lines.append(f"  gaps         {len(gaps)} over {1000 * GAP_SEC:.0f} ms within a segment"
                     + (f", longest {1000 * max(gaps):.0f} ms" if gaps else ""))
        lines.append(f"  repeats      {repeats} rows ({100 * repeats / len(intervals):.1f}%) identical to the row "
                     f"before (usually the IMU hadn't reported a new sample yet)")
    wait_rows = sum(row.tilt_wait for row in rows)
    lines.append(f"  tilt check   {'enforced' if enforced == {True} else 'log only' if enforced == {False} else 'mixed'}"
                 f", {fail_rows} failing rows in {len(tilt_spans)} stretch{'' if len(tilt_spans) == 1 else 'es'}"
                 + (f", first at {tilt_spans[0][0]:.2f} s" if tilt_spans else "")
                 + (f". {wait_rows} rows taking the tilt baseline" if wait_rows else ""))
    if has_shove(rows):
        shoves = shove_spans(segments)
        # KNEEL_FAILURE_ENFORCED decides for both checks (kneel_enforced)
        shove_enforced = {row.kneel_enforced for row in rows}
        mode_text = "enforced" if shove_enforced == {True} else "log only" if shove_enforced == {False} else "mixed"
        lines.append(f"  shove check  {mode_text}, {len(shoves)} shove{'' if len(shoves) == 1 else 's'} past the limits"
                     + (f" ({sum(row.shove_fail for row in rows)} rows), first at {shoves[0][0]:.2f} s" if shoves else ""))

    lines.append("")
    lines.append("  segments")
    for segment in segments:
        fails = sum(row.tilt_fail for row in segment)
        shoving = sum(row.shove_fail for row in segment)
        lines.append(f"    {segment[0].t:8.2f} - {segment[-1].t:8.2f} s  {segment[0].mode:<14} {len(segment):5d} rows"
                     + (f", {fails} failing tilt check" if fails else "")
                     + (f", {shoving} past the shove limits" if shoving else ""))

    modes: list[str] = list(dict.fromkeys(row.mode for row in rows))
    if any(row.tilt is not None for row in rows):
        lines.append("")
        lines.append("  tilt by mode, degrees since the baseline in any direction: mean ± std  [min, max]")
        lines.append("  (the tilt check trips when the tilt passes the mode's limit)")
        for mode in modes:
            tilts: list[float] = [row.tilt for row in rows if row.mode == mode and row.tilt is not None]
            if tilts:
                lines.append(f"    {mode} ({len(tilts)} rows)")
                lines.append(f"      tilt    {_stats(tilts)}")

    if has_shove(rows):
        lines.append("")
        lines.append("  shove by mode, m/s^2: mean ± std  [min, max]  most |shove|")
        lines.append("  (the shove check trips when the most |shove| passes the mode's limit)")
        for mode in modes:
            shoved = [(row.shove_x, row.shove_z) for row in rows
                      if row.mode == mode and row.shove_x is not None and row.shove_z is not None]
            if not shoved:
                continue
            lines.append(f"    {mode} ({len(shoved)} rows)")
            for name, values in (("shove_x", [shove_x for shove_x, _ in shoved]),
                                 ("shove_z", [shove_z for _, shove_z in shoved])):
                lines.append(f"      {name} {_stats(values)}  {max(abs(value) for value in values):6.2f}")

    device: bool = has_device_axes(rows)
    names: tuple[str, ...] = ("dev_x", "dev_y", "dev_z") if device else ("ax", "ay", "az")
    lines.append("")
    lines.append(f"  accel by mode, m/s^2, in {'device' if device else 'IMU'} axes: mean ± std  [min, max]")
    for mode in modes:
        mode_rows = [row for row in rows if row.mode == mode]
        lines.append(f"    {mode} ({len(mode_rows)} rows)")
        for name in names:
            lines.append(f"      {name:<5}  {_stats([getattr(row, name) for row in mode_rows])}")
        lines.append(f"      |a|    {_stats([row.accel_magnitude for row in mode_rows])}")
    return "\n".join(lines)


def plot(path: Path, rows: list[Row], save: Path | None, tilt_limit: float | None = None,
         shove_limit: float | None = None) -> Path | None:
    """Plot the log, opening a window, or saving a PNG if save is given or there's no display. Returns the PNG's
    path if one was saved. tilt_limit and shove_limit, if given, are marked at plus and minus on their panels."""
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
    # Each panel: (y-axis label, [(Row field, legend label, color), ...])
    panels: list[tuple[str, list[tuple[str, str, str]]]] = []
    if has_device_axes(rows):
        panels += [
            ("Accel along device_x\n(toward end A, m/s²)", [("dev_x", "", AXIS_COLORS["dev_x"])]),
            ("Accel along device_y\n(up, m/s²)", [("dev_y", "", AXIS_COLORS["dev_y"])]),
            ("Accel along device_z\n(right of end A, m/s²)", [("dev_z", "", AXIS_COLORS["dev_z"])]),
        ]
    else:
        panels += [
            ("Accel x (m/s²)", [("ax", "", AXIS_COLORS["ax"])]),
            ("Accel y (m/s²)", [("ay", "", AXIS_COLORS["ay"])]),
            ("Accel z (m/s²)", [("az", "", AXIS_COLORS["az"])]),
        ]
    if any(row.tilt is not None for row in rows):
        panels.append(("Tilt since baseline\n(deg, any direction)", [("tilt", "", TILT_COLOR)]))
    if has_shove(rows):
        panels.append(("Shove\n(m/s²)", [("shove_x", "along device_x (+ toward end A)", AXIS_COLORS["shove_x"]),
                                          ("shove_z", "along device_z (+ right of end A)",
                                           AXIS_COLORS["shove_z"])]))
    if has_motor:
        panels.append(("Plunger position\n(m down from start)", [("motor_pos_m", "", MOTOR_COLOR)]))

    # Thin lanes on top for the tilt and shove checks, so their failures never cover data, then one panel per measure
    lanes: list[tuple[str, str, str]] = [("Tilt check\nfailing", "tilt_fail", TILT_FAIL_COLOR)]
    if has_shove(rows):
        lanes.append(("Shove\ndetected", "shove_fail", SHOVE_COLOR))
    fig, axes = plt.subplots(len(lanes) + len(panels), 1, sharex=True,
                             figsize=(12, 2.0 * len(panels) + 0.6 * len(lanes) + 0.9),
                             height_ratios=[0.3] * len(lanes) + [1] * len(panels), constrained_layout=True)
    fig.patch.set_facecolor("#ffffff")
    lane_axes, data_axes = axes[:len(lanes)], axes[len(lanes):]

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

    for lane, (lane_label, field, color) in zip(lane_axes, lanes):
        for segment in segments:
            for start, end in fail_spans(segment, field):
                lane.axvspan(start, end, ymin=0.15, ymax=0.85, color=color, lw=0, zorder=2)
        lane.set_yticks([])
        lane.set_ylabel(lane_label, color=TEXT_SECONDARY, fontsize=9, rotation=0, ha="right", va="center")

    for axis, (label, series) in zip(data_axes, panels):
        for field, series_label, color in series:
            for index, segment in enumerate(segments):
                times = [row.t for row in segment if getattr(row, field) is not None]
                values = [getattr(row, field) for row in segment if getattr(row, field) is not None]
                axis.plot(times, values, color=color, lw=1.5, solid_joinstyle="round", zorder=2,
                          label=series_label if index == 0 and series_label else None)
        # The tilt is an angle, never negative, so only its limit is marked. The shove has a sign, so plus and minus are
        limit, sign, unit = {"tilt": (tilt_limit, "", "°"), "shove_x": (shove_limit, "±", " m/s²")}.get(
            series[0][0], (None, "", ""))
        if limit is not None:
            axis.axhline(limit, color=LIMIT_COLOR, lw=0.8, ls=(0, (4, 3)), zorder=1,
                         label=f"limit {sign}{limit:g}{unit}")
            if sign:
                axis.axhline(-limit, color=LIMIT_COLOR, lw=0.8, ls=(0, (4, 3)), zorder=1)
        if len(series) > 1 or limit is not None:
            axis.legend(loc="upper left", frameon=False, fontsize=8, labelcolor=TEXT_SECONDARY, ncols=3)
        axis.set_ylabel(label, color=TEXT_SECONDARY, fontsize=9)
        axis.grid(axis="y", color=GRID_COLOR, lw=0.8)
        axis.set_axisbelow(True)

    # Mode names over the segments wide enough to hold one
    for segment in segments:
        if (segment[-1].t - segment[0].t) / span >= LABEL_MIN_FRACTION:
            lane_axes[0].text((segment[0].t + segment[-1].t) / 2, 1.08, segment[0].mode,
                              transform=lane_axes[0].get_xaxis_transform(), ha="center", va="bottom", fontsize=8,
                              color=TEXT_SECONDARY)

    axes[-1].set_xlabel("Time since first IMU read (s)", color=TEXT_SECONDARY, fontsize=9)
    axes[-1].set_xlim(rows[0].t, rows[-1].t)

    enforced = all(row.kneel_enforced for row in rows)
    handles = [
        Patch(color=LOGGED_WASH, label="Logging (mode names above)"),
        Patch(color=TILT_FAIL_COLOR, label=f"Tilt check failing ({'enforced' if enforced else 'log only'})"),
    ]
    if has_shove(rows):
        shove_enforced = all(row.kneel_enforced for row in rows)
        handles.append(Patch(color=SHOVE_COLOR,
                             label=f"Shove past the limits ({'enforced' if shove_enforced else 'log only'})"))
    fig.legend(handles=handles, loc="outside upper right", frameon=False, fontsize=8, labelcolor=TEXT_SECONDARY,
               ncols=len(handles))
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
    parser.add_argument("--tilt-limit", type=float, help="mark this many degrees on the tilt panel")
    parser.add_argument("--shove-limit", type=float, help="mark this many m/s^2, plus and minus, on the shove panel")
    parser.add_argument("--save", type=Path, help="save the plot to this PNG instead of opening a window")
    parser.add_argument("--summary", action="store_true", help="print the summary only, no plot")
    args = parser.parse_args()

    path: Path = args.csv or newest_log()
    rows, skipped, nul_bytes, old_axes = load(path)
    rows = [row for row in rows
            if (args.start is None or row.t >= args.start) and (args.end is None or row.t <= args.end)]
    if not rows:
        print(f"{path.name}: no IMU reads" + (" in that time range" if args.start or args.end else ""))
        return 1

    print(summarize(path, rows, skipped, nul_bytes))
    if old_axes:
        print("\n(This log has the old axis names. Shown in the current ones: dev_y up, dev_z and the z shove to the "
              "right of end A)")
    if args.summary:
        return 0

    try:
        saved = plot(path, rows, args.save, args.tilt_limit, args.shove_limit)
    except ImportError:
        print("\nPlotting needs matplotlib: pip install -r requirements-dev.txt", file=sys.stderr)
        return 1
    if saved is not None:
        print(f"\nPlot saved to {saved}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
