#!/usr/bin/env python3
"""2D picture of a still scene from survey-mode sweeps (3 deg steps, 51 samples) recorded in the CSV files.

  python3 scripts/survey_map.py --list pc/data/radar_raw_*.csv           # sessions and sweep counts
  python3 scripts/survey_map.py pc/data/radar_raw_20261204-170000.csv     # newest session, all sweeps
  python3 scripts/survey_map.py FILE.csv --skip 2 --count 10 --mark 0.60,0.35,pole --out pc/data/scene1

Input: the PC CSV (obstacle_monitor radar_raw_*.csv) or the board CSV (radar_node csv_path). Output:
  PREFIX.png       three panels, forward = up, left = left (like RViz): (a) every valid sample of every sweep and
                   the per-direction median; (b) regions of constant depth (RCD): neighbouring directions with
                   the same median distance merged into one reflector placed at the centre direction;
                   (c) occupancy grid: each reading marks its echo cone free up to the distance and occupied on
                   the arc at the distance; many sweeps and directions sharpen the arcs (log-odds).
  PREFIX.txt       numbers: valid rate, spread per direction, RCD list, distances to --mark points.
  PREFIX_map.pgm/.yaml  the grid in ROS map_server format (frame radar_link).
Limits (HC-SR04): one nearest echo per ping from a 15-30 deg cone; flat surfaces at an angle reflect the
sound away and stay invisible; corners can give echoes from farther than the real surface.
"""
import argparse
import csv
import math
import os
import sys
import warnings
from collections import OrderedDict, defaultdict

import numpy as np


def load_sweeps(paths):
    """{session: OrderedDict(scan_id: {angle_deg: distance_m or None})} from PC or board CSV files."""
    sessions = defaultdict(OrderedDict)
    for path in paths:
        with open(path, newline="", encoding="utf-8") as stream:
            reader = csv.DictReader(stream)
            needed = {"scan_id", "angle_deg", "distance_mm", "valid"}
            if not reader.fieldnames or not needed <= set(reader.fieldnames):
                raise SystemExit(f"{path}: not a radar CSV (needs columns {', '.join(sorted(needed))})")
            for row in reader:
                session = row.get("session_id") or f"board-csv:{os.path.basename(path)}"
                sweep = sessions[session].setdefault(row["scan_id"], {})
                valid = row["valid"].strip() == "1" and row["distance_mm"].strip() not in ("", "0")
                sweep[float(row["angle_deg"])] = float(row["distance_mm"]) / 1000.0 if valid else None
    return sessions


def pick_session(sessions, wanted):
    if wanted:
        if wanted not in sessions:
            raise SystemExit(f"session {wanted!r} not found; use --list")
        return wanted
    return list(sessions)[-1]


def select_sweeps(sweeps, skip, count):
    """Complete sweeps of the most common geometry, after --skip, at most --count."""
    shapes = defaultdict(int)
    for sweep in sweeps.values():
        shapes[tuple(sorted(sweep))] += 1
    angles = max(shapes, key=shapes.get)
    chosen = [sweep for sweep in sweeps.values() if tuple(sorted(sweep)) == angles][skip:]
    if count:
        chosen = chosen[:count]
    if not chosen:
        raise SystemExit("no complete sweep left after --skip/--count")
    data = np.array([[s[a] if s[a] is not None else np.nan for a in angles] for s in chosen], dtype=float)
    return np.array(angles), data


def find_rcds(angles, median, tolerance):
    """Runs of >= 2 neighbouring directions whose median distance changes by <= tolerance (or 3 %)."""
    rcds, run = [], []
    for i, r in enumerate(median):
        if not np.isnan(r) and run and abs(r - median[run[-1]]) <= max(tolerance, 0.03 * r):
            run.append(i)
            continue
        if len(run) >= 2:
            rcds.append(run)
        run = [] if np.isnan(r) else [i]
    if len(run) >= 2:
        rcds.append(run)
    result = []
    for run in rcds:
        first, last = angles[run[0]], angles[run[-1]]
        r = float(np.median(median[run]))
        centre = (first + last) / 2.0
        result.append({"centre_deg": centre, "range_m": r, "from_deg": first, "to_deg": last,
                       "width_deg": last - first, "x": r * math.cos(math.radians(centre)),
                       "y": r * math.sin(math.radians(centre))})
    return result


def contour(angles, ranges, break_m):
    """x, y of the line through neighbouring valid directions; NaN breaks it at invalid directions and at
    jumps larger than break_m (or 15 %), so a near object is not joined to the wall behind it."""
    xs, ys, previous = [], [], None
    for angle, r in zip(angles, ranges):
        if np.isnan(r) or (previous is not None and abs(r - previous) > max(break_m, 0.15 * min(r, previous))):
            xs.append(np.nan)
            ys.append(np.nan)
        if not np.isnan(r):
            xs.append(r * math.cos(math.radians(angle)))
            ys.append(r * math.sin(math.radians(angle)))
        previous = None if np.isnan(r) else r
    return np.array(xs), np.array(ys)


def occupancy(angles, data, beam_deg, cell, range_max):
    """Log-odds grid, axis 0 = x ascending (forward), axis 1 = y descending (left first)."""
    xs = np.arange(-0.1, range_max + 0.1 + 1e-9, cell)
    ys = np.arange(range_max + 0.1, -range_max - 0.1 - 1e-9, -cell)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    rho, phi = np.hypot(gx, gy), np.degrees(np.arctan2(gy, gx))
    half, eps = beam_deg / 2.0, max(1.5 * cell, 0.02)
    logodds = np.zeros_like(rho)
    for sweep in data:
        for angle, r in zip(angles, sweep):
            if np.isnan(r):
                continue
            cone = np.abs((phi - angle + 180.0) % 360.0 - 180.0) <= half
            logodds[cone & (rho < r - eps)] -= 0.4
            logodds[cone & (np.abs(rho - r) <= eps)] += 0.9
    np.clip(logodds, -4.0, 4.0, out=logodds)
    return xs, ys, 1.0 - 1.0 / (1.0 + np.exp(logodds))


def to_plot(x, y):
    """radar_link (x forward, y left) -> plot (right, up) with forward up and left on the left, as in RViz."""
    return -np.asarray(y), np.asarray(x)


def draw_frame(ax, angles, range_max, title):
    for r in np.arange(0.5, range_max + 1e-9, 0.5):
        t = np.radians(np.linspace(angles[0], angles[-1], 90))
        ax.plot(*to_plot(r * np.cos(t), r * np.sin(t)), color="0.8", lw=0.6, zorder=0)
        ax.annotate(f"{r:.1f} m", to_plot(r * math.cos(math.radians(angles[0])), r * math.sin(math.radians(angles[0]))),
                    fontsize=7, color="0.5")
    for a in (angles[0], 0.0, angles[-1]):
        ax.plot(*to_plot([0, range_max * math.cos(math.radians(a))], [0, range_max * math.sin(math.radians(a))]),
                color="0.85", lw=0.6, zorder=0)
    ax.plot(0, 0, marker="s", color="tab:blue", ms=6)
    ax.set_aspect("equal")
    ax.set_xlim(-range_max - 0.1, range_max + 0.1)
    ax.set_ylim(-0.15, range_max + 0.15)
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("left  <-  lateral (m)  ->  right", fontsize=8)
    ax.tick_params(labelsize=7)


def draw_marks(ax, marks):
    for x, y, label in marks:
        px, py = to_plot(x, y)
        ax.plot(px, py, marker="x", color="red", ms=8, mew=2, zorder=5)
        ax.annotate(label, (px, py), textcoords="offset points", xytext=(5, 5), fontsize=7, color="red")


def parse_mark(text):
    parts = text.split(",")
    if len(parts) not in (2, 3):
        raise argparse.ArgumentTypeError("use X,Y or X,Y,LABEL (metres, radar_link: x forward, y left)")
    return float(parts[0]), float(parts[1]), parts[2] if len(parts) == 3 else ""


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("csv", nargs="+", help="radar_raw_*.csv (PC) or the board csv")
    parser.add_argument("--list", action="store_true", help="list sessions and sweep counts, then exit")
    parser.add_argument("--session", help="session_id (default: the last one in the files)")
    parser.add_argument("--skip", type=int, default=0, help="ignore the first N sweeps (scene being set up)")
    parser.add_argument("--count", type=int, default=0, help="use at most N sweeps after --skip (0 = all)")
    parser.add_argument("--every", type=int, default=1,
                        help="keep every N-th direction (3 deg data: 2 -> 6 deg, 3 -> 9 deg, 5 -> 15 deg)")
    parser.add_argument("--beam-deg", type=float, default=25.0, help="echo cone width for the grid")
    parser.add_argument("--cell", type=float, default=0.02, help="grid cell size (m)")
    parser.add_argument("--range-max", type=float, default=2.0)
    parser.add_argument("--rcd-tol", type=float, default=0.03, help="RCD distance tolerance (m)")
    parser.add_argument("--break-m", type=float, default=0.15,
                        help="the contour line is broken where neighbours differ by more (or 15 %%)")
    parser.add_argument("--mark", type=parse_mark, action="append", default=[],
                        help="known object X,Y[,LABEL] in metres (x forward, y left), repeatable")
    parser.add_argument("--out", help="output prefix (default: next to the first CSV)")
    args = parser.parse_args()

    sessions = load_sweeps(args.csv)
    if not sessions:
        raise SystemExit("no rows")
    if args.list:
        for name, sweeps in sessions.items():
            sizes = defaultdict(int)
            for sweep in sweeps.values():
                sizes[len(sweep)] += 1
            shape = ", ".join(f"{n} x {k} samples" for k, n in sorted(sizes.items()))
            print(f"{name}: {shape}")
        return

    session = pick_session(sessions, args.session)
    angles, data = select_sweeps(sessions[session], args.skip, args.count)
    if args.every > 1:  # e.g. 3 deg data, --every 5: what a 15 deg scan would have measured
        centre = int(np.argmin(np.abs(angles)))  # keep the straight-ahead direction
        keep = np.arange(centre % args.every, len(angles), args.every)
        angles, data = angles[keep], data[:, keep]
    step = float(np.median(np.diff(angles))) if len(angles) > 1 else 0.0
    valid = ~np.isnan(data)
    with warnings.catch_warnings():  # directions without any echo give NaN, which is what we want
        warnings.simplefilter("ignore", RuntimeWarning)
        median = np.nanmedian(data, axis=0)
        spread = np.nanpercentile(data, 75, axis=0) - np.nanpercentile(data, 25, axis=0)
    rcds = find_rcds(angles, median, args.rcd_tol)
    xs, ys, prob = occupancy(angles, data, args.beam_deg, args.cell, args.range_max)

    prefix = args.out or os.path.join(os.path.dirname(os.path.abspath(args.csv[0])),
                                      f"survey_{session.replace(':', '_').replace('/', '_')}")
    os.makedirs(os.path.dirname(os.path.abspath(prefix)) or ".", exist_ok=True)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(18, 4.9))
    title = (f"{session}  |  {data.shape[0]} sweeps x {len(angles)} directions ({step:g} deg)  |  "
             f"valid {100.0 * valid.mean():.0f} %")
    fig.suptitle(title, fontsize=11)
    t = np.radians(angles)
    line_x, line_y = contour(angles, median, args.break_m)

    ax = axes[0]
    draw_frame(ax, angles, args.range_max, "(a) all valid samples + median contour")
    for sweep in data:
        ok = ~np.isnan(sweep)
        ax.scatter(*to_plot(sweep[ok] * np.cos(t[ok]), sweep[ok] * np.sin(t[ok])), s=6, color="tab:cyan",
                   alpha=0.35, linewidths=0)
    ax.plot(*to_plot(line_x, line_y), color="tab:blue", lw=1.2, marker="o", ms=2.5)
    draw_marks(ax, args.mark)

    ax = axes[1]
    draw_frame(ax, angles, args.range_max, f"(b) regions of constant depth (tol {args.rcd_tol:g} m / 3 %)")
    ax.plot(*to_plot(line_x, line_y), color="0.75", lw=0.8)
    for rcd in rcds:
        arc = np.radians(np.linspace(rcd["from_deg"], rcd["to_deg"], 20))
        ax.plot(*to_plot(rcd["range_m"] * np.cos(arc), rcd["range_m"] * np.sin(arc)), color="tab:orange", lw=3)
        px, py = to_plot(rcd["x"], rcd["y"])
        ax.plot(px, py, marker="o", color="tab:red", ms=5)
        ax.annotate(f"{rcd['range_m']:.2f} m @ {rcd['centre_deg']:+.0f}", (px, py), textcoords="offset points",
                    xytext=(4, -10), fontsize=7)
    draw_marks(ax, args.mark)

    ax = axes[2]
    draw_frame(ax, angles, args.range_max, f"(c) occupancy grid (beam {args.beam_deg:g} deg, cell {args.cell:g} m)")
    # rows = x (forward, up), columns = y descending (left on the left)
    ax.imshow(prob, origin="lower", cmap="gray_r", vmin=0.0, vmax=1.0, interpolation="nearest",
              extent=[-ys[0] - args.cell / 2, -ys[-1] + args.cell / 2, xs[0] - args.cell / 2, xs[-1] + args.cell / 2],
              zorder=1)
    draw_marks(ax, args.mark)
    fig.tight_layout()
    fig.savefig(prefix + ".png", dpi=110)
    plt.close(fig)

    occupied = prob > 0.65
    image = np.where(occupied, 0, np.where(prob < 0.25, 254, 205)).astype(np.uint8).T  # rows: y descending
    with open(prefix + "_map.pgm", "wb") as stream:
        stream.write(f"P5\n{image.shape[1]} {image.shape[0]}\n255\n".encode())
        stream.write(image.tobytes())
    with open(prefix + "_map.yaml", "w", encoding="utf-8") as stream:
        stream.write(f"image: {os.path.basename(prefix)}_map.pgm\nmode: trinary\nresolution: {args.cell}\n"
                     f"origin: [{xs[0] - args.cell / 2:.3f}, {ys[-1] - args.cell / 2:.3f}, 0.0]\n"
                     "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n# frame: radar_link\n")

    lines = [title, f"files: {', '.join(args.csv)}", ""]
    lines.append("direction  valid  median_m  spread_m (IQR)")
    for a, v, m, s in zip(angles, valid.mean(axis=0), median, spread):
        lines.append(f"{a:+6.0f}    {100 * v:4.0f} %  {'' if np.isnan(m) else f'{m:7.3f}':>8}  "
                     f"{'' if np.isnan(s) else f'{s:7.3f}':>8}")
    lines += ["", "regions of constant depth (centre direction = estimated reflector direction):"]
    for rcd in rcds:
        lines.append(f"  {rcd['range_m']:.3f} m @ {rcd['centre_deg']:+6.1f} deg  (from {rcd['from_deg']:+.0f} to "
                     f"{rcd['to_deg']:+.0f}, width {rcd['width_deg']:.0f} deg)  x {rcd['x']:+.3f} y {rcd['y']:+.3f}")
    if args.mark:
        lines += ["", "known objects -> nearest RCD centre and nearest occupied cell:"]
        occ_x, occ_y = np.meshgrid(xs, ys, indexing="ij")
        for x, y, label in args.mark:
            near = min(rcds, key=lambda r: math.hypot(r["x"] - x, r["y"] - y)) if rcds else None
            rcd_text = (f"RCD {math.hypot(near['x'] - x, near['y'] - y):.3f} m away "
                        f"({near['range_m']:.2f} m @ {near['centre_deg']:+.0f})") if near else "no RCD"
            if occupied.any():
                d = np.hypot(occ_x[occupied] - x, occ_y[occupied] - y).min()
                cell_text = f"occupied cell {d:.3f} m away"
            else:
                cell_text = "no occupied cell"
            lines.append(f"  {label or f'({x}, {y})'}: {rcd_text}; {cell_text}")
    lines += ["", f"outputs: {prefix}.png, {prefix}_map.pgm/.yaml"]
    with open(prefix + ".txt", "w", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    try:
        main()
    except BrokenPipeError:
        sys.exit(1)
