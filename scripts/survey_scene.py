#!/usr/bin/env python3
"""Synthetic survey-mode scans of a known 2D scene, as a .urs.txt file for mcu_sim_survey (3 deg, 51 samples).

  python3 scripts/survey_scene.py > scene.urs.txt                  # default room, 8 sweeps
  python3 scripts/survey_scene.py --sweeps 12 --seed 2 --beam-deg 25 > scene.urs.txt

Purpose: check the survey pipeline (mcu_sim_survey -> radar_node -> obstacle_monitor CSV) and
scripts/survey_map.py against a known ground truth without hardware. The echo model is deliberately simple
and is NOT a calibrated HC-SR04 model:
  * the beam is a cone of --beam-deg (full width), traced with sub-rays every 0.5 deg;
  * a sub-ray sees the first surface it hits; flat faces and the pole echo back only if the incidence angle
    (ray vs. surface normal) is below --specular-deg; box corners echo weakly from any direction;
  * echo strength falls off towards the cone edge; the reading is the nearest accepted echo;
  * Gaussian range noise (--noise-mm) and random dropouts (--dropout); no echo or > 2 m -> invalid.
The header lists the objects; pass them to survey_map.py with --mark to overlay the ground truth.
Coordinates are radar_link: x forward, y left, angles counter-clockwise (+ = left).
"""
import argparse
import math
import random
import sys

STEP_DEG, START_DEG, COUNT = 3, -75, 51
PING_MS, RETURN_MS = 85, 450          # sketch timing: kPingIntervalMs, kReturnMs
MIN_MM, MAX_MM = 20, 2000


def scene_room():
    """Front wall 1.6 m ahead, left wall 1.1 m to the left, a 3 cm pole and a 0.3 m box turned to the sensor."""
    walls = [("front wall", (1.6, -1.3), (1.6, 1.3)), ("left wall", (0.0, 1.1), (1.6, 1.1))]
    phi, dist, half = math.radians(-30), 0.95, 0.15       # box centre at 0.95 m, -30 deg, front face to sensor
    cx, cy = dist * math.cos(phi), dist * math.sin(phi)
    ux, uy = math.cos(phi), math.sin(phi)                 # local x: away from the sensor
    vx, vy = -uy, ux
    corners = [(cx + sx * half * ux + sy * half * vx, cy + sx * half * uy + sy * half * vy)
               for sx, sy in ((-1, -1), (-1, 1), (1, 1), (1, -1))]
    segments = walls + [("box", corners[i], corners[(i + 1) % 4]) for i in range(4)]
    circles = [("pole", (0.6, 0.35), 0.03, "specular")] + [("box corner", c, 0.01, "diffuse") for c in corners]
    face = dist - half
    marks = [("pole", 0.6, 0.35), ("box face", face * math.cos(phi), face * math.sin(phi)),
             ("front wall", 1.6, 0.0), ("left wall", 0.3, 1.1)]
    return segments, circles, marks


def hit_segment(dx, dy, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]
    det = -dx * ey + ex * dy
    if abs(det) < 1e-12:
        return None
    t = (-a[0] * ey + ex * a[1]) / det
    u = (dx * a[1] - a[0] * dy) / det
    if t <= 1e-9 or u < 0.0 or u > 1.0:
        return None
    nx, ny = -ey, ex
    norm = math.hypot(nx, ny)
    nx, ny = nx / norm, ny / norm
    if nx * dx + ny * dy > 0:                             # the side facing the sensor
        nx, ny = -nx, -ny
    return t, nx, ny


def hit_circle(dx, dy, centre, radius):
    b = dx * centre[0] + dy * centre[1]
    disc = b * b - (centre[0] ** 2 + centre[1] ** 2) + radius * radius
    if disc < 0:
        return None
    t = b - math.sqrt(disc)
    if t <= 1e-9:
        return None
    return t, (t * dx - centre[0]) / radius, (t * dy - centre[1]) / radius


def reading_mm(axis_deg, scene, args, rng):
    segments, circles, _ = scene
    half = args.beam_deg / 2.0
    best = None
    offset = -half
    while offset <= half + 1e-9:
        a = math.radians(axis_deg + offset)
        dx, dy = math.cos(a), math.sin(a)
        first = None                                      # (t, nx, ny, kind) of the first surface on the sub-ray
        for _, p, q in segments:
            hit = hit_segment(dx, dy, p, q)
            if hit and (first is None or hit[0] < first[0]):
                first = hit + ("specular",)
        for _, centre, radius, kind in circles:
            hit = hit_circle(dx, dy, centre, radius)
            if hit and (first is None or hit[0] < first[0]):
                first = hit + (kind,)
        if first:
            t, nx, ny, kind = first
            incidence = math.degrees(math.acos(max(-1.0, min(1.0, -(nx * dx + ny * dy)))))
            gain = max(0.0, 1.0 - (offset / half) ** 2)
            reflect = 0.45 if kind == "diffuse" else max(0.0, 1.0 - incidence / args.specular_deg)
            if gain * reflect >= args.threshold and (best is None or t < best):
                best = t
        offset += 0.5
    if best is None or rng.random() < args.dropout:
        return None
    mm = int(round(best * 1000.0 + rng.gauss(0.0, args.noise_mm)))
    return mm if MIN_MM <= mm <= MAX_MM else None


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--sweeps", type=int, default=8)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--beam-deg", type=float, default=25.0, help="full echo cone width")
    parser.add_argument("--specular-deg", type=float, default=20.0, help="largest echoing incidence angle")
    parser.add_argument("--threshold", type=float, default=0.25, help="minimum gain x reflectivity")
    parser.add_argument("--noise-mm", type=float, default=4.0)
    parser.add_argument("--dropout", type=float, default=0.02)
    args = parser.parse_args()
    if args.sweeps < 1 or not 2.0 <= args.beam_deg <= 60.0:
        parser.error("--sweeps >= 1 and --beam-deg 2..60")

    rng = random.Random(args.seed)
    scene = scene_room()
    sweep_ms = (COUNT - 1) * PING_MS + 1
    period_ms = (COUNT - 1) * PING_MS + RETURN_MS
    out = sys.stdout
    out.write("# SYNTHETIC survey scene (scripts/survey_scene.py), NOT sensor data. 3 deg x 51 samples.\n")
    out.write(f"# model: beam {args.beam_deg:g} deg, specular {args.specular_deg:g} deg, threshold "
              f"{args.threshold:g}, noise {args.noise_mm:g} mm, dropout {args.dropout:g}, seed {args.seed}\n")
    marks = " ".join(f"--mark {x:.3f},{y:.3f},{name.replace(' ', '_')}" for name, x, y in scene[2])
    out.write(f"# ground truth (radar_link x forward, y left): {marks}\n")
    out.write("# period_ms sweep_ms then per sample: status distance_mm offset_ms (status 0 = valid)\n")
    for _ in range(args.sweeps):
        fields = [str(period_ms), str(sweep_ms)]
        for i in range(COUNT):
            mm = reading_mm(START_DEG + i * STEP_DEG, scene, args, rng)
            fields += ["0", str(mm), str(i * PING_MS)] if mm is not None else ["1", "0", str(i * PING_MS)]
        out.write(" ".join(fields) + "\n")


if __name__ == "__main__":
    main()
