# Survey mode: a 2D picture from the ultrasonic radar (3 deg steps)

Question: how much of a still scene can a servo-swept HC-SR04 draw when it measures 51 directions (3 deg)
instead of 11 (15 deg)? The default App stays the 15 deg monitoring scan; survey mode is one line in the sketch.

## What changes

| Part | Change |
| --- | --- |
| Sketch | `radar_config.h`: `#define RADAR_STEP_DEG 15` (monitoring, 11 samples, ~1.3 s per sweep). Survey mode: `3` → 51 samples, one sweep ≈ 50 × 85 ms + 450 ms ≈ **4.7 s**. `urs_rpc.hpp` takes the step from the same macro; its slot mask is 64-bit (it was 32-bit, limit 31 samples), so 3 deg is the finest step. 3 deg build for the UNO Q: 103,188 B flash, 42,840 B RAM |
| App | for a second App next to *Radar ROS 2 Stream*, give the survey copy its own `name:` in `app.yaml` (used live: *Radar ROS 2 Survey (3 deg)*) |
| Board node | unchanged: `radar_node` reads width/step from each scan's metadata; the Docker image built for monitoring is reused |
| PC | `run_pc.sh --survey`: `scan_timeout_s` 12 s (a sweep takes 4.7 s) and RViz markers kept 10 s (the default 3 s let the dots blink out for ~1.7 s of every sweep, seen live). RViz shows 51 points per sweep and the 10-sweep trail |
| Simulation | `mcu_sim_survey` (51 samples) and `sim/survey_demo.urs.txt` (synthetic room from `scripts/survey_scene.py`): `run_pc.sh --survey --mock` |
| Analysis | `scripts/survey_map.py`: (a) all samples + median contour, (b) regions of constant depth (RCD), (c) occupancy grid; `--every N` keeps every N-th direction to compare steps from one recording (2 → 6 deg, 3 → 9 deg, 5 → 15 deg); `--mark` overlays measured object positions |

## Expectations (physics, not software)

The HC-SR04 returns one echo, the nearest, from a cone of roughly 15–30 deg. A finer step does not narrow that
cone: a small object appears as an arc as wide as the cone, at its true distance. Flat surfaces echo only when
hit nearly head-on (a wall at 30–45 deg to the beam disappears); corners can echo from farther than the real surface.
The picture is therefore "the nearest surfaces that face the sensor", from one viewpoint. The RCD centre and the
occupancy grid (many overlapping cones) recover the direction better than single samples.

Checked on synthetic data (`survey_demo.urs.txt`, 25 deg model beam, 20 sweeps through mcu_sim_survey →
radar_node → obstacle_monitor CSV): box face, pole, front wall and side wall have an occupied cell within 1 cm of
the true position; RCD centres lie within 0.1–4 cm, except the front wall (13 cm: the box hides one side of the
wall, so the run of equal distances is not centred on the wall's normal). With `--every 5` (15 deg) the pole falls
to a single direction and drops out of the RCD list, while the grid still marks it.

## Live result (2026-12-07, UNO Q)

App *Radar ROS 2 Survey (3 deg)* (sketch with `RADAR_STEP_DEG 3`), board `radar_node` in Docker, PC
`run_pc.sh --survey` over Wi-Fi DDS (domain 0, SUBNET).

| Check | Result |
| --- | --- |
| `board_ros2.sh check-firmware` | `Firmware RPC OK: 150 deg / 3 deg / 51 samples` |
| Scans received on the PC (session `board-20261207T044714Z`) | 459 in 36 min, every one with 51 samples, link CONNECTED throughout |
| Sweep period | median 4.74 s, largest gap 4.76 s (no sweep lost) |
| Valid samples | 95.6 % |
| RViz2 | 51 points per sweep after the marker-lifetime fix: `evidence/survey/rviz_survey_live.png` |
| Picture of the desk area (20 sweeps) | `evidence/survey/survey_live.png` + `survey_live.txt`: walls/furniture as arcs at 0.5–1.5 m |

The live scene was an ordinary desk area; object positions were **not** tape-measured, so the live picture shows
what the method draws, not an accuracy figure. The accuracy figures above come from the synthetic scene.

Board-side issues met on the way (not in the code): App Lab link errors from a half-built core cache when the
board's disk was 96 % full (fixed by freeing Docker build cache and deleting the App's `.cache`); `board/data`
created as root by a direct `docker compose run` (use `board_ros2.sh`, which creates it as the user).

## Procedure

1. **Deploy** as a second App (the monitoring App stays as it is): copy the repository to
   `~/ArduinoApps/radar-ros2-survey` on the UNO Q, then in that copy set `#define RADAR_STEP_DEG 3` in
   `sketch/radar_config.h` and a different `name:` in `app.yaml`.
2. **Run** the survey App in App Lab (flashes the 3 deg sketch). The servo steps in small 3 deg moves,
   ~4.7 s per sweep. If App Lab fails with `undefined reference` link errors, check `df -h /` and delete
   `~/ArduinoApps/radar-ros2-survey/.cache`, then Run again.
3. **Board**, from `~/ArduinoApps/radar-ros2-survey`, one command at a time:
   ```bash
   bash scripts/board_ros2.sh check-firmware   # expect: Firmware RPC OK: 150 deg / 3 deg / 51 samples
   bash scripts/board_ros2.sh run --ros-args -p csv_path:=/data/survey.csv
   ```
   The board CSV lands in `board/data/survey.csv` of that App folder.
4. **PC**: `bash scripts/run_pc.sh --survey` (RViz2: 51 points per sweep; CSV in `pc/data/`).
5. **Scenes**: keep each still for at least 8 sweeps (~40 s), stay out of the fan, note the clock time. Measure object
   positions from the sensor with a tape: x = forward, y = left (m).
   - S0 reference: the empty measuring area.
   - S1 box (~30 cm) facing the sensor, ~0.8 m, ~30 deg right.
   - S2 thin pole or bottle (≤ 5 cm), ~0.6 m, ~30 deg left.
   - S3 flat board/wall ~1.2 m ahead, first square to the sensor, then turned 30 deg and 45 deg.
6. **Analysis** (PC):
   ```bash
   python3 scripts/survey_map.py --list pc/data/radar_raw_*.csv
   python3 scripts/survey_map.py pc/data/radar_raw_<time>.csv --session <session> --skip 1 --count 8 \
       --mark 0.69,-0.40,box --mark 0.52,0.30,pole --out pc/data/survey_s1
   python3 scripts/survey_map.py pc/data/radar_raw_<time>.csv --session <session> --skip 1 --count 8 --every 5 \
       --out pc/data/survey_s1_15deg
   ```
   Recordings of different scenes in one session: select them with `--skip`/`--count` (sweeps in time order).
7. **Evaluate** per object: distance between the marked position and the nearest RCD centre / occupied cell;
   valid rate and spread (IQR) per direction; walls: visible or not at 0/30/45 deg; 3 deg vs `--every 2/3/5`.
8. **Back to monitoring**: Run *Radar ROS 2 Stream* in App Lab; on the PC `bash scripts/run_pc.sh` (no `--survey`).

## Known issue (PC only, 2026-12-04)

With WSL **mirrored** networking (needed for live DDS from the board) the PC-only modes (`--mock`, `--replay`, the
launch tests) did not deliver data between local nodes: Fast DDS shared memory delivered nothing, and local UDP got
through only on the ports allowed by the Hyper-V firewall rule (domain 0, UDP 7400–7600). Measured: LOCALHOST
discovery, radar_node → monitor: nothing in 60 s (with or without shared memory); SUBNET discovery on domain 0
(topics remapped away from the live board): first scan after 2 s; domains 77–95: nothing (ports blocked).
Fix to do: run the PC-only modes with SUBNET discovery on a dedicated domain and allow that domain's ports in the
Hyper-V firewall rule (domain 77: UDP 26650–26900). Until then use the live board, or WSL NAT mode, for those modes.
The live path board → PC (domain 0) is not affected.
