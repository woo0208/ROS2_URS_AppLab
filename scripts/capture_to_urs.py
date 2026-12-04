#!/usr/bin/env python3
"""Converts a recorded UNO Q capture JSON (docs/evidence/powered_capture_*.json, board_live_capture_*.json;
read only) into the scan text the simulated MCU replays (`mcu_sim --urs`, `run_pc.sh --replay`):
one line per scan,
    period_ms sweep_ms (status distance_mm offset_ms) x 11
with the values the MCU reported (status 0 = valid; distance 0 when invalid). Scans without all 11
samples are skipped (the firmware never serves a partial scan).

    python3 scripts/capture_to_urs.py docs/evidence/powered_capture_2_long.json > recorded.urs.txt
"""

import json
import os
import sys

SAMPLES = 11


def convert(path, out):
    with open(path) as f:
        capture = json.load(f)
    out.write(f"# generated from {os.path.basename(path)} by capture_to_urs.py (recorded UNO Q scans)\n")
    written = skipped = 0
    scans = capture["scans"] if "scans" in capture else [capture["scan"]]  # one-scan captures
    for scan in scans:
        samples = sorted(scan["samples"], key=lambda s: s["sample_index"])
        if [s["sample_index"] for s in samples] != list(range(SAMPLES)):
            skipped += 1
            continue
        fields = [scan.get("period_ms") or 0, scan["sweep_ms"]]
        for s in samples:
            fields += [s["status_code"], s["distance_mm"] if s["valid"] else 0, s["offset_ms"]]
        out.write(" ".join(str(int(v)) for v in fields) + "\n")
        written += 1
    print(f"capture_to_urs: {written} scans written, {skipped} incomplete skipped", file=sys.stderr)
    if written == 0:
        raise SystemExit(f"{path}: no complete scan")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("usage: capture_to_urs.py CAPTURE.json > SCANS.urs.txt")
    convert(sys.argv[1], sys.stdout)
