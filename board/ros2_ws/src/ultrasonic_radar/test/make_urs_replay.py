#!/usr/bin/env python3
"""Converts a recorded board capture (docs/evidence/powered_capture_*.json, read only) into the
replay text read by `fake_router --urs`: one line per scan,
    period_ms sweep_ms (status distance_mm offset_ms) x 11
with the values the PROJECT02 MCU reported (status 0 = valid; distance 0 when invalid).

    python3 make_urs_replay.py ../../../../../docs/evidence/powered_capture_2_long.json > recorded.urs.txt
"""

import json
import sys


def main(path):
    with open(path) as f:
        capture = json.load(f)
    print(f"# generated from {path.split('/')[-1]} by make_urs_replay.py (recorded UNO Q scans)")
    for scan in capture["scans"]:
        samples = sorted(scan["samples"], key=lambda s: s["sample_index"])
        fields = [scan["period_ms"] or 0, scan["sweep_ms"]]
        for s in samples:
            fields += [s["status_code"], s["distance_mm"] if s["valid"] else 0, s["offset_ms"]]
        print(" ".join(str(int(v)) for v in fields))


if __name__ == "__main__":
    main(sys.argv[1])
