"""Capture N consecutive real scans from the running radar-ros2 App's WebSocket stream and
print a per-scan report (valid/invalid slots, distances, failure reasons, sweep duration).

Run on the board (App Lab runtime image provides `websockets`):
  bash scripts/capture_live.sh [--host 192.168.0.194] [--scans 10] [--out docs/evidence/x.json]
"""

import argparse
import asyncio
import json
import statistics
import sys
import time

from websockets.asyncio.client import connect


async def capture(uri, n, timeout):
    scans, hello, heartbeats = [], None, []
    async with connect(uri, open_timeout=5) as ws:
        first_seen = None
        while len(scans) < n:
            msg = json.loads(await asyncio.wait_for(ws.recv(), timeout))
            if msg["type"] == "hello":
                hello = msg
            elif msg["type"] == "heartbeat":
                heartbeats.append(msg)
            elif msg["type"] == "scan":
                msg["_pc_receive_time"] = time.time()
                if first_seen is None:
                    first_seen = msg  # replayed latest scan; skip so the capture is consecutive & live
                    continue
                scans.append(msg)
    return hello, scans, heartbeats


def report(hello, scans):
    lines = []
    angles = [s["angle_deg"] for s in scans[0]["samples"]]
    lines.append(f"geometry: {hello['geometry'] if hello else '?'}")
    lines.append("scan_id mcu_id complete valid sweep_ms period_ms | " + " ".join(f"{a:+4d}" for a in angles))
    for s in scans:
        cells = []
        for x in s["samples"]:
            cells.append(f"{x['distance_mm']:4d}" if x["valid"] else f"{x['failure_reason'][:4]:>4}")
        lines.append(f"{s['scan_id']:7d} {s['mcu_scan_id']:6d} {str(s['complete']):8} {s['valid_count']:2d}/11 "
                     f"{s['sweep_ms'] or 0:8d} {s['period_ms'] or 0:9d} | " + " ".join(cells))
    ids = [s["scan_id"] for s in scans]
    consecutive = ids == list(range(ids[0], ids[0] + len(ids)))
    valid = sum(s["valid_count"] for s in scans)
    total = 11 * len(scans)
    reasons = {}
    for s in scans:
        for x in s["samples"]:
            if not x["valid"]:
                reasons[x["failure_reason"]] = reasons.get(x["failure_reason"], 0) + 1
    sweeps = [s["sweep_ms"] for s in scans if s["sweep_ms"]]
    periods = [s["period_ms"] for s in scans if s["period_ms"]]
    lines.append(f"scans={len(scans)} consecutive_ids={consecutive} all_11_slots="
                 f"{all(len(s['samples']) == 11 for s in scans)} complete={sum(s['complete'] for s in scans)}")
    lines.append(f"valid={valid}/{total} ({100.0 * valid / total:.1f}%) invalid={total - valid} reasons={reasons}")
    if sweeps:
        lines.append(f"sweep_ms min/mean/max = {min(sweeps)}/{statistics.mean(sweeps):.0f}/{max(sweeps)}")
    if periods:
        lines.append(f"period_ms min/mean/max = {min(periods)}/{statistics.mean(periods):.0f}/{max(periods)}")
    per_angle = []
    for i, a in enumerate(angles):
        vals = [s["samples"][i]["distance_mm"] for s in scans if s["samples"][i]["valid"]]
        if vals:
            per_angle.append(f"{a:+d}deg: n={len(vals)} median={statistics.median(vals):.0f}mm "
                             f"range={min(vals)}-{max(vals)}mm")
        else:
            per_angle.append(f"{a:+d}deg: no valid")
    lines.append("per-angle: " + "; ".join(per_angle))
    return "\n".join(lines)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="192.168.0.194")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--scans", type=int, default=10)
    p.add_argument("--out", default="")
    a = p.parse_args()
    uri = f"ws://{a.host}:{a.port}/radar"
    hello, scans, heartbeats = asyncio.run(capture(uri, a.scans, timeout=10))
    text = report(hello, scans)
    print(f"source: {uri}  captured: {time.strftime('%Y-%m-%dT%H:%M:%S%z')}")
    print(text)
    if a.out:
        with open(a.out, "w") as f:
            json.dump({"uri": uri, "hello": hello, "scans": scans, "heartbeats": heartbeats[-3:],
                       "report": text}, f, indent=1)
        print(f"saved {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
