"""replay_radar_server: serves RECORDED UNO Q scans (e.g. docs/evidence/powered_capture_*.json)
over the production WebSocket protocol, so the C++ receiver, the analysis and RViz2 can be checked
on real measurements without powered hardware.

Replayed data is always labeled and never presented as a live board:
  - hello.server = "radar-ros2 REPLAY of recorded data (no UNO Q): <file>"
  - session_id   = "replay-<recorded session>-<pass>"   (also in the CSV logs)
  - heartbeats carry "replay": true and "mock": true
Samples (distance_mm, valid, failure_reason, status_code, echo_us, offset_ms), scan_id, mcu_scan_id,
linux_time, sweep_ms and period_ms are sent unchanged. Only top-level keys starting with "_"
(added by the capture tool, never sent by the board) are dropped. The input file is only read.

  ros2 run radar_ros2_pc replay_radar_server --file docs/evidence/powered_capture_2_long.json
  ros2 run radar_ros2_pc replay_radar_server --file capture.json --speed 2 --loop
"""

import argparse
import asyncio
import copy
import json
import os
import sys
import time

import websockets

from radar_ros2_pc import mock_scenarios as ms
from radar_ros2_pc.offline_server import run_until_signal

MIN_SPEED, MAX_SPEED = 0.1, 20.0
MIN_DELAY_S, MAX_DELAY_S = 0.05, 5.0
DEFAULT_PERIOD_S = 1.3


def load_recording(path):
    """Return (hello or None, [scan messages]) from a capture file, a single scan, or a list."""
    with open(path) as f:
        data = json.load(f)
    hello = None
    if isinstance(data, dict) and isinstance(data.get("scans"), list):
        scans, hello = data["scans"], data.get("hello")
    elif isinstance(data, dict) and isinstance(data.get("scan"), dict):
        scans, hello = [data["scan"]], data.get("hello")
    elif isinstance(data, dict) and data.get("type") == "scan":
        scans = [data]
    elif isinstance(data, list):
        scans = data
    else:
        raise ValueError(f"{path}: expected a capture file with 'scans', a scan message or a list of scans")
    clean = []
    for i, s in enumerate(scans):
        if not isinstance(s, dict) or s.get("type") != "scan":
            raise ValueError(f"{path}: entry {i} is not a scan message")
        clean.append({k: v for k, v in s.items() if not k.startswith("_")})
    if not clean:
        raise ValueError(f"{path}: no scans")
    return hello, clean


def replay_delays(scans, speed):
    """Seconds to wait after each scan: the recorded spacing divided by `speed`, bounded."""
    def bounded(seconds):
        return min(MAX_DELAY_S, max(MIN_DELAY_S, seconds / speed))

    delays = []
    for a, b in zip(scans, scans[1:]):
        ta, tb = a.get("linux_time"), b.get("linux_time")
        if isinstance(ta, (int, float)) and isinstance(tb, (int, float)) and tb > ta:
            dt = tb - ta
        elif isinstance(b.get("period_ms"), (int, float)) and b["period_ms"] > 0:
            dt = b["period_ms"] / 1000.0
        else:
            dt = DEFAULT_PERIOD_S
        delays.append(bounded(dt))
    delays.append(delays[-1] if delays else bounded(DEFAULT_PERIOD_S))
    return delays


class ReplayServer:
    def __init__(self, args, hello, scans):
        self.args = args
        self.recorded_hello = hello
        self.scans = scans
        self.delays = replay_delays(scans, args.speed)
        self.source = os.path.basename(args.file)
        self.recorded_session = str(scans[0].get("session_id", "unknown"))
        self.session = f"replay-{self.recorded_session}-1"
        self.clients = set()
        self.client_connected = asyncio.Event()
        self.sent = 0
        self.last_scan_id = 0

    def hello_message(self):
        hello = copy.deepcopy(self.recorded_hello) if isinstance(self.recorded_hello, dict) else ms.hello_message()
        hello.update({"type": "hello", "session_id": self.session, "linux_time": round(time.time(), 6),
                      "server": f"radar-ros2 REPLAY of recorded data (no UNO Q): {self.source}"})
        return hello

    def heartbeat(self):
        hb = ms.heartbeat_message(self.session, self.sent, self.last_scan_id)
        hb.update({"replay": True, "source_file": self.source})
        return hb

    async def handler(self, ws, path=None):  # `path` for websockets < 13
        queue = asyncio.Queue(maxsize=16)
        self.clients.add(queue)
        self.client_connected.set()
        print(f"[replay] client connected ({len(self.clients)})", flush=True)
        await ws.send(json.dumps(self.hello_message()))
        sender = asyncio.ensure_future(self._sender(ws, queue))
        try:
            async for _ in ws:
                pass
        except Exception:  # noqa: BLE001
            pass
        finally:
            sender.cancel()
            self.clients.discard(queue)
            print(f"[replay] client disconnected ({len(self.clients)})", flush=True)

    async def _sender(self, ws, queue):
        try:
            while True:
                await ws.send(await queue.get())
        except Exception:  # noqa: BLE001
            pass

    def broadcast(self, msg):
        text = json.dumps(msg, separators=(",", ":"))
        for q in list(self.clients):
            if q.full():
                q.get_nowait()
            q.put_nowait(text)

    async def produce(self):
        await self.client_connected.wait()
        await asyncio.sleep(self.args.start_delay)
        last_hb = 0.0
        passes = 0
        while True:
            passes += 1
            self.session = f"replay-{self.recorded_session}-{passes}"
            print(f"[replay] pass {passes}: {len(self.scans)} RECORDED scans from {self.source} "
                  f"(speed x{self.args.speed:g}, session {self.session})", flush=True)
            for scan, delay in zip(self.scans, self.delays):
                msg = copy.deepcopy(scan)
                msg["session_id"] = self.session
                self.broadcast(msg)
                self.sent += 1
                self.last_scan_id = msg.get("scan_id", 0)
                if time.monotonic() - last_hb > 1.0:
                    last_hb = time.monotonic()
                    self.broadcast(self.heartbeat())
                await asyncio.sleep(delay)
            print(f"[replay] pass {passes} finished ({self.sent} scans sent in total)", flush=True)
            if not self.args.loop:
                break
        if self.args.exit_when_done:
            return
        print("[replay] recording exhausted; serving heartbeats only (no new scans)", flush=True)
        while True:
            self.broadcast(self.heartbeat())
            await asyncio.sleep(1.0)

    async def run(self):
        # close_timeout bounds Ctrl-C shutdown (websockets waits 10 s per connection by default)
        server = await websockets.serve(self.handler, self.args.host, self.args.port, close_timeout=1.0)
        print(f"[replay] serving RECORDED data from {self.args.file} on ws://{self.args.host}:{self.args.port}/radar",
              flush=True)
        try:
            await self.produce()
        finally:
            server.close()
            await server.wait_closed()


def speed_arg(text):
    value = float(text)
    if not MIN_SPEED <= value <= MAX_SPEED:
        raise argparse.ArgumentTypeError(f"speed must be within {MIN_SPEED}..{MAX_SPEED}")
    return value


def parse_args(argv):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--file", required=True, help="capture JSON (docs/evidence/powered_capture_*.json)")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=18765)
    p.add_argument("--speed", type=speed_arg, default=1.0, help=f"replay speed factor ({MIN_SPEED}..{MAX_SPEED})")
    p.add_argument("--loop", action="store_true", help="repeat the recording (new session id per pass)")
    p.add_argument("--start-delay", type=float, default=1.0, help="seconds after the first client connects")
    p.add_argument("--exit-when-done", action="store_true")
    args, _unknown = p.parse_known_args(argv)  # ignore --ros-args when started by launch
    return args


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    try:
        hello, scans = load_recording(args.file)
    except (OSError, ValueError) as exc:
        print(f"[replay] ERROR: {exc}", file=sys.stderr, flush=True)
        sys.exit(2)

    run_until_signal(lambda: ReplayServer(args, hello, scans).run())


if __name__ == "__main__":
    main()
