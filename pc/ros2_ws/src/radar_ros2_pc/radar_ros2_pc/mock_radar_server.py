"""mock_radar_server: a stand-in for the UNO Q App that serves synthetic scans over the same
WebSocket protocol, so the full PC pipeline (receiver -> /scan -> monitor -> markers/CSV) can
run without hardware.

  ros2 run radar_ros2_pc mock_radar_server --scenario demo --period 0.6
  ros2 run radar_ros2_pc mock_radar_server --scenario approaching --faults out_of_order,duplicate
  ros2 run radar_ros2_pc mock_radar_server --drop-after 5 --down-time 3     # disconnect test
"""

import argparse
import asyncio
import json
import sys
import time

import websockets

from radar_ros2_pc import mock_scenarios as ms
from radar_ros2_pc.offline_server import run_until_signal


class MockServer:
    def __init__(self, args):
        self.args = args
        self.session = args.session or f"mock-{time.strftime('%Y%m%dT%H%M%S')}"
        self.clients = set()
        self.scan_id = 0
        self.k = 0
        self.sent_scans = 0
        self.fault_cycle = [f for f in args.faults.split(",") if f] if args.faults else []

    async def handler(self, ws, path=None):  # `path` for websockets < 13
        queue = asyncio.Queue(maxsize=16)
        self.clients.add(queue)
        print(f"[mock] client connected ({len(self.clients)})", flush=True)
        await ws.send(json.dumps(ms.hello_message(self.session)))
        sender = asyncio.ensure_future(self._sender(ws, queue))
        try:
            async for _ in ws:
                pass
        except Exception:  # noqa: BLE001
            pass
        finally:
            sender.cancel()
            self.clients.discard(queue)
            print(f"[mock] client disconnected ({len(self.clients)})", flush=True)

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

    def next_messages(self):
        scenario = ms.SCENARIOS[self.args.scenario]
        self.scan_id += 1
        msg = ms.build_scan_message(self.scan_id, scenario(self.k), self.session,
                                    period_ms=int(self.args.period * 1000), sweep_ms=int(self.args.period * 900))
        self.k += 1
        if self.fault_cycle and self.args.fault_every > 0 and self.k % self.args.fault_every == 0:
            fault = self.fault_cycle[(self.k // self.args.fault_every - 1) % len(self.fault_cycle)]
            print(f"[mock] injecting fault '{fault}' on scan {self.scan_id}", flush=True)
            return ms.apply_fault(msg, fault)
        return [msg]

    async def produce(self, stop_after):
        last_hb = 0.0
        while stop_after is None or self.sent_scans < stop_after:
            for m in self.next_messages():
                self.broadcast(m)
            self.sent_scans += 1
            if time.monotonic() - last_hb > 1.0:
                last_hb = time.monotonic()
                self.broadcast(ms.heartbeat_message(self.session, self.sent_scans, self.scan_id))
            await asyncio.sleep(self.args.period)
            if self.args.max_scans and self.sent_scans >= self.args.max_scans:
                return "done"
        return "drop"

    async def run(self):
        cycles = 0
        while True:
            stop_after = self.args.drop_after if self.args.drop_after else None
            # close_timeout bounds Ctrl-C shutdown (websockets waits 10 s per connection by default)
            server = await websockets.serve(self.handler, self.args.host, self.args.port, close_timeout=1.0)
            print(f"[mock] serving scenario '{self.args.scenario}' on ws://{self.args.host}:{self.args.port}/radar "
                  f"every {self.args.period:.2f} s", flush=True)
            if stop_after:
                stop_after += self.sent_scans
            try:
                result = await self.produce(stop_after)
            finally:  # also on Ctrl-C: close the listening socket and the connections
                server.close()
                await server.wait_closed()
            if result == "done":
                print("[mock] max scans reached, exiting", flush=True)
                return
            cycles += 1
            print(f"[mock] simulating board outage for {self.args.down_time:.1f} s (cycle {cycles})", flush=True)
            await asyncio.sleep(self.args.down_time)


def parse_args(argv):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--scenario", default="demo", choices=sorted(ms.SCENARIOS))
    p.add_argument("--period", type=float, default=0.6, help="seconds between scans (real board: ~1.3)")
    p.add_argument("--faults", default="", help=f"comma list from {','.join(ms.FAULTS)}")
    p.add_argument("--fault-every", type=int, default=4, help="inject one fault every N scans")
    p.add_argument("--drop-after", type=int, default=0, help="close the server after N scans (0 = never)")
    p.add_argument("--down-time", type=float, default=3.0, help="seconds the server stays down")
    p.add_argument("--max-scans", type=int, default=0, help="exit after N scans (0 = run forever)")
    p.add_argument("--session", default="")
    args, _unknown = p.parse_known_args(argv)  # ignore --ros-args when started by launch
    return args


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    run_until_signal(lambda: MockServer(args).run())


if __name__ == "__main__":
    main()
