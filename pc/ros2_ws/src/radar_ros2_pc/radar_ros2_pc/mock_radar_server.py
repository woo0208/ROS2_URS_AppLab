"""mock_radar_server: 실제 UNO Q 보드 대신 가짜 스캔을 보내 주는 "가상 보드".

실제 보드와 똑같은 WebSocket 형식으로 만든 스캔을 보내기 때문에, 하드웨어 없이도
PC 전체 흐름(수신 -> /scan -> 분석 -> 마커/CSV)을 시험할 수 있습니다.

사용 예:
  ros2 run radar_ros2_pc mock_radar_server --scenario demo --period 0.6
  ros2 run radar_ros2_pc mock_radar_server --scenario approaching --faults out_of_order,duplicate
  ros2 run radar_ros2_pc mock_radar_server --drop-after 5 --down-time 3     # 연결 끊김 시험
"""

import argparse
import asyncio
import json
import sys
import time

import websockets

from radar_ros2_pc import mock_scenarios as ms


class MockServer:
    """가상 보드 서버. 시나리오대로 스캔을 만들고, 원하면 고장(순서 뒤섞기, 중복 등)이나 연결 끊김을 흉내 냅니다."""

    def __init__(self, args):
        self.args = args
        self.session = args.session or f"mock-{time.strftime('%Y%m%dT%H%M%S')}"
        self.clients = set()
        self.scan_id = 0
        self.k = 0
        self.sent_scans = 0
        self.fault_cycle = [f for f in args.faults.split(",") if f] if args.faults else []

    async def handler(self, ws, path=None):  # path 인자는 예전 websockets(13 미만) 호환용
        # PC 1대 접속: hello를 먼저 보내고, 이후 스캔은 대기열(최대 16개)을 통해 보냄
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
        """접속한 모든 PC에 메시지를 보냄. 대기열이 가득 차면 가장 오래된 것을 버림 (실제 보드와 같은 방식)."""
        text = json.dumps(msg, separators=(",", ":"))
        for q in list(self.clients):
            if q.full():
                q.get_nowait()
            q.put_nowait(text)

    def next_messages(self):
        """다음 스캔을 만듭니다. 고장 주입이 켜져 있으면 N번째마다 고장 난 메시지로 바꿉니다."""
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
        """정해진 주기로 스캔을 보내고, 1초마다 heartbeat도 보냅니다."""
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
        """서버를 열고 스캔을 보냅니다. --drop-after 를 주면 N 스캔 뒤 서버를 닫았다가 다시 열어 "보드 꺼짐"을 흉내 냅니다."""
        cycles = 0
        while True:
            stop_after = self.args.drop_after if self.args.drop_after else None
            server = await websockets.serve(self.handler, self.args.host, self.args.port)
            print(f"[mock] serving scenario '{self.args.scenario}' on ws://{self.args.host}:{self.args.port}/radar "
                  f"every {self.args.period:.2f} s", flush=True)
            if stop_after:
                stop_after += self.sent_scans
            result = await self.produce(stop_after)
            server.close()
            await server.wait_closed()
            if result == "done":
                print("[mock] max scans reached, exiting", flush=True)
                return
            cycles += 1
            print(f"[mock] simulating board outage for {self.args.down_time:.1f} s (cycle {cycles})", flush=True)
            await asyncio.sleep(self.args.down_time)


def parse_args(argv):
    """실행 옵션 읽기 (시나리오, 주기, 고장 종류, 끊김 시험 등)."""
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
    args, _unknown = p.parse_known_args(argv)  # launch로 실행될 때 붙는 --ros-args 는 무시
    return args


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    try:
        asyncio.run(MockServer(args).run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
