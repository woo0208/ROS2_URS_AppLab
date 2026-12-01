"""Board-side tests: ScanAssembler and StreamServer without the MCU.

Run inside the App Lab runtime image (same Python and websockets as the App):
  bash scripts/test_board.sh
"""

import asyncio
import json
import os
import socket
import sys
import time
import unittest
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "python"))

import radar_protocol as rp  # noqa: E402
from scan_assembler import ScanAssembler  # noqa: E402
from stream_server import StreamServer  # noqa: E402


def feed_scan(asm, mcu_id, distances, statuses=None, order=None, done=True):
    statuses = statuses or [0] * len(distances)
    order = order or range(len(distances))
    for i in order:
        asm.add_sample(mcu_id, i, -75 + 15 * i, distances[i], statuses[i], distances[i] * 2000 // 343, i * 86)
    if done:
        asm.scan_done(mcu_id, len(distances), 1330, 1400)


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class AssemblerTest(unittest.TestCase):
    def setUp(self):
        self.out = []
        self.clock = FakeClock()
        self.asm = ScanAssembler(session_id="test", on_scan=self.out.append, clock=self.clock)

    def test_normal_scan_has_11_slots(self):
        feed_scan(self.asm, 1, [500 + i for i in range(11)])
        self.assertEqual(len(self.out), 1)
        scan = self.out[0]
        self.assertTrue(scan["complete"])
        self.assertEqual(scan["sample_count"], 11)
        self.assertEqual(len(scan["samples"]), 11)
        self.assertEqual(scan["valid_count"], 11)
        self.assertEqual([s["angle_deg"] for s in scan["samples"]], list(range(-75, 76, 15)))
        self.assertEqual(scan["schema"], rp.SCHEMA_NAME)

    def test_invalid_samples_have_reason_and_null_distance(self):
        statuses = [0, 1, 2, 3, 4, 5, 0, 0, 0, 0, 0]
        feed_scan(self.asm, 1, [400] * 11, statuses)
        samples = self.out[0]["samples"]
        self.assertEqual(self.out[0]["valid_count"], 6)
        self.assertEqual([s["failure_reason"] for s in samples[:6]],
                         ["", "no_echo", "echo_timeout", "too_near", "too_far", "echo_stuck_high"])
        self.assertIsNone(samples[1]["distance_mm"])
        self.assertEqual(samples[0]["distance_mm"], 400)

    def test_out_of_order_samples_are_slotted_by_index(self):
        feed_scan(self.asm, 1, [300 + 10 * i for i in range(11)], order=[10, 3, 0, 1, 2, 4, 9, 5, 6, 7, 8])
        self.assertTrue(self.out[0]["complete"])
        self.assertEqual([s["distance_mm"] for s in self.out[0]["samples"]], [300 + 10 * i for i in range(11)])

    def test_duplicate_sample_is_ignored(self):
        self.asm.add_sample(1, 0, -75, 111, 0, 0, 0)
        self.asm.add_sample(1, 0, -75, 999, 0, 0, 0)
        feed_scan(self.asm, 1, [111] * 11, order=range(1, 11))
        self.assertEqual(self.out[0]["samples"][0]["distance_mm"], 111)
        self.assertEqual(self.asm.stats["duplicate_samples"], 1)

    def test_lost_scan_done_flushes_incomplete_on_next_id(self):
        feed_scan(self.asm, 1, [500] * 11, order=range(0, 7), done=False)
        feed_scan(self.asm, 2, [600] * 11)
        self.assertEqual(len(self.out), 2)
        first = self.out[0]
        self.assertFalse(first["complete"])
        self.assertEqual(first["valid_count"], 7)
        self.assertEqual(first["samples"][8]["failure_reason"], "missing")
        self.assertTrue(self.out[1]["complete"])
        self.assertEqual(self.out[1]["scan_id"], first["scan_id"] + 1)

    def test_partial_scan_timeout(self):
        feed_scan(self.asm, 5, [500] * 11, order=range(0, 4), done=False)
        self.clock.t += 1.0
        self.assertEqual(self.asm.check_timeout(), [])
        self.clock.t += 3.0
        flushed = self.asm.check_timeout()
        self.assertEqual(len(flushed), 1)
        self.assertFalse(flushed[0]["complete"])

    def test_late_sample_after_flush_is_dropped(self):
        feed_scan(self.asm, 3, [500] * 11)
        self.asm.add_sample(3, 4, -15, 500, 0, 0, 0)
        self.assertEqual(self.asm.stats["late_samples"], 1)
        self.assertEqual(len(self.out), 1)

    def test_mcu_restart_keeps_linux_scan_ids_monotonic(self):
        feed_scan(self.asm, 40, [500] * 11)
        feed_scan(self.asm, 1, [500] * 11)
        self.assertEqual(self.asm.stats["mcu_restarts"], 1)
        self.assertEqual([s["scan_id"] for s in self.out], [1, 2])

    def test_bad_index_and_angle_mismatch_counted(self):
        self.asm.add_sample(1, 11, 90, 500, 0, 0, 0)
        self.asm.add_sample(1, 0, -70, 500, 0, 0, 0)
        self.assertEqual(self.asm.stats["bad_index_samples"], 1)
        self.assertEqual(self.asm.stats["angle_mismatch_samples"], 1)

    def test_servo_fault_scan(self):
        feed_scan(self.asm, 1, [0] * 11, [6] * 11)
        self.assertEqual(self.out[0]["valid_count"], 0)
        self.assertTrue(all(s["failure_reason"] == "servo_fault" for s in self.out[0]["samples"]))

    def test_decode_config(self):
        values = [1, -75, 15, 11, 20, 2000, 65, 450, 85, 6000, 15000, 1, 7, 8, 9, 1234, 3]
        cfg = rp.decode_config(values)
        self.assertEqual(cfg["count"], 11)
        self.assertEqual(cfg["echo_pin"], 8)
        with self.assertRaises(ValueError):
            rp.decode_config(values[:5])
        with self.assertRaises(ValueError):
            rp.decode_config([2] + values[1:])


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class StreamServerTest(unittest.TestCase):
    def setUp(self):
        self.port = free_port()
        self.server = StreamServer(host="127.0.0.1", port=self.port,
                                   hello_factory=lambda: {"type": "hello", "schema": rp.SCHEMA_NAME},
                                   status_factory=lambda: {"mcu_alive": True})
        self.server.start()

    def tearDown(self):
        self.server.stop()

    def test_hello_latest_scan_and_live_scan(self):
        from websockets.asyncio.client import connect
        asm = ScanAssembler(session_id="s", on_scan=self.server.publish)
        feed_scan(asm, 1, [500] * 11)  # published before the client connects -> replayed once

        async def client():
            async with connect(f"ws://127.0.0.1:{self.port}/radar") as ws:
                hello = json.loads(await asyncio.wait_for(ws.recv(), 3))
                latest = json.loads(await asyncio.wait_for(ws.recv(), 3))
                feed_scan(asm, 2, [450] * 11)
                live = json.loads(await asyncio.wait_for(ws.recv(), 3))
                return hello, latest, live

        hello, latest, live = asyncio.run(client())
        self.assertEqual(hello["type"], "hello")
        self.assertEqual(latest["scan_id"], 1)
        self.assertEqual(live["scan_id"], 2)
        self.assertEqual(live["samples"][0]["distance_mm"], 450)

    def test_health_endpoint(self):
        with urllib.request.urlopen(f"http://127.0.0.1:{self.port}/health", timeout=3) as resp:
            body = json.loads(resp.read())
        self.assertTrue(body["mcu_alive"])
        self.assertIn("clients", body)

    def test_publish_without_clients_and_slow_client_bounded(self):
        for i in range(100):
            self.server.publish({"type": "heartbeat", "n": i})  # no clients: must not grow anything
        from websockets.asyncio.client import connect

        async def client():
            async with connect(f"ws://127.0.0.1:{self.port}/") as ws:
                await asyncio.wait_for(ws.recv(), 3)  # hello
                for i in range(200):
                    self.server.publish({"type": "heartbeat", "n": i})
                await asyncio.sleep(0.5)
                return True

        self.assertTrue(asyncio.run(client()))
        time.sleep(0.2)
        self.assertEqual(self.server.client_count, 0)
        self.assertGreaterEqual(self.server.stats["disconnections"], 1)

    def test_port_in_use_reports_error(self):
        other = StreamServer(host="127.0.0.1", port=self.port)
        with self.assertRaises(RuntimeError):
            other.start()


if __name__ == "__main__":
    unittest.main(verbosity=2)
