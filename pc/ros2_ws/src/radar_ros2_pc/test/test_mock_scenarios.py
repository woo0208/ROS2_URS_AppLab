"""Offline tools (not production nodes): the mock server's messages must have exactly the board's
field set, and the recorded-data replay server must forward recorded samples unchanged and label
the data as a replay. Receiver validation itself is tested in C++ (test_scan_schema.cpp)."""

import argparse
import json
import os

import pytest

from radar_ros2_pc import mock_scenarios as ms
from radar_ros2_pc import replay_radar_server as rp

FIXTURES = os.path.join(os.path.dirname(__file__), "fixtures")
RECORDED = os.path.join(FIXTURES, "recorded_powered_capture_1.json")


def load(name):
    with open(os.path.join(FIXTURES, name)) as f:
        return json.load(f)


def test_mock_messages_have_exactly_the_board_fields():
    board = load("board_assembler_scan.json")
    mock = ms.build_scan_message(1, ms.SCENARIOS["normal"](1))
    assert set(mock) == set(board)
    assert set(mock["samples"][0]) == set(board["samples"][0])
    assert set(mock["geometry"]) == set(board["geometry"])
    hello_board = load("board_live_capture_20261201.json")["hello"]
    assert set(ms.hello_message()) == set(hello_board)


@pytest.mark.parametrize("name", sorted(ms.SCENARIOS))
def test_every_scenario_has_production_geometry(name):
    m = ms.build_scan_message(3, ms.SCENARIOS[name](3))
    assert m["sample_count"] == 11 and len(m["samples"]) == 11
    assert [s["angle_deg"] for s in m["samples"]] == list(range(-75, 76, 15))
    for s in m["samples"]:
        if s["valid"]:
            assert s["failure_reason"] == "" and 20 <= s["distance_mm"] <= 2000
        else:
            assert s["distance_mm"] is None and s["failure_reason"]  # invalid is never 0


def test_recorded_fixture_is_an_unmodified_copy_of_the_evidence():
    evidence = os.path.normpath(os.path.join(os.path.dirname(__file__), "../../../../../docs/evidence",
                                             "powered_capture_1.json"))
    if not os.path.exists(evidence):
        pytest.skip("docs/evidence not present (package copied on its own)")
    with open(evidence, "rb") as a, open(RECORDED, "rb") as b:
        assert a.read() == b.read()


def test_replay_load_keeps_samples_and_drops_capture_metadata():
    hello, scans = rp.load_recording(RECORDED)
    raw = load("recorded_powered_capture_1.json")
    assert hello["type"] == "hello"
    assert len(scans) == len(raw["scans"]) == 10
    for got, orig in zip(scans, raw["scans"]):
        assert not any(k.startswith("_") for k in got)
        assert got["samples"] == orig["samples"]  # values, validity, reasons, echo, offsets unchanged
        for k in ("scan_id", "mcu_scan_id", "linux_time", "sweep_ms", "period_ms", "complete", "geometry"):
            assert got[k] == orig[k]
    assert "_pc_receive_time" in raw["scans"][0]  # the source file itself is untouched


def test_replay_accepts_single_scan_and_list_files(tmp_path):
    scan = load("board_assembler_scan.json")
    one = tmp_path / "one.json"
    one.write_text(json.dumps(scan))
    assert rp.load_recording(str(one))[1] == [scan]
    many = tmp_path / "many.json"
    many.write_text(json.dumps([scan, scan]))
    assert len(rp.load_recording(str(many))[1]) == 2
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps([{"type": "hello"}]))
    with pytest.raises(ValueError):
        rp.load_recording(str(bad))


def test_replay_timing_follows_the_recording_and_is_bounded():
    _, scans = rp.load_recording(RECORDED)
    d1 = rp.replay_delays(scans, 1.0)
    assert len(d1) == len(scans)
    assert all(1.2 < d < 1.45 for d in d1)  # real period ~1.31 s
    d4 = rp.replay_delays(scans, 4.0)
    assert all(abs(a / 4.0 - b) < 1e-9 for a, b in zip(d1, d4))
    fast = rp.replay_delays(scans, 20.0)
    assert all(d >= rp.MIN_DELAY_S for d in fast)
    with pytest.raises(argparse.ArgumentTypeError):
        rp.speed_arg("50")
    with pytest.raises(argparse.ArgumentTypeError):
        rp.speed_arg("0")


def test_replay_labels_data_as_recorded():
    hello, scans = rp.load_recording(RECORDED)
    args = rp.parse_args(["--file", RECORDED])
    server = rp.ReplayServer(args, hello, scans)
    h = server.hello_message()
    assert "REPLAY" in h["server"] and "recorded" in h["server"]
    assert h["session_id"].startswith("replay-")
    assert h["geometry"] == hello["geometry"]
    hb = server.heartbeat()
    assert hb["replay"] is True and hb["mock"] is True
