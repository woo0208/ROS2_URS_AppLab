"""Schema validation tests (required mock tests 1-8 and 17) plus board/mock schema parity."""

import copy
import json
import math
import os

import pytest

from radar_ros2_pc import mock_scenarios as ms
from radar_ros2_pc.scan_schema import ScanRejected, ScanValidator

FIXTURES = os.path.join(os.path.dirname(__file__), "fixtures")


def load(name):
    with open(os.path.join(FIXTURES, name)) as f:
        return json.load(f)


def msg(k=1, scenario="normal", **kw):
    return ms.build_scan_message(k, ms.SCENARIOS[scenario](k), **kw)


# --- 1. normal 11-sample scan ---------------------------------------------------------
def test_normal_scan_accepted():
    out = ScanValidator().validate(msg())
    assert len(out["ranges"]) == 11
    assert out["angle_min_rad"] == pytest.approx(math.radians(-75))
    assert out["angle_increment_rad"] == pytest.approx(math.radians(15))
    assert out["angle_max_rad"] == pytest.approx(math.radians(75))
    assert out["complete"] is True
    assert out["time_increment_s"] == pytest.approx(0.086)
    assert out["scan_time_s"] == pytest.approx(1.3)


# --- 2. all valid ------------------------------------------------------------------------
def test_all_valid():
    out = ScanValidator().validate(msg(scenario="all_valid"))
    assert out["valid_count"] == 11
    assert out["ranges"][0] == pytest.approx(0.9)
    assert all(r == "" for r in out["failure_reasons"])


# --- 3. some invalid -----------------------------------------------------------------------
def test_some_invalid_rep117_encoding():
    out = ScanValidator().validate(msg(scenario="some_invalid"))
    assert out["valid_count"] == 8
    assert out["failure_reasons"][0] == "echo_timeout" and math.isinf(out["ranges"][0]) and out["ranges"][0] > 0
    assert out["failure_reasons"][3] == "no_echo" and math.isnan(out["ranges"][3])
    assert out["failure_reasons"][9] == "too_near" and out["ranges"][9] == -math.inf
    assert out["distances_mm"][3] is None


# --- 4. all invalid -------------------------------------------------------------------------
def test_all_invalid_never_zero():
    out = ScanValidator().validate(msg(scenario="all_invalid"))
    assert out["valid_count"] == 0
    assert all(math.isnan(r) for r in out["ranges"])
    assert all(d is None for d in out["distances_mm"])


# --- 5. incorrect sample count ---------------------------------------------------------------
@pytest.mark.parametrize("n", [10, 12])
def test_wrong_sample_count_rejected(n):
    m = msg()
    if n < 11:
        m = ms.apply_fault(m, "wrong_count")[0]
    else:
        extra = copy.deepcopy(m["samples"][-1])
        extra["sample_index"] = 11
        m["samples"].append(extra)
    with pytest.raises(ScanRejected) as e:
        ScanValidator().validate(m)
    assert e.value.reason == "sample_count"


# --- 6. out-of-order samples --------------------------------------------------------------
def test_out_of_order_reordered_by_index():
    m = ms.apply_fault(msg(), "out_of_order")[0]
    assert m["samples"][0]["sample_index"] == 10
    out = ScanValidator().validate(m)
    assert out["was_ordered"] is False
    assert out["ranges"][0] == pytest.approx(1.7)
    assert out["ranges"][10] == pytest.approx(1.9)


def test_duplicate_sample_index_rejected():
    m = msg()
    m["samples"][3]["sample_index"] = 2
    with pytest.raises(ScanRejected) as e:
        ScanValidator().validate(m)
    assert e.value.reason == "duplicate_index"


# --- 7. duplicate scan id -----------------------------------------------------------------
def test_duplicate_and_stale_scan_id_rejected():
    v = ScanValidator()
    first, dup = ms.apply_fault(msg(5), "duplicate")
    v.validate(first)
    with pytest.raises(ScanRejected) as e:
        v.validate(dup)
    assert e.value.reason == "duplicate_scan_id"
    with pytest.raises(ScanRejected):
        v.validate(msg(4))  # older id
    v.validate(msg(6))
    # A new board session (App restarted) restarts numbering and is accepted.
    v.validate(msg(1, session_id="new-session"))


# --- 8. incomplete scan ---------------------------------------------------------------------
def test_incomplete_scan_accepted_with_missing_slots():
    m = ms.apply_fault(msg(), "incomplete")[0]
    out = ScanValidator().validate(m)
    assert out["complete"] is False
    assert out["failure_reasons"][7:] == ["missing"] * 4
    assert all(math.isnan(r) for r in out["ranges"][7:])
    assert out["valid_count"] == 7


# --- 17. angular mismatch --------------------------------------------------------------------
def test_angle_mismatch_rejected():
    m = ms.apply_fault(msg(), "angle_mismatch")[0]
    with pytest.raises(ScanRejected) as e:
        ScanValidator().validate(m)
    assert e.value.reason == "angle_mismatch"


def test_small_angle_error_within_tolerance():
    m = msg()
    m["samples"][4]["angle_deg"] += 0.3
    ScanValidator(angle_tolerance_deg=0.5).validate(m)


def test_wrong_schema_and_garbage():
    v = ScanValidator()
    for bad, reason in [({"type": "hello"}, "not_a_scan"), ({**msg(), "schema_version": 2}, "schema_version"),
                        ({k: val for k, val in msg().items() if k != "geometry"}, "missing_field")]:
        with pytest.raises(ScanRejected) as e:
            v.validate(bad)
        assert e.value.reason == reason


def test_valid_flag_with_out_of_range_distance_is_invalid():
    m = msg(scenario="all_valid")
    m["samples"][2]["distance_mm"] = 2500
    out = ScanValidator().validate(m)
    assert out["failure_reasons"][2] == "too_far"
    assert out["ranges"][2] == math.inf


# --- production schema parity ----------------------------------------------------------------
def test_board_assembler_fixture_validates():
    board = load("board_assembler_scan.json")
    out = ScanValidator().validate(board)
    assert out["valid_count"] == 10
    assert out["failure_reasons"][9] == "echo_timeout"


def test_board_live_capture_validates():
    cap = load("board_live_capture_20261201.json")
    out = ScanValidator().validate(cap["scan"])
    assert len(out["ranges"]) == 11
    assert cap["hello"]["geometry"]["count"] == 11
    assert cap["heartbeat"]["type"] == "heartbeat"


def test_mock_messages_have_exactly_the_board_fields():
    board = load("board_assembler_scan.json")
    mock = msg()
    assert set(mock) == set(board)
    assert set(mock["samples"][0]) == set(board["samples"][0])
    assert set(mock["geometry"]) == set(board["geometry"])
    hello_board = load("board_live_capture_20261201.json")["hello"]
    assert set(ms.hello_message()) == set(hello_board)
