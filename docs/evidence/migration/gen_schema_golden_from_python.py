"""One-off generator: records the ORIGINAL Python ScanValidator (commit bd16a02) behaviour as a
golden-master fixture for the C++ port. Run with the repo root as argv[1]."""
import copy
import json
import math
import os
import sys

REPO = sys.argv[1]
PKG = os.path.join(REPO, "pc/ros2_ws/src/radar_ros2_pc")
sys.path.insert(0, PKG)
from radar_ros2_pc import mock_scenarios as ms  # noqa: E402
from radar_ros2_pc.scan_schema import ScanRejected, ScanValidator  # noqa: E402


def enc(x):
    if isinstance(x, float):
        if math.isnan(x):
            return "nan"
        if math.isinf(x):
            return "inf" if x > 0 else "-inf"
    return x


def kv_str(value):  # ws_receiver._kv formatting
    return "" if value is None else str(value)


def scan_info(scan):  # ws_receiver._handle_scan scan_info values, in order
    return [
        ["scan_id", kv_str(scan["scan_id"])], ["session_id", kv_str(scan["session_id"])],
        ["mcu_scan_id", kv_str(scan["mcu_scan_id"])], ["complete", kv_str(int(scan["complete"]))],
        ["valid_count", kv_str(scan["valid_count"])], ["sample_count", kv_str(len(scan["ranges"]))],
        ["failure_reasons", ",".join(scan["failure_reasons"])],
        ["distance_mm", ",".join("" if d is None else str(d) for d in scan["distances_mm"])],
        ["echo_us", ",".join("" if e is None else str(e) for e in scan["echo_us"])],
        ["linux_time", kv_str(scan["linux_time"])], ["sweep_ms", kv_str(scan["sweep_ms"])],
        ["period_ms", kv_str(scan["period_ms"])],
    ]


def run(messages):
    v = ScanValidator()
    out = []
    for m in messages:
        try:
            s = v.validate(copy.deepcopy(m))
        except ScanRejected as e:
            out.append({"rejected": e.reason})
            continue
        out.append({
            "scan_id": s["scan_id"], "session_id": s["session_id"], "complete": s["complete"],
            "was_ordered": s["was_ordered"], "angle_min_rad": s["angle_min_rad"],
            "angle_increment_rad": s["angle_increment_rad"], "angle_max_rad": s["angle_max_rad"],
            "ranges": [enc(r) for r in s["ranges"]], "failure_reasons": s["failure_reasons"],
            "distances_mm": s["distances_mm"], "valid_count": s["valid_count"],
            "time_increment_s": s["time_increment_s"], "scan_time_s": s["scan_time_s"],
            "scan_info": scan_info(s),
        })
    return out


def msg(k=1, scenario="normal", **kw):
    return ms.build_scan_message(k, ms.SCENARIOS[scenario](k), wall_time=1796126654.59, **kw)


cases = []


def case(name, messages):
    cases.append({"name": name, "messages": messages, "expected": run(messages)})


# 1. every mock scenario, three consecutive scans
for name in sorted(ms.SCENARIOS):
    case(f"scenario_{name}", [msg(k, name) for k in (1, 2, 3)])
# 2. every mock fault
for fault in ms.FAULTS:
    case(f"fault_{fault}", ms.apply_fault(msg(5), fault))
# 3. board fixtures and the recorded powered captures (real hardware data)
fx = os.path.join(PKG, "test/fixtures")
case("fixture_board_assembler", [json.load(open(os.path.join(fx, "board_assembler_scan.json")))])
case("fixture_board_live_capture", [json.load(open(os.path.join(fx, "board_live_capture_20261201.json")))["scan"]])
for cap in ("powered_capture_1.json", "powered_capture_2_long.json"):
    scans = json.load(open(os.path.join(REPO, "docs/evidence", cap)))["scans"]
    case(f"recorded_{cap[:-5]}", [{k: v for k, v in s.items() if not k.startswith("_")} for s in scans])

# 4. edge cases (only inputs whose handling is well defined; Python-specific coercions excluded)
base = msg(7)
def mod(fn):
    m = copy.deepcopy(base)
    fn(m)
    return m

case("schema_version_2", [mod(lambda m: m.update(schema_version=2))])
case("type_hello", [{"type": "hello"}])
case("not_an_object", [[1, 2, 3]])
for f in ("scan_id", "session_id", "sample_count", "geometry", "samples"):
    case(f"missing_{f}", [mod(lambda m, f=f: m.pop(f))])
case("geometry_missing_count", [mod(lambda m: m["geometry"].pop("count"))])
case("geometry_not_object", [mod(lambda m: m.update(geometry=[1]))])
case("samples_not_list", [mod(lambda m: m.update(samples={"a": 1}))])
case("sample_count_field_12", [mod(lambda m: m.update(sample_count=12))])
case("geometry_count_10", [mod(lambda m: m["geometry"].update(count=10))])
case("step_zero", [mod(lambda m: m["geometry"].update(step_deg=0))])
case("sample_missing_field", [mod(lambda m: m["samples"][3].pop("valid"))])
case("sample_not_object", [mod(lambda m: m["samples"].__setitem__(2, 5))])
case("index_out_of_range", [mod(lambda m: m["samples"][4].update(sample_index=11))])
case("index_negative", [mod(lambda m: m["samples"][4].update(sample_index=-1))])
case("index_string", [mod(lambda m: m["samples"][4].update(sample_index="4"))])
case("index_float", [mod(lambda m: m["samples"][4].update(sample_index=4.0))])
case("duplicate_index", [mod(lambda m: m["samples"][3].update(sample_index=2))])
case("angle_small_error", [mod(lambda m: m["samples"][4].update(angle_deg=-14.7))])
case("angle_mismatch_0p6", [mod(lambda m: m["samples"][4].update(angle_deg=-14.4))])
case("scan_id_string", [mod(lambda m: m.update(scan_id="7"))])
case("scan_id_float", [mod(lambda m: m.update(scan_id=7.0))])
case("stale_then_new_session", [msg(9), msg(9), msg(8), msg(10), msg(1, session_id="restarted")])
case("session_id_number", [mod(lambda m: m.update(session_id=12345))])
case("valid_true_too_far", [mod(lambda m: m["samples"][2].update(distance_mm=2500))])
case("valid_true_too_near", [mod(lambda m: m["samples"][2].update(distance_mm=10))])
case("valid_true_boundaries", [mod(lambda m: (m["samples"][2].update(distance_mm=20),
                                              m["samples"][3].update(distance_mm=2000),
                                              m["samples"][4].update(distance_mm=19),
                                              m["samples"][5].update(distance_mm=2001)))])
case("valid_true_null_distance", [mod(lambda m: m["samples"][2].update(distance_mm=None))])
case("valid_true_bool_distance", [mod(lambda m: m["samples"][2].update(distance_mm=True))])
case("valid_false_with_distance", [mod(lambda m: m["samples"][2].update(valid=False, failure_reason="echo_stuck_high"))])
case("invalid_no_reason", [mod(lambda m: m["samples"][2].update(valid=False, distance_mm=None, failure_reason=""))])
case("invalid_reasons_encoding", [mod(lambda m: [m["samples"][i].update(valid=False, distance_mm=None, failure_reason=r)
                                                 for i, r in enumerate(["echo_timeout", "too_far", "too_near", "no_echo",
                                                                        "echo_stuck_high", "servo_fault", "missing",
                                                                        "something_new"])])])
case("float_distances", [mod(lambda m: (m["samples"][0].update(distance_mm=1058.6),
                                        m["samples"][1].update(distance_mm=1058.5),
                                        m["samples"][2].update(distance_mm=1057.5)))])
case("offsets_partial", [mod(lambda m: [m["samples"][i].update(offset_ms=None) for i in (2, 3, 7)])])
case("offsets_irregular", [mod(lambda m: [m["samples"][i].update(offset_ms=o) for i, o in
                                          enumerate([0, 80, 170, 250, 340, 430, 520, 600, 690, 780, 860])])])
case("period_zero_and_null", [mod(lambda m: m.update(period_ms=0)), mod(lambda m: m.update(scan_id=8, period_ms=None))])
case("complete_missing", [mod(lambda m: m.pop("complete"))])
case("echo_null", [mod(lambda m: m["samples"][1].update(echo_us=None))])
case("linux_time_integral_float", [mod(lambda m: m.update(linux_time=1796126654.0))])
case("mcu_scan_id_null", [mod(lambda m: m.update(mcu_scan_id=None))])

out = {
    "_comment": "Golden master recorded from the original Python radar_ros2_pc/scan_schema.py ScanValidator and the "
                "ws_receiver scan_info formatting (commit bd16a02) before the C++ migration. Ranges use "
                "\"inf\"/\"-inf\"/\"nan\" strings. Regenerating is not possible after the migration; edit with care.",
    "cases": cases,
}
dst = os.path.join(PKG, "test/fixtures/schema_golden_python_v1.json")
with open(dst, "w") as f:  # one case per line keeps the diff readable
    f.write('{"_comment": ' + json.dumps(out["_comment"]) + ',\n "cases": [\n')
    f.write(",\n".join(json.dumps(c, separators=(",", ":")) for c in cases))
    f.write("\n]}\n")
print(f"wrote {dst}: {len(cases)} cases, {sum(len(c['messages']) for c in cases)} messages")
for c in cases:
    print(f"  {c['name']}: " + ", ".join(e.get("rejected", "ok") for e in c["expected"])[:160])
