"""Static checks of rviz/radar.rviz (the on-screen result is checked separately with a GUI smoke
test under WSLg; see docs/TEST_REPORT.md)."""

import math
import os

import yaml

RVIZ = os.path.join(os.path.dirname(__file__), "..", "rviz", "radar.rviz")


def load():
    with open(RVIZ) as f:
        return yaml.safe_load(f)


def displays(cfg):
    return {d["Class"]: d for d in cfg["Visualization Manager"]["Displays"]}


def test_frame_background_and_panels():
    cfg = load()
    g = cfg["Visualization Manager"]["Global Options"]
    assert g["Fixed Frame"] == "radar_link"
    bg = [int(v) for v in g["Background Color"].split(";")]
    assert max(bg) < 50 and max(bg) - min(bg) < 15  # dark and neutral
    assert [p["Class"] for p in cfg["Panels"]] == ["rviz_common/Displays"]  # no Views/Time/Selection panels


def test_top_down_view_with_forward_up_and_whole_fan_visible():
    view = load()["Visualization Manager"]["Views"]["Current"]
    assert view["Class"] == "rviz_default_plugins/TopDownOrtho"
    assert view["Target Frame"] == "<Fixed Frame>"
    # The camera is rotated about Z by Angle: screen-up = (-sin a, cos a). Forward (+X) must point up.
    a = float(view["Angle"])
    assert math.isclose(-math.sin(a), 1.0, abs_tol=1e-3) and math.isclose(math.cos(a), 0.0, abs_tol=1e-3)
    scale, cx, cy = float(view["Scale"]), float(view["X"]), float(view["Y"])
    assert cy == 0.0  # sensor horizontally centred
    win = load()["Window Geometry"]
    width_px, height_px = win["Width"] - 330, win["Height"] - 130  # minus Displays dock, menu/tool/status bars
    # Everything drawn: fan +/-75 deg to 2.0 m plus ticks/labels (|y| <= 2.05), status text down to
    # x = -0.45 m, approach arrow up to x = 2.30 m.
    assert 2.05 * scale <= width_px / 2
    assert (cx - (-0.45)) * scale <= height_px / 2
    assert (2.30 - cx) * scale <= height_px / 2
    assert cx > 0.5  # the sensor (x = 0) sits in the lower part of the view


def test_default_displays():
    d = displays(load())
    markers = d["rviz_default_plugins/MarkerArray"]
    assert markers["Enabled"] is True
    assert markers["Topic"]["Value"] == "/radar/markers"
    assert markers["Topic"]["Reliability Policy"] == "Reliable"  # publisher is Reliable
    for ns in ("guides", "current_points", "history", "nearest", "approach", "status"):
        assert markers["Namespaces"][ns] is True
    grid = d["rviz_default_plugins/Grid"]
    assert grid["Enabled"] is True and float(grid["Alpha"]) <= 0.25 and float(grid["Cell Size"]) == 0.25

    scan = d["rviz_default_plugins/LaserScan"]  # diagnostic only: no double rendering by default
    assert scan["Enabled"] is False
    assert scan["Topic"]["Value"] == "/scan"
    assert scan["Topic"]["Reliability Policy"] == "Best Effort"  # /scan publisher is SensorDataQoS
    assert d["rviz_default_plugins/Axes"]["Enabled"] is False
