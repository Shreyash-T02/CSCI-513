"""Unit tests: battery % / time left, drive safety, the twin <-> map anchor, the twin's motion.
    cd scripts/twin_dashboard && python3 -m pytest -q tests
"""
import math
import sys
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
CFG = yaml.safe_load(open(HERE / "twin_dashboard.yaml"))

from drive import DriveGuard, blocked  # noqa: E402
from geometry import anchor_from, compose, inverse  # noqa: E402
from status import Battery, Rates, dot, parse_tegrastats, percent_from_voltage, wifi_bars  # noqa: E402


# ------------------------------------------------------------------ battery
def test_percent_curve_is_not_linear_and_clamps():
    c = CFG["battery"]["curve"]
    assert percent_from_voltage(12.6, c) == 100
    assert percent_from_voltage(13.0, c) == 100
    assert percent_from_voltage(9.6, c) == 0
    assert percent_from_voltage(9.0, c) == 0
    mid = percent_from_voltage(11.1, c)          # linear 9.6..12.6 would give 50 %
    assert 10 < mid < 30


def test_battery_skips_samples_under_load():
    b = Battery(CFG["battery"])
    b.add(0.0, 11.9)
    b.motors_active(1.0)
    for t in (1.1, 1.5, 2.0, 2.5):
        b.add(t, 11.0)                           # voltage sag while driving: ignored
    assert b.volts() == pytest.approx(11.9)
    b.add(10.0, 11.85)                           # resting again
    assert b.volts() > 11.8


def test_battery_time_left_from_discharge_rate():
    b = Battery(CFG["battery"])
    for i in range(0, 301, 5):                   # 0.6 V over 5 minutes from 12.0 V
        b.add(float(i), 12.0 - 0.6 * i / 300)
    r = b.rate_pct_per_min()
    assert r is not None and r < 0
    left = b.minutes_left()
    assert left is not None and abs(left - b.percent() / -r) < 1e-6


def test_battery_no_time_left_without_enough_history():
    b = Battery(CFG["battery"])
    for i in range(10):
        b.add(float(i), 11.9)
    assert b.minutes_left() is None
    assert b.level() == "ok"


def test_battery_levels():
    for v, lvl in ((11.5, "ok"), (10.4, "low"), (9.9, "critical")):
        b = Battery(CFG["battery"])
        b.add(0.0, v)
        assert b.level() == lvl


# ------------------------------------------------------------------ status helpers
def test_tegrastats_parse():
    line = ("RAM 2345/3964MB (lfb 25x4MB) SWAP 0/1982MB CPU [12%@1479,5%@1479,30%@1479,1%@1479] "
            "EMC_FREQ 0% GR3D_FREQ 17% PLL@36C CPU@41.5C PMIC@50C GPU@38C")
    v = parse_tegrastats(line)
    assert v == {"ram_used_mb": 2345, "ram_total_mb": 3964, "cpu_pct": 12, "gpu_pct": 17, "temp_c": 41.5}


def test_wifi_bars():
    th = CFG["jetson"]["wifi_bars_dbm"]
    assert [wifi_bars(d, th) for d in (-50, -60, -70, -80, -90, None)] == [4, 3, 2, 1, 0, 0]


def test_rates_and_dots():
    r = Rates()
    for i in range(21):
        r.tick("lidar", 10.0 + i / 10)           # 10 Hz
    g = r.get("lidar", 12.05)
    assert g["hz"] == pytest.approx(10, abs=0.5)
    assert dot(g, 12, 0.6, 2.0) == "green"
    assert dot(g, 30, 0.6, 2.0) == "amber"
    assert dot(r.get("lidar", 20.0), 12, 0.6, 2.0) == "red"
    assert dot(r.get("never"), 12, 0.6, 2.0) == "red"


# ------------------------------------------------------------------ anchor
@pytest.mark.parametrize("robot,twin", [((0, 0, 0), (-21.7, -12.9, -0.49)),
                                        ((1.2, -0.4, 2.0), (5.0, 3.0, -1.0)),
                                        ((-3.0, 2.0, -3.1), (0.0, 0.0, 3.1))])
def test_anchor_maps_robot_pose_to_clicked_pose(robot, twin):
    a = anchor_from(robot, twin)
    got = compose(a, robot)
    assert got[0] == pytest.approx(twin[0]) and got[1] == pytest.approx(twin[1])
    assert math.cos(got[2] - twin[2]) == pytest.approx(1.0)


def test_anchor_moves_with_the_robot():
    a = anchor_from((0, 0, 0), (10, 10, math.pi / 2))     # robot's +x is campus +y
    moved = compose(a, (1.0, 0.0, 0.0))                   # robot drove 1 m ahead
    assert moved[0] == pytest.approx(10) and moved[1] == pytest.approx(11)


def test_inverse():
    p = (1.0, 2.0, 0.7)
    q = compose(p, inverse(p))
    assert q == pytest.approx((0, 0, 0), abs=1e-12)


# ------------------------------------------------------------------ drive safety
def guard():
    return DriveGuard(dict(CFG["drive"], start_mode="sim"))


def test_dead_man_timeout():
    g = guard()
    g.request(0.0, 0.3, 0, 0)
    assert g.command(0.1)[0] == pytest.approx(0.3)
    assert g.command(0.0 + CFG["drive"]["timeout_s"] + 0.01) == (0, 0, 0)


def test_caps_and_slow():
    g = guard()
    g.request(0.0, 5.0, -5.0, 5.0)
    vx, vy, wz = g.command(0.0)
    assert (vx, vy, wz) == (CFG["drive"]["max_linear"], -CFG["drive"]["max_lateral"], CFG["drive"]["max_angular"])
    g.request(0.0, 5.0, 0, 0, slow=True)
    assert g.command(0.0)[0] == pytest.approx(CFG["drive"]["max_linear"] * CFG["drive"]["slow_factor"])


def test_real_robot_needs_drive_mode_and_arm():
    g = guard()
    g.request(0.0, 0.2, 0, 0)
    assert g.real_command(0.0) is None                     # sim only
    assert g.arm(True) is False                            # cannot arm outside Drive
    g.set_mode("drive")
    assert g.real_command(0.0) is None                     # not armed
    assert g.arm(True) is True
    assert g.real_command(0.0)[0] == pytest.approx(0.2)
    g.set_mode("sim")
    assert g.armed is False and g.real_command(0.0) is None


def test_estop_latches_and_blocks_arming():
    g = guard()
    g.set_mode("drive")
    g.arm(True)
    g.trigger_estop()
    g.request(0.0, 0.2, 0, 0)
    assert g.real_command(0.0) is None and g.command(0.0) == (0, 0, 0)
    assert g.arm(True) is False
    g.reset_estop()
    assert g.arm(True) is True


def test_lidar_stop_only_in_travel_direction():
    wall_ahead = [(0.3, y / 10) for y in range(-5, 6)]
    assert blocked(wall_ahead, 0.2, 0, 0.35, 0.2) == pytest.approx(0.3)
    assert blocked(wall_ahead, -0.2, 0, 0.35, 0.2) is None          # reversing away
    assert blocked(wall_ahead, 0, 0.2, 0.35, 0.2) is None           # strafing sideways
    g = guard()
    g.c = dict(g.c, lidar_stop=True)              # the yaml may switch it off; test the stop itself
    g.request(0.0, 0.2, 0, 0.5)
    vx, vy, wz = g.command(0.0, wall_ahead)
    assert vx == 0 and wz == pytest.approx(0.5) and "lidar stop" in g.reason
    beside = [(0.05, -0.18), (0.0, 0.18)]           # a person or stand level with the robot's body
    assert blocked(beside, 0.2, 0, 0.35, 0.2, 0.15, 0.13) is None
    g.c = dict(g.c, lidar_stop=False)
    g.request(0.0, 0.2, 0, 0.5)
    assert g.command(0.0, wall_ahead)[0] == pytest.approx(0.2)    # off: never stopped by the lidar


# ------------------------------------------------------------------ twin (needs mujoco + fetched assets)
def _twin():
    pytest.importorskip("mujoco")
    from twin import Twin
    toolkit = HERE.parents[1]
    if not (toolkit / CFG["twin"]["assets_dir"] / CFG["twin"]["scene"]).exists():
        pytest.skip("twin assets not fetched")
    return Twin(CFG["twin"], toolkit)


def test_twin_set_pose_round_trip():
    tw = _twin()
    for p in ((0.0, 0.0, 0.0), (-21.0, 5.0, 2.5), (3.0, -4.0, -1.2)):
        tw.set_pose(p)
        got = tw.pose()
        assert got[:2] == pytest.approx(p[:2], abs=1e-6) and math.cos(got[2] - p[2]) == pytest.approx(1.0)


def test_twin_drives_like_the_robot():
    tw = _twin()
    tw.set_pose((0.0, 0.0, math.pi / 2))
    for _ in range(100):
        tw.drive((0.3, 0.0, 0.0), 0.02)        # 2 s at 0.3 m/s, facing campus +y
    x, y, yaw = tw.pose()
    expect = 0.3 * (2.0 - CFG["twin"]["dead_time_s"]) - 0.3 ** 2 / (2 * CFG["twin"]["accel"])
    assert y == pytest.approx(expect, abs=0.05) and abs(x) < 0.02
    tw.set_pose((0.0, 0.0, 0.0))
    for _ in range(100):
        tw.drive((0.0, 0.0, 0.5), 0.02)
    assert tw.pose()[2] > 0.7                  # +angular.z turns left (CCW), ROS convention


# ------------------------------------------------------------------ CSCI-513 tests (team code + engine)
REPO = HERE.parents[2]


def _team():
    if not (REPO / "coord_core").is_dir():
        pytest.skip("not inside a CSCI-513 checkout")


def test_scenario_run_one_car_at_a_time():
    """Whichever request is heard first goes first (either order is correct, as in the team's
    ros_test.sh); the other car must wait at its line. Safety, liveness and mutual exclusion count."""
    _team()
    from scenario_run import ScenarioRun
    trace = f"trace:{REPO / 'config/traces/wifi_jetauto_20261108.txt'}"
    for delay in ("const:0", trace):
        r = ScenarioRun(REPO, "hil_cross_2", delay=delay, overrides={"vehicle.v_max": 0.25})
        while not r.done:
            r.step()
        res = r.result()
        assert res["pass"] and sorted(res["order"]) == [0, 1]
        assert all(c["ok"] for c in res["checks"])


def test_scenario_run_robot_mode_drives_a_robot():
    """Car 0 is a robot that only follows the Agent's speed + lane-keeping commands (0.15 s late)."""
    _team()
    from scenario_run import ScenarioRun
    r = ScenarioRun(REPO, "hil_cross_2", overrides={"vehicle.v_max": 0.25}, robot_car0=True)
    pose, pending = list(r.start0), []
    while not r.done:
        _, tw = r.step(tuple(pose), r.k * r.dt)
        pending.append(tw or (0, 0, 0))
        vx, vy, wz = pending.pop(0) if len(pending) > 3 else (0, 0, 0)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose[0] += (c * vx - s * vy) * r.dt
        pose[1] += (s * vx + c * vy) * r.dt
        pose[2] += wz * r.dt
    assert r.result()["pass"]


def test_clearance_and_rotation_with_synthetic_scans():
    _team()
    from scenario_run import ScenarioRun, best_rotation, car0_samples, clearance
    r = ScenarioRun(REPO, "hil_cross_2")
    samples = car0_samples(r.path0, 0.0)                    # 2.8 m straight ahead
    assert clearance(samples, r.start0, [], 0.2, 0.15)[0]
    side_wall = [(x / 10, 0.8) for x in range(0, 30)]       # wall 0.8 m to the left: clear
    assert clearance(samples, r.start0, side_wall, 0.2, 0.15)[0]
    box_ahead = [(1.5, y / 10) for y in range(-2, 3)]       # box on the lane 1.5 m ahead: blocked
    ok, blocked, _ = clearance(samples, r.start0, box_ahead, 0.2, 0.15)
    assert not ok and len(blocked) == 5
    assert best_rotation(samples, r.start0, box_ahead, 0.2, 0.15) not in (None, 0)
    room = [(x / 10, y) for x in range(-30, 31) for y in (-0.3, 0.3)] + [(x, y / 10) for x in (-0.3, 0.3) for y in range(-30, 31)]
    assert best_rotation(samples, r.start0, room, 0.2, 0.15) is None     # boxed in: nothing fits


def test_twin_occupancy_marks_buildings_not_streets():
    tw = _twin()
    x, y, _ = tw.home
    assert not tw.occupied([[x, y]])[0]                     # the spawn point is on a street
    import numpy as np
    g = np.mgrid[-50:50:1.0, -40:40:1.0].reshape(2, -1).T
    share = tw.occupied(g).mean()
    assert 0.1 < share < 0.6                                # buildings and trees, but mostly open
