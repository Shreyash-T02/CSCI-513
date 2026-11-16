"""ROS-free tests of ros2_ws/src/coord_ros/coord_ros/bridge.py (no ROS install needed)."""

import math
import sys
import threading
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "coord_ros"))

from coord_ros.bridge import (AgentRunner, DriveCommand, HwAdapterCore, LaneTracker,  # noqa: E402
                              VelocityEstimator, carstate_from_ros, carstate_to_ros,
                              lane_keeping, lock_from_ros, lock_to_ros, to_world)

from coord_core.agent import Agent  # noqa: E402
from coord_core.config import load_params  # noqa: E402
from coord_core.messages import BROADCAST, CarState, LockKind, LockMsg  # noqa: E402
from fastsim.channel import Channel  # noqa: E402
from fastsim.dynamics import Path as LanePath  # noqa: E402
from fastsim.scenarios import load_scenario  # noqa: E402

P = load_params()


def test_carstate_round_trip():
    cs = CarState(3, 17, 1.25, (0.5, -2.0), (0.1, 0.2), 1.5, 0.2, 0.3, 2, 4.5)
    assert carstate_from_ros(carstate_to_ros(cs, SimpleNamespace())) == cs


@pytest.mark.parametrize("msg", [
    LockMsg(LockKind.REQUEST, 0, 1, BROADCAST, 4, eta_enter=3.0, eta_exit=5.5, stamp=1.0),
    LockMsg(LockKind.ACK, 0, 2, 1, 4, stamp=1.1),
    LockMsg(LockKind.RELEASE, 0, 1, BROADCAST, 4, stamp=9.0),
])
def test_lock_round_trip(msg):
    ros = lock_to_ros(msg, SimpleNamespace())
    assert isinstance(ros.kind, int)
    assert lock_from_ros(ros) == msg


def test_lane_tracker_straight_and_corner():
    straight = LaneTracker(LanePath(0, [(-8.0, -0.4), (8.0, -0.4)]))
    s, e_lat, e_head = straight.locate(0.0, -0.3, 0.1)
    assert s == pytest.approx(8.0) and e_lat == pytest.approx(0.1) and e_head == pytest.approx(0.1)
    assert straight.locate(9.0, -0.4, 0.0)[0] == pytest.approx(17.0)     # past the end
    corner = LaneTracker(LanePath(1, [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]))
    s, e_lat, _ = corner.locate(2.1, 1.0, math.pi / 2)
    assert s == pytest.approx(3.0) and e_lat == pytest.approx(-0.1)      # right of the lane


def test_velocity_estimator_tracks_constant_speed():
    est = VelocityEstimator(window=0.2)
    for k in range(60):
        v = est.update(k * 0.033, 0.25 * k * 0.033, 0.0, 0.0)
    assert v == pytest.approx(0.25, rel=1e-6)
    assert VelocityEstimator().update(0.0, 1.0, 1.0, 0.0) == 0.0        # one pose: no speed


def test_velocity_estimator_ignores_slam_jumps_and_split_tf_updates():
    """The JetAuto's TF: updates 0.05 ms apart, and a 4 cm SLAM correction mid-drive."""
    est = VelocityEstimator(window=0.2)
    t, x, vs = 0.0, 0.0, []
    for k in range(200):
        t += 0.02 if k % 2 else 0.00005                     # map->odom, then odom->base
        x += 0.08 * (0.02 if k % 2 else 0.00005)
        if k == 100:
            x += 0.04                                       # SLAM correction
        vs.append(est.update(t, x, 0.0, 0.0))
    assert est.corrections == 1
    assert max(vs[20:]) == pytest.approx(0.08, abs=0.005)
    assert min(vs[20:]) == pytest.approx(0.08, abs=0.005)


def test_lane_keeping_pulls_back():
    lat, wz, steer = lane_keeping(0.1, 0.2, "mecanum", 0.3, 0.195)
    assert lat < 0 and wz < 0 and steer == 0.0
    _, wz, steer = lane_keeping(0.1, 0.0, "ackermann", 0.3, 0.195)
    assert steer < 0 and wz < 0


def test_hw_adapter_clamps_and_watchdog():
    hw = HwAdapterCore(v_max=0.5, lateral_max=0.1, yaw_rate_max=1.0, timeout=0.3)
    assert hw.output(0.0) == (0.0, 0.0, 0.0)                              # nothing yet
    hw.on_cmd(1.0, DriveCommand(1.0, 0.5, 0.9, 0.5, -3.0, 0.0))
    assert hw.output(1.1) == (0.5, 0.1, -1.0)
    assert hw.output(1.31) == (0.0, 0.0, 0.0)                             # stale command
    hw.on_cmd(2.0, DriveCommand(2.0, 0.0, 0.3, 0.0, 0.0, 0.0))
    hw.estop = True
    assert hw.output(2.0) == (0.0, 0.0, 0.0)


def test_hw_adapter_rate_limits_setpoint_but_not_safety_stops():
    hw = HwAdapterCore(v_max=0.5, timeout=0.3, accel=1.0, decel=3.7)
    outs = []
    for k in range(12):                                             # a step to 0.5 m/s,
        hw.on_cmd(k * 0.05, DriveCommand(k * 0.05, 0.0, 0.5, 0.0, 0.0, 0.0))   # refreshed
        outs.append(hw.output(k * 0.05)[0])
    assert outs[1] == pytest.approx(0.05) and outs[-1] == pytest.approx(0.5)  # 1 m/s^2 ramp
    hw.on_cmd(0.6, DriveCommand(0.6, 0.0, 0.0, 0.0, 0.0, 0.0))     # a step down to 0
    assert hw.output(0.6)[0] == pytest.approx(0.5 - 3.7 * 0.05)
    hw.estop = True
    assert hw.output(0.65)[0] == 0.0                                 # e-stop: zero at once


def test_to_world():
    x, y, yaw = to_world(1.0, 0.0, 0.0, (2.0, 3.0, math.pi / 2))
    assert (x, y, yaw) == pytest.approx((2.0, 4.0, math.pi / 2))


def _runner(car_id=0, path_id=0):
    sc = load_scenario("intersection_4")
    return AgentRunner(Agent(car_id, path_id, sc.regions, P), sc.paths[path_id], P), sc


def test_tick_before_odom_keeps_inbox():
    r, _ = _runner()
    peer = CarState(1, 1, 0.0, (0.4, -6.0), (0.0, 0.5), 1.5, 0.2, 1.57, 1, 2.0)
    r.push(peer)
    assert r.tick(0.0) is None
    r.set_pose(-6.0, -0.4, 0.0, 0.5)
    cmd, outbox, diag = r.tick(0.05)
    assert r.agent.peers.latest(1) == peer                               # was not lost
    assert 0.0 <= cmd.speed <= P.vehicle.v_max
    assert any(isinstance(m, CarState) for m, _ in outbox)


@pytest.mark.parametrize("stamp", [0., 2., float("nan")])
def test_stale_or_future_odom_stops_without_rebroadcasting(stamp):
    r, _ = _runner()
    r.set_pose(-6., -.4, .1, .3, stamp=stamp)
    cmd, outbox, diag = r.tick(1.)
    assert (cmd.speed, cmd.lateral_speed, cmd.yaw_rate) == (0., 0., 0.)
    assert not outbox and diag["cbf"] == "STALE_ODOMETRY"
    assert all(a == 0 for a in r.agent.in_flight)
    r.set_pose(-6., -.4, 0., 0., stamp=1.05)
    assert r.tick(1.05)[2]["cbf"] != "STALE_ODOMETRY"


def test_broadcast_preserves_measurement_timestamp():
    r, _ = _runner()
    r.set_pose(-6., -.4, 0., .3, stamp=1.)
    _, outbox, _ = r.tick(1.1)
    states = [m for m, _ in outbox if isinstance(m, CarState)]
    assert states and states[0].stamp == 1.


def test_concurrent_pushes_are_all_consumed():
    r, _ = _runner()
    r.set_pose(-6.0, -0.4, 0.0, 0.5)
    n = 400

    def producer(cid):
        for k in range(1, n + 1):
            r.push(CarState(cid, k, k * 0.01, (0.4, -6.0), (0.0, 0.5), 1.5, 0.2, 1.57, 1, 2.0))

    threads = [threading.Thread(target=producer, args=(c,)) for c in (1, 2, 3)]
    for th in threads:
        th.start()
    t = 0.0
    while any(th.is_alive() for th in threads):
        r.tick(t)
        t += 0.05
    r.tick(t)
    assert [r.agent.peers.latest(c).seq for c in (1, 2, 3)] == [n, n, n]


def test_velocity_controlled_cars_cross_intersection():
    """intersection_4 driven through the HIL command path: pose in, speed setpoint out.

    Each 'robot' tracks its speed setpoint after the measured actuation delay, like the
    JetAuto does with /controller/cmd_vel, and the cars talk over a delayed, lossy channel.
    """
    sc = load_scenario("intersection_4")
    dt = P.dt
    lag = int(round(P.vehicle.t_act / dt))
    runners = {c.id: AgentRunner(Agent(c.id, c.path, sc.regions, P, v_des=c.v_des),
                                 sc.paths[c.path], P) for c in sc.cars}
    state = {c.id: [c.s0, c.v0] for c in sc.cars}
    pending = {c.id: deque([c.v0] * lag) for c in sc.cars}
    rng = np.random.default_rng(5)
    ch = Channel(rng, list(runners), delay="lognormal:0.05,0.15", loss="ge:0.01,0.3")
    min_gap = math.inf
    for k in range(int(sc.duration / dt)):
        t = k * dt
        for dst, msgs in ch.deliver(t).items():
            for m in msgs:
                runners[dst].push(m)
        for cid, r in runners.items():
            s, v = state[cid]
            x, y = sc.paths[r.agent.path_id].pos(s)
            r.set_pose(x, y, sc.paths[r.agent.path_id].heading(s), v)
            cmd, outbox, _ = r.tick(t)
            for m, dst in outbox:
                ch.send(m, cid, dst, t)
            pending[cid].append(cmd.speed)
        for cid in runners:
            v = pending[cid].popleft()
            state[cid][0] += v * dt
            state[cid][1] = v
        pos = {cid: sc.paths[runners[cid].agent.path_id].pos(state[cid][0]) for cid in runners
               if state[cid][0] < sc.paths[runners[cid].agent.path_id].length}
        ids = sorted(pos)
        for i in range(len(ids)):
            for j in range(i + 1, len(ids)):
                min_gap = min(min_gap, math.dist(pos[ids[i]], pos[ids[j]]))
        if all(state[c][0] >= sc.paths[runners[c].agent.path_id].length for c in runners):
            break
    assert all(state[c][0] >= sc.paths[runners[c].agent.path_id].length for c in runners)
    assert min_gap > 2 * P.vehicle.radius


def test_velocity_estimator_rejects_jump_at_20hz_but_follows_real_acceleration():
    est = VelocityEstimator(window=0.2, a_max=3.0)
    t = x = v = 0.0
    vs = []
    for k in range(100):                                     # 20 Hz TF sampling
        t += 0.05
        v = min(v + 1.5 * 0.05, 0.6)                         # real 1.5 m/s^2 ramp to 0.6
        x += v * 0.05 + (0.04 if k == 60 else 0.0)           # one 4 cm SLAM jump at k = 60
        vs.append(est.update(t, x, 0.0, 0.0))
    assert est.corrections == 1
    assert max(vs) <= 0.6 + 1e-9
    assert vs[-1] == pytest.approx(0.6)


def test_velocity_estimator_starts_while_moving_fast():
    est = VelocityEstimator(window=0.2)
    vs = [est.update(k * 0.05, 0.6 * k * 0.05, 0.0, 0.0) for k in range(40)]
    assert est.corrections == 0
    assert vs[-1] == pytest.approx(0.6)
