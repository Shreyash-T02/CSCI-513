import math

import pytest

from coord_core.cbf_api import CbfStatus, EgoState, PeerView, StopLine, cbf_filter
from coord_core.config import load_params
from coord_core.nominal import NominalController

P = load_params()
DT = P.dt


def ego_at(s, v, x=None, yaw=0.0):
    return EgoState(x=s if x is None else x, y=0.0, yaw=yaw, v=v, steer=0.0, path_id=0, s=s,
                    radius=P.vehicle.radius)


def step(s, v, a):
    a = max(-P.vehicle.a_brake, min(P.vehicle.a_max, a))
    v_new = max(0.0, min(P.vehicle.v_max, v + a * DT))
    return s + (v + v_new) / 2 * DT, v_new


def test_no_constraints_passes_u_nom_through():
    u, status, diag = cbf_filter(ego_at(0.0, 0.3), [], (0.7, 0.0), None, P)
    assert u == (0.7, 0.0) and status is CbfStatus.OK
    assert diag["active"] == []


def test_stops_before_line_from_v_max_at_approach_horizon():
    s_stop = 10.0
    s, v = s_stop - P.lock.approach_horizon, P.vehicle.v_max
    nominal = NominalController(P.vehicle.v_max, P)
    for _ in range(int(20 / DT)):
        u, status, _ = cbf_filter(ego_at(s, v), [], nominal(v), StopLine(0, s_stop), P)
        assert status is not CbfStatus.INFEASIBLE_FALLBACK
        s, v = step(s, v, u[0])
        assert s <= s_stop + 1e-6
    assert v < 0.05 and s > s_stop - 0.2      # it actually gets close, not stuck far away


def test_head_on_pair_keeps_safe_gap():
    """Two cars drive at each other; each filters on the other's exact state."""
    d_req = 2 * P.vehicle.radius + P.cbf.d_min
    s0, v0, s1, v1 = 0.0, P.vehicle.v_max, 4.0, P.vehicle.v_max   # car1 drives toward -x
    nominal = NominalController(P.vehicle.v_max, P)
    for _ in range(int(15 / DT)):
        e0, e1 = ego_at(s0, v0), ego_at(-s1, v1, x=s1, yaw=math.pi)
        e1 = EgoState(x=s1, y=0.0, yaw=math.pi, v=v1, steer=0.0, path_id=1, s=-s1,
                      radius=P.vehicle.radius)
        pv1 = PeerView(1, (s1, 0.0), (-v1, 0.0), P.vehicle.radius, 0.0, 0.0, True)
        pv0 = PeerView(0, (s0, 0.0), (v0, 0.0), P.vehicle.radius, 0.0, 0.0, True)
        u0, _, _ = cbf_filter(e0, [pv1], nominal(v0), None, P)
        u1, _, _ = cbf_filter(e1, [pv0], nominal(v1), None, P)
        s0, v0 = step(s0, v0, u0[0])
        x1, v1 = step(-s1, v1, u1[0])
        s1 = -x1
        assert s1 - s0 >= d_req - 1e-6
    assert v0 < 0.05 and v1 < 0.05


def test_unknown_peer_uses_worst_case_margin():
    ego = ego_at(0.0, 0.5)
    near = PeerView(1, (1.0, 0.0), (0.0, 0.0), 0.2, 0.1, 0.0, True)
    a_known = cbf_filter(ego, [near], (1.0, 0.0), None, P)[0][0]
    a_unknown = cbf_filter(ego, [PeerView(1, (1.0, 0.0), (0.0, 0.0), 0.2, 0.9, 0.0, False)],
                           (1.0, 0.0), None, P)[0][0]
    assert a_unknown < a_known


def test_oncoming_car_in_other_lane_does_not_brake_us():
    ego = ego_at(0.0, 0.5)
    lane_gap = 0.8      # opposite lanes 0.4 m either side of the center line
    other = PeerView(1, (1.0, lane_gap), (-0.5, 0.0), 0.2, 0.05, 0.0, True)
    u, status, _ = cbf_filter(ego, [other], (0.5, 0.0), None, P)
    assert status is CbfStatus.OK


def test_crossing_car_is_seen_before_it_enters_our_lane():
    ego = ego_at(0.0, 0.5)
    # 0.75 m to the side is just outside our corridor if it stays put, but it is
    # driving into our lane within our stopping time.
    crossing = PeerView(1, (0.5, -0.75), (0.0, 0.5), 0.2, 0.05, 0.0, True)
    still = PeerView(1, (0.5, -0.75), (0.0, 0.0), 0.2, 0.05, 0.0, True)
    a_cross = cbf_filter(ego, [crossing], (0.5, 0.0), None, P)[0][0]
    a_still = cbf_filter(ego, [still], (0.5, 0.0), None, P)[0][0]
    assert a_still == 0.5 and a_cross < 0.5


def test_infeasible_returns_max_braking_and_never_raises():
    ego = ego_at(9.9, P.vehicle.v_max)
    u, status, _ = cbf_filter(ego, [], (1.0, 0.0), StopLine(0, 10.0), P)
    assert status is CbfStatus.INFEASIBLE_FALLBACK
    assert u[0] == pytest.approx(-P.vehicle.a_brake)


def test_nominal_tracks_and_saturates():
    nom = NominalController(0.5, P)
    assert nom(0.5) == (0.0, 0.0)
    assert nom(0.0)[0] == P.vehicle.a_max
    assert nom(5.0)[0] == -P.vehicle.a_brake


def test_stop_line_bound_is_one_step_invariant_everywhere():
    """Lemma 1 of the report, checked on the code: from any state with h_stop >= 0 the
    bound is feasible (>= -a_brake) and one step under it keeps h_stop >= 0."""
    import random
    from coord_core.cbf_api import _brake_to_line
    a_b, dt, rng = 0.8, 0.05, random.Random(0)
    for _ in range(200_000):
        v = rng.choice([0.0, 1e-4, 9e-4, rng.uniform(0.0, 0.5)])
        room = v * v / (2 * a_b) + rng.choice([0.0, 1e-9, rng.uniform(0.0, 0.5)])
        bound = _brake_to_line(v, room, a_b, dt)
        assert bound >= -a_b - 1e-9
        a = max(min(bound, 1.0), -a_b)
        if v + a * dt < 0.0:                      # stops within the step, never reverses
            ds, v1 = v * v / (2 * -a), 0.0
        else:
            ds, v1 = v * dt + 0.5 * a * dt * dt, v + a * dt
        assert room - ds - v1 * v1 / (2 * a_b) >= -1e-9
