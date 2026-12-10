import math

import pytest

from coord_core.cbf_api import EgoState
from coord_core.config import load_params
from coord_core.lock.regions import Region
from coord_core.margin import predict_own, r_tau
from coord_core.messages import CarState
from coord_core.peer_table import PeerTable

P = load_params()


def state(cid=1, seq=0, stamp=0.0, p=(0.0, 0.0), v=(0.5, 0.0), path_id=0, s=0.0):
    return CarState(car_id=cid, seq=seq, stamp=stamp, p=p, v=v, a_max=1.0, radius=0.2,
                    heading=0.0, path_id=path_id, s=s)


def test_r_tau_zero_and_monotone():
    assert r_tau(0.0, 1.0) == 0.0
    values = [r_tau(t, 1.0) for t in (0.0, 0.1, 0.2, 0.5, 1.0)]
    assert values == sorted(values) and len(set(values)) == len(values)
    assert r_tau(0.2, 1.0, v_rel=0.5, dead_reckon=False) > r_tau(0.2, 1.0)


def test_dead_reckoned_position_matches_constant_velocity():
    table = PeerTable(own_id=0)
    table.update(state(stamp=1.0, p=(2.0, 1.0), v=(0.4, -0.2), s=3.0), t_recv=1.05)
    (view,) = table.views(t_now=1.3, params=P)
    tau = 0.3 + P.network.clock_eps
    assert view.tau == pytest.approx(tau)
    assert view.p == pytest.approx((2.0 + 0.4 * tau, 1.0 - 0.2 * tau))
    assert view.s == pytest.approx(3.0 + math.hypot(0.4, 0.2) * tau)
    assert view.margin == pytest.approx(r_tau(tau, 1.0))


def test_out_of_order_seq_is_ignored():
    table = PeerTable(own_id=0)
    assert table.update(state(seq=5, stamp=1.0, s=5.0), 1.0)
    assert not table.update(state(seq=4, stamp=0.9, s=4.0), 1.1)
    assert not table.update(state(seq=5, stamp=1.0, s=9.0), 1.1)
    assert table.latest(1).s == 5.0


def test_own_messages_are_ignored():
    table = PeerTable(own_id=1)
    assert not table.update(state(cid=1), 0.0)
    assert table.ids() == []


def test_peer_goes_unknown_exactly_past_tau_max():
    table = PeerTable(own_id=0)
    table.update(state(stamp=0.0), 0.0)
    eps, tau_max = P.network.clock_eps, P.network.tau_max
    (at_limit,) = table.views(t_now=tau_max - eps, params=P)
    (past,) = table.views(t_now=tau_max - eps + 1e-6, params=P)
    assert at_limit.known
    assert not past.known


def test_contenders_excludes_other_paths_and_cars_past_the_region():
    region = Region(id=0, intervals={0: (5.0, 7.0), 1: (5.0, 7.0)}, stop_offset=0.3)
    table = PeerTable(own_id=9)
    table.update(state(cid=1, path_id=0, s=2.0, v=(0.0, 0.0)), 0.0)    # approaching
    table.update(state(cid=2, path_id=1, s=6.0, v=(0.0, 0.0)), 0.0)    # inside
    table.update(state(cid=3, path_id=1, s=7.5, v=(0.0, 0.0)), 0.0)    # left the region
    table.update(state(cid=4, path_id=2, s=6.0, v=(0.0, 0.0)), 0.0)    # different road
    assert [pv.car_id for pv in table.contenders(region, 0.0, P)] == [1, 2]


def test_predict_own_moves_forward_and_does_not_reverse():
    ego = EgoState(x=0.0, y=0.0, yaw=0.0, v=0.5, steer=0.0, path_id=0, s=1.0)
    fwd = predict_own(ego, (1.0, 0.0), 0.1)
    assert fwd.v == pytest.approx(0.6)
    assert fwd.s == pytest.approx(1.0 + 0.055)
    assert fwd.x == pytest.approx(0.055)
    stop = predict_own(ego, (-10.0, 0.0), 0.1)
    assert stop.v == 0.0
    assert stop.s == pytest.approx(1.0 + 0.5 * 0.05 / 2)


def test_unknown_peer_is_not_dead_reckoned_past_tau_max():
    """A peer that went silent must not be assumed to keep driving: its extrapolation
    stops at tau_max, so position minus the UNKNOWN margin never passes its last report."""
    from coord_core.cbf_api import unknown_peer_margin
    from coord_core.config import load_params
    from coord_core.messages import CarState
    from coord_core.peer_table import PeerTable
    p = load_params()
    table = PeerTable(own_id=0)
    table.update(CarState(car_id=1, seq=1, stamp=0.0, p=(1.0, 0.0), v=(0.5, 0.0), a_max=3.7,
                          radius=0.2, heading=0.0, path_id=0, s=1.0), 0.0)
    for age in (0.6, 2.0, 30.0):
        (pv,) = table.views(age, p)
        assert not pv.known
        assert pv.s == 1.0 + 0.5 * p.network.tau_max
        assert pv.s - unknown_peer_margin(p) <= 1.0
