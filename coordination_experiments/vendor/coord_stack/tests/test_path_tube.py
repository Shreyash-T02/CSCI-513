"""Lane-aware certificates must retain uncertainty and reject contract violations."""
from dataclasses import replace
import math

import numpy as np
import pytest

from coord_core.cbf.path_tube import distance, tube
from coord_core.cbf_api import EgoState, PeerView, CbfStatus, cbf_filter
from coord_core.config import load_params
from coord_core.messages import CarState

P = load_params(overrides={'cbf.backend': 'lane_qp'})


def pair(separation=.8, known=True):
    routes = {0: ((0., 0.), (10., 0.)), 1: ((10., separation), (0., separation))}
    report = CarState(1, 1, 0., (0., separation), (0., 0.), 3.7, .2, math.pi, 1, 10.)
    peer = PeerView(1, report.p, report.v, .2, .155, .5*3.7*.155**2, known,
                    path_id=1, s=10., s_meas=10., accel_bound=3.7)
    ego = EgoState(0., 0., 0., 0., 0., 0, 0., lane_context={
        'routes': routes, 'reports': {1: report}, 's_current': 0., 'p_current': (0., 0.)})
    return ego, peer


def test_forward_lane_can_pass_stopped_opposing_peer_with_full_age_bounds():
    ego, peer = pair()
    _, old_status, _ = cbf_filter(replace(ego, lane_context=None), [peer], (.5, 0.), None, P)
    assert old_status is CbfStatus.INFEASIBLE_FALLBACK
    u, status, diag = cbf_filter(ego, [peer], (.5, 0.), None, P)
    assert u[0] > 0 and status is not CbfStatus.INFEASIBLE_FALLBACK
    row, = diag['rows']
    assert row['position_margin'] == peer.margin
    assert row['velocity_error'] == pytest.approx(3.7*.155)
    assert row['clearance'] == pytest.approx(.76)  # radii + gap + transfer + sampling
    assert row['h'] >= 0


def test_lane_width_cannot_override_required_clearance_and_transfer_margins():
    ego, peer = pair(.72)
    u, status, diag = cbf_filter(ego, [peer], (.5, 0.), None, P)
    assert status is CbfStatus.INFEASIBLE_FALLBACK and u[0] == -P.vehicle.a_brake
    assert diag['reason'] == 'backup_tubes_overlap'


def test_unknown_peer_remains_fail_safe_with_published_routes():
    ego, peer = pair(known=False)
    u, _, diag = cbf_filter(ego, [peer], (.5, 0.), None, P)
    assert u[0] == -P.vehicle.a_brake and diag['reason'] == 'unknown_peer'


@pytest.mark.parametrize('bad', ['own_pose', 'peer_pose', 'missing_lane', 'own_nan', 'report_nan'])
def test_bad_lane_contract_stops_instead_of_dropping_a_peer(bad):
    ego, peer = pair()
    if bad == 'own_pose':
        ego.lane_context['p_current'] = (0., .03)
    elif bad == 'peer_pose':
        r = ego.lane_context['reports'][1]
        ego.lane_context['reports'][1] = replace(r, p=(0., 2.))
    elif bad == 'own_nan':
        ego.lane_context['p_current'] = (math.nan, 0.)
    elif bad == 'report_nan':
        r = ego.lane_context['reports'][1]
        ego.lane_context['reports'][1] = replace(r, s=math.nan)
    else:
        ego.lane_context['routes'].pop(1)
    u, status, diag = cbf_filter(ego, [peer], (.5, 0.), None, P)
    assert u[0] == -P.vehicle.a_brake and status is CbfStatus.INFEASIBLE_FALLBACK
    assert diag['reason'] == 'lane_contract_violation'


def test_finished_report_does_not_make_a_parked_body_disappear():
    ego, peer = pair()
    ego.lane_context['routes'][1] = ((0., 0.), (.5, 0.))
    r = ego.lane_context['reports'][1]
    ego.lane_context['reports'][1] = replace(r, p=(1e6, 1e6), s=1e6+.5)
    peer = replace(peer, p=(1e6, 1e6), s=1e6+.5, s_meas=1e6+.5)
    _, status, diag = cbf_filter(ego, [peer], (.5, 0.), None, P)
    assert status is CbfStatus.INFEASIBLE_FALLBACK
    assert diag['reason'] == 'backup_tubes_overlap'


def test_exact_segment_geometry_includes_crossings_corners_and_stationary_points():
    a = np.array([[0., 0.], [1., 0.], [1., 1.]])
    b = np.array([[.5, -.5], [.5, .5]])
    assert distance(a, b) == 0.
    assert distance(a, np.array([[2., 1.], [2., 1.]])) == pytest.approx(1.)
    cut = tube(((0., 0.), (1., 0.), (1., 1.)), .5, 1.5)
    np.testing.assert_allclose(cut, [[.5, 0.], [1., 0.], [1., .5]])
