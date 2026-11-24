"""Forward-lane backup certificates using public geometry and received reports.

Certify disjoint swept stopping tubes, including bounded peer progress error,
one reaction cycle plus queued actuation, and subsequent guaranteed braking.
This requires every participant to follow its published lane within transfer_eps
and enforce this cooperative braking contract. It does not cover arbitrary XY
motion or an adversarial peer that ignores its braking obligations.
"""
from functools import lru_cache
import math

import numpy as np

from coord_core.cbf_api import CbfStatus, SAMPLING_BUFFER, _stop_bound


@lru_cache(maxsize=128)
def geometry(points):
    p = np.asarray(points, dtype=float)
    delta = np.diff(p, axis=0)
    lengths = np.linalg.norm(delta, axis=1)
    if not np.isfinite(p).all() or np.any(lengths <= 0):
        raise ValueError('Published lane must be a finite nondegenerate polyline')
    return p, np.r_[0., np.cumsum(lengths)], delta / lengths[:, None]


def position(points, s):
    p, cumulative, direction = geometry(points)
    i = int(np.clip(np.searchsorted(cumulative, s, side='right')-1, 0, len(direction)-1))
    return p[i] + direction[i]*(s-cumulative[i])


def tube(points, lo, hi):
    p, cumulative, _ = geometry(points)
    return np.vstack([position(points, lo), p[(cumulative > lo) & (cumulative < hi)],
                      position(points, hi)])


def distance(a, b):
    """Exact planar segment-pair distance, including crossings and point tubes."""
    p, u = a[:-1, None, :], np.diff(a, axis=0)[:, None, :]
    q, v = b[None, :-1, :], np.diff(b, axis=0)[None, :, :]
    def endpoint(point, start, delta):
        t = np.clip(np.sum((point-start)*delta, axis=-1) /
                    np.maximum(np.sum(delta*delta, axis=-1), 1e-30), 0., 1.)
        return np.sum((point-start-t[..., None]*delta)**2, axis=-1)
    sq = np.minimum.reduce([endpoint(p, q, v), endpoint(p+u, q, v),
                            endpoint(q, p, u), endpoint(q+v, p, u)])
    cross = lambda x, y: x[..., 0]*y[..., 1]-x[..., 1]*y[..., 0]
    den = cross(u, v)
    safe_den = np.where(abs(den) > 1e-15, den, 1.)
    ta, tb = cross(q-p, v)/safe_den, cross(q-p, u)/safe_den
    intersects = (abs(den) > 1e-15) & (ta >= 0) & (ta <= 1) & (tb >= 0) & (tb <= 1)
    return math.sqrt(max(0., float(np.min(np.where(intersects, 0., sq)))))


def path_tube_filter(ego, peers, nominal, line, params, diag, finish):
    ctx = ego.lane_context
    routes, reports = ctx['routes'], ctx['reports']
    veh = params.vehicle
    eps = params.cbf.transfer_eps
    diag['model'] = 'forward_lane_stopping_tubes'
    try:
        own_path = routes[ego.path_id]
        if not np.isfinite([ctx['s_current'], *ctx['p_current']]).all():
            raise ValueError('Nonfinite own lane state')
        if np.linalg.norm(position(own_path, ctx['s_current'])-ctx['p_current']) > eps+1e-8:
            raise ValueError('own lane tracking exceeds transfer allowance')
        constraints = []
        reaction = max(veh.t_act, round(veh.t_act/params.dt)*params.dt) + params.dt
        for peer in peers:
            report = reports[peer.car_id]
            path = routes[peer.path_id]
            if not np.isfinite([report.s, *report.p, *report.v]).all():
                raise ValueError('Nonfinite peer lane report')
            gone = report.p == (1e6, 1e6) and report.s >= 1e6
            if gone:
                # Finished bodies may remain parked in MuJoCo. Do not erase them.
                lo = report.s-1e6
                hi = lo + veh.v_max*reaction + veh.v_max**2/(2*veh.a_brake)
            else:
                if np.linalg.norm(position(path, report.s)-report.p) > eps+1e-8:
                    raise ValueError('peer report is inconsistent with its published lane')
                if math.hypot(*report.v) > veh.v_max+1e-3:
                    raise ValueError('peer speed exceeds homogeneous lane capability')
                # Full r(tau) remains in the progress interval, not an XY disc.
                # Non-reversal intersects that interval with s >= s_reported.
                lo = max(report.s, peer.s-peer.margin)
                bound = peer.accel_bound or max(veh.a_bound, veh.a_max, veh.a_brake)
                upper_speed = min(veh.v_max, math.hypot(*report.v)+bound*(peer.tau+reaction))
                hi = (peer.s+peer.margin + veh.v_max*reaction
                      + upper_speed**2/(2*veh.a_brake))
            required = ego.radius+peer.radius+params.cbf.d_min+2*eps+SAMPLING_BUFFER
            constraints.append((peer, tube(path, lo, hi), required, [lo, hi]))
    except (KeyError, ValueError, TypeError, AttributeError, IndexError):
        return finish(-veh.a_brake, CbfStatus.INFEASIBLE_FALLBACK, 'lane_contract_violation')

    lower = max(-veh.a_brake, -ego.v/params.dt)
    upper = min(veh.a_max, (veh.v_max-ego.v)/params.dt)
    if line is not None:
        stop, h = _stop_bound(ego, line, params)
        upper = min(upper, stop)
        diag['min_h'] = min(diag['min_h'], h)
        diag['constraints'].append({'id': f'stop{line.region}', 'g': 1., 'c': stop})

    def margins(accel):
        v = max(0., min(veh.v_max, ego.v+accel*params.dt))
        end = ego.s + .5*(ego.v+v)*params.dt + v*v/(2*veh.a_brake)
        swept = tube(own_path, min(ctx['s_current'], ego.s), max(end, ego.s))
        return [distance(swept, swept_peer)-required
                for _, swept_peer, required, _ in constraints]

    if upper < lower:
        diag['blocking'] = [f'stop{line.region}'] if line is not None else ['actuator']
        return finish(-veh.a_brake, CbfStatus.INFEASIBLE_FALLBACK, 'stop_infeasible')
    backup = margins(lower)
    diag['min_h'] = min([diag['min_h'], *backup])
    if any(h < 0 for h in backup):
        diag['blocking'] = [f'tube{p.car_id}' for (p, _, _, _), h in zip(constraints, backup) if h < 0]
        return finish(-veh.a_brake, CbfStatus.INFEASIBLE_FALLBACK, 'backup_tubes_overlap')
    if any(h < 1e-8 for h in margins(upper)):
        lo, hi = lower, upper
        for _ in range(14):
            mid = (lo+hi)/2
            if all(h >= 1e-8 for h in margins(mid)):
                lo = mid
            else:
                hi = mid
        upper = lo
    accel = max(lower, min(upper, nominal[0]))
    for (peer, _, required, interval), h in zip(constraints, margins(accel)):
        diag['min_h'] = min(diag['min_h'], h)
        diag['rows'].append({'id': f'tube{peer.car_id}', 'g': 1., 'c': upper, 'h': h,
                             'peer_id': peer.car_id, 'progress_interval': interval,
                             'position_margin': peer.margin, 'age': peer.tau,
                             'velocity_error': peer.accel_bound*peer.tau,
                             'clearance': required})
    diag['accel_interval'] = [lower, upper]
    active = abs(accel-nominal[0]) > 1e-9
    return finish(accel, CbfStatus.ACTIVE if active else CbfStatus.OK,
                  'constrained' if active else 'ok')
