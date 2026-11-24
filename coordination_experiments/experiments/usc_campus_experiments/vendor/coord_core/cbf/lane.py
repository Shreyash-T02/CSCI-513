"""Lane-constrained handoff barriers with the existing discrete stopping guards."""

from __future__ import annotations

import math
import time

import numpy as np

from coord_core.cbf.path_tube import path_tube_filter
from coord_core.cbf.barriers import robust_encounter_row, following_row
from coord_core.cbf_api import CbfStatus, SAMPLING_BUFFER, _peer_bound, _stop_bound


def lane_filter(ego, peers, u_nom, stop_line, params):
    """Minimize (a-a_nom)^2 with XY acceleration constrained to heading * a.

    PeerTable owns prediction and position uncertainty. Agent owns ego actuation
    prediction. The imported rows add velocity-age uncertainty, not another
    position extrapolation. Peer braking and transfer parameters currently assume
    the same vehicle configuration on all participants.
    """
    started = time.perf_counter()
    vehicle = params.vehicle
    diag = {"backend": "lane_qp", "min_h": math.inf, "active": [], "rows": [],
            "constraints": [], "blocking": [],
            "infeasible": False, "lost_brake": False, "reason": "ok"}

    def finish(accel, status, reason):
        diag["reason"] = reason
        diag["infeasible"] = status is CbfStatus.INFEASIBLE_FALLBACK
        diag["solve_time_s"] = time.perf_counter() - started
        steer = u_nom[1] if math.isfinite(u_nom[1]) else 0.0
        return (accel, steer), status, diag

    values = [ego.x, ego.y, ego.yaw, ego.v, ego.s, ego.radius, *u_nom,
              vehicle.a_brake, vehicle.a_max, vehicle.v_max, params.dt,
              params.cbf.d_min, params.cbf.alpha, params.cbf.transfer_eps]
    for peer in peers:
        values.extend([*peer.p, *peer.v, peer.radius, peer.tau, peer.margin, peer.accel_bound])
    if stop_line is not None:
        values.append(stop_line.s_stop)
    if (not all(math.isfinite(x) for x in values)
            or min(vehicle.a_brake, vehicle.a_max, vehicle.v_max, params.dt,
                   params.cbf.alpha) <= 0
            or min(ego.v, ego.radius, params.cbf.d_min, params.cbf.transfer_eps) < 0
            or any(min(p.radius, p.tau, p.margin, p.accel_bound) < 0 for p in peers)):
        return finish(-vehicle.a_brake, CbfStatus.INFEASIBLE_FALLBACK, "invalid_input")

    if any(not peer.known for peer in peers):
        diag["lost_brake"] = True
        diag["active"] = [f"unknown{p.car_id}" for p in peers if not p.known]
        return finish(-vehicle.a_brake, CbfStatus.ACTIVE, "unknown_peer")

    if ego.lane_context is not None and path_tube_filter is not None:
        return path_tube_filter(ego, peers, u_nom, stop_line, params, diag, finish)

    direction = np.array([math.cos(ego.yaw), math.sin(ego.yaw)])
    position = np.array([ego.x, ego.y])
    velocity = direction * ego.v
    # A scalar QP is an interval: every g*a <= c supplies a lower or upper bound.
    lower = max(-vehicle.a_brake, -ego.v / params.dt)
    upper = min(vehicle.a_max, (vehicle.v_max - ego.v) / params.dt)
    rows = []
    for peer in peers:
        guard, guard_h = _peer_bound(ego, peer, params)
        diag["min_h"] = min(diag["min_h"], guard_h)
        rows.append((f"guard{peer.car_id}", 1.0, guard))
        dp = np.asarray(peer.p) - position
        distance = float(np.linalg.norm(dp))
        if distance < 1e-6:
            return finish(-vehicle.a_brake, CbfStatus.INFEASIBLE_FALLBACK, "coincident_peer")
        unit = dp / distance
        peer_velocity = np.asarray(peer.v)
        # accel_bound is the advertised magnitude bound, separate from guaranteed
        # braking. Do not substitute the small braking value for this uncertainty.
        bound = peer.accel_bound or max(vehicle.a_max, vehicle.a_brake, vehicle.a_bound)
        dv_extra = bound * peer.tau
        clearance = (ego.radius + peer.radius + params.cbf.d_min + peer.margin
                     + 2 * params.cbf.transfer_eps + SAMPLING_BUFFER)
        following = float(unit @ direction) > 0.70 and float(peer_velocity @ unit) > -0.03
        fn = following_row if following else robust_encounter_row
        g, c, h = fn(position, velocity, np.asarray(peer.p), peer_velocity,
                     vehicle.a_brake, vehicle.a_brake, clearance, params.cbf.alpha, dv_extra)
        name = f"{'follow' if following else 'encounter'}{peer.car_id}"
        rows.append((name, float(g @ direction), float(c)))
        row = {"id": name, "h": float(h), "g": float(g @ direction), "c": float(c),
               "peer_id": peer.car_id, "age": peer.tau, "position_margin": peer.margin,
               "velocity_error": dv_extra, "distance": distance, "clearance": clearance}
        if not following:
            dv = velocity - peer_velocity
            radial = float((-unit) @ dv)
            row["nominal_radial_speed"] = radial
            row["worst_radial_speed"] = radial - dv_extra
            row["tangent_sq_lower"] = max(float(np.linalg.norm(dv + unit * radial)) - dv_extra, 0.) ** 2
        diag["rows"].append(row)
    if stop_line is not None:
        guard, h = _stop_bound(ego, stop_line, params)
        diag["min_h"] = min(diag["min_h"], h)
        rows.append((f"stop{stop_line.region}", 1.0, guard))

    diag["constraints"] = [{"id": name, "g": g, "c": c} for name, g, c in rows]
    for name, g, c in rows:
        if math.isnan(g) or math.isnan(c) or not math.isfinite(g):
            return finish(-vehicle.a_brake, CbfStatus.INFEASIBLE_FALLBACK, "invalid_constraint")
        if g * u_nom[0] > c + 1e-9:
            diag["active"].append(name)
        if abs(g) < 1e-12:
            if c < -1e-9:
                diag["blocking"].append(name)
                return finish(-vehicle.a_brake, CbfStatus.INFEASIBLE_FALLBACK, "infeasible")
        elif g > 0:
            if c / g < lower - 1e-9:
                diag["blocking"].append(name)
            upper = min(upper, c / g)
        else:
            if c / g > upper + 1e-9:
                diag["blocking"].append(name)
            lower = max(lower, c / g)
    diag["accel_interval"] = [lower, upper]
    if lower > upper + 1e-9:
        return finish(-vehicle.a_brake, CbfStatus.INFEASIBLE_FALLBACK, "infeasible")
    accel = max(lower, min(upper, u_nom[0]))
    status = CbfStatus.ACTIVE if abs(accel - u_nom[0]) > 1e-9 else CbfStatus.OK
    return finish(accel, status, "constrained" if status is CbfStatus.ACTIVE else "ok")
