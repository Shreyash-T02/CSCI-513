"""Following and encounter rows from the Nov 13 controls handoff.

See SOURCE.md for provenance. Inputs are world-frame vectors; rows are g @ a <= c.
The lane adapter handles state age, transfer margins, and discrete guards.
"""

import numpy as np


def following_row(p_i, v_i, p_j, v_j, a_i, a_j, Ds, gamma, dv_extra=0.0):
    """Robust car-following constraint g . a_i <= c (follower i, leader j)."""
    d = p_j - p_i
    r = float(np.linalg.norm(d))
    u = d / r
    vF = max(float(v_i @ u), 0.0)
    vL = max(float(v_j @ u) - dv_extra, 0.0)
    h = r - Ds - vF * vF / (2 * a_i) + vL * vL / (2 * a_j)
    g = (max(vF, 0.02) / a_i) * u   # floor keeps the row informative when stopped
    c = gamma * h - vF
    return g, c, h


def encounter_row(p_i, v_i, p_j, v_j, a_i, a_j, Ds, gamma, dv_extra=0.0):
    """Shared-responsibility constraint g . a_i <= c for crossing / head-on."""
    dp = p_i - p_j
    dv = v_i - v_j
    r = float(np.linalg.norm(dp))
    A = a_i + a_j
    alpha = a_i / A
    s = float(dp @ dv) / r - dv_extra
    gap = r - Ds
    if gap <= 1e-3:
        # inside the inflated disc: stop closing (drive s up at rate 2|s|)
        rhs = r * 2.0 * max(-s, 0.0) - (float(dv @ dv) - s * s)
        return -dp, -alpha * rhs, gap
    sq = np.sqrt(2.0 * A * gap)
    h = sq + s
    rhs = -r * (gamma * h + A * s / sq) - (float(dv @ dv) - s * s)
    return -dp, -alpha * rhs, h


def robust_encounter_row(p_i, v_i, p_j, v_j, a_i, a_j, Ds, gamma, dv_extra=0.0):
    """Conservative encounter row for a relative-velocity error ball.

    Bound radial speed and tangential speed separately. Subtracting the radial
    error inside ``|dv_nom|^2 - s_worst^2`` can make a squared tangential speed
    negative. Instead use ``max(|dv_tangent_nom| - error, 0)^2`` as its lower
    bound. Both bounds hold for every velocity in the error ball, with fixed
    positions, clearance and responsibility split; they need not be tight.
    """
    dp = p_i - p_j
    dv = v_i - v_j
    r = float(np.linalg.norm(dp))
    normal = dp / r
    radial = float(normal @ dv)
    s = radial - dv_extra
    tangent = dv - normal * radial
    tangent_sq = max(float(np.linalg.norm(tangent)) - dv_extra, 0.0) ** 2
    A = a_i + a_j
    alpha = a_i / A
    gap = r - Ds
    if gap <= 1e-3:
        rhs = r * 2.0 * max(-s, 0.0) - tangent_sq
        return -dp, -alpha * rhs, gap
    sq = np.sqrt(2.0 * A * gap)
    h = sq + s
    rhs = -r * (gamma * h + A * s / sq) - tangent_sq
    return -dp, -alpha * rhs, h


