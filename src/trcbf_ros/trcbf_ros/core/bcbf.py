"""BCBF baseline: belief CBF (Vahs, Pek, Tumova 2023) on the linearized barrier, one affine row per obstacle.

The barrier value under the belief x ~ N(xhat, P), with h_j linearized at xhat:

    b_j(xhat, P) = h_j(xhat) - z s_j,   s_j = sqrt(g^T P g),   g = grad h_j(xhat),

and the CBF condition  d/dt b_j + alpha(b_j) >= 0  along the belief dynamics between measurements,
xhat_dot = G(xhat) u,  P_dot = Q + |v| Q_v + sum_i u_i (D_i P + P D_i^T)  (ekf.py):

    d/dt b_j = (g - (z / s_j) H P g)^T xhat_dot - z / (2 s_j) g^T P_dot g,     H = Hess h_j.

z = sqrt(eta) gives the radius of the ellipsoid of the other filters (paper Sec. IV-A). For a linear h this is the
TRCBF row. For a disc h is convex, so b_j <= B_j: the row of the BCBF is on a value that is never larger than that of
the TRCBF. Same row as the library baseline (src/trcbf/filters/baselines/bcbf.py). No margin (c = 1).
"""

import math

import numpy as np

from trcbf_ros.core.model import disc_map


def bcbf_row(ob, xhat, P, z, G, D, Q, Q_v, lifted=False):
    """(b_j, a, r, s_v): the row a^T u - s_v |v| >= r - alpha(b_j), with a and r from d/dt b_j."""
    M = disc_map(float(ob.ell), lifted)
    m = M @ xhat - (ob.cx, ob.cy)
    g = 2.0 * M.T @ m
    Pg = P @ g
    s = math.sqrt(max(float(g @ Pg), 1e-300))
    value = float(m @ m - ob.rho ** 2) - z * s
    grad = g - (z / s) * (2.0 * M.T @ (M @ Pg))
    k = z / (2.0 * s)
    a = np.array([grad @ G[:, i] - k * 2.0 * float((D[i].T @ g) @ Pg) for i in range(2)])
    return value, a, k * float(g @ Q @ g), 0.0 if Q_v is None else k * float(g @ Q_v @ g)
