"""MR-CBF baseline: measurement-robust CBF (Dean et al. 2020, Cosner et al. 2021), SOCP form.

Per obstacle j, with h_j(x) = ||p - c_j||^2 - rho_j^2, f = 0 and alpha(h) = k_alpha h:

    L_g h(xhat) u + k_alpha h(xhat) - eps L_{alpha o h}  >=  eps L_{L_g h} ||u||,

with the error in meters, ||e||^2 = ||e_p||^2 + ell^2 e_theta^2, ell = sqrt(lambda_max(P_pp) / P_thth) (the ratio of
the largest standard deviations), and the input as the speed of the control point, ||u||^2 = v^2 + d^2 omega^2:
    eps = sqrt(eta lambda_max(S P S)),  S = diag(1, 1, ell)   (largest error norm over the confidence ellipsoid),
    L_{alpha o h} = k_alpha (2 r + 2 eps),   L_{L_g h} = 2 sqrt(1 + ((r + eps) / ell)^2),   r = ||phat - c_j||,
the Lipschitz constants on the eps-ball around xhat. Until 12-22: ell = 1 m and ||u||^2 = v^2 + omega^2.
Written for the pose state and the disc at the control point (no disc offset) with linear alpha; the input set, the
speed deadband and the solver are shared with CC-CBF (core/conic.py, filter.py).

As a second-order cone of core/conic.py:  ||eps L_{L_g h} diag(1, d) u|| <= L_g h(xhat) u + k_alpha h(xhat) - eps L_{alpha o h}.
"""

import math

import numpy as np

from trcbf_ros.core.model import g_matrix
from trcbf_ros.core.conic import CHECK_TOL, soc_slack  # noqa: F401  (re-exported for callers of the old module)

SOC_DIM = 2
VERSION = 'mrcbf units 12-31'  # in the run log (SafetyFilter.solver_name); the runner checks it


def mr_eps(P, eta):
    """Radius of the smallest ball around xhat that contains the confidence ellipsoid {e^T P^-1 e <= eta}."""
    return math.sqrt(eta * float(np.linalg.eigvalsh(P).max()))


def mr_rows(obstacles, xhat, P, eta, k_alpha, d):
    """Rows (C, D, E, F): ||C u + D|| <= E^T u + F, one per obstacle (module docstring)."""
    ell = math.sqrt(float(np.linalg.eigvalsh(P[:2, :2])[-1]) / float(P[2, 2]))
    S = np.array([1.0, 1.0, ell])
    eps = mr_eps(P * S[:, None] * S, eta)
    G = g_matrix(xhat[2], d)
    rows = []
    for ob in obstacles:
        if ob.ell != 0.0:
            raise ValueError('mrcbf is written for the disc at the control point (no disc offset)')
        dp = xhat[:2] - (ob.cx, ob.cy)
        r = float(np.linalg.norm(dp))
        g = 2.0 * G[:2, :].T @ dp
        L1 = k_alpha * (2.0 * r + 2.0 * eps)
        L2 = 2.0 * math.sqrt(1.0 + ((r + eps) / ell) ** 2)
        rows.append((eps * L2 * np.diag([1.0, d]), np.zeros(SOC_DIM), g,
                     k_alpha * float(dp @ dp - ob.rho ** 2) - eps * L1))
    return rows
