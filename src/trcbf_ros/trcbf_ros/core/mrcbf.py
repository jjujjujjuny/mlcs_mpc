"""MR-CBF baseline: measurement-robust CBF (Dean et al. 2020, Cosner et al. 2021), SOCP form.

Per obstacle j, with h_j(x) = ||p - c_j||^2 - rho_j^2, f = 0 and alpha(h) = k_alpha h:

    L_g h(xhat) u + k_alpha h(xhat) - eps L_{alpha o h}  >=  eps L_{L_g h} ||u||,

eps = sqrt(eta lambda_max(P)) (largest error norm over the confidence ellipsoid, full state as in
the original), and local Lipschitz constants over the eps-ball around xhat:
    L_{alpha o h} = k_alpha (2 r + 2 eps),   L_{L_g h} = 2 sqrt(1 + (r + eps)^2),   r = ||phat - c_j||.
Same rows as the simulation study (experiments/car_sim/compare.py mr_rows, MRSolver). Written for the pose state
and the disc at the control point (ell = 0) with linear alpha; the input set, the speed deadband and the solver are
shared with CC-CBF (core/conic.py, filter.py).

As a second-order cone of core/conic.py:  ||(eps L_{L_g h}) I u|| <= L_g h(xhat) u + k_alpha h(xhat) - eps L_{alpha o h}.
"""

import math

import numpy as np

from trcbf_ros.core.model import g_matrix
from trcbf_ros.core.conic import CHECK_TOL, soc_slack  # noqa: F401  (re-exported for callers of the old module)

SOC_DIM = 2
VERSION = 'mrcbf euclid 12-31'  # in the run log (SafetyFilter.solver_name); the runner checks it


def mr_eps(P, eta):
    """Radius of the smallest ball around xhat that contains the confidence ellipsoid {e^T P^-1 e <= eta}."""
    return math.sqrt(eta * float(np.linalg.eigvalsh(P).max()))


def mr_rows(obstacles, xhat, P, eta, k_alpha, d):
    """[(C, d, e, f)] per obstacle: ||C u + d|| <= e^T u + f (core/conic.py)."""
    eps = mr_eps(P, eta)
    G = g_matrix(xhat[2], d)
    rows = []
    for ob in obstacles:
        if ob.ell != 0.0:
            raise ValueError('mrcbf is written for the disc at the control point (ell = 0)')
        dp = xhat[:2] - (ob.cx, ob.cy)
        r = float(np.linalg.norm(dp))
        g = 2.0 * G[:2, :].T @ dp
        L2 = k_alpha * (2.0 * r + 2.0 * eps)
        L3 = 2.0 * math.sqrt(1.0 + (r + eps) ** 2)
        rows.append((eps * L3 * np.eye(SOC_DIM), np.zeros(SOC_DIM), g,
                     k_alpha * float(dp @ dp - ob.rho ** 2) - eps * L2))
    return rows
