"""MR-CBF baseline: measurement-robust CBF (Dean et al. 2020, Cosner et al. 2021), SOCP form.

Per obstacle j, with h_j(x) = ||p - c_j||^2 - rho_j^2, f = 0 and alpha(h) = k_alpha h:

    L_g h(xhat) u + k_alpha h(xhat) - eps L_{alpha o h}  >=  eps L_{L_g h} ||u||,

eps = sqrt(eta lambda_max(P)) (largest error norm over the confidence ellipsoid, full state as in
the original), and local Lipschitz constants over the eps-ball around xhat:
    L_{alpha o h} = k_alpha (2 r + 2 eps),   L_{L_g h} = 2 sqrt(1 + (r + eps)^2),   r = ||phat - c_j||.
Same rows as the simulation study (experiments/car_sim/compare.py mr_rows, MRSolver).

Needs cvxpy and Clarabel (pip install cvxpy clarabel); they are imported only when this baseline is
built, so the other methods run without them.
"""

import math
import warnings

import numpy as np

from trcbf_ros.core.model import g_matrix

# A returned u must satisfy the cone rows and the second-order cones to this tolerance, else the
# solve counts as infeasible (the car stops) -- Clarabel may report optimal_inaccurate.
CHECK_TOL = 1e-6


def mr_rows(obstacles, xhat, P, eta, k_alpha, d):
    """[(g_j, c_j, s_j)]: second-order cone  s_j ||u|| <= g_j^T u + c_j  per obstacle."""
    eps = math.sqrt(eta * float(np.linalg.eigvalsh(P).max()))
    G = g_matrix(xhat[2], d)
    rows = []
    for ob in obstacles:
        dp = xhat[:2] - (ob.cx, ob.cy)
        r = float(np.linalg.norm(dp))
        g = 2.0 * G[:2, :].T @ dp
        L2 = k_alpha * (2.0 * r + 2.0 * eps)
        L3 = 2.0 * math.sqrt(1.0 + (r + eps) ** 2)
        rows.append((g, k_alpha * float(dp @ dp - ob.rho ** 2) - eps * L2, eps * L3))
    return rows


def soc_slack(rows, u):
    """g_j^T u + c_j - s_j ||u|| per obstacle (>= 0 when the cone holds)."""
    n = float(np.linalg.norm(u))
    return np.array([float(g @ u) + c - s * n for g, c, s in rows])


class MRCBF:
    """min (v - v_des)^2 + w_omega (omega - omega_des)^2 over one input cone and the MR-CBF cones."""

    def __init__(self, n_obs, w_omega):
        try:
            import cvxpy as cp
        except ImportError as exc:
            raise ImportError("method 'mrcbf' needs cvxpy and Clarabel: "
                              'pip install cvxpy clarabel') from exc
        if 'CLARABEL' not in cp.installed_solvers():
            raise ImportError("method 'mrcbf' needs the Clarabel solver: pip install clarabel")
        self.cp = cp
        u = cp.Variable(2)
        self.ud, self.Ain, self.bin = cp.Parameter(2), cp.Parameter((4, 2)), cp.Parameter(4)
        self.g = cp.Parameter((n_obs, 2))
        self.c = cp.Parameter(n_obs)
        self.s = cp.Parameter(n_obs, nonneg=True)
        cons = [self.Ain @ u >= self.bin]
        cons += [cp.SOC(self.g[j] @ u + self.c[j], self.s[j] * u) for j in range(n_obs)]
        obj = cp.square(u[0] - self.ud[0]) + w_omega * cp.square(u[1] - self.ud[1])
        self.prob = cp.Problem(cp.Minimize(obj), cons)
        self.u = u
        self.w = float(w_omega)

    def solve(self, u_des, rows, cones):
        """cones = [(A_in, b_in), ...] tried in order; returns (u, feasible, index of the cone).

        The cheaper feasible solution wins (ties: the earlier cone)."""
        cp = self.cp
        u_des = np.asarray(u_des, dtype=float)
        self.ud.value = u_des
        self.g.value = np.array([r[0] for r in rows], dtype=float)
        self.c.value = np.array([r[1] for r in rows], dtype=float)
        self.s.value = np.array([r[2] for r in rows], dtype=float)
        best, best_cost = (u_des.copy(), False, -1), math.inf
        soc_scale = max([1.0] + [abs(r[1]) for r in rows])
        for k, (A_in, b_in) in enumerate(cones):
            A_in, b_in = np.asarray(A_in, dtype=float), np.asarray(b_in, dtype=float)
            self.Ain.value, self.bin.value = A_in, b_in
            try:
                with warnings.catch_warnings():   # 'may be inaccurate': u is checked below instead
                    warnings.simplefilter('ignore', UserWarning)
                    self.prob.solve(solver=cp.CLARABEL)
            except cp.SolverError:
                continue
            if self.prob.status not in ('optimal', 'optimal_inaccurate') or self.u.value is None:
                continue
            u = np.array(self.u.value, dtype=float)
            scale = max(1.0, float(np.abs(b_in).max()))
            if (np.any(A_in @ u < b_in - CHECK_TOL * scale)
                    or np.any(soc_slack(rows, u) < -CHECK_TOL * soc_scale)):
                continue
            cost = (u[0] - u_des[0]) ** 2 + self.w * (u[1] - u_des[1]) ** 2
            if cost < best_cost:
                best, best_cost = (u, True, k), cost
        return best
