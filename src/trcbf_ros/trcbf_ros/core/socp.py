"""Second-order cone filter shared by the SOCP baselines (MR-CBF, CC-CBF).

Every obstacle row is a second-order cone in u = (v, omega):

    || C u + d ||  <=  e^T u + f          (C: m x 2, d: m, e: 2, f: scalar)

min (v - v_des)^2 + w_omega (omega - omega_des)^2 over one input cone and all rows, solved with cvxpy and
Clarabel on each cone (forward, reverse); the cheaper feasible solution wins (ties: the earlier cone). The caller adds
the stop u = 0 of the speed deadband (feasible iff ||d_j|| <= f_j for every row), as for the QP methods (filter.py).

Needs cvxpy and Clarabel (pip install cvxpy clarabel); they are imported only when a SOCP baseline is built.
"""

import math
import warnings

import numpy as np

# A returned u must satisfy the cone rows and the second-order cones to this tolerance, else the
# solve counts as infeasible (the car stops) -- Clarabel may report optimal_inaccurate.
CHECK_TOL = 1e-6


def soc_slack(rows, u):
    """e^T u + f - ||C u + d|| per row (>= 0 when the cone holds)."""
    u = np.asarray(u, dtype=float)
    return np.array([float(e @ u) + f - float(np.linalg.norm(C @ u + d)) for C, d, e, f in rows])


def stop_feasible(rows):
    """The stop u = 0 satisfies every row (||d|| <= f, to the same tolerance as a solution)."""
    scale = max([1.0] + [abs(r[3]) for r in rows])
    return bool(np.all(soc_slack(rows, np.zeros(2)) >= -CHECK_TOL * scale))


class SOCFilter:
    """The SOCP of the module docstring for n_obs rows whose C has m rows."""

    def __init__(self, n_obs, m, w_omega):
        try:
            import cvxpy as cp
        except ImportError as exc:
            raise ImportError("the SOCP baselines (mrcbf, cccbf) need cvxpy and Clarabel: "
                              'pip install cvxpy clarabel') from exc
        if 'CLARABEL' not in cp.installed_solvers():
            raise ImportError("the SOCP baselines (mrcbf, cccbf) need the Clarabel solver: pip install clarabel")
        self.cp = cp
        u = cp.Variable(2)
        self.ud, self.Ain, self.bin = cp.Parameter(2), cp.Parameter((4, 2)), cp.Parameter(4)
        self.C = [cp.Parameter((m, 2)) for _ in range(n_obs)]
        self.d = [cp.Parameter(m) for _ in range(n_obs)]
        self.e = [cp.Parameter(2) for _ in range(n_obs)]
        self.f = [cp.Parameter() for _ in range(n_obs)]
        cons = [self.Ain @ u >= self.bin]
        cons += [cp.SOC(self.e[j] @ u + self.f[j], self.C[j] @ u + self.d[j]) for j in range(n_obs)]
        obj = cp.square(u[0] - self.ud[0]) + w_omega * cp.square(u[1] - self.ud[1])
        self.prob = cp.Problem(cp.Minimize(obj), cons)
        self.u = u
        self.w = float(w_omega)
        self.n_obs, self.m = int(n_obs), int(m)

    def solve(self, u_des, rows, cones):
        """cones = [(A_in, b_in), ...] tried in order; returns (u, feasible, index of the cone)."""
        cp = self.cp
        if len(rows) != self.n_obs:
            raise ValueError(f'{len(rows)} rows for a filter built for {self.n_obs}')
        u_des = np.asarray(u_des, dtype=float)
        self.ud.value = u_des
        for j, (C, d, e, f) in enumerate(rows):
            self.C[j].value = np.asarray(C, dtype=float).reshape(self.m, 2)
            self.d[j].value = np.asarray(d, dtype=float).reshape(self.m)
            self.e[j].value = np.asarray(e, dtype=float).reshape(2)
            self.f[j].value = float(f)
        best, best_cost = (u_des.copy(), False, -1), math.inf
        soc_scale = max([1.0] + [abs(r[3]) for r in rows])
        for k, (A_in, b_in) in enumerate(cones):
            A_in, b_in = np.asarray(A_in, dtype=float), np.asarray(b_in, dtype=float)
            self.Ain.value, self.bin.value = A_in, b_in
            try:
                with warnings.catch_warnings():   # 'may be inaccurate': u is checked below instead
                    warnings.simplefilter('ignore', UserWarning)
                    self.prob.solve(solver=cp.CLARABEL)
            except cp.SolverError:
                continue
            # user_limit (Clarabel's iteration limit, ~1 in 1500 solves): kept if u passes the check below
            if self.prob.status not in ('optimal', 'optimal_inaccurate', 'user_limit') or self.u.value is None:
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
