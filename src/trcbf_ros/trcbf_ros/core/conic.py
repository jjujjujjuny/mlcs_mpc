"""The filter program of every method, solved by Clarabel called directly (since 2026-12-31).

    min (v - v_des)^2 + w_omega (omega - omega_des)^2
    s.t.  A u >= b                         the four input rows, and one row per obstacle for the QP methods
          || C_j u + d_j || <= e_j^T u + f_j     one second-order cone per obstacle for the SOCP methods

The QP methods (nominal, trcbf, ball, bcbf) and the SOCP methods (mrcbf, cccbf, cccbf_eta) go through the same code,
the same tolerances and the same acceptance test, so their solve times compare. Until 2026-12-22 the SOCP methods
went through cvxpy (about 80 % of their time was cvxpy, not the solver) and the QP methods used qp.project. Settings
as in the TRCBF library (src/trcbf/qp.py: Clarabel, 1e-9).

Clarabel solves  min 1/2 x^T H x + q^T x  s.t.  K x + s = h, s in a product of cones:
    A u >= b          ->  s = A u - b >= 0:                K = -A,        h = -b
    || C u + d || <= e^T u + f  ->  s = (e^T u + f, C u + d):  K = -[e^T; C], h = (f, d)

Needs clarabel and scipy (pip install clarabel); cvxpy is not needed any more.
"""

import math

import numpy as np

TOL = 1e-9
MAX_ITER = 200
# A returned u must satisfy every row to this relative tolerance, else the solve counts as infeasible (the car stops):
# Clarabel may stop early (AlmostSolved, InsufficientProgress, MaxIterations) with a usable or an unusable point.
CHECK_TOL = 1e-6
N_INPUT_ROWS = 4
INFEASIBLE = ('PrimalInfeasible', 'AlmostPrimalInfeasible', 'DualInfeasible', 'AlmostDualInfeasible')


def soc_slack(rows, u):
    """e^T u + f - ||C u + d|| per row (>= 0 when the cone holds)."""
    u = np.asarray(u, dtype=float)
    return np.array([float(e @ u) + f - float(np.linalg.norm(C @ u + d)) for C, d, e, f in rows])


def soc_ok(rows, u):
    """Every second-order row holds at u to CHECK_TOL, relative to max(1, |f_j|) of that row."""
    return all(s >= -CHECK_TOL * max(1.0, abs(r[3])) for s, r in zip(soc_slack(rows, u), rows, strict=True))


def lin_ok(A, b, u):
    """Every row A_i u >= b_i holds at u to CHECK_TOL, relative to max(1, |b_i|)."""
    return bool(np.all(A @ u - b >= -CHECK_TOL * np.maximum(1.0, np.abs(b))))


class ConicFilter:
    """The program above for n_lin obstacle rows and n_soc cones whose C has m rows; the sparsity is fixed once."""

    def __init__(self, w_omega, n_lin=0, n_soc=0, m=0):
        try:
            import clarabel
            from scipy import sparse
        except ImportError as exc:
            raise ImportError('the filters need clarabel and scipy: pip install clarabel') from exc
        self.version = clarabel.__version__
        s = clarabel.DefaultSettings()
        s.verbose = False
        s.tol_gap_abs = s.tol_gap_rel = s.tol_feas = TOL
        s.max_iter = MAX_ITER
        if hasattr(s, 'max_threads'):
            s.max_threads = 1
        self._solver, self._settings = clarabel.DefaultSolver, s
        self.status, self.iterations = '', 0           # of the last solve
        self.w = float(w_omega)
        self.n_lin, self.n_soc, self.m = N_INPUT_ROWS + int(n_lin), int(n_soc), int(m)
        self._H = sparse.csc_matrix(np.diag([2.0, 2.0 * self.w]))
        n_rows = self.n_lin + self.n_soc * (self.m + 1)
        self._K = sparse.csc_matrix(np.ones((n_rows, 2)))     # dense pattern; .data is column-major
        self._h = np.empty(n_rows)
        self._cones = ([clarabel.NonnegativeConeT(self.n_lin)]
                       + [clarabel.SecondOrderConeT(self.m + 1) for _ in range(self.n_soc)])
        # warm-up: the first call loads the library
        self.solve(np.array([1.0, 0.0]), np.zeros((self.n_lin, 2)), -np.ones(self.n_lin),
                   [(np.zeros((self.m, 2)), np.zeros(self.m), np.zeros(2), 1.0)] * self.n_soc)

    def solve(self, u_des, A, b, socs=()):
        """(u, ok) for one input cone; ok False: infeasible, or no point that passes the test."""
        A, b = np.asarray(A, dtype=float), np.asarray(b, dtype=float)
        if A.shape != (self.n_lin, 2) or len(socs) != self.n_soc:
            raise ValueError(f'{A.shape[0]} rows and {len(socs)} cones for a program built for '
                             f'{self.n_lin} and {self.n_soc}')
        K = np.empty((len(self._h), 2))
        K[:self.n_lin], self._h[:self.n_lin] = -A, -b
        i = self.n_lin
        for C, d, e, f in socs:
            K[i], self._h[i] = -np.asarray(e, dtype=float), float(f)
            K[i + 1:i + 1 + self.m], self._h[i + 1:i + 1 + self.m] = -np.asarray(C, dtype=float), d
            i += self.m + 1
        self._K.data[:] = K.ravel(order='F')
        q = np.array([-2.0 * u_des[0], -2.0 * self.w * u_des[1]])
        if not (np.all(np.isfinite(K)) and np.all(np.isfinite(self._h)) and np.all(np.isfinite(q))):
            self.status, self.iterations = 'NotFinite', 0
            return np.full(2, math.nan), False
        sol = self._solver(self._H, q, self._K, self._h, self._cones, self._settings).solve()
        self.status, self.iterations = str(sol.status), int(sol.iterations)
        u = np.array(sol.x, dtype=float)
        if self.status in INFEASIBLE or not np.all(np.isfinite(u)):
            return u, False
        return u, lin_ok(A, b, u) and soc_ok(socs, u)
