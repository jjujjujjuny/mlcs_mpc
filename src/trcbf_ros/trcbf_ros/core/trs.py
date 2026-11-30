# Vendored copy of trcbf src/trcbf/trs.py @ db72492 (TRCBF repository, numpy only, Python >= 3.10).
# Do not edit here: change it upstream, re-copy, and run test/test_core.py.
"""Trust-region subproblem  min_e  q^T e + 1/2 e^T H e  s.t.  e^T P^{-1} e <= eta.

paper: eq:trs, eq:whitening, thm:trs_opt, eq:secular, prop:cases, alg:trs.

Conventions (fixed here, see CLAUDE.md):
  Lagrangian  q^T e + 1/2 e^T H e + lam (e^T P^{-1} e - eta),   K = H + 2 lam P^{-1}.
  Whitening   P = L L^T (Cholesky), y = L^{-1} e, M = L^T H L = U diag(mu) U^T,
              z = U^T L^T q, w = U^T y.
  The paper writes the same with L = P^{1/2}; the eigenvalues mu are those of H P and do not
  depend on L.

Solution cases (prop:cases): 'interior' (lam = 0), 'regular' (unique root of the secular
equation above lam_min), 'hard' (lam = lam_min, minimizers w_p +- tau v along a one-dimensional
critical eigenspace, or a flat segment when lam_min = 0), 'hard_multi' (critical eigenspace of
dimension > 1: the minimizer set is a sphere; value.py bounds the directional derivative).
All tolerances are relative to the scale of the data (|mu|, ||z||, eta).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

# Relative tolerance (to max|mu|) for a critical eigenvalue, mu_i + 2 lam_min = 0.
EIG_TOL = 1e-10
# Relative tolerance (to ||z||) for deciding that the critical components of z vanish (hard case).
Z_TOL = 1e-9
# Relative tolerance on the secular equation |phi(lam)| <= SECULAR_TOL * eta.
SECULAR_TOL = 1e-13
MAX_SECULAR_ITER = 100


@dataclass
class TRSResult:
    """Solution of one TRS instance (paper: prop:cases)."""

    value: float
    e: np.ndarray
    lam: float
    case: str
    w: np.ndarray
    tau: float = 0.0
    n_iter: int = 0
    minimizers_e: list[np.ndarray] = field(default_factory=list)
    """Reported minimizers: one in the interior/regular cases, two (w_p +- tau v) in the hard
    cases (for 'hard_multi' these are two points of the minimizing sphere)."""
    crit_idx: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=int))
    """Indices of the critical eigen-coordinates (empty unless a hard case)."""
    w_p: np.ndarray | None = None
    """Particular solution on the non-critical coordinates (hard cases)."""
    ws: TRSWorkspace | None = None


class TRSWorkspace:
    """Eigendecomposition of the whitened Hessian for fixed (H, P); solve for many q.

    Reused across inputs in the cutting-plane filter (paper: lem:Phi_quad) and across barriers
    that share the Hessian (paper: sec:trs, Algorithm 1 remark).
    """

    def __init__(self, H: np.ndarray, P: np.ndarray) -> None:
        H = np.asarray(H, dtype=float)
        self.n = H.shape[0]
        self.L = np.linalg.cholesky(np.asarray(P, dtype=float))
        M = self.L.T @ H @ self.L
        self.mu, self.U = np.linalg.eigh(0.5 * (M + M.T))
        self.LU = self.L @ self.U
        self.mu_scale = float(np.max(np.abs(self.mu)))
        self.lam_min = max(0.0, -0.5 * float(self.mu[0]))
        self.crit = (self.mu + 2.0 * self.lam_min) <= EIG_TOL * self.mu_scale
        self.H = H
        self._Linv: np.ndarray | None = None

    @property
    def Linv(self) -> np.ndarray:
        if self._Linv is None:
            self._Linv = np.linalg.inv(self.L)
        return self._Linv

    def whiten_q(self, q: np.ndarray) -> np.ndarray:
        """z = U^T L^T q (paper: eq:whitening)."""
        return self.U.T @ (self.L.T @ q)

    def solve(self, q: np.ndarray, eta: float) -> TRSResult:
        """Algorithm 1 of the paper for the linear term q."""
        q = np.asarray(q, dtype=float)
        z = self.whiten_q(q)
        mu, crit, lam_min = self.mu, self.crit, self.lam_min
        z2 = z * z
        znorm = float(np.sqrt(z2.sum()))
        eta = float(eta)
        nz = z2 > 0.0  # coordinates that contribute to phi

        def phi(lam: float, mask: np.ndarray | None = None) -> float:
            m = nz if mask is None else (nz & mask)
            d = mu[m] + 2.0 * lam
            return float(np.sum(z2[m] / (d * d))) - eta

        n_iter, crit_idx, w_p = 0, np.zeros(0, dtype=int), None
        # shifted eigenvalues m_i = mu_i + 2 lam_min (exactly 0 on the critical coordinates):
        # all denominators are formed as m_i + 2 delta with delta = lam - lam_min >= 0
        m_shift = np.where(crit, 0.0, mu + 2.0 * lam_min)
        if not crit.any() and phi(0.0) <= 0.0:
            # case (a): interior, lam = 0, M > 0
            lam = 0.0
            w = -z / mu
            case, tau = "interior", 0.0
            w_list = [w]
        else:
            z_crit_small = bool(np.all(np.abs(z[crit]) <= Z_TOL * znorm))
            phi_at_min = phi(lam_min, ~crit) if z_crit_small else np.inf
            if phi_at_min <= 0.0:
                # case (c): hard case
                lam = lam_min
                crit_idx = np.flatnonzero(crit)
                w_p = np.zeros_like(z)
                nc = ~crit
                w_p[nc] = -z[nc] / m_shift[nc]
                tau = float(np.sqrt(max(eta - float(w_p @ w_p), 0.0)))
                v = np.zeros_like(z)
                v[int(crit_idx[0])] = 1.0
                if lam > 0.0:
                    w_list = [w_p + tau * v, w_p - tau * v]
                    case = "hard_multi" if (len(crit_idx) > 1 and tau > 0.0) else "hard"
                else:
                    # flat direction with lam = 0: every w_p + s v with |s| <= tau is optimal;
                    # report w_p (the gradient of h is constant along the segment)
                    w_list = [w_p]
                    tau = 0.0
                    case = "hard"
                w = w_list[0]
            else:
                # case (b): regular boundary, unique root lam > lam_min.  Critical coordinates whose
                # z_i is negligible (|z_i| <= Z_TOL ||z||) are excluded from the secular function:
                # their term z_i^2/(2 delta)^2 is numerically a spurious pole near delta = 0.
                z2_sec = np.where(crit, 0.0, z2) if z_crit_small else z2
                delta, n_iter = _secular_root(mu, z2_sec, eta, lam_min)
                lam = lam_min + delta
                w = -z / (m_shift + 2.0 * delta)
                case, tau = "regular", 0.0
                w_list = [w]

        value = float(z @ w + 0.5 * np.sum(mu * w * w))
        e_list = [self.LU @ wi for wi in w_list]
        return TRSResult(
            value=value,
            e=e_list[0],
            lam=float(lam),
            case=case,
            w=w,
            tau=tau,
            n_iter=n_iter,
            minimizers_e=e_list,
            crit_idx=crit_idx,
            w_p=w_p,
            ws=self,
        )


def _secular_root(mu: np.ndarray, z2: np.ndarray, eta: float, lam_min: float) -> tuple[float, int]:
    """Safeguarded Newton iteration on psi(lam) = 1/||w(lam)|| - 1/sqrt(eta) (More-Sorensen).
    Returns (delta, iterations) with lam* = lam_min + delta.

    paper: eq:secular and the text after Algorithm 1. The iteration runs in delta = lam - lam_min
    with the shifted eigenvalues m_i = mu_i + 2 lam_min >= 0 computed once, which avoids the
    cancellation in mu_i + 2 lam near the pole. psi is increasing and concave on delta > 0, so
    Newton started at a lower bound of the root converges monotonically from the left; a bracket
    [lo, hi] with phi(lo) > 0 > phi(hi) guards the iteration.
    """
    sqrt_eta = np.sqrt(eta)
    nz = z2 > 0.0
    m = np.maximum(mu[nz] + 2.0 * lam_min, 0.0)
    z2_nz = z2[nz]
    znorm = float(np.sqrt(z2_nz.sum()))

    def phi_dphi(delta: float) -> tuple[float, float]:
        d = m + 2.0 * delta
        r = z2_nz / (d * d)
        return float(np.sum(r)) - eta, float(-4.0 * np.sum(r / d))

    # lower bound: phi >= z_i^2/(m_i + 2 delta)^2 - eta  ->  delta* >= (|z_i|/sqrt(eta) - m_i)/2
    lo = max(0.0, float(np.max(0.5 * (np.sqrt(z2_nz) / sqrt_eta - m))))
    # upper bound: phi <= ||z||^2/(m_min + 2 delta)^2 - eta < 0
    # once m_min + 2 delta > ||z||/sqrt(eta)
    hi = max(lo, 0.5 * (znorm / sqrt_eta - float(m.min()))) * (1.0 + 1e-9) + 1e-300
    while phi_dphi(hi)[0] > 0.0:
        hi = 2.0 * hi + 1.0
    delta = lo
    tol = SECULAR_TOL * eta
    for it in range(1, MAX_SECULAR_ITER + 1):
        p, dp = phi_dphi(delta)
        if abs(p) <= tol:
            return delta, it
        if p > 0.0:
            lo = delta
        else:
            hi = delta
        # Newton step on psi = (p + eta)^(-1/2) - eta^(-1/2);  dpsi = -1/2 (p + eta)^(-3/2) dp
        s = p + eta
        psi = s**-0.5 - 1.0 / sqrt_eta
        dpsi = -0.5 * s**-1.5 * dp
        delta_new = delta - psi / dpsi if dpsi != 0.0 else 0.5 * (lo + hi)
        if not (lo < delta_new < hi) or not np.isfinite(delta_new):
            delta_new = 0.5 * (lo + hi)
        if hi - lo <= 1e-15 * (1.0 + hi) or abs(delta_new - delta) <= 1e-15 * (1.0 + hi):
            return delta_new, it
        delta = delta_new
    return delta, MAX_SECULAR_ITER


def trs_solve(H: np.ndarray, q: np.ndarray, P: np.ndarray, eta: float) -> TRSResult:
    """One-shot Algorithm 1 for (H, q, P, eta)."""
    return TRSWorkspace(H, P).solve(q, eta)


def secular_function(ws: TRSWorkspace, q: np.ndarray, eta: float, lam: float) -> float:
    """phi(lam) of paper eq:secular, for diagnostics and tests."""
    z = ws.whiten_q(q)
    d = ws.mu + 2.0 * lam
    return float(np.sum(z * z / (d * d))) - eta


def kkt_residuals(H: np.ndarray, q: np.ndarray, P: np.ndarray, eta: float, res: TRSResult) -> dict:
    """Residuals of the global optimality conditions (paper: eq:trs_kkt) for tests."""
    Pinv = np.linalg.inv(P)
    K = H + 2.0 * res.lam * Pinv
    return {
        "stationarity": float(np.linalg.norm(K @ res.e + q)),
        "second_order": float(min(0.0, np.linalg.eigvalsh(0.5 * (K + K.T)).min())),
        "slackness": float(abs(res.lam * (res.e @ Pinv @ res.e - eta))),
        "feasibility": float(max(0.0, res.e @ Pinv @ res.e - eta)),
    }
