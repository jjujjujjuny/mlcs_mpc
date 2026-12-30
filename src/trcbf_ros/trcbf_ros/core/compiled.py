"""Compiled (numba) obstacle rows of the four methods of the comparison: trcbf, mrcbf, cccbf / cccbf_eta, bcbf.

The interpreted rows (filter.py, trs.py, mrcbf.py, cccbf.py, bcbf.py) spend most of their time in the Python
interpreter, and TRCBF, which solves a trust-region subproblem per obstacle, spends the most. As in the timing study of
the paper (Table III), every method is therefore compiled, and every method then goes through the same Clarabel call
(conic.py). The arithmetic follows the interpreted path (the secular equation line by line), so the rows agree to
roundoff (test_core.py). Pose state, discs at the control point (ell = 0) and linear alpha only; the hard case of the
TRS, which a disc (H positive semidefinite) has only with lambda = 0, goes back to the interpreted path.

numba is needed only for this module (pip install numba, version for Python 3.10 and numpy < 2: numba 0.60). The first
call compiles for a while; the result is cached on disk next to the source.

Obstacles are passed as OB (K, 3): cx, cy, rho.
"""

import math

import numpy as np

from trcbf_ros.core.trs import EIG_TOL, MAX_SECULAR_ITER, SECULAR_TOL, Z_TOL

try:
    import numba as nb
except ImportError:
    nb = None

METHODS = ('trcbf', 'mrcbf', 'cccbf', 'cccbf_eta', 'bcbf')
CASE_INTERIOR, CASE_REGULAR, CASE_FALLBACK = 0, 1, 2


def available():
    return nb is not None


if nb is not None:

    @nb.njit(cache=True)
    def _g(theta, d):
        c, s = math.cos(theta), math.sin(theta)
        G = np.zeros((3, 2))
        G[0, 0], G[0, 1], G[1, 0], G[1, 1], G[2, 1] = c, -d * s, s, d * c, 1.0
        # third column of D_1 = dg_1/dx and D_2 = dg_2/dx; the other columns are zero
        D3 = np.zeros((2, 3))
        D3[0, 0], D3[0, 1], D3[1, 0], D3[1, 1] = -s, c, -d * c, -d * s
        return G, D3

    @nb.njit(cache=True)
    def _quad(v, Q):
        s = 0.0
        for i in range(3):
            for j in range(3):
                s += v[i] * Q[i, j] * v[j]
        return s

    @nb.njit(cache=True)
    def _secular_root(m, z2, eta):
        """trs._secular_root on the coordinates with z2 > 0 (m = mu + 2 lam_min there)."""
        sqrt_eta = np.sqrt(eta)
        k = m.shape[0]
        znorm2, lo, mmin = 0.0, 0.0, np.inf
        for i in range(k):
            znorm2 += z2[i]
            v = 0.5 * (np.sqrt(z2[i]) / sqrt_eta - m[i])
            if v > lo:
                lo = v
            if m[i] < mmin:
                mmin = m[i]
        hi = max(lo, 0.5 * (np.sqrt(znorm2) / sqrt_eta - mmin)) * (1.0 + 1e-9) + 1e-300

        def phi(delta):
            p, dp = 0.0, 0.0
            for i in range(k):
                d = m[i] + 2.0 * delta
                r = z2[i] / (d * d)
                p += r
                dp += r / d
            return p - eta, -4.0 * dp

        while phi(hi)[0] > 0.0:
            hi = 2.0 * hi + 1.0
        delta, tol = lo, SECULAR_TOL * eta
        for _ in range(MAX_SECULAR_ITER):
            p, dp = phi(delta)
            if abs(p) <= tol:
                return delta
            if p > 0.0:
                lo = delta
            else:
                hi = delta
            s = p + eta
            psi = s ** -0.5 - 1.0 / sqrt_eta
            dpsi = -0.5 * s ** -1.5 * dp
            new = delta - psi / dpsi if dpsi != 0.0 else 0.5 * (lo + hi)
            if not (lo < new < hi) or not np.isfinite(new):
                new = 0.5 * (lo + hi)
            if hi - lo <= 1e-15 * (1.0 + hi) or abs(new - delta) <= 1e-15 * (1.0 + hi):
                return new
            delta = new
        return delta

    @nb.njit(cache=True)
    def trcbf_rows(x, P, c, c_dot, Q, Q_v, d, eta, k_alpha, psi, psi_dot, OB, A, b, B, LAM, CASE, XS, SV):
        """filter.SafetyFilter.trcbf_rows for ell = 0: A (K, 2), b, B, LAM, CASE, XS (K, 3), SV per obstacle."""
        G, D3 = _g(x[2], d)
        Pc = c * P
        L = np.linalg.cholesky(Pc)
        M = np.zeros((3, 3))                       # L^T H L with H = diag(2, 2, 0)
        for i in range(3):
            for j in range(3):
                M[i, j] = 2.0 * (L[0, i] * L[0, j] + L[1, i] * L[1, j])
        mu, U = np.linalg.eigh(0.5 * (M + M.T))
        scale = np.max(np.abs(mu))
        lam_min = max(0.0, -0.5 * mu[0])
        crit = (mu + 2.0 * lam_min) <= EIG_TOL * scale
        n_crit = 0
        for i in range(3):
            n_crit += 1 if crit[i] else 0
        for j in range(OB.shape[0]):
            mx, my = x[0] - OB[j, 0], x[1] - OB[j, 1]
            h0 = mx * mx + my * my - OB[j, 2] ** 2
            z = np.zeros(3)
            for i in range(3):                     # z = U^T L^T q, q = (2 mx, 2 my, 0)
                for k in range(3):
                    z[i] += U[k, i] * (L[0, k] * 2.0 * mx + L[1, k] * 2.0 * my)
            z2 = z * z
            zn = np.sqrt(np.sum(z2))
            w, lam, case = np.zeros(3), 0.0, CASE_REGULAR
            phi0 = np.inf
            if n_crit == 0:
                phi0 = -eta
                for i in range(3):
                    if z2[i] > 0.0:
                        phi0 += z2[i] / (mu[i] * mu[i])
            if n_crit == 0 and phi0 <= 0.0:
                case = CASE_INTERIOR
                for i in range(3):
                    w[i] = -z[i] / mu[i]
            else:
                small, at_min = True, np.inf
                for i in range(3):
                    if crit[i] and abs(z[i]) > Z_TOL * zn:
                        small = False
                if small:
                    at_min = -eta
                    for i in range(3):
                        if z2[i] > 0.0 and not crit[i]:
                            at_min += z2[i] / (mu[i] + 2.0 * lam_min) ** 2
                if at_min <= 0.0:
                    CASE[j] = CASE_FALLBACK
                    continue
                keep = np.zeros(3, dtype=np.bool_)
                for i in range(3):
                    keep[i] = z2[i] > 0.0 and not (small and crit[i])
                delta = _secular_root(np.maximum(mu[keep] + 2.0 * lam_min, 0.0), z2[keep], eta)
                lam = lam_min + delta
                for i in range(3):
                    w[i] = -z[i] / ((0.0 if crit[i] else mu[i] + 2.0 * lam_min) + 2.0 * delta)
            value = 0.0
            for i in range(3):
                value += z[i] * w[i] + 0.5 * mu[i] * w[i] * w[i]
            uw, e, pe = np.zeros(3), np.zeros(3), np.zeros(3)
            for i in range(3):
                for k in range(3):
                    uw[i] += U[i, k] * w[k]
            for i in range(3):
                for k in range(i + 1):
                    e[i] += L[i, k] * uw[k]
            for i in range(2, -1, -1):             # pe = P_c^{-1} e = L^{-T} U w
                acc = uw[i]
                for k in range(i + 1, 3):
                    acc -= L[k, i] * pe[k]
                pe[i] = acc / L[i, i]
            g0, g1 = 2.0 * (mx + e[0]), 2.0 * (my + e[1])
            for i in range(2):                     # pe^T c (D_i P + P D_i^T) pe = 2 (D_i^T pe)^T (P_c pe)
                A[j, i] = (g0 * G[0, i] + g1 * G[1, i]
                           - lam * 2.0 * (D3[i, 0] * pe[0] + D3[i, 1] * pe[1]) * e[2])
            B[j] = h0 + value
            b[j] = (lam * (c_dot * _quad(pe, P) + c * _quad(pe, Q)) - k_alpha * (B[j] - psi[j]) + psi_dot[j])
            SV[j] = lam * c * _quad(pe, Q_v)
            LAM[j], CASE[j] = lam, case
            for i in range(3):
                XS[j, i] = x[i] + e[i]

    @nb.njit(cache=True)
    def bcbf_rows(x, P, Q, Q_v, d, z, k_alpha, OB, A, b, B, SV):
        """bcbf.bcbf_row for ell = 0, with alpha."""
        G, D3 = _g(x[2], d)
        for j in range(OB.shape[0]):
            mx, my = x[0] - OB[j, 0], x[1] - OB[j, 1]
            g = np.array([2.0 * mx, 2.0 * my, 0.0])
            Pg = np.zeros(3)
            for i in range(3):
                Pg[i] = P[i, 0] * g[0] + P[i, 1] * g[1]
            s = math.sqrt(max(g[0] * Pg[0] + g[1] * Pg[1], 1e-300))
            r0, r1 = g[0] - (z / s) * 2.0 * Pg[0], g[1] - (z / s) * 2.0 * Pg[1]
            k = z / (2.0 * s)
            for i in range(2):
                A[j, i] = (r0 * G[0, i] + r1 * G[1, i]
                           - k * 2.0 * (D3[i, 0] * g[0] + D3[i, 1] * g[1]) * Pg[2])
            B[j] = mx * mx + my * my - OB[j, 2] ** 2 - z * s
            b[j] = k * _quad(g, Q) - k_alpha * B[j]
            SV[j] = k * _quad(g, Q_v)

    @nb.njit(cache=True)
    def mr_rows(x, P, d, eta, k_alpha, OB, CC, CD, CE, CF):
        """mrcbf.mr_rows: ||CC[j] u + CD[j]|| <= CE[j]^T u + CF[j]."""
        ell = math.sqrt(np.linalg.eigvalsh(P[:2, :2].copy())[1] / P[2, 2])
        SPS = P.copy()
        SPS[2, :] *= ell
        SPS[:, 2] *= ell
        eps = math.sqrt(eta * np.max(np.linalg.eigvalsh(SPS)))
        G, _ = _g(x[2], d)
        for j in range(OB.shape[0]):
            mx, my = x[0] - OB[j, 0], x[1] - OB[j, 1]
            r = math.sqrt(mx * mx + my * my)
            L2 = k_alpha * (2.0 * r + 2.0 * eps)
            L3 = 2.0 * math.sqrt(1.0 + ((r + eps) / ell) ** 2)
            CC[j, 0, 0], CC[j, 1, 1] = eps * L3, eps * L3 * d
            for i in range(2):
                CE[j, i] = 2.0 * (G[0, i] * mx + G[1, i] * my)
            CF[j] = k_alpha * (mx * mx + my * my - OB[j, 2] ** 2) - eps * L2

    @nb.njit(cache=True)
    def cc_rows(x, P, d, z, k_alpha, OB, CC, CD, CE, CF):
        """cccbf.cc_rows for ell = 0 on the pose state."""
        G, D3 = _g(x[2], d)
        L = np.linalg.cholesky(P)
        for j in range(OB.shape[0]):
            mx, my = x[0] - OB[j, 0], x[1] - OB[j, 1]
            g = np.array([2.0 * mx, 2.0 * my, 0.0])
            for i in range(2):                     # H g_i + D_i^T grad h
                a = np.array([2.0 * G[0, i], 2.0 * G[1, i], D3[i, 0] * g[0] + D3[i, 1] * g[1]])
                for k in range(3):
                    CC[j, k, i] = z * (L[0, k] * a[0] + L[1, k] * a[1] + L[2, k] * a[2])
                CE[j, i] = g[0] * G[0, i] + g[1] * G[1, i]
            for k in range(3):
                CD[j, k] = z * k_alpha * (L[0, k] * g[0] + L[1, k] * g[1])
            CF[j] = k_alpha * (mx * mx + my * my - OB[j, 2] ** 2)
