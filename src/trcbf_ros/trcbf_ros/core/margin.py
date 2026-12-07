"""Confidence level, the update margin c(t) and the reset reference psi(t) (paper eq:conf_set,
lem:update, cor:kf, rem:cov, alg:filter).

eta_gamma = chi2_{n,gamma}. Before each measurement update the certificate is enforced on the
inflated set (xhat, c P), c rising linearly from 1 right after an update to c_max = eta' / eta_gamma
at the next scheduled update (Corollary 2), with eta_bar = chi2_{m,1-eps} and (Lemma 2)

    'v7'  eta' = min{(sqrt(rho eta_gamma) + sqrt(kappa eta_bar))^2, eta_gamma + eta_bar}
    'v6'  eta' = (sqrt(eta_gamma) + sqrt(kappa eta_bar))^2          (the earlier lemma, for comparison)

For the EKF kappa_k and rho_k are not known in advance; the bounds kappa, rho <= 1 are used
(Remark 2), so the probabilistic statement is approximate. With kappa = rho = 1, 'v7' is
eta_gamma + eta_bar: c_max = 2 for n = m = 3, eps = 1 - gamma (4 with 'v6').

Reset reference psi_j (Corollary 2, Remark 2): the row of barrier j is enforced for B_j(xhat, c P) - psi_j,
i.e. alpha(B) -> alpha(B - psi) - psi_dot. At the start of every update period psi_j = b_j = B_j(xhat, c P),
and psi_j falls to >= 0 by the next update, so that the margin does not lift the floor of B by
1 / (1 - exp(-k_alpha T_s)) (10.5 for k_alpha = 1/s at 10 Hz). With s the time since the start of the period
and R the time from the start to the next update:

    'linear'       psi = b (1 - s/R)
    'compensated'  psi = (b - dhat) exp(-k_alpha s) + dhat (1 - s/R)   if b >= dhat, else linear,
    'exp'          compensated with dhat = 0: psi = b exp(-k_alpha s) if b >= 0, else linear. For b >= 0 the row is
                   exactly the one without psi (-k(B - psi) + psi_dot = -k B), so it keeps the floor below as a buffer
                   (the variant that was safe on the lagging car in the twin, 2026-12-07) and adds Corollary 2's recovery
                   after an update with b < 0,

dhat_j >= 0 an estimate of the decrease of B_j(xhat, c P) over the period at fixed xhat (c -> c_max, P -> P + R P_dot).
After a late update (s > R) the linear parts stay at 0.

chi2 quantiles are computed here for k <= 4 degrees of freedom (4: the lifted state) (closed-form CDFs), so the node
needs no scipy and no hand-typed constants.
"""

import math

import numpy as np

CHI2_BISECT_ITERS = 200
MARGIN_BOUNDS = ('v7', 'v6')
MARGIN_REFS = ('none', 'linear', 'compensated', 'exp')


def chi2_cdf(k, x):
    """CDF of chi^2 with k in {1, 2, 3, 4} degrees of freedom."""
    if x <= 0.0:
        return 0.0
    if k == 1:
        return math.erf(math.sqrt(x / 2.0))
    if k == 2:
        return 1.0 - math.exp(-x / 2.0)
    if k == 3:
        return math.erf(math.sqrt(x / 2.0)) - math.sqrt(2.0 * x / math.pi) * math.exp(-x / 2.0)
    if k == 4:
        return 1.0 - math.exp(-x / 2.0) * (1.0 + x / 2.0)
    raise ValueError(f'chi2_cdf implemented for k <= 4, got {k}')


def chi2_ppf(k, p):
    """Quantile of chi^2_k by bisection (k <= 4, 0 < p < 1)."""
    if not 0.0 < p < 1.0:
        raise ValueError(f'p must be in (0, 1), got {p}')
    lo, hi = 0.0, 1.0
    while chi2_cdf(k, hi) < p:
        hi *= 2.0
    for _ in range(CHI2_BISECT_ITERS):
        mid = 0.5 * (lo + hi)
        if chi2_cdf(k, mid) < p:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)



def norm_ppf(p):
    """Standard normal quantile Phi^{-1}(p) by bisection on the CDF (0 < p < 1); z_gamma of CC-CBF."""
    if not 0.0 < p < 1.0:
        raise ValueError(f'p must be in (0, 1), got {p}')
    lo, hi = -40.0, 40.0
    for _ in range(CHI2_BISECT_ITERS):
        mid = 0.5 * (lo + hi)
        if 0.5 * (1.0 + math.erf(mid / math.sqrt(2.0))) < p:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def update_eta(eta, eta_bar, kappa=1.0, rho=1.0, bound='v7'):
    """eta'_k of Lemma 2 (module docstring)."""
    if bound not in MARGIN_BOUNDS:
        raise ValueError(f'bound must be one of {MARGIN_BOUNDS}, got {bound!r}')
    if bound == 'v6':
        return (math.sqrt(eta) + math.sqrt(kappa * eta_bar)) ** 2
    return min((math.sqrt(rho * eta) + math.sqrt(kappa * eta_bar)) ** 2, eta + eta_bar)


class UpdateMargin:
    """Sawtooth margin c(tau), tau = time since the last update (Corollary 2)."""

    def __init__(self, n, m, gamma, eps, kappa, period, enabled=True, rho=1.0, bound='v7'):
        self.eta = chi2_ppf(n, gamma)
        self.eta_prime = update_eta(self.eta, chi2_ppf(m, 1.0 - eps), kappa, rho, bound)
        self.c_max = max(1.0, self.eta_prime / self.eta) if enabled else 1.0   # c = max{1, eta'/eta} (Cor. 2)
        self.period = float(period)

    def __call__(self, tau):
        """(c, c_dot) at time tau >= 0 after the last update; c stays at c_max if an update is late."""
        if self.c_max == 1.0:
            return 1.0, 0.0
        if tau < self.period:
            rate = (self.c_max - 1.0) / self.period
            return 1.0 + rate * max(tau, 0.0), rate
        return self.c_max, 0.0


class ResetReference:
    """psi_j(s) of the current update period for every barrier (module docstring)."""

    def __init__(self, kind, k_alpha):
        if kind not in MARGIN_REFS[1:]:
            raise ValueError(f'kind must be one of {MARGIN_REFS[1:]}, got {kind!r}')
        self.kind = kind
        self.k = float(k_alpha)
        self.b = self.dhat = None
        self.rest = 0.0

    def start(self, b, dhat, rest):
        """New period: psi = b now, and psi >= 0 at the next update, rest seconds from now."""
        self.b = np.asarray(b, dtype=float).copy()
        self.dhat = np.maximum(np.asarray(dhat, dtype=float), 0.0) if self.kind == 'compensated' \
            else np.zeros_like(self.b)                         # 'exp': dhat = 0
        self.rest = max(float(rest), 1e-9)

    def __call__(self, s):
        """(psi, psi_dot), arrays over the barriers, at time s >= 0 since the start of the period."""
        s = max(float(s), 0.0)
        R = self.rest
        lin = (1.0 - s / R, -1.0 / R) if s < R else (0.0, 0.0)
        expo = math.exp(-self.k * s)
        comp = (self.b >= self.dhat) if self.kind != 'linear' else np.zeros(self.b.shape, dtype=bool)
        a = np.where(comp, self.b - self.dhat, 0.0)            # exponential part (compensated only)
        w = np.where(comp, self.dhat, self.b)                  # linear part
        return a * expo + w * lin[0], -self.k * a * expo + w * lin[1]
