"""Confidence level and the update margin c(t) (paper eq:conf_set, lem:update, cor:kf; slides p.23).

eta_gamma = chi2_{n,gamma}. Before each measurement update the certificate is enforced on the
inflated set (xhat, c P) with

    sqrt(eta') = sqrt(eta_gamma) + sqrt(kappa chi2_{m,1-eps}),     c_max = eta' / eta_gamma,

and c rises linearly from 1 right after an update to c_max at the next scheduled update
(Corollary 2). For the EKF kappa_k is not known in advance; the bound kappa <= 1 is used
(Remark 2), so the probabilistic statement is approximate.

chi2 quantiles are computed here for k <= 4 degrees of freedom (4: the lifted state) (closed-form CDFs), so the node
needs no scipy and no hand-typed constants.
"""

import math

CHI2_BISECT_ITERS = 200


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


class UpdateMargin:
    """Sawtooth margin c(tau), tau = time since the last update (Corollary 2)."""

    def __init__(self, n, m, gamma, eps, kappa, period, enabled=True):
        self.eta = chi2_ppf(n, gamma)
        root = math.sqrt(self.eta) + math.sqrt(kappa * chi2_ppf(m, 1.0 - eps))
        self.eta_prime = root * root
        self.c_max = self.eta_prime / self.eta if enabled else 1.0
        self.period = float(period)

    def __call__(self, tau):
        """(c, c_dot) at time tau >= 0 after the last update; c stays at c_max if an update is late."""
        if self.c_max == 1.0:
            return 1.0, 0.0
        if tau < self.period:
            rate = (self.c_max - 1.0) / self.period
            return 1.0 + rate * max(tau, 0.0), rate
        return self.c_max, 0.0
