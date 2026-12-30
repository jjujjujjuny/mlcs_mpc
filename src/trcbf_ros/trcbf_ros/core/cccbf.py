"""CC-CBF baseline: chance-constrained CBF (Wang, Bahreinian, Tron 2021), first-order Gaussian form, SOCP.

With x ~ N(xhat, P) and the CBF condition of obstacle row j (f = 0, alpha(h) = k_alpha h)

    Phi_j(x, u) = grad h_j(x)^T g(x) u + k_alpha h_j(x)  >=  0,

the chance constraint Pr(Phi_j >= 0) >= gamma is taken to first order at xhat (Phi_j Gaussian with mean Phi_j(xhat, u)
and variance grad_x Phi_j^T P grad_x Phi_j):

    Phi_j(xhat, u)  >=  z_gamma sqrt( grad_x Phi_j(xhat, u)^T P grad_x Phi_j(xhat, u) ),   z_gamma = Phi^{-1}(gamma).

h_j = ||M x - c_j||^2 - rho_j^2 (filter.py: M picks the disc centre), grad h = 2 M^T (M x - c), Hess h = H = 2 M^T M,
so grad_x Phi_j(xhat, u) = A u + b is affine in u with
    A[:, i] = H g_i(xhat) + D_i(xhat)^T grad h(xhat),   b = k_alpha grad h(xhat),
and with P = L L^T the condition is the second-order cone of core/conic.py
    || z_gamma L^T (A u + b) ||  <=  grad h(xhat)^T g(xhat) u + k_alpha h(xhat).
This is the formulation of the library baseline (src/trcbf/filters/baselines/cccbf.py) for the car model. It works
for the pose and the lifted state and for any disc of the car (model_fns, disc_map); linear alpha only. The input set,
the speed deadband and the solver are shared with MR-CBF.
"""

import numpy as np

from trcbf_ros.core.model import disc_map, model_fns


def cc_rows(obstacles, xhat, P, z, k_alpha, d, lifted=False):
    """[(C, d, e, f)] per obstacle row: ||C u + d|| <= e^T u + f (core/conic.py)."""
    g_fn, D_fn = model_fns(lifted)
    G = g_fn(xhat, d)
    D = D_fn(xhat, d)
    LT = np.linalg.cholesky(P).T
    rows = []
    for ob in obstacles:
        M = disc_map(float(ob.ell), lifted)
        m = M @ xhat - (ob.cx, ob.cy)
        grad = 2.0 * M.T @ m
        H = 2.0 * M.T @ M
        A = np.column_stack([H @ G[:, i] + D[i].T @ grad for i in range(2)])
        b = k_alpha * grad
        h = float(m @ m - ob.rho ** 2)
        rows.append((z * LT @ A, z * LT @ b, grad @ G, k_alpha * h))
    return rows


def soc_dim(lifted):
    """Rows of C: the state dimension."""
    return 4 if lifted else 3
