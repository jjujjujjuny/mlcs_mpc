"""Exact two-variable QP:  min ||u - u_des||^2  s.t.  A u >= b   (paper eq:trcbf_qp with m = 2).

The minimizer is the Euclidean projection of u_des onto a convex polygon. If u_des is feasible it
is the answer; otherwise the projection lies on the boundary, either in the relative interior of
one edge (orthogonal projection onto that line) or at a vertex (intersection of two lines). All
candidates are enumerated and the closest feasible one is returned: O(m^2) for m constraints, with
no iterative solver and no tolerance on convergence.
"""

import itertools

import numpy as np

# Feasibility tolerance, relative to max(1, |b_i|, ||a_i|| ||u||).
FEAS_TOL = 1e-9
# Rows with ||a_i|| below this are constant constraints 0 >= b_i.
ZERO_ROW = 1e-12
# Two lines are parallel if |det| <= PAR_TOL ||a_i|| ||a_j||.
PAR_TOL = 1e-12


def _feasible(A, b, u):
    slack = A @ u - b
    scale = np.maximum(1.0, np.maximum(np.abs(b), np.linalg.norm(A, axis=1) * np.linalg.norm(u)))
    return bool(np.all(slack >= -FEAS_TOL * scale))


def project(u_des, A, b):
    """Return (u, feasible, active) where active marks the rows with A_i u = b_i (to tolerance)."""
    u_des = np.asarray(u_des, dtype=float)
    A = np.asarray(A, dtype=float).reshape(-1, 2)
    b = np.asarray(b, dtype=float).reshape(-1)
    norms = np.linalg.norm(A, axis=1)
    const = norms < ZERO_ROW
    if np.any(b[const] > FEAS_TOL):
        return u_des.copy(), False, np.zeros(len(b), dtype=bool)
    A, b, norms = A[~const], b[~const], norms[~const]
    idx = np.flatnonzero(~const)

    def active_of(u):
        act = np.zeros(len(const), dtype=bool)
        if len(b):
            act[idx] = np.abs(A @ u - b) <= 1e-7 * np.maximum(1.0, np.abs(b))
        return act

    if _feasible(A, b, u_des):
        return u_des.copy(), True, active_of(u_des)
    best, best_d = None, np.inf
    for i in range(len(b)):
        a = A[i]
        u = u_des + (b[i] - a @ u_des) / (a @ a) * a
        dist = float(np.sum((u - u_des) ** 2))
        if dist < best_d and _feasible(A, b, u):
            best, best_d = u, dist
    for i, j in itertools.combinations(range(len(b)), 2):
        M = np.vstack([A[i], A[j]])
        det = np.linalg.det(M)
        if abs(det) <= PAR_TOL * norms[i] * norms[j]:
            continue
        u = np.linalg.solve(M, np.array([b[i], b[j]]))
        dist = float(np.sum((u - u_des) ** 2))
        if dist < best_d and _feasible(A, b, u):
            best, best_d = u, dist
    if best is None:
        return u_des.copy(), False, np.zeros(len(const), dtype=bool)
    return best, True, active_of(best)
