"""Control-point kinematics of the car (paper Sec. IV "Car-like robot", slides p.20).

State  x = (p_x, p_y, theta): pose of the point at distance d ahead of the rear axle.
Input  u = (v, omega): rear-axle speed [m/s] and yaw rate [rad/s].

    p_dot = R_d(theta) u,   theta_dot = omega,   i.e.  x_dot = g(x) u   (f = 0)
    g_1 = (cos, sin, 0),    g_2 = (-d sin, d cos, 1)
    D_i = dg_i/dx  (only the theta column is nonzero)
    D_1 = (-sin, cos, 0) e_3^T,   D_2 = d (-cos, -sin, 0) e_3^T

The rear axle follows the kinematic bicycle, omega = v tan(delta) / L, so
delta = atan(omega L / v) for v > 0. det R_d = d > 0, hence both inputs appear in p_dot and an
obstacle barrier h(p) has relative degree one in (v, omega).
"""

import math

import numpy as np

N_STATE = 3
N_INPUT = 2


def wrap(a):
    """Angle to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rear_to_point(rx, ry, yaw, d):
    """Rear-axle pose -> control-point state x."""
    return np.array([rx + d * math.cos(yaw), ry + d * math.sin(yaw), wrap(yaw)])


def point_to_rear(x, d):
    """Control-point state x -> rear-axle position (x, y)."""
    return np.array([x[0] - d * math.cos(x[2]), x[1] - d * math.sin(x[2])])


STATE_REFS = ('rear', 'front')


def state_to_rear(pose, twist, ref, L):
    """Pose (x, y, yaw) and body twist (vx, vy, r) reported at a reference point -> rear axle.

    ref 'rear': unchanged. ref 'front': the front-axle centre, L ahead of the rear axle on the
    body x axis (mlcs_mpc mocap.yaml ref_point 'front', since 2026-11-26). Rigid body, so yaw,
    vx and r are the same at both points and the lateral velocity differs by L r
    (v_front = v_rear + r e_z x L e_x).
    """
    x, y, yaw = (float(a) for a in pose)
    vx, vy, r = (float(a) for a in twist)
    if ref == 'rear':
        return (x, y, yaw), (vx, vy, r)
    if ref == 'front':
        return (x - L * math.cos(yaw), y - L * math.sin(yaw), yaw), (vx, vy - L * r, r)
    raise ValueError(f'state_ref must be one of {STATE_REFS}: {ref!r}')


def g_matrix(theta, d):
    """g(x) = [g_1 g_2] (3 x 2)."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -d * s],
                     [s, d * c],
                     [0.0, 1.0]])


def d_matrices(theta, d):
    """(D_1, D_2) = (dg_1/dx, dg_2/dx), each 3 x 3."""
    c, s = math.cos(theta), math.sin(theta)
    D1 = np.zeros((3, 3))
    D2 = np.zeros((3, 3))
    D1[:, 2] = (-s, c, 0.0)
    D2[:, 2] = (-d * c, -d * s, 0.0)
    return D1, D2


def x_dot(x, u, d):
    """x_dot = g(x) u."""
    return g_matrix(x[2], d) @ np.asarray(u, dtype=float)


def p_dot(x, P, u, Q, d):
    """EKF covariance rate: P_dot = F P + P F^T + Q with F = sum_i u_i D_i (f = 0).

    This is G_cov + sum_i u_i G_cov,i of the paper with G_cov = Q and
    G_cov,i = D_i P + P D_i^T (eq:obs_abstract).
    """
    D1, D2 = d_matrices(x[2], d)
    F = u[0] * D1 + u[1] * D2
    return F @ P + P @ F.T + Q


# ---------------------------------------------------------------------------- lifted state
# z = (p_x, p_y, c, s) with (c, s) = (cos theta, sin theta) on the true car. Then
#     p_dot = v (c, s) + d omega (-s, c),   (c_dot, s_dot) = omega (-s, c)
# so g(z) is linear in z and D_i = dg_i/dz are constant. A point at distance ell along the body axis
# from P is p + ell (c, s), linear in z, so a disc barrier |p + ell (c, s) - c_j|^2 - rho^2 is a quadratic
# in the whole state and the TRS / Lemma 1 / Theorem 1 apply unchanged (2026-12-02, two-disc cover).
N_LIFT = 4


def lift(x):
    """Pose (p_x, p_y, theta) -> lifted state (p_x, p_y, cos theta, sin theta)."""
    return np.array([x[0], x[1], math.cos(x[2]), math.sin(x[2])])


def unlift(z):
    """Lifted state -> pose; theta = atan2(s, c) (|(c, s)| need not be 1 for an estimate)."""
    return np.array([z[0], z[1], math.atan2(z[3], z[2])])


def unlift_jacobian(z):
    """d unlift / dz (3 x 4): identity on p, d theta = (-s dc + c ds) / (c^2 + s^2)."""
    c, s = float(z[2]), float(z[3])
    r2 = c * c + s * s
    J = np.zeros((3, 4))
    J[0, 0] = J[1, 1] = 1.0
    J[2, 2], J[2, 3] = -s / r2, c / r2
    return J


def g_lifted(z, d):
    """g(z) = [g_1 g_2] (4 x 2) of the lifted state."""
    c, s = float(z[2]), float(z[3])
    return np.array([[c, -d * s],
                     [s, d * c],
                     [0.0, -s],
                     [0.0, c]])


def d_lifted(d):
    """(D_1, D_2) = (dg_1/dz, dg_2/dz), constant 4 x 4."""
    D1 = np.zeros((4, 4))
    D2 = np.zeros((4, 4))
    D1[0, 2] = D1[1, 3] = 1.0
    D2[0, 3], D2[1, 2] = -d, d
    D2[2, 3], D2[3, 2] = -1.0, 1.0
    return D1, D2


def disc_map(ell, lifted):
    """M with M x = the centre of the disc at distance ell along the body axis from P (2 x n)."""
    if not lifted:
        if ell != 0.0:
            raise ValueError('a disc off the control point needs the lifted state')
        return np.hstack([np.eye(2), np.zeros((2, 1))])
    return np.hstack([np.eye(2), ell * np.eye(2)])


def model_fns(lifted):
    """(g(x, d), (D_1, D_2)(x, d)) of the pose or the lifted state."""
    if lifted:
        return g_lifted, lambda x, d: d_lifted(d)
    return (lambda x, d: g_matrix(x[2], d)), (lambda x, d: d_matrices(x[2], d))


def x_dot_any(x, u, d, lifted):
    """x_dot = g(x) u of the pose or the lifted state."""
    g, _ = model_fns(lifted)
    return g(x, d) @ np.asarray(u, dtype=float)


def p_dot_any(x, P, u, Q, d, lifted):
    """P_dot = F P + P F^T + Q, F = sum_i u_i D_i, of the pose or the lifted state."""
    _, Dfn = model_fns(lifted)
    D1, D2 = Dfn(x, d)
    F = u[0] * D1 + u[1] * D2
    return F @ P + P @ F.T + Q


def omega_to_steer(v, omega, L):
    """Yaw rate -> actual steering angle of the bicycle, forward (v > 0) or reverse (v < 0); 0 at v = 0."""
    if v == 0.0:
        return 0.0
    return math.atan(omega * L / v)


def steer_to_omega(v, delta, L):
    """Actual steering angle -> yaw rate of the bicycle."""
    return v * math.tan(delta) / L
