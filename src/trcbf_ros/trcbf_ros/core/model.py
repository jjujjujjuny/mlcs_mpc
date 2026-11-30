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


def omega_to_steer(v, omega, L):
    """Yaw rate -> actual steering angle of the bicycle, forward (v > 0) or reverse (v < 0); 0 at v = 0."""
    if v == 0.0:
        return 0.0
    return math.atan(omega * L / v)


def steer_to_omega(v, delta, L):
    """Actual steering angle -> yaw rate of the bicycle."""
    return v * math.tan(delta) / L
