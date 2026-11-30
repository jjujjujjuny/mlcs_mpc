"""Measurements and the continuous-discrete pose EKF (slides p.21, paper eq:meas, eq:obs_abstract).

Measurements are made here from the mocap pose: y_k = x_mc(t_k) + nu_k, nu_k = R^{1/2} xi_k with
xi_k ~ N(0, I_3) drawn from one seeded generator, so every filter sees the same noise sequence for
the same seed. The mocap pose itself is used only as ground truth.

    isotropic     R = diag(sigma_p^2, sigma_p^2, sigma_theta^2)
    anisotropic   R_pp = Rot(theta) diag(sigma_par^2, sigma_perp^2) Rot(theta)^T   (body frame)

Between measurements the EKF integrates  xhat_dot = g(xhat) u,  P_dot = F P + P F^T + Q  with the
input that was actually commanded (zero-order hold), optionally with Q(v) = Q + |v| Q_v (process
noise that grows with the distance driven; see filter.py). At t_k it applies the Kalman update with
C = I (Joseph form, heading innovation wrapped).
"""

import math

import numpy as np

from trcbf_ros.core.model import p_dot, wrap, x_dot

# Largest RK4 step for the prediction ODE [s]; the control period (0.02 s) is one step.
MAX_PRED_STEP = 0.02


def meas_cov(theta, noise, sigma_p, sigma_theta, sigma_par, sigma_perp):
    """Measurement covariance R for heading theta ('iso' or 'aniso')."""
    R = np.zeros((3, 3))
    if noise == 'iso':
        R[0, 0] = R[1, 1] = sigma_p ** 2
    elif noise == 'aniso':
        c, s = math.cos(theta), math.sin(theta)
        Rot = np.array([[c, -s], [s, c]])
        R[:2, :2] = Rot @ np.diag([sigma_par ** 2, sigma_perp ** 2]) @ Rot.T
    else:
        raise ValueError(f"noise must be 'iso' or 'aniso', got {noise!r}")
    R[2, 2] = sigma_theta ** 2
    return R


class MeasurementSource:
    """Seeded noisy pose measurements of the control point."""

    def __init__(self, seed, noise, sigma_p, sigma_theta, sigma_par, sigma_perp):
        self.rng = np.random.default_rng(int(seed))
        self.args = (noise, sigma_p, sigma_theta, sigma_par, sigma_perp)

    def cov(self, theta):
        return meas_cov(theta, *self.args)

    def sample(self, x_true):
        """y = x_true + R(theta_true)^{1/2} xi, heading wrapped."""
        xi = self.rng.standard_normal(3)
        y = np.asarray(x_true, dtype=float) + np.linalg.cholesky(self.cov(x_true[2])) @ xi
        y[2] = wrap(y[2])
        return y


class PoseEKF:
    """Continuous-discrete EKF of the control-point pose."""

    def __init__(self, d, Q, Q_v=None):
        self.d = float(d)
        self.Q = np.asarray(Q, dtype=float)
        self.Q_v = np.zeros((3, 3)) if Q_v is None else np.asarray(Q_v, dtype=float)
        self.xhat = np.zeros(3)
        self.P = np.eye(3)

    def reset(self, y, R):
        """Start from one measurement: xhat = y, P = R."""
        self.xhat = np.array(y, dtype=float)
        self.P = np.array(R, dtype=float)

    def _rates(self, x, P, u):
        return x_dot(x, u, self.d), p_dot(x, P, u, self.Q + abs(u[0]) * self.Q_v, self.d)

    def predict(self, u, dt):
        """Integrate the prediction ODE over dt with u held constant (RK4)."""
        if dt <= 0.0:
            return
        n = max(1, math.ceil(dt / MAX_PRED_STEP - 1e-9))
        h = dt / n
        x, P = self.xhat, self.P
        for _ in range(n):
            k1x, k1P = self._rates(x, P, u)
            k2x, k2P = self._rates(x + 0.5 * h * k1x, P + 0.5 * h * k1P, u)
            k3x, k3P = self._rates(x + 0.5 * h * k2x, P + 0.5 * h * k2P, u)
            k4x, k4P = self._rates(x + h * k3x, P + h * k3P, u)
            x = x + h / 6.0 * (k1x + 2.0 * k2x + 2.0 * k3x + k4x)
            P = P + h / 6.0 * (k1P + 2.0 * k2P + 2.0 * k3P + k4P)
        x[2] = wrap(x[2])
        self.xhat, self.P = x, 0.5 * (P + P.T)

    def update(self, y, R):
        """Kalman update with C = I; returns the innovation."""
        r = np.asarray(y, dtype=float) - self.xhat
        r[2] = wrap(r[2])
        S = self.P + R
        K = np.linalg.solve(S, self.P).T  # P S^{-1} (P, S symmetric)
        I_K = np.eye(3) - K
        self.xhat = self.xhat + K @ r
        self.xhat[2] = wrap(self.xhat[2])
        P = I_K @ self.P @ I_K.T + K @ R @ K.T
        self.P = 0.5 * (P + P.T)
        return r
