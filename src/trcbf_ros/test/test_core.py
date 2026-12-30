#!/usr/bin/env python3
"""test_core.py — trcbf_ros/core 시험 (ROS 불필요, numpy·scipy·clarabel).

  python3 src/trcbf_ros/test/test_core.py            # 전부
  python3 src/trcbf_ros/test/test_core.py row qp     # 이름에 'row' 나 'qp' 가 든 시험만

mlcs_mpc 의 시험처럼 독립 스크립트다 (pytest 도 그대로 모은다).
"""
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)

from trcbf_ros.core import conic, qp  # noqa: E402
from trcbf_ros.core.controller import Config, TrcbfController, load_config  # noqa: E402
from trcbf_ros.core.ekf import MeasurementSource, PoseEKF, meas_cov  # noqa: E402
from trcbf_ros.core.filter import (CONE_FORWARD, CONE_REVERSE, CONE_STOP, H_OBS, SOCP_METHODS, Obstacle,  # noqa: E402
                                   SafetyFilter)
from trcbf_ros.core.margin import ResetReference, UpdateMargin, chi2_cdf, chi2_ppf, norm_ppf, update_eta  # noqa: E402
from trcbf_ros.core.model import (disc_map, lift, omega_to_steer, p_dot, p_dot_any, rear_to_point,  # noqa: E402
                                  state_to_rear, unlift, x_dot, x_dot_any)
from trcbf_ros.core.pursuit import PurePursuit, load_path  # noqa: E402
from trcbf_ros.core.trs import kkt_residuals, trs_solve  # noqa: E402

TRACK = os.path.join(PKG, '..', 'mlcs_mpc', 'waypoints', '1108_5_track_mocap.csv')
YAML = os.path.join(PKG, 'config', 'trcbf.yaml')
ETA3 = chi2_ppf(3, 0.95)


def rand_spd(rng, scale=0.05, floor=(4e-4, 4e-4, 1e-3)):
    A = rng.normal(size=(3, 3)) * scale
    return A @ A.T + np.diag(floor)


def robust_value(x, P, ob, eta=ETA3):
    dp = x[:2] - (ob.cx, ob.cy)
    q = np.array([2 * dp[0], 2 * dp[1], 0.0])
    return float(dp @ dp - ob.rho ** 2 + trs_solve(H_OBS, q, P, eta).value)


# ── 신뢰수준과 margin ────────────────────────────────────────────────
def test_chi2_quantiles():
    # scipy.stats.chi2.ppf 값
    for k, p, ref in [(1, 0.95, 3.841458820694124), (2, 0.95, 5.991464547107979),
                      (3, 0.95, 7.814727903251178), (3, 0.99, 11.344866730144373),
                      (4, 0.99, 13.276704135987622)]:
        assert abs(chi2_ppf(k, p) - ref) < 1e-9, (k, p)
        assert abs(chi2_cdf(k, ref) - p) < 1e-12


def test_margin_sawtooth():
    m = UpdateMargin(3, 3, 0.95, 0.05, 1.0, 0.1)
    assert abs(m.c_max - 2.0) < 1e-12          # v7, kappa = rho = 1, m = n, eps = 1 - gamma: eta' = 2 eta
    assert abs(UpdateMargin(3, 3, 0.95, 0.05, 1.0, 0.1, bound='v6').c_max - 4.0) < 1e-12  # sqrt(eta') = 2 sqrt(eta)
    assert UpdateMargin(3, 3, 0.95, 0.05, 0.1, 0.1, rho=0.1).c_max == 1.0   # eta' < eta: c = max{1, eta'/eta}
    assert m(0.0) == (1.0, (m.c_max - 1.0) / 0.1)
    c, _ = m(0.1 - 1e-12)
    assert abs(c - m.c_max) < 1e-9
    assert m(0.25) == (m.c_max, 0.0)           # 늦은 update: c_max 유지
    assert UpdateMargin(3, 3, 0.95, 0.05, 1.0, 0.1, enabled=False)(0.05) == (1.0, 0.0)


def test_update_eta_v7():
    """Lemma 2 (v7): the smaller of the two bounds; never above v6 nor above eta + eta_bar; eta + eta_bar at
    kappa = rho = 1."""
    rng = np.random.default_rng(11)
    for _ in range(200):
        eta, eb = rng.uniform(1, 15), rng.uniform(1, 15)
        k, r = rng.uniform(0.01, 1), rng.uniform(0.01, 1)
        v7, v6 = update_eta(eta, eb, k, r), update_eta(eta, eb, k, r, 'v6')
        tri = (math.sqrt(r * eta) + math.sqrt(k * eb)) ** 2
        assert abs(v7 - min(tri, eta + eb)) < 1e-12
        assert v7 <= v6 + 1e-12 and v7 <= eta + eb + 1e-12
        assert abs(update_eta(eta, eb) - (eta + eb)) < 1e-12


def test_reset_reference():
    """psi = b at the start, >= 0 at the next update (rest), psi_dot = d psi / ds; compensated is linear for
    b < dhat (also b < 0 after a failed update); a late update keeps the linear part at 0."""
    k, R = 1.0, 0.08
    b, dhat = np.array([0.30, 0.01, -0.05, 0.02]), np.array([0.02, 0.05, 0.03, 0.0])
    for kind in ('linear', 'compensated', 'exp'):
        ref = ResetReference(kind, k)
        ref.start(b, dhat, R)
        psi0, _ = ref(0.0)
        assert np.allclose(psi0, b, atol=1e-15)
        psiR, _ = ref(R)
        assert np.all(psiR >= -1e-15)
        for s in (0.0, 0.013, 0.05, R - 1e-3, 0.2):
            h = 1e-7
            fd = (ref(s + h)[0] - ref(max(s - h, 0.0))[0]) / (s + h - max(s - h, 0.0))
            assert np.allclose(ref(s)[1], fd, atol=1e-6), (kind, s)
        if kind == 'linear':
            assert np.allclose(psiR, 0.0, atol=1e-15)
        elif kind == 'exp':                                                    # dhat ignored: b e^{-ks} for b >= 0
            for s in (0.0, 0.03, R):
                psi, psid = ref(s)
                assert np.allclose(psi[b >= 0], b[b >= 0] * math.exp(-k * s), atol=1e-15)
                assert np.allclose(psid[b >= 0], -k * psi[b >= 0], atol=1e-12)  # -k (B - psi) + psi_dot = -k B
            assert abs(psiR[2]) < 1e-15                                        # b < 0: linear recovery to 0
        else:
            assert abs(psiR[0] - (b[0] - dhat[0]) * math.exp(-k * R)) < 1e-12   # exponential part only
            assert np.allclose(psiR[1:3], 0.0, atol=1e-15)                     # b < dhat: linear
        assert np.all(ref(0.3)[0] >= -1e-15)                                   # late update


# ── worst case 와 row ────────────────────────────────────────────────
def test_trs_obstacle_against_sampling():
    """B = min over the ellipsoid: no sampled point is lower, the boundary sampling gets close."""
    rng = np.random.default_rng(0)
    ob = Obstacle(0.0, 0.0, 0.47)
    for _ in range(50):
        x = np.array([rng.uniform(0.6, 2.0), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)])
        P = rand_spd(rng)
        dp = x[:2]
        q = np.array([2 * dp[0], 2 * dp[1], 0.0])
        res = trs_solve(H_OBS, q, P, ETA3)
        kkt = kkt_residuals(H_OBS, q, P, ETA3, res)
        assert kkt['stationarity'] < 1e-8 and kkt['second_order'] > -1e-10
        B = dp @ dp - ob.rho ** 2 + res.value
        w = rng.normal(size=(20000, 3))
        w *= (rng.uniform(size=(20000, 1)) ** (1 / 3)) / np.linalg.norm(w, axis=1, keepdims=True)
        e = (np.linalg.cholesky(ETA3 * P) @ w.T).T
        hs = np.sum((x[:2] + e[:, :2]) ** 2, axis=1) - ob.rho ** 2
        assert hs.min() >= B - 1e-9
        assert hs.min() - B < 0.05 * (1 + abs(B))


def test_trcbf_row_is_dB_dt():
    """a^T u - b - k B = d/dt B(xhat, c P) along the EKF prediction (paper eq:cbfB, Theorem 1)."""
    rng = np.random.default_rng(1)
    ob = Obstacle(0.0, 0.0, 0.47)
    f = SafetyFilter([ob], 'trcbf', 0.2, 0.33, 3.0, ETA3, 0.0, 1.5, 0.38)
    Q = np.diag([2e-3, 2e-3, 5e-3])
    for _ in range(200):
        x = np.array([rng.uniform(0.8, 2), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)])
        P = rand_spd(rng)
        u = np.array([rng.uniform(0.0, 1.5), rng.uniform(-1, 1)])
        c, c_dot = rng.uniform(1, 4), rng.uniform(0, 30)
        A, b, infos = f.trcbf_rows(x, P, c, c_dot, Q)
        pred = A[0] @ u - b[0] - 3.0 * infos[0].B
        h = 1e-6

        def at(s, x=x, P=P, u=u, c=c, c_dot=c_dot):
            xs = x + s * x_dot(x, u, 0.2)
            return robust_value(xs, (c + s * c_dot) * (P + s * p_dot(x, P, u, Q, 0.2)), ob)

        fd = (at(h) - at(-h)) / (2 * h)
        assert abs(fd - pred) <= 1e-6 * (1 + abs(fd)), (fd, pred)


def test_trcbf_row_with_reference():
    """With psi: a^T u - b - alpha(B - psi) + psi_dot = d/dt B(xhat, c P) (alpha(B) -> alpha(B - psi) - psi_dot)."""
    rng = np.random.default_rng(12)
    obs = [Obstacle(0.0, 0.0, 0.47), Obstacle(2.5, 0.5, 0.40)]
    Q = np.diag([2e-3, 2e-3, 5e-3])
    for form, a in (('linear', 0.0), ('sat', 2.0)):
        f = SafetyFilter(obs, 'trcbf', 0.2, 0.33, 3.0, ETA3, 0.0, 1.5, 0.38, alpha_form=form, alpha_a=a)
        for _ in range(50):
            x = np.array([rng.uniform(0.8, 1.6), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)])
            P = rand_spd(rng)
            u = np.array([rng.uniform(0.0, 1.5), rng.uniform(-1, 1)])
            c, c_dot = rng.uniform(1, 2), rng.uniform(0, 10)
            psi, psi_dot = rng.uniform(-0.2, 0.5, 2), rng.uniform(-5, 1, 2)
            A, b, infos = f.trcbf_rows(x, P, c, c_dot, Q, psi=psi, psi_dot=psi_dot)
            for j, ob in enumerate(obs):
                pred = A[j] @ u - b[j] - f.alpha(infos[j].B - psi[j]) + psi_dot[j]
                h = 1e-6

                def at(s, x=x, P=P, u=u, c=c, c_dot=c_dot, ob=ob):
                    xs = x + s * x_dot(x, u, 0.2)
                    return robust_value(xs, (c + s * c_dot) * (P + s * p_dot(x, P, u, Q, 0.2)), ob)

                fd = (at(h) - at(-h)) / (2 * h)
                assert abs(fd - pred) <= 1e-6 * (1 + abs(fd)), (fd, pred)


def test_alpha_forms():
    """alpha(B): slope k_alpha at 0 and k_alpha B for B < 0 in every form; sat -> a and sqrt ->
    a sqrt(B) far away; never above k_alpha B; the trcbf row carries alpha(B) (a^T u - b - alpha(B)
    is the same dB/dt for every form)."""
    k, a = 7.0, 2.0
    lin = SafetyFilter([], 'trcbf', 0.2, 0.33, k, ETA3, 0.0, 1.5, 0.38)
    sat = SafetyFilter([], 'trcbf', 0.2, 0.33, k, ETA3, 0.0, 1.5, 0.38, alpha_form='sat', alpha_a=a)
    sq = SafetyFilter([], 'trcbf', 0.2, 0.33, k, ETA3, 0.0, 1.5, 0.38, alpha_form='sqrt', alpha_a=a)
    for f in (sat, sq):
        assert abs(f.alpha(1e-9) / 1e-9 - k) < 1e-5
        assert f.alpha(-0.3) == lin.alpha(-0.3) == -0.3 * k
        for B in (1e-3, 0.1, 1.0, 10.0):
            assert 0.0 < f.alpha(B) <= k * B
    assert abs(sat.alpha(1e6) - a) < 1e-3 * a
    assert abs(sq.alpha(1e6) / (a * 1e3) - 1.0) < 1e-3
    ob = Obstacle(0.0, 0.0, 0.47)
    rng = np.random.default_rng(3)
    Q = np.diag([2e-3, 2e-3, 5e-3])
    for _ in range(50):
        x = np.array([rng.uniform(0.8, 2), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)])
        P = rand_spd(rng)
        u = np.array([rng.uniform(0.0, 1.5), rng.uniform(-1, 1)])
        ref = None
        for f in (lin, sat, sq):
            f.obstacles = [ob]
            A, b, infos = f.trcbf_rows(x, P, 1.0, 0.0, Q)
            d = A[0] @ u - b[0] - f.alpha(infos[0].B)
            ref = d if ref is None else ref
            assert abs(d - ref) <= 1e-9 * (1 + abs(ref))
    for bad in (dict(alpha_form='sat'), dict(alpha_form='cubic', alpha_a=1.0)):
        try:
            SafetyFilter([], 'trcbf', 0.2, 0.33, k, ETA3, 0.0, 1.5, 0.38, **bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_ball_row_is_dB_dt():
    """TRCBF-ball: a^T u - b - k B = d/dt of the ball value B(xhat, lam_1(P_pp) I)."""
    rng = np.random.default_rng(17)
    ob = Obstacle(0.0, 0.0, 0.47)
    f = SafetyFilter([ob], 'ball', 0.2, 0.33, 3.0, ETA3, 0.0, 1.5, 0.38)
    Q = np.diag([2e-3, 2e-3, 5e-3])

    def ball_value(x, P):
        return robust_value(x, np.linalg.eigvalsh(P[:2, :2])[-1] * np.eye(3), ob)

    for _ in range(200):
        x = np.array([rng.uniform(0.8, 2), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)])
        P = rand_spd(rng)
        u = np.array([rng.uniform(-0.5, 1.5), rng.uniform(-1, 1)])
        A, b, infos = f.ball_rows(x, P, Q)
        assert abs(infos[0].B - ball_value(x, P)) < 1e-10
        pred = A[0] @ u - b[0] - 3.0 * infos[0].B
        h = 1e-6
        fd = (ball_value(x + h * x_dot(x, u, 0.2), P + h * p_dot(x, P, u, Q, 0.2))
              - ball_value(x - h * x_dot(x, u, 0.2), P - h * p_dot(x, P, u, Q, 0.2))) / (2 * h)
        assert abs(fd - pred) <= 1e-6 * (1 + abs(fd)), (fd, pred)


def test_speed_noise_rows_are_dB_dt():
    """Q(v) = Q + |v| Q_v: on each cone, (a -/+ s_v e_v)^T u - b - k B = d/dt B along the EKF
    prediction with that Q(v), for trcbf (with margin) and ball."""
    rng = np.random.default_rng(23)
    ob = Obstacle(0.0, 0.0, 0.47)
    Q, Q_v = np.diag([2e-4, 2e-4, 5e-4]), np.diag([4e-3, 4e-3, 1e-2])
    ft = SafetyFilter([ob], 'trcbf', 0.2, 0.33, 3.0, ETA3, 0.0, 1.5, 0.38)
    fb = SafetyFilter([ob], 'ball', 0.2, 0.33, 3.0, ETA3, 0.0, 1.5, 0.38)

    def ball_value(x, P):
        return robust_value(x, np.linalg.eigvalsh(P[:2, :2])[-1] * np.eye(3), ob)

    for _ in range(200):
        x = np.array([rng.uniform(0.8, 2), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)])
        P = rand_spd(rng)
        u = np.array([rng.uniform(-0.5, 1.5), rng.uniform(-1, 1)])
        sgn = 1.0 if u[0] >= 0 else -1.0
        Qu = Q + abs(u[0]) * Q_v
        c, c_dot = rng.uniform(1, 4), rng.uniform(0, 30)
        h = 1e-6
        A, b, infos = ft.trcbf_rows(x, P, c, c_dot, Q, Q_v)
        assert infos[0].s_v >= 0.0
        pred = (A[0][0] - sgn * infos[0].s_v) * u[0] + A[0][1] * u[1] - b[0] - 3.0 * infos[0].B

        def at(s, x=x, P=P, u=u, c=c, c_dot=c_dot, Qu=Qu):
            xs = x + s * x_dot(x, u, 0.2)
            return robust_value(xs, (c + s * c_dot) * (P + s * p_dot(x, P, u, Qu, 0.2)), ob)

        fd = (at(h) - at(-h)) / (2 * h)
        assert abs(fd - pred) <= 1e-6 * (1 + abs(fd)), (fd, pred)
        A, b, infos = fb.ball_rows(x, P, Q, Q_v)
        pred = (A[0][0] - sgn * infos[0].s_v) * u[0] + A[0][1] * u[1] - b[0] - 3.0 * infos[0].B
        fd = (ball_value(x + h * x_dot(x, u, 0.2), P + h * p_dot(x, P, u, Qu, 0.2))
              - ball_value(x - h * x_dot(x, u, 0.2), P - h * p_dot(x, P, u, Qu, 0.2))) / (2 * h)
        assert abs(fd - pred) <= 1e-6 * (1 + abs(fd)), (fd, pred)


def test_speed_noise_solution_satisfies_cone_row():
    """solve() with Q_v: the returned u satisfies the row of its own cone; Q_v = 0 changes nothing."""
    rng = np.random.default_rng(29)
    ob = Obstacle(0.0, 0.0, 0.47)
    Q, Q_v = np.diag([2e-4, 2e-4, 5e-4]), np.diag([4e-3, 4e-3, 1e-2])
    for meth in ('trcbf', 'ball'):
        f = SafetyFilter([ob], meth, 0.2, 0.33, 1.0, ETA3, 0.0, 1.5, 0.38, w_omega=0.1,
                         reverse=True, v_rev=0.5)
        n_rev = 0
        for _ in range(300):
            x = np.array([rng.uniform(0.5, 1.2), rng.uniform(-0.6, 0.6), rng.uniform(-3, 3)])
            P = rand_spd(rng, 0.03)
            u_des = np.array([rng.uniform(0.2, 1.0), rng.uniform(-1, 1)])
            r0 = f.solve(u_des, x, P, Q=Q)
            r0z = f.solve(u_des, x, P, Q=Q, Q_v=np.zeros((3, 3)))
            assert r0.feasible == r0z.feasible and np.array_equal(r0.u, r0z.u)
            res = f.solve(u_des, x, P, Q=Q, Q_v=Q_v)
            if not res.feasible:
                continue
            A, b, infos = (f.trcbf_rows(x, P, 1.0, 0.0, Q, Q_v) if meth == 'trcbf'
                           else f.ball_rows(x, P, Q, Q_v))
            sgn = 1.0 if res.cone == CONE_FORWARD else -1.0
            n_rev += res.cone == CONE_REVERSE
            lhs = (A[0][0] - sgn * infos[0].s_v) * res.u[0] + A[0][1] * res.u[1]
            assert lhs >= b[0] - 1e-7, (meth, lhs, b[0])
        assert n_rev > 0, meth                 # the reverse cone was exercised


def test_ekf_speed_noise():
    """PoseEKF with Q_v: P grows by Q + |v| Q_v (forward and reverse alike); Q_v = 0 is the old EKF."""
    Q, Q_v = np.diag([1e-4, 1e-4, 2e-4]), np.diag([3e-3, 3e-3, 6e-3])
    for v in (0.0, 0.6, -0.6):
        a, b0 = PoseEKF(0.2, Q, Q_v), PoseEKF(0.2, Q + abs(v) * Q_v)
        for e in (a, b0):
            e.reset([0.3, -0.2, 0.4], np.diag([1e-3, 2e-3, 3e-3]))
            e.predict([v, 0.3], 0.1)
        assert np.allclose(a.P, b0.P, atol=1e-15) and np.allclose(a.xhat, b0.xhat, atol=1e-15)
    a, b0 = PoseEKF(0.2, Q), PoseEKF(0.2, Q, np.zeros((3, 3)))
    for e in (a, b0):
        e.reset([0.0, 0.0, 0.0], np.eye(3) * 1e-3)
        e.predict([0.5, 0.2], 0.1)
    assert np.array_equal(a.P, b0.P)


def test_eta_dof():
    """eta_dof 2 gives chi2_{2,gamma}; with margin it is refused; bad q values are refused."""
    from dataclasses import replace
    path = load_path(TRACK)
    c2 = TrcbfController(Config(eta_dof=2, gamma=0.99), path)
    assert abs(c2.eta - 9.21034037197618) < 1e-9
    assert abs(TrcbfController(Config(gamma=0.99), path).eta - chi2_ppf(3, 0.99)) < 1e-12
    for bad in (dict(eta_dof=1), dict(eta_dof=2, margin=True), dict(eta_dof=2, method='mrcbf'),
                dict(q_pos_v=-1e-3)):
        try:
            replace(Config(), **bad).validate()
        except ValueError:
            continue
        raise AssertionError(bad)


def test_deadband_input_set():
    """v_dead > 0: u is 0 or |v| >= v_dead, satisfies its cone's rows, and is no worse than any
    feasible point of a grid over U = {0} U cones; a row that allows only 0 < v < v_dead gives the stop."""
    from trcbf_ros.core.filter import CONE_STOP
    VD = 0.105
    rng = np.random.default_rng(31)
    ob = Obstacle(0.0, 0.0, 0.47)
    Q, Q_v = np.diag([1e-4, 1e-4, 2.5e-4]), np.diag([4e-3, 4e-3, 1e-2])
    f = SafetyFilter([ob], 'trcbf', 0.2, 0.33, 1.0, ETA3, 0.0, 1.5, 0.38, w_omega=0.1,
                     reverse=True, v_rev=0.5, v_dead=VD)
    vs = np.r_[np.linspace(-0.5, -VD, 40), 0.0, np.linspace(VD, 1.5, 120)]
    seen = set()
    for _ in range(300):
        x = np.array([rng.uniform(0.5, 1.2), rng.uniform(-0.6, 0.6), rng.uniform(-3, 3)])
        P = rand_spd(rng, 0.03)
        u_des = np.array([rng.uniform(0.2, 1.0), rng.uniform(-1, 1)])
        res = f.solve(u_des, x, P, Q=Q, Q_v=Q_v)
        A, b, infos = f.trcbf_rows(x, P, 1.0, 0.0, Q, Q_v)

        def ok(u):
            if u[0] == 0.0:
                return u[1] == 0.0 and b[0] <= 0.0
            fwd = u[0] > 0
            sgn = 1.0 if fwd else -1.0
            if (A[0][0] - sgn * infos[0].s_v) * u[0] + A[0][1] * u[1] < b[0] - 1e-7:
                return False
            A_in, b_in = f.input_rows(forward=fwd)
            return all(np.dot(a, u) >= bb - 1e-9 for a, bb in zip(A_in, b_in))

        def cost(u):
            return (u[0] - u_des[0]) ** 2 + 0.1 * (u[1] - u_des[1]) ** 2

        best = math.inf
        for v in vs:
            wmax = abs(v) * math.tan(0.38) / 0.33
            for w in np.linspace(-wmax, wmax, 41) if v != 0.0 else [0.0]:
                if ok((v, w)):
                    best = min(best, cost((v, w)))
        if not res.feasible:
            assert best == math.inf
            continue
        seen.add(res.cone)
        assert res.u[0] == 0.0 or abs(res.u[0]) >= VD - 1e-9, res.u
        assert (res.cone == CONE_STOP) == (res.u[0] == 0.0 and res.u[1] == 0.0)
        assert ok(res.u), res.u
        assert cost(res.u) <= best + 1e-9
    assert {CONE_FORWARD, CONE_REVERSE, CONE_STOP} <= seen, seen
    g = SafetyFilter([], 'none', 0.2, 0.33, 1.0, ETA3, 0.0, 1.5, 0.38, reverse=True, v_rev=0.5)
    u0, *_ = g.project([0.5, 0.0], [[-1.0, 0.0]], [-0.05])               # v <= 0.05
    assert abs(u0[0] - 0.05) < 1e-12
    gd = SafetyFilter([], 'none', 0.2, 0.33, 1.0, ETA3, 0.0, 1.5, 0.38, reverse=True, v_rev=0.5,
                      v_dead=VD)
    u1, ok1, _, cone = gd.project([0.5, 0.0], [[-1.0, 0.0]], [-0.05])
    assert ok1 and cone == CONE_STOP and not np.any(u1)
    for bad in (dict(v_dead=1.5), dict(v_dead=-0.1), dict(method='cccbf', alpha_form='sqrt', alpha_a=2.0)):
        try:
            from dataclasses import replace
            replace(Config(), **bad).validate()
        except ValueError:
            continue
        raise AssertionError(bad)


def test_every_filter_satisfies_its_constraints():
    """The returned u lies in the chosen cone (or is the deadband's stop) and satisfies the method's own obstacle
    constraints (mrcbf, cccbf, cccbf_eta: their second-order cones), without and with the deadband."""
    methods = ['nominal', 'trcbf', 'ball', 'bcbf', 'mrcbf', 'cccbf', 'cccbf_eta']
    rng = np.random.default_rng(18)
    obs = [Obstacle(0.0, 0.0, 0.47), Obstacle(0.9, 0.6, 0.47)]
    Q = np.diag([2e-3, 2e-3, 5e-3])
    for meth, vd in [(m, v) for m in methods for v in (0.0, 0.105)]:
        f = SafetyFilter(obs, meth, 0.2, 0.33, 3.0, ETA3, 0.0, 1.0, 0.38, w_omega=0.1,
                         reverse=True, v_rev=0.5, v_dead=vd, gamma=0.99)
        n_ok = 0
        for _ in range(40 if meth in SOCP_METHODS else 200):
            x = np.array([rng.uniform(-1.6, -0.5), rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8)])
            P = rand_spd(rng, scale=0.03)
            u_des = np.array([rng.uniform(0.2, 1.0), rng.uniform(-1, 1)])
            lo, hi = sorted(rng.uniform(-0.38, 0.38, 2))
            res = f.solve(u_des, x, P, 1.0, 0.0, Q, lo, hi)
            if not res.feasible:
                continue
            n_ok += 1
            if res.cone == CONE_STOP:
                assert vd > 0.0 and not np.any(res.u), (meth, res.u)
            else:
                A_in, b_in = f.input_rows(lo, hi, res.cone == CONE_FORWARD)
                assert np.all(np.array(A_in) @ res.u >= np.array(b_in) - 1e-7), (meth, res.u)
                assert abs(res.u[0]) >= vd - 1e-7, (meth, res.u)
            if meth in SOCP_METHODS:
                assert np.all(conic.soc_slack(f.soc_rows(x, P), res.u) >= -1e-5), meth
            else:
                rows = {'nominal': lambda: f.nominal_rows(x),
                        'trcbf': lambda: f.trcbf_rows(x, P, 1.0, 0.0, Q),
                        'ball': lambda: f.ball_rows(x, P, Q),
                        'bcbf': lambda: f.bcbf_rows(x, P, Q)}[meth]()
                assert np.all(np.array(rows[0]) @ res.u >= np.array(rows[1]) - 1e-7), (meth, res.u)
        assert n_ok > 20, (meth, n_ok)


def test_nominal_row_is_dh_dt():
    rng = np.random.default_rng(2)
    ob = Obstacle(0.3, -0.2, 0.47)
    f = SafetyFilter([ob], 'nominal', 0.2, 0.33, 2.0, ETA3, 0.0, 1.5, 0.38)
    for _ in range(50):
        x = np.array([rng.uniform(1, 2), rng.uniform(-1, 1), rng.uniform(-3, 3)])
        u = np.array([rng.uniform(0, 1.5), rng.uniform(-1, 1)])
        A, b, infos = f.nominal_rows(x)
        hfun = lambda z: float(np.sum((z[:2] - (ob.cx, ob.cy)) ** 2) - ob.rho ** 2)  # noqa: E731
        fd = (hfun(x + 1e-6 * x_dot(x, u, 0.2)) - hfun(x - 1e-6 * x_dot(x, u, 0.2))) / 2e-6
        assert abs(A[0] @ u - fd) < 1e-6 and abs(b[0] + 2.0 * hfun(x)) < 1e-12


# ── QP 와 입력 집합 ──────────────────────────────────────────────────
def test_qp_is_projection():
    """u is feasible and <u_des - u, v - u> <= 0 for feasible v (projection onto a convex set)."""
    rng = np.random.default_rng(3)
    n_checked = 0
    for _ in range(300):
        m = rng.integers(1, 8)
        A = rng.normal(size=(m, 2))
        b = rng.normal(size=m) - 1.0
        u_des = rng.normal(size=2) * 3
        u, ok, _ = qp.project(u_des, A, b)
        V = rng.normal(size=(4000, 2)) * 5
        feas = np.all(V @ A.T >= b, axis=1)
        if not ok:
            assert not feas.any()
            continue
        assert np.all(A @ u >= b - 1e-8)
        if feas.any():
            assert np.max((V[feas] - u) @ (u_des - u)) <= 1e-7 * (1 + np.linalg.norm(u_des - u))
            n_checked += 1
    assert n_checked > 100
    _, ok, _ = qp.project([0.0, 0.0], [[1.0, 0.0], [-1.0, 0.0]], [1.0, 0.0])  # u >= 1 and u <= 0
    assert not ok


def test_input_rows_match_steering_bounds():
    f = SafetyFilter([], 'none', 0.2, 0.33, 1.0, ETA3, 0.0, 1.5, 0.38)
    A, b = (np.array(z) for z in f.input_rows(0.04, 0.16))
    rng = np.random.default_rng(4)
    for _ in range(2000):
        u = np.array([rng.uniform(0.01, 1.5), rng.uniform(-2, 2)])
        inside = bool(np.all(A @ u >= b - 1e-12))
        delta = omega_to_steer(u[0], u[1], 0.33)
        assert inside == (0.04 - 1e-9 <= delta <= 0.16 + 1e-9), (u, delta)
    # at v = 0 the steering rows force omega = 0: a point behind the cone projects to the origin
    u0, ok, _ = qp.project([-1.0, 0.05], A, b)
    assert ok and np.allclose(u0, 0.0, atol=1e-12), u0


def test_reverse_rows_match_steering_bounds():
    """Reverse cone: -v_rev <= v <= 0 and delta = atan(omega L / v) in the window; no v > 0;
    at v = 0 only omega = 0."""
    f = SafetyFilter([], 'none', 0.2, 0.33, 1.0, ETA3, 0.0, 1.5, 0.38, reverse=True, v_rev=0.5)
    A, b = (np.array(z) for z in f.input_rows(-0.1, 0.25, forward=False))
    rng = np.random.default_rng(14)
    for _ in range(3000):
        u = np.array([rng.uniform(-0.8, 0.5), rng.uniform(-2, 2)])
        if abs(u[0]) < 0.01:
            continue
        inside = bool(np.all(A @ u >= b - 1e-12))
        delta = omega_to_steer(u[0], u[1], 0.33)
        want = -0.5 <= u[0] < 0.0 and -0.1 - 1e-9 <= delta <= 0.25 + 1e-9
        assert inside == want, (u, delta)
    assert np.all(A @ np.zeros(2) >= b)                          # v = 0, omega = 0 is in
    assert not np.all(A @ np.array([0.0, 0.1]) >= b - 1e-12)     # no turning in place


def test_weighted_two_cone_qp_is_optimal():
    """project() minimizes (v - v_d)^2 + w (omega - omega_d)^2 over the union of the cones intersected
    with the obstacle rows: no feasible sample of either cone is cheaper."""
    rng = np.random.default_rng(15)
    n_rev = 0
    for _ in range(200):
        w = float(rng.choice([1.0, 0.3, 0.1, 0.03]))
        f = SafetyFilter([], 'none', 0.2, 0.33, 1.0, ETA3, 0.0, 1.0, 0.38, w_omega=w,
                         reverse=True, v_rev=0.5)
        m = int(rng.integers(0, 3))
        Ab = rng.normal(size=(m, 2))
        bb = rng.normal(size=m) * 0.3
        u_des = np.array([rng.uniform(0, 1.0), rng.uniform(-1.5, 1.5)])
        lo, hi = sorted(rng.uniform(-0.38, 0.38, 2))
        u, ok, _, cone = f.project(u_des, Ab, bb, lo, hi)
        V = np.column_stack([rng.uniform(-0.5, 1.0, 20000), rng.uniform(-2.5, 2.5, 20000)])
        feas = np.zeros(len(V), dtype=bool)
        for fwd in (True, False):
            A_in, b_in = f.input_rows(lo, hi, fwd)
            A = np.array(A_in + [list(r) for r in Ab], dtype=float)
            bv = np.array(b_in + list(bb), dtype=float)
            feas |= np.all(V @ A.T >= bv - 1e-12, axis=1)
        if not ok:
            assert not feas.any()
            continue
        n_rev += cone == CONE_REVERSE
        assert (u[0] <= 1e-12) if cone == CONE_REVERSE else (u[0] >= -1e-12), (u, cone)
        cost = (u[0] - u_des[0]) ** 2 + w * (u[1] - u_des[1]) ** 2
        cv = (V[feas, 0] - u_des[0]) ** 2 + w * (V[feas, 1] - u_des[1]) ** 2
        assert cv.size == 0 or cost <= cv.min() + 1e-9, (cost, cv.min())
    assert n_rev > 5, n_rev


def test_reverse_when_forward_is_blocked():
    """A row that forbids v >= 0 leaves only the reverse cone; without reverse it is infeasible."""
    for reverse in (True, False):
        f = SafetyFilter([], 'none', 0.2, 0.33, 1.0, ETA3, 0.0, 1.0, 0.38, w_omega=0.1,
                         reverse=reverse, v_rev=0.4)
        u, ok, _, cone = f.project([0.5, 0.2], [[-1.0, 0.0]], [0.1])     # v <= -0.1
        if reverse:
            assert ok and cone == CONE_REVERSE and -0.4 - 1e-12 <= u[0] <= -0.1 + 1e-12, (u, cone)
        else:
            assert not ok
    f = SafetyFilter([], 'none', 0.2, 0.33, 1.0, ETA3, 0.0, 1.0, 0.38, w_omega=0.1, reverse=True,
                     v_rev=0.4)
    _, ok, _, cone = f.project([0.5, 0.2], [], [])                         # free road: forward
    assert ok and cone == CONE_FORWARD


def test_default_filter_is_plain_projection():
    """w_omega = 1, no reverse: the same arithmetic as before the weight and reverse were added."""
    rng = np.random.default_rng(16)
    f = SafetyFilter([], 'none', 0.2, 0.33, 1.0, ETA3, 0.0, 1.5, 0.38)
    for _ in range(200):
        Ab = rng.normal(size=(2, 2))
        bb = rng.normal(size=2) * 0.3
        u_des = rng.normal(size=2)
        A_in, b_in = f.input_rows(-0.3, 0.2)
        u0, ok0, act0 = qp.project(u_des, np.array(A_in + [list(r) for r in Ab]),
                                   np.array(b_in + list(bb)))
        u1, ok1, act1, _ = f.project(u_des, Ab, bb, -0.3, 0.2)
        assert ok0 == ok1 and np.array_equal(u0, u1) and np.array_equal(act0, act1)


def test_steer_window_respects_servo_rate():
    """The window is exactly the servo command +- rate*dt around the last command, mapped."""
    cfg = Config()
    step = cfg.max_steer_rate / cfg.control_rate
    for cmd_prev in np.linspace(-0.4, 0.4, 41):
        d_prev = cfg.cmd_to_act(cmd_prev)
        lo, hi = cfg.steer_window(d_prev)
        assert abs(cfg.act_to_cmd(hi) - min(0.4, cmd_prev + step)) < 1e-12
        assert abs(cfg.act_to_cmd(lo) - max(-0.4, cmd_prev - step)) < 1e-12


def test_measurement_schedule_under_jitter():
    """Updates every N ticks whatever the tick times; c reaches c_max at the update (Cor. 2)."""
    if not os.path.isfile(TRACK):
        print('  (skip: mlcs_mpc waypoints not found)')
        return
    from trcbf_ros.core.controller import TrcbfController
    from trcbf_ros.core.sim import start_pose
    cfg = Config(margin=True)
    ctrl = TrcbfController(cfg, load_path(TRACK))
    rng = np.random.default_rng(6)
    t, rear = 1.7e9, start_pose(load_path(TRACK))       # epoch-like times, as in the node
    ctrl.reset(t, rear, 0)
    meas, cs = [], []
    for _ in range(500):
        t += 0.02 + rng.uniform(-1e-3, 1e-3)
        r = ctrl.step(t, rear, bench=True).row
        meas.append(r['meas'])
        cs.append(r['c'])
    idx = np.flatnonzero(meas)
    assert np.all(np.diff(idx) == 5), np.diff(idx)
    c_end = 1.0 + (ctrl.margin.c_max - 1.0) * 4 / 5     # last tick before an update
    assert all(abs(cs[i - 1] - c_end) < 1e-12 for i in idx[1:])
    assert all(cs[i] == 1.0 for i in idx)


def test_controller_reset_reference():
    """margin with psi (v7, compensated): at every update tick psi_j = B_j(xhat, P) (c = 1), the row value Bc_j
    starts the period on psi_j, and psi_j >= 0 on the last tick before an update when the period started at b >= 0.
    Without the margin, psi = 0."""
    if not os.path.isfile(TRACK):
        print('  (skip: mlcs_mpc waypoints not found)')
        return
    from trcbf_ros.core.sim import start_pose
    path = load_path(TRACK)
    for ref in ('compensated', 'linear', 'exp'):
        ctrl = TrcbfController(Config(margin=True, margin_ref=ref, obs_lateral=0.3), path)
        assert abs(ctrl.margin.c_max - 2.0) < 1e-12
        t, rear = 0.0, start_pose(path)
        ctrl.reset(t, rear, 0)
        rows = []
        for _ in range(60):
            t += 0.02
            rows.append(ctrl.step(t, rear, bench=True).row)
        n_ob = len(ctrl.obstacles)
        starts = [i for i, r in enumerate(rows) if r['meas']]
        for i in starts:
            for j in range(n_ob):
                assert rows[i]['c'] == 1.0
                assert abs(rows[i][f'psi{j}'] - rows[i][f'B{j}']) < 1e-12
                assert abs(rows[i][f'psi{j}'] - rows[i][f'Bc{j}']) < 1e-12
        for i0, i1 in zip(starts[:-1], starts[1:], strict=True):
            for j in range(n_ob):
                if rows[i0][f'psi{j}'] >= 0.0:
                    assert rows[i1 - 1][f'psi{j}'] >= 0.0
    for form in ('sat', 'sqrt'):                       # psi decays at k_alpha: linear alpha only
        try:
            Config(margin=True, alpha_form=form, alpha_a=1.0).validate()
            raise AssertionError(f'{form} with psi accepted')
        except ValueError:
            pass
    Config(margin=True, margin_ref='none', alpha_form='sat', alpha_a=1.0).validate()
    ctrl = TrcbfController(Config(margin=False), path)
    ctrl.reset(0.0, start_pose(path), 0)
    r = ctrl.step(0.02, start_pose(path), bench=True).row
    assert ctrl.ref is None and r['psi0'] == 0.0


# ── EKF ──────────────────────────────────────────────────────────────
def test_ekf_consistency_static():
    """Static truth, Q = 0: average NEES over the updates is n = 3."""
    rng = np.random.default_rng(5)
    nees = []
    for trial in range(200):
        x = np.array([rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-3, 3)])
        src = MeasurementSource(trial, 'aniso', 0.05, 0.05, 0.15, 0.03)
        ekf = PoseEKF(0.2, np.zeros((3, 3)))
        y = src.sample(x)
        ekf.reset(y, src.cov(y[2]))
        for _ in range(5):
            ekf.predict(np.zeros(2), 0.1)
            ekf.update(src.sample(x), src.cov(x[2]))
        e = x - ekf.xhat
        e[2] = (e[2] + math.pi) % (2 * math.pi) - math.pi
        nees.append(e @ np.linalg.solve(ekf.P, e))
    assert 2.5 < np.mean(nees) < 3.5, np.mean(nees)


def test_meas_cov_aniso_frame():
    R = meas_cov(math.pi / 2, 'aniso', 0.05, 0.05, 0.15, 0.03)
    assert abs(R[1, 1] - 0.15 ** 2) < 1e-12 and abs(R[0, 0] - 0.03 ** 2) < 1e-12  # 앞(+y)이 sigma_par


# ── pure pursuit ─────────────────────────────────────────────────────
def test_pure_pursuit_on_circle():
    R, L, d = 1.0, 0.33, 0.2
    t = np.linspace(0, 2 * math.pi, 2000, endpoint=False)
    pp = PurePursuit(np.c_[R * np.cos(t), R * np.sin(t)], L, d, 0.6, 1.0, 0.5)
    rear, yaw = np.array([R, 0.0]), math.pi / 2              # CCW, rear axle on the circle
    xhat = np.array([rear[0] + d * math.cos(yaw), rear[1] + d * math.sin(yaw), yaw])
    u, _, _ = pp.command(xhat)
    delta = omega_to_steer(u[0], u[1], L)
    assert abs(delta - math.atan(L / R)) < 0.01, delta


# ── 설정 파일 ────────────────────────────────────────────────────────
def test_frenet_obstacles():
    """Frenet round trip on the track; the default (s, d) reproduce the former mocap coordinates;
    obs_lateral moves every obstacle to that distance from the path on its own side."""
    if not os.path.isfile(TRACK):
        print('  (skip: mlcs_mpc waypoints not found)')
        return
    from trcbf_ros.core.frenet import ClosedPath
    xy = load_path(TRACK)
    path = ClosedPath(xy)
    rng = np.random.default_rng(3)
    # piecewise-linear path: inside a vertex the foot may move to the next segment
    for _ in range(50):
        s, d = rng.uniform(0, path.length), rng.uniform(-0.3, 0.3)
        s2, d2 = path.project(path.to_xy(s, d))
        assert abs(((s2 - s + path.length / 2) % path.length) - path.length / 2) < 0.01
        assert abs(d2 - d) < 1e-3
    old = [(-0.283, 1.033), (-1.730, -0.558), (0.435, -1.282)]  # obs_x / obs_y before 2026-11-26
    for ob, (x, y) in zip(Config().obstacles(xy), old, strict=True):
        assert math.hypot(ob.cx - x, ob.cy - y) < 2e-3, (ob, x, y)
    cfg = Config(obs_lateral=0.3)
    for ob, (_, d0, _) in zip(cfg.obstacles(xy), Config().obstacle_sd(), strict=True):
        s, d = path.project((ob.cx, ob.cy))
        assert abs(abs(d) - 0.3) < 1e-6 and d * d0 > 0, (s, d, d0)


def test_state_to_rear():
    """Front-axle report -> rear axle: L behind along the heading, same yaw/vx/r, vy - L r; the
    control point d ahead of the rear axle is L - d behind the front axle."""
    L, d = 0.33, 0.2
    rng = np.random.default_rng(5)
    for _ in range(50):
        rear = np.array([*rng.uniform(-3, 3, 2), rng.uniform(-math.pi, math.pi)])
        vx, r = rng.uniform(-1, 2), rng.uniform(-2, 2)
        front = (rear[0] + L * math.cos(rear[2]), rear[1] + L * math.sin(rear[2]), rear[2])
        pose, tw = state_to_rear(front, (vx, L * r, r), 'front', L)
        assert np.allclose(pose, rear, atol=1e-12) and np.allclose(tw, (vx, 0.0, r), atol=1e-12)
        x = rear_to_point(*pose, d)
        assert np.allclose(x[:2], np.array(front[:2]) - (L - d) * np.array([math.cos(rear[2]), math.sin(rear[2])]))
        assert state_to_rear(rear, (vx, 0.1, r), 'rear', L) == (tuple(rear), (vx, 0.1, r))
    try:
        state_to_rear(rear, (0, 0, 0), 'center', L)
        raise AssertionError('unknown ref accepted')
    except ValueError:
        pass


def test_yaml_keys_are_parameters():
    """Every key in config/trcbf.yaml is a Config field or a node parameter, and every Config
    field except the ones the launch takes from mlcs_mpc hmpc.yaml is in the yaml."""
    from dataclasses import fields
    keys = re.findall(r'^\s{4}(\w+):', open(os.path.join(PKG, 'config', 'trcbf.yaml')).read(), re.M)
    node_src = open(os.path.join(PKG, 'trcbf_ros', 'trcbf_node.py')).read()
    node_params = set(re.findall(r"declare_parameter\('(\w+)'", node_src))
    cfg_fields = {f.name for f in fields(Config)}
    unknown = set(keys) - cfg_fields - node_params
    assert not unknown, unknown
    from_hmpc = {'steer_map_cmd', 'steer_map_act', 'max_steer', 'max_steer_rate'}
    missing = cfg_fields - set(keys) - from_hmpc
    assert not missing, missing


def test_yaml_config_loads():
    """load_config(config/trcbf.yaml) gives a valid Config with the car settings."""
    try:
        import yaml  # noqa: F401
    except ImportError:
        print('  (skip: PyYAML not installed)')
        return
    cfg = load_config(YAML)
    cfg.validate()
    assert cfg.method == 'trcbf' and cfg.reverse and cfg.w_omega == 0.1 and cfg.gamma == 0.95
    assert cfg.v_rev() == min(cfg.v_rev_max, cfg.v_ref)
    assert cfg.steer_map_cmd == Config().steer_map_cmd          # not in the yaml: from hmpc.yaml


# ── 폐루프 (ROS 없이) ────────────────────────────────────────────────
def test_closed_loop_smoke():
    """trcbf on the default track. Deterministic plant (no process noise): safe, B stays (nearly)
    nonnegative and the car keeps moving. Plant with process noise of intensity Q (EKF model
    exact): coverage near gamma -- the theory only promises P(x(t) in C) >= gamma at each t."""
    if not os.path.isfile(TRACK):
        print('  (skip: mlcs_mpc waypoints not found)')
        return
    from trcbf_ros.core.sim import simulate, summarize
    path, n_obs = load_path(TRACK), len(Config().obs_s)
    rows = simulate(Config(), path, 0, 20.0, process_noise=False)
    s = summarize(rows, n_obs)
    g = np.array([[r['gt_x'], r['gt_y']] for r in rows])
    dist = float(np.sum(np.hypot(*np.diff(g, axis=0).T)))
    assert not s['unsafe'], s
    # B(xhat, P) < 0 happens after an infeasible tick: the car is stopped (u = 0) and P_dot = Q > 0
    # keeps shrinking B until the next measurement; between feasible ticks the shortfall of the
    # zero-order hold is ~1e-5
    assert s['min_B'] > -0.05, s
    assert dist > 10.0, dist
    cov = np.mean([summarize(simulate(Config(), path, k, 20.0), n_obs)['coverage'] for k in range(3)])
    assert 0.85 < cov <= 1.0, cov


def test_closed_loop_blocked_path_with_reverse():
    """Obstacles on the path (obs_lateral 0), deterministic plant, trcbf and ball. Car settings of the
    yaml (preset C: k_alpha 1, deadband, Q(v)): safe, and the car steers around the obstacles on the
    forward cone and keeps going. The 11-30 settings (k_alpha 10, no deadband, constant Q): safe, and
    the filter backs up (reverse cone) in front of the obstacle. mrcbf (no deadband): one short run and
    its solve time.

    Both cases keep the 12-01 car disc (d 0.2, r_car 0.32), as when they were written. With an obstacle
    head-on the forward run can stall in front of it: at d 0.2 seed 0 steers around but seeds 1-3 stop
    at the first obstacle, at d 0.175 (the yaml from 12-22) seed 0 stops too; r_car does not change it.
    The test checks the forward/reverse behaviour, not that every d gets around."""
    if not os.path.isfile(TRACK):
        print('  (skip: mlcs_mpc waypoints not found)')
        return
    try:
        base = load_config(YAML, obs_lateral=0.0, d=0.2, r_car=0.32)
    except ImportError:
        print('  (skip: PyYAML not installed)')
        return
    from dataclasses import replace

    from trcbf_ros.core.sim import simulate, summarize
    path = load_path(TRACK)
    old = replace(base, k_alpha=10.0, v_dead=0.0, r_car=0.35, v_ref=0.5, lookahead=0.67,
                  q_pos=0.002, q_theta=0.005, q_pos_v=0.0, q_theta_v=0.0)
    for meth in ('trcbf', 'ball'):
        rows = simulate(replace(base, method=meth), path, 0, 25.0, process_noise=False)
        s = summarize(rows, len(base.obs_s))
        g = np.array([[r['gt_x'], r['gt_y']] for r in rows])
        assert not s['unsafe'], (meth, 'yaml', s)
        assert float(np.sum(np.hypot(*np.diff(g, axis=0).T))) > 10.0, (meth, 'yaml: goes around')
        rows = simulate(replace(old, method=meth), path, 0, 25.0, process_noise=False)
        s = summarize(rows, len(base.obs_s))
        assert not s['unsafe'], (meth, '11-30', s)
        assert any(r['cone'] == CONE_REVERSE for r in rows), (meth, '11-30: backs up')
    for meth in (*SOCP_METHODS, 'bcbf'):                     # the yaml settings, deadband included
        rows = simulate(replace(base, method=meth), path, 0, 6.0, process_noise=False)
        s = summarize(rows, len(base.obs_s))
        g = np.array([[r['gt_x'], r['gt_y']] for r in rows])
        assert not s['unsafe'], (meth, s)
        assert sum(r['feasible'] for r in rows) > len(rows) // 2, (meth, s)       # the solver really runs
        assert float(np.sum(np.hypot(*np.diff(g, axis=0).T))) > 1.0, meth
        print(f"  {meth} solve p95 {s['solve_ms_p95']:.1f} ms (this machine)")


# ── CC-CBF (12-02) ────────────────────────────────────────────────────
def test_norm_ppf():
    # scipy.stats.norm.ppf 값
    for p, ref in [(0.95, 1.6448536269514722), (0.99, 2.3263478740408408), (0.5, 0.0)]:
        assert abs(norm_ppf(p) - ref) < 1e-9, p


def _cc_phi(x, u, ob, k, d):
    """Phi(x, u) = grad h(x)^T g(x) u + k h(x) on the pose state, disc at P."""
    from trcbf_ros.core.model import g_matrix
    dp = x[:2] - (ob.cx, ob.cy)
    return float(2.0 * dp @ g_matrix(x[2], d)[:2, :] @ u + k * (dp @ dp - ob.rho ** 2))


def test_cccbf_rows_are_the_linearized_chance_constraint():
    """cc_rows: e^T u + f = Phi(xhat, u) and C u + d = z L^T grad_x Phi(xhat, u) (finite differences), pose state;
    on the lifted state with two discs the same identity with the disc barrier."""
    from trcbf_ros.core.cccbf import cc_rows
    rng = np.random.default_rng(43)
    ob, k, d, z = Obstacle(0.0, 0.0, 0.44), 2.0, 0.2, norm_ppf(0.99)
    for _ in range(50):
        x = np.array([rng.uniform(0.6, 1.6), rng.uniform(-1, 1), rng.uniform(-3, 3)])
        P = rand_spd(rng)
        u = np.array([rng.uniform(-0.5, 1.5), rng.uniform(-1, 1)])
        (C, dd, e, f), = cc_rows([ob], x, P, z, k, d)
        assert abs(e @ u + f - _cc_phi(x, u, ob, k, d)) < 1e-12
        h = 1e-6
        grad = np.array([(_cc_phi(x + h * np.eye(3)[i], u, ob, k, d) - _cc_phi(x - h * np.eye(3)[i], u, ob, k, d))
                         / (2 * h) for i in range(3)])
        assert np.allclose(C @ u + dd, z * np.linalg.cholesky(P).T @ grad, atol=1e-6)
    obs = [Obstacle(0.0, 0.0, 0.32, e_, 0.20) for e_ in TWO_DISCS['disc_ell']]

    def phi_l(zz, u, ob):
        M = disc_map(ob.ell, True)
        m = M @ zz - (ob.cx, ob.cy)
        return float(2.0 * m @ M @ x_dot_any(zz, u, d, True) + k * (m @ m - ob.rho ** 2))

    for _ in range(30):
        th = rng.uniform(-3, 3)
        zz = np.array([rng.uniform(0.6, 1.6), rng.uniform(-1, 1), math.cos(th), math.sin(th)])
        P = rand_spd4(rng)
        u = np.array([rng.uniform(-0.5, 1.5), rng.uniform(-1, 1)])
        for row, ob in zip(cc_rows(obs, zz, P, z, k, d, lifted=True), obs, strict=True):
            C, dd, e, f = row
            assert abs(e @ u + f - phi_l(zz, u, ob)) < 1e-12
            h = 1e-6
            grad = np.array([(phi_l(zz + h * np.eye(4)[i], u, ob) - phi_l(zz - h * np.eye(4)[i], u, ob)) / (2 * h)
                             for i in range(4)])
            assert np.allclose(C @ u + dd, z * np.linalg.cholesky(P).T @ grad, atol=1e-6)


def test_cccbf_chance_level():
    """With a small covariance (Phi nearly linear over it) an input on the boundary of the CC-CBF row has
    Pr(Phi(x, u) >= 0) close to gamma for x ~ N(xhat, P) (Monte Carlo)."""
    from trcbf_ros.core.cccbf import cc_rows
    rng = np.random.default_rng(47)
    ob, k, d, gamma = Obstacle(0.0, 0.0, 0.44), 2.0, 0.2, 0.95
    z = norm_ppf(gamma)
    x = np.array([0.9, -0.3, 2.6])
    P = np.diag([1e-4, 1e-4, 3e-4])
    (C, dd, e, f), = cc_rows([ob], x, P, z, k, d)
    # a speed v on the boundary along u = (v, 0): e_v v + f = || C_v v + dd ||  (bisection)
    lo, hi = 0.0, 3.0
    slack = lambda v: e[0] * v + f - np.linalg.norm(C[:, 0] * v + dd)  # noqa: E731
    assert slack(lo) > 0 > slack(hi)
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if slack(mid) > 0 else (lo, mid)
    u = np.array([lo, 0.0])
    xs = rng.multivariate_normal(x, P, size=20000)
    frac = np.mean([_cc_phi(xi, u, ob, k, d) >= 0.0 for xi in xs])
    assert abs(frac - gamma) < 0.01, frac


def test_cccbf_eta_uses_the_trcbf_radius():
    """cccbf_eta: the CC-CBF rows with z = sqrt(eta), TRCBF's ellipsoid radius (2.80 at gamma 0.95, 3 dof), so its
    cone is cccbf's cone scaled by sqrt(eta) / z_gamma; cccbf keeps z_gamma = Phi^-1(gamma)."""
    eta = chi2_ppf(3, 0.95)
    obs = [Obstacle(0.0, 0.0, 0.44)]
    cc = SafetyFilter(obs, 'cccbf', 0.2, 0.33, 2.0, eta, 0.0, 1.0, 0.38, gamma=0.95)
    ce = SafetyFilter(obs, 'cccbf_eta', 0.2, 0.33, 2.0, eta, 0.0, 1.0, 0.38, gamma=0.95)
    assert abs(cc.z - norm_ppf(0.95)) < 1e-12
    assert abs(ce.z - math.sqrt(eta)) < 1e-12 and abs(ce.z - 2.7955) < 1e-3
    x, P = np.array([0.9, -0.3, 2.6]), np.diag([1e-3, 1e-3, 3e-3])
    (C1, d1, e1, f1), = cc.soc_rows(x, P)
    (C2, d2, e2, f2), = ce.soc_rows(x, P)
    s = ce.z / cc.z
    assert np.allclose(C2, s * C1) and np.allclose(d2, s * d1) and np.allclose(e2, e1) and np.allclose(f2, f1)
    Config(method='cccbf_eta').validate()


# ── 상태 (x, y, cos θ, sin θ) 와 원 두 개 (12-02) ───────────────────────
TWO_DISCS = dict(disc_ell=[-0.14875, 0.10375], disc_r=[0.20, 0.20], lifted=True, eta_dof=4)


def test_lifted_dynamics_match_pose():
    """From lift(x0) the lifted ODE stays lift(x(t)) of the pose ODE (same u, RK4 steps)."""
    rng = np.random.default_rng(31)

    def rk4(f, x, h):
        k1 = f(x)
        k2 = f(x + 0.5 * h * k1)
        k3 = f(x + 0.5 * h * k2)
        k4 = f(x + h * k3)
        return x + h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)

    for _ in range(20):
        x = np.array([rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-3, 3)])
        z = lift(x)
        u = np.array([rng.uniform(-0.5, 1.5), rng.uniform(-1.5, 1.5)])
        for _ in range(100):
            x = rk4(lambda s: x_dot(s, u, 0.2), x, 0.01)
            z = rk4(lambda s: x_dot_any(s, u, 0.2, True), z, 0.01)
        assert np.max(np.abs(lift(x) - z)) < 1e-9
        assert np.max(np.abs(unlift(z)[:2] - x[:2])) < 1e-9


def rand_spd4(rng):
    A = rng.normal(size=(4, 4)) * 0.05
    return A @ A.T + np.diag([4e-4, 4e-4, 1e-3, 1e-3])


def test_disc_rows_are_dB_dt_lifted():
    """Two discs on the lifted state, Q(v): on each cone (a -/+ s_v e_v)^T u - b - alpha(B) = d/dt B
    along the lifted EKF prediction, B = min over E(P) of ||M_k z - c||^2 - rho^2 (Theorem 1 as is)."""
    rng = np.random.default_rng(37)
    obs = [Obstacle(0.0, 0.0, 0.32, e, 0.20) for e in TWO_DISCS['disc_ell']]
    eta = chi2_ppf(4, 0.99)
    f = SafetyFilter(obs, 'trcbf', 0.2, 0.33, 3.0, eta, 0.0, 1.5, 0.38, lifted=True)
    Q, Q_v = np.diag([2e-4, 2e-4, 5e-4, 5e-4]), np.diag([8e-3, 8e-3, 2e-2, 2e-2])

    def value(z, P, ob):
        M = disc_map(ob.ell, True)
        m = M @ z - (ob.cx, ob.cy)
        return float(m @ m - ob.rho ** 2 + trs_solve(2 * M.T @ M, 2 * M.T @ m, P, eta).value)

    for _ in range(200):
        th = rng.uniform(-3, 3)
        z = np.array([rng.uniform(0.8, 2), rng.uniform(-1.5, 1.5), math.cos(th), math.sin(th)])
        z[2:] *= rng.uniform(0.97, 1.03)                         # an estimate need not be on the circle
        P = rand_spd4(rng)
        u = np.array([rng.uniform(-0.5, 1.5), rng.uniform(-1, 1)])
        sgn = 1.0 if u[0] >= 0 else -1.0
        Qu = Q + abs(u[0]) * Q_v
        A, b, infos = f.trcbf_rows(z, P, 1.0, 0.0, Q, Q_v)
        h = 1e-6
        for k, ob in enumerate(obs):
            pred = (A[k][0] - sgn * infos[k].s_v) * u[0] + A[k][1] * u[1] - b[k] - 3.0 * infos[k].B
            fd = (value(z + h * x_dot_any(z, u, 0.2, True), P + h * p_dot_any(z, P, u, Qu, 0.2, True), ob)
                  - value(z - h * x_dot_any(z, u, 0.2, True), P - h * p_dot_any(z, P, u, Qu, 0.2, True), ob)) / (2 * h)
            assert abs(fd - pred) <= 1e-6 * (1 + abs(fd)), (k, fd, pred)


def test_disc_on_pose_state_is_the_single_disc():
    """A disc at ell = 0 on the pose state gives the rows of the plain obstacle; a disc off P needs
    the lifted state."""
    rng = np.random.default_rng(41)
    f0 = SafetyFilter([Obstacle(0.3, -0.2, 0.44)], 'trcbf', 0.2, 0.33, 2.0, ETA3, 0.0, 1.5, 0.38)
    f1 = SafetyFilter([Obstacle(0.3, -0.2, 0.44, 0.0, 0.32)], 'trcbf', 0.2, 0.33, 2.0, ETA3, 0.0, 1.5, 0.38)
    for _ in range(20):
        x, P = np.array([rng.uniform(0.8, 2), rng.uniform(-1, 1), rng.uniform(-3, 3)]), rand_spd(rng)
        a, b = f0.trcbf_rows(x, P, 1.0, 0.0, np.eye(3) * 1e-3), f1.trcbf_rows(x, P, 1.0, 0.0, np.eye(3) * 1e-3)
        assert np.array_equal(a[0][0], b[0][0]) and a[1][0] == b[1][0]
    for bad in (lambda: SafetyFilter([Obstacle(0, 0, 0.3, 0.1, 0.2)], 'trcbf', 0.2, 0.33, 1.0, ETA3, 0.0, 1.5, 0.38),
                lambda: Config(disc_ell=[0.1], disc_r=[0.2]).validate(),
                lambda: Config(lifted=True).validate(),                    # eta_dof must be 4
                lambda: Config(**TWO_DISCS, method='ball').validate()):
        try:
            bad()
        except ValueError:
            continue
        raise AssertionError('accepted')
    Config(**TWO_DISCS).validate()


def test_lifted_ekf_consistency_static():
    """Static truth, Q = 0, lifted EKF: average 4-D NEES over the updates is about 4 (the radial
    direction is measured with sigma_r, so its share is small but counted), |(c, s)| stays near 1."""
    rng = np.random.default_rng(5)
    nees, radius = [], []
    for trial in range(200):
        x = np.array([rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-3, 3)])
        src = MeasurementSource(trial, 'aniso', 0.05, 0.05, 0.15, 0.03)
        ekf = PoseEKF(0.2, np.zeros((4, 4)), lifted=True, sigma_r=0.01)
        y = src.sample(x)
        ekf.reset(y, src.cov(y[2]))
        for _ in range(5):
            ekf.predict(np.zeros(2), 0.1)
            ekf.update(src.sample(x), src.cov(ekf.heading()))
        e = lift(x) - ekf.xhat
        nees.append(e @ np.linalg.solve(ekf.P, e))
        radius.append(math.hypot(ekf.xhat[2], ekf.xhat[3]))
    assert 2.5 < np.mean(nees) < 4.5, np.mean(nees)
    assert max(abs(r - 1.0) for r in radius) < 0.01, max(radius)


def test_closed_loop_two_discs():
    """Two discs on the lifted state, car settings of the yaml, obstacles beside the path: safe for
    both true discs and the car keeps going."""
    if not os.path.isfile(TRACK):
        print('  (skip: mlcs_mpc waypoints not found)')
        return
    try:
        cfg = load_config(YAML, **TWO_DISCS)
    except ImportError:
        print('  (skip: PyYAML not installed)')
        return
    from trcbf_ros.core.sim import simulate, summarize
    rows = simulate(cfg, load_path(TRACK), 0, 20.0, process_noise=False)
    s = summarize(rows, 2 * len(cfg.obs_s))
    g = np.array([[r['gt_x'], r['gt_y']] for r in rows])
    assert not s['unsafe'], s
    assert float(np.sum(np.hypot(*np.diff(g, axis=0).T))) > 10.0
    assert np.mean([r['in_set'] for r in rows]) > 0.9



# ── 시나리오 (12-02) ──────────────────────────────────────────────────
CONFIG_DIR = os.path.join(PKG, 'config')
WP_DIR = os.path.join(PKG, '..', 'mlcs_mpc', 'waypoints')


def test_scenario_files_load():
    """Every config/scenario_*.yaml goes through launch_params: legacy files on as parameter files, the others as
    Config overrides that validate."""
    import glob
    import tempfile

    from trcbf_ros.core.scenario import launch_params
    files = sorted(glob.glob(os.path.join(CONFIG_DIR, 'scenario_*.yaml')))
    assert files
    with tempfile.TemporaryDirectory() as tmp:
        for f in files:
            pf, over, wp = launch_params(f, tmp, [WP_DIR])
            if over:
                assert not pf and os.path.isfile(wp), f
                cfg = load_config(YAML, **over)
                cfg.validate()
                assert len(cfg.obs_s) == len(cfg.obs_d) == len(cfg.obs_r) > 0
            else:
                assert pf == [f]


def test_scenario_side040_is_side1():
    """The new-format side040 gives the car exactly the obstacles of the legacy side1 overlay on o_track."""
    import tempfile

    import yaml

    from trcbf_ros.core.scenario import launch_params
    with tempfile.TemporaryDirectory() as tmp:
        _, over, wp = launch_params(os.path.join(CONFIG_DIR, 'scenario_side040.yaml'), tmp, [WP_DIR])
    legacy = yaml.safe_load(open(os.path.join(CONFIG_DIR, 'scenario_side1.yaml')))['/**']['ros__parameters']
    assert os.path.basename(wp) == 'o_track.csv'
    for k in ('obs_s', 'obs_d', 'obs_r', 'obs_lateral'):
        assert over[k] == legacy[k], k
    path = load_path(wp)
    a = load_config(YAML, **over).obstacles(path)
    b = load_config(YAML, **{k: legacy[k] for k in ('obs_s', 'obs_d', 'obs_r', 'obs_lateral')}).obstacles(path)
    assert a == b


def test_scenario_generated_paths():
    """oval / rect paths: closed, points ~SPACING apart, the lap length of the shape, turning radius >= R_MIN,
    direction (signed area) as asked."""
    from trcbf_ros.core.scenario import R_MIN, SPACING, build_path
    specs = [({'kind': 'oval', 'straight': 2.0, 'radius': 0.9}, 2 * 2.0 + 2 * math.pi * 0.9),
             ({'kind': 'rect', 'width': 3.0, 'height': 4.4, 'corner_radius': 1.0},
              2 * (3.0 - 2.0) + 2 * (4.4 - 2.0) + 2 * math.pi * 1.0)]
    for spec, length in specs:
        for direction, sign in (('ccw', 1.0), ('cw', -1.0)):
            xy, src = build_path(dict(spec, direction=direction, center=[0.3, -0.2], heading=0.4))
            assert src == ''
            seg = np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T)
            assert abs(seg.sum() - length) < 0.01 * length, (spec, seg.sum(), length)
            assert seg.max() < 1.6 * SPACING and seg.min() > 0.4 * SPACING, (spec, seg.min(), seg.max())
            area = 0.5 * np.sum(xy[:, 0] * np.roll(xy[:, 1], -1) - np.roll(xy[:, 0], -1) * xy[:, 1])
            assert np.sign(area) == sign
            # radius of the circle through three consecutive points (straight parts give infinity)
            p0, p1, p2 = xy, np.roll(xy, -1, axis=0), np.roll(xy, -2, axis=0)
            a, b, c = (np.hypot(*(p1 - p0).T), np.hypot(*(p2 - p1).T), np.hypot(*(p2 - p0).T))
            cross = np.abs((p1 - p0)[:, 0] * (p2 - p0)[:, 1] - (p1 - p0)[:, 1] * (p2 - p0)[:, 0])
            radius = np.where(cross > 1e-12, a * b * c / np.maximum(2 * cross, 1e-300), np.inf)
            assert radius.min() > 0.95 * R_MIN, (spec, radius.min())
    for bad in ({'kind': 'oval', 'straight': 1.0, 'radius': 0.5},
                {'kind': 'rect', 'width': 3.0, 'height': 3.0, 'corner_radius': 0.5},
                {'kind': 'spiral'}):
        try:
            build_path(bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_rect_obstacle_cover():
    """The discs of a rect obstacle cover the rectangle (sampled), also turned and with width > length."""
    from trcbf_ros.core.scenario import rect_discs
    rng = np.random.default_rng(53)
    for (L, W, ang, n) in ((0.4, 0.2, 0.0, None), (0.6, 0.15, 0.7, None), (0.2, 0.5, -0.3, None), (0.4, 0.4, 0.2, 3)):
        c = np.array([0.4, -0.2])
        discs = rect_discs(c, ang, L, W, n)
        u, v = np.array([math.cos(ang), math.sin(ang)]), np.array([-math.sin(ang), math.cos(ang)])
        pts = c + rng.uniform(-L / 2, L / 2, (3000, 1)) * u + rng.uniform(-W / 2, W / 2, (3000, 1)) * v
        inside = np.zeros(len(pts), bool)
        for x, y, r in discs:
            inside |= np.hypot(pts[:, 0] - x, pts[:, 1] - y) <= r + 1e-12
        assert inside.all(), (L, W, ang)


def test_scenario_start_and_unsupported():
    """start s re-indexes the path (obstacle s from the start point); moving and ellipse obstacles and bad names
    raise."""
    from trcbf_ros.core.scenario import build
    base = {'name': 'demo', 'path': {'kind': 'oval', 'straight': 2.0, 'radius': 1.0},
            'obstacles': [{'shape': 'circle', 'size': {'r': 0.1}, 'at': {'s': 1.0, 'd': 0.3}}]}
    a = build(base)
    b = build(dict(base, start={'s': 2.0}))
    assert np.hypot(*(b.path_xy[0] - a.path_xy[40])) < 1e-9      # 2.0 m = 40 points of 0.05 m
    assert np.allclose(b.discs[0][:2], ClosedPathOf(b.path_xy).to_xy(1.0, 0.3))
    for ob, exc in (({'shape': 'circle', 'size': {'r': 0.1}, 'at': {'s': 1.0}, 'motion': {'kind': 'constant'}},
                     NotImplementedError),
                    ({'shape': 'ellipse', 'size': {'a': 0.2, 'b': 0.1}, 'at': {'s': 1.0}}, NotImplementedError),
                    ({'shape': 'triangle', 'size': {}, 'at': {'s': 1.0}}, ValueError)):
        try:
            build(dict(base, obstacles=[ob]))
        except exc:
            continue
        raise AssertionError(ob)
    try:
        build(dict(base, name='Side 1'))
    except ValueError:
        pass
    else:
        raise AssertionError('bad name accepted')


def ClosedPathOf(xy):  # noqa: N802
    from trcbf_ros.core.frenet import ClosedPath
    return ClosedPath(xy)


# ── 게이트 출발 (core/gate.py) ──────────────────────────────────────
def _square_loop(step=0.05, side=4.0):
    """Counter-clockwise square, corners (0,0) (side,0) (side,side) (0,side), file order = driving direction."""
    k = int(round(side / step))
    pts = [(i * step, 0.0) for i in range(k)] + [(side, i * step) for i in range(k)] \
        + [(side - i * step, side) for i in range(k)] + [(0.0, side - i * step) for i in range(k)]
    return np.array(pts)


def test_gate_crossing_geometry():
    from trcbf_ros.core.gate import Gate
    xy = _square_loop()
    g = Gate(xy, 40, half_width=0.6)                     # (2, 0), tangent +x, left = +y
    assert np.allclose(g.p, (2.0, 0.0)) and np.allclose(g.t, (1.0, 0.0)) and np.allclose(g.n, (0.0, 1.0))
    assert abs(g.heading) < 1e-12
    # forward crossing: lateral offset interpolated at the crossing point
    lat = g.crossing((1.98, 0.10), (2.02, 0.30))
    assert lat is not None and abs(lat - 0.20) < 1e-12
    assert abs(g.crossing((1.99, -0.2), (2.0, -0.2)) + 0.2) < 1e-12   # landing exactly on the line counts
    # backward, no sign change, already past
    assert g.crossing((2.02, 0.0), (1.98, 0.0)) is None
    assert g.crossing((1.90, 0.0), (1.95, 0.0)) is None
    assert g.crossing((2.00, 0.0), (2.05, 0.0)) is None
    # lateral limit (both sides) and the opposite side of the loop (y = 4, driven in -x)
    assert g.crossing((1.98, 0.61), (2.02, 0.61)) is None
    assert g.crossing((1.98, -0.61), (2.02, -0.61)) is None
    assert g.crossing((1.98, 0.59), (2.02, 0.59)) is not None
    assert g.crossing((1.98, 4.0), (2.02, 4.0)) is None
    assert g.crossing((2.02, 4.0), (1.98, 4.0)) is None
    # a jump (mocap glitch) is not a crossing; missing / nan samples neither
    assert g.crossing((1.0, 0.0), (2.5, 0.0)) is None
    assert g.crossing(None, (2.01, 0.0)) is None
    assert g.crossing((float('nan'), 0.0), (2.01, 0.0)) is None
    # gate on the left side of the square (driven in -y): forward = -y, left normal = +x
    g2 = Gate(xy, 3 * 80 + 40, half_width=0.6)
    assert np.allclose(g2.p, (0.0, 2.0)) and np.allclose(g2.t, (0.0, -1.0))
    assert abs(g2.crossing((0.1, 2.02), (0.1, 1.98)) - 0.1) < 1e-12      # facing -y, +x is to the left
    assert g2.crossing((0.1, 1.98), (0.1, 2.02)) is None
    for bad in (dict(idx=-1), dict(idx=len(xy)), dict(idx=5, half_width=0.0)):
        try:
            Gate(xy, bad['idx'], bad.get('half_width', 0.6))
        except ValueError:
            continue
        raise AssertionError(bad)


def test_gate_speed_condition():
    from trcbf_ros.core.gate import fast_enough
    assert fast_enough(1.35, 1.5, 0.9) and fast_enough(1.6, 1.5, 0.9)
    assert not fast_enough(1.34, 1.5, 0.9) and not fast_enough(float('nan'), 1.5, 0.9)
    assert not fast_enough(-1.5, 1.5, 0.9)               # 후진으로 지나면 안 된다


def test_nominal_command_rate_limited():
    """Approach command: pure pursuit at the true pose, v_ref, steering within the servo rate window."""
    xy = _square_loop()
    cfg = Config(waypoint_file='', v_ref=1.2, obs_s=[], obs_d=[], obs_r=[])
    ctrl = TrcbfController(cfg, xy)
    lo, hi = cfg.steer_window(0.0)
    v, delta = ctrl.nominal_command((1.0, 0.3, 0.0))     # 왼쪽 0.3 m → 오른쪽으로 꺾고 싶다
    assert v == 1.2 and lo - 1e-12 <= delta <= hi + 1e-12 and delta < 0.0
    assert ctrl.delta_prev == delta
    ctrl.reset(0.0, (1.0, 0.3, 0.0), 0, delta_prev=delta)  # 게이트 출발: 조향을 이어받는다
    assert ctrl.delta_prev == delta


# ── 같은 solver (12-31): 모든 방법이 Clarabel 을 바로 부른다 ─────────────
CAR = dict(d=0.175, L=0.33, k_alpha=5.0, eta=ETA3, v_min=0.0, v_max=1.5, delta_max=0.3776, w_omega=0.1,
           reverse=True, v_rev=0.5, v_dead=0.105, gamma=0.95)


def _car_filter(obs, meth, **kw):
    c = dict(CAR, **kw)
    return SafetyFilter(obs, meth, c['d'], c['L'], c['k_alpha'], c['eta'], c['v_min'], c['v_max'], c['delta_max'],
                        w_omega=c['w_omega'], reverse=c['reverse'], v_rev=c['v_rev'], v_dead=c['v_dead'],
                        gamma=c['gamma'], solver=c.get('solver', 'clarabel'), compiled=c.get('compiled', False))


def _car_state(rng, rho):
    r, th = rho + rng.uniform(-0.05, 0.8), rng.uniform(-math.pi, math.pi)
    x = np.array([r * math.cos(th), r * math.sin(th), rng.uniform(-math.pi, math.pi)])
    lo, hi = sorted(rng.uniform(-0.38, 0.38, 2))
    return x, rand_spd(rng, 0.03), np.array([rng.uniform(0.3, 1.5), rng.uniform(-3, 3)]), lo, hi


def test_clarabel_matches_exact_projection():
    """trcbf, bcbf, ball, nominal at the car settings: Clarabel and the exact projection of core/qp.py (the car until
    12-22) return the same feasibility, cone and input."""
    rng = np.random.default_rng(31)
    ob = Obstacle(0.0, 0.0, 1.1)
    Q, Q_v = 1e-4 * np.diag([2.0, 2.0, 5.0]), 1e-3 * np.diag([8.0, 8.0, 20.0])
    for meth in ('trcbf', 'bcbf', 'ball', 'nominal'):
        fc, fe = _car_filter([ob], meth), _car_filter([ob], meth, solver='exact')
        n, n_active, worst = 0, 0, 0.0
        for _ in range(1500):
            x, P, u_des, lo, hi = _car_state(rng, 1.1)
            a, b = (f.solve(u_des, x, P, Q=Q, Q_v=Q_v, lo=lo, hi=hi) for f in (fc, fe))
            assert a.feasible == b.feasible, (meth, x, P)
            if not a.feasible:
                continue
            assert a.cone == b.cone or abs(_cost(a.u, u_des) - _cost(b.u, u_des)) < 1e-7, (meth, a, b)
            if a.cone == b.cone:
                worst = max(worst, float(np.abs(a.u - b.u).max()))
                n, n_active = n + 1, n_active + (b.n_active > 0)
        # a cost gap of 1e-9 allows an input difference of sqrt(1e-9 / w_omega) = 1e-4
        assert worst < 1e-4 and n > 500 and n_active > 50, (meth, worst, n, n_active)
        print(f'  {meth}: {n} states, largest input difference {worst:.1e}')


def _cost(u, u_des):
    return float((u[0] - u_des[0]) ** 2 + CAR['w_omega'] * (u[1] - u_des[1]) ** 2)


def test_clarabel_matches_cvxpy():
    """mrcbf, cccbf_eta: the direct call and cvxpy (the car until 12-22) return the same input on each cone."""
    import importlib.util
    if importlib.util.find_spec('cvxpy') is None:
        print('  (skipped: cvxpy not installed, it is not needed on the car)')
        return
    import cvxpy as cp
    rng = np.random.default_rng(37)
    ob = Obstacle(0.0, 0.0, 1.1)
    for meth in ('mrcbf', 'cccbf_eta'):
        f = _car_filter([ob], meth)
        n, worst = 0, 0.0
        for _ in range(60):
            x, P, u_des, lo, hi = _car_state(rng, 1.1)
            rows = f.soc_rows(x, P)
            for fwd in f.cones:
                A, b = f.input_rows(lo, hi, fwd)
                u, ok = f._conic.solve(u_des, A, b, rows)
                v = cp.Variable(2)
                (C, d, e, g), = rows
                prob = cp.Problem(cp.Minimize(cp.square(v[0] - u_des[0]) + CAR['w_omega'] * cp.square(v[1] - u_des[1])),
                                  [np.array(A) @ v >= np.array(b), cp.SOC(e @ v + g, C @ v + d)])
                prob.solve(solver=cp.CLARABEL)
                assert ok == (prob.status in ('optimal', 'optimal_inaccurate')), (meth, ok, prob.status)
                if ok:
                    n, worst = n + 1, max(worst, float(np.abs(u - v.value).max()))
        assert n > 30 and worst < 1e-3, (meth, n, worst)      # cvxpy runs Clarabel at its default 1e-8
        print(f'  {meth}: {n} programs, largest input difference {worst:.1e}')


def test_program_reports_infeasible():
    """Contradicting rows and non-finite data are infeasible, not an exception."""
    f = _car_filter([Obstacle(0.0, 0.0, 1.1)], 'trcbf')
    A, b = f.input_rows(-0.2, 0.2, True)
    A, b = np.vstack([A, [[-1.0, 0.0]]]), np.append(b, 0.5)                # v >= 0.105 and v <= -0.5
    assert not f._conic.solve(np.array([1.0, 0.0]), A, b)[1]
    b[-1] = math.nan
    assert not f._conic.solve(np.array([1.0, 0.0]), A, b)[1]


def test_compiled_rows_match_python():
    """compiled = True: the same rows, inputs and logged values as the interpreted path, all four methods, with one and
    three obstacles, with and without the margin terms (trcbf)."""
    from trcbf_ros.core import compiled
    if not compiled.available():
        print('  (skipped: numba not installed; set compiled: false in trcbf.yaml or install it)')
        return
    rng = np.random.default_rng(43)
    Q, Q_v = 1e-4 * np.diag([2.0, 2.0, 5.0]), 1e-3 * np.diag([8.0, 8.0, 20.0])
    for obs in ([Obstacle(0.0, 0.0, 1.1)], [Obstacle(0.0, 0.0, 1.1), Obstacle(2.2, 0.4, 0.5), Obstacle(-1.0, 1.9, 0.6)]):
        K = len(obs)
        for meth in ('trcbf', 'mrcbf', 'cccbf', 'cccbf_eta', 'bcbf'):
            fp, fc = _car_filter(obs, meth), _car_filter(obs, meth, compiled=True)
            assert 'numba' in fc.solver_name() and 'python' in fp.solver_name()
            n = 0
            for i in range(400):
                x, P, u_des, lo, hi = _car_state(rng, 1.1)
                kw = dict(Q=Q, Q_v=Q_v if i % 3 else None, lo=lo, hi=hi)
                if meth == 'trcbf' and i % 2:
                    kw.update(c=rng.uniform(1, 2), c_dot=rng.uniform(0, 10), psi=rng.uniform(0, 0.1, K),
                              psi_dot=rng.uniform(-0.5, 0.5, K))
                if meth in SOCP_METHODS:
                    for r1, r2 in zip(fp.soc_rows(x, P), fc._compiled_soc(x, P), strict=True):
                        assert all(np.allclose(p, q, rtol=1e-10, atol=1e-12) for p, q in zip(r1, r2, strict=True)), meth
                a, b = fp.solve(u_des, x, P, **kw), fc.solve(u_des, x, P, **kw)
                assert a.feasible == b.feasible and a.cone == b.cone, (meth, x, P)
                n += a.feasible
                # rows equal to roundoff; the interior-point path amplifies it, up to the solver tolerance
                assert np.abs(a.u - b.u).max() < 1e-4, (meth, a.u, b.u)
                for p, q in zip(a.obstacles, b.obstacles, strict=True):
                    assert p.case == q.case, (meth, p, q)
                    for name in ('B', 'lam', 's_v'):
                        assert np.allclose(getattr(p, name), getattr(q, name), rtol=1e-8, atol=1e-12, equal_nan=True), name
                if meth in ('trcbf', 'bcbf'):
                    ka = dict(xhat=x, P=P, c=kw.get('c', 1.0), c_dot=kw.get('c_dot', 0.0), Q=Q, Q_v=kw['Q_v'],
                              psi=kw.get('psi'), psi_dot=kw.get('psi_dot'))
                    A2, b2, _ = fc._compiled_affine(**ka)
                    A1, b1, _ = fp.trcbf_rows(**ka) if meth == 'trcbf' else fp.bcbf_rows(x, P, Q, kw['Q_v'])
                    assert np.allclose(A1, A2, rtol=1e-9, atol=1e-10) and np.allclose(b1, b2, rtol=1e-9, atol=1e-10), meth
            assert n > 100, (meth, n)


# ── BCBF (12-31) ──────────────────────────────────────────────────────
def test_bcbf_row_is_db_dt():
    """(a -/+ s_v e_v)^T u - b - k b_j = d/dt b_j along the EKF prediction, b_j = h_j(xhat) - z sqrt(g^T P g)."""
    rng = np.random.default_rng(41)
    ob = Obstacle(0.2, -0.1, 0.47)
    Q, Q_v = np.diag([2e-4, 2e-4, 5e-4]), np.diag([4e-3, 4e-3, 1e-2])
    f = SafetyFilter([ob], 'bcbf', 0.2, 0.33, 3.0, ETA3, 0.0, 1.5, 0.38)

    def value(x, P):
        dp = x[:2] - (ob.cx, ob.cy)
        g = np.array([2 * dp[0], 2 * dp[1], 0.0])
        return float(dp @ dp - ob.rho ** 2 - math.sqrt(ETA3) * math.sqrt(g @ P @ g))

    for _ in range(200):
        x = np.array([rng.uniform(0.8, 2), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)])
        P = rand_spd(rng)
        u = np.array([rng.uniform(-0.5, 1.5), rng.uniform(-1, 1)])
        sgn = 1.0 if u[0] >= 0 else -1.0
        A, b, infos = f.bcbf_rows(x, P, Q, Q_v)
        assert abs(infos[0].B - value(x, P)) < 1e-12
        assert infos[0].B <= robust_value(x, P, ob) + 1e-12               # h convex: never above TRCBF's B
        pred = (A[0][0] - sgn * infos[0].s_v) * u[0] + A[0][1] * u[1] - b[0] - 3.0 * infos[0].B
        h, Qu = 1e-6, Q + abs(u[0]) * Q_v
        fd = (value(x + h * x_dot(x, u, 0.2), P + h * p_dot(x, P, u, Qu, 0.2))
              - value(x - h * x_dot(x, u, 0.2), P - h * p_dot(x, P, u, Qu, 0.2))) / (2 * h)
        assert abs(fd - pred) <= 1e-6 * (1 + abs(fd)), (fd, pred)


if __name__ == '__main__':
    pats = sys.argv[1:]
    tests = [(n, f) for n, f in sorted(globals().items())
             if n.startswith('test_') and callable(f) and (not pats or any(p in n for p in pats))]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f'✓ {name}')
        except Exception as exc:  # noqa: BLE001
            failed += 1
            print(f'✗ {name}: {type(exc).__name__}: {exc}')
    print(f'{len(tests) - failed}/{len(tests)} 통과')
    sys.exit(1 if failed else 0)
