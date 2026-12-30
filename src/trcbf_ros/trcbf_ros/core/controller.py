"""One control step without ROS: measurement -> EKF -> pure pursuit -> safety filter (slides p.24).

The ROS node (trcbf_node.py) and the kinematic simulator (sim.py) call the same TrcbfController,
so what is tested offline is what runs on the car. Per tick at time t:

    1. EKF prediction over [t_prev, t] with the input applied at t_prev (zero-order hold)
    2. every N = control_rate / meas_rate ticks: y_k from the mocap pose (+ seeded noise), EKF
       update. Counting ticks (not wall time) keeps the period fixed under timer jitter.
    3. margin (c, c_dot) at phase k/N of the measurement period (trcbf with margin only), so that
       c reaches c_max exactly at the next update (Corollary 2), and the reset reference psi_j
       (margin_ref): a new period starts at every update with psi_j = B_j(xhat, c P) (core/margin.py)
    4. u_des = pure pursuit at xhat, its steering saturated to this tick's steering window
       (speed kept), so that the QP changes u only because of the obstacle rows
    5. u = safety filter (one row per obstacle + input set)
    6. (v, omega) -> actual steering delta = atan(omega L / v), also for v < 0 (reverse cone);
       infeasible -> stop (v = 0)
    7. log row: ground truth, measurement, xhat, P, c, u_des, u, B_j, true h_j, NEES

Units: actual steering angles [rad]. The node maps delta to the servo command with the mlcs_mpc
steering map. The steering window of a tick is the servo command limit and rate limit around the
last command, converted to actual angles with the same map.
"""

import math
from dataclasses import dataclass, field, fields, replace

import numpy as np

from trcbf_ros.core.ekf import MeasurementSource, PoseEKF
from trcbf_ros.core.filter import ALPHA_FORMS, METHODS, Obstacle, SafetyFilter
from trcbf_ros.core.frenet import ClosedPath
from trcbf_ros.core.margin import MARGIN_BOUNDS, MARGIN_REFS, ResetReference, UpdateMargin
from trcbf_ros.core.model import (
    N_LIFT,
    N_STATE,
    lift,
    omega_to_steer,
    p_dot_any,
    rear_to_point,
    steer_to_omega,
    unlift,
    unlift_jacobian,
    wrap,
)
from trcbf_ros.core.pursuit import PurePursuit

# Below this speed [m/s] the steering angle atan(omega L / v) is not recomputed.
V_STEER_MIN = 1e-3


@dataclass
class Config:
    """All parameters of the control step. The node declares one ROS parameter per field.

    The defaults reproduce the behaviour before 2026-11-30 (weight 1, forward only, gamma 0.95,
    v_ref 1 m/s) because the simulation scripts of the TRCBF repository rely on them; the car runs
    the values of config/trcbf.yaml (load_config).
    """

    # timing [Hz]
    control_rate: float = 50.0
    meas_rate: float = 10.0
    # vehicle [m]
    wheelbase: float = 0.33
    d: float = 0.2                     # control point ahead of the rear axle
    r_car: float = 0.35                # radius of the disc around the control point covering the car
    # cover of the car by discs along the body axis: disc k is centred at P + disc_ell[k] (cos, sin) with
    # radius disc_r[k]; r <= 0 means r_car, so the default [0.0], [0.0] is the single disc (0, r_car)
    # (non-empty defaults keep the ROS parameter type a double array). A disc off P needs the lifted state.
    disc_ell: list = field(default_factory=lambda: [0.0])
    disc_r: list = field(default_factory=lambda: [0.0])
    # state (p_x, p_y, cos theta, sin theta) instead of (p_x, p_y, theta) (model.py, ekf.py, filter.py):
    # every disc barrier is then quadratic in the state; needs eta_dof 4
    lifted: bool = False
    sigma_r: float = 0.01              # lifted EKF: radial noise of the (cos, sin) measurement [-]
    # steering (servo command units; mapped to actual angles with the steering map)
    max_steer: float = 0.40
    max_steer_rate: float = 3.2        # [1/s]
    steer_rate_in_qp: bool = True      # rate limit as QP rows (else no rate limit)
    steer_map_cmd: list = field(default_factory=lambda: [0.0, 0.2, 0.3, 0.4])
    steer_map_act: list = field(default_factory=lambda: [0.0, 0.2021, 0.2972, 0.3776])
    # input set [m/s]
    v_min: float = 0.0                 # 0 lets the filter stop the car (QP otherwise infeasible near obstacles)
    v_max: float = 1.5
    reverse: bool = False              # also solve on the reverse cone -v_rev <= v <= 0 (filter.py)
    v_rev_max: float = 0.5             # reverse speed limit; the filter uses v_rev = min(v_rev_max, v_ref)
    v_dead: float = 0.0                # speed deadband [m/s]: the VESC does not drive |v| < v_dead
                                       # (s_pid_min_erpm / speed_to_erpm_gain); U = {0} U {|v| >= v_dead}
    # virtual obstacles in Frenet coordinates of the waypoint path [m] (core/frenet.py): s = arc
    # length from the first waypoint, d = lateral offset, + to the left of the driving direction.
    # Defaults: beside 1108_5_track_mocap.csv at 30/58/85 % of the lap, the path passing 3 cm
    # outside the inflated disc r_j + r_car (|d| = 0.5). obs_lateral >= 0 sets every |d| to that
    # value and keeps each obstacle's side (scenario knob: 0 = on the path ... 0.5 = beside it).
    obs_s: list = field(default_factory=lambda: [2.823, 5.550, 8.078])
    obs_d: list = field(default_factory=lambda: [0.5, -0.5, 0.5])
    obs_r: list = field(default_factory=lambda: [0.12, 0.12, 0.12])
    obs_lateral: float = -1.0
    # filter
    method: str = 'trcbf'              # none | nominal | trcbf | ball | mrcbf | cccbf | cccbf_eta | bcbf (all but none: Clarabel)
    compiled: bool = False             # obstacle rows compiled with numba (core/compiled.py)
    w_omega: float = 1.0               # steering cost weight: (v - v_des)^2 + w_omega (omega - omega_des)^2
    margin: bool = False               # trcbf: margin c(t) of Corollary 2 (False: c = 1); see README
    margin_bound: str = 'v7'           # eta'_k of Lemma 2: v7 = min{(sqrt(rho eta) + sqrt(kappa eta_bar))^2,
                                       # eta + eta_bar} (c_max 2.0), v6 = (sqrt(eta) + sqrt(kappa eta_bar))^2 (4.0)
    margin_ref: str = 'exp'            # reset reference psi with the margin: none | linear | compensated | exp (margin.py)
    gamma: float = 0.95
    epsilon: float = 0.05
    kappa: float = 1.0                 # bound on kappa_k (Remark 2)
    rho: float = 1.0                   # bound on rho_k (Lemma 2, v7; rho_k <= 1 always)
    k_alpha: float = 10.0              # alpha(B) = k_alpha B [1/s] (linear), its slope at B = 0 otherwise
    alpha_form: str = 'linear'         # linear | sat | sqrt (core/filter.py): the shape of alpha(B)
    alpha_a: float = 0.0               # sat: limit of alpha far away [m^2/s]; sqrt: alpha ~ alpha_a sqrt(B) [m/s]
    # measurements (degraded mocap) and EKF
    noise: str = 'iso'                 # iso | aniso
    sigma_p: float = 0.05              # [m]
    sigma_theta: float = 0.0524        # [rad] (3 deg)
    sigma_par: float = 0.15            # aniso, along the body x axis [m]
    sigma_perp: float = 0.03           # aniso, across [m]
    seed: int = 0                      # trial k uses seed + k
    q_pos: float = 0.002               # EKF process noise intensity [m^2/s]
    q_theta: float = 0.005             # [rad^2/s]
    # speed part of the process noise: Q(v) = diag(q_pos, q_pos, q_theta) + |v| diag(q_pos_v, q_pos_v,
    # q_theta_v), i.e. model error per metre driven (filter.py: still one linear row per cone)
    q_pos_v: float = 0.0               # [m^2/s per m/s = m]
    q_theta_v: float = 0.0             # [rad^2/m]
    # eta = chi2_{eta_dof, gamma}: 3 = the whole pose; 2 = the position, enough because every
    # barrier depends on p only (the minimum over the 3-D ellipsoid is the minimum over its
    # position projection, whose chi2 has 2 degrees of freedom); 4 = the whole lifted state
    eta_dof: int = 3
    # nominal controller
    waypoint_file: str = ''
    lookahead: float = 0.6             # [m]
    v_ref: float = 1.0                 # [m/s]

    def validate(self):
        """Raise ValueError on settings that would otherwise fail later (e.g. at run start)."""
        if self.method not in METHODS:
            raise ValueError(f'method must be one of {METHODS}, got {self.method!r}')
        if self.noise not in ('iso', 'aniso'):
            raise ValueError(f"noise must be 'iso' or 'aniso', got {self.noise!r}")
        if not 0.0 <= self.v_min < self.v_max:
            raise ValueError(f'need 0 <= v_min < v_max, got {self.v_min}, {self.v_max}')
        if not 0.0 < self.gamma < 1.0:
            raise ValueError(f'gamma must be in (0, 1), got {self.gamma}')
        if self.lifted:
            if self.eta_dof != N_LIFT:
                raise ValueError(f'the lifted state needs eta_dof {N_LIFT} (the whole state), got {self.eta_dof}')
            if self.method not in ('none', 'nominal', 'trcbf', 'cccbf', 'cccbf_eta'):
                raise ValueError(f'method {self.method!r} is written for the pose state')
            if self.margin and self.method == 'trcbf':
                raise ValueError('margin (Corollary 2) is not derived for the lifted state')
            if not (math.isfinite(self.sigma_r) and self.sigma_r > 0.0):
                raise ValueError(f'sigma_r must be > 0, got {self.sigma_r}')
        elif self.eta_dof not in (2, 3):
            raise ValueError(f'eta_dof must be 2 or 3, got {self.eta_dof}')
        if self.eta_dof != N_STATE and self.margin and self.method == 'trcbf':
            raise ValueError('margin (Corollary 2) is derived for eta_dof = 3')
        if self.eta_dof != N_STATE and self.method == 'mrcbf':
            raise ValueError('mrcbf bounds the error by the largest eigenvalue of the whole P: eta_dof = 3')
        for name in ('q_pos', 'q_theta', 'q_pos_v', 'q_theta_v'):
            v = getattr(self, name)
            if not (math.isfinite(v) and v >= 0.0):
                raise ValueError(f'{name} must be >= 0, got {v}')
        if not (math.isfinite(self.v_ref) and self.v_ref >= 0.0):
            raise ValueError(f'v_ref must be >= 0, got {self.v_ref}')
        if not (math.isfinite(self.w_omega) and self.w_omega > 0.0):
            raise ValueError(f'w_omega must be > 0, got {self.w_omega}')
        if not (math.isfinite(self.v_rev_max) and self.v_rev_max >= 0.0):
            raise ValueError(f'v_rev_max must be >= 0, got {self.v_rev_max}')
        if not (math.isfinite(self.v_dead) and 0.0 <= self.v_dead < self.v_max):
            raise ValueError(f'need 0 <= v_dead < v_max, got {self.v_dead}')
        if self.margin_bound not in MARGIN_BOUNDS:
            raise ValueError(f'margin_bound must be one of {MARGIN_BOUNDS}, got {self.margin_bound!r}')
        if self.margin_ref not in MARGIN_REFS:
            raise ValueError(f'margin_ref must be one of {MARGIN_REFS}, got {self.margin_ref!r}')
        if self.margin and self.method == 'trcbf' and self.margin_ref != 'none' and self.alpha_form != 'linear':
            # psi decays at the rate k_alpha (core/margin.py), which would bypass the cap of a nonlinear alpha
            raise ValueError(f'margin_ref {self.margin_ref!r} is written for the linear alpha, got {self.alpha_form!r}')
        for name in ('kappa', 'rho'):
            v = getattr(self, name)
            if not (math.isfinite(v) and 0.0 < v <= 1.0):
                raise ValueError(f'{name} must be in (0, 1], got {v}')
        if self.alpha_form not in ALPHA_FORMS:
            raise ValueError(f'alpha_form must be one of {ALPHA_FORMS}, got {self.alpha_form!r}')
        if self.alpha_form != 'linear' and not (math.isfinite(self.alpha_a) and self.alpha_a > 0.0):
            raise ValueError(f'alpha_form {self.alpha_form!r} needs alpha_a > 0, got {self.alpha_a}')
        if self.alpha_form != 'linear' and self.method in ('mrcbf', 'cccbf', 'cccbf_eta'):
            raise ValueError(f'{self.method} is implemented for the linear alpha only')
        self.ticks_per_meas()
        self.obstacle_sd()
        self.discs()

    def v_rev(self):
        """Reverse speed limit of the filter [m/s] (0 without reverse)."""
        return min(float(self.v_rev_max), float(self.v_ref)) if self.reverse else 0.0

    def obstacle_sd(self):
        """[(s, d, r)] of the obstacles, with obs_lateral applied."""
        if not (len(self.obs_s) == len(self.obs_d) == len(self.obs_r)):
            raise ValueError('obs_s, obs_d, obs_r must have the same length')
        lat = float(self.obs_lateral)
        if not math.isfinite(lat):
            raise ValueError(f'obs_lateral must be finite, got {lat}')
        ds = [math.copysign(lat, d) for d in self.obs_d] if lat >= 0.0 else self.obs_d
        return [(float(s), float(d), float(r))
                for s, d, r in zip(self.obs_s, ds, self.obs_r, strict=True)]

    def discs(self):
        """[(ell, r)] of the car's discs (default: the single disc (0, r_car)); r <= 0 is r_car."""
        if len(self.disc_ell) != len(self.disc_r) or not self.disc_ell:
            raise ValueError('disc_ell and disc_r must be non-empty and of the same length')
        out = [(float(e), float(r) if float(r) > 0.0 else float(self.r_car))
               for e, r in zip(self.disc_ell, self.disc_r, strict=True)]
        for e, r in out:
            if not (math.isfinite(e) and math.isfinite(r) and r > 0.0):
                raise ValueError(f'bad disc (ell {e}, r {r})')
            if e != 0.0 and not self.lifted:
                raise ValueError('a disc off the control point needs lifted: true')
        return out

    def obstacles(self, path_xy):
        """Barrier rows in the mocap frame: every obstacle (centre on the path frame) against every
        disc of the car, rho = r + r_disc (one row per obstacle with the single disc r_car)."""
        path = ClosedPath(path_xy)
        return [Obstacle(*map(float, path.to_xy(s, d)), r + rk, ek, rk)
                for s, d, r in self.obstacle_sd() for ek, rk in self.discs()]

    def cmd_to_act(self, cmd):
        """Servo command -> actual steering (steering map, symmetric)."""
        return math.copysign(float(np.interp(abs(cmd), self.steer_map_cmd, self.steer_map_act)), cmd)

    def act_to_cmd(self, act):
        """Actual steering -> servo command (inverse map; mlcs_mpc steer_to_command)."""
        return math.copysign(float(np.interp(abs(act), self.steer_map_act, self.steer_map_cmd)), act)

    def delta_max(self):
        """Actual steering at the servo limit."""
        return self.cmd_to_act(self.max_steer)

    def steer_window(self, delta_prev):
        """Actual-angle interval reachable this tick: servo limit and servo rate limit around the
        command of delta_prev, mapped exactly through the steering map."""
        if not self.steer_rate_in_qp:
            return -self.delta_max(), self.delta_max()
        cmd = self.act_to_cmd(delta_prev)
        step = self.max_steer_rate / self.control_rate
        lo = max(-self.max_steer, cmd - step)
        hi = min(self.max_steer, cmd + step)
        return self.cmd_to_act(lo), self.cmd_to_act(hi)

    def ticks_per_meas(self):
        n = self.control_rate / self.meas_rate
        if abs(n - round(n)) > 1e-6 or round(n) < 1:
            raise ValueError(f'control_rate / meas_rate must be an integer, got {n}')
        return int(round(n))


@dataclass
class Step:
    speed: float           # wheel speed command [m/s]
    delta: float           # actual steering angle [rad]
    feasible: bool
    row: dict              # log row
    infos: list            # per-obstacle ObstacleInfo (for markers)


class TrcbfController:

    def __init__(self, cfg, path_xy):
        cfg.validate()
        self.cfg = cfg
        self.obstacles = cfg.obstacles(path_xy)
        self.delta_max = cfg.delta_max()
        self.n_meas_ticks = cfg.ticks_per_meas()
        self.period = self.n_meas_ticks / cfg.control_rate
        use_margin = cfg.margin and cfg.method == 'trcbf'
        self.margin = UpdateMargin(int(cfg.eta_dof), N_STATE, cfg.gamma, cfg.epsilon, cfg.kappa,
                                   self.period, enabled=use_margin, rho=cfg.rho, bound=cfg.margin_bound)
        self.ref = (ResetReference(cfg.margin_ref, cfg.k_alpha)
                    if use_margin and cfg.margin_ref != 'none' else None)
        self.ref_tau0 = None
        self.eta = self.margin.eta
        n_th = 2 if cfg.lifted else 1  # (cos, sin) take the heading noise isotropically (ekf.py)
        self.Q = np.diag([cfg.q_pos, cfg.q_pos] + [cfg.q_theta] * n_th)
        self.Q_v = np.diag([cfg.q_pos_v, cfg.q_pos_v] + [cfg.q_theta_v] * n_th)
        self.filter = SafetyFilter(self.obstacles, cfg.method, cfg.d, cfg.wheelbase,
                                   cfg.k_alpha, self.eta, cfg.v_min, cfg.v_max, self.delta_max,
                                   w_omega=cfg.w_omega, reverse=cfg.reverse, v_rev=cfg.v_rev(),
                                   v_dead=cfg.v_dead, alpha_form=cfg.alpha_form,
                                   alpha_a=cfg.alpha_a, lifted=cfg.lifted, gamma=cfg.gamma,
                                   compiled=cfg.compiled)
        self.pursuit = PurePursuit(path_xy, cfg.wheelbase, cfg.d, cfg.lookahead, cfg.v_ref,
                                   self.delta_max)
        self.ekf = PoseEKF(cfg.d, self.Q, self.Q_v, lifted=cfg.lifted, sigma_r=cfg.sigma_r)
        self.meas = None
        self.delta_prev = 0.0         # last steering (set by reset, step and nominal_command)

    @property
    def xhat(self):
        return self.ekf.xhat

    @property
    def P(self):
        return self.ekf.P

    def pose_estimate(self):
        """(pose estimate, its 3 x 3 covariance): the state itself, or the lifted state mapped back
        (theta = atan2(s, c), covariance J P J^T)."""
        if not self.cfg.lifted:
            return self.ekf.xhat.copy(), self.ekf.P.copy()
        J = unlift_jacobian(self.ekf.xhat)
        return unlift(self.ekf.xhat), J @ self.ekf.P @ J.T

    def nominal_command(self, gt_rear):
        """Gate approach (no run yet): (speed, delta) of the nominal controller at the true pose,
        steering limited to this tick's window as in step(), no filter, no estimator. Keeps
        delta_prev for the servo rate limit; reset(delta_prev=...) carries it into the run."""
        cfg = self.cfg
        x = rear_to_point(*gt_rear, cfg.d)
        u_nom, _, _ = self.pursuit.command(x)
        lo, hi = cfg.steer_window(self.delta_prev)
        delta = min(max(omega_to_steer(u_nom[0], u_nom[1], cfg.wheelbase), lo), hi)
        self.delta_prev = delta
        return min(max(float(u_nom[0]), cfg.v_min), cfg.v_max), delta

    def reset(self, t, gt_rear, trial, delta_prev=0.0):
        """Start a run: one measurement initializes the EKF (xhat = y_0, P = R).

        delta_prev: steering at the start (0 from standstill; the approach steering at a gate start),
        the centre of the first tick's steering window."""
        cfg = self.cfg
        self.trial = int(trial)
        self.meas = MeasurementSource(cfg.seed + self.trial, cfg.noise, cfg.sigma_p,
                                      cfg.sigma_theta, cfg.sigma_par, cfg.sigma_perp)
        y = self.meas.sample(rear_to_point(*gt_rear, cfg.d))
        self.ekf.reset(y, self.meas.cov(y[2]))
        self.t0 = self.t_prev = float(t)
        self.k_since = 0              # ticks since the last measurement (reset counts as one)
        self.u_prev = np.zeros(2)
        self.delta_prev = float(delta_prev)
        self.n_meas = 1
        self.ref_tau0 = None          # the reference starts its first period at the first step

    def _start_reference(self, xhat, P, c, tau):
        """New period of psi (core/margin.py) at time tau after the last update: b = B_j(xhat, c P) (= B_j(xhat, P)
        right after an update, where c = 1); 'compensated' also needs dhat_j = B_j(xhat, c P) - B_j(xhat, c_max P_end),
        P_end = P + rest P_dot the first-order prediction of P at the next update with the last input."""
        cfg = self.cfg
        rest = self.period - tau
        b = np.array(self.filter.robust_values(xhat, c * P))
        dhat = np.zeros_like(b)
        if self.ref.kind == 'compensated' and rest > 0.0:
            Qu = self.Q + abs(float(self.u_prev[0])) * self.Q_v
            P_end = P + rest * p_dot_any(xhat, P, self.u_prev, Qu, cfg.d, cfg.lifted)
            P_end = 0.5 * (P_end + P_end.T)
            if np.linalg.eigvalsh(P_end)[0] > 0.0:
                B_end = np.array(self.filter.robust_values(xhat, self.margin.c_max * P_end))
                dhat = np.maximum(b - B_end, 0.0)
        self.ref.start(b, dhat, rest)
        self.ref_tau0 = tau

    def step(self, t, gt_rear, bench=False):
        """One control step at time t with the ground-truth rear-axle pose (x, y, yaw).

        bench=True (car on the stand): the speed output is 0 and the observer is told u = 0, while
        the steering still follows the filter so that the servo can be checked.
        """
        cfg = self.cfg
        t = float(t)
        self.ekf.predict(self.u_prev, t - self.t_prev)
        self.t_prev = t
        x_true = rear_to_point(*gt_rear, cfg.d)

        y = np.full(3, math.nan)
        self.k_since += 1
        measured = self.k_since >= self.n_meas_ticks
        if measured:
            y = self.meas.sample(x_true)
            self.ekf.update(y, self.meas.cov(self.ekf.heading()))
            self.k_since = 0
            self.n_meas += 1

        tau = self.k_since / cfg.control_rate
        c, c_dot = self.margin(tau)
        xhat, P = self.ekf.xhat.copy(), self.ekf.P.copy()
        psi = psi_dot = None
        if self.ref is not None:
            if measured or self.ref_tau0 is None:
                self._start_reference(xhat, P, c, tau)
            psi, psi_dot = self.ref(tau - self.ref_tau0)
        pose_hat, P3 = self.pose_estimate()
        u_nom, _, _ = self.pursuit.command(pose_hat)
        lo, hi = cfg.steer_window(self.delta_prev)
        delta_des = omega_to_steer(u_nom[0], u_nom[1], cfg.wheelbase)
        v_des = min(max(float(u_nom[0]), cfg.v_min), cfg.v_max)
        u_des = np.array([v_des, steer_to_omega(v_des, min(max(delta_des, lo), hi), cfg.wheelbase)])
        res = self.filter.solve(u_des, xhat, P, c, c_dot, self.Q, lo, hi, self.Q_v, psi, psi_dot)
        if self.filter.method == 'trcbf' and c == 1.0:
            B_P = [i.B for i in res.obstacles]
        else:
            B_P = self.filter.robust_values(xhat, P)

        if not res.feasible:
            speed, delta, u_applied = 0.0, self.delta_prev, np.zeros(2)
        else:
            speed = float(res.u[0])
            # at v = 0 the steering angle is free (omega = 0): keep the last one
            delta = (omega_to_steer(speed, float(res.u[1]), cfg.wheelbase)
                     if abs(speed) > V_STEER_MIN else self.delta_prev)
            u_applied = res.u.copy()
        if bench:
            speed, u_applied = 0.0, np.zeros(2)
        self.u_prev = u_applied
        self.delta_prev = delta

        err = x_true - pose_hat
        err[2] = wrap(err[2])
        nees3 = float(err @ np.linalg.solve(P3, err))
        if cfg.lifted:
            err_z = lift(x_true) - xhat
            nees = float(err_z @ np.linalg.solve(P, err_z))   # the filter's own (4-D) NEES
        else:
            nees = nees3
        nees_pos = float(err[:2] @ np.linalg.solve(P[:2, :2], err[:2]))
        n_state = N_LIFT if cfg.lifted else N_STATE
        row = {
            't': t - self.t0, 'trial': self.trial, 'seed': cfg.seed + self.trial,
            'gt_x': x_true[0], 'gt_y': x_true[1], 'gt_th': x_true[2],
            'meas': int(measured), 'y_x': y[0], 'y_y': y[1], 'y_th': y[2],
            'xh_x': pose_hat[0], 'xh_y': pose_hat[1], 'xh_th': pose_hat[2],
            'P_xx': P3[0, 0], 'P_xy': P3[0, 1], 'P_xt': P3[0, 2],    # pose covariance (J P J^T if lifted)
            'P_yy': P3[1, 1], 'P_yt': P3[1, 2], 'P_tt': P3[2, 2],
            'nees': nees, 'nees3': nees3, 'nees_pos': nees_pos,
            'in_set': int((nees if cfg.eta_dof == n_state else nees_pos) <= self.eta),
            'c': c, 'c_dot': c_dot,
            'delta_des': delta_des,
            'ud_v': u_des[0], 'ud_w': u_des[1], 'u_v': u_applied[0], 'u_w': u_applied[1],
            'delta': delta, 'feasible': int(res.feasible), 'cone': res.cone, 'bench': int(bench),
            'n_active': res.n_active, 'solve_ms': 1e3 * res.solve_time,
            'solver_iter': res.iterations, 'solver_odd': int(res.solver_odd),
        }
        heading = np.array([math.cos(x_true[2]), math.sin(x_true[2])])
        if cfg.lifted:                                    # the filter's own state, for offline replay
            row.update({'zh_c': xhat[2], 'zh_s': xhat[3]})
            row.update({f'P4_{a}{b}': P[a, b] for a in range(N_LIFT) for b in range(a, N_LIFT)})
        for j, (ob, info) in enumerate(zip(self.obstacles, res.obstacles, strict=True)):
            dp = x_true[:2] + ob.ell * heading - (ob.cx, ob.cy)  # true centre of this disc
            row[f'h{j}'] = float(dp @ dp - ob.rho ** 2)       # true barrier (ground truth)
            row[f'B{j}'] = B_P[j]                             # robust value on (xhat, P), every method
            row[f'Bc{j}'] = info.B                            # value the filter enforced (see filter.py)
            row[f'lam{j}'] = info.lam
            row[f'case{j}'] = info.case
            row[f'psi{j}'] = 0.0 if psi is None else float(psi[j])  # reset reference (0 without it)
        return Step(speed=speed, delta=delta, feasible=res.feasible, row=row,
                    infos=res.obstacles)


def load_config(path, **override):
    """Config from a ROS parameter yaml (config/trcbf.yaml, '/**: ros__parameters:'), then override.

    Keys that are not Config fields (node parameters) are ignored; fields missing from the file keep
    their defaults (the steering map and servo limits come from mlcs_mpc hmpc.yaml in the launch).
    Needs PyYAML (present wherever ROS 2 is).
    """
    import yaml
    with open(path) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    names = {f.name for f in fields(Config)}
    vals = {k: v for k, v in params.items() if k in names}
    vals.update(override)
    return replace(Config(), **vals)
