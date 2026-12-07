"""Kinematic closed-loop simulation of TrcbfController (no ROS), for checks before the car.

The plant is the rear-axle kinematic bicycle. With process_noise (default) the control-point pose
gets white noise of intensity min(1, |v| / v_ref) Q(v_ref) per control step, Q(v) = Q + |v| Q_v the
EKF's process noise: the EKF model is exact at the reference speed and conservative at any other
speed (a stopped car does not drift), so coverage is meaningful. With lag=(tau_v, tau_delta) the commanded speed and steering are followed through
first-order lags, the values of the 11-24 mlcs_mpc snapshot (wheel_speed_tau 0.4 s,
steering_tau 0.13 s; on the ground with the 11-30 VESC settings the wheel is 0.15 s, race.yaml); the EKF and the filter do not know about the lag (model error that only
affects coverage).

    python3 -m trcbf_ros.core.sim --path <waypoints.csv> [--runs 5] [--time 20] [--lag]
                                  [--config config/trcbf.yaml] [--noise iso|aniso]
The settings are those of config/trcbf.yaml (what the car runs); every method of the filter is run
on them (mrcbf only if cvxpy is installed).
"""

import argparse
import importlib.util
import math
import os
from dataclasses import replace

import numpy as np

from trcbf_ros.core.controller import TrcbfController, load_config
from trcbf_ros.core.model import point_to_rear, rear_to_point
from trcbf_ros.core.pursuit import load_path

PLANT_STEP = 0.002  # [s] plant integration step
PLANT_SEED = 100_000  # plant noise seed offset (measurement noise uses seed + trial)
DEFAULT_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config',
                            'trcbf.yaml')


def start_pose(path_xy):
    """Rear axle on the first path point, heading along the path."""
    p0, p1 = path_xy[0], path_xy[1]
    return np.array([p0[0], p0[1], math.atan2(p1[1] - p0[1], p1[0] - p0[0])])


def simulate(cfg, path_xy, trial, duration, lag=None, process_noise=True):
    """Return a list of log rows (one per control step)."""
    ctrl = TrcbfController(cfg, path_xy)
    rng = np.random.default_rng(PLANT_SEED + cfg.seed + trial)
    q_ref = (np.array([cfg.q_pos, cfg.q_pos, cfg.q_theta])
             + cfg.v_ref * np.array([cfg.q_pos_v, cfg.q_pos_v, cfg.q_theta_v]))   # Q(v_ref)
    w_std = np.sqrt(q_ref / cfg.control_rate)
    L, dt = cfg.wheelbase, 1.0 / cfg.control_rate
    rear = start_pose(path_xy)                 # (x, y, yaw)
    v_act, delta_act = 0.0, 0.0
    ctrl.reset(0.0, rear, trial)
    rows = []
    n_steps = int(round(duration / dt))
    n_sub = max(1, int(round(dt / PLANT_STEP)))
    for k in range(1, n_steps + 1):
        st = ctrl.step(k * dt, rear)
        rows.append(st.row)
        h = dt / n_sub
        for _ in range(n_sub):
            if lag is None:
                v_act, delta_act = st.speed, st.delta
            else:
                v_act += h * (st.speed - v_act) / lag[0]
                delta_act += h * (st.delta - delta_act) / lag[1]
            rear = rear + h * np.array([v_act * math.cos(rear[2]), v_act * math.sin(rear[2]),
                                        v_act * math.tan(delta_act) / L])
        if process_noise:
            scale = math.sqrt(min(1.0, abs(v_act) / cfg.v_ref)) if cfg.v_ref > 0 else 0.0
            x = rear_to_point(*rear, cfg.d) + scale * w_std * rng.standard_normal(3)
            rear = np.array([*point_to_rear(x, cfg.d), x[2]])
    return rows


def summarize(rows, n_obs):
    h = np.array([[r[f'h{j}'] for j in range(n_obs)] for r in rows])
    B = np.array([[r[f'B{j}'] for j in range(n_obs)] for r in rows])
    du = np.array([[r['u_v'] - r['ud_v'], r['u_w'] - r['ud_w']] for r in rows])
    return {
        'min_h': float(h.min()),
        'unsafe': bool(h.min() < 0.0),
        'min_B': float(np.nanmin(B)) if np.isfinite(B).any() else math.nan,
        'coverage': float(np.mean([r['in_set'] for r in rows])),
        'infeasible': int(sum(1 - r['feasible'] for r in rows)),
        'intervention': float(np.sum(du ** 2) / len(rows)),
        'solve_ms_p95': float(np.percentile([r['solve_ms'] for r in rows], 95)),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--path', required=True)
    ap.add_argument('--runs', type=int, default=5)
    ap.add_argument('--time', type=float, default=20.0)
    ap.add_argument('--lag', action='store_true', help='first-order lags 0.4 s / 0.13 s')
    ap.add_argument('--config', default=DEFAULT_YAML, help='ROS parameter yaml (default: the package one)')
    ap.add_argument('--noise', default=None, help='iso | aniso (default: the yaml value)')
    ap.add_argument('--no-process-noise', action='store_true')
    args = ap.parse_args()
    path = load_path(args.path)
    lag = (0.4, 0.13) if args.lag else None
    base = load_config(args.config, **({'noise': args.noise} if args.noise else {}))
    print(f'path {args.path}, {args.runs} runs x {args.time:.0f} s, noise {base.noise}, lag {lag}, '
          f'gamma {base.gamma}, w_omega {base.w_omega}, reverse {base.reverse}, v_ref {base.v_ref}')
    print(f'{"method":<16}{"unsafe":>8}{"min h":>9}{"min B":>9}{"cover":>8}{"infeas":>8}'
          f'{"interv":>9}{"p95 ms":>8}')
    runs = [('none', replace(base, method='none')),
            ('nominal', replace(base, method='nominal')),
            ('trcbf c=1', replace(base, method='trcbf', margin=False))]
    if not base.lifted:                  # margin, ball and mrcbf are written for the pose state
        runs += [('trcbf v6 c(t)', replace(base, method='trcbf', margin=True, margin_bound='v6', margin_ref='none')),
                 ('trcbf c(t)', replace(base, method='trcbf', margin=True, margin_bound='v7', margin_ref='none')),
                 ('trcbf c(t)+psi', replace(base, method='trcbf', margin=True, margin_bound='v7',
                                            margin_ref='compensated')),
                 ('ball', replace(base, method='ball', margin=False))]
    socp = importlib.util.find_spec('cvxpy') is not None
    if socp and not base.lifted:
        runs.append(('mrcbf', replace(base, method='mrcbf', margin=False)))
    if socp:
        runs.append(('cccbf', replace(base, method='cccbf', margin=False)))
        runs.append(('cccbf_eta', replace(base, method='cccbf_eta', margin=False)))
    if base.lifted:
        print('(c(t), ball, mrcbf skipped: written for the pose state)')
    if not socp:
        print('(mrcbf, cccbf, cccbf_eta skipped: pip install cvxpy clarabel)')
    for name, cfg in runs:
        s = [summarize(simulate(cfg, path, k, args.time, lag, not args.no_process_noise),
                       len(cfg.obs_s) * len(cfg.discs()))
             for k in range(args.runs)]
        print(f'{name:<16}{sum(x["unsafe"] for x in s):>5}/{args.runs:<2}'
              f'{min(x["min_h"] for x in s):>9.3f}{min(x["min_B"] for x in s):>9.3f}'
              f'{np.mean([x["coverage"] for x in s]):>8.3f}{sum(x["infeasible"] for x in s):>8}'
              f'{np.mean([x["intervention"] for x in s]):>9.4f}'
              f'{max(x["solve_ms_p95"] for x in s):>8.2f}')


if __name__ == '__main__':
    main()
