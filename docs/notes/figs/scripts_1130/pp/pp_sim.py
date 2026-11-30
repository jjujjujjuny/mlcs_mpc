"""TRCBF nominal pure pursuit 를 v2 시뮬 차 (실차 식별값) 위에서 돌린다.

제어기 = origin/trcbf a5092d6 의 TrcbfController 그대로 (method 'none' = 장애물 없이 입력 집합만):
  gt 뒤축 pose (mocap 100 Hz, 전송 10 ms, 노드가 그 속도로 외삽) → 10 Hz 측정 + 주입 잡음 (trcbf.yaml iso 0.05 m / 3°)
  → EKF → PP (+ 선택: 곡률 속도 프로파일) → 서보 변화율 창 → δ → 조향 맵 → /drive (50 Hz, 3 ms 뒤 도착)
차 = v2 Simulator: 마찰 0.41, 젯슨 타이어, 바퀴 τ 0.15 · 가감속 8, 비율 1.00, 서보 지연 20 ms + 2.5 rad/s
"""
import argparse, json, math, os, sys
import numpy as np

S = os.path.dirname(os.path.abspath(__file__))
V2 = '/home/user/Desktop/hypermpc/mlcs_mpc_v2wt/src/mlcs_mpc'
sys.path[:0] = [os.path.join(S, 'trcbf/src/trcbf_ros'), V2]

from trcbf_ros.core.controller import TrcbfController, load_config      # noqa: E402
from trcbf_ros.core import pursuit as pp_mod                             # noqa: E402
from trcbf_ros.core.model import point_to_rear, wrap                     # noqa: E402
from mlcs_mpc.env.config import read_params                              # noqa: E402
from mlcs_mpc.env.lowlevel import LowLevelConfig                         # noqa: E402
from mlcs_mpc.env.mpc.core import steer_to_command                       # noqa: E402
from mlcs_mpc.env.simulator import Simulator                             # noqa: E402
from mlcs_mpc.env.track import Track, find                               # noqa: E402
from mlcs_mpc.env.vehicle_model import VehicleModel                      # noqa: E402
from mlcs_mpc.env.vesc import Vesc                                       # noqa: E402

WP = '/home/user/Desktop/hypermpc/mlcs_mpc/src/mlcs_mpc/waypoints/o_track.csv'
YAML = os.path.join(S, 'trcbf/src/trcbf_ros/config/trcbf.yaml')
CENTER = os.path.join(os.path.dirname(S), 'req/center.yaml')
HMPC = dict(max_steer=0.40, max_steer_rate=3.2, steer_map_cmd=[0.0, 0.2, 0.3, 0.4],
            steer_map_act=[0.0, 0.2021, 0.2972, 0.3776])


def path_curvature(xy):
    """닫힌 웨이포인트의 곡률 (세 점 원, 양옆 2 점 간격 → 5 cm 점이면 ±10 cm)."""
    a, b, c = np.roll(xy, 2, 0), xy, np.roll(xy, -2, 0)
    ab, bc, ca = (np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1), np.linalg.norm(a - c, axis=1))
    cross = (b - a)[:, 0] * (c - a)[:, 1] - (b - a)[:, 1] * (c - a)[:, 0]
    return 2 * cross / np.maximum(ab * bc * ca, 1e-9)


class ProfilePursuit(pp_mod.PurePursuit):
    """pursuit.py + 곡률 속도 프로파일 (제안): v = min(v_ref, sqrt(a_lat / max|κ|)),
    max|κ| 는 가장 가까운 점부터 목표점 (L_d 앞) 까지의 웨이포인트에서. a_lat <= 0 이면 원래 PP.
    L_d = ld_a + ld_b · v_ref (ld_b = 0 이면 상수)."""

    def setup(self, a_lat, v_floor=0.3):
        self.a_lat, self.v_floor = float(a_lat), float(v_floor)
        self.kappa = np.abs(path_curvature(self.xy))

    def command(self, xhat):
        u, goal, i = super().command(xhat)
        if self.a_lat > 0:
            n = len(self.xy)
            d = np.hypot(*(self.xy - goal).T)
            j = int(np.argmin(d))
            k = (j - i) % n
            km = self.kappa[(i + np.arange(k + 1)) % n].max()
            v = min(self.v_ref, max(self.v_floor, math.sqrt(self.a_lat / max(km, 1e-6))))
            u = np.array([v, u[1] / self.v_ref * v])        # δ 는 그대로 (ω = v tanδ / L)
        return u, goal, i


def make_car(friction=0.41):
    p = read_params(os.path.join(V2, 'config/mpcc.yaml'))
    p.update(read_params(CENTER))
    model = VehicleModel(mass=p['mass'], friction=friction, vehicle_params=p['vehicle_params'],
                         tire_front=p['tire_front'], tire_rear=p['tire_rear'],
                         steering_tau=p['steering_tau'], wheel_speed_tau=0.15)
    ll = LowLevelConfig.parse(['speed_scale=1.00', 'acc_max=8', 'dec_max=8'], base=LowLevelConfig.from_yaml())
    return model, Simulator(model, Track(find('o_track')), dt=0.01, substep=0.002,
                            steer_map_cmd=HMPC['steer_map_cmd'], steer_map_act=HMPC['steer_map_act'],
                            vesc=Vesc.load(), lowlevel=ll)


def run(ld, v_ref, a_lat=0.0, ld_b=0.0, laps=4, seed=0, noise=True, t_max=None, log=None):
    model, sim = make_car()
    L = 0.33                         # 휠베이스 (vehicle.yaml, trcbf.yaml 과 같음)
    xy = pp_mod.load_path(WP)
    over = dict(HMPC, method='none', waypoint_file=WP, lookahead=ld + ld_b * v_ref, v_ref=v_ref,
                v_max=max(1.5, v_ref), seed=seed, reverse=False)
    if not noise:
        over.update(sigma_p=1e-4, sigma_theta=1e-4, meas_rate=50.0)
    cfg = load_config(YAML, **over)
    ctl = TrcbfController(cfg, xy)
    pp = ProfilePursuit(xy, cfg.wheelbase, cfg.d, cfg.lookahead, cfg.v_ref, ctl.delta_max)
    pp.setup(a_lat)
    ctl.pursuit = pp

    yaw0 = math.atan2(*(xy[1] - xy[0])[::-1])
    sim.reset(xy[0, 0], xy[0, 1], yaw0)
    lap_len = float(np.sum(np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T)))
    t_max = t_max or (laps + 0.5) * lap_len / max(min(v_ref, 2.0), 0.3) * 1.6 + 5
    TR = sim.track
    rng = np.random.default_rng(1000 + seed)
    # 진행 (웨이포인트 인덱스 unwrap)
    seg = np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T)
    s_wp = np.r_[0, np.cumsum(seg)[:-1]]
    prog, last_i, lap_t = 0.0, 0, [0.0]
    started = False
    rows = []
    t, dt_sim = 0.0, 0.002
    next_tick, pending = 0.0, None
    mq = []                          # mocap 표본 (t, 뒤축 pose, twist)
    next_mocap = 0.0
    steer_cmds, crashed = [], False
    while t < t_max:
        if t >= next_mocap - 1e-9:
            mq.append((t, sim.pose(), sim.twist()))
            next_mocap += 0.01
        if t >= next_tick - 1e-9:
            # 전송 10 ms: 지금 받아 있는 가장 새 표본, 노드는 받은 시각부터 지금까지 그 속도로 외삽
            while len(mq) > 1 and mq[1][0] + 0.010 <= t + 1e-9:
                mq.pop(0)
            ts, (x, y, yaw), (vx, vy, r) = mq[0]
            e = max(0.0, t - (ts + 0.010))
            gt = (x + (vx * math.cos(yaw) - vy * math.sin(yaw)) * e,
                  y + (vx * math.sin(yaw) + vy * math.cos(yaw)) * e, yaw + r * e)
            if not started:
                ctl.reset(t, gt, 0)
                started = True
            else:
                st = ctl.step(t, gt)
                cmd = steer_to_command(st.delta, HMPC['steer_map_cmd'], HMPC['steer_map_act'])
                cmd = max(-0.4, min(0.4, cmd))
                speed = min(max(st.speed, 0.0), cfg.v_max)
                pending = (t + 0.003, cmd, speed)
                steer_cmds.append(cmd)
            next_tick += 0.02 + rng.normal(0, 0.0008)
        if pending is not None and t >= pending[0] - 1e-9:
            sim.command(pending[1], pending[2])
            pending = None
        sim.step(None, None, dt=dt_sim)
        t += dt_sim
        # 진행
        rx, ry, yaw = sim.pose()
        lo = last_i + np.arange(-5, 30)
        idx = lo % len(xy)
        i = int(idx[np.argmin(np.hypot(xy[idx, 0] - rx, xy[idx, 1] - ry))])
        di = (i - last_i + len(xy) // 2) % len(xy) - len(xy) // 2
        prog += (s_wp[i] - s_wp[last_i] + lap_len / 2) % lap_len - lap_len / 2 if di else 0.0
        last_i = i
        if prog >= len(lap_t) * lap_len:
            lap_t.append(t)
        # 앞축 Frenet (v2 Track — 이전 비교와 같은 정의)
        fx, fy = rx + L * math.cos(yaw), ry + L * math.sin(yaw)
        if int(round(t / dt_sim)) % 5 == 0:
            s, n, mu = TR.frenet(fx, fy, yaw)[:3]
            # v2 o_track 은 반시계, 웨이포인트 (PP) 는 시계 → 주행 방향 기준으로 뒤집는다 (n + = 진행 방향 왼쪽)
            wl, wr = np.interp(s, TR.s, TR.w_right), np.interp(s, TR.s, TR.w_left)
            n, mu = -n, wrap(mu + math.pi)
            rows.append((t, s, n, float(n > wl or n < -wr), sim.x[3], len(lap_t) - 1))
            if n > wl + 0.4 or n < -wr - 0.4 or abs(mu) > 1.6:
                crashed = True
                break
        if len(lap_t) - 1 >= laps:
            break
    R = np.array(rows)
    lt = np.diff(lap_t)
    clean = R[R[:, 5] >= 1] if (R[:, 5] >= 1).any() else R   # 첫 랩 (정지 출발) 뺌
    sc = np.array(steer_cmds)
    jit = float(np.sqrt(np.mean(np.diff(sc) ** 2)) * 50) if len(sc) > 2 else 0.0   # 서보 명령 변화율 rms [1/s]
    flips = float(np.mean(np.abs(np.diff(np.sign(np.diff(sc)))) > 0)) if len(sc) > 3 else 0.0
    out = dict(ld=ld, ld_b=ld_b, v_ref=v_ref, a_lat=a_lat, seed=seed, noise=noise, crashed=crashed,
               laps=lt.tolist(), lap=float(np.mean(lt[1:])) if len(lt) > 1 else float('nan'),
               n_mean=float(clean[:, 2].mean() * 100), n_rms=float(np.sqrt((clean[:, 2] ** 2).mean()) * 100),
               n_max=float(np.abs(clean[:, 2]).max() * 100), off=float(clean[:, 3].mean() * 100),
               v_mean=float(clean[:, 4].mean()), v_max=float(clean[:, 4].max()), jit=jit, flips=flips,
               sat=float(np.mean(np.abs(sc) > 0.399) * 100) if len(sc) else 0.0)
    if log:
        np.savetxt(log, R, delimiter=',', header='t,s,n,off,vx,lap', comments='')
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--ld', type=float, default=0.6)
    ap.add_argument('--ld-b', type=float, default=0.0)
    ap.add_argument('--v', type=float, default=0.5)
    ap.add_argument('--a-lat', type=float, default=0.0)
    ap.add_argument('--laps', type=int, default=4)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--clean', action='store_true')
    ap.add_argument('--log')
    a = ap.parse_args()
    print(json.dumps(run(a.ld, a.v, a.a_lat, a.ld_b, a.laps, a.seed, not a.clean, log=a.log)))
