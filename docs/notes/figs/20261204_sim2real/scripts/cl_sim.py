"""폐루프 sim-to-real (12-04): 젯슨 MPC 워커 (hypermpc/ocp_worker.py 그대로, 12-04 패널 설정) + v2 ODE 시뮬 차 (env/simulator).

노드 (hmpc_node) 를 흉내낸다: 30 Hz, 상태 = 앞축 pose + 센서 속도 (vx = 바퀴 erpm/gain × 1.044, r = 자이로, vy = L·r),
make_state (앞축 → CoG), s = 지난 s_pred 앵커, 경계 = 벽 − 0.15, to_command (맵·변화율 3.2/30·±0.40),
명령은 상태 시각 + 28 ms 에 차에 닿는다 (실차 solve_stats: 상태 나이 7 ms + 풀이 21 ms).
출력은 drive CSV 형식 (time, x, y, yaw = 앞축, vx_kf, cmd_speed, cmd_steer, ...).

인자: 이름 controller(con|M|N) plant(H45|Nc) ll(none|1126|1204) v_max 시작run 길이s
"""
import sys, os, json, math, subprocess
import numpy as np, pandas as pd
import importlib.util
_sp = importlib.util.spec_from_file_location('hmpc_core', '/home/user/Desktop/hypermpc/mlcs_mpc/src/mlcs_mpc/mlcs_mpc/hmpc_core.py')
_hc = importlib.util.module_from_spec(_sp); _sp.loader.exec_module(_hc)
Track, make_state, solution_ok, to_command = _hc.Track, _hc.make_state, _hc.solution_ok, _hc.to_command
sys.path.insert(0, '/home/user/Desktop/hypermpc/mlcs_mpc_v2wt/src/mlcs_mpc')
from mlcs_mpc.env.vehicle_model import VehicleModel
from mlcs_mpc.env.simulator import Simulator
from mlcs_mpc.env.lowlevel import LowLevelConfig
from mlcs_mpc.env.vesc import Vesc

S = os.path.dirname(os.path.abspath(__file__))
REPO = '/home/user/Desktop/hypermpc/mlcs_mpc'
name, ctrl, plant, ll, vmax, start, dur = sys.argv[1:8]
VMAX, DUR = float(vmax), float(dur)
TRK = 'megalab_wide3'
N, DT, L, LR, WM = 60, 0.033, 0.33, 0.1537, 0.15
MAP_CMD, MAP_ACT = [0.0, 0.2, 0.3, 0.4], [0.0, 0.2021, 0.2972, 0.3776]
MAX_STEER, MAX_DSTEER = 0.40, 3.2 / 30.0
LAT = 0.028          # 상태 → 명령 도착
H45 = [0.1439, 0.1537, 0.0041, 0.0879, 0.0473, 0.2200, 0.9062, 0.3263, 0.5251, 0.0597,
       0.0629, 1.8213, 0.2746, 0.7151, 1.2219, 0.1049, 4.5620, 1.0, 1.2674, 1.3020,
       0.0634, 1.8083, 0.1022, 0.7395, 1.6569, 3.4561, 57.6707, 1.0, 1.5952, 0.1508]
NCONST = [0.1466, 0.1537, 0.0044, 0.0002, 0.0014, 0.2465, 0.9130, 0.3550, 0.5511, 0.0738,
          0.0462, 2.9199, 0.1264, 0.7828, 1.6620, 0.1712, 7.5787, 1.0, 0.6659, 3.8381,
          0.0380, 3.5464, 0.0805, 0.7657, 1.9688, 13.5630, 232.1470, 1.0, 1.4541, 1.9711]
HYPER = {'con': '', 'M': 'data/hyper/M_1203.npz', 'N': 'data/hyper/N_1204.npz', 'P2': 'data/hyper/P2_1204.npz'}[ctrl]

# ── 차 (플랜트) ──
p = {'H45': H45, 'Nc': NCONST}[plant]
LL = {
    # 로우레벨 없음 = MPC 모델과 같은 이상적 차 (서보 1차 τ 0.13, 바퀴 τ 0.15, 한계 없음, 비율 1)
    'none': (dict(steer_tau=0.13, steer_rate=0.0, steer_delay=0.0, acc_max=0.0, dec_max=0.0, speed_scale=1.0), 0.15),
    # 11-26 값 (VESC 11-30 변경 전): 서보 20 ms + 2.5 rad/s, 바퀴 τ 0.4, 가속 램프 25000 ERPM/s, 땅 위 비율 1.044
    '1126': (dict(steer_tau=0.005, steer_rate=2.5, steer_delay=0.02, acc_max=5.23, dec_max=5.23, speed_scale=1.044), 0.40),
    # 지금 (11-30 VESC kp 0.006·ki 0.002·램프 50000): 바퀴 τ 0.15, 램프 10.46 m/s², 땅 위 비율 1.00
    '1204': (dict(steer_tau=0.005, steer_rate=2.5, steer_delay=0.02, acc_max=10.46, dec_max=10.46, speed_scale=1.00), 0.15),
    # 12-04 + 땅 위 비율 1.05 (12-04 v3.0 정속 구간 mocap/바퀴 = 1.049 실측)
    '1204s': (dict(steer_tau=0.005, steer_rate=2.5, steer_delay=0.02, acc_max=10.46, dec_max=10.46, speed_scale=1.05), 0.15),
}[ll]
m = VehicleModel(mass=3.284, wheelbase=L, friction=0.41, vehicle_params=p[:10], tire_front=p[10:20], tire_rear=p[20:30],
                 steering_tau=0.13, wheel_speed_tau=LL[1])
llc = LowLevelConfig().replace(**LL[0])
sim = Simulator(m, None, dt=0.001, steer_map_cmd=MAP_CMD, steer_map_act=MAP_ACT,
                vesc=Vesc(speed_min=-28500.0, speed_max=28500.0), lowlevel=llc)

# ── 시작 = 실차 run 의 첫 자율 행 (앞축 pose, 정지) ──
real = pd.read_csv(f'{S}/../w3/data/' + [f for f in os.listdir(f'{S}/../w3/data') if f.startswith(f'drive_20261204_{start}')][0])
a = real[real.cmd_speed.notna()].iloc[0]
fx, fy, fyaw = float(a.x), float(a.y), float(a.yaw)
sim.reset(fx - L * math.cos(fyaw), fy - L * math.sin(fyaw), fyaw)

# ── 워커 ──
cfg = dict(N=N, dt=DT, rk_steps=4, steering_tau=0.13, wheel_speed_tau=0.15, ws_acc_max=0.0, ws_dec_max=6.0,
           wall_heading=0.0, wall_heading_r=0.25, bounds_param=True, q_delta=3.0, q_n=5.0, q_mu=1.0, qp_cond_N=10,
           track_hard=True, track_width=0.12, track_slack=1000.0, mass=3.284, friction=0.41, v_max=VMAX,
           max_steer=MAP_ACT[-1], params=H45, core=-1, steer_plan_frac=1.0, steer_plan_from=3,
           hyper=(REPO + '/' + HYPER) if HYPER else '', hyper_v_min=1.0, hyper_blend=0.5)
tr = Track(f'{REPO}/lab_map/data/tracks/{TRK}/prep_{TRK}.csv')
ri, wi = os.pipe(); ro, wo = os.pipe()
env = dict(os.environ, ACADOS_SOURCE_DIR=os.path.expanduser('~/acados'),
           LD_LIBRARY_PATH=os.path.expanduser('~/acados/lib'), WANDB_MODE='disabled', CUDA_VISIBLE_DEVICES='')
proc = subprocess.Popen([os.path.expanduser('~/hpm-venv/bin/python'), '-u', REPO + '/hypermpc/ocp_worker.py',
                         '--fd-in', str(ri), '--fd-out', str(wo), '--config', json.dumps(cfg), '--stats-csv', '',
                         '--build-dir', f'{S}/build'],
                        pass_fds=(ri, wo), env=env, stdout=open(f'{S}/out/{name}.worker.log', 'w'), stderr=subprocess.STDOUT)
os.close(ri); os.close(wo)
assert os.read(ro, 1) == b'R', '워커 준비 실패'
RL = 8 * (3 + 2 + 9 + N + 1)


def rd(n):
    b = b''
    while len(b) < n:
        c = os.read(ro, n - len(b)); assert c, '워커 죽음'; b += c
    return np.frombuffer(b, np.float64)


running, s_pred, delta, cmd_steer, rid, bad, nbad = False, None, 0.0, 0.0, 0, 0, 0
hist = np.full(8 * 3, np.nan)
rows, pending = [], None        # pending = (도착 시각, 속도, 조향)
cur = (0.0, 0.0)
t, k = 0.0, 0
while t < DUR:
    # 30 Hz 제어 주기
    if abs(t - k / 30.0) < 5e-4:
        k += 1
        X, Y, yaw = sim.pose()                      # 뒤축
        vx_t, vy_t, r = sim.twist()
        px, py = X + L * math.cos(yaw), Y + L * math.sin(yaw)
        ws_meas = sim.wheel_speed_meas
        twist = (ws_meas * 1.044, L * r, r)
        x = make_state(tr, (px, py, yaw), twist, ws_meas, delta, LR - L, 0.25, 0.41)
        s = (s_pred + (x[0] - s_pred[1])) if (running and s_pred is not None) else x[0] + x[3] * DT * np.arange(N + 1)
        kap = tr.kappa_at(s); lo, hi = tr.bounds_at(s, WM)
        rid += 1
        req = np.concatenate([[rid, 0.0 if running else 1.0, t], x, kap, lo, hi, np.full(N, VMAX), [0.0, t, np.nan], hist])
        os.write(wi, req.astype(np.float64).tobytes())
        res = rd(RL); st, u, x1 = res[1], res[3:5], res[5:14]
        running = True
        if not solution_ok(st, u, x1):
            bad += 1; nbad += 1; running = False; s_pred = None
            pending = (t + LAT, 0.0, 0.0); cmd_steer = 0.0
            if bad >= 3:
                print('고장 래치', t); break
        else:
            bad = 0; s_pred = res[14:]; delta = float(x1[8])
            sp, sc = to_command(u, VMAX, MAX_STEER, cmd_steer, MAX_DSTEER, MAP_CMD, MAP_ACT)
            cmd_steer = sc
            pending = (t + LAT, sp, sc)
        rows.append(dict(time=t, stamp=t, x=px, y=py, yaw=yaw, vx_kf=vx_t, vy_kf=vy_t + L * r, yaw_rate_kf=r,
                         vx_true=vx_t, ws=sim.wheel_speed, steer=sim.steer, cmd_speed=cur[0], cmd_steer=cur[1],
                         motor_rpm=ws_meas * 4781.5, status=int(st), s_mpc=x[0], n_mpc=x[1]))
    if pending is not None and t >= pending[0] - 5e-4:
        cur = pending[1:]; sim.command(cur[1], cur[0]); pending = None
    sim.step(None, None, dt=0.001)
    t = round(t + 0.001, 6)
os.close(wi); proc.wait()
pd.DataFrame(rows).to_csv(f'{S}/out/{name}.csv', index=False)
print(name, '끝', rid, '요청, 비정상 해', nbad)
