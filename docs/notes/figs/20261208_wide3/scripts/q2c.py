"""HyperPM 관측 M 을 MPC 상태 (vx 바퀴×1.044, vy = LR·r) vs mocap 상태 (SG 미분, 무게중심) 로 바꿔 재연."""
import sys, numpy as np, pandas as pd
from scipy.signal import savgol_filter
sys.path.insert(0, '/home/user/Desktop/hypermpc/mlcs_mpc/hypermpc')
from hyper_params import HyperStage
from q2 import load, DT
from q2b import H45
N = 60; LR, L = 0.1537, 0.33
rows = []
for st in ('132235', '132632'):
    s, d = load(st)
    d = d.drop_duplicates('stamp'); t = d.stamp.values
    g = np.arange(t[0], t[-1], 0.01)
    x = np.interp(g, t, d.x); y = np.interp(g, t, d.y); yaw = np.interp(g, t, np.unwrap(d.yaw))
    sg = lambda a: savgol_filter(a, 31, 2, deriv=1, delta=0.01)      # 학습 데이터와 같은 창 31
    xd, yd, r = sg(x), sg(y), sg(yaw)
    vx = np.cos(yaw) * xd + np.sin(yaw) * yd; vy_fa = -np.sin(yaw) * xd + np.cos(yaw) * yd
    vy_cg = vy_fa + (LR - L) * r
    hsA = HyperStage('/home/user/Desktop/hypermpc/mlcs_mpc/data/hyper/M_1203.npz', N, DT, H45, v_min=1.0, blend=0.5)
    hsB = HyperStage('/home/user/Desktop/hypermpc/mlcs_mpc/data/hyper/M_1203.npz', N, DT, H45, v_min=1.0, blend=0.5)
    tt = s.t.values; tst = DT * np.arange(N + 1); ks = np.array([0, 10, 20, 30])
    for i in range(len(s)):
        q = s.iloc[i]
        XA = np.zeros(9); XA[3] = q.vx0; XA[4] = LR * q.r0; XA[5] = q.r0; XA[7] = q.ws0; XA[8] = q.d0
        XB = XA.copy(); XB[3] = np.interp(tt[i], g, vx); XB[4] = np.interp(tt[i], g, vy_cg); XB[5] = np.interp(tt[i], g, r)
        hsA.observe(tt[i], XA); hsB.observe(tt[i], XB)
        if i == 0 or not q.valid or q.vx_kf0 < 1.5 or q.near_col: continue
        p = s.iloc[i - 1]
        plan = (tt[i - 1], np.interp(tst, DT * ks, [p.ws0, p.ws10, p.ws20, p.ws30]), np.interp(tst, DT * ks, [p.d0, p.d10, p.d20, p.d30]))
        hsA.plan = plan; hsB.plan = plan
        pa, _ = hsA.stage_params(tt[i], XA); pb, _ = hsB.stage_params(tt[i], XB)
        rows.append(dict(entry=(-1.0 < q.sm < 2.5), vyA=XA[4], vyB=XB[4], vxA=XA[3], vxB=XB[3],
                         **{f'{lab}{k}': P[k, j] for lab, P in (('A', pa), ('B', pb)) for k in (0, 10, 20, 30) for j in [14]},
                         **{f'{lab}r{k}': P[k, 24] for lab, P in (('A', pa), ('B', pb)) for k in (0, 10, 20, 30)}))
R = pd.DataFrame(rows)
for ent, g_ in R.groupby('entry'):
    print('== 코너 진입' if ent else '== 다른 구간', len(g_))
    print(f"  vy 관측: MPC {g_.vyA.mean():+.3f}  mocap {g_.vyB.mean():+.3f} | vx: MPC {g_.vxA.mean():.2f} mocap {g_.vxB.mean():.2f}")
    for lab, nm in (('A', 'MPC 상태 (실제 젯슨)'), ('B', 'mocap 상태 (학습과 같음)')):
        print(f"  {nm:22s} Dyf " + '/'.join(f"{g_[f'{lab}{k}'].mean():.3f}" for k in (0, 10, 20, 30)) +
              "  Dyr " + '/'.join(f"{g_[f'{lab}r{k}'].mean():.3f}" for k in (0, 10, 20, 30)))
