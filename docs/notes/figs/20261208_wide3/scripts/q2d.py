import numpy as np, pandas as pd
from scipy.signal import savgol_filter
from q2 import load, RUNS
LR, L = 0.1537, 0.33
out = {}
for st, nm in RUNS.items():
    s, d = load(st)
    d = d.drop_duplicates('stamp'); t = d.stamp.values
    g = np.arange(t[0], t[-1], 0.01)
    x = np.interp(g, t, d.x); y = np.interp(g, t, d.y); yaw = np.interp(g, t, np.unwrap(d.yaw))
    sg = lambda a: savgol_filter(a, 31, 2, deriv=1, delta=0.01)
    xd, yd, r = sg(x), sg(y), sg(yaw)
    vxm = np.cos(yaw) * xd + np.sin(yaw) * yd
    vy_cg = -np.sin(yaw) * xd + np.cos(yaw) * yd + (LR - L) * r
    st_ = (np.abs(r) < 0.15) & (vxm > 2.5)
    for lab, m in (('진입', (s.sm > -1.0) & (s.sm < 2.5)), ('다른', (s.sm > 4) & (s.sm < 9))):
        w = s[m & s.valid & (s.vx_kf0 > 1.0) & ~s.near_col]
        vy_mpc = LR * w.r0.values
        vy_true = np.interp(w.t.values, g, vy_cg)
        # 0.33 s 동안 실제 vy 적분 vs MPC 가정 (n 방향 근사: 차 방향 ≈ 중앙선 방향)
        dvy = vy_mpc - vy_true
        vx_err = w.vx0.values - np.interp(w.t.values, g, vxm)
        print(f"{nm:16s} {lab}: vy MPC {vy_mpc.mean():+.2f} 실제 {vy_true.mean():+.2f} → 차 {dvy.mean():+.2f} m/s (×0.33 s = {33*dvy.mean():+.1f} cm) | vx 상태 − 실제 {vx_err.mean():+.2f} | 계획−실제 n10 {100*(w.n10-w.n_act10).mean():+.1f} cm | 직선 vy 잡음 ±{vy_cg[st_].std():.2f}")
