import numpy as np, pandas as pd, sys
from scipy.signal import savgol_filter
sys.path.insert(0, '/home/user/Desktop/hypermpc/mlcs_mpc/tools')
import run_viz as rv
from run_viz import plt
from q2 import load, RUNS
rv.font()
LR, L = 0.1537, 0.33
C3 = {'132235': '#7fb3e0', '132446': '#e67e22', '132632': '#1f77b4', '140543': '#08519c', '140921': '#6baed6', '140722': '#2ca02c'}
fig, axs = plt.subplots(1, 2, figsize=(14, 5.2))
pts = []
for st, nm in RUNS.items():
    s, d = load(st)
    d = d.drop_duplicates('stamp'); t = d.stamp.values
    g = np.arange(t[0], t[-1], 0.01)
    x = np.interp(g, t, d.x); y = np.interp(g, t, d.y); yaw = np.interp(g, t, np.unwrap(d.yaw))
    sg = lambda a: savgol_filter(a, 31, 2, deriv=1, delta=0.01)
    xd, yd, r = sg(x), sg(y), sg(yaw)
    vy_cg = -np.sin(yaw) * xd + np.cos(yaw) * yd + (LR - L) * r
    s = s[s.valid & (s.vx_kf0 > 1.0) & ~s.near_col]
    vy_t = np.interp(s.t.values, g, vy_cg)
    bins = np.arange(-2.0, 14.5, 0.5)
    sm = s.sm.values
    b = np.digitize(sm, bins) - 1
    vm = [np.mean(LR * s.r0.values[b == i]) if (b == i).sum() > 5 else np.nan for i in range(len(bins) - 1)]
    vr = [np.mean(vy_t[b == i]) if (b == i).sum() > 5 else np.nan for i in range(len(bins) - 1)]
    axs[0].plot(bins[:-1] + 0.25, vr, c=C3[st], lw=2, label=f'{nm} 실제 (mocap)')
    axs[0].plot(bins[:-1] + 0.25, vm, c=C3[st], lw=1, ls='--', label=f'{nm} MPC 상태 (= lr·r)')
    for lab, m in (('진입', (sm > -1) & (sm < 2.5)), ('다른', (sm > 4) & (sm < 9))):
        w = s[m]; e = (LR * w.r0.values - np.interp(w.t.values, g, vy_cg)).mean() * 0.33 * 100
        pts.append((e, 100 * (w.n10 - w.n_act10).mean(), C3[st], 'o' if lab == '진입' else 's', f'{nm} {lab}'))
axs[0].axvspan(-1, 2.5, color='#f1c40f', alpha=0.2); axs[0].axhline(0, c='k', lw=0.5)
axs[0].set_xlabel('s [m] (첫 코너 진입 = 노란 띠)'); axs[0].set_ylabel('무게중심 vy [m/s] (+ 왼쪽 = 코너 안쪽)')
axs[0].legend(fontsize=7.5, ncol=2); axs[0].grid(alpha=0.25)
axs[0].set_title('MPC 는 옆미끄럼 0 을 가정 (vy = lr·r). 실제 차는 첫 코너에서 바깥으로 0.5 m/s 미끄러짐 (M)', fontsize=10)
for e, n, c, mk, lab in pts:
    axs[1].scatter(e, n, s=70, color=c, marker=mk, label=lab)
mx = max(p[0] for p in pts) + 3
axs[1].plot([0, mx], [0, mx], c='#888', ls=':', label='y = x')
axs[1].set_xlabel('(MPC vy − 실제 vy) × 0.33 s [cm]  — 상태 가정 오차만으로 생기는 횡 어긋남')
axs[1].set_ylabel('0.33 s 뒤 계획 n − 실제 n [cm]'); axs[1].grid(alpha=0.25); axs[1].legend(fontsize=7.5)
axs[1].set_title('계획 낙관 ≈ 옆미끄럼 상태 오차 (run·구간 모든 점)\n(○ 첫 코너 진입, □ s 4~9)', fontsize=10)
fig.tight_layout(); fig.savefig('figs/vy_state_error.png', dpi=110)
