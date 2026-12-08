"""12-08 wide3 그림: 랩타임 (12-04+12-08), 궤적, 속도·n 프로파일, 첫 코너 계획 vs 실제, 바퀴 vx 붕괴."""
import os, sys, pickle, numpy as np, pandas as pd
sys.argv = ['x']
sys.path.insert(0, '/home/user/Desktop/hypermpc/mlcs_mpc/tools')
import run_viz as rv
from run_viz import plt
import compare_w8 as C
from q2 import load, LEN, DT
OUT = sys.argv[1] if len(sys.argv) > 1 else 'figs'
OUT = os.environ.get('OUT', 'figs'); os.makedirs(OUT, exist_ok=True)
rv.font()
T = rv.load_track('megalab_wide3')
res = pickle.load(open('out/_res.pkl', 'rb'))
for r in res: r['T'] = T
R59 = [r for r in res if r['vmax'] == 5.9 and (C.MNAME[r['stamp']] in ('M_1203', '상수') or r['stamp'] == '1208_140722')]
COL = {'M_1203': '#1f77b4', '상수': '#e67e22', 'N_1204': '#2ca02c'}
import collections
LS = collections.defaultdict(lambda: '-', {'1208_132235': ':', '1208_140543': '--', '1208_140921': '-.'})

# 1. 랩타임
fig, ax = plt.subplots(figsize=(13, 5.2))
x = 0; xt, xl = [], []
for day in ('1204', '1208'):
    for r in [q for q in R59 if q['stamp'].startswith(day)]:
        m = C.MNAME[r['stamp']]; lt = r['lt']; c = r['lap_col']
        jit = np.linspace(-0.2, 0.2, len(lt))
        ax.scatter(x + jit[c == 0], lt[c == 0], s=22, color=COL[m], zorder=3)
        if (c > 0).any():
            ax.scatter(x + jit[c > 0], lt[c > 0], s=60, marker='x', color='#c0392b', zorder=4, label='바퀴 vx 붕괴가 있었던 랩')
        ax.plot([x - 0.3, x + 0.3], [np.median(lt)] * 2, c=COL[m], lw=2.5)
        ax.text(x, 4.86, f"n={len(lt)}" + (f"\n(+{r['n_mocap']} mocap 끊김)" if r['n_mocap'] else ''), ha='center', fontsize=8)
        xt.append(x); xl.append(f"{m}\n{r['stamp']}"); x += 1
    if day == '1204': sep = x - 0.2
    x += 0.6
ax.set_xticks(xt); ax.set_xticklabels(xl, fontsize=8.5)
ax.set_ylim(4.8, 6.6); ax.set_ylabel('플라잉 랩타임 [s]'); ax.grid(alpha=0.25, axis='y')
ax.axvline(sep, c='#999', lw=0.8, ls='--'); ax.text(0.5, 6.5, '12-04', ha='center'); ax.text(sep + 3.2, 6.5, '12-08 (13:22~13:28 M 상수 M, 14:05~14:11 M N M)', ha='center')
h, l = ax.get_legend_handles_labels(); ax.legend(h[:1], l[:1], loc='upper right', fontsize=8)
ax.set_title(os.environ.get('LT_TITLE', 'wide3 v_max 5.9'), fontsize=9.5)
fig.tight_layout(); fig.savefig(f'{OUT}/laptime.png', dpi=120); plt.close(fig)

# 2. 궤적
fig, axs = plt.subplots(1, 2, figsize=(15, 7))
bv = C.mocap_poly()
for ax, day in zip(axs, ('1204', '1208')):
    rv.draw_track(ax, T, light=True); ax.plot(*np.r_[bv, bv[:1]].T, ls=':', c='k', lw=0.9)
    for r in [q for q in R59 if q['stamp'].startswith(day)]:
        m = C.MNAME[r['stamp']]; R = r['R']
        for a, b, _ in r['laps']:
            ax.plot(R['x'][a:b], R['y'][a:b], c=COL[m], lw=0.5, alpha=0.3, ls=LS[r['stamp']])
        a, b, l = min(r['laps'], key=lambda q: q[2])
        ax.plot(R['x'][a:b], R['y'][a:b], c=COL[m], lw=1.8, ls=LS[r['stamp']], label=f"{m} {r['stamp']} 최고 {l:.2f} s · 벽 침범 {100*r['wall_frac']:.0f}% · 최대 {100*r['wall_max']:.0f} cm")
        for s_, n_, ins in r['ev_pos']:
            i = int(np.argmin(np.abs(T['s'] - s_))); hh = T['h'][i]
            ax.plot(T['x'][i] - n_ * np.sin(hh), T['y'][i] + n_ * np.cos(hh), 'x', c=COL[m], ms=8, mew=2, zorder=5)
    ax.set_title(f'{day[:2]}-{day[2:]}', fontsize=11); ax.legend(loc='upper right', fontsize=7.5, framealpha=0.9); ax.set_xticks([]); ax.set_yticks([])
fig.suptitle('궤적 (가는 선 = 유효 랩, 굵은 선 = 최고 랩, 점선 = mocap 범위 (12-01), × = mocap 무효 정지 위치)', fontsize=11)
fig.tight_layout(); fig.savefig(f'{OUT}/trajectory_overlay.png', dpi=110); plt.close(fig)

# 3. 속도·n 프로파일 (12-08 + 12-04)
fig, axs = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
edges = np.arange(0, T['L'] + 0.1, 0.1)
for r in R59:
    m = C.MNAME[r['stamp']]; R = r['R']
    idx = np.concatenate([np.arange(a, b) for a, b, _ in r['laps']])
    bi = np.digitize(R['s'][idx], edges) - 1
    for ax, key in zip(axs, ('v', 'n')):
        mv = np.array([R[key][idx][bi == i].mean() if (bi == i).any() else np.nan for i in range(len(edges) - 1)])
        ax.plot(edges[:-1] + 0.05, mv, c=COL[m], lw=1.6 if r['stamp'].startswith('1208') else 0.9,
                ls=LS[r['stamp']], alpha=1 if r['stamp'].startswith('1208') else 0.5, label=f"{m} {r['stamp']}")
for ax in axs:
    ax.fill_between(T['s'], 0, 1, where=np.abs(T['k']) > 0.9, transform=ax.get_xaxis_transform(), color='#f1c40f', alpha=0.2, lw=0)
    ax.grid(alpha=0.25)
axs[0].set_ylabel('vx (바퀴) [m/s]'); axs[1].set_ylabel('n (앞축, + 왼쪽) [m]')
axs[1].plot(T['s'], -(T['wr'] - rv.CAR_W / 2), c='r', lw=0.8, ls='--', label='오른쪽 벽 − 반폭')
axs[1].plot(T['s'], (T['wl'] - rv.CAR_W / 2), c='r', lw=0.8, ls='--')
axs[0].legend(fontsize=8, ncol=2); axs[1].legend(fontsize=8, ncol=3, loc='lower right')
axs[1].set_xlabel('s [m] (노란 띠 = |κ| > 0.9)'); axs[0].set_xlim(0, T['L'])
fig.suptitle('랩 평균 속도·횡위치 (굵은 선 = 12-08, 옅은 선 = 12-04)', fontsize=11)
fig.tight_layout(); fig.savefig(f'{OUT}/speed_n_vs_s.png', dpi=110); plt.close(fig)

# 4. 첫 코너 계획 vs 실제
from q2 import RUNS as _R
RUNS = {k: f'{v} ({k})' for k, v in _R.items()}
C3 = {'132235': '#7fb3e0', '132446': '#e67e22', '132632': '#1f77b4', '140543': '#08519c', '140921': '#6baed6', '140722': '#2ca02c'}
fig, axs = plt.subplots(2, 2, figsize=(14, 9.5))
S = {}
for st in RUNS:
    s, _ = load(st)
    S[st] = s[(s.sm > -1.0) & (s.sm < 2.5) & s.valid & (s.vx_kf0 > 1.0) & ~s.near_col]
ax = axs[0, 0]; w = 0.8 / len(RUNS)
for j, st in enumerate(RUNS):
    q = S[st]; v = [100 * (q[f'n{k}'] - q[f'n_act{k}']).mean() for k in (10, 20, 30)]
    ax.bar(np.arange(3) + (j - (len(RUNS) - 1) / 2) * w, v, w, color=C3[st], label=RUNS[st])
ax.set_xticks(range(3)); ax.set_xticklabels(['0.33 s 뒤', '0.66 s 뒤', '1.0 s 뒤'])
ax.set_ylabel('계획 n − 실제 n [cm] (+ = 계획이 안쪽 = 낙관)'); ax.legend(fontsize=8); ax.grid(alpha=0.25, axis='y')
ax.set_title('① 첫 코너 진입 (s −1 ~ 2.5) 계획 낙관', fontsize=10)
ax = axs[0, 1]
q2b = pd.read_pickle('q2b.pkl'); g = q2b[q2b.entry]
ks = np.array([0, 10, 20, 30]) * DT
for key, c0, cst in (('Dyf', '#1f77b4', 1.2219), ('Dyr', '#2ca02c', 1.6569)):
    for lab, ls in (('계획 P (재연)', '-'), ('실제 P (그 뒤 실제 ws·δ)', '--'), ('지금 값 유지 P', ':')):
        ax.plot(ks, [g[f'{lab}|{key}{k}'].mean() for k in (0, 10, 20, 30)], c=c0, ls=ls, marker='o', ms=4,
                label=f'M_1203 {key} — {lab}')
    ax.axhline(cst, c=c0, lw=1, alpha=0.5); ax.text(1.0, cst + 0.01, f'상수 {key} {cst}', ha='right', fontsize=8, color=c0)
ax.set_xlabel('MPC 스테이지 시각 [s]'); ax.set_ylabel('횡 정점 계수 Dy'); ax.grid(alpha=0.25); ax.legend(fontsize=7, loc='lower center')
ax.set_title('② HyperPM 파라미터의 스테이지 모양 (코너 진입 593 풀이 평균)\n'
             'P (계획 입력) 를 바꿔도 0.003 이하로 같음 → 계획 입력 고리 (a) 아님', fontsize=10)
ax = axs[1, 0]
lab = ['조향 계획 δ(0.33s)', '조향 실제 δ(0.33s)', 'ay 계획', 'ay 실제', '진입 vx']
for j, st in enumerate(RUNS):
    q = S[st]
    v = [q.d10.mean() * 10, q.dl_act10.mean() * 10, (q.r10 * q.vx10).mean(), (q.r_act10 * q.vx_act10).mean(), q.vx_kf0.mean()]
    ax.bar(np.arange(5) + (j - (len(RUNS) - 1) / 2) * w, v, w, color=C3[st], label=RUNS[st])
ax.set_xticks(range(5)); ax.set_xticklabels(['조향 계획\nδ₁₀ ×10 [rad]', '조향 실제\nδ(t+0.33) ×10', 'ay 계획\n[m/s²]', 'ay 실제\n[m/s²]', '진입 속도\n[m/s]'], fontsize=8.5)
ax.grid(alpha=0.25, axis='y'); ax.legend(fontsize=8)
ax.set_title('③ 조향은 계획만큼 들어갔다 (액추에이터 (c) 아님). HyperPM 은 계획 ay > 실제, 상수는 맞다', fontsize=10)
ax = axs[1, 1]
for st in RUNS:
    q = S[st]
    ax.scatter(q.vx_kf0, 100 * (q.n10 - q.n_act10), s=6, alpha=0.5, color=C3[st], label=RUNS[st])
ax.set_xlabel('진입 속도 (mocap KF) [m/s]'); ax.set_ylabel('0.33 s 뒤 계획 n − 실제 n [cm]'); ax.grid(alpha=0.25); ax.legend(fontsize=8)
ax.set_title('④ 같은 속도에서도 M 의 낙관이 크다 → 속도만의 문제 아님', fontsize=10)
fig.suptitle('12-08 첫 코너 "계획은 안쪽, 실제는 바깥" 분해 (solve_stats 61 열)', fontsize=12)
fig.tight_layout(); fig.savefig(f'{OUT}/first_corner_plan_vs_actual.png', dpi=110); plt.close(fig)

# 5. 바퀴 vx 붕괴 예
d = pd.read_csv('data/drive_20261208_132235_hpm_v59.csv'); d = d[np.isfinite(d.stamp)]
_, ev = C.read_hmpc('data/logs/20261208_132235_hmpc.log')
t0 = d.stamp[d.cmd_speed.notna()].iloc[0]
col = d.cmd_speed.notna() & (d.kf_vx > 1.5) & (d.vx_kf < 0.3)
e0 = d.stamp[col].iloc[0]
w = d[(d.stamp > e0 - 1.5) & (d.stamp < e0 + 1.5)]
fig, axs = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
tt = w.stamp - t0
axs[0].plot(tt, w.kf_vx, c='k', lw=1.5, label='mocap KF vx (실제)')
axs[0].plot(tt, w.vx_kf, c='#c0392b', lw=1.5, label='바퀴 vx (MPC 상태)')
axs[0].plot(tt, w.cmd_speed, c='#7f8c8d', lw=1, ls='--', label='명령 속도')
for t, k in ev:
    if e0 - 1.5 < t < e0 + 1.5:
        for a in axs: a.axvline(t - t0, c='#8e44ad', lw=1, ls=':')
        axs[0].text(t - t0, 5.2, {'mocap': 'mocap 무효 → 정지', 'manual': '수동', 'status': '비정상 해'}.get(k, k), color='#8e44ad', fontsize=8, rotation=90, va='top')
axs[0].set_ylabel('m/s'); axs[0].legend(fontsize=8, loc='upper right'); axs[0].grid(alpha=0.25)
axs[1].plot(tt, w.duty_cycle, c='#2c3e50', label='duty'); axs[1].axhline(0, c='k', lw=0.5)
ax2 = axs[1].twinx(); ax2.plot(tt, w.motor_iq, c='#16a085', lw=0.8, alpha=0.7, label='iq [A]'); ax2.set_ylabel('iq [A]')
axs[1].set_ylabel('duty'); axs[1].set_xlabel(f'자율 시작 뒤 시각 [s]'); axs[1].grid(alpha=0.25); axs[1].legend(fontsize=8, loc='lower left')
fig.suptitle('12-08 132235 의 바퀴 vx 붕괴 예: mocap 무효 정지 → 급제동 (duty < 0) → 바퀴 vx 0 (실제 차는 2 m/s 넘게 미끄러짐)', fontsize=10.5)
fig.tight_layout(); fig.savefig(f'{OUT}/vx_collapse_example.png', dpi=110); plt.close(fig)
print('그림 끝', os.listdir(OUT))
