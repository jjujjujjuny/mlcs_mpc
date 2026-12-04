"""12-04 wide3 실차 ↔ 폐루프 시뮬 비교: 표 (summary.csv) + 그림 4 장."""
import os, glob, math, importlib.util
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib import font_manager as fm

S = os.path.dirname(os.path.abspath(__file__)); OUT = f'{S}/figs'; os.makedirs(OUT, exist_ok=True)
REPO = '/home/user/Desktop/hypermpc/mlcs_mpc'
_sp = importlib.util.spec_from_file_location('hc', f'{REPO}/src/mlcs_mpc/mlcs_mpc/hmpc_core.py')
hc = importlib.util.module_from_spec(_sp); _sp.loader.exec_module(hc)
TR = hc.Track(f'{REPO}/lab_map/data/tracks/megalab_wide3/prep_megalab_wide3.csv'); LEN = TR.length
L, LR, WM = 0.33, 0.1537, 0.15; DCG = LR - L
SB = np.linspace(0, LEN, 286)[:-1]
have = {f.name for f in fm.fontManager.ttflist}
for c in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans CJK JP'):
    if c in have: plt.rcParams['font.family'] = [c, 'DejaVu Sans']; break
plt.rcParams['axes.unicode_minus'] = False

RUNS = {'con_v59': ('141845', '상수 (H45) v5.9'), 'M_v59': ('142046', 'HyperPM M_1203 v5.9'),
        'N_v59': ('141638', 'HyperPM N_1204 v5.9'), 'N_v30': ('141314', 'HyperPM N_1204 v3.0')}
VAR = {'Nc_1204s': '차 N_const + 로우레벨 12-04 (비율 1.05)', 'Nc_1204': '차 N_const + 로우레벨 12-04', 'H45_1204': '차 H45 + 로우레벨 12-04',
       'Nc_1126': '차 N_const + 로우레벨 11-26', 'H45_1126': '차 H45 + 로우레벨 11-26',
       'Nc_none': '차 N_const, 로우레벨 없음', 'H45_none': '차 H45, 로우레벨 없음'}


def prep(t, x, y, yaw, v, cmd):
    """앞축 pose → CoG frenet, 10 ms 격자."""
    tt = np.arange(t[0], t[-1], 0.01)
    yw = np.interp(tt, t, np.unwrap(yaw)); X = np.interp(tt, t, x); Y = np.interp(tt, t, y)
    cx, cy = X + DCG * np.cos(yw), Y + DCG * np.sin(yw)
    TR.reset(); f = np.array([TR.frenet(a, b, c)[:3] for a, b, c in zip(cx, cy, yw)])
    s = np.unwrap(f[:, 0], period=LEN) if hasattr(np, 'unwrap') else f[:, 0]
    q = np.mod(s, LEN); lo, hi = TR.bounds_at(q, WM); kap = TR.kappa_at(q)
    n = f[:, 1]
    out = np.where(kap > 0, lo - n, n - hi)          # 바깥쪽으로 MPC 경계 (벽 − 0.15, CoG) 넘은 양
    return dict(t=tt, s=s, q=q, n=n, mu=f[:, 2], v=np.interp(tt, t, v), cmd=np.interp(tt, t, cmd), X=X, Y=Y, out=out)


def laps(d):
    m0, m1 = np.ceil(d['s'][0] / LEN), np.floor(d['s'][-1] / LEN)
    idx = [int(np.searchsorted(d['s'], m * LEN)) for m in np.arange(m0, m1 + 1)]
    res = []
    for a, b in zip(idx[:-1], idx[1:]):
        if a == 0 or b >= len(d['t']) - 1: continue
        if d['v'][a:b].min() < 0.5 or np.diff(d['t'][a:b]).max() > 0.05: continue
        if d['t'][b] - d['t'][a] > 12: continue
        res.append((a, b))
    return res


def real(rid):
    f = glob.glob(f'{S}/../w3/data/drive_20261204_{rid}_*.csv')[0]
    q = pd.read_csv(f); q = q[q.cmd_speed.notna() & (q.cmd_speed > 0) & np.isfinite(q.x)]
    # 자율 구간이 끊긴 곳 (정지·수동) 은 따로 이어 붙이지 않게 조각별로
    t = q.time.values; cut = np.where(np.diff(t) > 0.2)[0] + 1
    segs = []
    for part in np.split(np.arange(len(q)), cut):
        if len(part) < 300: continue
        r = q.iloc[part]
        d = prep(r.time.values, r.x.values, r.y.values, r.yaw.values, r.vx_kf.values, r.cmd_speed.values)
        segs += [(d, a, b) for a, b in laps(d)]
    return segs


def sim(name):
    q = pd.read_csv(f'{S}/out/{name}.csv')
    d = prep(q.time.values, q.x.values, q.y.values, q.yaw.values, q.vx_kf.values, q.cmd_speed.values)
    return [(d, a, b) for a, b in laps(d)], int((q.status != 0).sum())


def prof(d, a, b, k):
    return np.interp(SB, d['q'][a:b] if d['q'][a] < d['q'][b - 1] else d['s'][a:b] - d['s'][a], d[k][a:b])


def P(d, a, b, k):
    s = d['s'][a:b] - LEN * np.floor(d['s'][a] / LEN + 1e-9)
    return np.interp(SB, s, d[k][a:b])


def stats(Ls):
    lt = np.array([d['t'][b] - d['t'][a] for d, a, b in Ls])
    cat = lambda k: np.concatenate([d[k][a:b] for d, a, b in Ls])
    n, out, v = cat('n'), cat('out'), cat('v')
    V = np.array([P(d, a, b, 'v') for d, a, b in Ls]); Nn = np.array([P(d, a, b, 'n') for d, a, b in Ls])
    O = np.array([d['out'][a:b].max() for d, a, b in Ls])
    return dict(k=len(lt), lt=lt, vmax=np.mean([d['v'][a:b].max() for d, a, b in Ls]), nm=n.mean() * 100,
                nr=np.sqrt((n ** 2).mean()) * 100, outpct=(out > 0).mean() * 100, outmax=O.max() * 100,
                outlap=np.median(O) * 100, V=V, N=Nn)


rms = lambda a, b: float(np.sqrt(np.mean((a - b) ** 2)))
rows, ST = [], {}
for key, (rid, lab) in RUNS.items():
    r = stats(real(rid)); ST[(key, 'real')] = r
    Vr, Nr = r['V'].mean(0), r['N'].mean(0)
    sv = np.mean([rms(r['V'][i], np.delete(r['V'], i, 0).mean(0)) for i in range(r['k'])])
    sn = np.mean([rms(r['N'][i], np.delete(r['N'], i, 0).mean(0)) for i in range(r['k'])]) * 100
    base = dict(조건=lab, 모델=None)
    rows.append(dict(조건=lab, 출처='실차', 랩수=r['k'], 랩중앙=np.median(r['lt']), 최고랩=r['lt'].min(), 랩최대=r['lt'].max(),
                     최고속=r['vmax'], n평균cm=r['nm'], n_rms_cm=r['nr'], 경계밖pct=r['outpct'], 랩당최대넘음cm=r['outlap'],
                     최대넘음cm=r['outmax'], v_RMSE=sv, n_RMSE_cm=sn, 비정상해=0))
    for vk, vl in VAR.items():
        nm = f'{key}_{vk}'
        if not os.path.exists(f'{S}/out/{nm}.csv'): continue
        Ls, nb = sim(nm)
        if not Ls: continue
        x = stats(Ls); ST[(key, vk)] = x
        rows.append(dict(조건=lab, 출처='시뮬 ' + vl, 랩수=x['k'], 랩중앙=np.median(x['lt']), 최고랩=x['lt'].min(), 랩최대=x['lt'].max(),
                         최고속=x['vmax'], n평균cm=x['nm'], n_rms_cm=x['nr'], 경계밖pct=x['outpct'], 랩당최대넘음cm=x['outlap'],
                         최대넘음cm=x['outmax'], v_RMSE=rms(x['V'].mean(0), Vr), n_RMSE_cm=rms(x['N'].mean(0), Nr) * 100, 비정상해=nb))
T = pd.DataFrame(rows)
T['랩오차pct'] = np.nan
for lab in T.조건.unique():
    m = T.조건 == lab; ref = T[m & (T.출처 == '실차')].랩중앙.iloc[0]
    T.loc[m, '랩오차pct'] = (T[m].랩중앙 / ref - 1) * 100
pd.set_option('display.width', 250); pd.set_option('display.max_columns', 30)
print(T.round(2).to_string(index=False))
T.round(3).to_csv(f'{OUT}/summary.csv', index=False)
np.save(f'{S}/stats.npy', {f'{a}|{b}': v for (a, b), v in ST.items()}, allow_pickle=True)

# ── 그림 1: 궤적 겹침 (실차 vs 최신 트윈) ─────────────────────
def walls(ax):
    for w, sg in ((TR.w_left if hasattr(TR, 'w_left') else None, 1), (None, -1)):
        pass
    import sys
    sys.path.insert(0, f'{REPO}/tools'); import run_viz as rv
    T_ = rv.load_track('megalab_wide3')
    for w in (T_['wl'], -T_['wr']):
        x, y = rv.offset(T_, w); ax.plot(x, y, c='0.25', lw=1.4)
    x, y = rv.offset(T_, 0 * T_['wl']); ax.plot(x, y, ':', c='0.6', lw=0.8)
    ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])


def draw_laps(ax, key, src, c, lw, lab, nmax=6):
    if src == 'real':
        Ls = real(RUNS[key][0])
    else:
        Ls = sim(f'{key}_{src}')[0]
    for j, (d, a, b) in enumerate(Ls[:nmax]):
        ax.plot(d['X'][a:b], d['Y'][a:b], c=c, lw=lw, alpha=0.7, label=lab if j == 0 else None)


fig, axs = plt.subplots(1, 4, figsize=(20, 6.2))
for ax, key in zip(axs, RUNS):
    walls(ax)
    draw_laps(ax, key, 'real', 'k', 1.3, '실차 (mocap 앞축)')
    draw_laps(ax, key, 'Nc_1204', 'tab:red', 1.1, '시뮬 (N_const + 로우레벨 12-04)')
    r, s = ST[(key, 'real')], ST.get((key, 'Nc_1204'))
    ax.set_title(f'{RUNS[key][1]}\n랩 실차 {np.median(r["lt"]):.2f} s · 시뮬 {np.median(s["lt"]):.2f} s', fontsize=11)
axs[0].legend(loc='lower left', fontsize=9)
fig.suptitle('12-04 megalab_wide3 — 실차 궤적 vs 폐루프 시뮬 (젯슨 MPC 워커 그대로 + v2 ODE 차), 랩 6 개씩', fontsize=13)
fig.tight_layout(rect=(0, 0, 1, 0.93)); fig.savefig(f'{OUT}/traj_real_vs_sim.png', dpi=130); plt.close(fig)

# ── 그림 2: v(s), n(s) ─────────────────────────────────────
fig, axs = plt.subplots(2, 4, figsize=(22, 8), sharex=True)
cols = {'Nc_1204': 'tab:red', 'Nc_1204s': 'tab:purple', 'H45_1204': 'tab:orange', 'Nc_none': 'tab:blue', 'Nc_1126': 'tab:green'}
for j, key in enumerate(RUNS):
    r = ST[(key, 'real')]
    for i, (k, sc, u) in enumerate((('V', 1, 'v [m/s]'), ('N', 100, 'n (CoG) [cm]'))):
        ax = axs[i, j]; m, sd = r[k].mean(0) * sc, r[k].std(0) * sc
        ax.fill_between(SB, m - sd, m + sd, color='0.8'); ax.plot(SB, m, 'k', lw=2, label=f'실차 평균±표준편차 ({r["k"]} 랩)')
        for vk, c in cols.items():
            if (key, vk) in ST: ax.plot(SB, ST[(key, vk)][k].mean(0) * sc, c=c, lw=1.3, label='시뮬 ' + VAR[vk])
        if k == 'N':
            lo, hi = TR.bounds_at(SB, WM); ax.plot(SB, lo * 100, '--', c='0.4', lw=0.8); ax.plot(SB, hi * 100, '--', c='0.4', lw=0.8)
            ax.set_xlabel('s [m]')
        ax.set_ylabel(u); ax.grid(alpha=0.3)
        if i == 0: ax.set_title(RUNS[key][1])
axs[0, 0].legend(fontsize=8, loc='lower left')
fig.suptitle('속도·횡오차 프로파일 (점선 = MPC 경계: 벽 − 0.15 m)', fontsize=13)
fig.tight_layout(); fig.savefig(f'{OUT}/profile_v_n.png', dpi=120); plt.close(fig)

# ── 그림 3: 랩타임 분포 (실차 vs 시뮬, 제어기별) ─────────────
fig, ax = plt.subplots(figsize=(13, 5.5))
pos, lab, data, colr = [], [], [], []
for j, key in enumerate(RUNS):
    for i, (src, c) in enumerate((('real', '0.3'), ('Nc_1204', 'tab:red'), ('Nc_1204s', 'tab:purple'), ('H45_1204', 'tab:orange'), ('Nc_none', 'tab:blue'))):
        if (key, src) not in ST: continue
        data.append(ST[(key, src)]['lt']); pos.append(j * 6 + i); colr.append(c)
bp = ax.boxplot(data, positions=pos, widths=0.8, patch_artist=True, showfliers=True)
for p_, c in zip(bp['boxes'], colr): p_.set_facecolor(c); p_.set_alpha(0.6)
ax.set_xticks([j * 6 + 2 for j in range(4)]); ax.set_xticklabels([RUNS[k][1] for k in RUNS])
from matplotlib.patches import Patch
ax.legend([Patch(color=c, alpha=0.6) for c in ('0.3', 'tab:red', 'tab:purple', 'tab:orange', 'tab:blue')],
          ['실차', '시뮬 N_const + 로우레벨 12-04', '시뮬 〃 + 땅 위 비율 1.05', '시뮬 H45 + 로우레벨 12-04', '시뮬 N_const, 로우레벨 없음'], fontsize=9)
ax.set_ylabel('랩타임 [s] (출발 랩 제외)'); ax.grid(alpha=0.3, axis='y')
ax.set_title('랩타임 (H45·N_1204 v5.9 의 H45 차 시뮬은 저속 코너 교착으로 랩 없음)')
fig.tight_layout(); fig.savefig(f'{OUT}/laptime_box.png', dpi=130); plt.close(fig)

# ── 그림 4: 로우레벨·상수 모델 변화의 효과 (상수·M_1203 v5.9) ──
fig, axs = plt.subplots(1, 3, figsize=(17, 4.8))
order = ['H45_none', 'Nc_none', 'H45_1126', 'Nc_1126', 'H45_1204', 'Nc_1204']
for ax, (met, ttl) in zip(axs, (('랩오차pct', '랩 중앙 오차 vs 실차 [%]'), ('v_RMSE', 'v(s) RMSE vs 실차 평균 [m/s]'),
                                ('n_RMSE_cm', 'n(s) RMSE vs 실차 평균 [cm]'))):
    for j, key in enumerate(('con_v59', 'M_v59')):
        lab = RUNS[key][1]
        vals = [T[(T.조건 == lab) & (T.출처 == '시뮬 ' + VAR[o])][met].values for o in order]
        vals = [v[0] if len(v) else np.nan for v in vals]
        ax.bar(np.arange(6) + j * 0.4 - 0.2, vals, 0.4, label=lab)
        if met != '랩오차pct':
            ref = T[(T.조건 == lab) & (T.출처 == '실차')][met].iloc[0]
            ax.axhline(ref, color=f'C{j}', ls='--', lw=1, label=f'{lab} 실차 랩끼리 흔들림')
    ax.axhline(0, c='k', lw=0.6)
    ax.set_xticks(range(6)); ax.set_xticklabels([o.replace('_', '\n') for o in order], fontsize=9)
    ax.set_title(ttl); ax.grid(alpha=0.3, axis='y')
axs[0].legend(fontsize=8)
fig.suptitle('시뮬 차 설정별 일치도 — 상수 모델 (H45 → N_const) · 로우레벨 (없음 / 11-26 / 12-04)', fontsize=12)
fig.tight_layout(); fig.savefig(f'{OUT}/ablation_lowlevel_const.png', dpi=130); plt.close(fig)
print('그림 끝')
