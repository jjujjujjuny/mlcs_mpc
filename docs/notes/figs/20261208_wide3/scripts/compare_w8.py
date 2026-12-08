#!/usr/bin/env python3
"""
compare_runs.py — 12-03 실차 HyperPM (Jp_lobby.npz 시변 파라미터) vs 상수 파라미터 MPC 비교

  python3 tools/compare_runs.py [--data ~/mlcs_data] [--out docs/notes/figs/20261203_hpm_vs_const]

★ 파일 태그 (mocap / con_v30 / hpm_v40 ...) 가 실제 조건과 다르다. 아래 RUNS 표가 진짜 조건이며
  (워커 로그 헤더 2·3 번째 줄 = 모델·v_max·트랙), 스크립트가 워커 헤더와 hmpc 로그 ('★ HyperPM 시변' /
  '동역학: 상수 파라미터') 로 다시 확인하고 다르면 멈춘다.

랩: run_viz.load_run (자율 중 s 가 끝 → 처음 넘을 때, 3~30 s) 에서
  - 플라잉 랩만: 랩 시작 앞 1 s 동안 vx_kf 가 0.5 m/s 아래로 떨어진 적이 있으면 (정지 출발·재출발) 뺀다
  - mocap 끊김 랩: hmpc 로그 '정지: mocap 무효' (pose 가 100 ms 넘게 그대로) 가 랩 안에 있으면 빼고 따로 센다
  - 기타 중단 랩: 솔버 고장 · 교착 (후진 탈출) · 비정상 해 버림 · 수동 조종 이 랩 안에 있으면 빼고 따로 센다
지표:
  - solve: 자율 구간에서 cmd_recv 가 바뀐 행 = 한 번의 풀이 (CSV solve_ms 는 다음 풀이까지 값이 유지됨)
  - 벽 침범: 앞축 중심을 중앙선에 투영한 n 이 w_left − 반폭 (0.135) 보다 왼쪽, 또는 −(w_right − 반폭) 보다
    오른쪽인 행의 비율 · 최대 깊이 (유효 랩만). 차 모서리가 아니라 앞축 중심 + 반폭 근사.
  - 횡오차 = |n| (중앙선 기준) 평균 · p95
  - HyperPM 쓴 비율 · 추론 ms = 워커 로그 'HyperPM 300회: 평균 x ms, 쓴 비율 y' 의 평균 (마지막 값도)
"""
import argparse
import csv
import os
import re
import sys
from datetime import datetime

import json

import numpy as np
from matplotlib.path import Path

sys.path.insert(0, '/home/user/Desktop/hypermpc/mlcs_mpc/tools')
import run_viz as rv  # noqa: E402
from run_viz import plt  # noqa: E402  (Agg 백엔드 설정된 것)

ROOT = rv.ROOT
HALF_W = rv.CAR_W / 2          # 0.135
DEADLINE_MS = 33.0
BOUNDARY = os.path.join(ROOT, 'lab_map/data/boundary/mocap_20261201.json')   # 12-01 잰 mocap 범위 (앞축)


def mocap_poly():
    return np.array([[q['x'], q['y']] for q in json.load(open(BOUNDARY))['boundary']['vertices']])

# (시각, 파일 태그, 실제 모델, v_max, 트랙)  — 태그 ≠ 조건!
# 12-08: 12-04 run 과 12-08 run 을 같이 본다. 시각 앞에 날짜를 붙여 구분 (예 '1208_132235')
RUNS = [
    ('1204_141314', 'hpm_v30', 'HPM',   3.0, 'megalab_wide3'),
    ('1204_141638', 'hpm_v59', 'HPM',   5.9, 'megalab_wide3'),
    ('1204_141845', 'con_v59', 'CONST', 5.9, 'megalab_wide3'),
    ('1204_142046', 'hpm_v59', 'HPM',   5.9, 'megalab_wide3'),
    ('1208_132235', 'hpm_v59', 'HPM',   5.9, 'megalab_wide3'),
    ('1208_132446', 'con_v59', 'CONST', 5.9, 'megalab_wide3'),
    ('1208_132632', 'hpm_v59', 'HPM',   5.9, 'megalab_wide3'),
    ('1208_140543', 'con_v59', 'HPM',   5.9, 'megalab_wide3'),   # ★ 태그 con 이지만 M_1203 (워커 헤더)
    ('1208_140722', 'hpm_v59', 'HPM',   5.9, 'megalab_wide3'),   # N_1204
    ('1208_140921', 'hpm_v59', 'HPM',   5.9, 'megalab_wide3'),   # M_1203
]
MNAME = {'1204_141314': 'N_1204', '1204_141638': 'N_1204', '1204_141845': '상수', '1204_142046': 'M_1203',
         '1208_132235': 'M_1203', '1208_132446': '상수', '1208_132632': 'M_1203',
         '1208_140543': 'M_1203', '1208_140722': 'N_1204', '1208_140921': 'M_1203'}
NAME = {'HPM': 'HyperPM', 'CONST': '상수'}
COL = {'HPM': '#1f77b4', 'CONST': '#e67e22'}
CONDS = [('megalab_wide3', 3.0), ('megalab_wide3', 5.9)]
TRK_SHORT = {'megalab_wide3': 'wide3'}

RE_ROS = re.compile(r'\[hmpc_node\]: ')
RE_STAMP = re.compile(r'\[(\d{9,}\.\d+)\] \[hmpc_node\]: (.*)')


# ───────────────────────── 로그 읽기 ─────────────────────────
def read_worker(path):
    lines = open(path, encoding='utf-8', errors='replace').read().splitlines()
    head = '\n'.join(lines[:3])
    model = 'HPM' if '# 모델 HyperPM' in head else ('CONST' if '# 모델 상수' in head else '?')
    m = re.search(r'v_max ([\d.]+)\s+트랙 (\S+)', head)
    ms, ratio = [], []
    for ln in lines:
        q = re.search(r'HyperPM 300회: 평균 ([\d.]+) ms, 쓴 비율 ([\d.]+)', ln)
        if q:
            ms.append(float(q.group(1)))
            ratio.append(float(q.group(2)))
    txt = '\n'.join(lines)
    return dict(model=model, vmax=float(m.group(1)), track=m.group(2), inf_ms=ms, ratio=ratio,
                qp_err=txt.count('QP solver returned error'), resolve=txt.count('재시작 다시 풀기'),
                starts=txt.count('비용 q_n'))


def read_hmpc(path):
    ev = []          # (stamp, 종류)
    model = '?'
    for ln in open(path, encoding='utf-8', errors='replace'):
        if '★ HyperPM 시변' in ln:
            model = 'HPM'
        elif '동역학: 상수 파라미터' in ln:
            model = 'CONST'
        m = RE_STAMP.search(ln)
        if not m:
            continue
        t, msg = float(m.group(1)), m.group(2)
        if msg.startswith('정지: mocap 무효'):
            ev.append((t, 'mocap'))
        elif msg.startswith('✗ 솔버 고장'):
            ev.append((t, 'fault'))
        elif msg.startswith('비정상 해 버림'):
            ev.append((t, 'status'))
        elif msg.startswith('교착'):
            ev.append((t, 'stuck'))
        elif msg.startswith('정지: 수동 조종'):
            ev.append((t, 'manual'))
    return model, ev


# ───────────────────────── 한 run 분석 ─────────────────────────
def analyse(data, stamp, tag, model, vmax, track, tracks):
    T = tracks[track]
    day, hms = '2026' + stamp[:4], stamp[5:]
    csvp = os.path.join(data, f'drive_{day}_{hms}_{tag}.csv')
    W = read_worker(os.path.join(data, 'logs', f'{day}_{hms}_{tag}_worker.log'))
    hm, ev = read_hmpc(os.path.join(data, 'logs', f'{day}_{hms}_hmpc.log'))
    if (W['model'], W['vmax'], W['track']) != (model, vmax, track) or hm != model:
        sys.exit(f'✗ {stamp}: 조건 불일치 — 표 {model} {vmax} {track} / 워커 {W["model"]} {W["vmax"]} '
                 f'{W["track"]} / hmpc {hm}')
    R = rv.load_run(csvp, T)
    d = np.genfromtxt(csvp, delimiter=',', names=True)
    st = d['stamp']
    v = d['vx_kf']

    auto0 = ~np.isnan(d['cmd_speed'])
    col = auto0 & (d['kf_vx'] > 1.5) & (v < 0.3)
    ct = st[col]
    ev_col = ct[np.r_[True, np.diff(ct) > 0.5]] if len(ct) else ct      # 붕괴 사건 시각
    good, n_mocap, n_other, n_stand = [], 0, 0, 0
    lap_col = []
    for a, b, lt in R['laps']:
        t0, t1 = st[a], st[b]
        kinds = {k for t, k in ev if t0 - 0.2 <= t <= t1 + 0.2}
        pre = (st >= t0 - 1.0) & (st <= t0)
        if 'mocap' in kinds:
            n_mocap += 1
        elif kinds & {'fault', 'stuck', 'status', 'manual'}:
            n_other += 1
        elif v[pre].min() < 0.5:
            n_stand += 1
        else:
            good.append((a, b, lt))
            lap_col.append(int(((ev_col >= t0) & (ev_col < t1)).sum()))

    lt = np.array([l for _, _, l in good])
    idx = np.concatenate([np.arange(a, b) for a, b, _ in good]) if good else np.array([], int)
    s_, n_ = R['s'][idx], R['n'][idx]
    si = np.clip(np.round(s_ / 0.05).astype(int), 0, len(T['s']) - 1)
    over_l = n_ - (T['wl'][si] - HALF_W)
    over_r = -n_ - (T['wr'][si] - HALF_W)
    over = np.maximum(over_l, over_r)

    # solve: 자율 중 cmd_recv 가 바뀐 행
    auto = ~np.isnan(d['cmd_speed'])
    cr = d['cmd_recv']
    new = np.r_[True, np.diff(cr) != 0] & auto & ~np.isnan(d['solve_ms'])
    sv = d['solve_ms'][new]

    # mocap 범위 밖: 자율 · 움직이는 (vx > 0.5) 행 중 12-01 측정 범위 밖 비율, mocap 무효 사건 위치 (s, n)
    P = Path(mocap_poly())
    mv = auto & (v > 0.5)
    out_frac = float((~P.contains_points(np.c_[d['x'][mv], d['y'][mv]])).mean())
    ev_pos = []
    for t, k in ev:
        if k == 'mocap':
            i = min(np.searchsorted(st, t - 0.15), len(st) - 1)     # pose 가 멈추기 시작한 무렵
            ev_pos.append((float(R['s'][i]), float(R['n'][i]), bool(P.contains_point((d['x'][i], d['y'][i])))))

    cnt = {k: sum(1 for _, kk in ev if kk == k) for k in ('mocap', 'fault', 'status', 'stuck')}
    return dict(stamp=stamp, tag=tag, model=model, vmax=vmax, track=track, R=R, T=T, laps=good,
                lt=lt, n_mocap=n_mocap, n_other=n_other, n_stand=n_stand,
                vpeak=float(v[idx].max()) if len(idx) else np.nan,
                vmean=float(v[idx].mean()) if len(idx) else np.nan,
                solve=sv, wall_frac=float((over > 0).mean()) if len(idx) else np.nan,
                wall_max=float(max(over.max(), 0.0)) if len(idx) else np.nan,
                lat_mean=float(np.abs(n_).mean()) if len(idx) else np.nan,
                lat_p95=float(np.percentile(np.abs(n_), 95)) if len(idx) else np.nan,
                ev=cnt, W=W, out_frac=out_frac, ev_pos=ev_pos, lap_col=np.array(lap_col, int),
                n_col=len(ev_col), n_col_rows=int(col.sum()))


# ───────────────────────── 표 ─────────────────────────
def fmt(x, f='{:.2f}'):
    return '—' if x is None or (isinstance(x, float) and np.isnan(x)) else f.format(x)


def table(res):
    hdr = ['시각', '파일 태그', '모델', 'v_max', '트랙', '유효 랩', 'mocap 끊김 랩', '기타 중단 랩',
           '최고 랩 s', '평균±SD s', '최고 속도', '평균 속도',
           'mocap 무효', '솔버 고장', '비정상 해 (status≠0)', 'QP 오류 (워커)', '워커 재시작', '교착',
           'solve p50', 'p95', '최대', '>33 ms %',
           '벽 침범 %', '최대 깊이 cm', 'mocap 범위 밖 %', '횡오차 평균 cm', 'p95 cm', 'HyperPM 비율 (평균/마지막)', '추론 ms']
    rows = []
    for r in res:
        sv = r['solve']
        W = r['W']
        lt = r['lt']
        rows.append([
            r['stamp'], r['tag'], MNAME[r['stamp']], f'{r["vmax"]:.1f}', TRK_SHORT[r['track']],
            str(len(lt)), str(r['n_mocap']), str(r['n_other']),
            fmt(lt.min() if len(lt) else np.nan), (f'{lt.mean():.2f}±{lt.std(ddof=1):.2f}' if len(lt) > 1
                                                   else fmt(lt.mean() if len(lt) else np.nan)),
            fmt(r['vpeak']), fmt(r['vmean']),
            str(r['ev']['mocap']), str(r['ev']['fault']), str(r['ev']['status']), str(W['qp_err']),
            str(W['starts'] - 1), str(r['ev']['stuck']),
            fmt(np.percentile(sv, 50), '{:.1f}'), fmt(np.percentile(sv, 95), '{:.1f}'),
            fmt(sv.max(), '{:.1f}'), fmt(100 * (sv > DEADLINE_MS).mean(), '{:.1f}'),
            fmt(100 * r['wall_frac'], '{:.1f}'), fmt(100 * r['wall_max'], '{:.1f}'),
            fmt(100 * r['out_frac'], '{:.1f}'),
            fmt(100 * r['lat_mean'], '{:.1f}'), fmt(100 * r['lat_p95'], '{:.1f}'),
            (f'{np.mean(W["ratio"]):.2f}/{W["ratio"][-1]:.2f}' if W['ratio'] else '—'),
            (f'{np.mean(W["inf_ms"]):.2f}' if W['inf_ms'] else '—'),
        ])
    return hdr, rows


def md(hdr, rows):
    out = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)]
    out += ['| ' + ' | '.join(r) + ' |' for r in rows]
    return '\n'.join(out)


# ───────────────────────── 그림 ─────────────────────────
def label(r):
    return f'{MNAME[r["stamp"]]} ({r["stamp"]})'


def by_cond(res):
    return [[r for r in res if (r['track'], r['vmax']) == c] for c in CONDS]


def fig_laptime(res, out):
    fig, ax = plt.subplots(figsize=(12, 5.2))
    xt, xl = [], []
    x = 0
    for c, grp in zip(CONDS, by_cond(res)):
        xs = []
        for r in grp:
            lt = r['lt']
            if len(lt):
                ax.bar(x, lt.mean(), 0.7, color=COL[r['model']], alpha=0.35,
                       yerr=lt.std(ddof=1) if len(lt) > 1 else 0, capsize=3, ecolor='#555')
                jit = np.linspace(-0.18, 0.18, len(lt)) if len(lt) > 1 else [0]
                ax.scatter(x + np.asarray(jit), lt, s=14, color=COL[r['model']], zorder=3)
                ax.plot([x - 0.35, x + 0.35], [lt.min()] * 2, c='k', lw=1.5)
                ax.text(x, lt.min() - 0.12, f'{lt.min():.2f}', ha='center', va='top', fontsize=8)
            ax.text(x, 4.53, f'n={len(lt)}\n({r["n_mocap"]})', ha='center', fontsize=7.5, color='#333')
            xs.append(x)
            x += 0.9
        xt.append(np.mean(xs))
        xl.append(f'{TRK_SHORT[c[0]]}\nv_max {c[1]:.1f}')
        x += 0.8
    ax.set_xticks(xt)
    ax.set_xticklabels(xl)
    ax.set_ylabel('플라잉 랩타임 [s]')
    ax.bar([0], [0], color=COL['HPM'], alpha=0.5, label='HyperPM (N_1204 · M_1203)')
    ax.bar([0], [0], color=COL['CONST'], alpha=0.5, label='상수 파라미터')
    ax.plot([], [], c='k', lw=1.5, label='최고 랩')
    ax.legend(loc='upper right', fontsize=9)
    ax.set_title('조건별 랩타임 (막대 = 평균±SD, 점 = 랩, 아래 n = 유효 랩 (괄호 = mocap 끊김으로 뺀 랩))\n'
                 '조건당 run 1 개 (lab1201 HyperPM 은 2 개)', fontsize=10)
    ax.grid(alpha=0.25, axis='y')
    lo = min(r['lt'].min() for r in res if len(r['lt']))
    ax.set_ylim(4.5, max(r['lt'].max() for r in res if len(r['lt'])) + 0.35)
    ax.axhline(lo, c='#999', lw=0.6, ls=':')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'laptime.png'), dpi=120)
    plt.close(fig)


def fig_traj(res, out):
    fig, axs = plt.subplots(1, 5, figsize=(22, 6.0))
    for ax, c, grp in zip(axs, CONDS, by_cond(res)):
        T = grp[0]['T']
        rv.draw_track(ax, T, light=True)
        bv = mocap_poly()
        ax.plot(*np.r_[bv, bv[:1]].T, ls=':', c='k', lw=0.9)
        for r in grp:
            for s_, n_, inside in r['ev_pos']:
                i = int(np.argmin(np.abs(T['s'] - s_)))
                h = T['h'][i]
                ax.plot(T['x'][i] - n_ * np.sin(h), T['y'][i] + n_ * np.cos(h), 'x', c=COL[r['model']],
                        ms=7, mew=1.8, zorder=5)
        ls = ['-', '--']
        k = {'HPM': 0, 'CONST': 0}
        for r in grp:
            R = r['R']
            for j, (a, b, _) in enumerate(r['laps']):
                ax.plot(R['x'][a:b], R['y'][a:b], c=COL[r['model']], lw=0.6, alpha=0.35,
                        ls=ls[k[r['model']] % 2])
            if r['laps']:
                a, b, l = min(r['laps'], key=lambda q: q[2])
                ax.plot(R['x'][a:b], R['y'][a:b], c=COL[r['model']], lw=1.8, ls=ls[k[r['model']] % 2],
                        label=f'{label(r)} 최고 {l:.2f} s')
            k[r['model']] += 1
        ax.set_title(f'{c[0]}  v_max {c[1]:.1f}', fontsize=10)
        ax.legend(loc='upper right', fontsize=7, framealpha=0.85)
        ax.set_xticks([])
        ax.set_yticks([])
    fig.suptitle('궤적 겹침 (가는 선 = 유효 플라잉 랩 전부, 굵은 선 = 최고 랩; 빨간 점선 = MPC 가상 벽; '
                 '검은 점선 = mocap 범위 (12-01); × = mocap 무효 (pose 100 ms+ 정지) 난 곳)', fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'trajectory_overlay.png'), dpi=110)
    plt.close(fig)


def fig_speed(res, out):
    fig, axs = plt.subplots(5, 1, figsize=(12, 15), sharex=False)
    for ax, c, grp in zip(axs, CONDS, by_cond(res)):
        T = grp[0]['T']
        edges = np.arange(0, T['L'] + 0.1, 0.1)
        ls = {'HPM': ['-', '--'], 'CONST': ['-']}
        k = {'HPM': 0, 'CONST': 0}
        for r in grp:
            R = r['R']
            for a, b, _ in r['laps']:
                ax.plot(R['s'][a:b], R['v'][a:b], c=COL[r['model']], lw=0.4, alpha=0.3)
            if r['laps']:
                idx = np.concatenate([np.arange(a, b) for a, b, _ in r['laps']])
                bi = np.digitize(R['s'][idx], edges) - 1
                mv = np.array([R['v'][idx][bi == i].mean() if (bi == i).any() else np.nan
                               for i in range(len(edges) - 1)])
                ax.plot(edges[:-1] + 0.05, mv, c=COL[r['model']], lw=2.0, ls=ls[r['model']][k[r['model']]],
                        label=f'{label(r)} 랩 평균 ({len(r["laps"])} 랩)')
            k[r['model']] += 1
        sharp = np.abs(T['k']) > 0.9
        ax.fill_between(T['s'], 0, 1, where=sharp, transform=ax.get_xaxis_transform(),
                        color='#f1c40f', alpha=0.2, lw=0)
        ax.axhline(c[1], c='#888', lw=0.7, ls=':')
        ax.set_xlim(0, T['L'])
        ax.set_ylabel('vx [m/s]')
        ax.set_title(f'{c[0]}  v_max {c[1]:.1f}  (노란 띠 = |κ| > 0.9, 점선 = v_max)', fontsize=10)
        ax.legend(loc='lower right', fontsize=8)
        ax.grid(alpha=0.25)
    axs[-1].set_xlabel('s [m] (중앙선)')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'speed_vs_s.png'), dpi=110)
    plt.close(fig)


def fig_solve(res, out):
    fig, axs = plt.subplots(1, 5, figsize=(22, 4.4), sharey=True)
    bins = np.arange(0, 60.5, 1.0)
    for ax, c, grp in zip(axs, CONDS, by_cond(res)):
        for r in grp:
            sv = r['solve']
            ax.hist(np.clip(sv, 0, 60), bins=bins, density=True, histtype='step', lw=1.6,
                    color=COL[r['model']],
                    label=f'{label(r)}\np50 {np.median(sv):.1f} · p95 {np.percentile(sv, 95):.1f} · '
                          f'>33 {100 * (sv > DEADLINE_MS).mean():.1f}%')
        ax.axvline(DEADLINE_MS, c='#c0392b', ls='--', lw=1)
        ax.set_yscale('log')
        ax.set_title(f'{c[0]}  v_max {c[1]:.1f}', fontsize=10)
        ax.set_xlabel('solve [ms] (60 이상은 60 에)')
        ax.legend(fontsize=7, loc='upper right')
        ax.grid(alpha=0.25)
    axs[0].set_ylabel('밀도 (로그)')
    fig.suptitle('풀이 시간 분포 (자율 구간 전체, 빨간 점선 = 33 ms 마감)', fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'solve_hist.png'), dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.expanduser('~/mlcs_data'))
    ap.add_argument('--out', default=os.path.join(ROOT, 'docs/notes/figs/20261203_hpm_vs_const'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rv.font()
    tracks = {t: rv.load_track(t) for t in {r[4] for r in RUNS}}
    res = [analyse(a.data, *r, tracks) for r in RUNS]
    hdr, rows = table(res)
    text = md(hdr, rows)
    print(text)
    with open(os.path.join(a.out, 'summary.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(hdr)
        w.writerows(rows)
    # 랩별 표
    with open(os.path.join(a.out, 'laps.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['시각', '모델', 'v_max', '트랙', '랩', '랩타임 s', '바퀴 vx 붕괴 건수'])
        for r in res:
            for i, l in enumerate(r['lt']):
                w.writerow([r['stamp'], MNAME[r['stamp']], r['vmax'], r['track'], i + 1, f'{l:.3f}', r['lap_col'][i]])
    # 참고: 같은 조건 HPM vs 상수 랩타임 Welch t (조건당 run 1 개라 run 간 변동을 못 본다 — 참고만)
    try:
        from scipy.stats import ttest_ind
        from scipy.stats import mannwhitneyu
        k = np.concatenate([r['lt'] for r in res if r['model'] == 'CONST'])
        for r in res:
            if r['model'] == 'HPM' and r['vmax'] == 5.9 and len(r['lt']) > 1:
                h = np.asarray(r['lt'])
                print(f'참고 v5.9 {MNAME[r["stamp"]]} ({r["stamp"]}) {h.mean():.2f}±{h.std(ddof=1):.2f} (n{len(h)}) vs 상수 {k.mean():.2f}±{k.std(ddof=1):.2f} (n{len(k)}): '
                      f'Welch p={ttest_ind(h, k, equal_var=False).pvalue:.3g}, Mann-Whitney p={mannwhitneyu(h, k).pvalue:.3g}, 중앙값 {np.median(h):.2f} vs {np.median(k):.2f}')
    except ImportError:
        pass
    for r in res:
        if r['ev_pos']:
            print(f'mocap 무효 위치 {r["stamp"]} {NAME[r["model"]]}: ' + ', '.join(
                f's{s_:.1f}/n{n_:+.2f}{"" if ins else "(범위 밖)"}' for s_, n_, ins in r['ev_pos']))
    import pickle
    pickle.dump([{k: v for k, v in r.items() if k not in ('T',)} for r in res], open(os.path.join(a.out, '_res.pkl'), 'wb'))
    print(f'그림 → {a.out}  ({datetime.now():%H:%M})')


if __name__ == '__main__':
    main()
