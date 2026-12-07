#!/usr/bin/env python3
"""
run_viz.py — 트랙 + mocap 주행 로그 시각화 (11-30, megalab_wide HyperMPC 주행 정리용)

  python3 tools/run_viz.py --track megalab_wide --run ~/mlcs_data/drive_20261130_194327_mocap.csv \
      --out docs/notes/figs/20261130_megalab_wide [--gif-laps 2] [--fps 20]

만드는 것 (out 폴더):
  track.png       트랙: 중앙선 (MPC 표 그대로), 길 폭, MPC 가상 벽 (w_left/w_right − wall_margin), 곡률
  trajectory.png  자율 주행 구간 전 랩을 속도 색으로 + 랩타임 표 + 횡오차
  drive.gif       가장 빠른 랩부터 N 랩을 실시간 속도로 (차 상자·꼬리·속도·조향)

로그 위치는 mocap /mpc/state = 앞축 중심 (11-26 부터). 차 상자는 앞축에서 뒤로 그린다.
"""
import argparse
import math
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import animation  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.patches import Polygon, Rectangle  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WHEELBASE, CAR_LEN, CAR_W, FRONT_OVERHANG = 0.33, 0.505, 0.27, 0.09
WALL_MARGIN = 0.10      # race.yaml (11-30)


def font():
    import matplotlib.font_manager as fm
    have = {f.name for f in fm.fontManager.ttflist}
    for c in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans CJK JP'):
        if c in have:
            plt.rcParams['font.family'] = [c, 'DejaVu Sans']
            return


def load_track(name):
    p = os.path.join(ROOT, 'lab_map/data/tracks', name, f'prep_{name}.csv')
    d = np.genfromtxt(p, delimiter=',', names=True)
    hw = d['track_width'] / 2
    wl = d['w_left'] if 'w_left' in d.dtype.names else hw
    wr = d['w_right'] if 'w_right' in d.dtype.names else hw
    return dict(s=d['s'], x=d['x'], y=d['y'], h=d['heading'], k=d['curvature'], hw=hw, wl=wl, wr=wr,
                L=float(d['s'][-1] + math.hypot(d['x'][0] - d['x'][-1], d['y'][0] - d['y'][-1])))


def offset(T, w):
    nx, ny = -np.sin(T['h']), np.cos(T['h'])
    x, y = T['x'] + w * nx, T['y'] + w * ny
    return np.r_[x, x[0]], np.r_[y, y[0]]


def project(T, x, y):
    """각 점 → (s, n). n 은 왼쪽 +."""
    s = np.empty(len(x))
    n = np.empty(len(x))
    for j in range(len(x)):
        i = int(np.argmin((T['x'] - x[j]) ** 2 + (T['y'] - y[j]) ** 2))
        h = T['h'][i]
        s[j] = T['s'][i]
        n[j] = -(x[j] - T['x'][i]) * math.sin(h) + (y[j] - T['y'][i]) * math.cos(h)
    return s, n


def load_run(path, T):
    d = np.genfromtxt(path, delimiter=',', names=True)
    auto = ~np.isnan(d['cmd_speed'])
    t, x, y, yaw, v = d['time'], d['x'].copy(), d['y'].copy(), d['yaw'].copy(), d['vx_kf']
    # mocap 한 프레임 튐 (11-30 19:43 에 0.2~0.55 m 3 번) — 그림에서만 앞뒤로 메운다 (100 Hz, 4 m/s 면 한 걸음 4 cm)
    step = np.r_[0, np.hypot(np.diff(x), np.diff(y))]
    bad = (step > 0.1) | (np.r_[step[1:], 0] > 0.1)
    if bad.any():
        good = ~bad
        x[bad] = np.interp(t[bad], t[good], x[good])
        y[bad] = np.interp(t[bad], t[good], y[good])
        yaw[bad] = np.interp(t[bad], t[good], np.unwrap(yaw[good]))
    steer = np.where(np.isnan(d['cmd_steer']), 0.0, d['cmd_steer'])
    s, n = project(T, x, y)
    # 랩: 자율 중 s 가 끝 → 처음으로 넘어갈 때
    cross = [i + 1 for i in range(len(s) - 1)
             if auto[i] and auto[i + 1] and s[i] > T['L'] - 1.5 and s[i + 1] < 1.5]
    laps = []
    for a, b in zip(cross[:-1], cross[1:]):
        if auto[a:b].all() and 3.0 < t[b] - t[a] < 30.0:
            laps.append((a, b, t[b] - t[a]))
    return dict(t=t, x=x, y=y, yaw=yaw, v=v, steer=steer, s=s, n=n, auto=auto, laps=laps)


def draw_track(ax, T, walls=True, light=False):
    for w, kw in ((T['hw'], dict(c='#4a6fa5', lw=1.2)), (-T['hw'], dict(c='#4a6fa5', lw=1.2))):
        ax.plot(*offset(T, w), **kw)
    xl, yl = offset(T, T['hw'])
    xr, yr = offset(T, -T['hw'])
    ax.fill(np.r_[xl, xr[::-1]], np.r_[yl, yr[::-1]], color='#dfe7f2' if not light else '#eef2f8', zorder=0)
    if walls:
        ax.plot(*offset(T, T['wl'] - WALL_MARGIN), ls='--', c='#c0392b', lw=0.9)
        ax.plot(*offset(T, -(T['wr'] - WALL_MARGIN)), ls='--', c='#c0392b', lw=0.9)
    ax.plot(np.r_[T['x'], T['x'][0]], np.r_[T['y'], T['y'][0]], c='#7f8c8d', lw=0.8, ls=(0, (4, 3)))
    ax.set_aspect('equal')
    ax.grid(alpha=0.25)


def fig_track(T, name, out):
    fig, ax = plt.subplots(1, 2, figsize=(13, 6.5), gridspec_kw=dict(width_ratios=[1.1, 1]))
    draw_track(ax[0], T)
    ax[0].plot([], [], c='#4a6fa5', label=f'길 (폭 {2 * T["hw"].mean():.1f} m)')
    ax[0].plot([], [], c='#c0392b', ls='--', label=f'MPC 가상 벽 (여유 {WALL_MARGIN:.2f} 뺀 값)')
    ax[0].plot([], [], c='#7f8c8d', ls=(0, (4, 3)), label='중앙선')
    import json
    bp = os.path.join(ROOT, 'lab_map/data/boundary/mocap_20261201.json')    # 12-01 잰 mocap 범위 (앞축 중심)
    if os.path.isfile(bp):
        bv = np.array([[q['x'], q['y']] for q in json.load(open(bp))['boundary']['vertices']])
        ax[0].plot(*np.r_[bv, bv[:1]].T, ls=':', c='k', lw=0.9, label='mocap 범위 (12-01 측정)')
    i = 6
    ax[0].annotate('', xy=(T['x'][i], T['y'][i]), xytext=(T['x'][0], T['y'][0]),
                   arrowprops=dict(arrowstyle='-|>', color='k', lw=1.5))
    ax[0].plot(T['x'][0], T['y'][0], 'o', c='k', ms=5)
    ax[0].text(T['x'][0] + 0.1, T['y'][0], '출발 · 반시계', fontsize=9)
    ax[0].set_xlabel('x [m] (mocap)')
    ax[0].set_ylabel('y [m]')
    ax[0].legend(loc='lower right', fontsize=8)
    ax[0].set_title(f'{name} — {T["L"]:.2f} m, 최소 반경 {1 / np.abs(T["k"]).max():.2f} m')
    ax[1].plot(T['s'], T['k'], c='#2c7a4b')
    for v in (1 / 0.8, -1 / 0.8):
        ax[1].axhline(v, ls='--', c='#c0392b', lw=0.8)
    ax[1].text(0.1, 1 / 0.8 + 0.03, '차 한계 (조향 최대, R ≈ 0.8 m)', color='#c0392b', fontsize=8)
    ax[1].axhline(0, c='k', lw=0.5)
    ax[1].set_xlabel('s [m]')
    ax[1].set_ylabel('곡률 κ [1/m] (+ 왼쪽)')
    ax[1].set_title('곡률 — 저자 전처리 없이 설계 곡선에서 바로')
    ax[1].grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'track.png'), dpi=110)
    plt.close(fig)


def fig_traj(T, R, title, out):
    fig = plt.figure(figsize=(14, 7))
    ax = fig.add_axes([0.04, 0.08, 0.46, 0.84])
    draw_track(ax, T, light=True)
    vmax = max(R['v'][R['auto']].max(), 1.0)
    for a, b, _ in R['laps']:
        pts = np.c_[R['x'][a:b], R['y'][a:b]]
        seg = np.stack([pts[:-1], pts[1:]], axis=1)
        lc = LineCollection(seg, cmap='turbo', norm=plt.Normalize(0, vmax), lw=1.6, alpha=0.85)
        lc.set_array(R['v'][a:b - 1])
        ax.add_collection(lc)
    cb = fig.colorbar(lc, ax=ax, fraction=0.035, pad=0.01)
    cb.set_label('속도 [m/s]')
    ax.set_title(title, fontsize=11)
    ax.set_xlabel('x [m]')
    # 오른쪽 위: 랩타임
    ax2 = fig.add_axes([0.58, 0.58, 0.35, 0.33])
    lt = [l for _, _, l in R['laps']]
    best = int(np.argmin(lt))
    ax2.bar(range(1, len(lt) + 1), lt, color=['#e67e22' if i == best else '#5d8aa8' for i in range(len(lt))])
    for i, l in enumerate(lt):
        ax2.text(i + 1, l + 0.03, f'{l:.2f}', ha='center', fontsize=8)
    ax2.set_ylim(min(lt) - 0.6, max(lt) + 0.3)
    ax2.set_xlabel('랩')
    ax2.set_ylabel('랩타임 [s]')
    ax2.set_title(f'랩 {len(lt)} 개 — 최고 {min(lt):.2f} s, 평균 {np.mean(lt):.2f} s', fontsize=10)
    ax2.grid(alpha=0.25, axis='y')
    # 오른쪽 아래: s 에 따른 속도·횡오차 (전 랩 겹쳐)
    ax3 = fig.add_axes([0.58, 0.08, 0.35, 0.38])
    ax4 = ax3.twinx()
    for a, b, _ in R['laps']:
        ax3.plot(R['s'][a:b], R['v'][a:b], c='#2c7a4b', lw=0.7, alpha=0.6)
        ax4.plot(R['s'][a:b], R['n'][a:b] * 100, c='#8e44ad', lw=0.7, alpha=0.5)
    ax3.set_xlabel('s [m]')
    ax3.set_ylabel('속도 [m/s]', color='#2c7a4b')
    ax4.set_ylabel('횡오차 [cm] (+ 왼쪽)', color='#8e44ad')
    ax3.grid(alpha=0.25)
    sharp = np.abs(T['k']) > 0.9
    ax3.fill_between(T['s'], 0, 1, where=sharp, transform=ax3.get_xaxis_transform(),
                     color='#f1c40f', alpha=0.18, lw=0)
    ax3.set_title('랩마다 겹침 (노란 띠 = 급코너 R < 1.1 m)', fontsize=10)
    fig.savefig(os.path.join(out, 'trajectory.png'), dpi=110)
    plt.close(fig)


def car_poly(x, y, yaw):
    """앞축 중심 (x, y) 기준 차 상자 꼭짓점."""
    c, s = math.cos(yaw), math.sin(yaw)
    front = FRONT_OVERHANG
    back = -(CAR_LEN - FRONT_OVERHANG)
    pts = [(front, CAR_W / 2), (front, -CAR_W / 2), (back, -CAR_W / 2), (back, CAR_W / 2)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def fig_gif(T, R, title, out, n_laps, fps):
    lt = [l for _, _, l in R['laps']]
    best = int(np.argmin(lt))
    a = R['laps'][best][0]
    b = R['laps'][min(best + n_laps - 1, len(lt) - 1)][1]
    t0 = R['t'][a]
    frames = np.arange(t0, R['t'][b], 1.0 / fps)
    idx = np.searchsorted(R['t'], frames).clip(0, len(R['t']) - 1)
    lap_start = {R['laps'][i][0]: i for i in range(len(lt))}

    fig = plt.figure(figsize=(7.2, 7.2))
    ax = fig.add_axes([0.02, 0.02, 0.96, 0.9])
    draw_track(ax, T, walls=False, light=True)
    ax.set_xticks([])
    ax.set_yticks([])
    vmax = max(R['v'][R['auto']].max(), 1.0)
    trail = LineCollection([], cmap='turbo', norm=plt.Normalize(0, vmax), lw=3)
    ax.add_collection(trail)
    car = Polygon(car_poly(R['x'][a], R['y'][a], R['yaw'][a]), closed=True, fc='#e74c3c', ec='k', lw=1, zorder=5)
    ax.add_patch(car)
    txt = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=11,
                  bbox=dict(fc='white', ec='#bbb', alpha=0.9))
    fig.suptitle(title, fontsize=10)
    TRAIL = 1.5
    cur_lap = [best, t0]

    def upd(k):
        j = idx[k]
        for st, li in lap_start.items():
            if st <= j and li >= cur_lap[0] and R['t'][st] > cur_lap[1]:
                cur_lap[0], cur_lap[1] = li, R['t'][st]
        car.set_xy(car_poly(R['x'][j], R['y'][j], R['yaw'][j]))
        i0 = np.searchsorted(R['t'], R['t'][j] - TRAIL)
        pts = np.c_[R['x'][i0:j + 1], R['y'][i0:j + 1]]
        if len(pts) > 1:
            trail.set_segments(np.stack([pts[:-1], pts[1:]], axis=1))
            trail.set_array(R['v'][i0:j])
        txt.set_text(f'랩 {cur_lap[0] + 1}  (랩타임 {lt[cur_lap[0]]:.2f} s)\n'
                     f'시간 {R["t"][j] - cur_lap[1]:.2f} s\n'
                     f'속도 {R["v"][j]:.2f} m/s\n'
                     f'조향 {R["steer"][j]:+.2f} rad')
        return car, trail, txt

    anim = animation.FuncAnimation(fig, upd, frames=len(frames), interval=1000 / fps, blit=False)
    anim.save(os.path.join(out, 'drive.gif'), writer=animation.PillowWriter(fps=fps), dpi=70)
    plt.close(fig)
    return len(frames)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--track', required=True)
    ap.add_argument('--run', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--title', default='')
    ap.add_argument('--gif-laps', type=int, default=2)
    ap.add_argument('--fps', type=int, default=20)
    a = ap.parse_args()
    font()
    os.makedirs(a.out, exist_ok=True)
    T = load_track(a.track)
    R = load_run(os.path.expanduser(a.run), T)
    if not R['laps']:
        raise SystemExit('자율 랩이 없다')
    title = a.title or f'{a.track} — {os.path.basename(a.run)}'
    fig_track(T, a.track, a.out)
    fig_traj(T, R, title, a.out)
    n = fig_gif(T, R, title, a.out, a.gif_laps, a.fps)
    lt = [l for _, _, l in R['laps']]
    print(f'랩 {len(lt)} 개: ' + ' '.join(f'{l:.2f}' for l in lt) + f' — gif {n} 프레임 → {a.out}')


if __name__ == '__main__':
    main()
