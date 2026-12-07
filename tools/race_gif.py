#!/usr/bin/env python3
"""
race_gif.py — 주행 로그에서 고른 랩을 GIF 로 (12-03, 보고서·발표용). run_viz.py 의 랩 분할·mocap 점프 메움을 그대로 쓴다.

  # 한 대, 랩 13 부터 2 랩 (랩 번호 = run_viz 랩 표 번호, 1 부터)
  python3 tools/race_gif.py --track megalab_wide2 --out a.gif --title '...' \
      --car ~/mlcs_data/drive_20261203_203730_hpm_v59.csv:13:2:HyperPM:#e74c3c
  # 두 대 비교: 각자 고른 랩을 같은 시작선에서 동시에 출발
  python3 tools/race_gif.py --track megalab_wide2 --out b.gif --title '...' \
      --car A.csv:14:1:HyperPM:#e74c3c --car B.csv:11:1:상수 MPC:#2e86de

--car 형식: csv:첫랩:랩수:이름:색. 한 대면 꼬리를 속도 색으로, 여러 대면 차마다 색.
"""
import argparse
import os
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import animation  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_viz as rv  # noqa: E402


def set_font():
    import matplotlib.font_manager as fm
    have = {f.name for f in fm.fontManager.ttflist}
    for c in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans CJK JP'):
        if c in have:
            plt.rcParams['font.family'] = [c, 'DejaVu Sans']
            plt.rcParams['axes.unicode_minus'] = False
            return c
    return None


def parse_car(s):
    p = s.split(':')
    return dict(csv=os.path.expanduser(p[0]), lap=int(p[1]), n=int(p[2]), name=p[3],
                color=p[4] if len(p) > 4 else '#e74c3c')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--track', required=True)
    ap.add_argument('--car', action='append', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--title', default='')
    ap.add_argument('--fps', type=int, default=20)
    ap.add_argument('--dpi', type=int, default=70)
    ap.add_argument('--hold', type=float, default=1.0, help='끝난 뒤 멈춰 보여 줄 초')
    a = ap.parse_args()
    fontname = set_font()
    T = rv.load_track(a.track)
    cars = []
    for spec in a.car:
        c = parse_car(spec)
        R = rv.load_run(c['csv'], T)
        i0, i1 = c['lap'] - 1, c['lap'] - 1 + c['n'] - 1
        if i1 >= len(R['laps']):
            raise SystemExit(f'{c["csv"]}: 랩 {len(R["laps"])} 개뿐')
        s, e = R['laps'][i0][0], R['laps'][i1][1]
        c.update(R=R, s=s, e=e, t0=R['t'][s], dur=R['t'][e] - R['t'][s],
                 lt=[R['laps'][i][2] for i in range(i0, i1 + 1)],
                 bounds=[R['t'][R['laps'][i][0]] - R['t'][s] for i in range(i0, i1 + 1)])
        cars.append(c)
    single = len(cars) == 1
    tmax = max(c['dur'] for c in cars)
    frames = np.arange(0, tmax + a.hold, 1.0 / a.fps)

    fig = plt.figure(figsize=(7.2, 7.6))
    ax = fig.add_axes([0.02, 0.02, 0.96, 0.86])
    rv.draw_track(ax, T, walls=True, light=True)
    ax.set_xticks([])
    ax.set_yticks([])
    # 시작선
    h = T['h'][0]
    nx, ny = -np.sin(h), np.cos(h)
    ax.plot([T['x'][0] + 0.45 * nx, T['x'][0] - 0.45 * nx], [T['y'][0] + 0.45 * ny, T['y'][0] - 0.45 * ny],
            c='k', lw=2.5, zorder=3)
    vmax = max(c['R']['v'][c['s']:c['e']].max() for c in cars)
    arts = []
    for c in cars:
        R = c['R']
        if single:
            tr = LineCollection([], cmap='turbo', norm=plt.Normalize(0, vmax), lw=3, zorder=4)
        else:
            tr = LineCollection([], colors=c['color'], lw=3, alpha=0.75, zorder=4)
        ax.add_collection(tr)
        car = Polygon(rv.car_poly(R['x'][c['s']], R['y'][c['s']], R['yaw'][c['s']]), closed=True,
                      fc=c['color'], ec='k', lw=1, zorder=6)
        ax.add_patch(car)
        c.update(trail=tr, car=car)
        arts += [tr, car]
    if single:
        sm = plt.cm.ScalarMappable(cmap='turbo', norm=plt.Normalize(0, vmax))
        cax = ax.inset_axes([0.93, 0.04, 0.025, 0.32])
        cb = fig.colorbar(sm, cax=cax)
        cb.set_label('속도 [m/s]', fontsize=9)
        cax.yaxis.set_label_position('left')
        cb.ax.tick_params(labelsize=8)
        hd = []
    else:
        hd = [Line2D([], [], c=c['color'], lw=6, label=f'{c["name"]}  랩 {c["lt"][0]:.2f} s') for c in cars]
    hd.append(Line2D([], [], c='#c0392b', ls='--', lw=1, label='MPC 가상 벽'))
    ax.legend(handles=hd, loc='lower left' if single else 'lower right', fontsize=11 if not single else 9,
              framealpha=0.95)
    txt = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=11, family=plt.rcParams['font.family'],
                  bbox=dict(fc='white', ec='#bbb', alpha=0.92), zorder=10)
    fig.suptitle(a.title, fontsize=12, y=0.975)
    TRAIL = 1.5

    def upd(k):
        tf = frames[k]
        lines = []
        for c in cars:
            R = c['R']
            tt = min(tf, c['dur'])
            j = int(np.clip(np.searchsorted(R['t'], c['t0'] + tt), c['s'], c['e']))
            c['car'].set_xy(rv.car_poly(R['x'][j], R['y'][j], R['yaw'][j]))
            i0 = max(int(np.searchsorted(R['t'], R['t'][j] - TRAIL)), c['s'])
            pts = np.c_[R['x'][i0:j + 1], R['y'][i0:j + 1]]
            if len(pts) > 1:
                c['trail'].set_segments(np.stack([pts[:-1], pts[1:]], axis=1))
                if single:
                    c['trail'].set_array(R['v'][i0:j])
            li = int(np.searchsorted(c['bounds'], tt, side='right')) - 1
            done = tf >= c['dur']
            if single:
                lap_t = tt - c['bounds'][li]
                lines.append(f'랩 {li + 1}/{len(c["lt"])}  (랩타임 {c["lt"][li]:.2f} s)')
                lines.append(('완주 ' if done else '시간 ') + f'{lap_t if not done else c["lt"][-1]:.2f} s')
                lines.append(f'속도 {R["v"][j]:.2f} m/s')
                lines.append(f'조향 {R["steer"][j]:+.2f} rad')
            else:
                st = f'완주 {c["dur"]:.2f} s' if done else f'{tt:.2f} s  {R["v"][j]:.2f} m/s'
                lines.append(f'{c["name"]}: {st}')
        txt.set_text('\n'.join(lines))
        return arts + [txt]

    anim = animation.FuncAnimation(fig, upd, frames=len(frames), interval=1000 / a.fps, blit=False)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    anim.save(a.out, writer=animation.PillowWriter(fps=a.fps), dpi=a.dpi)
    plt.close(fig)
    print(f'font {fontname}; {len(frames)} 프레임 @ {a.fps} fps → {a.out} '
          f'({os.path.getsize(a.out) / 1e6:.2f} MB); ' +
          '; '.join(f'{c["name"]} 랩 {c["lap"]}~{c["lap"] + c["n"] - 1}: ' + ' '.join(f'{l:.2f}' for l in c['lt'])
                    for c in cars))


if __name__ == '__main__':
    main()
