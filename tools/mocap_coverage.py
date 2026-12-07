#!/usr/bin/env python3
"""
mocap_coverage.py — 수동 주행 로그에서 mocap 이 잘 잡히는 바닥 영역을 재서 경계로 만든다 (12-01)

  python3 tools/mocap_coverage.py ~/mlcs_data/drive_20261201_152550_pathrec.csv \
      [--bridge-log ~/mlcs_data/logs/20261201_152549_mocapbridge.log] [--name mocap_20261201]

방법
  · 끊김 = 차가 움직이는데 (모터 rpm) mocap 위치가 그대로인 행 (mocap_bridge 가 마지막 pose 를 붙든다)
          + mocap_bridge 로그의 '불량' ~ '복구' 구간.
  · 잘 잡힌 점 = 그 밖의 행. 끊기기 직전 점 = '나간 곳', 다시 잡힌 첫 점 = '돌아온 곳' (둘 다 경계 근처).
  · 영역 = 잘 잡힌 점을 5 cm 격자에 찍고 반경 --close (기본 0.25 m) 로 메운 뒤 (지나간 줄 사이), 구멍을 채워
    가장 큰 덩어리의 윤곽. 가구 때문에 못 간 곳은 '못 재 본 곳' 이라 영역에 안 들어간다 (그쪽이 mocap 안일 수도 있다).
  · ★ 위치는 /mpc/state = 앞축 중심. 차체는 앞으로 0.09, 뒤로 0.415, 옆으로 0.135 더 나간다.

결과: lab_map/data/boundary/<name>.json (map_boundary_data 와 같은 형식) + <name>.png
"""
import argparse
import json
import os
import re

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BDIR = os.path.join(ROOT, 'lab_map/data/boundary')
RES = 0.05


def font():
    import matplotlib.font_manager as fm
    have = {f.name for f in fm.fontManager.ttflist}
    for c in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans CJK JP'):
        if c in have:
            plt.rcParams['font.family'] = [c, 'DejaVu Sans']
            return


def runs(mask):
    """True 연속 구간 [(a, b)), b 제외."""
    out, i, n = [], 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            out.append((i, j))
            i = j
        else:
            i += 1
    return out


def smooth_closed(p, sigma):
    """닫힌 곡선을 둘레 길이 기준 등간격으로 다시 찍고 가우시안 (σ m) 으로 매끄럽게."""
    p = p[:-1] if np.allclose(p[0], p[-1]) else p
    seg = np.hypot(*np.diff(np.r_[p, p[:1]], axis=0).T)
    s = np.r_[0, np.cumsum(seg)]
    L, ds = s[-1], 0.02
    q = np.arange(0, L, ds)
    x = np.interp(q, s, np.r_[p[:, 0], p[0, 0]])
    y = np.interp(q, s, np.r_[p[:, 1], p[0, 1]])
    return np.c_[ndimage.gaussian_filter1d(x, sigma / ds, mode='wrap'),
                 ndimage.gaussian_filter1d(y, sigma / ds, mode='wrap')]


def rdp(p, eps):
    if len(p) < 3:
        return p
    a, b = p[0], p[-1]
    ab = b - a
    nrm = np.hypot(*ab)
    d = (np.abs(np.cross(ab, p - a)) / nrm) if nrm > 1e-9 else np.hypot(*(p - a).T)
    i = int(np.argmax(d))
    if d[i] > eps:
        return np.r_[rdp(p[:i + 1], eps)[:-1], rdp(p[i:], eps)]
    return np.r_[[a], [b]]


def rdp_closed(p, eps):
    """닫힌 곡선 Douglas–Peucker — 가장 먼 두 점에서 나눠 각각."""
    i = 0
    j = int(np.argmax(np.hypot(*(p - p[0]).T)))
    a = rdp(p[i:j + 1], eps)
    b = rdp(np.r_[p[j:], p[:1]], eps)
    return np.r_[a[:-1], b[:-1]]


def load_old(name):
    p = os.path.join(BDIR, name)
    if not os.path.isfile(p):
        return None
    v = json.load(open(p))['boundary']['vertices']
    return np.array([[q['x'], q['y']] for q in v])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('--bridge-log', default='')
    ap.add_argument('--name', default='')
    ap.add_argument('--close', type=float, default=0.25, help='지나간 줄 사이를 메우는 반경 [m]')
    ap.add_argument('--rpm-moving', type=float, default=500.0)
    ap.add_argument('--smooth', type=float, default=0.25, help='윤곽 매끄럽게: 둘레 따라 가우시안 σ [m] (0 = 격자 계단 그대로)')
    ap.add_argument('--simplify', type=float, default=0.06, help='직선으로 깎기: 이보다 덜 벗어나는 점은 뺀다 [m]')
    a = ap.parse_args()
    font()
    d = np.genfromtxt(os.path.expanduser(a.log), delimiter=',', names=True)
    x, y, rpm, recv = d['x'], d['y'], np.nan_to_num(d['motor_rpm']), d['recv']
    n = len(x)
    same = np.r_[False, (np.diff(x) == 0) & (np.diff(y) == 0)]
    frozen = np.zeros(n, bool)
    for s, e in runs(same):
        if e - s >= 3:                      # 30 ms 넘게 그대로 = 붙든 pose
            frozen[max(s - 1, 0):e] = True
    bad_win = np.zeros(n, bool)
    drops = []
    if a.bridge_log and os.path.isfile(os.path.expanduser(a.bridge_log)):
        t_bad = None
        for line in open(os.path.expanduser(a.bridge_log), encoding='utf-8', errors='ignore'):
            m = re.search(r'\[(\d+\.\d+)\].*(불량|복구|버림)', line)
            if not m:
                continue
            t, k = float(m.group(1)), m.group(2)
            if k == '불량':
                t_bad = t
            elif k == '복구' and t_bad is not None:
                bad_win |= (recv >= t_bad - 0.15) & (recv <= t)    # 불량 판정은 100 ms 늦다
                t_bad = None
            elif k == '버림':
                j = int(np.argmin(np.abs(recv - t)))
                drops.append((x[j], y[j]))
    lost = frozen | bad_win | np.isnan(x)
    good = ~lost
    moving = np.abs(rpm) > a.rpm_moving
    exits, entries = [], []
    for s, e in runs(lost):
        if e - s < 10 or not moving[s:e].any():      # 0.1 s 넘게, 차가 움직이던 중
            continue
        if s > 0 and good[s - 1]:
            exits.append((x[s - 1], y[s - 1]))
        if e < n and good[e]:
            entries.append((x[e], y[e]))
    gx, gy = x[good], y[good]

    # 격자 영역
    x0, y0 = np.floor(gx.min()) - 1, np.floor(gy.min()) - 1
    W, H = int((gx.max() + 1 - x0) / RES) + 2, int((gy.max() + 1 - y0) / RES) + 2
    occ = np.zeros((H, W), bool)
    occ[((gy - y0) / RES).astype(int), ((gx - x0) / RES).astype(int)] = True
    r = int(round(a.close / RES))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = xx ** 2 + yy ** 2 <= r * r
    reg = ndimage.binary_closing(ndimage.binary_dilation(occ, iterations=1), structure=disk, iterations=1)
    reg = ndimage.binary_fill_holes(reg)
    lab, k = ndimage.label(reg)
    if k > 1:
        sizes = ndimage.sum(reg, lab, range(1, k + 1))
        reg = lab == (1 + int(np.argmax(sizes)))
    # 윤곽 (matplotlib contour)
    cs = plt.contour(np.arange(W) * RES + x0, np.arange(H) * RES + y0, reg.astype(float), levels=[0.5])
    paths = cs.allsegs[0]
    plt.close('all')
    poly = max(paths, key=len)
    raw = poly.copy()
    if a.smooth > 0:
        poly = smooth_closed(poly, a.smooth)
    if a.simplify > 0:
        poly = rdp_closed(poly, a.simplify)
    # 얼마나 바깥으로 나갔나 (격자 영역 밖 거리)
    out_d = ndimage.distance_transform_edt(~reg) * RES
    outside = max(out_d[min(max(int((q[1] - y0) / RES), 0), H - 1), min(max(int((q[0] - x0) / RES), 0), W - 1)]
                  for q in poly)
    area = reg.sum() * RES * RES

    # 끊긴 점이 영역 안 깊숙이 있나 (메우기가 끊김 구멍을 덮었는지)
    dist_in = ndimage.distance_transform_edt(reg) * RES
    def depth(p):
        i, j = int((p[1] - y0) / RES), int((p[0] - x0) / RES)
        return dist_in[i, j] if 0 <= i < H and 0 <= j < W else 0.0
    # 다시 잡히는 건 Motive 가 차를 다시 찾는 데 시간이 걸려 늘 안쪽이다 — 경계는 '끊기기 직전' 점만 본다
    deep = [p for p in exits if depth(p) > 0.3]
    # 경계 중 끊김 점 0.35 m 안 = mocap 한계, 나머지 = 거기까지만 가 봄 (가구·벽 등, mocap 은 더 될 수도)
    ex = np.array(exits) if exits else np.zeros((0, 2))
    near = np.array([np.min(np.hypot(*(ex - q).T)) < 0.35 if len(ex) else False for q in poly])

    name = a.name or 'mocap_' + os.path.basename(a.log)[6:14]
    lim = [dict(x=round(float(q[0]), 3), y=round(float(q[1]), 3)) for q in exits]
    pa = 0.5 * abs(np.dot(poly[:, 0], np.roll(poly[:, 1], -1)) - np.dot(poly[:, 1], np.roll(poly[:, 0], -1)))
    out = dict(name=name, mocap_limit_points=lim, geometry=dict(area_m2=round(float(pa), 4)), coordinate_frame=dict(
        unit='meter', point_reference='front_axle_center (/mpc/state)',
        description=f'mocap 이 잘 잡힌 곳 (차 앞축 중심 기준) — {os.path.basename(a.log)} 수동 주행, '
                    f'끊김 {len(exits)} 번, 메움 {a.close} m, 매끄럽게 σ {a.smooth} m · 깎기 {a.simplify} m. 가구로 못 간 곳은 빠져 있다'),
        boundary=dict(closed=True, num_vertices=len(poly),
                      vertices=[dict(id=i, x=round(float(p[0]), 3), y=round(float(p[1]), 3))
                                for i, p in enumerate(poly)]))
    jp = os.path.join(BDIR, name + '.json')
    json.dump(out, open(jp, 'w'), ensure_ascii=False, indent=1)

    fig, ax = plt.subplots(figsize=(9, 10))
    for old, c, lab_ in (('map_boundary_data.json', '#999999', '예전 경계 (map_boundary)'),
                         ('lab_1130_union.json', '#c9a227', '11-30 경계 (예전 ∪ 주행)')):
        o = load_old(old)
        if o is not None:
            ax.plot(*np.r_[o, o[:1]].T, c=c, lw=1, ls='--', label=lab_)
    ax.plot(gx, gy, '.', ms=0.6, c='#3b7dd8', alpha=0.4, label='잘 잡힌 위치 (앞축)')
    ax.plot(*np.r_[raw, raw[:1]].T, c='#1e8449', lw=0.6, alpha=0.5, label='격자 윤곽 (깎기 전)')
    ax.plot(*np.r_[poly, poly[:1]].T, c='#1e8449', lw=2.2, label=f'새 경계 ({area:.1f} m², 꼭짓점 {len(poly)}) — 여기까지만 가 봄')
    pm = np.r_[poly, poly[:1]]
    nm = np.r_[near, near[:1]]
    for i in range(len(poly)):
        if nm[i] and nm[i + 1]:
            ax.plot(pm[i:i + 2, 0], pm[i:i + 2, 1], c='#c0392b', lw=3.2,
                    label='mocap 한계 (끊김 0.35 m 안)' if i == int(np.argmax(near)) else None)
    if exits:
        ax.plot(*np.array(exits).T, 'x', c='#c0392b', ms=8, mew=2, label=f'끊기기 직전 ({len(exits)})')
    if entries:
        ax.plot(*np.array(entries).T, 'o', mfc='none', mec='#8e44ad', ms=7, mew=1.5, label=f'다시 잡힌 곳 ({len(entries)})')
    if drops:
        ax.plot(*np.array(drops).T, '^', c='#e67e22', ms=5, label=f'이상 프레임 버림 ({len(drops)})')
    for p in deep:
        ax.annotate('안쪽 끊김', p, fontsize=7, color='#c0392b')
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    ax.set_xlabel('x [m] (mocap)')
    ax.set_ylabel('y [m]')
    ax.legend(loc='lower left', fontsize=8, framealpha=0.9)
    ax.set_title(f'mocap 범위 — {os.path.basename(a.log)}\n'
                 f'x {poly[:, 0].min():.2f}~{poly[:, 0].max():.2f}, y {poly[:, 1].min():.2f}~{poly[:, 1].max():.2f}')
    fig.tight_layout()
    pp = os.path.join(BDIR, name + '.png')
    fig.savefig(pp, dpi=110)
    print(f'잘 잡힌 행 {good.mean() * 100:.1f}%, 끊김 {len(exits)} 번, 버림 {len(drops)}, 영역 {area:.2f} m², '
          f'꼭짓점 {len(poly)} (격자 {len(raw)}), 영역 밖으로 최대 {outside:.2f} m, 안쪽 끊김 {len(deep)}, 경계 중 mocap 한계 {near.mean() * 100:.0f}%\n→ {jp}\n→ {pp}')


if __name__ == '__main__':
    main()
