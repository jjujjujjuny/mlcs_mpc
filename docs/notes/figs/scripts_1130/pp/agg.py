"""비용 J = 랩 + 0.3·길밖% + 0.05·n_rms[cm] + 0.5·조향떨림[1/s] (seed 평균, 충돌·랩 못 채움 = 제외)."""
import json, sys, collections
import numpy as np
MODE = 'prof' if '-p' in sys.argv else 'track'
rows = [json.loads(l) for l in open(sys.argv[1])]
key = lambda r: (r['v_ref'], r.get('a_lat', 0.0), r['ld'])
G = collections.defaultdict(list)
for r in rows:
    G[key(r)].append(r)
def J(rs):
    if any(r.get('err') or r['crashed'] or not np.isfinite(r['lap']) for r in rs):
        return np.inf, None
    m = {k: np.mean([r[k] for r in rs]) for k in ('lap', 'off', 'n_rms', 'n_max', 'n_mean', 'jit', 'v_max', 'sat')}
    m['n_max'] = max(r['n_max'] for r in rs); m['off_max'] = max(r['off'] for r in rs)
    m['lap_sd'] = np.std([l for r in rs for l in r['laps'][1:]])
    if MODE == 'track':     # 상수 속도: 추종 품질 (랩은 v 로 거의 정해짐 — 질러가기를 보상하지 않는다)
        return m['n_rms'] + 0.3 * m['n_max'] + 3 * m['off'] + 5 * m['jit'], m
    # 속도 프로파일: 길 밖 0 · n_max <= 15 cm 를 지키는 가장 빠른 랩
    ok = m['off_max'] == 0 and m['n_max'] <= 15
    return (m['lap'] + 0.02 * m['n_rms'] + 0.2 * m['jit']) if ok else np.inf, m
best = {}
show = '-v' in sys.argv
for k in sorted(G):
    j, m = J(G[k])
    vk = k[:2]
    if show:
        print(k, 'X' if m is None else f"J {j:6.2f} 랩 {m['lap']:5.2f} 길밖 {m['off']:4.1f} n {m['n_mean']:+5.1f}/{m['n_rms']:4.1f} max {m['n_max']:4.1f} 떨림 {m['jit']:4.2f} 끝 {m['sat']:4.1f}")
    if m is not None and j < best.get(vk, (np.inf,))[0]:
        best[vk] = (j, k[2], m)
for vk, (j, ld, m) in sorted(best.items()):
    near = [k[2] for k in G if k[:2] == vk and J(G[k])[0] <= j * 1.1 + 0.05]
    print(f"v_ref {vk[0]:4.2f} a_lat {vk[1]:3.1f} | L_d {ld:.1f} (J+0.15 범위 {min(near):.1f}~{max(near):.1f}) 랩 {m['lap']:5.2f}±{m['lap_sd']:.2f} 최고 {m['v_max']:.2f} 길밖 {m['off']:4.1f} (최대 {m['off_max']:4.1f}) n {m['n_mean']:+5.1f}/{m['n_rms']:4.1f} max {m['n_max']:4.1f} 떨림 {m['jit']:4.2f} 조향끝 {m['sat']:4.1f}%")
