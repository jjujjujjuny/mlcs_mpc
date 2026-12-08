"""HyperPM 재연: 로그의 상태 (M) + P 를 바꿔 스테이지 파라미터가 어떻게 바뀌나. (a) 계획 입력 고리 판정."""
import sys, numpy as np, pandas as pd
sys.path.insert(0, '/home/user/Desktop/hypermpc/mlcs_mpc/hypermpc')
from hyper_params import HyperStage
from q2 import load, DT
H45 = [0.1439, 0.1537, 0.0041, 0.0879, 0.0473, 0.2200, 0.9062, 0.3263, 0.5251, 0.0597,
       0.0629, 1.8213, 0.2746, 0.7151, 1.2219, 0.1049, 4.5620, 1.0, 1.2674, 1.3020,
       0.0634, 1.8083, 0.1022, 0.7395, 1.6569, 3.4561, 57.6707, 1.0, 1.5952, 0.1508]
IDX = dict(By_f=12, Cy_f=13, Dy_f=14, By_r=22, Cy_r=23, Dy_r=24)
N = 60
def dy(p):  return p[:, 14], p[:, 24], p[:, 12] * p[:, 13] * p[:, 14], p[:, 22] * p[:, 23] * p[:, 24]
rows = []
for st, nm in (('132235', 'M_1203 (a)'), ('132632', 'M_1203 (b)'), ('140543', 'M_1203 (c)'), ('140921', 'M_1203 (d)')):
    s, d = load(st)
    hs = HyperStage('/home/user/Desktop/hypermpc/mlcs_mpc/data/hyper/M_1203.npz', N, DT, H45, v_min=1.0, blend=0.5)
    t = s.t.values
    X = np.zeros((len(s), 9)); X[:, 3] = s.vx0; X[:, 5] = s.r0; X[:, 4] = 0.1537 * s.r0; X[:, 7] = s.ws0; X[:, 8] = s.d0
    ks = np.array([0, 10, 20, 30]); tst = DT * np.arange(N + 1)
    for i in range(len(s)):
        hs.observe(t[i], X[i])
        r = s.iloc[i]
        if i == 0 or not r.valid or r.vx_kf0 < 1.5 or r.near_col:
            continue
        p = s.iloc[i - 1]
        # 직전 계획 (스테이지 0/10/20/30 만 기록 → 선형 보간)
        ws_p = np.interp(tst, DT * ks, [p.ws0, p.ws10, p.ws20, p.ws30]); de_p = np.interp(tst, DT * ks, [p.d0, p.d10, p.d20, p.d30])
        out = {}
        for lab, (wsq, deq) in {
            '계획 P (재연)': (ws_p, de_p),
            '실제 P (그 뒤 실제 ws·δ)': (np.interp(tst, DT * ks, [r.ws0, r.ws_act10, r.ws_act20, r.ws_act30]),
                                    np.interp(tst, DT * ks, [r.dl_act0, r.dl_act10, r.dl_act20, r.dl_act30])),
            '지금 값 유지 P': (np.full(N + 1, r.ws0), np.full(N + 1, r.d0)),
        }.items():
            hs.plan = (t[i - 1], wsq, deq)
            pk, a = hs.stage_params(t[i], X[i])
            f, rr, bf, br = dy(pk)
            out[lab] = (f[[0, 10, 20, 30]], rr[[0, 10, 20, 30]], bf[[0, 10, 20, 30]], br[[0, 10, 20, 30]])
        rows.append(dict(run=nm, sm=r.sm, entry=(-1.0 < r.sm < 2.5), log_Dyf0=r.Dyf0, log_Dyf10=r.Dyf10, log_Dyf30=r.Dyf30,
                         **{f'{lab}|{q}{k}': out[lab][j][m] for lab in out for j, q in enumerate(['Dyf', 'Dyr', 'BCDf', 'BCDr']) for m, k in enumerate([0, 10, 20, 30])}))
R = pd.DataFrame(rows)
if __name__ != "__main__": raise SystemExit
R.to_pickle('q2b.pkl')
pd.set_option('display.width', 250)
for ent, g in R.groupby('entry'):
    print('== 코너 진입' if ent else '== 다른 구간', len(g), '풀이')
    print('  로그 Dyf0/10/30', g.log_Dyf0.mean().round(3), g.log_Dyf10.mean().round(3), g.log_Dyf30.mean().round(3))
    for lab in ['계획 P (재연)', '실제 P (그 뒤 실제 ws·δ)', '지금 값 유지 P']:
        print(f'  {lab:22s}', ' '.join(f"{q}:" + '/'.join(f"{g[f'{lab}|{q}{k}'].mean():.3f}" for k in (0, 10, 20, 30)) for q in ['Dyf', 'Dyr', 'BCDf', 'BCDr']))
