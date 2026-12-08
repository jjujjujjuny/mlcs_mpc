"""첫 코너 낙관 분해 (12-08 solve_stats 61 열). 계획 (풀이 시각 t 의 스테이지 k) vs 실제 (t + k·dt 의 측정)."""
import numpy as np, pandas as pd, importlib.util, sys
_sp = importlib.util.spec_from_file_location('hc', '/home/user/Desktop/hypermpc/mlcs_mpc/src/mlcs_mpc/mlcs_mpc/hmpc_core.py')
hc = importlib.util.module_from_spec(_sp); _sp.loader.exec_module(hc)
TR = hc.Track('/home/user/Desktop/hypermpc/mlcs_mpc/lab_map/data/tracks/megalab_wide3/prep_megalab_wide3.csv'); LEN = TR.length
L, DT = 0.33, 0.033
MC, MA = [0, .2, .3, .4], [0, .2021, .2972, .3776]
RUNS = {'132235': 'M_1203 (a)', '132446': '상수', '132632': 'M_1203 (b)', '140543': 'M_1203 (c)', '140921': 'M_1203 (d)', '140722': 'N_1204'}
TAG = {'132446': 'con_v59', '140543': 'con_v59'}   # ★ 태그 ≠ 조건: 140543 은 M_1203

def steer_real(t, cmd):
    """명령 조향 (act 단위) → 서보 20 ms 지연 + 2.5 rad/s (로우레벨 12-04 모델)"""
    a = np.sign(cmd) * np.interp(np.abs(cmd), MC, MA)
    tt = np.arange(t[0], t[-1], 0.001); c = np.interp(tt - 0.02, t, a)
    d = np.zeros_like(tt)
    for i in range(1, len(tt)):
        d[i] = d[i-1] + np.clip(c[i] - d[i-1], -2.5e-3, 2.5e-3)
    return tt, d

def load(stamp):
    tag = TAG.get(stamp, 'hpm_v59')
    s = pd.read_csv(f'data/logs/20261208_{stamp}_{tag}_solve_stats.csv')
    d = pd.read_csv(f'data/drive_20261208_{stamp}_{tag}.csv')
    d = d[np.isfinite(d.stamp)]
    dc = d[d.cmd_steer.notna()]
    tt, dr = steer_real(dc.stamp.values, dc.cmd_steer.values)
    s = s[s.status == 0].copy()
    s['sm'] = (s.s0 + 1e-9) % LEN
    s['sm'] = np.where(s.sm > LEN - 2.0, s.sm - LEN, s.sm)
    t = s.t.values
    for k in (10, 20, 30):
        tk = t + k * DT
        s[f'n_act{k}'] = np.interp(tk, t, s.n0.values)
        s[f'r_act{k}'] = np.interp(tk, t, s.r0.values)
        s[f'vx_act{k}'] = np.interp(tk, d.stamp.values, d.kf_vx.values)         # mocap KF (붕괴 없음)
        s[f'ws_act{k}'] = np.interp(tk, t, s.ws0.values)                         # 바퀴 (붕괴 있음)
        s[f'dl_act{k}'] = np.interp(tk, tt, dr)                                   # 실제 조향 (명령 → 서보 모델)
        s[f'Dyf_rea{k}'] = np.interp(tk, t, s.Dyf0.values)                       # 그 시각에 HyperPM 이 실제 이력으로 낸 값
        s[f'BCDf_rea{k}'] = np.interp(tk, t, s.BCDf0.values)
        s[f'BCDr_rea{k}'] = np.interp(tk, t, s.BCDr0.values)
        s[f'Dyr_rea{k}'] = np.interp(tk, t, s.Dyr0.values)
    s['vx_kf0'] = np.interp(t, d.stamp.values, d.kf_vx.values)
    s['dl_act0'] = np.interp(t, tt, dr)
    s['valid'] = (t + 30 * DT) < t[-1]
    # 붕괴 근처 (±0.5 s) 표시
    col = d.stamp[(d.kf_vx > 1.5) & (d.vx_kf < 0.3) & d.cmd_speed.notna()].values
    s['near_col'] = [bool(len(col) and np.min(np.abs(col - x)) < 0.6) for x in t]
    return s, d

if __name__ == '__main__':
    out = []
    for st, nm in RUNS.items():
        s, d = load(st)
        w = s[(s.sm > -1.0) & (s.sm < 2.5) & s.valid & (s.vx_kf0 > 1.0)]
        wc = w[~w.near_col]
        o = s[((s.sm > 4) & (s.sm < 9)) & s.valid & (s.vx_kf0 > 1.0) & ~s.near_col]   # 비교: 다른 구간
        for lab, q in (('코너 진입', wc), ('다른 구간', o)):
            k = 10
            kp = q[f'r{k}'] / q[f'vx{k}']; ka = q[f'r_act{k}'] / q[f'vx_act{k}']
            out.append(dict(run=nm, 구간=lab, 풀이수=len(q),
                dn10_cm=100 * (q.n10 - q.n_act10).mean(), dn20_cm=100 * (q.n20 - q.n_act20).mean(), dn30_cm=100 * (q.n30 - q.n_act30).mean(),
                dr10=(q.r10 - q.r_act10).mean(), dvx10=(q.vx10 - q.vx_act10).mean(),
                d10_plan=q.d10.mean(), d10_real=q.dl_act10.mean(), dref0=q.dref0.mean(),
                kap_plan=kp.mean(), kap_act=ka.mean(),
                Dyf10_plan=q.Dyf10.mean(), Dyf10_rea=q.Dyf_rea10.mean(), BCDf10_plan=q.BCDf10.mean(), BCDf10_rea=q.BCDf_rea10.mean(),
                BCDr10_plan=q.BCDr10.mean(), BCDr10_rea=q.BCDr_rea10.mean(), Dyr10_plan=q.Dyr10.mean(), Dyr10_rea=q.Dyr_rea10.mean(),
                vx_in=q.vx_kf0.mean(), 붕괴근처뺌=int(w.near_col.sum())))
    T = pd.DataFrame(out)
    pd.set_option('display.width', 250); pd.set_option('display.max_columns', 40)
    print(T.round(3).T.to_string())
