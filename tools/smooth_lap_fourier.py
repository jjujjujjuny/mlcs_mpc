#!/usr/bin/env python3
"""
smooth_lap_fourier.py — 손으로 몬 경로 기록 한 바퀴를 푸리에 저역 통과로 다듬는다 (11-30, lab1130).

  python3 tools/smooth_lap_fourier.py <path_..._all.csv>                K 별 R_min·원본 편차 표
  python3 tools/smooth_lap_fourier.py <path_..._all.csv> 10 <out.csv>  K=10 으로 저장

track_from_lap 의 스플라인 평활화는 손 흔들림 (진폭 2 cm, 파장 0.5 m 쯤 → 곡률이 커 보임) 을 못 걷어
'통과 못 함' 으로 끝났다. 닫힌 곡선을 x+iy 의 푸리에 급수로 보고 K 번째 고조파까지만 남기면
파장 L/K 보다 짧은 흔들림만 빠지고 모양은 남는다. 저장한 선은 이음매를 직선 위로 옮긴 뒤
`./drive.sh laptrack <out> <이름> --smooth 0.01` 로 트랙을 만든다.
"""
import numpy as np, sys, os
sys.path.insert(0, os.path.expanduser('~/mlcs_mpc/tools')); import track_from_lap as tfl
src = sys.argv[1]
P = tfl.load_lap_csv(src); _l = tfl.split_laps(P); P = P[_l[0][0]:_l[0][1]] if _l else P
if np.hypot(*(P[0]-P[-1])) < 0.15: P = P[:-1]
Q = np.vstack([P, P[:1]]); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]; L = s[-1]
M = 2048; t = np.linspace(0, L, M, endpoint=False)
z = np.interp(t, s, Q[:, 0]) + 1j * np.interp(t, s, Q[:, 1])
F = np.fft.fft(z)
lap = P
def make(K):
    G = np.zeros_like(F); G[:K+1] = F[:K+1]; G[-K:] = F[-K:]
    w = np.fft.ifft(G)
    d1 = np.gradient(w) ; d2 = np.gradient(d1)
    k = (d1.real*d2.imag - d1.imag*d2.real) / np.abs(d1)**3
    c = np.c_[w.real, w.imag]
    dev = tfl.dist_to_polyline(lap, c[::4])
    return c, k, dev
for K in range(6, 31, 2):
    c, k, dev = make(K)
    print(f'K {K:2d} (최소 파장 {L/K:4.2f} m)  R_min {1/np.abs(k).max():.3f}  원본 rms {np.sqrt(np.mean(dev**2)):.3f} 최대 {dev.max():.3f}')
if len(sys.argv) > 3:
    c, k, dev = make(int(sys.argv[2]))
    np.savetxt(sys.argv[3], np.vstack([c[::8], c[:1]]), fmt='%.4f', delimiter=',', header='x,y', comments='# ')
