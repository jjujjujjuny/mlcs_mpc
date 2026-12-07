# flatten_track.py — prep 중심선을 Fourier(K=12) 로 맞춘 뒤 |κ| ≤ KMAX·mocap 상자 안으로 최소 변경 (11-30 megalab_wide S자 펴기).
#   python3 tools/flatten_track.py 0.85  → flat_0.85.csv (x,y) → waypoints/megalab_wide_smooth.csv → track_from_lap → preptrack --reverse
import numpy as np, sys
from scipy.optimize import minimize
KMAX=float(sys.argv[1]) if len(sys.argv)>1 else 1.0
SRC=sys.argv[sys.argv.index('--from')+1] if '--from' in sys.argv else '/home/mlcs/mlcs_mpc/lab_map/data/tracks/megalab_wide/prep_megalab_wide.csv'
c=np.genfromtxt(SRC,delimiter=',',names=True)   # 시작 모양 (--from: s,x,y,... 표)
x0,y0=c['x'],c['y']
# 호 길이 매개변수 t∈[0,2π)
seg=np.hypot(np.diff(np.r_[x0,x0[0]]),np.diff(np.r_[y0,y0[0]])); L=seg.sum()
t0=2*np.pi*np.r_[0,np.cumsum(seg)[:-1]]/L
K=int(sys.argv[sys.argv.index('--K')+1]) if '--K' in sys.argv else 12   # ★ 12-04 --K N: Fourier 차수 (기본 12)
def basis(t):
    k=np.arange(1,K+1)
    return np.cos(np.outer(t,k)),np.sin(np.outer(t,k))
C0,S0=basis(t0)
A=np.hstack([np.ones((len(t0),1)),C0,S0])
px=np.linalg.lstsq(A,x0,rcond=None)[0]; py=np.linalg.lstsq(A,y0,rcond=None)[0]
M=600; T=np.linspace(0,2*np.pi,M,endpoint=False); C,S=basis(T); k=np.arange(1,K+1)
def curve(p):
    ax,bx,ay,by=p[1:K+1],p[K+1:2*K+1],p[2*K+2:3*K+2],p[3*K+2:]
    X=p[0]+C@ax+S@bx; Y=p[2*K+1]+C@ay+S@by
    dX=-S@(k*ax)+C@(k*bx); dY=-S@(k*ay)+C@(k*by)
    ddX=-C@(k*k*ax)-S@(k*k*bx); ddY=-C@(k*k*ay)-S@(k*k*by)
    sp=np.hypot(dX,dY); kap=(dX*ddY-dY*ddX)/sp**3
    return X,Y,kap,sp
p0=np.r_[px,py]
X0,Y0,_,_=curve(p0)
# ★ 12-01: 상자 대신 mocap 경계 다각형 (기본 lab_map/data/boundary/mocap_20261201.json, --boundary 로 바꿈).
#   11-30 megalab_wide 는 상자 x −2.15~2.02, y −2.85~2.62 로 만들었다 (git 0353b40).
import json, os
from matplotlib.path import Path as _MPath
_BP = sys.argv[sys.argv.index('--boundary')+1] if '--boundary' in sys.argv else \
    os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'lab_map/data/boundary/mocap_20261201.json')
BV = np.array([[q['x'], q['y']] for q in json.load(open(_BP))['boundary']['vertices']])
_BPATH = _MPath(BV)
CL_MARGIN = float(sys.argv[sys.argv.index('--margin')+1]) if '--margin' in sys.argv else 0.10   # 중심선은 경계에서 이만큼 안쪽
# ★ 12-01 --pull X Y S0 S1 [KMAX [MARGIN]] (여러 번 줄 수 있다): 시작 모양의 s ∈ [S0, S1] 구간을 점 (X, Y) 쪽으로 끌어당긴
#   모양을 목표로 (가운데가 가장 많이, 양끝은 0 으로 매끄럽게). 그 구간만 곡률 한계 KMAX·경계 여유 MARGIN 을 따로 줄 수 있다.
#   경계·곡률 벌점이 들어갈 수 있는 만큼만 들어가게 막는다.
#   lab1201: 첫 U턴을 (3, 0) 쪽 오목한 경계로, 위쪽 U턴은 반경을 키워 (KMAX 작게) 왼쪽으로 넓게.
_s0 = np.r_[0, np.cumsum(np.hypot(np.diff(X0), np.diff(Y0)))]
_s0 = _s0 / (_s0[-1] + np.hypot(X0[0] - X0[-1], Y0[0] - Y0[-1])) * L     # 시작 모양 s 와 같은 축척
KLIM = np.full(M, KMAX); MLIM = np.full(M, CL_MARGIN)
_DX = np.zeros(M); _DY = np.zeros(M)
_args = sys.argv[1:]
for _i, _a in enumerate(_args):
    if _a != '--pull':
        continue
    _v = []
    for _b in _args[_i + 1:]:
        try:
            _v.append(float(_b))
        except ValueError:
            break
    PX, PY, PS0, PS1 = _v[:4]
    _w = np.where((_s0 >= PS0) & (_s0 <= PS1), np.sin(np.pi * (_s0 - PS0) / (PS1 - PS0)) ** 2, 0.0)
    _j = int(np.argmin(np.where(_w > 0, np.hypot(X0 - PX, Y0 - PY), np.inf)))    # 구간에서 목표에 가장 가까운 점
    _DX += _w * (PX - X0[_j]); _DY += _w * (PY - Y0[_j])
    if len(_v) > 4:
        KLIM = np.where(_w > 0.05, _v[4], KLIM)
    if len(_v) > 5:
        MLIM = np.where(_w > 0.05, _v[5], MLIM)
# --straight S0 S1 [KMAX] (여러 번): 시작 모양 s ∈ [S0, S1] (S0 > S1 이면 0 을 넘어 감김) 을 곧게 — 곡률 한계 KMAX (기본 0.08)
for _i, _a in enumerate(_args):
    if _a != '--straight':
        continue
    _v = []
    for _b in _args[_i + 1:]:
        try:
            _v.append(float(_b))
        except ValueError:
            break
    _m = ((_s0 >= _v[0]) & (_s0 <= _v[1])) if _v[0] <= _v[1] else ((_s0 >= _v[0]) | (_s0 <= _v[1]))
    KLIM = np.where(_m, min(_v[2] if len(_v) > 2 else 0.08, KMAX), KLIM)
# ★ 12-04 --kband S0 S1 KLO KHI (여러 번): 시작 모양 s ∈ [S0, S1] (S0 > S1 이면 감김) 의 곡률을 [KLO, KHI] 안으로 (벌점).
#   megalab_wide3: 직선 끝 S 자 (κ −0.41 ↔ +0.27) 를 부호 바뀜 없이 0 ≤ κ ≤ 작은 값으로. --straight 와 달리 아래·위 한계를 따로 준다
KLO = np.full(M, -np.inf); KHI = np.full(M, np.inf)
for _i, _a in enumerate(_args):
    if _a != '--kband':
        continue
    _v = [float(_b) for _b in _args[_i + 1:_i + 5]]
    _m = ((_s0 >= _v[0]) & (_s0 <= _v[1])) if _v[0] <= _v[1] else ((_s0 >= _v[0]) | (_s0 <= _v[1]))
    KLO = np.where(_m, _v[2], KLO); KHI = np.where(_m, _v[3], KHI)
_KB = np.isfinite(KLO) | np.isfinite(KHI)
XS, YS = X0.copy(), Y0.copy()          # 끌기 전 (그림용)
X0 = X0 + _DX; Y0 = Y0 + _DY
def signed_in(X, Y):
    """경계까지 거리, 안쪽 +."""
    P = np.c_[X, Y]; A = BV; B = np.roll(BV, -1, axis=0); AB = B - A
    t = np.clip(((P[:, None, :] - A[None]) * AB[None]).sum(-1) / (AB ** 2).sum(-1)[None], 0, 1)
    d = np.hypot(*(P[:, None, :] - (A[None] + t[..., None] * AB[None])).transpose(2, 0, 1)).min(1)
    return np.where(_BPATH.contains_points(P), d, -d)
def f(p):
    X,Y,kap,sp=curve(p)
    dev=np.mean((X-X0)**2+(Y-Y0)**2)
    kp=np.mean(np.maximum(np.abs(kap)-KLIM,0)**2)
    if _KB.any():
        kp=kp+np.mean(np.maximum(KLO-kap,0)**2+np.maximum(kap-KHI,0)**2)
    bx=np.mean(np.maximum(MLIM-signed_in(X,Y),0)**2)
    spd=np.var(sp/sp.mean())
    return dev+300*kp+3000*bx+0.01*spd
r=minimize(f,p0,method='L-BFGS-B',options=dict(maxiter=4000,maxfun=400000))
X,Y,kap,sp=curve(r.x)
print(r.message, 'max|κ|',abs(kap).max().round(3),'R_min',(1/abs(kap).max()).round(3),'max dev',np.sqrt((X-X0)**2+(Y-Y0)**2).max().round(3),
      '경계까지 최소',signed_in(X,Y).min().round(3),'len',(sp.mean()*2*np.pi).round(2))
# 등간격 재샘플 0.1 m 로 저장
s=np.r_[0,np.cumsum(np.hypot(np.diff(np.r_[X,X[0]]),np.diff(np.r_[Y,Y[0]])))]
q=np.arange(0,s[-1],0.1)
xs=np.interp(q,s,np.r_[X,X[0]]); ys=np.interp(q,s,np.r_[Y,Y[0]])
np.savetxt(f'flat_{KMAX}.csv',np.c_[xs,ys],delimiter=',',header='x,y',fmt='%.4f')
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig,ax=plt.subplots(1,2,figsize=(13,6))
ax[0].plot(XS,YS,'--',c='gray',label='before'); ax[0].plot(X0,Y0,':',c='orange',label='target (pulled)'); ax[0].plot(X,Y,label='after')
ax[0].plot(*np.r_[BV,BV[:1]].T,ls=':',c='k',lw=0.8)
ax[0].axis('equal');ax[0].legend()
_,_,k0,_=curve(p0)
ax[1].plot(k0,c='gray');ax[1].plot(kap);ax[1].axhline(KMAX,ls=':');ax[1].axhline(-KMAX,ls=':')
plt.savefig(f'flat_{KMAX}.png',dpi=70)

# ── 전처리 없이 바로 MPC 표 (11-30): 위 Fourier 곡선에서 s·heading·곡률을 해석적으로 ─────
#   python3 tools/flatten_track.py 0.85 --prep megalab_wide
#   → lab_map/data/tracks/<이름>/prep_<이름>.csv (s,x,y,heading,curvature,track_width,w_left,w_right)
#   저자 전처리 (splprep s=2.0, 20 cm 재샘플) 는 곡률을 바꾼다 (이 트랙: 설계 R 1.17 → 0.93).
if '--prep' in sys.argv:
    import os
    name = sys.argv[sys.argv.index('--prep') + 1]
    TT = np.linspace(0, 2 * np.pi, 20000, endpoint=False)
    k_ = np.arange(1, K + 1)
    Cd, Sd = np.cos(np.outer(TT, k_)), np.sin(np.outer(TT, k_))
    p = r.x
    ax_, bx_, ay_, by_ = p[1:K + 1], p[K + 1:2 * K + 1], p[2 * K + 2:3 * K + 2], p[3 * K + 2:]
    Xd = p[0] + Cd @ ax_ + Sd @ bx_; Yd = p[2 * K + 1] + Cd @ ay_ + Sd @ by_
    dX = -Sd @ (k_ * ax_) + Cd @ (k_ * bx_); dY = -Sd @ (k_ * ay_) + Cd @ (k_ * by_)
    ddX = -Cd @ (k_ * k_ * ax_) - Sd @ (k_ * k_ * bx_); ddY = -Cd @ (k_ * k_ * ay_) - Sd @ (k_ * k_ * by_)
    sp_ = np.hypot(dX, dY)
    sd = np.r_[0, np.cumsum(sp_ * (TT[1] - TT[0]))]
    Ltot = sd[-1]
    SS = np.arange(0, Ltot - 0.025, 0.05)
    Ti = np.interp(SS, sd, np.r_[TT, 2 * np.pi])
    f_ = lambda a: np.interp(Ti, TT, a, period=2 * np.pi)
    xs, ys = f_(Xd), f_(Yd)
    hd = np.unwrap(np.arctan2(f_(dY), f_(dX)))
    kd = f_((dX * ddY - dY * ddX) / sp_ ** 3)
    HW, MRG, WMAX = 0.30, 0.10, 0.50
    def wall(sign):
        nx, ny = -np.sin(hd) * sign, np.cos(hd) * sign
        w = np.full(len(xs), WMAX)
        for j in range(len(xs)):
            for ww in np.arange(WMAX, 0.0, -0.01):
                px, py = xs[j] + (ww - MRG) * nx[j], ys[j] + (ww - MRG) * ny[j]
                if _BPATH.contains_point((px, py)):
                    w[j] = ww; break
            w[j] = max(w[j], HW)
        n = 10      # ±0.5 m 최소 (부드럽게)
        return np.array([w[[(j + i) % len(w) for i in range(-n, n + 1)]].min() for j in range(len(w))])
    wl, wr = wall(+1), wall(-1)
    # ★ 12-03 --wright-max S0 S1 W / --wleft-max S0 S1 W (여러 번): 새 트랙 s ∈ [S0, S1] 의 오른쪽/왼쪽 벽을 W 이하로.
    #   megalab_wide2: mocap 이 약한 곳은 중심선이 아니라 빠를 때 차가 바깥으로 밀려나는 자리 (12-01 끊김 7 번 모두
    #   중심선 바깥 0.19~0.37 m). 중심선을 당기면 벽이 0.50 으로 넓어져 차가 다시 거기까지 간다 → 그 구간 바깥 벽을 묶는다
    _a = sys.argv[1:]
    for _i, _k in enumerate(_a):
        if _k in ('--wright-max', '--wleft-max'):
            _s0, _s1, _w = map(float, _a[_i + 1:_i + 4])
            _m = (SS >= _s0) & (SS <= _s1)
            if _k == '--wright-max':
                wr = np.where(_m, np.minimum(wr, _w), wr)
            else:
                wl = np.where(_m, np.minimum(wl, _w), wl)
    # ★ 12-04 --wramp D: 벽이 좁아지는 곳 앞 (진행 방향 s 증가) D m 에 걸쳐 코사인으로 미리 좁힌다 (넓히기는 그대로 — 벽은 줄기만 한다).
    #   megalab_wide3: wide2 는 --wright-max 때문에 코너 입구에서 오른쪽 벽이 0.4 m 만에 0.50 → 0.30 (계단) 이었다
    if '--wramp' in sys.argv:
        D = float(sys.argv[sys.argv.index('--wramp') + 1])
        ds = SS[1] - SS[0]; nr = int(round(D / ds))
        g = 0.5 * (1 - np.cos(np.pi * np.arange(1, nr + 1) / nr))      # 0 → 1 (앞쪽 좁은 점에서 멀수록 1)
        def ramp(w):
            out = w.copy()
            for j in range(len(w)):
                wk = w[(j + np.arange(1, nr + 1)) % len(w)]
                out[j] = min(w[j], (wk + (WMAX - wk) * g).min())
            return out
        wl, wr = ramp(wl), ramp(wr)
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    os.makedirs(os.path.join(root, 'lab_map/data/tracks', name), exist_ok=True)
    out = os.path.join(root, 'lab_map/data/tracks', name, f'prep_{name}.csv')
    hd = np.arctan2(np.sin(hd), np.cos(hd))     # 저자 형식처럼 (-π, π]
    np.savetxt(out, np.c_[SS, xs, ys, hd, kd, np.full(len(xs), 2 * HW), wl, wr], delimiter=',',
               header='s,x,y,heading,curvature,track_width,w_left,w_right', comments='', fmt='%.6f')
    print(f'→ {out}: {len(xs)} 점, 길이 {Ltot:.2f} m, R_min {1 / abs(kd).max():.3f} m, '
          f'벽 왼쪽 {wl.min():.2f}~{wl.max():.2f} 오른쪽 {wr.min():.2f}~{wr.max():.2f}')
