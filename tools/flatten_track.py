# flatten_track.py — prep 중심선을 Fourier(K=12) 로 맞춘 뒤 |κ| ≤ KMAX·mocap 상자 안으로 최소 변경 (11-30 megalab_wide S자 펴기).
#   python3 tools/flatten_track.py 0.85  → flat_0.85.csv (x,y) → waypoints/megalab_wide_smooth.csv → track_from_lap → preptrack --reverse
import numpy as np, sys
from scipy.optimize import minimize
KMAX=float(sys.argv[1]) if len(sys.argv)>1 else 1.0
c=np.genfromtxt('/home/mlcs/mlcs_mpc/lab_map/data/tracks/megalab_wide/prep_megalab_wide.csv',delimiter=',',names=True)
x0,y0=c['x'],c['y']
# 호 길이 매개변수 t∈[0,2π)
seg=np.hypot(np.diff(np.r_[x0,x0[0]]),np.diff(np.r_[y0,y0[0]])); L=seg.sum()
t0=2*np.pi*np.r_[0,np.cumsum(seg)[:-1]]/L
K=12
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
BX=(-2.15,2.02); BY=(-2.85,2.62)   # 중심선 상자 (차 중심 상자 x≤2.12,y≤2.72 에서 0.1 안쪽)
def f(p):
    X,Y,kap,sp=curve(p)
    dev=np.mean((X-X0)**2+(Y-Y0)**2)
    kp=np.mean(np.maximum(np.abs(kap)-KMAX,0)**2)
    bx=np.mean(np.maximum(BX[0]-X,0)**2+np.maximum(X-BX[1],0)**2+np.maximum(BY[0]-Y,0)**2+np.maximum(Y-BY[1],0)**2)
    spd=np.var(sp/sp.mean())
    return dev+300*kp+3000*bx+0.01*spd
r=minimize(f,p0,method='L-BFGS-B',options=dict(maxiter=4000,maxfun=400000))
X,Y,kap,sp=curve(r.x)
print(r.message, 'max|κ|',abs(kap).max().round(3),'R_min',(1/abs(kap).max()).round(3),'max dev',np.sqrt((X-X0)**2+(Y-Y0)**2).max().round(3),
      'box',X.min().round(2),X.max().round(2),Y.min().round(2),Y.max().round(2),'len',(sp.mean()*2*np.pi).round(2))
# 등간격 재샘플 0.1 m 로 저장
s=np.r_[0,np.cumsum(np.hypot(np.diff(np.r_[X,X[0]]),np.diff(np.r_[Y,Y[0]])))]
q=np.arange(0,s[-1],0.1)
xs=np.interp(q,s,np.r_[X,X[0]]); ys=np.interp(q,s,np.r_[Y,Y[0]])
np.savetxt(f'flat_{KMAX}.csv',np.c_[xs,ys],delimiter=',',header='x,y',fmt='%.4f')
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig,ax=plt.subplots(1,2,figsize=(13,6))
ax[0].plot(X0,Y0,'--',c='gray',label='before'); ax[0].plot(X,Y,label='after')
ax[0].add_patch(plt.Rectangle((BX[0],BY[0]),BX[1]-BX[0],BY[1]-BY[0],fill=False,ls=':'))
ax[0].axis('equal');ax[0].legend()
_,_,k0,_=curve(p0)
ax[1].plot(k0,c='gray');ax[1].plot(kap);ax[1].axhline(KMAX,ls=':');ax[1].axhline(-KMAX,ls=':')
plt.savefig(f'flat_{KMAX}.png',dpi=70)
