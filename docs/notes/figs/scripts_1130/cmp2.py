import sys, numpy as np, pandas as pd
from scipy.signal import savgol_filter
sys.path.insert(0,'/home/user/Desktop/hypermpc/mlcs_mpc_v2wt/src/mlcs_mpc')
from mlcs_mpc.env.track.track import Track
from mlcs_mpc.env.track import find
S='/tmp/claude-1000/-home-user-Desktop-hypermpc/f5e05cf9-21ff-42ce-8b5b-62d544d934dd/scratchpad'
R=f'{S}/runs1130b/runs_20261130_lab2'; W=f'{S}/w1130'; L=0.33
TR=Track(find('o_track')); LEN=TR.length; SB=np.linspace(0,LEN,124)[:-1]
def prep(t,x,y,yaw,cmd,steer):
    tt=np.arange(t[0],t[-1],0.01); yw=np.interp(tt,t,np.unwrap(yaw)); X=np.interp(tt,t,x); Y=np.interp(tt,t,y)
    TR.reset(); f=np.array([TR.frenet(a,b,c) for a,b,c in zip(X,Y,yw)])
    vx=savgol_filter(X,21,2,deriv=1,delta=0.01); vy=savgol_filter(Y,21,2,deriv=1,delta=0.01)
    return dict(t=tt,s=f[:,0],n=f[:,1],mu=f[:,2],v=np.hypot(vx,vy),cmd=np.interp(tt,t,cmd),st=np.interp(tt,t,steer))
def laps(d):
    m0=np.ceil(d['s'][0]/LEN); m1=np.floor(d['s'][-1]/LEN)
    idx=[int(np.searchsorted(d['s'],m*LEN)) for m in np.arange(m0,m1+1)]; out=[]
    for a,b in zip(idx[:-1],idx[1:]):
        if a==0 or b>=len(d['t'])-1: continue
        if d['v'][a:b].min()<0.8 or d['cmd'][a:b].min()<0.3: continue
        if not np.all(np.diff(d['s'][a:b])>-0.05): continue
        out.append((a,b))
    return out
def real(ids):
    res=[]
    for rid in ids:
        q=pd.read_csv(f'{R}/drive_20261130_{rid}_mocap.csv'); q=q[q.cmd_speed>0.05]
        if len(q)<200: continue
        d=prep(q.time.values,q.x.values,q.y.values,q.yaw.values,q.cmd_speed.values,q.cmd_steer.values)
        res+=[(d,a,b) for a,b in laps(d)]
    return res
def sim(tags):
    res=[]
    for tg in tags:
        q=pd.read_csv(f'{W}/{tg}.csv')
        d=prep(q.t.values,q.x.values+L*np.cos(q.yaw.values),q.y.values+L*np.sin(q.yaw.values),q.yaw.values,q.cmd_speed.values,q.cmd_steer.values)
        res+=[(d,a,b) for a,b in laps(d)]
    return res
def prof(d,a,b,key):
    s=d['s'][a:b]-d['s'][a]; return np.interp(SB,s,d[key][a:b])
def stats(Ls):
    lt=np.array([d['t'][b]-d['t'][a] for d,a,b in Ls])
    n=np.concatenate([d['n'][a:b] for d,a,b in Ls]); mu=np.concatenate([d['mu'][a:b] for d,a,b in Ls])
    s=np.concatenate([d['s'][a:b]%LEN for d,a,b in Ls])
    off=((n>np.interp(s,TR.s,TR.w_left))|(n<-np.interp(s,TR.s,TR.w_right))).mean()*100
    st=np.concatenate([d['st'][a:b] for d,a,b in Ls]); lim=(np.abs(st)>0.399).mean()*100
    V=np.array([prof(d,a,b,'v') for d,a,b in Ls]); N=np.array([prof(d,a,b,'n') for d,a,b in Ls])
    vmax=np.mean([d['v'][a:b].max() for d,a,b in Ls])
    return dict(k=len(lt),lt=lt,nm=n.mean()*100,nr=np.sqrt((n**2).mean())*100,hd=np.degrees(np.sqrt((mu**2).mean())),off=off,lim=lim,V=V,N=N,vmax=vmax)
def rms(a,b): return np.sqrt(np.mean((a-b)**2))
import pandas as pd
for v,rid in [('2.5','162312'),('3.0','161809'),('4.0','162056'),('5.9','162519')]:
    r=stats(real([rid])); Vr=r['V'].mean(0); Nr=r['N'].mean(0)
    sV=np.mean([rms(r['V'][i],np.delete(r['V'],i,0).mean(0)) for i in range(r['k'])]); sN=np.mean([rms(r['N'][i],np.delete(r['N'],i,0).mean(0)) for i in range(r['k'])])*100
    q=pd.read_csv(f'{R}/drive_20261130_{rid}_mocap.csv')
    print(f'\n== v{v} ({rid}, 깨끗한 랩 {r["k"]}, 실차 랩끼리 v {sV:.2f} n {sN:.1f})')
    def row(nm,x,a='',b=''): print(f'{nm:16s} 랩 {np.median(x["lt"]):.2f} [{x["lt"].min():.2f}~{x["lt"].max():.2f}] 최고 {x["vmax"]:.2f} n {x["nm"]:+5.1f}/{x["nr"]:4.1f} 헤딩 {x["hd"]:4.1f} 길밖 {x["off"]:4.1f} 조향끝 {x["lim"]:3.0f} | {a} {b}')
    row('실차',r)
    for k,nm in [('nw','① τ0.15+로우레벨'),('nwf37','①f0.37'),('nwf34','①f0.34'),('nwn','② τ0.15 로우레벨X'),('nw40','③ τ0.4+로우레벨')]:
        x=stats(sim([f'{k}_{v}_{s}' for s in range(3)])); row(nm,x,f'v(s) {rms(x["V"].mean(0),Vr):.2f}',f'n(s) {rms(x["N"].mean(0),Nr)*100:.1f}')
