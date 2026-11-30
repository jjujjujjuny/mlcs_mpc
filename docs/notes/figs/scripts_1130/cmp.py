import sys, numpy as np, pandas as pd
from scipy.signal import savgol_filter
sys.path.insert(0,'/home/user/Desktop/hypermpc/mlcs_mpc_v2wt/src/mlcs_mpc')
from mlcs_mpc.env.track.track import Track
from mlcs_mpc.env.track import find
S='/tmp/claude-1000/-home-user-Desktop-hypermpc/f5e05cf9-21ff-42ce-8b5b-62d544d934dd/scratchpad'
R=f'{S}/runs1130/runs_20261130_lab1'; W=f'{S}/w1130'; L=0.33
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
RUNS={'4.8':['133816'],'4.0':['134030','134220']}
SIMS=lambda k,v:[f'{k}_{v}',f'{k}_{v}_s1',f'{k}_{v}_s2']
for v,ids in RUNS.items():
    r=stats(real(ids)); Vr=r['V'].mean(0); Nr=r['N'].mean(0)
    # 실차 자기 변동: 랩 하나 vs 나머지 평균
    selfV=np.mean([rms(r['V'][i],np.delete(r['V'],i,0).mean(0)) for i in range(r['k'])]) if r['k']>2 else np.nan
    selfN=np.mean([rms(r['N'][i],np.delete(r['N'],i,0).mean(0)) for i in range(r['k'])])*100 if r['k']>2 else np.nan
    print(f'\n=== v_max {v}  실차 {ids} 깨끗한 랩 {r["k"]}')
    print(f'{"":10s} 랩수 랩 중앙 [범위]       n 평균/rms cm  헤딩°  길밖%  조향끝%  최고속  | v(s) RMSE  n(s) RMSE cm')
    def row(name,x,dv='',dn=''):
        print(f'{name:10s} {x["k"]:3d}  {np.median(x["lt"]):.2f} [{x["lt"].min():.2f}~{x["lt"].max():.2f}]  {x["nm"]:+5.1f}/{x["nr"]:4.1f}   {x["hd"]:4.1f}  {x["off"]:5.1f}  {x["lim"]:5.0f}   {x["vmax"]:.2f}  | {dv}  {dn}')
    row('실차',r,f'(자기 {selfV:.2f})',f'(자기 {selfN:.1f})')
    for k in ['old','oldnone','new','newnone']:
        x=stats(sim(SIMS(k,v))); row(k,x,f'{rms(x["V"].mean(0),Vr):.2f} m/s',f'{rms(x["N"].mean(0),Nr)*100:.1f}')
    np.save(f'{W}/prof_{v}.npy',dict(real=r,**{k:stats(sim(SIMS(k,v))) for k in ['old','oldnone','new','newnone']}),allow_pickle=True)
