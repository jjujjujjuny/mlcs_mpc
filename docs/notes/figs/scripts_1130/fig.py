exec(open('cmp.py').read().split("RUNS={")[0])
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
fs=[f for f in fm.findSystemFonts() if 'Nanum' in f or ('Noto' in f and 'Sans' in f and 'CJK' in f)]
fm.fontManager.addfont(fs[0]); plt.rcParams['font.family']=fm.FontProperties(fname=fs[0]).get_name(); plt.rcParams['axes.unicode_minus']=False
C={'s100t15':('#1f77b4','시뮬 ① 식별한 차 (바퀴 τ0.15) + 로우레벨'),'s100t15n':('#ff7f0e','시뮬 ② 식별한 차, 로우레벨 없음'),'s100t40':('#2ca02c','시뮬 ③ 바퀴 τ0.4 (= MPC 모델) + 로우레벨')}
fig,ax=plt.subplots(2,2,figsize=(14,7.5),sharex=True)
for j,(v,ids) in enumerate([('4.0',['134030','134220']),('4.8',['133816'])]):
    r=stats(real(ids)); m,s=r['V'].mean(0),r['V'].std(0); mn,sn=r['N'].mean(0)*100,r['N'].std(0)*100
    ax[0,j].fill_between(SB,m-s,m+s,color='k',alpha=0.15); ax[0,j].plot(SB,m,'k',lw=2.2,label=f'실차 11-30 ({r["k"]} 랩, ±1σ)')
    ax[1,j].fill_between(SB,mn-sn,mn+sn,color='k',alpha=0.15); ax[1,j].plot(SB,mn,'k',lw=2.2)
    for k,(c,lab) in C.items():
        x=stats(sim([f'sw_{k}_{v}_{i}' for i in range(3)]))
        ax[0,j].plot(SB,x['V'].mean(0),c=c,lw=1.4,label=f'{lab} — v RMSE {rms(x["V"].mean(0),m):.2f}')
        ax[1,j].plot(SB,x['N'].mean(0)*100,c=c,lw=1.4)
    ax[0,j].set_title(f'O자 v_max {v} — MPC τ0.4/dec 2.5, 중앙선 5·1 (실차와 같음)'); ax[0,j].set_ylabel('속도 m/s (앞축, mocap)'); ax[0,j].legend(fontsize=8,loc='lower center')
    ax[1,j].set_ylabel('횡오차 n cm (+ 왼쪽)'); ax[1,j].set_xlabel('s (m)'); ax[1,j].axhline(0,c='gray',lw=0.6)
    for a in ax[:,j]: a.grid(alpha=0.3)
fig.tight_layout(); fig.savefig('/home/user/Desktop/hypermpc/mlcs_mpc_v2wt/docs/notes/figs/otrack_1130_real_vs_sim.png',dpi=110)
