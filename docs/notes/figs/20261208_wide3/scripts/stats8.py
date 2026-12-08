import numpy as np, pandas as pd
from scipy import stats
L = pd.read_csv('out/laps.csv'); L.columns=['run','model','vmax','trk','lap','lap_t','col']
L = L[(L.vmax==5.9) & L.model.isin(['M_1203','상수'])].copy(); L['day']=L.run.str[:4]
L0 = L[L.col==0]
def stat(D): return np.mean([g[g.model=='M_1203'].lap_t.mean()-g[g.model=='상수'].lap_t.mean() for _,g in D.groupby('day')])
for nm,D in (('전부',L),('붕괴 랩 뺌',L0)):
    print('==',nm)
    for day,g in D.groupby('day'):
        a,b=g[g.model=='M_1203'].lap_t,g[g.model=='상수'].lap_t
        print(f'  {day}: M {a.mean():.3f} (n{len(a)}) 상수 {b.mean():.3f} (n{len(b)})  평균 차 {a.mean()-b.mean():+.3f} 중앙 차 {a.median()-b.median():+.3f}  MW p={stats.mannwhitneyu(a,b).pvalue:.3g} Welch p={stats.ttest_ind(a,b,equal_var=False).pvalue:.3g}')
    rng=np.random.default_rng(0); obs=stat(D); cnt=0; Nn=20000
    for _ in range(Nn):
        E=D.copy()
        for day,idx in E.groupby('day').groups.items(): E.loc[idx,'model']=rng.permutation(E.loc[idx,'model'].values)
        cnt+= abs(stat(E))>=abs(obs)
    print(f'  날짜 블록 평균 차 {obs:+.3f} s ({100*obs/D[D.model=="상수"].lap_t.mean():+.1f}%), 랩 단위 순열 p={cnt/Nn:.4f}')
    rd=np.array([g.lap_t.median()-D[(D.day==day)&(D.model=='상수')].lap_t.median() for (day,run),g in D[D.model=='M_1203'].groupby(['day','run'])])
    print('  run 단위 차 (M run 중앙 − 같은 날 상수 중앙):', rd.round(3), '평균', rd.mean().round(3))
