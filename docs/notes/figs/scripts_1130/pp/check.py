import os, sys, json
from multiprocessing import Pool
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pp_sim
def job(a): return pp_sim.run(**a)
if __name__ == '__main__':
    J = [dict(ld=0.5, ld_b=0.33, v_ref=v, seed=s) for v in (0.5, 0.75, 1.0, 1.25, 1.5) for s in range(3)]
    J += [dict(ld=0.5, ld_b=0.33, v_ref=v, seed=0, noise=False) for v in (0.5, 1.0, 1.5)]
    J += [dict(ld=0.6, v_ref=0.5, seed=s) for s in range(3)]                 # 지금 trcbf.yaml
    J += [dict(ld=1.3, v_ref=2.5, a_lat=3.0, seed=s) for s in range(3, 6)]   # 빠른 쪽, 새 seed
    with Pool(14) as p, open('C.jsonl', 'w') as f:
        for r in p.imap(job, J):
            f.write(json.dumps(r) + '\n')
