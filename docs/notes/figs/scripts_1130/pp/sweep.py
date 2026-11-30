import json, sys, itertools, os
os.environ['OMP_NUM_THREADS'] = '1'
from multiprocessing import Pool
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pp_sim

def job(a):
    try:
        return pp_sim.run(**a)
    except Exception as e:
        return dict(a, err=repr(e))

if __name__ == '__main__':
    stage, out = sys.argv[1], sys.argv[2]
    J = []
    if stage == 'A':
        for v in (0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0):
            for ld in [round(0.3 + 0.1 * k, 2) for k in range(14)]:
                for sd in range(3):
                    J.append(dict(ld=ld, v_ref=v, seed=sd))
    elif stage == 'B':
        for v in (1.5, 2.0, 2.5, 3.0):
            for al in (1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 6.0):
                for ld in [round(0.4 + 0.1 * k, 2) for k in range(11)]:
                    for sd in range(3):
                        J.append(dict(ld=ld, v_ref=v, a_lat=al, seed=sd))
    J.sort(key=lambda a: a['v_ref'])          # 느린 것 먼저 (오래 걸림)
    with Pool(14) as p, open(out, 'w') as f:
        for r in p.imap_unordered(job, J):
            f.write(json.dumps(r) + '\n'); f.flush()
