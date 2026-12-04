import numpy as np
__file__ = __import__('os').path.abspath('ana.py')
src = open('ana.py').read().split('rms = lambda')[0]
exec(src)
for nm in ['con_v59_Nc_1204', 'M_v59_Nc_1204', 'N_v59_Nc_1204', 'P2_v59_Nc_1204',
           'con_v59_Nc_1204s', 'M_v59_Nc_1204s', 'N_v59_Nc_1204s', 'P2_v59_Nc_1204s', 'N_v30_Nc_1204', 'P2_v30_Nc_1204']:
    try:
        Ls, nb = sim(nm)
    except FileNotFoundError:
        continue
    if not Ls: print(nm, '랩 없음, 비정상', nb); continue
    x = stats(Ls)
    print(f"{nm:18s} 랩{x['k']:2d} 중앙 {np.median(x['lt']):.2f} 최고 {x['lt'].min():.2f} 최고속 {x['vmax']:.2f} n_rms {x['nr']:.1f}cm 경계밖 {x['outpct']:.1f}% 최대넘음 {x['outmax']:.1f}cm 비정상 {nb}")
