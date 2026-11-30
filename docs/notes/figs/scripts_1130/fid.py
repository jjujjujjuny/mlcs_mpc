import sys, dataclasses
sys.argv=[sys.argv[0]]+sys.argv[1:]
sys.path.insert(0,'/home/user/Desktop/hypermpc/mlcs_mpc_v2wt/tools/analysis')
import sim_fidelity as F
from mlcs_mpc.env.lowlevel import LowLevelConfig
NONE=dataclasses.asdict(LowLevelConfig())
def sweep(name, fr):
    f=fr[0]; b={'friction':f}
    return {'로우레벨 (서보+비율1.00) τ0.4': dict(b, ll=dict(speed_scale=1.00)),
            '로우레벨 비율1.04 τ0.4': dict(b, ll=dict(speed_scale=1.04)),
            '로우레벨 비율1.00 τ0.15': dict(b, wheel_speed_tau=0.15, ll=dict(speed_scale=1.00, acc_max=8, dec_max=8)),
            '로우레벨 없음 τ0.4': dict(b, ll=NONE),
            '로우레벨 없음 τ0.15': dict(b, wheel_speed_tau=0.15, ll=dict(NONE))}
F.sweep=sweep
F.main()
