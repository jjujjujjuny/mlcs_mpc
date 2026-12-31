"""12-31 세션 표 (src/trcbf_ros README "2026-12-31 작성") — 한 곳. 파일 이름은 import 때문에 12-18 그대로 둔다.

제어판 (car_panel.py, 노트북 PyQt) 과 젯슨 자동 진행기 (tools/trcbf_auto.py) 가 같이 import 한다.
PyQt·ROS 없이 돈다 (젯슨에서 시험 가능).

  실험 1  arc015, aniso 다음 iso, seed 1~4 × (trcbf AT/IT, mrcbf AM/IM, cccbf_eta AC/IC), 8 바퀴
          1~24 번 (aniso 1~12, 12-22 와 같은 번호). BCBF = True 면 bcbf AB/IB 가 더해져 1~32 번 (aniso 1~16)
  모두 v_ref 1.5 · lookahead 0.99 (k_alpha 는 위). aniso 대체 (slow) 면 aniso 번호만 1.0 · 0.83 · 3.
  실험 2  side030, trcbf iso, seed 1~8 × (margin 끔 M0, 켬 M1), 8 바퀴 — 실험 1 바로 뒤 번호 (25~40, BCBF = True 면 33~48)
          모든 실차 결과를 같은 코드 (Clarabel, numba) 로 얻으려고 같이 다시 돈다.
  시험    arc015, aniso seed 1, k_alpha 6: trcbf KT, mrcbf KM, cccbf_eta KC — 실험 2 바로 뒤 번호 (41~43).
  k_alpha 실험 1 은 6 (12-31 저녁에 5 에서 바꿈, 그전에 돈 1~24 는 csv 이름에 _ka5), 실험 2 는 5.
  12-22 까지의 표는 git 0ccc88c 에 있다.
"""
import re

# ★ BCBF 를 넣을지 — 12-31 세션은 넣지 않는다. 도는 중에는 바꾸지 않는다 (번호가 달라진다).
# 제어판 (노트북) 과 젯슨이 같은 값이어야 한다.
BCBF = False
LAPS = 8                    # run 당 바퀴 수 (12-22 까지 10)
_METHODS = (('trcbf', 'T'), ('mrcbf', 'M'), ('cccbf_eta', 'C')) + ((('bcbf', 'B'),) if BCBF else ())

# (장면, method, noise, seed, tag, margin)
EXP_1218 = [('arc015', m, nz, sd, ('A' if nz == 'aniso' else 'I') + t, False)
            for nz in ('aniso', 'iso') for sd in (1, 2, 3, 4)
            for m, t in _METHODS]
N_EXP1 = len(EXP_1218)      # 실험 1 의 마지막 번호: 32 (BCBF) 또는 24
EXP_1218 += [('side030', 'trcbf', 'iso', sd, 'M1' if mg else 'M0', mg) for sd in range(1, 9) for mg in (False, True)]
N_EXP2 = len(EXP_1218)      # 실험 2 의 마지막 번호: 48 (BCBF) 또는 40
EXP_1218 += [('arc015', m, 'aniso', 1, t, False) for m, t in (('trcbf', 'KT'), ('mrcbf', 'KM'), ('cccbf_eta', 'KC'))]
KA_EXP1, KA_EXP2, KA_TEST = 6.0, 5.0, 6.0   # k_alpha: 실험 1 (1~24), 실험 2 (25~40), 시험 (41~43)
N_EXP = len(EXP_1218)       # 51 (BCBF) 또는 43
SLOW_LAST = N_EXP1 // 2     # aniso 대체 (1.0 m/s) 가 적용되는 마지막 번호
ANISO_CHECK = tuple(range(1, len(_METHODS) + 1))   # seed 1 의 aniso run


def exp_spec(n, slow=False):
    """실험 n 번의 설정 dict (scen method noise seed tag margin v l ka)."""
    if not 1 <= int(n) <= N_EXP:
        raise ValueError(f'실험 번호는 1~{N_EXP}: {n}')
    sc, m, nz, sd, tag, mg = EXP_1218[n - 1]
    ka = KA_EXP1 if n <= N_EXP1 else KA_EXP2 if n <= N_EXP2 else KA_TEST
    v, l, ka = (1.0, 0.83, 3.0) if (n <= SLOW_LAST and slow) else (1.5, 0.99, ka)
    return dict(scen=sc, method=m, noise=nz, seed=sd, tag=tag, margin=mg, v=v, l=l, ka=ka)


def exp_label(n):
    sc, m, nz, sd, tag, mg = EXP_1218[n - 1]
    kind = '실험1' if n <= N_EXP1 else '실험2' if n <= N_EXP2 else '시험'
    return f"{n:2d}  {kind} {sc} {m} {nz} seed {sd} {tag}" + (' margin' if mg else '') + f" ka{exp_spec(n)['ka']:g}"


def trcbf_opts(ka, noise, margin, seed, tag='', exp=0, reverse=True, qv=True, dead=True, gamma='0.95'):
    """remote.sh start trcbf 의 7번째부터 인자 — 제어판 _tc_opts 와 같은 순서·형식."""
    return [f'reverse:={str(bool(reverse)).lower()}',
            f'qv:={str(bool(qv)).lower()}',
            f'k_alpha:={float(ka):g}',
            f'v_dead:={0.105 if dead else 0}',
            f'gamma:={gamma}',
            f'noise:={noise}',
            f'margin:={str(bool(margin)).lower()}',
            f'seed:={int(seed)}'] \
        + ([f'tag:={tag}'] if tag else []) \
        + ([f'exp:={int(exp)}'] if exp else [])


def gate_opts(gate=None, gate_timeout=None):
    """게이트 출발 (12-19, trcbf_node 머리말) launch 인자. gate=None 이면 없음 (예전과 같음)."""
    if gate is None:
        return []
    return ['gate_start:=true', f'gate_idx:={int(gate)}'] \
        + ([f'gate_timeout:={float(gate_timeout):g}'] if gate_timeout else [])


def start_args(n, slow=False, gate=None, gate_timeout=None):
    """실험 n 번을 제어판의 'TRCBF 주행' 과 똑같이 띄우는 remote.sh 인자 (start trcbf …).
    gate: 게이트 웨이포인트 번호 (게이트 출발, 끝에 gate_start:=true gate_idx:=… 를 붙인다)."""
    e = exp_spec(n, slow)
    return (['start', 'trcbf', e['method'], f"{e['v']:.2f}", f"{e['l']:.2f}", e['scen'] or '-']
            + trcbf_opts(e['ka'], e['noise'], e['margin'], e['seed'], e['tag'], n)
            + gate_opts(gate, gate_timeout))


def run_tag(n, slow=False):
    """remote.sh 가 만드는 로그 tag (e<번호>_<tag>_<장면>_<method>_v_L_…) — 노드 csv 이름 끝."""
    e = exp_spec(n, slow)
    tt = ''
    if float(e['ka']) != 1.0:
        tt += f"_ka{e['ka']:g}"
    if e['noise'] == 'aniso':
        tt += '_aniso'
    if e['margin']:
        tt += '_margin'
    return f"e{n}_{e['tag']}_{e['scen']}_{e['method']}_v{e['v']:.2f}_L{e['l']:.2f}{tt}"


# ───────── 자동 진행 (remote.sh auto …) — 제어판이 쓰는 순수 함수 ─────────

def auto_start_args(start, end, laps=LAPS, gap=10, slow=False, claude=True, dry=False, gate=None):
    """remote.sh auto start 인자. 틀리면 ValueError (제어판이 경고로 띄운다). gate = 게이트 웨이포인트 번호."""
    start, end, laps, gap = int(start), int(end), int(laps), int(gap)
    if not (1 <= start <= N_EXP and 1 <= end <= N_EXP):
        raise ValueError(f'번호는 1~{N_EXP}')
    if start > end:
        raise ValueError(f'시작 번호 {start} > 끝 번호 {end}')
    if not 1 <= laps <= 30:
        raise ValueError('바퀴 수는 1~30')
    if not 3 <= gap <= 300:
        raise ValueError('간격은 3~300 초')
    a = ['auto', 'start', str(start), str(end), str(laps), str(gap)]
    if slow:
        a.append('slow')
    if not claude:
        a.append('noclaude')
    if dry:
        a.append('dry')
    if gate is not None:
        if not 0 <= int(gate) <= 9999:
            raise ValueError('게이트 번호는 0~9999')
        a.append(f'gate={int(gate)}')
    a.append(f'nexp={N_EXP}')      # remote.sh 가 젯슨의 표와 대조한다 (노트북이 옛 버전이거나 BCBF 가 다르면 거부)
    return a


def parse_auto(st):
    """remote.sh status 의 auto_* 키 → dict (alive running dry n start end phase detail wait last …)."""
    a = {k[5:]: v for k, v in st.items() if k.startswith('auto_')}
    a['alive'] = a.get('alive') == '1'
    a['wait'] = a.get('wait') == '1'
    a['dry'] = a.get('dry') == '1'
    return a


def auto_text(a):
    """상태 줄에 쓸 한 줄 (없으면 '')."""
    if not a.get('alive') and not a.get('phase'):
        return ''
    head = '자동 진행' + (' [dry]' if a.get('dry') else '')
    if not a.get('alive'):
        return f"{head} 꺼짐 — 마지막: {a.get('last', '') or a.get('phase', '')}"
    s = f"{head} {a.get('n', '?')}/{a.get('start', '?')}~{a.get('end', '?')} · {a.get('phase', '')}"
    if a.get('detail'):
        s += f" · {a['detail']}"
    if a.get('finish') == '1':
        s += ' · 이번 run 끝나면 멈춤'
    if a.get('last'):
        s += f"  | 직전: {a['last']}"
    return s


def auto_buttons(a, alive_ssh=True):
    """자동 진행 줄 버튼 켜기/끄기 (start finish stop resume manual_run)."""
    on = alive_ssh and a.get('alive', False)
    wait = on and a.get('wait', False)
    return dict(start=alive_ssh and not on, finish=on and not wait, stop=on,
                resume=wait, manual_run=not on)


_ARG = re.compile(r'^[a-z_]+:=[A-Za-z0-9_.]+$')


def check_args(args):
    """start_args 결과가 remote.sh 형식에 맞는지 (시험용)."""
    return all(_ARG.match(a) for a in args[6:])
