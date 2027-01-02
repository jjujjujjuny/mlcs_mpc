#!/usr/bin/env python3
"""trcbf_auto — 12-18 최종 세션 TRCBF 실차 run 을 번호 순서대로 자동으로 이어 돌린다 (젯슨).

  python3 tools/trcbf_auto.py <시작 번호> <끝 번호> [--laps 8] [--gap 10] [--slow] [--no-claude] [--dry]
                                                   [--gate 190 [--gate-timeout 30]]

보통은 제어판 '자동 진행' 또는 `tools/panel/remote.sh auto start N M [laps] [gap] [slow] [noclaude] [dry]` 가
tmux 세션 'auto' 에 띄운다 ('race' 와 별개). 표는 tools/panel/exp_1218.py (제어판과 같은 것).

■ run 하나 (README: launch 새로 → 출발 → 바퀴 → halt → Ctrl+C)
  1 remote.sh start trcbf …  (제어판 'TRCBF 주행' 과 같은 인자)
  2 노드가 '출발 대기' 가 될 때까지 기다린다 — panel_last.log 의 trcbf_node 마지막 상태 줄이
    '정지: 출발 대기 (/mpc/enabled=false)' 로 2 초 이상 유지 (노드가 막힌 이유가 바뀔 때마다 한 줄 찍는다)
  3 간격 카운트다운 (차는 정지) → 그 순간에도 출발 대기인지 다시 보고 ./drive.sh go
  4 live csv 를 1 초마다 읽어 바퀴 수 (웨이포인트 중심 기준 각도 unwrap) → 목표 바퀴면 ./drive.sh halt
  5 remote.sh int (Ctrl+C) → mode ended 까지 (40 s 안에 안 되면 remote.sh stop)
  6 판정: 규칙 (바퀴, stop_reason, 설정 일치, 정체) → 통과하면 Claude 판정 (--no-claude 면 생략)
  7 OK 면 다음 번호, 아니면 '사람 대기' — remote.sh auto resume same|next 또는 auto stop

■ 안전
  · 노드가 우리가 halt 하기 전에 run 을 끝내면 (조이스틱 START·LB 수동 전환, mocap 끊김, infeasible, 고장 …)
    진행을 멈춘다. 출발 직전에 '출발 대기' 가 아니면 (사람이 수동으로 바꿈 등) 출발하지 않고 멈춘다.
  · 멈춤 명령 (ctl 파일 stop) → 바로 halt + Ctrl+C. 'finish' → 지금 run 이 끝나면 멈춤.
  · 이 프로그램이 예외·SIGTERM·SIGHUP·SIGINT 로 끝나도 finally 에서 halt + Ctrl+C. SIGKILL 이면
    remote.sh 의 tmux 명령이 종료 코드 ≠ 0 을 보고 halt + Ctrl+C 한다.
  · --dry: remote.sh·drive.sh 를 절대 부르지 않는다 (DryCar — 부를 명령을 출력만, 실제 csv 를 흘려 가짜 run).

■ 게이트 출발 (--gate N, 12-19 — trcbf_node.py 머리말)
  launch 에 gate_start:=true gate_idx:=N gate_timeout:=T 를 붙인다. go 뒤 노드는 nominal 명령만으로 게이트까지
  달리고 ('접근: 게이트까지'), 게이트를 충분한 속도로 지날 때 run csv 가 생긴다 → csv 를 T + 15 s 까지 기다린다.
  바퀴는 csv 시작 (게이트) 부터 센다. 'QP infeasible …' 로 끝난 run 은 결과로 기록하고 (ok, '결과: 계산 실패
  x.xx 바퀴') 사람 대기 없이 다음 번호로 간다 (Claude 판정이 이상이라 하면 멈춤). 사람 대기: 접근 중 '■ 접근 종료'
  (게이트 시간 초과 — 노드가 화면 로그에 찍고 *_gate_timeout.json 만 남긴다), '■ 접근 중단' (mocap·수동·halt),
  조이스틱 개입, '게이트 통과 속도 부족' 3 번, 그 밖에 보통 모드와 같은 것 (설정 불일치, 정체, mocap …).
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import shutil
import signal
import statistics
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, 'panel'))
import exp_1218 as X  # noqa: E402

HOME = os.path.expanduser('~')
REMOTE = os.path.join(ROOT, 'tools', 'panel', 'remote.sh')
DRIVE = os.path.join(ROOT, 'drive.sh')
MODE_FILE = '/tmp/mlcs_panel_mode'
PANEL_LAST = os.path.join(HOME, 'mlcs_data', 'logs', 'panel_last.log')
CACHE = os.path.join(HOME, '.cache', 'mlcs')
STATUS_FILE = os.path.join(CACHE, 'trcbf_auto.status')
CTL_FILE = os.path.join(CACHE, 'trcbf_auto.ctl')
DATA_DIR = os.path.join(HOME, 'mlcs_data', 'trcbf')
SCEN_DIR = os.path.join(ROOT, 'src', 'trcbf_ros', 'config')
DRY_DIR = os.path.join(CACHE, 'trcbf_auto_dry')
REVIEW_DIR = os.path.join(CACHE, 'claude_review')        # 빈 폴더 — 저장소 CLAUDE.md·메모리를 안 읽게

READY_TEXT = '출발 대기 (/mpc/enabled=false)'
OUR_STOPS = ('출발 대기 (/mpc/enabled=false)', '노드 종료')   # 우리가 halt / Ctrl+C 해서 생기는 stop_reason
READY_TIMEOUT = 120.0       # launch → 출발 대기 [s]
READY_HOLD = 2.0
NO_STATE_TIMEOUT = 30.0    # '상태 수신 전'·'mocap 무효' 가 이만큼 이어지면 모션캡처 문제로 보고 멈춤 [s]
NO_STATE_TEXTS = ('정지: 상태 수신 전', '정지: mocap 무효')
HALT_CONFIRM = 4.0         # halt 뒤 노드가 run 을 끝냈는지 (json stop_reason) 기다리는 시간 [s]
GO_TIMEOUT = 45.0           # drive.sh go
START_TIMEOUT = 15.0        # go → 새 csv
STALL_WINDOW = 12.0         # 이 시간 동안 각도 진행이 STALL_RAD 미만이면 정체
STALL_WINDOW_EXP2 = 30.0    # 12-19 연구원 결정: 실험 2 (margin) 는 30 s — 느리게 빠져나가는 것은 계속
STALL_RAD = 0.5
LOG_SILENT = 6.0            # csv 가 이만큼 안 자라면 이상
END_TIMEOUT = 40.0          # Ctrl+C → mode ended
CLAUDE_TIMEOUT = 90.0
ANSI = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]')
NODE_STATE = re.compile(r'\[trcbf_node\]: (정지: .*|대기: .*|접근: .*|▶ run .*|■ run .*|■ 접근 .*)$')
GATE_EVENT = re.compile(r'\[trcbf_node\]: (게이트 통과 속도 부족 .*|■ 접근 종료: .*|■ 접근 중단: .*)$')
GATE_SLOW_MAX = 3           # 게이트 통과 속도 부족이 이만큼이면 사람 대기
GATE_CSV_MARGIN = 15.0      # 게이트 모드: go → csv 를 gate_timeout + 이만큼 기다린다 [s]
INFEASIBLE_PREFIX = 'QP infeasible'
JOY_EVENT = re.compile(r'\[joystick_teleop\]: (.*(비상 정지|\[수동\]).*)$')


class Stop(Exception):
    """사용자 멈춤 명령 / 신호."""


def now_s():
    return time.strftime('%H:%M:%S')


# ═══════════════════════════ 차 (진짜 / dry) ═══════════════════════════

class RealCar:
    """remote.sh·drive.sh 를 부른다. ★ --dry 에서는 만들지 않는다."""
    dry = False

    def __init__(self, log, gate=None, gate_timeout=None):
        self.log = log
        self.gate, self.gate_timeout = gate, gate_timeout

    def _run(self, args, timeout):
        self.log(f'  $ {" ".join(args)}')
        try:
            p = subprocess.run(args, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               timeout=timeout, text=True, env=dict(os.environ, MLCS_AUTO='1'))
            out = ANSI.sub('', p.stdout or '').strip()
            return p.returncode, out
        except subprocess.TimeoutExpired:
            return 124, f'시간 초과 {timeout:.0f}s'

    def mode(self):
        """'' (race 세션 없음) | 'ended' | 'trcbf' …"""
        if subprocess.run(['tmux', 'has-session', '-t', 'race'], stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL).returncode != 0:
            return ''
        try:
            with open(MODE_FILE) as f:
                return f.read().strip() or 'term'
        except OSError:
            return 'term'

    def start(self, n, slow):
        rc, out = self._run(['bash', REMOTE] + X.start_args(n, slow, self.gate, self.gate_timeout), 30)
        return rc == 0 and '✓ 시작' in out, out

    def screen_log(self):
        return os.path.realpath(PANEL_LAST)

    def go(self):
        rc, out = self._run(['bash', DRIVE, 'go'], GO_TIMEOUT)
        return rc == 0, out

    def halt(self):
        rc, out = self._run(['bash', DRIVE, 'halt'], 30)
        return rc == 0, out

    def interrupt(self):
        rc, out = self._run(['bash', REMOTE, 'int'], 10)
        return rc == 0, out

    def force_stop(self):
        rc, out = self._run(['bash', REMOTE, 'stop'], 60)
        return rc == 0, out


class DryCar:
    """가짜 차 — 실제 run csv 를 시간에 맞춰 (speed 배) 새 csv 로 흘려 보낸다. 외부 명령은 출력만.

    fault: {번호: 'manual' (3 바퀴쯤 수동 전환) | 'config' (json 설정 틀림) | 'notready' | 'stall'
            | 'infeasible' (t 15 s 에 QP infeasible 로 끝) | 'gateslow' (게이트 속도 부족 3 번) | 'gatetimeout'}
    gate: 게이트 모드면 go 뒤 '접근: 게이트까지' → 1 s 뒤 run (csv) 을 흉내 낸다.
    """
    dry = True

    def __init__(self, log, src, data_dir, speed=10.0, faults=None, gate=None, gate_timeout=None):
        self.log, self.src, self.dir, self.speed = log, src, data_dir, speed
        self.gate, self.gate_timeout = gate, gate_timeout
        self.faults = faults or {}
        self._mode = ''
        self.screen = os.path.join(self.dir, 'panel_dry.log')
        self.th = None
        self.halt_ev = threading.Event()
        self.n = None
        self.slow = False
        with open(src[:-4] + '.json') as f:
            self.src_meta = json.load(f)

    def _say(self, args):
        self.log('  [dry] 부르지 않음: ' + ' '.join(args))

    def _screen(self, line):
        with open(self.screen, 'a') as f:
            f.write(f'[trcbf_node-2] [INFO] [{time.time():.3f}] [trcbf_node]: {line}\n')

    def mode(self):
        return self._mode

    def start(self, n, slow):
        self._say(['bash', REMOTE] + X.start_args(n, slow, self.gate, self.gate_timeout))
        self.n, self.slow = n, slow
        self.halt_ev.clear()
        self._mode = 'trcbf'
        open(self.screen, 'w').close()
        self._screen('정지: 상태 수신 전')
        fault = self.faults.get(n)

        def later():
            time.sleep(1.0)
            self._screen('정지: mocap 무효' if fault == 'notready' else '정지: ' + READY_TEXT)
        threading.Thread(target=later, daemon=True).start()
        return True, '✓ 시작: trcbf (dry)'

    def screen_log(self):
        return self.screen

    def go(self):
        self._say(['bash', DRIVE, 'go'])
        self.th = threading.Thread(target=self._stream if self.gate is None else self._approach, daemon=True)
        self.th.start()
        return True, '출발 신호 발행 (dry)'

    def _approach(self):
        """게이트 접근 흉내: 화면 로그 줄만 쓰고, 정상이면 1 s 뒤 run 을 흘린다."""
        fault = self.faults.get(self.n)
        self._screen(f'접근: 게이트까지 (웨이포인트 {self.gate}, 필터·로그 없이 nominal 명령만)')
        if fault == 'gateslow':
            for _ in range(GATE_SLOW_MAX):
                if self.halt_ev.wait(0.5):
                    return
                self._screen('게이트 통과 속도 부족 (1.20 < 1.35) — 한 바퀴 더')
            return
        if self.halt_ev.wait(1.0):
            self._screen('■ 접근 중단: 출발 대기 (/mpc/enabled=false)')
            return
        if fault == 'gatetimeout':
            self._screen(f'■ 접근 종료: 게이트 시간 초과 ({self.gate_timeout:g} s, 속도 부족 통과 0 번) → (dry)')
            return
        self._stream()

    def _stream(self):
        e = X.exp_spec(self.n, self.slow)
        fault = self.faults.get(self.n)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        name = (f"{stamp}_{e['method']}{'_ct' if e['margin'] and e['method'] == 'trcbf' else ''}_{e['noise']}"
                f"_s{e['seed']}_{X.run_tag(self.n, self.slow)}")
        path = os.path.join(self.dir, name + '.csv')
        meta = dict(self.src_meta)
        for k in ('ended', 'stop_reason', 'rows', 'infeasible', 'gate'):
            meta.pop(k, None)
        if self.gate is not None:
            meta['gate'] = {'gate_idx': self.gate, 'gate_lateral': 0.02, 'gate_speed': 1.52, 'approach_s': 1.0,
                            'gate_slow_passes': 0}
        cfg = dict(meta['config'])
        cfg.update(method=e['method'], noise=e['noise'], seed=e['seed'], v_ref=e['v'], lookahead=e['l'],
                   k_alpha=e['ka'], margin=e['margin'])
        sc = read_scenario(e['scen'])
        if sc:
            cfg.update(obs_s=[o[0] for o in sc], obs_d=[o[1] for o in sc], obs_r=[o[2] for o in sc])
        if fault == 'config':
            cfg['k_alpha'] = 1.0
        meta.update(config=cfg, seed=e['seed'], started=stamp, solver='clarabel (dry), rows ' + ('numba' if yaml_compiled() else 'python') + ', ' + MRCBF_VERSION)

        def wmeta():
            with open(path[:-4] + '.json', 'w') as f:
                json.dump(meta, f, indent=2, ensure_ascii=False)
        wmeta()
        self._screen(f'▶ run 0 시작 (seed {e["seed"]}) → {path}')
        t0 = time.monotonic()
        n = 0
        reason = None
        with open(self.src) as fi, open(path, 'w') as fo:
            rd = csv.reader(fi)
            fo.write(','.join(next(rd)) + '\n')
            stall_at = None
            for row in rd:
                t = float(row[0])
                if fault == 'stall' and t > 20:
                    stall_at = stall_at or row     # 같은 자리에 서 있다
                    row = [row[0]] + stall_at[1:]
                while time.monotonic() - t0 < t / self.speed:
                    if self.halt_ev.is_set():
                        break
                    time.sleep(0.01)
                if self.halt_ev.is_set():
                    reason = READY_TEXT
                    break
                if fault == 'manual' and t > 25:
                    reason = '수동 조종 중'
                    break
                if fault == 'infeasible' and t > 15:
                    reason = 'QP infeasible 25 주기 연속'
                    break
                fo.write(','.join(row) + '\n')
                n += 1
                if n % 50 == 0:
                    fo.flush()
            if reason is None:
                reason = self.src_meta.get('stop_reason', '?')
        meta.update(ended=time.strftime('%Y%m%d_%H%M%S'), stop_reason=reason, rows=n, infeasible=0)
        wmeta()
        self._screen(f'■ run 종료: {reason} — {n} 주기')

    def halt(self):
        self._say(['bash', DRIVE, 'halt'])
        self.halt_ev.set()
        if self.th:
            self.th.join(5)
        return True, '정지 (dry)'

    def interrupt(self):
        self._say(['bash', REMOTE, 'int'])
        self.halt_ev.set()
        if self.th:
            self.th.join(5)
        self._mode = 'ended'
        return True, '✓ Ctrl+C (dry)'

    def force_stop(self):
        self._say(['bash', REMOTE, 'stop'])
        self._mode = ''
        return True, '(dry)'


# ═══════════════════════════ 로그 읽기·분석 ═══════════════════════════

def read_scenario(name):
    """scenario_<name>.yaml 의 장애물 [(s, d, r)] (원만). 못 읽으면 []."""
    try:
        txt = open(os.path.join(SCEN_DIR, f'scenario_{name}.yaml')).read()
    except OSError:
        return []
    out = []
    for m in re.finditer(r'shape:\s*circle,\s*size:\s*\{r:\s*([-\d.]+)\},\s*at:\s*\{s:\s*([-\d.]+),\s*d:\s*([-\d.]+)\}', txt):
        out.append((float(m.group(2)), float(m.group(3)), float(m.group(1))))
    return out


def read_waypoints(path):
    pts = []
    try:
        with open(path) as f:
            for r in csv.reader(f):
                try:
                    pts.append((float(r[0]), float(r[1])))
                except (ValueError, IndexError):
                    pass
    except OSError:
        pass
    return pts


class LapCounter:
    """웨이포인트 중심 기준 각도를 unwrap 해 센다. |누적| / 2π = 바퀴 (방향 무관)."""

    def __init__(self, center):
        self.cx, self.cy = center
        self.prev = None
        self.total = 0.0
        self.hist = []          # (t, |total|) — 정체 판단

    def add(self, t, x, y):
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        a = math.atan2(y - self.cy, x - self.cx)
        if self.prev is not None:
            d = (a - self.prev + math.pi) % (2 * math.pi) - math.pi
            self.total += d
        self.prev = a
        self.hist.append((t, abs(self.total)))
        if len(self.hist) > 4000:
            self.hist = self.hist[-2000:]

    @property
    def laps(self):
        return abs(self.total) / (2 * math.pi)

    def progress_since(self, dt):
        """마지막 시각에서 dt 초 전 이후 각도 진행 [rad]. 기록이 dt 보다 짧으면 None."""
        if not self.hist or self.hist[-1][0] - self.hist[0][0] < dt:
            return None
        t1, a1 = self.hist[-1]
        for t, a in reversed(self.hist):
            if t1 - t >= dt:
                return a1 - a
        return None


def center_of(pts):
    if not pts:
        return (0.0, 0.0)
    return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))


class LiveCsv:
    """주기적으로 flush 되는 csv 를 끝까지 읽은 줄만 이어 읽는다."""

    def __init__(self, path):
        self.path = path
        self.pos = 0
        self.head = None
        self.buf = ''

    def read(self):
        rows = []
        try:
            with open(self.path) as f:
                f.seek(self.pos)
                chunk = f.read()
                self.pos = f.tell()
        except OSError:
            return rows
        self.buf += chunk
        *lines, self.buf = self.buf.split('\n')
        for ln in lines:
            if not ln:
                continue
            parts = ln.split(',')
            if self.head is None:
                self.head = parts
                continue
            if len(parts) == len(self.head):
                rows.append(dict(zip(self.head, parts)))
        return rows


def fnum(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float('nan')


def pct(xs, q):
    xs = sorted(x for x in xs if math.isfinite(x))
    if not xs:
        return float('nan')
    return xs[min(len(xs) - 1, int(round(q / 100 * (len(xs) - 1))))]


def analyze(csv_path, meta, center):
    """run 하나 요약 (사람 로그·Claude 프롬프트·규칙 판정에 같이 쓴다)."""
    with open(csv_path) as f:
        rows = list(csv.DictReader(f))
    r = {'rows': len(rows)}
    if not rows:
        return r
    cfg = meta.get('config', {})
    t = [fnum(x['t']) for x in rows]
    xs = [fnum(x['gt_x']) for x in rows]
    ys = [fnum(x['gt_y']) for x in rows]
    th = [fnum(x['gt_th']) for x in rows]
    lc = LapCounter(center)
    for a, b, c in zip(t, xs, ys):
        lc.add(a, b, c)
    r['duration_s'] = round(t[-1] - t[0], 1)
    r['laps'] = round(lc.laps, 2)
    feas = [x.get('feasible') == '1' for x in rows]
    r['feasible_pct'] = round(100.0 * sum(feas) / len(feas), 2)
    r['infeasible_rows'] = len(feas) - sum(feas)
    bcols = [k for k in rows[0] if re.fullmatch(r'B\d+', k)]
    r['B_neg_rows'] = sum(1 for x in rows if any(fnum(x[k]) < 0 for k in bcols))
    hcols = [k for k in rows[0] if re.fullmatch(r'h\d+', k)]
    if hcols:
        r['h_min'] = round(min(fnum(x[k]) for x in rows for k in hcols if math.isfinite(fnum(x[k]))), 4)
    sv = [fnum(x.get('solve_ms')) for x in rows]
    r['solve_ms_p50'], r['solve_ms_p95'] = round(pct(sv, 50), 2), round(pct(sv, 95), 2)
    r['solve_ms_max'] = round(max((v for v in sv if math.isfinite(v)), default=float('nan')), 2)
    # 실제 속도 — 0.2 s 간격 차분 (csv 의 gt_x, gt_y = control point)
    sp, j = [], 0
    for i in range(len(rows)):
        while t[i] - t[j] > 0.2:
            j += 1
        if i > j and t[i] - t[j] > 0.1:
            sp.append(math.hypot(xs[i] - xs[j], ys[i] - ys[j]) / (t[i] - t[j]))
    moving = [v for v in sp if v > 0.2]
    r['speed_med'] = round(statistics.median(moving), 3) if moving else 0.0
    r['speed_p90'] = round(pct(moving, 90), 3) if moving else 0.0
    jumps = [math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) for i in range(1, len(rows))]
    r['gt_jumps'] = sum(1 for i, dj in enumerate(jumps, 1) if dj > 0.1 + 2.0 * max(0.0, t[i] - t[i - 1]))
    r['gt_jump_max'] = round(max((dj for dj in jumps if math.isfinite(dj)), default=0.0), 3)
    ga = [fnum(x.get('gt_age')) for x in rows]
    r['gt_age_max'] = round(max((v for v in ga if math.isfinite(v)), default=float('nan')), 3)
    # 장애물까지, 안전선 rho (= 장애물 반지름 + r_car). csv 의 gt_x, gt_y 는 이미 control point
    # (controller.py: x_true = rear_to_point(gt_rear, d)) 이고 뒤축은 그보다 d 뒤다.
    # 12-19 까지는 gt 를 뒤축으로 보고 d 를 한 번 더 더해, clear_min_cp 가 control point 보다 d 앞 점의 값이었다.
    d = float(cfg.get('d', 0.2))
    obs = meta.get('obstacles_xy_rho') or []
    cl, clr = [], []
    for (ox, oy, rho) in obs:
        cl.append(min(math.hypot(x - ox, y - oy) - rho for x, y in zip(xs, ys) if math.isfinite(x)))
        clr.append(min(math.hypot(x - d * math.cos(a) - ox, y - d * math.sin(a) - oy) - rho
                       for x, y, a in zip(xs, ys, th) if math.isfinite(x) and math.isfinite(a)))
    if obs:
        r['rho'] = [round(o[2], 3) for o in obs]
        r['clear_min_cp'] = round(min(cl), 3)       # < 0 이면 control point 가 안전선 안
        r['clear_min_rear'] = round(min(clr), 3)
    return r


def yaml_vehicle():
    """trcbf_ros/config/trcbf.yaml 의 d, r_car (12-22: 0.175, 0.30) 와 noise 표준편차. 빌드가 옛 설정을 쓰는지 대조용"""
    out = {}
    try:
        for line in open(os.path.join(ROOT, 'src', 'trcbf_ros', 'config', 'trcbf.yaml')):
            m = re.match(r'\s+(d|r_car|sigma_p|sigma_theta|sigma_par|sigma_perp):\s*([0-9.]+)', line)
            if m:
                out[m.group(1)] = float(m.group(2))
    except OSError:
        pass
    return out


def yaml_compiled():
    """trcbf.yaml 의 compiled (12-31): 네 방법의 행을 numba 로 돌리는지. 모든 run 이 같아야 한다"""
    try:
        with open(os.path.join(ROOT, 'src', 'trcbf_ros', 'config', 'trcbf.yaml')) as f:
            return bool(re.search(r'^\s+compiled:\s*true\b', f.read(), re.M))
    except OSError:
        return False


MRCBF_VERSION = 'mrcbf euclid 12-31'  # trcbf_ros/core/mrcbf.py VERSION


def config_mismatch(meta, e, csv_name, gate=None):
    """json config 실제값 vs 기대 설정. 다른 것 목록. gate = 기대 게이트 번호 (None = 게이트 출발 아님)."""
    c = meta.get('config', {})
    bad = []
    got_gate = (meta.get('gate') or {}).get('gate_idx')
    if got_gate != gate:
        bad.append(f'게이트 {got_gate} ≠ {gate}')

    def ne(a, b):
        try:
            return abs(float(a) - float(b)) > 1e-6
        except (TypeError, ValueError):
            return str(a) != str(b)
    for k, v in (('method', e['method']), ('noise', e['noise']), ('v_ref', e['v']), ('lookahead', e['l']),
                 ('k_alpha', e['ka']), ('margin', e['margin']), ('gamma', 0.95), ('reverse', e['rev']),
                 ('v_dead', 0.105), ('meas_rate', e['rate'])):
        if k == 'margin' or k == 'reverse':
            if bool(c.get(k)) != bool(v):
                bad.append(f'{k} {c.get(k)} ≠ {v}')
        elif k in ('method', 'noise'):
            if c.get(k) != v:
                bad.append(f'{k} {c.get(k)} ≠ {v}')
        elif ne(c.get(k), v):
            bad.append(f'{k} {c.get(k)} ≠ {v}')
    for k, v in yaml_vehicle().items():
        v = v * e['nscale'] if k.startswith('sigma_') else v       # 01-01 시험: noise_scale
        if ne(c.get(k), v):
            bad.append(f'{k} {c.get(k)} ≠ {v:g} (trcbf.yaml × 배율, 빌드가 옛 설정?)')
    if not str(meta.get('solver', '')).startswith('clarabel'):
        bad.append(f"solver {meta.get('solver')} ≠ clarabel (빌드가 12-31 이전 코드?)")
    if ('rows numba' in str(meta.get('solver', ''))) != yaml_compiled():
        bad.append(f"solver {meta.get('solver')!r} 가 trcbf.yaml 의 compiled: {yaml_compiled()} 와 다름")
    if MRCBF_VERSION not in str(meta.get('solver', '')):
        bad.append(f"solver {meta.get('solver')!r} 에 '{MRCBF_VERSION}' 가 없음 (빌드가 옛 코드? MR-CBF 식이 다르다)")
    if meta.get('seed') != e['seed']:
        bad.append(f"seed {meta.get('seed')} ≠ {e['seed']} (같은 launch 에서 다시 출발?)")
    sc = read_scenario(e['scen'])
    if sc:
        got = list(zip(c.get('obs_s', []), c.get('obs_d', []), c.get('obs_r', [])))
        if len(got) != len(sc) or any(abs(a - b) > 1e-6 for g, s in zip(got, sc) for a, b in zip(g, s)):
            bad.append(f"장애물 {got} ≠ scenario_{e['scen']} {sc}")
    if e['margin'] and '_ct_' not in csv_name:
        bad.append('margin 켠 run 인데 파일 이름에 _ct 가 없음')
    return bad


# ═══════════════════════════ Claude 판정 ═══════════════════════════

def find_claude():
    c = sorted(glob.glob(os.path.join(HOME, '.vscode/extensions/anthropic.claude-code-*/resources/native-binary/claude')),
               key=lambda p: [int(x) if x.isdigit() else x for x in re.split(r'(\d+)', p)])
    return c[-1] if c else shutil.which('claude')


CRITERIA = """판정 기준 (src/trcbf_ros README 2026-12-31 세션):
- 목적: 실험 1 = TRCBF 가 MR-CBF 보다 장애물에 더 가까이 지나가면서 안전 원에 안 들어가는지, CC-CBF η 는 안전 원에 들어가는지 비교.
  실험 2 = margin 을 켜면 측정 update 순간에도 B 가 음수로 안 떨어지는지 (margin 끔과 비교).
  네 방법 모두 같은 solver (Clarabel) 로 푼다.
- 그러므로 안전선 침범 (clear_min < 0, B<0 행) 자체는 '문제' 가 아니다 — 비교 대상인 결과일 수 있다 (특히 cccbf_eta, margin 끔). 기록만 한다.
- 멈춰야 하는 경우 (ok=false): 설정 불일치 (json config 실제값이 기대와 다름), 주행 이상 (실제 속도가 v_ref 에서 크게 벗어남,
  장애물 앞 정체, 바퀴 수 부족), 로그 이상 (mocap 점프가 많음, gt_age 큼, 행 수·길이가 이상, solve 시간이 50 Hz 주기 20 ms 를
  자주 넘어 p95 가 크게 큼), feasible % 가 직전 같은 장면·방법 run 들보다 크게 낮음.
- 판단이 애매하면 ok=true 로 두고 reason 에 주의점을 적는다. 확실한 이상만 ok=false."""


TEST_NOTE = """01-02 에 더한 run 이다 (실험 3 또는 후보 시험). 1~24 번의 큰 원을 경로 쪽으로 옮긴 장면이고 (65 번부터는 원도 r 0.85),
k_alpha, v_ref, lookahead 도 다르다 (맞는 값은 위의 기대 설정). 안전 원이 경로를 더 깊이 넘으므로 1~24 번보다 거리가 짧고 정지·후진·infeasible 이
많은 것은 이상이 아니라 결과다. 아래 직전 run 들은 같은 장면이다.
"""


GATE_NOTE = """게이트 출발 모드 (웨이포인트 {gate}): 노드는 출발 뒤 필터 없이 게이트까지 달리고, 게이트를 지나는 순간 run 을
시작한다 (csv t = 0 = 게이트, json gate 필드 = 통과 옆 오차·속도·heading·접근 시간). 이 모드에서는 stop_reason 'QP infeasible …'
로 끝난 run 이 예상 가능한 결과 (필터의 계산 실패 — 비교 대상) 이지 고장이 아니다. 그때 바퀴 수가 목표보다 적은 것도 이상이 아니다.
그 밖의 기준 (설정 불일치, 주행·로그 이상) 은 그대로 본다. json gate: {gj}"""


def build_prompt(n, e, meta, res, prev, laps_target, gate=None):
    c = meta.get('config', {})
    cfg = {k: c.get(k) for k in ('method', 'noise', 'seed', 'v_ref', 'lookahead', 'k_alpha', 'margin', 'gamma',
                                 'reverse', 'meas_rate', 'sigma_p', 'sigma_theta', 'sigma_par', 'sigma_perp', 'v_dead', 'obs_s', 'obs_d', 'obs_r', 'r_car', 'v_max', 'waypoint_file')}
    return f"""너는 F1TENTH 실차 TRCBF 실험의 run 검수자다. 방금 끝난 run 하나가 정상인지 판정한다. 도구는 없다.

실험 번호 {n} / 기대 설정: 장면 {e['scen']}, method {e['method']}, noise {e['noise']}, seed {e['seed']}, v_ref {e['v']},
lookahead {e['l']}, k_alpha {e['ka']}, margin {e['margin']}, gamma 0.95, 후진 {'켬' if e['rev'] else '끔'}, 측정 {e['rate']:g} Hz, noise 배율 {e['nscale']:g}, v_dead 0.105. 목표 {laps_target} 바퀴.
{TEST_NOTE if n in X.TEST_OF else ''}
json config 실제값: {json.dumps(cfg, ensure_ascii=False)}
json: seed {meta.get('seed')}, stop_reason {meta.get('stop_reason')!r}, rows {meta.get('rows')}, infeasible {meta.get('infeasible')},
      bench {meta.get('bench')}, obstacles_xy_rho {meta.get('obstacles_xy_rho')}

run 요약 (csv 에서 계산): {json.dumps(res, ensure_ascii=False)}
  (laps = 웨이포인트 중심 기준 각도 unwrap / 2π, clear_min_cp = control point 의 장애물 중심까지 거리 − rho 최소 (음수 = 안전선 안),
   B_neg_rows = B<0 행 수, speed_med·p90 = mocap 위치 차분 [m/s] (0.2 m/s 이상 구간), gt_jumps = 한 주기에 0.1 m + 2 m/s·dt 넘게 뛴 mocap 위치 수,
   gt_jump_max = 한 주기 최대 이동. 참고: 12-19 정상 run (e2 mrcbf) 에도 한 주기 0.11~0.13 m 이동이
   수십 번 있었다 (gt_jumps 에는 안 셈). 직전 run 들보다 훨씬 많거나 0.3 m 이상 큰 점프가 있으면 이상)

같은 장면·방법·noise 의 직전 run 들 (비교용, 없으면 []): {json.dumps(prev, ensure_ascii=False)}

{CRITERIA}
{'' if gate is None else GATE_NOTE.format(gate=gate, gj=json.dumps(meta.get('gate'), ensure_ascii=False))}

답 형식 (엄격): 첫 줄에 JSON 한 줄만 — {{"ok": true 또는 false, "reason": "한국어 한두 문장"}}. 그 뒤에 아무것도 쓰지 않는다."""


def parse_review(text):
    """Claude 답의 첫 줄 JSON → (ok, reason) 또는 None."""
    if not text:
        return None
    s = text.strip()
    s = re.sub(r'^```(?:json)?\s*', '', s)
    line = s.splitlines()[0].strip() if s else ''
    try:
        j = json.loads(line)
    except ValueError:
        m = re.search(r'\{[^{}]*"ok"[^{}]*\}', s)
        if not m:
            return None
        try:
            j = json.loads(m.group(0))
        except ValueError:
            return None
    if not isinstance(j, dict) or not isinstance(j.get('ok'), bool):
        return None
    return j['ok'], str(j.get('reason', ''))


def claude_review(prompt, fake=None, model='sonnet'):
    """→ dict(ok, reason, raw, error). 실패하면 ok=None (사람 대기)."""
    if fake is not None:
        raw = {'ok': '{"ok": true, "reason": "가짜 판정 (dry): 정상"}',
               'bad': '{"ok": false, "reason": "가짜 판정 (dry): 이상"}',
               'garbage': '음 잘 모르겠네요'}[fake]
        p = parse_review(raw)
        return dict(ok=p[0] if p else None, reason=p[1] if p else '', raw=raw,
                    error=None if p else 'JSON 파싱 실패')
    exe = find_claude()
    if not exe:
        return dict(ok=None, reason='', raw='', error='claude CLI 를 못 찾음 (~/.vscode/extensions/anthropic.claude-code-*)')
    os.makedirs(REVIEW_DIR, exist_ok=True)
    cmd = [exe, '-p', prompt, '--output-format', 'json', '--model', model, '--tools', '',
           '--no-session-persistence', '--strict-mcp-config']
    try:
        p = subprocess.run(cmd, cwd=REVIEW_DIR, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, text=True, timeout=CLAUDE_TIMEOUT)
    except subprocess.TimeoutExpired:
        return dict(ok=None, reason='', raw='', error=f'시간 초과 {CLAUDE_TIMEOUT:.0f}s')
    except OSError as exc:
        return dict(ok=None, reason='', raw='', error=f'실행 실패: {exc}')
    raw = p.stdout
    try:
        res = json.loads(raw).get('result', '')
    except ValueError:
        return dict(ok=None, reason='', raw=raw[-2000:] + p.stderr[-1000:], error=f'CLI 출력 JSON 아님 (코드 {p.returncode})')
    pr = parse_review(res)
    if pr is None:
        return dict(ok=None, reason='', raw=res, error='답 첫 줄 JSON 파싱 실패')
    return dict(ok=pr[0], reason=pr[1], raw=res, error=None)


# ═══════════════════════════ 진행기 ═══════════════════════════

class Auto:
    def __init__(self, a):
        self.a = a
        self.dry = a.dry
        self.data_dir = DRY_DIR if self.dry else DATA_DIR
        os.makedirs(self.data_dir, exist_ok=True)
        os.makedirs(CACHE, exist_ok=True)
        day = time.strftime('%Y%m%d')
        self.logf = os.path.join(self.data_dir, f'auto_{day}.log')
        self.jsonl = os.path.join(self.data_dir, f'auto_{day}.jsonl')
        self.st = dict(running='1', dry='1' if self.dry else '0', pid=str(os.getpid()), start=str(a.start),
                       end=str(a.end), laps=str(a.laps), gap=str(a.gap), slow='1' if a.slow else '0',
                       claude='0' if a.no_claude else '1', n=str(a.start), phase='준비', detail='', wait='0',
                       finish='0', last='', log=self.logf, gate='' if a.gate is None else str(a.gate))
        self.finish = False
        self.ready_timeout = 8.0 if self.dry else READY_TIMEOUT
        self.active = False         # 차가 출발했을 수 있는 구간 (출발 ~ 정리 끝)
        self.launched = False       # race launch 를 띄운 뒤 아직 내리지 않음
        if self.dry:
            faults = {}
            for f in a.dry_fault or []:
                k, v = f.split(':')
                faults[int(k)] = v
            self.car = DryCar(self.log, a.dry_src, self.data_dir, a.dry_speed, faults, a.gate, a.gate_timeout)
        else:
            self.car = RealCar(self.log, a.gate, a.gate_timeout)
        try:
            os.remove(CTL_FILE)
        except OSError:
            pass

    # ── 기록 ──
    def log(self, msg):
        line = f'{now_s()} {msg}'
        try:
            print(line, flush=True)
        except (OSError, ValueError):     # tmux 화면이 닫혀도 (SIGHUP 뒤) 정리는 끝까지 간다
            pass
        try:
            with open(self.logf, 'a') as f:
                f.write(line + '\n')
        except OSError:
            pass

    def status(self, **kw):
        self.st.update({k: str(v).replace('\n', ' ') for k, v in kw.items()})
        self.st['updated'] = str(int(time.time()))
        tmp = STATUS_FILE + '.tmp'
        with open(tmp, 'w') as f:
            for k, v in self.st.items():
                f.write(f'{k}={v}\n')
        os.replace(tmp, STATUS_FILE)

    # ── 명령 (ctl 파일) ──
    def ctl(self):
        """ctl 파일을 읽고 지운다 → 'stop' | 'finish' | 'resume same' | 'resume next' | None"""
        try:
            with open(CTL_FILE) as f:
                c = f.read().strip()
            os.remove(CTL_FILE)
        except OSError:
            return None
        if c == 'finish':
            self.finish = True
            self.status(finish='1')
            self.log('명령: 이번 run 끝나면 멈춤')
            return None
        return c or None

    def check_stop(self):
        c = self.ctl()
        if c == 'stop':
            raise Stop('사용자 정지 명령')
        if c:
            self.log(f'명령 무시 (지금은 대기 상태가 아님): {c}')

    def sleep(self, dt):
        end = time.monotonic() + dt
        while True:
            self.check_stop()
            left = end - time.monotonic()
            if left <= 0:
                return
            time.sleep(min(0.25, left))

    # ── 화면 로그 (노드 상태 줄) ──
    def node_state(self, path, since_pos=0):
        """panel 화면 로그에서 trcbf_node 마지막 상태 줄과 joystick 개입 줄."""
        try:
            with open(path, errors='replace') as f:
                f.seek(since_pos)
                txt = f.read()
        except OSError:
            return None, []
        last, joy = None, []
        for ln in ANSI.sub('', txt).splitlines():
            m = NODE_STATE.search(ln)
            if m:
                last = m.group(1).strip()
            m = JOY_EVENT.search(ln)
            if m:
                joy.append(m.group(1).strip())
        return last, joy

    @staticmethod
    def gate_events(path, since_pos):
        """게이트 접근 줄 (속도 부족·접근 종료·접근 중단) 과 조이스틱 개입 줄, since_pos 부터."""
        try:
            with open(path, errors='replace') as f:
                f.seek(since_pos)
                txt = f.read()
        except OSError:
            return [], []
        ev, joy = [], []
        for ln in ANSI.sub('', txt).splitlines():
            m = GATE_EVENT.search(ln)
            if m:
                ev.append(m.group(1).strip())
            m = JOY_EVENT.search(ln)
            if m:
                joy.append(m.group(1).strip())
        return ev, joy

    # ── 정리 (어떤 경우에도 차를 세운다) ──
    def shutdown_car(self, why):
        if self.active:
            self.log(f'정리 ({why}): halt')
            self.car.halt()
            self.active = False
        if self.launched:
            self.log('정리: Ctrl+C (launch 내리기)')
            self.car.interrupt()
            t0 = time.monotonic()
            while time.monotonic() - t0 < END_TIMEOUT and self.car.mode() not in ('ended', ''):
                time.sleep(0.5)
            if self.car.mode() not in ('ended', ''):
                self.log(f'  {END_TIMEOUT:.0f}s 안에 안 내려감 → remote.sh stop')
                self.car.force_stop()
            self.launched = False

    # ── run 하나 ──
    def stall_window(self, n):
        if self.a.stall is not None:
            return self.a.stall
        return STALL_WINDOW_EXP2 if X.N_EXP1 < n <= X.N_EXP2 else STALL_WINDOW

    def run_one(self, n):
        """→ dict(ok, reason, …). Stop 은 위로 던진다."""
        e = X.exp_spec(n, self.a.slow)
        tag = X.run_tag(n, self.a.slow)
        res = dict(n=n, label=X.exp_label(n), scen=e['scen'], method=e['method'], noise=e['noise'],
                   seed=e['seed'], margin=e['margin'], v=e['v'], t_start=now_s())
        self.log(f'━━ {n} 번 시작 — {X.exp_label(n)}  v {e["v"]} L {e["l"]} ka {e["ka"]:g}'
                 + (' (aniso 1.0 m/s 대체)' if self.a.slow and n <= X.SLOW_LAST else ''))
        m = self.car.mode()
        if m not in ('', 'ended'):
            return dict(res, ok=False, reason=f'race 세션이 이미 실행 중 ({m}) — 띄우지 않음', rule=True)
        self.status(n=n, phase='준비', detail='launch 띄우는 중')
        t_launch = time.time()
        ok, out = self.car.start(n, self.a.slow)
        self.log('  ' + (out.splitlines()[-1] if out else ''))
        if not ok:
            return dict(res, ok=False, reason=f'remote.sh start 실패: {out[-200:]}', rule=True)
        self.launched = True
        scr = self.car.screen_log()
        if not self.dry:
            time.sleep(0.5)
            scr = self.car.screen_log()
            if os.path.getmtime(scr) < t_launch - 2:
                return dict(res, ok=False, reason=f'화면 로그가 새로 안 생김: {scr}', rule=True)
        # 출발 대기까지
        t0, held, nostate = time.monotonic(), None, None
        while True:
            self.check_stop()
            last, joy = self.node_state(scr)
            # ★ 12-19 3 번: 차 위치가 안 들어와 '상태 수신 전' 에서 90 s 걸려 있었는데 화면엔 '기다림' 만 보였다.
            if last in NO_STATE_TEXTS:
                nostate = nostate or time.monotonic()
                if not self.dry and time.monotonic() - nostate > NO_STATE_TIMEOUT:
                    return dict(res, ok=False, rule=True,
                                reason=f'{NO_STATE_TIMEOUT:.0f}s 동안 \'{last}\' — 모션캡처 차 위치 (/car/pose) 가 안 들어옴. '
                                       'Motive 에서 차 강체가 잡히는지·마커 가림 확인')
            else:
                nostate = None
            # ★ 12-19 21:29: launch 직후 조이스틱 B 가 들어가 우리 go 전에 접근·run 이 시작됐는데, 진행기는 '출발 대기' 만
            #   기다리다 120 s 뒤에야 멈췄다 (그동안 차는 바퀴도 안 세고 달렸다). 우리가 출발시키기 전에 노드가 달리기
            #   시작하면 바로 세우고 사람 대기.
            if last and (last.startswith('접근:') or last.startswith('▶ run')):
                self.car.halt()
                return dict(res, ok=False, rule=True,
                            reason=f'진행기가 출발시키기 전에 노드가 출발함 (조이스틱 B·출발 버튼?) — 세움. 노드: {last[:80]}')
            if self.car.mode() == 'ended':
                return dict(res, ok=False, reason=f'launch 가 출발 전에 끝남 (마지막 노드 상태: {last})', rule=True)
            if last == '정지: ' + READY_TEXT:
                held = held or time.monotonic()
                if time.monotonic() - held >= READY_HOLD:
                    break
            else:
                held = None
            if time.monotonic() - t0 > self.ready_timeout:
                return dict(res, ok=False, reason=f'{self.ready_timeout:.0f}s 안에 출발 대기가 안 됨 (마지막 노드 상태: {last})',
                            rule=True)
            self.status(phase='준비', detail=f'노드 출발 대기 기다림 ({last or "로그 없음"})')
            time.sleep(0.5)
        self.log(f'  출발 대기 확인 ({time.monotonic() - t0:.0f}s)')
        # 카운트다운 (차는 정지)
        for k in range(self.a.gap, 0, -1):
            self.status(phase=f'카운트다운 {k}', detail='차 정지 — 곧 혼자 출발')
            self.sleep(1.0)
        last, joy = self.node_state(scr)
        if last != '정지: ' + READY_TEXT or joy or self.car.mode() != 'trcbf':
            return dict(res, ok=False, reason=f'출발 직전 상태가 출발 대기가 아님 — 출발 안 함 (노드: {last}, 조이스틱: {joy[-1:] or "-"})',
                        rule=True)
        # 출발
        known = set(glob.glob(os.path.join(self.data_dir, '*.csv')))
        self.status(phase='출발', detail='drive.sh go')
        self.active = True
        t_go = time.time()
        try:
            scr_pos = os.path.getsize(scr)        # 게이트 모드: go 뒤에 찍힌 화면 로그 줄만 본다
        except OSError:
            scr_pos = 0
        ok, out = self.car.go()
        self.log(f'  출발 ({"OK" if ok else "실패"}) ' + (out.splitlines()[-1] if out else ''))
        gate = self.a.gate
        path = None
        t0 = time.monotonic()
        csv_timeout = START_TIMEOUT if gate is None else self.a.gate_timeout + GATE_CSV_MARGIN
        n_slow = 0
        while time.monotonic() - t0 < csv_timeout:
            self.check_stop()
            new = [p for p in glob.glob(os.path.join(self.data_dir, f'*_{tag}.csv'))
                   if p not in known and os.path.getmtime(p) >= t_go - 1]
            if new:
                path = sorted(new)[-1]
                break
            if gate is not None:
                ev, joy = self.gate_events(scr, scr_pos)
                slow = [x for x in ev if x.startswith('게이트 통과 속도 부족')]
                for x in slow[n_slow:]:
                    self.log(f'  {x}')
                n_slow = len(slow)
                ends = [x for x in ev if x.startswith('■ 접근')]
                if ends:
                    return dict(res, ok=False, rule=True, gate_slow=n_slow,
                                reason=f'게이트 접근 중 노드가 멈춤: {ends[-1][:200]}')
                if joy:
                    return dict(res, ok=False, rule=True, reason=f'게이트 접근 중 조이스틱 개입: {joy[-1]}')
                if n_slow >= GATE_SLOW_MAX:
                    return dict(res, ok=False, rule=True, gate_slow=n_slow,
                                reason=f'게이트 통과 속도 부족 {n_slow} 번 — 속도·게이트 위치 확인 (마지막: {slow[-1]})')
                self.status(phase='접근', detail=f'게이트 {gate} 까지 ({time.monotonic() - t0:.0f}s, 속도 부족 {n_slow})')
            time.sleep(0.3)
        if not path:
            return dict(res, ok=False, reason=f'출발 후 {csv_timeout:.0f}s 안에 새 csv 가 안 생김 (go: {out[-150:]})', rule=True)
        if gate is not None:
            res['gate_slow'] = n_slow
            self.log(f'  게이트 통과 → run 시작 ({time.monotonic() - t0:.1f}s, 속도 부족 {n_slow} 번)')
        res['csv'] = os.path.basename(path)
        jpath = path[:-4] + '.json'
        self.log(f'  run 로그 {res["csv"]}')
        meta0 = self._json(jpath)
        for _ in range(10):                      # json 이 아직 다 안 써졌으면 최대 1 s 기다린다
            if meta0.get('config'):
                break
            time.sleep(0.1)
            meta0 = self._json(jpath)
        mm0 = config_mismatch(meta0, e, os.path.basename(path), gate)
        if mm0:                                  # 다 돌고 나서가 아니라 출발 직후에 멈춘다 (12-31)
            return dict(res, ok=False, rule=True, config_mismatch=mm0, reason='설정 불일치 (출발 직후 정지): ' + '; '.join(mm0))
        wp = read_waypoints(meta0.get('waypoints') or meta0.get('config', {}).get('waypoint_file', ''))
        if not wp:
            return dict(res, ok=False, reason='웨이포인트를 못 읽어 바퀴를 셀 수 없음 — 정지', rule=True)
        lc = LapCounter(center_of(wp))
        live = LiveCsv(path)
        last_grow, t_end_max = time.monotonic(), time.monotonic() + 30.0 * self.a.laps + 60
        early, halted_by_us, why, t_halt = None, False, '', None
        while True:
            self.check_stop()
            rows = live.read()
            for r in rows:
                lc.add(fnum(r['t']), fnum(r['gt_x']), fnum(r['gt_y']))
            if rows:
                last_grow = time.monotonic()
            meta = self._json(jpath)
            if 'stop_reason' in meta:
                early = meta['stop_reason']
                break
            if lc.laps >= self.a.laps:
                why = 'laps'
                break
            sw = self.stall_window(n)
            pr = lc.progress_since(sw)
            if pr is not None and pr < STALL_RAD:
                why = f'정체 — {sw:.0f}s 동안 거의 안 나감 (장애물 앞에서 멈춤?)'
                break
            if time.monotonic() - last_grow > LOG_SILENT:
                why = f'csv 가 {LOG_SILENT:.0f}s 동안 안 자람 (노드 멈춤?)'
                break
            if time.monotonic() > t_end_max:
                why = '시간 초과'
                break
            self.status(phase=f'주행 {int(lc.laps)}/{self.a.laps} 바퀴', detail=f'{lc.laps:.2f} 바퀴')
            time.sleep(0.05 if self.dry else 0.5)
        # 정리
        self.status(phase='정리', detail='halt → Ctrl+C')
        if early is None:
            halted_by_us = True
            t_halt = time.strftime('%Y%m%d_%H%M%S')
            self.log(f'  {"목표 바퀴" if why == "laps" else why} ({lc.laps:.2f} 바퀴) → halt')
            # ★ 12-19 2 번: 젯슨 부하로 halt 의 ros2 topic pub 이 안 나가 13 s (1 바퀴) 를 더 달렸다.
            #   halt 뒤 노드가 run 을 끝냈는지 (json stop_reason) 보고, 아니면 한 번 더 halt, 그래도 아니면 바로 Ctrl+C.
            for k in range(2):
                self.car.halt()
                t0 = time.monotonic()
                while time.monotonic() - t0 < HALT_CONFIRM and 'stop_reason' not in self._json(jpath):
                    time.sleep(0.3)
                if 'stop_reason' in self._json(jpath):
                    break
                self.log(f'  ★ halt 뒤 {HALT_CONFIRM:.0f}s 동안 노드가 안 섬' + (' → halt 한 번 더' if k == 0 else ' → 바로 Ctrl+C'))
                res['halt_retry'] = k + 1
            self.active = False
        else:
            self.log(f'  ★ 노드가 먼저 run 을 끝냄: {early} ({lc.laps:.2f} 바퀴) → halt')
            self.car.halt()
            self.active = False
        self.shutdown_car('run 끝')
        res['t_end'] = now_s()
        meta = self._json(jpath)
        stop_reason = meta.get('stop_reason')
        res['stop_reason'] = stop_reason
        try:
            s = analyze(path, meta, center_of(wp))
        except Exception as exc:  # noqa: BLE001
            s = {'error': f'{type(exc).__name__}: {exc}'}
        res['summary'] = s
        res['json_infeasible'] = meta.get('infeasible')
        if gate is not None:
            res['gate'] = meta.get('gate')
        # ★ 12-19 게이트 모드: 노드가 'QP infeasible …' 로 끝낸 run 은 결과 (계산 실패) — 사람 대기 없이 기록
        gate_result = gate is not None and not halted_by_us and str(early).startswith(INFEASIBLE_PREFIX)
        # 규칙 판정 (1차 관문)
        bad = []
        if not halted_by_us and not gate_result:
            bad.append(f'우리가 세우기 전에 run 이 끝남: {early}')
        elif halted_by_us and why != 'laps':
            bad.append(why)
        if s.get('laps', 0) < self.a.laps and why == 'laps':
            bad.append(f"csv 바퀴 {s.get('laps')} < {self.a.laps}")
        # ★ 12-19 5 번: halt 가 /drive 0 도 쏘는데, enabled=false 보다 먼저 노드에 닿으면 노드가
        #   '/drive 에 다른 발행자 [_ros2cli_…]' 로 끝낸다. 우리 halt 의 ros2 CLI 이므로 우리가 세운 것으로 본다.
        # ★ 12-19 8 번: 목표 바퀴 뒤 halt 를 보낸 3.5 s 사이에 '상태 오래됨 (0.33s)' 로 노드가 먼저 끝냈다 (halt 의
        #   ros2 CLI 기동 부하로 mocap 이 잠깐 밀린 듯). 바퀴는 다 채웠고 halt 뒤에 끝났으니 우리가 세운 것으로 본다.
        if halted_by_us and why == 'laps' and t_halt and isinstance(stop_reason, str) \
                and stop_reason not in OUR_STOPS and str(meta.get('ended', '')) >= t_halt:
            self.log(f'  (halt 를 보낸 뒤 노드가 먼저 끝냄: {stop_reason} — 바퀴는 다 채움, 우리가 세운 것으로 봄)')
            stop_reason = OUR_STOPS[0]
        if halted_by_us and isinstance(stop_reason, str) and stop_reason.startswith('/drive 에 다른 발행자') \
                and '_ros2cli' in stop_reason:
            self.log(f'  (stop_reason 이 우리 halt 의 /drive 0 발행 — 우리가 세운 것으로 봄: {stop_reason[:60]})')
            stop_reason = OUR_STOPS[0]
        if stop_reason not in OUR_STOPS and halted_by_us:
            bad.append(f'stop_reason 이 우리가 세운 것이 아님: {stop_reason}')
        mm = config_mismatch(meta, e, os.path.basename(path), gate)
        if mm:
            bad.append('설정 불일치: ' + '; '.join(mm))
        res['config_mismatch'] = mm
        if bad:
            res.update(ok=False, reason=' / '.join(bad), rule=True)
            if n in X.ANISO_CHECK and not self.a.slow and e['noise'] == 'aniso' and (
                    'infeasible' in str(stop_reason) or '정체' in ' '.join(bad)):
                res['reason'] += ' ★ 첫 seed 의 aniso run 실패 — 계속하기 전에 사람이 확인'
            return res
        if gate_result:
            res.update(ok=True, rule=False, result='infeasible',
                       reason=f"결과: 계산 실패 {s.get('laps', lc.laps):.2f} 바퀴 ({early})")
            return res
        res.update(ok=True, reason='규칙 통과', rule=False)
        return res

    @staticmethod
    def _json(p):
        try:
            with open(p) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def prev_runs(self, e, n):
        out = []
        for jl in sorted(glob.glob(os.path.join(self.data_dir, 'auto_*.jsonl'))):
            try:
                for ln in open(jl):
                    try:
                        r = json.loads(ln)
                    except ValueError:
                        continue
                    if (r.get('scen'), r.get('method'), r.get('noise'), r.get('margin')) == \
                            (e['scen'], e['method'], e['noise'], e['margin']) and r.get('summary') and r.get('n') != n:
                        s = r['summary']
                        out.append({'n': r['n'], 'seed': r.get('seed'), 'ok': r.get('ok'),
                                    **{k: s.get(k) for k in ('laps', 'duration_s', 'feasible_pct', 'infeasible_rows',
                                                             'B_neg_rows', 'clear_min_cp', 'speed_med', 'gt_jumps',
                                                             'solve_ms_p95')}})
            except OSError:
                pass
        return out[-4:]

    def review(self, n, res):
        e = X.exp_spec(n, self.a.slow)
        csvp = os.path.join(self.data_dir, res['csv'])
        meta = self._json(csvp[:-4] + '.json')
        prompt = build_prompt(n, e, meta, res.get('summary', {}), self.prev_runs(e, n), self.a.laps, self.a.gate)
        self.status(phase='분석 중', detail='Claude 판정')
        self.log('  Claude 판정 요청…')
        t0 = time.monotonic()
        fake = self.a.claude_fake if self.dry else None
        if self.dry and fake == 'real':
            fake = None
        rv = claude_review(prompt, fake=fake, model=self.a.model)
        # ★ 12-19 13 번: 한 번 60 s 시간 초과로 멈췄다 (주행은 정상). 실행 실패·시간 초과면 한 번 더 묻는다.
        if rv.get('ok') is None and rv.get('error') and fake is None:
            self.log(f"  Claude 판정 실패 ({rv['error']}) → 한 번 더")
            rv = claude_review(prompt, fake=fake, model=self.a.model)
        rv['elapsed_s'] = round(time.monotonic() - t0, 1)
        rv['prompt'] = prompt
        with open(csvp[:-4] + '.review.json', 'w') as f:
            json.dump(rv, f, indent=2, ensure_ascii=False)
        self.log(f"  Claude ({rv['elapsed_s']}s): ok={rv['ok']} {rv['reason']}" + (f" ✗ {rv['error']}" if rv['error'] else ''))
        self.log(f"    원문: {rv['raw'][:400]!r}")
        if rv['ok'] is None:
            return False, f"Claude 판정 실패 ({rv['error']}) — 사람 확인"
        return rv['ok'], 'Claude: ' + rv['reason']

    def record(self, res):
        s = res.get('summary', {})
        self.log(f"  결과 {res['n']} 번 {res['t_start']}~{res.get('t_end', '-')}  바퀴 {s.get('laps')}  "
                 f"{s.get('duration_s')} s  최소 거리 cp {s.get('clear_min_cp')} m (안전선 rho {s.get('rho')})  "
                 f"feasible {s.get('feasible_pct')} %  infeasible {s.get('infeasible_rows')}  B<0 {s.get('B_neg_rows')}  "
                 f"속도 {s.get('speed_med')}  점프 {s.get('gt_jumps')}  stop_reason {res.get('stop_reason')!r}")
        self.log(f"  ⇒ {'OK' if res['ok'] else '멈춤'} — {res['reason']}")
        with open(self.jsonl, 'a') as f:
            f.write(json.dumps(res, ensure_ascii=False) + '\n')
        last = f"{res['n']}번 {'OK' if res['ok'] else '멈춤'} {s.get('laps', '-')}바퀴 — {res['reason']}"
        self.status(last=last[:300])

    def wait_human(self, n, reason):
        """사람 대기: resume same → n, resume next → n+1, stop/finish → None."""
        self.log(f'■ 사람 대기 ({n} 번): {reason}')
        self.status(phase='멈춤 (사람 대기)', detail=reason[:300], wait='1')
        while True:
            c = self.ctl()
            if self.finish or c == 'stop':
                return None
            if c == 'resume same':
                self.log(f'명령: 같은 번호 다시 ({n})')
                self.status(wait='0')
                return n
            if c == 'resume next':
                self.log(f'명령: 다음 번호로 계속 ({n + 1})')
                self.status(wait='0')
                return n + 1
            if c:
                self.log(f'명령 무시: {c}')
            time.sleep(0.5)

    def main(self):
        a = self.a
        self.log(f'═══ 자동 진행 시작 {a.start}~{a.end}, {a.laps} 바퀴, 간격 {a.gap}s'
                 f'{", aniso 1.0 m/s 대체" if a.slow else ""}{", Claude 판정 끔" if a.no_claude else ""}'
                 f'{", 게이트 출발 웨이포인트 " + str(a.gate) + " (상한 " + format(a.gate_timeout, "g") + " s)" if a.gate is not None else ""}'
                 f', 정체 기준 {self.stall_window(a.start):g}~{self.stall_window(a.end):g} s'
                 f'{", ★ DRY (명령 안 부름)" if self.dry else ""}  pid {os.getpid()}  git {git_head()}')
        n, why_end = a.start, '끝 번호까지 완료'
        try:
            while n <= a.end:
                res = self.run_one(n)
                self.shutdown_car('run 끝')       # 실패로 일찍 돌아왔어도 launch 를 내린다 (차 정지 상태로 대기)
                if res['ok'] and not a.no_claude:
                    ok, reason = self.review(n, res)
                    if res.get('result') == 'infeasible':     # 게이트 모드 계산 실패 결과는 그 표시를 남긴다
                        reason = f"{res['reason']} / {reason}"
                    res.update(ok=ok, reason=reason, claude=True)
                self.record(res)
                if not res['ok']:
                    nxt = self.wait_human(n, res['reason'])
                    if nxt is None:
                        why_end = f'{n} 번에서 멈춤 — {res["reason"]}'
                        break
                    n = nxt
                    continue
                if self.finish:
                    why_end = f'{n} 번 끝나고 멈춤 (finish 명령)'
                    n += 1
                    break
                n += 1
            self.status(n=min(n, a.end))
        except Stop as exc:
            why_end = f'{n} 번 도중 정지: {exc}'
            self.log(f'■ {why_end}')
            self.shutdown_car('정지 명령')
        finally:
            self.shutdown_car('진행기 종료')
        self.log(f'═══ 자동 진행 끝: {why_end}')
        self.status(running='0', phase='끝남', detail=why_end[:300], wait='0')


def git_head():
    try:
        return subprocess.run(['git', '-C', ROOT, 'rev-parse', '--short', 'HEAD'], stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL, text=True, timeout=5).stdout.strip()
    except Exception:  # noqa: BLE001
        return '?'


def _sig(signum, _f):
    raise Stop(f'신호 {signal.Signals(signum).name}')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('start', type=int)
    p.add_argument('end', type=int)
    p.add_argument('--laps', type=int, default=X.LAPS)
    p.add_argument('--gap', type=int, default=10)
    p.add_argument('--slow', action='store_true', help='aniso 번호를 1.0 m/s · L 0.83 · k_alpha 3 으로')
    p.add_argument('--no-claude', action='store_true', help='규칙 판정만')
    p.add_argument('--model', default='sonnet')
    p.add_argument('--dry', action='store_true', help='remote.sh·drive.sh 를 부르지 않고 가짜 run 으로 흐름 시험')
    p.add_argument('--dry-src', default=os.path.join(DATA_DIR, '20261219_170939_mrcbf_aniso_s1_e2_AM_arc015_mrcbf_v1.50_L0.99_ka5_aniso.csv'))
    p.add_argument('--dry-speed', type=float, default=10.0, help='dry 재생 배속')
    p.add_argument('--stall', type=float, default=None,
                   help=f'정체 판정 시간 [s]. 없으면 실험 1 {STALL_WINDOW:g}, 실험 2 {STALL_WINDOW_EXP2:g}')
    p.add_argument('--gate', type=int, default=None, help='게이트 출발: 게이트 웨이포인트 번호 (o_track 190 권장)')
    p.add_argument('--gate-timeout', type=float, default=30.0, help='게이트 접근 시간 상한 [s] (노드 gate_timeout)')
    p.add_argument('--dry-fault', action='append',
                   help='번호:manual|config|notready|stall|infeasible|gateslow|gatetimeout')
    p.add_argument('--claude-fake', default='ok', choices=['ok', 'bad', 'garbage', 'real'],
                   help='dry 에서 Claude 대신 쓸 답 (real = 실제 호출)')
    a = p.parse_args(argv)
    try:
        X.auto_start_args(a.start, a.end, a.laps, a.gap, gate=a.gate)
        if not 5.0 <= a.gate_timeout <= 300.0:
            raise ValueError('게이트 시간 상한은 5~300 s')
    except ValueError as exc:
        p.error(str(exc))
    for s in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(s, _sig)
    auto = Auto(a)
    try:
        auto.main()
    except Exception:
        auto.status(running='0', phase='오류로 끝남', wait='0')
        raise
    return 0


if __name__ == '__main__':
    sys.exit(main())
