#!/usr/bin/env python3
"""
trcbf_node — TRCBF 안전 필터 실차 노드 (mocap 은 정답으로만 쓴다).

  구독: /mpc/state (Odometry, mlcs_mpc mocap_bridge 의 pose·속도 = ground truth). 기준점은
        state_ref (launch 가 mocap.yaml ref_point 를 넘긴다, 11-26 부터 front = 앞축 중심) 이고,
        받자마자 뒤축으로 바꿔 쓴다 (core/model.state_to_rear — 자전거 모델·control point 가 뒤축 기준)
        /mocap/valid, /mpc/enabled, /mpc/manual, /mpc/go
  발행: /drive (AckermannDriveStamped), /trcbf/status (String JSON), /trcbf/markers (RViz)
  기록: <log_dir>/<시각>_<method>[_ct]_<noise>_s<seed>[_<tag>].csv  + 같은 이름의 .json
        (_ct = margin c(t) 켬. json 은 설정 전체, 끝날 때 종료 사유·주기 수가 더해진다)

■ 한 주기 (control_rate) — 계산은 전부 core/controller.py (ROS 없이 시험 가능)

  ① EKF 예측 (직전 입력 유지)  ② N 주기마다 mocap pose + 주입 noise 로 y_k, EKF 갱신
  ③ pure pursuit u_des  ④ TRS 로 장애물마다 row 하나 + 입력 집합 → 2변수 QP
  ⑤ (v, ω) → 실제 조향 δ = atan(ωL/v) → mlcs_mpc 조향 맵으로 서보 명령 → /drive

  ground truth 는 /mpc/state 를 받은 시각에서 지금까지 그 속도로 외삽한다 (수신 지연 보정).

■ 정지 — 하나라도 걸리면 speed=0 을 control_rate 로 계속 보낸다 (VESC 는 마지막 명령을 유지한다)

  설정·경로 오류, 상태 수신 전, 상태값 비정상 (nan), mocap 무효, 상태 오래됨, 수동 조종
  (/mpc/manual: 조이스틱 START·수동 모드), /mpc/enabled=false, /drive 에 다른 발행자 (다른
  컨트롤러가 떠 있음), 고장 (타이머 안의 예외 — 래치, /mpc/enabled false→true 로만 풀린다).
  달리던 중 걸리면 그 run 을 끝내고 로그를 닫는다. QP 가 infeasible 이면 그 주기는 speed=0
  (조향 유지) 이고, max_infeasible_ticks 번 이어지면 run 을 끝낸다.

■ 출발 — 혼자 다시 출발하지 않는다

  /mpc/enabled=true 이고 아무 정지 조건도 없을 때, 새 출발 요청이 run 을 시작한다:
  /mpc/enabled false→true (./drive.sh go), 조이스틱 LB (수동→자율), /mpc/go (조이스틱 B).
  정지 조건이 걸려 있는 동안 들어온 요청은 버린다. run k 의 noise seed 는 seed + k 다.

■ 끄기 — ./drive.sh halt (enabled=false, /drive 0) 를 먼저, 그다음 launch 터미널 Ctrl+C.
  Ctrl+C·SIGTERM 에서는 0.3 s 동안 speed=0 을 보낸 뒤 내린다. 하드웨어 킬스위치는 항상 손에.
  ★ ./drive.sh stop 은 이 노드를 죽이지 않는다 (install/mlcs_mpc/ 경로만 찾는다).
"""

import csv
import json
import math
import os
import signal
import subprocess
import time
import traceback
from dataclasses import asdict, fields

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from mlcs_mpc.hmpc_core import steer_to_command
from trcbf_ros.core.controller import Config, TrcbfController
from trcbf_ros.core.model import STATE_REFS, state_to_rear
from trcbf_ros.core.pursuit import load_path

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ELLIPSE_POINTS = 48
LOG_FLUSH_ROWS = 50
STOP_PUBLISH_TIME = 0.3     # 종료할 때 speed=0 을 보내는 시간 [s]
STOP_PUBLISH_PERIOD = 0.02
SAFE_DRIVE_PUBLISHERS = ('safety_node',)   # /drive 발행자지만 정지 명령만 낸다 (아래 _other_drive_publishers)


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def resolve_waypoints(name):
    """Absolute/relative path if it exists, else mlcs_mpc's installed waypoints/<name>."""
    if not name:
        raise FileNotFoundError('waypoint_file 이 비어 있다')
    path = os.path.expanduser(name)
    if os.path.isfile(path):
        return path
    from ament_index_python.packages import get_package_share_directory
    cand = os.path.join(get_package_share_directory('mlcs_mpc'), 'waypoints', name)
    if os.path.isfile(cand):
        return cand
    raise FileNotFoundError(f'웨이포인트를 찾을 수 없다: {name}')


def git_describe():
    """Commit of the package source (symlink install points into the source tree), with '-dirty'
    when the package directory has uncommitted or untracked files."""
    try:
        pkg = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        run = lambda *a: subprocess.run(['git', '-C', pkg, *a], capture_output=True, text=True,  # noqa: E731
                                        timeout=2.0, check=False).stdout.strip()
        head = run('rev-parse', '--short', 'HEAD')
        if not head:
            return None
        return head + ('-dirty' if run('status', '--porcelain', '--', '.') else '')
    except (OSError, subprocess.SubprocessError):
        return None


class RunLog:
    """One CSV per run; the header comes from the first row. The JSON gets end fields on close."""

    def __init__(self, path, meta):
        self.path, self.meta = path, dict(meta)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self._write_meta()
        self.f = open(path, 'w', newline='')
        self.w = None
        self.n = 0

    def _write_meta(self):
        with open(self.path[:-4] + '.json', 'w') as f:
            json.dump(self.meta, f, indent=2, ensure_ascii=False)

    def write(self, row):
        if self.w is None:
            self.w = csv.DictWriter(self.f, fieldnames=list(row))
            self.w.writeheader()
        self.w.writerow(row)
        self.n += 1
        if self.n % LOG_FLUSH_ROWS == 0:
            self.f.flush()

    def close(self, reason, **extra):
        if self.f.closed:
            return
        self.f.close()
        self.meta.update({'ended': time.strftime('%Y%m%d_%H%M%S'), 'stop_reason': reason,
                          'rows': self.n, **extra})
        self._write_meta()


class TrcbfNode(Node):

    def __init__(self):
        super().__init__('trcbf_node')
        defaults = Config()
        for f in fields(Config):
            self.declare_parameter(f.name, getattr(defaults, f.name))
        self.declare_parameter('state_timeout', 0.2)
        self.declare_parameter('require_enable', True)
        self.declare_parameter('bench', False)
        self.declare_parameter('max_time', 0.0)          # run 길이 상한 [s], 0 = 없음
        self.declare_parameter('max_infeasible_ticks', 25)  # 연속 infeasible 이 이만큼이면 run 종료
        self.declare_parameter('log_dir', '~/mlcs_data/trcbf')
        self.declare_parameter('tag', '')
        self.declare_parameter('marker_rate', 10.0)
        # /mpc/state 기준점 rear | front. 기본값 없음 — launch 가 mocap.yaml ref_point 를 넘긴다.
        #   launch 없이 띄우고 빠뜨리면 정지 상태로 기다린다 (앞축 data 를 뒤축으로 읽지 않게)
        self.declare_parameter('state_ref', '')
        gp = lambda n: self.get_parameter(n).value  # noqa: E731

        vals = {}
        for f in fields(Config):
            v = gp(f.name)
            vals[f.name] = [float(x) for x in v] if isinstance(getattr(defaults, f.name), list) else v
        self.cfg = Config(**vals)
        self.state_timeout = float(gp('state_timeout'))
        self.require_enable = bool(gp('require_enable'))
        self.bench = bool(gp('bench'))
        self.max_time = float(gp('max_time'))
        self.max_infeasible = int(gp('max_infeasible_ticks'))
        self.log_dir = os.path.expanduser(str(gp('log_dir')))
        self.tag = str(gp('tag'))
        self.git = git_describe()

        self.ctrl, self.init_error, self.path_file = None, None, None
        self.state_ref = str(gp('state_ref'))
        try:
            self.cfg.validate()
            if self.state_ref not in STATE_REFS:
                raise ValueError(f'state_ref 는 {"|".join(STATE_REFS)}: {self.state_ref!r} '
                                 '(launch 로 띄우면 mocap.yaml 의 ref_point 가 들어간다)')
        except ValueError as exc:
            self.init_error = f'설정 오류: {exc}'
            self.state_ref = None       # 상태를 받지 않는다 (init 으로 이미 정지)
        if self.init_error is None:
            try:
                self.path_file = resolve_waypoints(self.cfg.waypoint_file)
                path = load_path(self.path_file)
            except (OSError, ValueError) as exc:
                self.init_error = f'경로 오류: {exc}'
        if self.init_error is None:
            try:                    # e.g. method mrcbf without cvxpy/Clarabel
                self.ctrl = TrcbfController(self.cfg, path)
            except (ImportError, ValueError) as exc:
                self.init_error = f'설정 오류: {exc}'
        if self.init_error is not None:
            self.get_logger().error(f'✗ {self.init_error} — 정지 상태로 대기')

        # ── 상태 ─────────────────────────────────────────────────────
        self.gt = None              # 뒤축 (x, y, yaw), ground truth (state_ref 에서 바꾼 값)
        self.gt_twist = (0.0, 0.0, 0.0)  # 뒤축의 차체 속도 (vx, vy, yaw rate)
        self.gt_t = None
        self.mocap_valid = False
        self.enabled = not self.require_enable
        self.manual = False
        self.arm_request = False
        self.running = False
        self.fault = None
        self.trial = 0
        self.log = None
        self.last = None            # 마지막 Step (마커용)
        self.stop_key = 'init'
        self.n_infeasible = 0
        self.consec_infeasible = 0
        self._viz_error_logged = False

        # ── 통신 ─────────────────────────────────────────────────────
        self.create_subscription(Odometry, '/mpc/state', self._state_cb, 10)
        self.create_subscription(Bool, '/mocap/valid', self._valid_cb, 10)
        self.create_subscription(Bool, '/mpc/enabled', self._enable_cb, LATCHED)
        self.create_subscription(Bool, '/mpc/manual', self._manual_cb, LATCHED)
        self.create_subscription(Bool, '/mpc/go', self._go_cb, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.status_pub = self.create_publisher(String, '/trcbf/status', 1)
        self.marker_pub = self.create_publisher(MarkerArray, '/trcbf/markers', 1)
        self.create_timer(1.0 / self.cfg.control_rate, self._tick)
        self.create_timer(1.0 / float(gp('marker_rate')), self._markers)
        self.create_timer(0.5, self._status)

        c = self.cfg
        self.get_logger().info(
            f'trcbf_node 시작 — method={c.method} margin={c.margin} noise={c.noise} '
            f'seed={c.seed} k_alpha={c.k_alpha} alpha={c.alpha_form}'
            f'{"" if c.alpha_form == "linear" else " (a=" + format(c.alpha_a, "g") + ")"} gamma={c.gamma} w_omega={c.w_omega} '
            f'v_ref={c.v_ref} 후진={"켬 (최대 " + format(c.v_rev(), "g") + " m/s)" if c.reverse else "끔"}, '
            f'장애물 {len(c.obs_s)}개 (obs_lateral={c.obs_lateral}), '
            f'{c.control_rate:.0f} Hz 제어 / {c.meas_rate:.0f} Hz 측정, '
            f'/mpc/state 기준점 {self.state_ref} (wheelbase {c.wheelbase}), git {self.git}')
        if self.bench:
            self.get_logger().warn('★ bench=true — 속도는 항상 0, 조향만 움직인다')

    # ── 콜백 ─────────────────────────────────────────────────────────
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _state_cb(self, m):
        if self.state_ref is None:
            return
        p, tw = m.pose.pose, m.twist.twist
        self.gt, self.gt_twist = state_to_rear(
            (p.position.x, p.position.y, yaw_from_quat(p.orientation)),
            (tw.linear.x, tw.linear.y, tw.angular.z), self.state_ref, self.cfg.wheelbase)
        self.gt_t = self._now()

    def _valid_cb(self, m):
        self.mocap_valid = bool(m.data)

    def _enable_cb(self, m):
        was, self.enabled = self.enabled, bool(m.data)
        if self.enabled and not was:
            self.arm_request = True
            if self.fault is not None:
                self.get_logger().info(f'고장 래치 해제 (/mpc/enabled false→true): {self.fault}')
                self.fault = None
            self.get_logger().info('▶ /mpc/enabled=true — 새 run 시작 요청')

    def _manual_cb(self, m):
        was, self.manual = self.manual, bool(m.data)
        if was and not self.manual:
            self.arm_request = True
            self.get_logger().info('▶ 조종권 반환 — 새 run 시작 요청')

    def _go_cb(self, m):
        # ★ 11-30 젯슨: 조이스틱 B 는 mlcs_mpc hmpc_node 처럼 /mpc/enabled=true 도 겸한다. 예전엔 enabled 가
        #   false 면 B 를 버려서, 제어판·조이스틱만으로는 출발할 수 없었다 (./drive.sh go 가 따로 필요).
        #   고장 래치는 여기서 풀지 않는다 (README: /mpc/enabled false→true 로만).
        if m.data:
            if not self.enabled:
                self.get_logger().info('B — 출발 (/mpc/enabled=true 와 같게)')
            self.enabled = True
            self.arm_request = True

    # ── 주기 ─────────────────────────────────────────────────────────
    def _blocked(self, now):
        """(key, message) of the first stop condition, or (None, None)."""
        if self.init_error is not None:
            return 'init', self.init_error
        if self.fault is not None:
            return 'fault', f'고장 (래치): {self.fault}'
        if self.gt is None:
            return 'no_state', '상태 수신 전'
        if not all(math.isfinite(v) for v in (*self.gt, *self.gt_twist)):
            return 'bad_state', '상태값 비정상 (nan/inf)'
        if not self.mocap_valid:
            return 'mocap', 'mocap 무효'
        age = now - self.gt_t
        if age > self.state_timeout:
            return 'stale', f'상태 오래됨 ({age:.2f}s)'
        if self.manual:
            return 'manual', '수동 조종 중'
        if not self.enabled:
            return 'disabled', '출발 대기 (/mpc/enabled=false)'
        others = self._other_drive_publishers()
        if others:
            return 'other_drive', f'/drive 에 다른 발행자 {others} — 다른 컨트롤러가 떠 있다'
        return None, None

    def _other_drive_publishers(self):
        """Names of /drive publishers other than this node and mlcs_mpc safety_node.

        safety_node holds a /drive publisher from its start but only publishes speed 0 after a trip,
        and a trip also latches /mpc/enabled=false, which stops this node."""
        names = [i.node_name for i in self.get_publishers_info_by_topic('/drive')]
        mine = self.get_name()
        if mine in names:
            names.remove(mine)
        return [n for n in names if n not in SAFE_DRIVE_PUBLISHERS]

    def _gt_now(self, now):
        """Ground truth extrapolated from the receive time to now with the body velocity."""
        x, y, yaw = self.gt
        vx, vy, r = self.gt_twist
        a = max(0.0, now - self.gt_t)
        c, s = math.cos(yaw), math.sin(yaw)
        return (x + a * (vx * c - vy * s), y + a * (vx * s + vy * c), yaw + a * r)

    def _tick(self):
        try:
            self._tick_body()
        except Exception as exc:  # noqa: BLE001 — 어떤 예외든 차를 세우고 래치한다
            self.fault = f'{type(exc).__name__}: {exc}'
            self.get_logger().error(f'✗ 고장: {self.fault}\n{traceback.format_exc()}')
            if self.running:
                self._stop_run(f'고장: {self.fault}')
            self._publish(0.0, 0.0)

    def _tick_body(self):
        now = self._now()
        key, msg = self._blocked(now)
        if key is not None:
            if self.running:
                self._stop_run(msg)
            elif key != self.stop_key:
                self.get_logger().warn(f'정지: {msg}')
            self.stop_key = key
            self.arm_request = False          # 정지 중에 들어온 출발 요청은 버린다
            self._publish(0.0, 0.0)
            return
        if not self.running:
            if not self.arm_request:
                if self.stop_key != 'arm':
                    self.get_logger().info(
                        '대기: 새 run 은 /mpc/enabled false→true (./drive.sh go), LB 또는 /mpc/go')
                    self.stop_key = 'arm'
                self._publish(0.0, 0.0)
                return
            self._start_run(now)

        st = self.ctrl.step(now, self._gt_now(now), bench=self.bench)
        self.last = st
        if st.feasible:
            self.consec_infeasible = 0
        else:
            self.n_infeasible += 1
            self.consec_infeasible += 1
        speed, cmd = self._clamp(st.speed, steer_to_command(st.delta, self.cfg.steer_map_cmd,
                                                            self.cfg.steer_map_act))
        self._publish(speed, cmd)
        row = dict(st.row)
        row.update({'stamp': now, 'speed_cmd': speed, 'steer_cmd': cmd, 'gt_age': now - self.gt_t})
        self.log.write(row)
        if 0 < self.max_infeasible <= self.consec_infeasible:
            self._stop_run(f'QP infeasible {self.consec_infeasible} 주기 연속')
        elif self.max_time > 0.0 and row['t'] >= self.max_time:
            self._stop_run(f'max_time {self.max_time:.0f}s 도달')

    def _clamp(self, speed, steer):
        """Last guard before /drive: finite, -v_rev <= speed <= v_max (v_rev = 0 without reverse),
        |steer| <= max_steer."""
        if not (math.isfinite(speed) and math.isfinite(steer)):
            return 0.0, 0.0
        return (min(max(float(speed), -self.cfg.v_rev()), self.cfg.v_max),
                min(max(float(steer), -self.cfg.max_steer), self.cfg.max_steer))

    def _start_run(self, now):
        c = self.cfg
        self.ctrl.reset(now, self._gt_now(now), self.trial)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        name = f'{stamp}_{c.method}{"_ct" if c.margin and c.method == "trcbf" else ""}_{c.noise}_s{c.seed + self.trial}'
        if self.tag:
            name += f'_{self.tag}'
        meta = {'config': asdict(c), 'trial': self.trial, 'seed': c.seed + self.trial,
                'waypoints': self.path_file, 'bench': self.bench, 'eta_gamma': self.ctrl.eta,
                'c_max': self.ctrl.margin.c_max, 'delta_max_actual': self.ctrl.delta_max,
                'obstacles_xy_rho': [[ob.cx, ob.cy, ob.rho] for ob in self.ctrl.obstacles],
                'obstacles_ell_rdisc': [[ob.ell, ob.r_disc] for ob in self.ctrl.obstacles],
                'state_ref': self.state_ref,
                'git': self.git, 'started': stamp, 'started_stamp': now}
        self.log = RunLog(os.path.join(self.log_dir, name + '.csv'), meta)
        self.running, self.arm_request = True, False
        self.n_infeasible = self.consec_infeasible = 0
        self.stop_key = None
        self.get_logger().info(f'▶ run {self.trial} 시작 (seed {c.seed + self.trial}) → {self.log.path}')
        self.trial += 1

    def _stop_run(self, reason):
        self.running = False
        self.arm_request = False
        if self.log is not None:
            self.log.close(reason, infeasible=self.n_infeasible)
            self.get_logger().warn(
                f'■ run 종료: {reason} — {self.log.n} 주기, infeasible {self.n_infeasible} → {self.log.path}')
            self.log = None
        self._publish(0.0, 0.0)

    def _publish(self, speed, steer):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.drive.speed = 0.0 if self.bench else float(speed)
        m.drive.steering_angle = float(steer)
        self.drive_pub.publish(m)

    def shutdown_stop(self):
        """On exit: close the run and send speed=0 for STOP_PUBLISH_TIME (context still valid)."""
        if self.running:
            self._stop_run('노드 종료')
        for _ in range(int(round(STOP_PUBLISH_TIME / STOP_PUBLISH_PERIOD))):
            self._publish(0.0, 0.0)
            time.sleep(STOP_PUBLISH_PERIOD)

    # ── 상태·시각화 (실패해도 주행 루프에는 영향 없음) ────────────────────
    def _status(self):
        try:
            s = {'running': self.running, 'trial': self.trial, 'stop': self.stop_key,
                 'fault': self.fault}
            if self.running and self.last is not None:
                r = self.last.row
                s.update({k: round(float(r[k]), 4) for k in ('t', 'c', 'u_v', 'nees')})
                s['B_min'] = round(min(float(r[f'B{j}']) for j in range(len(self.ctrl.obstacles))), 4) \
                    if self.ctrl.obstacles else None      # one row per obstacle and car disc
                s['infeasible'] = self.n_infeasible
            self.status_pub.publish(String(data=json.dumps(s, ensure_ascii=False)))
        except Exception as exc:  # noqa: BLE001
            self._viz_error(exc)

    def _markers(self):
        try:
            self._markers_body()
        except Exception as exc:  # noqa: BLE001
            self._viz_error(exc)

    def _viz_error(self, exc):
        if not self._viz_error_logged:
            self.get_logger().warn(f'시각화 오류 (주행과 무관, 한 번만 출력): {type(exc).__name__}: {exc}')
            self._viz_error_logged = True

    def _markers_body(self):
        if self.ctrl is None:
            return
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def mk(mid, kind, rgba, scale):
            m = Marker()
            m.header.frame_id, m.header.stamp = 'map', stamp
            m.ns, m.id, m.type, m.action = 'trcbf', mid, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
            return m

        def circle(cx, cy, r):
            return [Point(x=cx + r * math.cos(a), y=cy + r * math.sin(a), z=0.02)
                    for a in np.linspace(0.0, 2.0 * math.pi, ELLIPSE_POINTS + 1)]

        for j, ob in enumerate(self.ctrl.obstacles):
            body = mk(1000 + j, Marker.CYLINDER, (0.5, 0.5, 0.5, 0.8), 2.0 * (ob.rho - (ob.r_disc if math.isfinite(ob.r_disc) else self.cfg.r_car)))
            body.pose.position.x, body.pose.position.y, body.scale.z = ob.cx, ob.cy, 0.2
            ring = mk(2000 + j, Marker.LINE_STRIP, (0.9, 0.2, 0.2, 0.9), 0.01)
            ring.points = circle(ob.cx, ob.cy, ob.rho)
            arr.markers += [body, ring]
        if self.running and self.last is not None:
            xh, P = self.ctrl.xhat, self.ctrl.P
            c = float(self.last.row['c'])
            # 위치 성분의 confidence ellipse: 3차원 ellipsoid 를 (x, y) 로 사영하면 P 의 위치 블록이다
            L = np.linalg.cholesky(c * self.ctrl.eta * P[:2, :2])
            ell = mk(1, Marker.LINE_STRIP, (0.1, 0.4, 0.9, 1.0), 0.012)
            ell.points = [Point(x=float(xh[0] + w[0]), y=float(xh[1] + w[1]), z=0.03)
                          for w in (L @ np.array([math.cos(a), math.sin(a)])
                                    for a in np.linspace(0.0, 2.0 * math.pi, ELLIPSE_POINTS + 1))]
            ws = mk(2, Marker.SPHERE_LIST, (1.0, 0.6, 0.0, 1.0), 0.05)
            # worst-case centre of each car disc: P* + ell (c*, s*) on the lifted state, P* otherwise
            ws.points = [Point(x=float(i.x_star[0] + (ob.ell * i.x_star[2] if len(i.x_star) == 4 else 0.0)),
                               y=float(i.x_star[1] + (ob.ell * i.x_star[3] if len(i.x_star) == 4 else 0.0)), z=0.05)
                         for ob, i in zip(self.ctrl.obstacles, self.last.infos) if np.isfinite(i.x_star[0])]
            arr.markers += [ell, ws]
        self.marker_pub.publish(arr)


def _raise_keyboard_interrupt(*_):
    raise KeyboardInterrupt


def main(args=None):
    # rclpy 의 시그널 처리를 끈다: 켜 두면 Ctrl+C 에서 context 가 먼저 내려가 마지막 speed=0 이
    # 발행되지 않는다 (VESC 는 마지막 속도를 유지). 대신 KeyboardInterrupt 로 받아 직접 정리한다.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = TrcbfNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.shutdown_stop()
        except Exception as exc:  # noqa: BLE001
            print(f'trcbf_node: 종료 중 정지 명령 실패: {exc}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
