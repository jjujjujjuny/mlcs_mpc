#!/usr/bin/env python3
"""test_node_fake.py — trcbf_node 를 가짜 rclpy 위에서 돌려 정지/재출발/로그 흐름을 본다 (ROS 불필요).

  python3 src/trcbf_ros/test/test_node_fake.py

rclpy 와 메시지 타입을 최소 대역으로 바꿔 끼우고, 노드의 타이머 콜백을 직접 부른다. 차는 뒤축
자전거 모델로 /drive 를 따라 움직이고, 그 pose 가 /mpc/state 로 들어간다 (state_ref='front' 면
mocap_bridge 처럼 앞축 중심 pose 와 vy = L·r). 실제 ROS 실행(QoS, launch, 메시지 직렬화)은 이
시험이 보지 않는다 — 젯슨에서 처음 띄울 때 확인할 것.
"""
import csv
import json
import math
import os
import sys
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
MLCS = os.path.join(PKG, '..', 'mlcs_mpc')
TRACK = os.path.join(MLCS, 'waypoints', '1108_5_track_mocap.csv')
sys.path.insert(0, PKG)
sys.path.insert(0, MLCS)


# ── 가짜 rclpy / 메시지 ───────────────────────────────────────────────
class Obj(types.SimpleNamespace):
    def __getattr__(self, name):          # 중첩 필드를 쓰는 순간 만든다 (m.header.stamp 등)
        if name.startswith('__'):
            raise AttributeError(name)
        v = Obj()
        setattr(self, name, v)
        return v


def msg_type(name, **const):
    def init(self, **kw):
        Obj.__init__(self, **kw)
    return type(name, (Obj,), {'__init__': init, **const})


class Clock:
    t = 0.0

    def now(self):
        return Obj(nanoseconds=int(round(Clock.t * 1e9)), to_msg=lambda: Obj(sec=int(Clock.t)))


class Logger:
    def __init__(self):
        self.lines = []

    def _log(self, lvl, s, **_):
        self.lines.append((lvl, s))

    def info(self, s, **k):
        self._log('I', s)

    def warn(self, s, **k):
        self._log('W', s)

    def error(self, s, **k):
        self._log('E', s)


class FakeNode:
    overrides = {}
    drive_publishers = ['trcbf_node']                  # /drive 발행 노드 이름 (자기 자신 포함)

    def __init__(self, name):
        self.name = name
        self._params, self.subs, self.pubs, self.timers = {}, {}, {}, []
        self.logger = Logger()

    def get_name(self):
        return self.name

    def declare_parameter(self, name, default):
        self._params[name] = FakeNode.overrides.get(name, default)

    def get_parameter(self, name):
        return Obj(value=self._params[name])

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def create_publisher(self, typ, topic, qos):
        pub = Obj(msgs=[])
        pub.publish = pub.msgs.append
        self.pubs[topic] = pub
        return pub

    def create_timer(self, period, cb):
        self.timers.append((period, cb))

    def get_publishers_info_by_topic(self, topic):
        return [Obj(node_name=n) for n in FakeNode.drive_publishers] if topic == '/drive' else []

    def get_logger(self):
        return self.logger

    def get_clock(self):
        return Clock()

    def destroy_node(self):
        pass


def install_fakes():
    mods = {
        'rclpy': Obj(init=lambda **k: None, ok=lambda: False, shutdown=lambda: None, spin=lambda n: None),
        'rclpy.node': Obj(Node=FakeNode),
        'rclpy.qos': Obj(QoSProfile=lambda **k: None, DurabilityPolicy=Obj(TRANSIENT_LOCAL=1)),
        'rclpy.executors': Obj(ExternalShutdownException=RuntimeError),
        'rclpy.signals': Obj(SignalHandlerOptions=Obj(NO=0)),
        'std_msgs.msg': Obj(Bool=msg_type('Bool'), String=msg_type('String'),
                            ColorRGBA=msg_type('ColorRGBA')),
        'nav_msgs.msg': Obj(Odometry=msg_type('Odometry')),
        'geometry_msgs.msg': Obj(Point=msg_type('Point')),
        'ackermann_msgs.msg': Obj(AckermannDriveStamped=msg_type('AckermannDriveStamped')),
        'visualization_msgs.msg': Obj(Marker=msg_type('Marker', CYLINDER=3, LINE_STRIP=4,
                                                      SPHERE_LIST=7, ADD=0),
                                      MarkerArray=msg_type('MarkerArray')),
    }
    for name, mod in mods.items():
        sys.modules[name] = mod
    sys.modules['visualization_msgs.msg'].MarkerArray = type(
        'MarkerArray', (Obj,), {'__init__': lambda self: Obj.__init__(self, markers=[])})


install_fakes()
import numpy as np  # noqa: E402
from trcbf_ros import trcbf_node  # noqa: E402
from trcbf_ros.core.sim import start_pose  # noqa: E402
from trcbf_ros.core.pursuit import load_path  # noqa: E402


def command_to_steer(cmd, map_cmd, map_act):
    """Servo command -> actual steering: inverse of mlcs_mpc.hmpc_core.steer_to_command (main has
    no inverse). The node clamps |cmd| <= max_steer = map_cmd[-1], so the map covers it."""
    return math.copysign(float(np.interp(abs(cmd), map_cmd, map_act)), cmd)


# ── 시험 장치 ────────────────────────────────────────────────────────
class Rig:
    """Node + rear-axle bicycle driven by /drive, /mpc/state fed back each tick.

    /mpc/state carries the pose and body twist at the point state_ref (node parameter, default rear),
    as mocap_bridge publishes them: front = front-axle centre, lateral velocity L r."""

    L, DT = 0.33, 0.02

    def __init__(self, **params):
        params.setdefault('state_ref', 'rear')         # 노드에는 기본값이 없다 (launch 가 넘긴다)
        # 무엇을 발행할지 (_feed 가 있으면 노드 설정과 따로 — 기준점을 잘못 아는 경우를 만든다)
        self.ref = params.pop('_feed', None) or params['state_ref']
        self.r = 0.0                                    # yaw rate of the last step
        self.v_report = 1.0                             # /mpc/state 속도 = 실제 × 이것 (게이트 속도 부족 시험)
        self.logdir = tempfile.mkdtemp(prefix='trcbf_fake_')
        FakeNode.overrides = {'waypoint_file': os.path.abspath(TRACK), 'log_dir': self.logdir,
                              'control_rate': 50.0, **params}
        Clock.t = 0.0
        FakeNode.drive_publishers = ['trcbf_node']
        self.node = trcbf_node.TrcbfNode()
        self.rear = start_pose(load_path(TRACK))
        self.drive = self.node.pubs['/drive'].msgs

    def topic(self, name, value):
        self.node.subs[name](Obj(data=value))

    def state(self, x=None):
        x, y, yaw = self.rear if x is None else x
        q = Obj(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        v = (self.drive[-1].drive.speed if self.drive else 0.0) * self.v_report
        vy = 0.0
        if self.ref == 'front':
            x, y, vy = x + self.L * math.cos(yaw), y + self.L * math.sin(yaw), self.L * self.r
        tw = Obj(linear=Obj(x=v, y=vy), angular=Obj(z=self.r))
        self.node.subs['/mpc/state'](Obj(pose=Obj(pose=Obj(position=Obj(x=x, y=y), orientation=q)),
                                         twist=Obj(twist=tw)))

    def run(self, seconds, feed_state=True):
        for _ in range(int(round(seconds / self.DT))):
            Clock.t += self.DT
            if feed_state:
                self.state()
            self.node._tick()
            m = self.drive[-1].drive
            delta = command_to_steer(m.steering_angle, self.node.cfg.steer_map_cmd,
                                     self.node.cfg.steer_map_act)
            v = m.speed
            x, y, yaw = self.rear
            self.r = v * math.tan(delta) / self.L
            self.rear = (x + self.DT * v * math.cos(yaw), y + self.DT * v * math.sin(yaw),
                         yaw + self.DT * self.r)
        return [(m.drive.speed, m.drive.steering_angle) for m in self.drive[-int(round(seconds / self.DT)):]]

    def logs(self):
        return sorted(f for f in os.listdir(self.logdir) if f.endswith('.csv'))


# ── 시험 ────────────────────────────────────────────────────────────
def test_gating_and_runs():
    r = Rig(max_time=0.0, seed=7)
    out = r.run(0.2, feed_state=False)
    assert all(v == 0.0 for v, _ in out) and r.node.stop_key == 'no_state'
    r.topic('/mocap/valid', True)
    out = r.run(0.2)
    assert all(v == 0.0 for v, _ in out) and r.node.stop_key == 'disabled'

    r.topic('/mpc/enabled', True)                       # run 0
    out = r.run(3.0)
    assert r.node.running and max(v for v, _ in out) > 0.5
    assert len(r.logs()) == 1

    r.topic('/mocap/valid', False)                      # mocap 무효 → run 종료
    out = r.run(0.2)
    assert not r.node.running and all(v == 0.0 for v, _ in out)
    r.topic('/mocap/valid', True)                       # 복구돼도 혼자 출발하지 않는다
    out = r.run(0.5)
    assert not r.node.running and all(v == 0.0 for v, _ in out)

    r.topic('/mpc/go', True)                            # run 1 (enabled 은 true 유지)
    r.run(1.0)
    assert r.node.running and len(r.logs()) == 2
    r.topic('/mpc/manual', True)                        # 조이스틱이 가져감
    out = r.run(0.2)
    assert not r.node.running and all(v == 0.0 for v, _ in out)
    r.topic('/mpc/manual', False)                       # LB 로 반환 → run 2
    r.run(0.5)
    assert r.node.running and len(r.logs()) == 3

    seeds = [json.load(open(os.path.join(r.logdir, f[:-4] + '.json')))['seed'] for f in r.logs()]
    assert seeds == [7, 8, 9], seeds
    with open(os.path.join(r.logdir, r.logs()[0])) as f:
        header = f.readline().strip().split(',')
        n_rows = sum(1 for _ in f)
    for col in ('t', 'gt_x', 'xh_x', 'P_xx', 'nees', 'B0', 'h0', 'u_v', 'speed_cmd', 'steer_cmd'):
        assert col in header, col
    assert 140 <= n_rows <= 151, n_rows                 # 3 s at 50 Hz


def test_stale_state_stops():
    r = Rig()
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    r.run(1.0)
    assert r.node.running
    out = r.run(0.4, feed_state=False)                   # /mpc/state 끊김 > 0.2 s
    assert not r.node.running and out[-1][0] == 0.0
    assert any('상태 오래됨' in s for _, s in r.node.logger.lines)


def test_max_time_and_bench():
    r = Rig(max_time=1.0)
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    r.run(1.5)
    assert not r.node.running and len(r.logs()) == 1
    r.topic('/mpc/enabled', True)                       # 같은 true 를 다시 받아도 재출발하지 않는다
    r.run(0.5)
    assert not r.node.running and len(r.logs()) == 1
    meta = json.load(open(os.path.join(r.logdir, r.logs()[0][:-4] + '.json')))
    assert 'max_time' in meta['stop_reason'] and meta['rows'] > 0
    r = Rig(bench=True)
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    out = r.run(2.0)
    assert all(v == 0.0 for v, _ in out)
    assert max(abs(s) for _, s in out) > 0.0            # 조향은 움직인다


def test_reverse_clamp():
    """The last guard lets negative speeds through only with reverse, down to -min(v_rev_max, v_ref)."""
    r = Rig(reverse=True, v_rev_max=0.5, v_ref=0.4)
    assert r.node._clamp(-0.3, 0.1) == (-0.3, 0.1)
    assert r.node._clamp(-0.9, 0.1) == (-0.4, 0.1)
    r = Rig(reverse=False)
    assert r.node._clamp(-0.3, 0.1) == (0.0, 0.1)


def test_reverse_run_on_blocked_path():
    """Car settings with the obstacles on the path: the node publishes reverse speeds, never below
    -v_rev, and the run is logged with the chosen cone."""
    r = Rig(method='trcbf', w_omega=0.1, reverse=True, v_rev_max=0.5, v_ref=0.5, gamma=0.99,
            obs_lateral=0.0, max_infeasible_ticks=0)
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    out = r.run(20.0)
    speeds = [v for v, _ in out]
    assert min(speeds) < -0.05 and min(speeds) >= -0.5 - 1e-12, min(speeds)
    with open(os.path.join(r.logdir, r.logs()[0])) as f:
        assert 'cone' in f.readline().strip().split(',')


def test_bad_setting_waits_instead_of_crashing():
    """An invalid value (here gamma = 1) puts the node in the stopped wait, it does not raise."""
    r = Rig(gamma=1.0)
    assert r.node.ctrl is None and '설정 오류' in r.node.init_error
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    out = r.run(0.5)
    assert all(v == 0.0 for v, _ in out) and r.node.stop_key == 'init'


def test_front_reference_matches_rear():
    """The same car reported at the front axle (state_ref front, as mocap_bridge since 11-26) gives
    the same /drive as reported at the rear axle; front data read as rear does not."""
    def drive(**kw):
        r = Rig(seed=3, max_time=0.0, max_infeasible_ticks=0, **kw)
        r.topic('/mocap/valid', True)
        r.topic('/mpc/enabled', True)
        out = r.run(8.0)
        assert r.node.running
        return np.array(out), r

    rear, _ = drive()
    front, rf = drive(state_ref='front')
    assert rf.node.state_ref == 'front' and max(v for v, _ in front) > 0.3
    assert np.abs(front - rear).max() < 1e-9, np.abs(front - rear).max()
    wrong, _ = drive(state_ref='rear', _feed='front')
    assert np.abs(wrong - rear).max() > 1e-3            # 기준점을 잘못 알면 명령이 달라진다
    with open(os.path.join(rf.logdir, rf.logs()[0][:-4] + '.json')) as f:
        assert json.load(f)['state_ref'] == 'front'


def test_bad_state_ref_waits():
    """An unknown or missing state_ref (node started without the launch) waits stopped."""
    for ref in ('middle', ''):
        r = Rig(state_ref=ref)
        assert r.node.ctrl is None and 'state_ref' in r.node.init_error
        r.ref = 'rear'
        r.topic('/mocap/valid', True)
        r.topic('/mpc/enabled', True)
        out = r.run(0.5)
        assert all(v == 0.0 for v, _ in out) and r.node.stop_key == 'init' and r.node.gt is None


def test_start_request_during_dropout_is_dropped():
    r = Rig()
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    r.run(0.5)
    r.topic('/mocap/valid', False)
    r.run(0.2)
    r.topic('/mpc/go', True)                            # 끊긴 동안 B 를 누름
    r.run(0.2)
    r.topic('/mocap/valid', True)
    out = r.run(1.0)
    assert not r.node.running and all(v == 0.0 for v, _ in out)


def test_exception_latches_until_reenable():
    r = Rig()
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    r.run(0.5)
    real_step = r.node.ctrl.step
    r.node.ctrl.step = lambda *a, **k: (_ for _ in ()).throw(RuntimeError('boom'))
    out = r.run(0.3)
    assert r.node.fault and not r.node.running and all(v == 0.0 for v, _ in out)
    r.node.ctrl.step = real_step
    r.topic('/mpc/go', True)                            # go 로는 안 풀린다
    out = r.run(0.3)
    assert r.node.fault and all(v == 0.0 for v, _ in out)
    r.topic('/mpc/enabled', False)
    r.topic('/mpc/enabled', True)                       # false→true 로만 풀린다
    r.run(0.5)
    assert r.node.fault is None and r.node.running


def test_bad_state_and_other_publisher_block():
    r = Rig()
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    r.run(0.3)
    r.state((float('nan'), 0.0, 0.0))
    r.node._tick()
    assert not r.node.running and r.node.stop_key == 'bad_state'
    r = Rig()
    FakeNode.drive_publishers = ['trcbf_node', 'hmpc_node']    # 다른 컨트롤러가 /drive 에 발행 중
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    out = r.run(0.5)
    assert not r.node.running and r.node.stop_key == 'other_drive' and all(v == 0.0 for v, _ in out)
    r = Rig()
    FakeNode.drive_publishers = ['trcbf_node', 'safety_node']  # safety:=true — 막지 않는다
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    out = r.run(1.0)
    assert r.node.running and max(v for v, _ in out) > 0.0
    r.topic('/mpc/enabled', False)                      # safety_node 가 걸리면 enabled=false 로 세운다
    out = r.run(0.2)
    assert not r.node.running and all(v == 0.0 for v, _ in out)


def test_shutdown_sends_zeros():
    r = Rig()
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    r.run(1.0)
    n = len(r.drive)
    r.node.shutdown_stop()
    assert not r.node.running and len(r.drive) - n >= 10
    assert all(m.drive.speed == 0.0 for m in r.drive[n:])


def test_markers_and_status():
    r = Rig()
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    r.run(0.5)
    r.node._markers()
    r.node._status()
    arr = r.node.pubs['/trcbf/markers'].msgs[-1]
    assert len(arr.markers) == 2 * len(r.node.cfg.obs_s) + 2
    s = json.loads(r.node.pubs['/trcbf/status'].msgs[-1].data)
    assert s['running'] and 'B_min' in s


def _lines(r, text):
    return [s for _, s in r.node.logger.lines if text in s]


def test_gate_approach_then_run():
    """gate_start: the start request drives with the nominal command only (no csv), the run starts
    at the forward gate crossing with t = 0 there and the gate fields in the json."""
    G = 30                                              # 1108_5 웨이포인트 0.05 m 간격 → 출발점에서 약 1.3 m 앞
    r = Rig(gate_start=True, gate_idx=G, seed=5, max_infeasible_ticks=0)
    r.topic('/mocap/valid', True)
    r.run(0.2)
    r.topic('/mpc/enabled', True)
    out = r.run(0.6)
    assert r.node.approach is not None and not r.node.running and r.logs() == []
    assert max(v for v, _ in out) > 0.5                  # nominal 명령으로 달린다
    assert _lines(r, '접근: 게이트까지')
    r.node._markers()                                   # 게이트 선분 마커 하나 더
    assert len(r.node.pubs['/trcbf/markers'].msgs[-1].markers) == 2 * len(r.node.cfg.obs_s) + 1
    r.run(2.5)
    assert r.node.running and r.node.approach is None and len(r.logs()) == 1
    meta = json.load(open(os.path.join(r.logdir, r.logs()[0][:-4] + '.json')))
    g = meta['gate']
    assert g['gate_idx'] == G and abs(g['gate_lateral']) < 0.1 and g['gate_speed'] >= 0.9 * r.node.cfg.v_ref
    assert 0.5 < g['approach_s'] < 3.1 and g['gate_slow_passes'] == 0 and meta['seed'] == 5
    with open(os.path.join(r.logdir, r.logs()[0])) as f:
        row = next(csv.DictReader(f))
    assert float(row['t']) == 0.0
    along, _ = r.node.gate.coords((float(row['gt_x']), float(row['gt_y'])))
    assert 0.0 <= along < 0.05                          # 첫 행 = 게이트 바로 뒤
    r.topic('/mpc/enabled', False)                      # run 이 시작된 뒤는 보통과 같다
    r.run(0.2)
    assert not r.node.running
    meta = json.load(open(os.path.join(r.logdir, r.logs()[0][:-4] + '.json')))
    assert meta['stop_reason'] == '출발 대기 (/mpc/enabled=false)'


def test_gate_slow_pass_then_timeout():
    """Too slow at the gate: no run, '한 바퀴 더'; after gate_timeout the car stops with a json only."""
    r = Rig(gate_start=True, gate_idx=30, gate_timeout=4.0)
    r.v_report = 0.5                                    # mocap 속도가 v_ref 의 절반으로 보인다
    r.topic('/mocap/valid', True)
    r.topic('/mpc/enabled', True)
    r.run(3.0)
    assert r.node.approach is not None and not r.node.running
    assert len(_lines(r, '게이트 통과 속도 부족')) == 1 and '한 바퀴 더' in _lines(r, '게이트 통과 속도 부족')[0]
    out = r.run(1.5)
    assert r.node.approach is None and not r.node.running and out[-1][0] == 0.0
    assert r.logs() == []                               # csv 없음
    assert _lines(r, '■ 접근 종료: 게이트 시간 초과')
    js = [f for f in os.listdir(r.logdir) if f.endswith('_gate_timeout.json')]
    assert len(js) == 1
    meta = json.load(open(os.path.join(r.logdir, js[0])))
    assert meta['stop_reason'].startswith('게이트 시간 초과') and meta['gate_slow_passes'] == 1
    out = r.run(0.5)                                    # 혼자 다시 출발하지 않는다
    assert all(v == 0.0 for v, _ in out)


def test_gate_halt_and_mocap_loss_during_approach():
    for stop in (('/mpc/enabled', False), ('/mocap/valid', False), ('/mpc/manual', True)):
        r = Rig(gate_start=True, gate_idx=100)
        r.topic('/mocap/valid', True)
        r.topic('/mpc/enabled', True)
        r.run(0.5)
        assert r.node.approach is not None
        r.topic(*stop)
        out = r.run(0.3)
        assert r.node.approach is None and all(v == 0.0 for v, _ in out) and r.logs() == [], stop
        assert _lines(r, '■ 접근 중단')


def test_gate_bad_index_waits():
    r = Rig(gate_start=True, gate_idx=100000)
    assert r.node.ctrl is None and '게이트' in r.node.init_error


if __name__ == '__main__':
    failed = 0
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith('test_') and callable(f)]
    for name, fn in tests:
        try:
            fn()
            print(f'✓ {name}')
        except Exception as exc:  # noqa: BLE001
            failed += 1
            import traceback
            traceback.print_exc()
            print(f'✗ {name}: {type(exc).__name__}: {exc}')
    print(f'{len(tests) - failed}/{len(tests)} 통과')
    sys.exit(1 if failed else 0)
