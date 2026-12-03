#!/usr/bin/env python3
"""
data_logger — HyperPM 학습용 주행 데이터 수집.

  ros2 run mlcs_mpc data_logger --ros-args -p output_dir:=~/mlcs_data

■ 왜 지금부터 모으는가

  HyperMPC 논문(arXiv:2508.06181)은 **36분치 실주행 데이터**로 HyperPM 을
  학습시켰다. 전문가가 여러 트랙을 수동 주행하며 "차량 상태공간의 운용
  영역 전체를 덮도록" 모은 것이다.

  이건 나중에 몰아서 모으기 어렵다. 어차피 캘리브레이션·튜닝·경로 기록으로
  차를 계속 몰게 되는데, 그때 로깅을 안 해두면 같은 주행을 두 번 해야 한다.
  그래서 **1단계부터 켜 두고 쌓는다.**

■ 논문이 기록한 것 (6.4.3 Dataset)

  - 차량 내부 상태: 모터 RPM, 모터 q축 전류, 조향각
  - OptiTrack: 위치·자세
  - 속도: 위치·자세를 **미분**해서 차체 좌표계로 (논문은 Savitzky-Golay)
  - **전부 100Hz 로 동기 수집**

  이 노드는 같은 항목을 같은 주기로 남긴다.

■ ★ 시간 기준은 mocap 스탬프다

  여러 센서가 제각각 도착하는데, 로그의 시간축이 흔들리면 미분(속도·가속도)이
  통째로 오염된다. mocap 이 가장 빠르고(100Hz) 가장 정확하므로 그걸 기준으로
  삼고, 나머지는 "그 시점의 최신값"을 붙인다. 안 온 값은 빈칸으로 둔다 —
  0 으로 채우면 나중에 "정말 0" 과 구분이 안 된다.

  (같은 연구실 TurtleBot 장비의 multimodal_sample_api 가 쓰는 방식과 같다)

■ 속도를 두 벌 남기는 이유

  vx_kf / vy_kf   : mocap_bridge 의 칼만 필터 결과 (실시간 제어에 쓰는 값)
  x, y, yaw       : 원본 위치 (후처리로 다시 미분할 수 있게)

  논문은 Savitzky-Golay 로 오프라인 미분했다. 우리 KF 는 실시간용이라
  지연 특성이 다르므로, **원본을 남겨야 나중에 논문과 같은 방식으로
  다시 뽑을 수 있다.** 필터를 바꿀 때마다 재주행하지 않으려면 필수다.
"""

import csv
import math
import os
import signal
import time
from datetime import datetime

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32
from ackermann_msgs.msg import AckermannDriveStamped

# VESC 상태는 선택적 — 패키지가 없어도 로거는 돌아야 한다
try:
    from vesc_msgs.msg import VescStateStamped
    HAVE_VESC = True
except ImportError:
    HAVE_VESC = False


COLUMNS = [
    'time',            # 첫 mocap 프레임 기준 경과 (초)
    'dt',              # 직전 프레임과의 간격
    'stamp',           # mocap 원본 스탬프 (절대)
    # ── mocap (ground truth) ─────────────────────────────
    'x', 'y', 'yaw',
    'vx_kf', 'vy_kf', 'yaw_rate_kf',
    # ── 명령 ─────────────────────────────────────────────
    'cmd_speed', 'cmd_steer',     # /drive (실제로 차에 나간 것)
    # ── VESC 내부 상태 ───────────────────────────────────
    'motor_rpm',       # 전기적 RPM (speed 필드)
    'motor_iq',        # q축 전류 — 논문이 기록한 항목
    'motor_current',   # 모터 전류 (avg)
    'duty_cycle',
    'voltage',
    'servo_position',  # 조향 서보 지령 (0~1)
    # ── 제어기 ──────────────────────────────────────────────────────────
    'solve_ms',        # /mpc/solve_time 최신값. 최근 0.5초에 없으면 빈칸
    # ── 시각 (2026-11-10 추가, 맨 끝에만 붙인다 — prep·clean 은 열 이름으로 읽는다) ──
    'recv',            # 이 행을 쓴 시각 (ROS 시계, stamp 와 같은 시계). 명령·VESC 값은 이 순간의 최신값
    'cmd_recv',        # 지금 cmd_* 값이 도착한 시각. ★ 라이다 주행은 stamp 가 위치추정 지연만큼 이르다 —
                       #   명령을 stamp 에 붙이면 차가 명령에 늦게 반응하는 것처럼 보인다 (15~51 ms, 맵마다 다름)
    # ── 바퀴·자이로 오도메트리 (wheel_odom, 2026-11-11 추가. 안 떠 있으면 빈칸) ─────────────
    'odom_x', 'odom_y', 'odom_yaw',   # odom 프레임 적분 위치 (시작점 0)
    'odom_vx',                        # 슬립을 묶은 추정 속도 (바퀴 ×1.042)
    'odom_clamped',                   # 가감속 묶음이 걸린 순간 1 (바퀴가 잠기거나 헛돎)
    'kf_vx', 'kf_vy', 'kf_r',   # mocap_bridge KF 속도 (/mocap/kf_twist) — 속도 상태를 센서로 바꾼 뒤 비교용
]


class DataLogger(Node):

    def __init__(self):
        super().__init__('data_logger')

        self.declare_parameter('output_dir', '~/mlcs_data')
        self.declare_parameter('tag', '')          # 파일명에 붙일 메모
        self.declare_parameter('stamp', '')        # 파일명 시각 (비우면 지금). 12-03: drive.sh 가 워커 로그와 같은 값을 준다
        self.declare_parameter('state_topic', '/mpc/state')
        # ★ /drive 가 아니다. 실제 체인:
        #
        #     /teleop (조이스틱, prio 100) ─┐
        #                                   ├→ ackermann_mux → /ackermann_cmd
        #     /drive  (MPC, prio 10)    ────┘                        ↓
        #                                                    ackermann_to_vesc
        #
        #   /drive 는 **MPC 가 쓰는 입력 한 쪽**일 뿐이라, 수동 주행에서는
        #   영원히 빈다. 2026-11-02 에 3.7분을 모았는데 cmd_speed/cmd_steer
        #   가 0% 였다. 로거가 원한 것은 "실제로 차에 나간 것" 이므로
        #   mux 출력을 봐야 한다 (수동·자율 어느 쪽이든 여기로 모인다).
        #
        #   ※ bringup_launch 의 remappings=[('ackermann_cmd_out',
        #     'ackermann_drive')] 는 ackermann_mux.cpp 가 쓰지 않는 이름이라
        #     아무 효과가 없다. 실제 발행 토픽은 ackermann_cmd 다.
        self.declare_parameter('drive_topic', '/ackermann_cmd')
        # 정지 상태가 길게 이어지면 학습에 쓸모없는 행만 쌓인다.
        # 0 이면 전부 기록.
        self.declare_parameter('min_speed_to_log', 0.0)

        out_dir = os.path.expanduser(self.get_parameter('output_dir').value)
        os.makedirs(out_dir, exist_ok=True)
        tag = self.get_parameter('tag').value
        stamp = str(self.get_parameter('stamp').value or '') or datetime.now().strftime('%Y%m%d_%H%M%S')
        name = f'drive_{stamp}' + (f'_{tag}' if tag else '') + '.csv'
        self.path = os.path.join(out_dir, name)

        self.min_v = float(self.get_parameter('min_speed_to_log').value)

        # ── 최신값 보관 (mocap 틱에 붙인다) ──────────────────────────
        self.cmd = None          # (speed, steer)
        self.cmd_t = None        # 그 명령이 도착한 시각 (ROS 시계)
        self.wodom = None        # (x, y, yaw, vx, clamped, 받은 monotonic 시각)
        self.vesc = None         # dict
        self.servo = None
        self.solve_ms = None
        self.solve_t = 0.0

        self.t0 = None
        self.last_stamp = None
        self.rows = 0
        self.dropped = 0

        self.f = open(self.path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(COLUMNS)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)

        self.cmd_rows = 0
        self.cmd_seen = False
        self.warned_cmd = False
        self.rows_at_status = 0
        self.warned_stall = False
        self.drive_topic = self.get_parameter('drive_topic').value
        self.create_subscription(
            Odometry, self.get_parameter('state_topic').value,
            self._state_cb, sensor_qos)
        self.create_subscription(
            AckermannDriveStamped, self.get_parameter('drive_topic').value,
            self._drive_cb, 10)

        if HAVE_VESC:
            self.create_subscription(
                VescStateStamped, '/sensors/core', self._vesc_cb, 10)
        else:
            self.get_logger().warn(
                'vesc_msgs 를 못 찾았습니다 — 모터 RPM/전류 열이 빈칸이 됩니다.\n'
                '  (위치·명령은 정상 기록됩니다)')

        self.create_subscription(Float32, '/mpc/solve_time', self._solve_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._wodom_cb, 10)
        self.kf = None
        from geometry_msgs.msg import TwistStamped
        self.create_subscription(TwistStamped, '/mocap/kf_twist',
                                 lambda m: setattr(self, 'kf', (m.twist.linear.x, m.twist.linear.y,
                                                                m.twist.angular.z, time.monotonic())), 10)

        # 서보 지령은 Float64 — f1tenth_stack 이 /commands/servo/position 으로 낸다
        try:
            from std_msgs.msg import Float64
            self.create_subscription(
                Float64, '/commands/servo/position',
                lambda m: setattr(self, 'servo', m.data), 10)
        except ImportError:
            pass

        self.create_timer(5.0, self._status)
        self.get_logger().info(
            f'데이터 로깅 시작 → {self.path}\n'
            f'  시간 기준: mocap 스탬프  |  VESC: {"연결" if HAVE_VESC else "없음"}\n'
            '  Ctrl+C 로 종료하면 저장됩니다.')

    # ────────────────────────────────────────────────────────────────
    def _drive_cb(self, msg):
        self.cmd = (msg.drive.speed, msg.drive.steering_angle)
        self.cmd_t = self._now()
        self.cmd_seen = True

    def _vesc_cb(self, msg):
        s = msg.state
        self.vesc = {
            'motor_rpm': s.speed,
            'motor_iq': getattr(s, 'avg_iq', ''),
            'motor_current': s.current_motor,
            'duty_cycle': s.duty_cycle,
            'voltage': s.voltage_input,
        }

    def _now(self):
        t = self.get_clock().now().nanoseconds
        return t * 1e-9

    def _wodom_cb(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.wodom = (p.x, p.y, yaw, m.twist.twist.linear.x, int(m.twist.covariance[0] > 0.01), time.monotonic())

    def _solve_cb(self, msg: Float32):
        self.solve_ms = msg.data
        self.solve_t = time.monotonic()

    def _state_cb(self, msg: Odometry):
        """mocap 틱마다 한 행. 이게 로그의 시간축이다."""
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.t0 is None:
            self.t0 = st
            dt = 0.0
        else:
            dt = st - self.last_stamp
            # 스탬프가 뒤로 가거나 크게 벌어지면 그 행은 버린다 —
            # 미분할 때 그 지점이 통째로 튄다.
            if dt <= 0.0 or dt > 0.5:
                self.dropped += 1
                self.last_stamp = st
                return
        self.last_stamp = st

        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        vx = msg.twist.twist.linear.x

        if self.min_v > 0.0 and abs(vx) < self.min_v:
            return

        v = self.vesc or {}
        c = self.cmd or ('', '')

        if c[0] != '':
            self.cmd_rows += 1
        self.w.writerow([
            f'{st - self.t0:.4f}', f'{dt:.4f}', f'{st:.4f}',
            f'{p.position.x:.5f}', f'{p.position.y:.5f}', f'{yaw:.5f}',
            f'{vx:.4f}', f'{msg.twist.twist.linear.y:.4f}',
            f'{msg.twist.twist.angular.z:.4f}',
            c[0] if c[0] == '' else f'{c[0]:.4f}',
            c[1] if c[1] == '' else f'{c[1]:.4f}',
            v.get('motor_rpm', ''), v.get('motor_iq', ''),
            v.get('motor_current', ''), v.get('duty_cycle', ''),
            v.get('voltage', ''),
            '' if self.servo is None else f'{self.servo:.4f}',
            '' if self.solve_ms is None or time.monotonic() - self.solve_t > 0.5
            else f'{self.solve_ms:.2f}',
            f'{self._now():.4f}',
            '' if self.cmd_t is None else f'{self.cmd_t:.4f}',
        ] + (['', '', '', '', ''] if self.wodom is None or time.monotonic() - self.wodom[5] > 0.2 else
             [f'{self.wodom[0]:.4f}', f'{self.wodom[1]:.4f}', f'{self.wodom[2]:.5f}',
              f'{self.wodom[3]:.4f}', str(self.wodom[4])])
            + (['', '', ''] if self.kf is None or time.monotonic() - self.kf[3] > 0.2 else
               [f'{self.kf[0]:.4f}', f'{self.kf[1]:.4f}', f'{self.kf[2]:.4f}']))
        self.rows += 1

    def _status(self):
        # ★ 5초마다 비운다. 기본 버퍼(8KB)는 100Hz 에서 수백 행이라,
        #   강제 종료되면 그만큼 통째로 사라진다. 36분을 모으는 중에
        #   끝부분을 잃는 건 아프다.
        try:
            self.f.flush()
            os.fsync(self.f.fileno())
        except (ValueError, OSError):
            pass
        if self.rows == 0:
            self.get_logger().warn(
                '아직 한 행도 기록되지 않았습니다 — /mpc/state 가 오나요?',
                throttle_duration_sec=10.0)
            return
        # ★ 행이 안 늘면 바로 알린다. 시간축이 mocap 이라 mocap 이 끊기면 아무것도
        #   안 쌓이는데, 차는 멀쩡히 움직여서 끝날 때까지 모른다.
        #   6.5분을 통째로 날린 적이 있다 (2026-11-05).
        stalled = self.rows == self.rows_at_status
        self.rows_at_status = self.rows
        if stalled and not self.warned_stall:
            self.get_logger().error(
                f'✗ 기록이 멈췄습니다 ({self.rows}행에서) — /mpc/state 가 안 옵니다. '
                '지금 주행은 저장되지 않습니다. Motive 를 확인하세요.')
        elif self.warned_stall and not stalled:
            self.get_logger().warn('✓ 기록이 다시 시작됐습니다 (mocap 복구).')
        self.warned_stall = stalled
        # ★ 명령 열이 비어 있으면 **크게** 알린다. 시스템 동정은 입력이
        #   있어야 성립하는데, 위치만 쌓이면 쓸 수 없는 데이터가 된다.
        #   토픽 이름이 틀려서 3.7분을 통째로 버린 적이 있다 (2026-11-02).
        if self.rows > 300 and self.cmd_rows == 0 and not self.warned_cmd:
            self.warned_cmd = True
            self.get_logger().error(
                f'✗ 명령(cmd_speed/cmd_steer)이 한 번도 안 들어왔습니다 — '
                f'{self.drive_topic} 를 보고 있는데 아무도 안 냅니다. '
                '지금 멈추고  ros2 topic list | grep ackermann  로 확인하세요. '
                '위치만 있는 데이터는 시스템 동정에 쓸 수 없습니다.')
        secs = self.rows / 100.0
        cmd_pct = 100.0 * self.cmd_rows / max(self.rows, 1)
        self.get_logger().info(
            f'  {self.rows}행 (~{secs:.0f}초, {secs/60:.1f}분)  '
            f'명령 {cmd_pct:.0f}%'
            + (f'  버린 프레임 {self.dropped}' if self.dropped else ''))

    def close(self):
        self.f.close()
        mins = self.rows / 100.0 / 60.0
        print(f'\n저장 완료: {self.path}')
        print(f'  {self.rows}행  ≈ {mins:.1f}분')
        if self.dropped:
            print(f'  ⚠ 스탬프 이상으로 버린 프레임: {self.dropped}')
        print()
        print(f'  HyperPM 학습 목표는 36분입니다 (논문 기준).')
        if mins < 36:
            print(f'  → {36 - mins:.0f}분 더 필요합니다.')
        print('  누적 확인:  python3 -c "import glob,csv;'
              'print(sum(sum(1 for _ in open(f))-1 for f in '
              'glob.glob(\'<폴더>/drive_*.csv\'))/6000, \'분\')"')


def main(args=None):
    # ★ SIGTERM 에서도 파일을 닫아야 한다. close() 가 finally 에 있는데
    #   SIGTERM 은 파이썬을 그냥 끝내서 finally 가 돌지 않는다. drive.sh 가
    #   종료할 때 자식을 TERM 으로 정리하므로, 이게 없으면 버퍼에 남은
    #   마지막 수 초가 날아간다 (waypoint_logger 와 같은 문제였다).
    def _on_term(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _on_term)

    rclpy.init(args=args)
    node = DataLogger()
    try:
        rclpy.spin(node)
        # ★ Ctrl+C 는 ExternalShutdownException 으로도 올라온다.
        #   rclpy 의 기본 시그널 핸들러가 컨텍스트를 먼저 내리면
        #   spin() 이 KeyboardInterrupt 가 아니라 이걸 던진다. 안 잡으면
        #   역추적이 찍히고 ros2 run 이 종료코드 1 을 낸다 — 정상 종료인데
        #   실패처럼 보이고, drive.sh 의 종료 경로도 지저분해진다.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
