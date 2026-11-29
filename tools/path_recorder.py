#!/usr/bin/env python3
"""
path_recorder.py — 수동 주행 중 조이스틱 버튼으로 경로 기록 시작·정지 (11-29, 연구실 Motive 영역에서 레이싱 경로 그리기)

  ./drive.sh pathrec            (노트북 제어판 '경로 기록 주행' 과 같음)

■ 조이스틱
  X (버튼 2)   기록 시작 — 새 파일. 이미 기록 중이면 무시
  Y (버튼 3)   기록 정지 — 저장하고 파일 이름을 알려 준다
  (주행은 평소 수동과 같다: RT 전진, L스틱 조향, RB+RT 후진, START 비상 정지)

■ 기록
  /mpc/state (mocap, 11-26 부터 앞바퀴 축 중간점) 를 min_dist (기본 5 cm) 마다 한 점.
  src/mlcs_mpc/waypoints/path_<시각>.csv  (# x,y,speed — waypoint_logger·track_from_lap 과 같은 형식)
  한 바퀴 이상 돈 뒤 정지 → `./drive.sh laptrack path_<시각>` 으로 트랙 (한 바퀴 잘라 평활화·벽·HyperMPC 형식).
  /path_rec/status (String) 로 상태를 낸다 — 제어판·RViz 에서 볼 수 있게.
"""
import math
import os
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import String

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_DIR = os.path.join(ROOT, 'src/mlcs_mpc/waypoints')


class PathRecorder(Node):
    def __init__(self):
        super().__init__('path_recorder')
        self.declare_parameter('btn_start', 2)      # X
        self.declare_parameter('btn_stop', 3)       # Y
        self.declare_parameter('min_dist', 0.05)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.b_start, self.b_stop = int(gp('btn_start')), int(gp('btn_stop'))
        self.min_dist = float(gp('min_dist'))
        self.prev_btn = {}
        self.rec = None             # (경로, 파일, 점 수, 이동 거리, 시작 시각)
        self.last = None
        self.v = 0.0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Joy, '/joy', self._joy, 10)
        self.create_subscription(Odometry, '/mpc/state', self._state, qos)
        self.pub = self.create_publisher(String, '/path_rec/status', 1)
        self.create_timer(1.0, self._status)
        self.saved = []
        self._say(f'경로 기록 준비 — X (버튼 {self.b_start}) 기록 시작, Y (버튼 {self.b_stop}) 정지·저장. '
                  f'간격 {self.min_dist * 100:.0f} cm')

    def _say(self, s, warn=False):
        (self.get_logger().warn if warn else self.get_logger().info)(s)
        print(s, flush=True)

    def _pressed(self, msg, i):
        now = len(msg.buttons) > i and bool(msg.buttons[i])
        was = self.prev_btn.get(i, False)
        self.prev_btn[i] = now
        return now and not was

    def _joy(self, msg):
        if self._pressed(msg, self.b_start):
            if self.rec is None:
                path = os.path.join(OUT_DIR, time.strftime('path_%Y%m%d_%H%M%S.csv'))
                f = open(path, 'w', buffering=1)
                f.write('# x,y,speed\n')
                self.rec = [path, f, 0, 0.0, time.monotonic()]
                self.last = None
                self._say(f'● 기록 시작 → {os.path.basename(path)}')
            else:
                self._say('이미 기록 중 — 멈추려면 Y', warn=True)
        if self._pressed(msg, self.b_stop):
            self._finish()

    def _state(self, m):
        p = m.pose.pose.position
        self.v = m.twist.twist.linear.x
        if self.rec is None:
            return
        x, y = p.x, p.y
        if self.last is not None:
            d = math.hypot(x - self.last[0], y - self.last[1])
            if d < self.min_dist:
                return
            if d > 1.0:        # mocap 튐 (1 m 넘게 한 번에) — 버린다
                return
            self.rec[3] += d
        self.rec[1].write(f'{x:.4f},{y:.4f},{self.v:.3f}\n')
        self.rec[2] += 1
        self.last = (x, y)

    def _finish(self):
        if self.rec is None:
            self._say('기록 중이 아닙니다 — 시작은 X', warn=True)
            return
        path, f, n, dist, t0 = self.rec
        f.close()
        self.rec = None
        name = os.path.splitext(os.path.basename(path))[0]
        if n < 20:
            os.remove(path)
            self._say(f'■ 기록 정지 — 점이 {n} 개뿐이라 버림 (mocap /mpc/state 가 오나요?)', warn=True)
            return
        self.saved.append(name)
        self._say(f'■ 기록 정지·저장: {name}.csv — {n} 점, {dist:.1f} m, {time.monotonic() - t0:.0f} s\n'
                  f'  트랙으로: ./drive.sh laptrack {name}   (한 바퀴 이상 돌았어야 한다)')

    def _status(self):
        if self.rec is not None:
            s = f'기록 중 {os.path.basename(self.rec[0])}: {self.rec[2]} 점, {self.rec[3]:.1f} m'
        else:
            s = '대기 (X 기록 시작)' + (f' — 저장됨: {", ".join(self.saved[-3:])}' if self.saved else '')
        self.pub.publish(String(data=s))


def main():
    rclpy.init()
    n = PathRecorder()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if n.rec is not None:
            n._finish()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
