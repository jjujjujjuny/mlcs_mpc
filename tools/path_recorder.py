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

■ 세션 전체 자동 기록 (11-30 추가)
  X 를 안 눌렀거나 버튼이 안 먹어도 경로가 남도록, 켜는 순간부터 끝날 때까지 전부
  path_<시각>_all.csv 에 같은 형식으로 적는다 (20 점 미만이면 지운다). 여러 바퀴가 섞여 있으면
  `./drive.sh laptrack path_<시각>_all --lap 1` 처럼 바퀴를 고른다.
  눌린 버튼 번호도 로그에 남긴다 (X 가 안 먹을 때 원인 확인용).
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
        self.sess = self._open(time.strftime('path_%Y%m%d_%H%M%S_all.csv'))
        self.sess_n, self.sess_last = 0, None
        self._say(f'경로 기록 준비 — X (버튼 {self.b_start}) 기록 시작, Y (버튼 {self.b_stop}) 정지·저장. '
                  f'간격 {self.min_dist * 100:.0f} cm')

    def _say(self, s, warn=False):
        # ★ rclpy 는 같은 줄에서 info/warn 을 번갈아 부르면 ValueError ('severity cannot be changed') —
        #   11-30 17:08 기록 중 X 를 한 번 더 눌러 '이미 기록 중' 경고를 내다 노드가 죽고 2.5 분 주행이 날아갔다.
        #   그래서 ROS 로거는 info 한 가지만 쓰고, 경고는 글머리로 표시한다
        self.get_logger().info(('⚠ ' if warn else '') + s)
        print(s, flush=True)

    @staticmethod
    def _open(name):
        path = os.path.join(OUT_DIR, name)
        f = open(path, 'w', buffering=1)
        f.write('# x,y,speed\n')
        return [path, f]

    def _close_session(self):
        if self.sess is None:
            return
        path, f = self.sess
        f.close()
        self.sess = None
        if self.sess_n < 20:
            os.remove(path)
        else:
            print(f'세션 전체 기록: {os.path.splitext(os.path.basename(path))[0]}.csv — {self.sess_n} 점', flush=True)

    def _pressed(self, msg, i):
        now = len(msg.buttons) > i and bool(msg.buttons[i])
        was = self.prev_btn.get(i, False)
        self.prev_btn[i] = now
        return now and not was

    def _joy(self, msg):
        try:
            self._joy_impl(msg)
        except Exception as e:      # 어떤 오류도 기록을 멈추게 하지 않는다
            print(f'버튼 처리 오류 (기록은 계속): {e!r}', flush=True)

    def _joy_impl(self, msg):
        down = [i for i, b in enumerate(msg.buttons) if b and not self.prev_btn.get(('raw', i), False)]
        for i, b in enumerate(msg.buttons):
            self.prev_btn[('raw', i)] = bool(b)
        if down:
            self._say(f'버튼 {down} 눌림')
        if self._pressed(msg, self.b_start):
            if self.rec is None:
                path, f = self._open(time.strftime('path_%Y%m%d_%H%M%S.csv'))
                self.rec = [path, f, 0, 0.0, time.monotonic()]
                self.last = None
                self._say(f'● 기록 시작 → {os.path.basename(path)}')
            else:
                self._say('이미 기록 중 — 멈추려면 Y', warn=True)
        if self._pressed(msg, self.b_stop):
            self._finish()

    def _state(self, m):
        try:
            self._state_impl(m)
        except Exception as e:
            print(f'위치 처리 오류 (기록은 계속): {e!r}', flush=True)

    def _state_impl(self, m):
        p = m.pose.pose.position
        self.v = m.twist.twist.linear.x
        x, y = p.x, p.y
        if self.sess is not None:
            ls = self.sess_last
            d = 1e9 if ls is None else math.hypot(x - ls[0], y - ls[1])
            if d >= self.min_dist and (ls is None or d <= 1.0):
                self.sess[1].write(f'{x:.4f},{y:.4f},{self.v:.3f}\n')
                self.sess_n += 1
                self.sess_last = (x, y)
        if self.rec is None:
            return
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
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        if n.rec is not None:
            try:
                n._finish()
            except Exception:
                pass
        n._close_session()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
