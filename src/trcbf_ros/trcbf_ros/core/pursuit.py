"""Nominal controller: pure pursuit on a closed path (slides p.24).

Computed from the estimate only (same u_des for every filter):

    rhat = phat - d (cos thetahat, sin thetahat)          rear axle
    goal = first path point at distance >= L_d from rhat, going forward from the nearest point
    alpha = atan2(goal - rhat) - thetahat
    delta_des = atan(2 L sin(alpha) / L_d),   u_des = (v_ref, v_ref tan(delta_des) / L)

The path file uses the mlcs_mpc waypoint format: '#' comment lines, then 'x,y' rows in the
mocap frame (e.g. mlcs_mpc/waypoints/1108_5_track_mocap.csv).
"""

import math

import numpy as np

from trcbf_ros.core.model import point_to_rear, wrap


def load_path(path_file):
    xy = np.loadtxt(path_file, delimiter=',', comments='#', ndmin=2)
    if xy.shape[0] < 3 or xy.shape[1] < 2:
        raise ValueError(f'path needs >= 3 rows of x,y: {path_file}')
    return xy[:, :2]


class PurePursuit:

    def __init__(self, path_xy, L, d, lookahead, v_ref, delta_max):
        self.xy = np.asarray(path_xy, dtype=float)
        self.L, self.d = float(L), float(d)
        self.Ld, self.v_ref = float(lookahead), float(v_ref)
        self.delta_max = float(delta_max)

    def goal_point(self, rear):
        n = len(self.xy)
        dist = np.hypot(self.xy[:, 0] - rear[0], self.xy[:, 1] - rear[1])
        i = int(np.argmin(dist))
        for k in range(n):
            j = (i + k) % n
            if dist[j] >= self.Ld:
                return self.xy[j], i
        return self.xy[(i + 1) % n], i

    def command(self, xhat):
        """Return (u_des, goal, nearest index)."""
        rear = point_to_rear(xhat, self.d)
        goal, i = self.goal_point(rear)
        alpha = wrap(math.atan2(goal[1] - rear[1], goal[0] - rear[0]) - xhat[2])
        delta = math.atan(2.0 * self.L * math.sin(alpha) / self.Ld)
        delta = max(-self.delta_max, min(self.delta_max, delta))
        u_des = np.array([self.v_ref, self.v_ref * math.tan(delta) / self.L])
        return u_des, goal, i
