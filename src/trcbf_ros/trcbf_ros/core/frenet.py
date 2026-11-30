"""Frenet coordinates (s, d) on a closed piecewise-linear path.

s is the arc length from the first waypoint along the driving direction, d the signed lateral
offset, positive to the left of the driving direction:

    (x, y) = path(s) + d n(s),    n = left normal of the segment that contains s.

Used to place the virtual obstacles relative to the track, so that a scenario keeps the obstacle's
place along the lap (s) and its side (sign of d) and only moves it towards or away from the path.
"""

import math

import numpy as np


class ClosedPath:
    def __init__(self, xy):
        self.xy = np.asarray(xy, dtype=float)
        if self.xy.ndim != 2 or self.xy.shape[0] < 3:
            raise ValueError('path needs >= 3 points')
        seg = np.diff(np.vstack([self.xy, self.xy[:1]]), axis=0)
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        if np.any(self.seg_len <= 0.0):
            raise ValueError('path has repeated consecutive points')
        self.tangent = seg / self.seg_len[:, None]
        self.s0 = np.concatenate([[0.0], np.cumsum(self.seg_len)[:-1]])
        self.length = float(self.seg_len.sum())

    def frame(self, s):
        """Point, unit tangent and left normal at arc length s (taken modulo the lap)."""
        s = float(s) % self.length
        i = int(np.searchsorted(self.s0, s, side='right')) - 1
        t = self.tangent[i]
        p = self.xy[i] + (s - self.s0[i]) * t
        return p, t, np.array([-t[1], t[0]])

    def to_xy(self, s, d):
        p, _, n = self.frame(s)
        return p + float(d) * n

    def project(self, xy):
        """(s, d) of the nearest point of the path (d signed, + to the left)."""
        q = np.asarray(xy, dtype=float)
        best = (math.inf, 0.0, 0.0)
        for i in range(len(self.xy)):
            a, t = self.xy[i], self.tangent[i]
            u = min(max(float((q - a) @ t), 0.0), self.seg_len[i])
            foot = a + u * t
            dist = float(np.hypot(*(q - foot)))
            if dist < best[0]:
                n = np.array([-t[1], t[0]])
                best = (dist, self.s0[i] + u, float((q - foot) @ n))
        return best[1], best[2]
