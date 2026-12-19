"""Start gate on the waypoint path (2026-12-19): the run starts when the car crosses it.

The gate is the segment through waypoint idx perpendicular to the path tangent there (central
difference of the neighbouring waypoints, so the file order is the driving direction, as in
pursuit.py), half-width half_width on each side. For a point q:

    a(q) = (q - p_idx) . t      signed distance along the tangent (+ = past the gate)
    l(q) = (q - p_idx) . n      lateral offset, n = left normal (+ = left, as frenet.py)

A crossing between two consecutive samples q0, q1 is a sign change a(q0) < 0 <= a(q1) (forward
only), with |l| <= half_width at the interpolated crossing point. Backward crossings, crossings
outside the segment (e.g. the opposite straight of a loop) and jumps longer than max_step (mocap
glitch) are not crossings.
"""

import math

import numpy as np


def fast_enough(speed, v_ref, frac):
    """The run may start at the gate only at speed >= frac v_ref."""
    return math.isfinite(speed) and float(speed) >= float(frac) * float(v_ref)


class Gate:

    def __init__(self, path_xy, idx, half_width=0.6, max_step=0.5):
        xy = np.asarray(path_xy, dtype=float)
        n = len(xy)
        if n < 3:
            raise ValueError('path needs >= 3 points')
        idx = int(idx)
        if not 0 <= idx < n:
            raise ValueError(f'gate_idx must be in 0..{n - 1}, got {idx}')
        if not (math.isfinite(half_width) and half_width > 0.0):
            raise ValueError(f'gate_half_width must be > 0, got {half_width}')
        t = xy[(idx + 1) % n] - xy[(idx - 1) % n]
        norm = float(np.hypot(*t))
        if norm <= 0.0:
            raise ValueError(f'gate_idx {idx}: neighbouring waypoints coincide')
        self.idx = idx
        self.p = xy[idx].copy()
        self.t = t / norm
        self.n = np.array([-self.t[1], self.t[0]])
        self.heading = math.atan2(self.t[1], self.t[0])
        self.half_width = float(half_width)
        self.max_step = float(max_step)

    def coords(self, q):
        """(along, lateral) of the point q in the gate frame."""
        dq = np.asarray(q, dtype=float)[:2] - self.p
        return float(dq @ self.t), float(dq @ self.n)

    def crossing(self, q0, q1):
        """Lateral offset of a forward crossing from q0 to q1 within the half-width, else None."""
        if q0 is None or q1 is None:
            return None
        a0, l0 = self.coords(q0)
        a1, l1 = self.coords(q1)
        if not all(math.isfinite(v) for v in (a0, l0, a1, l1)):
            return None
        if not (a0 < 0.0 <= a1):
            return None
        if math.hypot(a1 - a0, l1 - l0) > self.max_step:
            return None
        lat = l0 + (l1 - l0) * (-a0) / (a1 - a0)
        return lat if abs(lat) <= self.half_width else None
