"""Scenarios of the TRCBF experiments: the world of a run (path, obstacles, start, end) in one YAML file.

The same file drives the car (trcbf.launch.py scenario:=<name>) and the simulation (experiments/car_sim/twin.py,
scene ("scenario", <name>)); control and estimation settings (speed, k_alpha, method, noise) are not part of it.

File: config/scenario_<name>.yaml, name in [a-z0-9_]+ (the student's control panel checks this path and pattern).
Two formats:
  legacy    a ROS parameter overlay on trcbf.yaml ('/**': ros__parameters: obs_s, obs_d, obs_r, ...), e.g.
            scenario_side1.yaml; the launch passes it on unchanged.
  scenario  (2026-12-02) top-level keys:
    name, description, notes
    path:  kind: file   file: <csv in mlcs_mpc waypoints, or a path>, reverse: false
           kind: oval   straight, radius (>= R_MIN), center [x, y], heading (of the straights) [rad], direction cw|ccw
           kind: rect   width, height (outer extent), corner_radius (>= R_MIN), center, heading, direction cw|ccw
           generated paths are polylines with SPACING between points; a file keeps its own points
    start: s: arc length on the path where the run starts; the path is re-indexed there, so every obstacle s below
           is measured from the start point along the driving direction
    obstacles: list of
           shape: circle | ellipse | rect,  size: {r} | {a, b} (semi-axes) | {length, width}
           at: {s, d} (Frenet on the path from the start point, d positive to the left of the driving direction)
               or {x, y} (mocap frame)
           angle: [rad] of the long axis, relative to the path tangent at the obstacle (at: s, d) or absolute (x, y)
           motion: none (a moving obstacle is in the format but not supported by the filter yet: error)
           cover: number of discs for a rect (default ceil(length / width))
    end:   laps (default 1), time_limit [s] (default 60)
The filter sees discs: a circle is one disc; a rect is covered by n discs along its long axis (centres evenly spaced,
radius sqrt((length / 2n)^2 + (width / 2)^2)); an ellipse needs the filter's quadratic barrier with a shape matrix
(not yet: error). Disc centres go to the Config as Frenet (obs_s, obs_d, obs_r) of the re-indexed path.
"""

import math
import os
import re
from dataclasses import dataclass, field

import numpy as np

from trcbf_ros.core.frenet import ClosedPath

NAME_RE = re.compile(r'^[a-z0-9_]+$')   # the student's panel (tools/panel/remote.sh) accepts these names
SPACING = 0.05                          # [m] between generated path points (as the mlcs_mpc track files)
R_MIN = 0.83                            # [m] minimum turning radius of the car (tan(delta_max) / L at the servo limit)
SHAPES = ('circle', 'ellipse', 'rect')
ROUNDTRIP_TOL = 2e-3                    # [m] a disc centre placed through its Frenet (s, d) must land this close


@dataclass
class Scenario:
    name: str
    description: str
    path_xy: np.ndarray                 # re-indexed so that the start is the first point
    path_file: str                      # the csv the path came from, '' for a generated path
    discs: list                         # [(x, y, r)] in the mocap frame, the obstacles as the filter sees them
    obstacles: list                     # the parsed obstacle entries (for previews)
    laps: int = 1
    time_limit: float = 60.0
    notes: str = ''
    sd: list = field(default_factory=list)   # [(s, d, r)] of the discs on path_xy

    def config_overrides(self, waypoint_file=None):
        """Config fields of this scenario (trcbf.yaml overlay); waypoint_file: where the node finds the path."""
        return dict(waypoint_file=waypoint_file if waypoint_file is not None else self.path_file,
                    obs_s=[s for s, _, _ in self.sd], obs_d=[d for _, d, _ in self.sd],
                    obs_r=[r for _, _, r in self.sd], obs_lateral=-1.0)


# ---------------------------------------------------------------------------------------------- files
def scenario_file(name, config_dir):
    if not NAME_RE.match(name):
        raise ValueError(f'scenario name must match [a-z0-9_]+, got {name!r}')
    return os.path.join(config_dir, f'scenario_{name}.yaml')


def read(path):
    import yaml
    with open(path) as f:
        return yaml.safe_load(f)


def is_legacy(raw):
    """A ROS parameter overlay (scenario_side1.yaml) rather than a scenario."""
    return isinstance(raw, dict) and '/**' in raw


def default_waypoint_dirs():
    """mlcs_mpc's installed waypoints (ROS) and the source tree next to this package."""
    dirs = []
    try:
        from ament_index_python.packages import get_package_share_directory
        dirs.append(os.path.join(get_package_share_directory('mlcs_mpc'), 'waypoints'))
    except Exception:  # noqa: BLE001  (no ROS, or mlcs_mpc not installed)
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    dirs.append(os.path.normpath(os.path.join(here, '..', '..', '..', 'mlcs_mpc', 'waypoints')))
    return dirs


def find_waypoints(name, dirs=None):
    p = os.path.expanduser(name)
    if os.path.isfile(p):
        return p
    for d in dirs if dirs is not None else default_waypoint_dirs():
        c = os.path.join(d, name)
        if os.path.isfile(c):
            return c
    raise FileNotFoundError(f'waypoints not found: {name}')


# ---------------------------------------------------------------------------------------------- paths
def _arc(c, r, a0, a1, n):
    a = np.linspace(a0, a1, n, endpoint=False)
    return np.column_stack([c[0] + r * np.cos(a), c[1] + r * np.sin(a)])


def _stadium(straight, radius, spacing):
    """Counter-clockwise loop around the origin: straights of length `straight` along x, half circles of radius
    `radius` at both ends; points every ~spacing, starting at the middle of the lower straight."""
    if straight < 0.0 or radius <= 0.0:
        raise ValueError('need straight >= 0 and radius > 0')
    pieces, h = [], straight / 2.0
    n_line = max(1, int(round(straight / spacing))) if straight > 0 else 0
    n_arc = max(4, int(round(math.pi * radius / spacing)))
    if n_line:
        xs = np.linspace(0.0, h, n_line // 2 + 1)[:-1]
        pieces.append(np.column_stack([xs, np.full_like(xs, -radius)]))
    pieces.append(_arc((h, 0.0), radius, -math.pi / 2, math.pi / 2, n_arc))
    if n_line:
        xs = np.linspace(h, -h, n_line + 1)[:-1]
        pieces.append(np.column_stack([xs, np.full_like(xs, radius)]))
    pieces.append(_arc((-h, 0.0), radius, math.pi / 2, 3 * math.pi / 2, n_arc))
    if n_line:
        xs = np.linspace(-h, 0.0, n_line - n_line // 2 + 1)[:-1]
        pieces.append(np.column_stack([xs, np.full_like(xs, -radius)]))
    return np.vstack(pieces)


def _rounded_rect(width, height, r, spacing):
    """Counter-clockwise rounded rectangle of outer extent width x height, corner radius r, starting at the middle of
    the lower side."""
    if r <= 0.0 or 2 * r > min(width, height):
        raise ValueError('need 0 < corner_radius <= min(width, height) / 2')
    w, hgt = width / 2.0 - r, height / 2.0 - r
    n_arc = max(4, int(round(math.pi / 2 * r / spacing)))

    def line(p, q):
        n = max(1, int(round(math.hypot(q[0] - p[0], q[1] - p[1]) / spacing)))
        t = np.linspace(0.0, 1.0, n + 1)[:-1]
        return np.column_stack([p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])])

    y0 = -height / 2.0
    pieces = [line((0.0, y0), (w, y0)) if w > 0 else np.zeros((0, 2)),
              _arc((w, -hgt), r, -math.pi / 2, 0.0, n_arc),
              line((width / 2.0, -hgt), (width / 2.0, hgt)) if hgt > 0 else np.zeros((0, 2)),
              _arc((w, hgt), r, 0.0, math.pi / 2, n_arc),
              line((w, height / 2.0), (-w, height / 2.0)) if w > 0 else np.zeros((0, 2)),
              _arc((-w, hgt), r, math.pi / 2, math.pi, n_arc),
              line((-width / 2.0, hgt), (-width / 2.0, -hgt)) if hgt > 0 else np.zeros((0, 2)),
              _arc((-w, -hgt), r, math.pi, 3 * math.pi / 2, n_arc),
              line((-w, y0), (0.0, y0)) if w > 0 else np.zeros((0, 2))]
    return np.vstack([p for p in pieces if len(p)])


def _place(xy, center, heading, direction):
    if direction not in ('cw', 'ccw'):
        raise ValueError(f"direction must be 'cw' or 'ccw', got {direction!r}")
    c, s = math.cos(heading), math.sin(heading)
    out = xy @ np.array([[c, s], [-s, c]]) + np.asarray(center, dtype=float)
    return out if direction == 'ccw' else np.vstack([out[:1], out[:0:-1]])   # same start point, reversed order


def build_path(spec, waypoint_dirs=None):
    """(path_xy, source file or '') of a path spec."""
    kind = spec.get('kind', 'file')
    if kind == 'file':
        f = find_waypoints(spec['file'], waypoint_dirs)
        xy = np.loadtxt(f, delimiter=',', comments='#', ndmin=2)[:, :2]
        return (xy[::-1].copy() if spec.get('reverse', False) else xy), f
    center, heading = spec.get('center', [0.0, 0.0]), float(spec.get('heading', 0.0))
    direction = spec.get('direction', 'ccw')
    if kind == 'oval':
        if float(spec['radius']) < R_MIN:
            raise ValueError(f"oval radius {spec['radius']} is below the car's minimum turning radius {R_MIN}")
        xy = _stadium(float(spec['straight']), float(spec['radius']), SPACING)
    elif kind == 'rect':
        if float(spec['corner_radius']) < R_MIN:
            raise ValueError(f"corner_radius {spec['corner_radius']} is below the minimum turning radius {R_MIN}")
        xy = _rounded_rect(float(spec['width']), float(spec['height']), float(spec['corner_radius']), SPACING)
    else:
        raise ValueError(f"path kind must be file, oval or rect, got {kind!r}")
    return _place(xy, center, heading, direction), ''


def reindex(xy, s_start):
    """The closed path starting at the point nearest to arc length s_start (the run's start)."""
    if not s_start:
        return np.asarray(xy, dtype=float)
    cp = ClosedPath(xy)
    i = int(np.argmin(np.abs(cp.s0 - float(s_start) % cp.length)))
    return np.roll(np.asarray(xy, dtype=float), -i, axis=0)


# ---------------------------------------------------------------------------------------------- obstacles
def rect_discs(center, axis_angle, length, width, n=None):
    """n discs along the long axis that cover a length x width rectangle: [(x, y, r)]."""
    if length <= 0.0 or width <= 0.0:
        raise ValueError('rect needs length > 0 and width > 0')
    if width > length:
        length, width, axis_angle = width, length, axis_angle + math.pi / 2
    n = int(n) if n else int(math.ceil(length / width))
    r = math.hypot(length / (2 * n), width / 2.0)
    u = np.array([math.cos(axis_angle), math.sin(axis_angle)])
    return [(*(np.asarray(center, dtype=float) + ((k + 0.5) * length / n - length / 2) * u), r) for k in range(n)]


def obstacle_discs(ob, cp):
    """Discs [(x, y, r)] of one obstacle entry on the (re-indexed) path cp."""
    shape = ob.get('shape', 'circle')
    if shape not in SHAPES:
        raise ValueError(f'shape must be one of {SHAPES}, got {shape!r}')
    motion = ob.get('motion', 'none')
    if motion not in (None, 'none'):
        raise NotImplementedError('moving obstacles are reserved in the format but not supported by the filter yet')
    at = ob['at']
    if 's' in at:
        p, t, _ = cp.frame(float(at['s']))
        center = cp.to_xy(float(at['s']), float(at.get('d', 0.0)))
        base = math.atan2(t[1], t[0])
    else:
        center, base = np.array([float(at['x']), float(at['y'])]), 0.0
    size = ob['size']
    if shape == 'circle':
        return [(float(center[0]), float(center[1]), float(size['r']))]
    if shape == 'rect':
        return rect_discs(center, base + float(ob.get('angle', 0.0)), float(size['length']), float(size['width']),
                          ob.get('cover'))
    raise NotImplementedError('ellipse obstacles need the filter\'s quadratic barrier with a shape matrix (next step)')


def build(raw, waypoint_dirs=None):
    """Scenario of a parsed (non-legacy) scenario file."""
    if is_legacy(raw):
        raise ValueError('a legacy ROS-parameter scenario: the launch passes it on unchanged')
    name = str(raw['name'])
    if not NAME_RE.match(name):
        raise ValueError(f'scenario name must match [a-z0-9_]+, got {name!r}')
    xy, src = build_path(raw.get('path', {}), waypoint_dirs)
    xy = reindex(xy, (raw.get('start') or {}).get('s', 0.0))
    cp = ClosedPath(xy)
    obstacles = list(raw.get('obstacles') or [])
    discs, sd = [], []
    for ob in obstacles:
        for x, y, r in obstacle_discs(ob, cp):
            if 's' in ob['at'] and ob.get('shape', 'circle') == 'circle':
                s, d = float(ob['at']['s']), float(ob['at'].get('d', 0.0))   # exactly as written
            else:
                s, d = cp.project((x, y))
                err = float(np.hypot(*(cp.to_xy(s, d) - (x, y))))
                if err > ROUNDTRIP_TOL:
                    raise ValueError(f'disc at ({x:.3f}, {y:.3f}) is {err * 1e3:.1f} mm off after (s, d): '
                                     'place it closer to the path or on a straight')
            discs.append((float(x), float(y), float(r)))
            sd.append((float(s), float(d), float(r)))
    end = raw.get('end') or {}
    return Scenario(name=name, description=str(raw.get('description', '')), path_xy=xy, path_file=src,
                    discs=discs, obstacles=obstacles, laps=int(end.get('laps', 1)),
                    time_limit=float(end.get('time_limit', 60.0)), notes=str(raw.get('notes', '')), sd=sd)


def load(name_or_file, config_dir=None, waypoint_dirs=None):
    """Scenario by name (config/scenario_<name>.yaml) or file path."""
    if config_dir is None:
        config_dir = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config'))
    path = name_or_file if os.path.isfile(name_or_file) else scenario_file(name_or_file, config_dir)
    return build(read(path), waypoint_dirs)


def write_path_csv(xy, path, header):
    """The path as a waypoints file (x,y per line), e.g. for a generated path."""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    np.savetxt(path, np.asarray(xy), delimiter=',', fmt='%.4f', header=f'x,y   {header}')
    return path


def launch_params(path, cache_dir, waypoint_dirs=None):
    """What trcbf.launch.py passes to the node for a scenario file: (parameter files, override dict, waypoint file
    for track_viz or None). A legacy file goes on as a parameter file; a scenario becomes Config overrides, its
    generated path written to cache_dir/<name>.csv."""
    raw = read(path)
    if is_legacy(raw):
        return [path], {}, raw['/**']['ros__parameters'].get('waypoint_file')
    sc = build(raw, waypoint_dirs)
    wp = sc.path_file or write_path_csv(sc.path_xy, os.path.join(cache_dir, f'{sc.name}.csv'),
                                        f'scenario {sc.name} (generated from scenario_{sc.name}.yaml)')
    return [], sc.config_overrides(wp), wp


# ---------------------------------------------------------------------------------------------- preview
def preview(sc, out, r_car=0.32):
    """PNG of the scenario: the path with its start and driving direction, every obstacle's true shape, the discs
    the filter sees, and the safety circles (disc + r_car). Needs matplotlib."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon

    fig, ax = plt.subplots(figsize=(8, 6), layout='constrained')
    xy = sc.path_xy
    ax.plot(*np.vstack([xy, xy[:1]]).T, color='#8a949e', lw=1.5, ls='--', label='path')
    t = xy[1] - xy[0]
    ax.annotate('', xy[0] + 3 * t, xy[0], arrowprops=dict(arrowstyle='-|>', color='#1d1d1b', lw=2))
    ax.plot(*xy[0], 'o', color='#1d1d1b', ms=8, label='start')
    cp = ClosedPath(xy)
    for ob in sc.obstacles:
        size, shape = ob['size'], ob.get('shape', 'circle')
        if shape == 'rect':
            at = ob['at']
            if 's' in at:
                c = cp.to_xy(float(at['s']), float(at.get('d', 0.0)))
                _, tt, _ = cp.frame(float(at['s']))
                ang = math.atan2(tt[1], tt[0]) + float(ob.get('angle', 0.0))
            else:
                c, ang = np.array([at['x'], at['y']], float), float(ob.get('angle', 0.0))
            u, v = np.array([math.cos(ang), math.sin(ang)]), np.array([-math.sin(ang), math.cos(ang)])
            hl, hw = float(size['length']) / 2, float(size['width']) / 2
            ax.add_patch(Polygon([c + a * hl * u + b * hw * v for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))],
                                 closed=True, color='#5b6670', alpha=0.85, lw=0))
    for x, y, r in sc.discs:
        ax.add_patch(Circle((x, y), r, color='#aab4bd', alpha=0.55, lw=0))
        ax.add_patch(Circle((x, y), r + r_car, fill=False, color='#c0392b', ls='--', lw=1.3))
    for (x, y, _r), (s, d, _) in zip(sc.discs, sc.sd, strict=True):
        ax.annotate(f's {s:.2f}\nd {d:+.2f}', (x, y), xytext=(8, 8), textcoords='offset points', fontsize=9)
    ax.set_aspect('equal')
    ax.set_title(f'{sc.name}: {sc.description}', fontsize=11)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.grid(alpha=0.3)
    ax.legend(loc='upper right', fontsize=9)
    fig.savefig(out, dpi=130, facecolor='white')
    plt.close(fig)
    return out


if __name__ == '__main__':      # python -m trcbf_ros.core.scenario <name|file> <out.png>
    import sys
    preview(load(sys.argv[1]), sys.argv[2])
    print('wrote', sys.argv[2])
