"""HW5 coverage planning: boustrophedon lanes and their waypoints (no ROS).

Lane frame: u = along the lanes, v = across them. axis 'x' -> (u, v) = (x, y),
axis 'y' -> (u, v) = (y, x). All positions are robot-center positions.
"""
import math
from dataclasses import dataclass

from robot_control.se2 import Pose2, wrap_angle
from robot_control.world import Rect

EPS = 1e-9


@dataclass(frozen=True)
class CoverGeom:
    arena: Rect
    length: float           # L, robot body along its heading
    width: float            # w, robot body across = brush width
    overlap: float          # o, body overhang past the arena edge on edge lanes
    fence: float            # f, robot center stays f inside the arena
    s_max: float            # max lane spacing
    axis: str = 'x'
    tag_offset: float = 0.0
    extra: float = 0.0      # body inflation, as RobotSize.extra

    def __post_init__(self):
        if self.axis not in ('x', 'y'):
            raise ValueError(f"axis must be 'x' or 'y', not {self.axis!r}")

    @property
    def r_robot(self):
        return math.hypot(self.length, self.width) / 2 + self.extra

    def _range(self, axis):
        a = self.arena
        return (a.x0, a.x1) if axis == 'x' else (a.y0, a.y1)

    @property
    def u_range(self):
        return self._range(self.axis)

    @property
    def v_range(self):
        return self._range('y' if self.axis == 'x' else 'x')

    @property
    def lane_lo(self):
        return self.v_range[0] + self.width / 2 - self.overlap

    @property
    def lane_hi(self):
        return self.v_range[1] - self.width / 2 + self.overlap

    @property
    def end_lo(self):
        return self.u_range[0] + self.length / 2 - self.overlap

    @property
    def end_hi(self):
        return self.u_range[1] - self.length / 2 + self.overlap

    @property
    def fence_rect(self):
        a = self.arena
        return Rect(a.cx, a.cy, a.w - 2 * self.fence, a.h - 2 * self.fence)

    def to_xy(self, u, v):
        return (u, v) if self.axis == 'x' else (v, u)

    def margins(self):
        """Body clearance to the tag lines (m), before localization error (spec 2.3)."""
        side = self.lane_lo - self.v_range[0]
        end = self.end_lo - self.u_range[0]
        return {
            'straight': self.tag_offset + side - self.width / 2,
            'lane_end': self.tag_offset + end - self.length / 2,
            'corner_spin': self.tag_offset + min(side, end) - self.r_robot,
            'worst': self.tag_offset + self.fence - self.r_robot,
        }


def check_geom(geom):
    """Raise if the lane lines leave the fence or the worst-case margin is not positive."""
    if geom.lane_lo >= geom.lane_hi or geom.end_lo >= geom.end_hi:
        raise ValueError('arena too small for the robot')
    f = geom.fence_rect
    for x, y in (geom.to_xy(geom.end_lo, geom.lane_lo), geom.to_xy(geom.end_hi, geom.lane_hi)):
        if not (f.x0 + EPS < x < f.x1 - EPS and f.y0 + EPS < y < f.y1 - EPS):
            raise ValueError(f'lane line ({x:.3f}, {y:.3f}) is not inside the fence')
    worst = geom.margins()['worst']
    if worst <= 0:
        raise ValueError(f'worst-case margin to the tag line is {worst:.3f} m (must be > 0)')


def geom_from(world, cover_cfg):
    """CoverGeom from a World and the cover: section of nav.yaml, checked."""
    geom = CoverGeom(
        arena=world.arena,
        length=world.robot.length,
        width=world.robot.width,
        overlap=float(cover_cfg['edge_overlap']),
        fence=float(cover_cfg['fence']),
        s_max=float(cover_cfg['lane_spacing_max']),
        axis=str(cover_cfg.get('axis', 'x')),
        tag_offset=world.tag_offset,
        extra=world.robot.extra,
    )
    check_geom(geom)
    return geom


# ---------- lanes ----------

@dataclass(frozen=True)
class Lane:
    k: int
    a: tuple                # (x, y) start
    b: tuple                # (x, y) end

    @property
    def length(self):
        return math.dist(self.a, self.b)

    @property
    def heading(self):
        return math.atan2(self.b[1] - self.a[1], self.b[0] - self.a[0])


@dataclass(frozen=True)
class LaneGoal:
    pose: Pose2
    kind: str               # 'start' | 'pass' | 'end'
    lane: int


def lane_positions(geom):
    """Across-lane coordinates v of all lanes, evenly spaced, spacing <= s_max."""
    span = geom.lane_hi - geom.lane_lo
    n = math.ceil(span / geom.s_max - EPS) + 1
    return [geom.lane_lo + span * k / (n - 1) for k in range(n)]


def lanes(geom):
    out = []
    for k, v in enumerate(lane_positions(geom)):
        u0, u1 = (geom.end_lo, geom.end_hi) if k % 2 == 0 else (geom.end_hi, geom.end_lo)
        out.append(Lane(k, geom.to_xy(u0, v), geom.to_xy(u1, v)))
    return out


def _turn_heading(lane, nxt):
    """Heading from lane's end toward the next lane (perpendicular to both)."""
    ex, ey = lane.b
    nx, ny = nxt.a
    return math.atan2(ny - ey, nx - ex)


def lane_goals(lane_list, spacing):
    """Lanes -> waypoints: start, evenly spaced passes (<= spacing apart), end."""
    goals = []
    for i, lane in enumerate(lane_list):
        h = lane.heading
        n = max(1, math.ceil(lane.length / spacing - EPS))
        for j in range(n):
            t = j / n
            x = lane.a[0] + t * (lane.b[0] - lane.a[0])
            y = lane.a[1] + t * (lane.b[1] - lane.a[1])
            goals.append(LaneGoal(Pose2(x, y, h), 'start' if j == 0 else 'pass', lane.k))
        end_h = _turn_heading(lane, lane_list[i + 1]) if i + 1 < len(lane_list) else h
        goals.append(LaneGoal(Pose2(lane.b[0], lane.b[1], end_h), 'end', lane.k))
    return goals


# ---------- patches ----------

@dataclass(frozen=True)
class Patch:
    a: tuple                # (x, y) start
    b: tuple                # (x, y) end
    heading: float          # travel direction a -> b (defined also when a == b)
    area: float             # m^2 of the hole it belongs to
    centroid: tuple         # (x, y) of that hole

    @property
    def length(self):
        return math.dist(self.a, self.b)

    def reversed(self):
        return Patch(self.b, self.a, wrap_angle(self.heading + math.pi), self.area, self.centroid)


def center_limits(geom, along_x):
    """(x_lo, x_hi, y_lo, y_hi) for the robot center when heading along x (or y)."""
    a, o = geom.arena, geom.overlap
    hx, hy = (geom.length / 2, geom.width / 2) if along_x else (geom.width / 2, geom.length / 2)
    return a.x0 + hx - o, a.x1 - hx + o, a.y0 + hy - o, a.y1 - hy + o


def _clip(v, lo, hi):
    return min(max(v, lo), hi)


def _pass_offsets(lo, hi, center, geom):
    """Across-pass centers that cover [lo, hi]: one through center if narrower than w."""
    span = (hi - lo) - geom.width
    if span <= 0:
        return [center]
    n = math.ceil(span / geom.s_max - EPS) + 1
    return [lo + geom.width / 2 + span * k / (n - 1) for k in range(n)]


def patch_segments(hole, geom):
    """Hole -> parallel passes along the long side of its bbox (one pass if thin).

    The robot center runs from bbox edge to bbox edge, so the body covers L/2 past each
    end; centers are clipped to the lane limits.
    """
    x0, y0, x1, y1 = hole.bbox
    along_x = (x1 - x0) > (y1 - y0) + EPS or (
        abs((x1 - x0) - (y1 - y0)) <= EPS and geom.axis == 'x')
    xl, xh, yl, yh = center_limits(geom, along_x)
    cx, cy = hole.centroid
    out = []
    if along_x:
        for y in _pass_offsets(y0, y1, cy, geom):
            y = _clip(y, yl, yh)
            out.append(Patch((_clip(x0, xl, xh), y), (_clip(x1, xl, xh), y), 0.0,
                             hole.area, hole.centroid))
    else:
        for x in _pass_offsets(x0, x1, cx, geom):
            x = _clip(x, xl, xh)
            out.append(Patch((x, _clip(y0, yl, yh)), (x, _clip(y1, yl, yh)), math.pi / 2,
                             hole.area, hole.centroid))
    return out


def _oriented(patch, p, heading):
    """Start at the nearer end; on a tie, travel closer to the current heading."""
    da, db = math.dist(p, patch.a), math.dist(p, patch.b)
    if abs(da - db) <= 1e-6:
        flip = abs(wrap_angle(patch.heading - heading)) > math.pi / 2
    else:
        flip = db < da
    return patch.reversed() if flip else patch


def order_patches(patches, pose):
    """Greedy nearest-first tour from pose; each patch oriented to start at its nearer end."""
    left = list(patches)
    p, h = (pose.x, pose.y), pose.theta
    out = []
    while left:
        k = min(range(len(left)),
                key=lambda i: min(math.dist(p, left[i].a), math.dist(p, left[i].b)))
        seg = _oriented(left.pop(k), p, h)
        out.append(seg)
        p, h = seg.b, seg.heading
    return out


def patch_goals(holes, pose, geom):
    """Holes -> (ordered patches, [LaneGoal]); lane = patch index, kinds start / end."""
    patches = order_patches([s for h in holes for s in patch_segments(h, geom)], pose)
    goals = []
    for k, seg in enumerate(patches):
        goals.append(LaneGoal(Pose2(seg.a[0], seg.a[1], seg.heading), 'start', k))
        goals.append(LaneGoal(Pose2(seg.b[0], seg.b[1], seg.heading), 'end', k))
    return patches, goals
