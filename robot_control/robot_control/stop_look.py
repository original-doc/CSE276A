"""Stop-look-correct waypoint control (no ROS).

After every primitive the robot is still: look at tags -> EKF update ->
re-plan the next primitive from the new estimate -> execute -> EKF predict.
Moves use SI units (spin: signed rad, ccw > 0; drive: m); Steps (HW1) use
positive m / deg plus a direction.
"""
import math
from dataclasses import dataclass, field

from robot_control import ekf
from robot_control.estimator import GATE, REJECTED, TagRecord, UPDATE
from robot_control.se2 import angle_between, wrap_angle
from robot_control.step_timing import min_step, pick_level


@dataclass(frozen=True)
class NavParams:
    pos_tol: float
    ang_tol: float          # rad
    align_min: float        # rad
    align_max: float        # rad
    max_iters: int
    max_searches: int
    search_max_dist: float
    max_oblique: float      # rad
    view_dist: float        # m, tags farther than this are not expected to be seen
    view_half: float        # rad
    min_split: float        # rad
    fine_max: float         # rad, largest spin allowed to use a fine level
    max_drive: float        # m
    undershoot_k: float
    undershoot_c: float     # m
    undershoot_min: float   # m
    drive_levels: tuple
    spin_levels: tuple
    coarse_min: float = 0.0     # rad, smallest calibrated coarse spin; 0 = off (HW2)
    near_dist: float = 0.0      # m, near the goal skip big aligning turns; 0 = off (HW2)
    near_turn: float = math.pi  # rad, "big" aligning turn within near_dist
    drive_gain: float = 1.0     # real / commanded drive length (HW5); commands are divided by it


def params_from_config(cfg):
    """nav.yaml (whole file) -> NavParams."""
    t, c, lv, lk = cfg['tolerance'], cfg['control'], cfg['levels'], cfg['look']
    r = math.radians
    return NavParams(
        pos_tol=t['pos'], ang_tol=r(t['ang_deg']),
        align_min=r(c['align_min_deg']), align_max=r(c['align_max_deg']),
        max_iters=int(c['max_iters']), max_searches=int(c['max_searches']),
        search_max_dist=float(c['search_max_dist']),
        max_oblique=r(lk['max_oblique_deg']), view_dist=float(lk['max_dist']),
        view_half=r(c['view_half_deg']), min_split=r(c['min_split_deg']),
        fine_max=r(c['fine_max_deg']),
        max_drive=float(c['max_drive']), undershoot_k=float(c['undershoot_k']),
        undershoot_c=float(c['undershoot_c']), undershoot_min=float(c['undershoot_min']),
        drive_levels=tuple(lv['drive']), spin_levels=tuple(lv['spin']),
        coarse_min=r(c.get('coarse_min_deg', 0.0)), near_dist=float(c.get('near_dist', 0.0)),
        near_turn=r(c.get('near_turn_deg', 180.0)),
        drive_gain=float(c.get('drive_gain', 1.0)))


@dataclass(frozen=True)
class Move:
    kind: str       # 'drive' | 'spin'
    value: float    # m, or rad (ccw > 0)


class NavigationHalt(RuntimeError):
    """Tags keep disagreeing with the estimate: map, extrinsic or tag frame is wrong."""


class Replan(Exception):
    """guard() refused a drive (HW4): plan again from `pose`."""

    def __init__(self, pose, move):
        super().__init__(f'drive {move.value:.3f} m from {pose} would pass too close')
        self.pose = pose
        self.move = move


# ---------- planning ----------

def align_tol(dist, p):
    """Heading error allowed before driving; larger when the goal is close."""
    return min(max(math.atan2(p.pos_tol, dist), p.align_min), p.align_max)


def drive_length(dist, p):
    """Planned drive towards a goal `dist` ahead: capped, and short of it when long."""
    if dist >= p.undershoot_min:
        dist -= min(p.undershoot_k * dist + p.undershoot_c, dist / 2)
    return min(dist, p.max_drive)


def next_move(pose, goal, p, feasible=lambda move: True):
    """Turn towards the goal, drive to it, then turn to its heading. None = reached.

    Moves too small to execute (`feasible` False) are skipped: an aligning turn
    is dropped (drive anyway), a drive ends the position phase.
    """
    dx, dy = goal.x - pose.x, goal.y - pose.y
    dist = math.hypot(dx, dy)
    bearing = wrap_angle(math.atan2(dy, dx) - pose.theta)
    if dist > p.pos_tol and feasible(Move('drive', dist)) and not near_skip(dist, bearing, p):
        align = Move('spin', bearing)
        if abs(bearing) > align_tol(dist, p) and feasible(align):
            return align
        drive = Move('drive', drive_length(dist * math.cos(bearing), p))
        if feasible(drive):
            return drive
    turn = wrap_angle(goal.theta - pose.theta)
    if abs(turn) > p.ang_tol:
        return Move('spin', turn)
    return None


def near_skip(dist, bearing, p):
    """Close to the goal but behind / beside it: not worth a big turn and back."""
    return dist <= p.near_dist and abs(bearing) > p.near_turn


def calibrated_spin(move, p, calib=None):
    """Split a spin between the fine and coarse calibrated ranges into equal fine turns.

    Returns the first piece; the rest is re-planned after the next look. With a
    calibration, no piece is smaller than the smallest spin it can make (run
    2026-11-06 091125: 9.1 deg split into 2 x 4.54 deg, 0.01 deg below the smallest
    step, and the start vertex was declared reached 0.5 m away).
    """
    a = abs(move.value) if move is not None and move.kind == 'spin' else 0.0
    if not (p.fine_max < a < p.coarse_min):
        return move
    pieces = math.ceil(a / p.fine_max)
    if calib is not None:
        _, direction, _ = move_to_primitive(move)
        smallest = min_step(calib, 'spin', direction, p.spin_levels)
        while smallest is not None and pieces > 1 and math.degrees(a / pieces) < smallest:
            pieces -= 1
    return Move('spin', move.value / pieces)


def position_done(pose, goal, p):
    """The position part of a goal is over: at the vertex, or beside it (near_skip)."""
    dx, dy = goal.x - pose.x, goal.y - pose.y
    dist = math.hypot(dx, dy)
    return dist <= p.pos_tol or near_skip(dist, wrap_angle(math.atan2(dy, dx) - pose.theta), p)


def tag_oblique_from(pose, lm):
    """Viewing obliquity of a tag from the robot position (independent of heading)."""
    return angle_between(math.cos(lm.yaw), math.sin(lm.yaw), pose.x - lm.x, pose.y - lm.y)


def tag_bearing(pose, lm):
    """Bearing of a tag relative to the robot heading."""
    return wrap_angle(math.atan2(lm.y - pose.y, lm.x - pose.x) - pose.theta)


def search_move(pose, landmarks, p, exclude=()):
    """Smallest turn that faces a tag close and frontal enough to be seen.

    Returns (Move, tag id), or (None, None). Tags in `exclude` were already searched.
    """
    best, best_id = None, None
    for lm in landmarks:
        if lm.id in exclude:
            continue
        if math.hypot(lm.x - pose.x, lm.y - pose.y) > p.search_max_dist:
            continue
        if tag_oblique_from(pose, lm) > p.max_oblique:
            continue
        turn = tag_bearing(pose, lm)
        if abs(turn) >= p.align_min and (best is None or abs(turn) < abs(best)):
            best, best_id = turn, lm.id
    return (None, None) if best is None else (Move('spin', best), best_id)


def expect_visible(pose, lm, p):
    """Should the camera see this tag from the (estimated) pose?"""
    return (math.hypot(lm.x - pose.x, lm.y - pose.y) <= p.view_dist
            and abs(tag_bearing(pose, lm)) <= p.view_half
            and tag_oblique_from(pose, lm) <= p.max_oblique)


def split_spin(pose, move, landmarks, p):
    """Shorten a turn that would end with no tag in view.

    Turn only until the last visible tag reaches the edge of the view, so the
    next look still corrects the heading; the rest of the turn is then shorter.
    """
    if move.kind != 'spin':
        return move
    after = pose._replace(theta=wrap_angle(pose.theta + move.value))
    if any(expect_visible(after, lm, p) for lm in landmarks):
        return move
    best = 0.0
    for lm in landmarks:
        if not expect_visible(pose, lm, p):
            continue
        b = tag_bearing(pose, lm)
        t = b + p.view_half if move.value > 0 else b - p.view_half
        if t * move.value > 0 and abs(t) < abs(move.value):
            best = t if abs(t) > abs(best) else best
    if abs(best) < p.min_split or abs(move.value - best) < p.min_split:
        return move
    return Move('spin', best)


def move_to_primitive(move):
    """Move -> (kind, direction, positive amount in m or deg)."""
    if move.kind == 'drive':
        return 'drive', 'fwd', move.value
    return 'spin', 'ccw' if move.value > 0 else 'cw', math.degrees(abs(move.value))


def commanded(move, p):
    """The move to send so that the robot really makes `move` (drive_gain)."""
    if move.kind == 'drive' and p.drive_gain != 1.0:
        return Move('drive', move.value / p.drive_gain)
    return move


def to_step(move, calib, p):
    kind, direction, amount = move_to_primitive(commanded(move, p))
    levels = p.drive_levels if kind == 'drive' else p.spin_levels
    # The fine spin level is calibrated only for short pulses.  Extrapolating
    # it to medium turns produced e.g. 39 deg at cmd 0.25 with T=2.05 s and a
    # clear overshoot; keep it for the last small correction only.
    if kind == 'spin' and abs(move.value) > p.fine_max and len(levels) > 1:
        levels = levels[:1]
    return pick_level(calib, kind, direction, amount, levels)


def below_min_step(move, calib, p):
    """True when the move is smaller than any calibrated level can make."""
    kind, direction, amount = move_to_primitive(commanded(move, p))
    smallest = min_step(calib, kind, direction,
                        p.drive_levels if kind == 'drive' else p.spin_levels)
    return smallest is not None and amount < smallest


def step_motion(step, drive_gain=1.0):
    """Executed Step -> Move it is expected to make (signed, SI; drives times drive_gain)."""
    if step.kind == 'drive':
        return Move('drive', step.amount * drive_gain)
    sign = 1.0 if step.dir == 'ccw' else -1.0
    return Move('spin', sign * math.radians(step.amount))


# ---------- the loop ----------

class NavLog:
    """Hooks for logging; the ROS node overrides them (all no-ops here)."""

    def on_look(self, goal_index, records, estimator):
        pass

    def on_step(self, goal_index, step, pose_before, pose_after, P, timing=None):
        """timing = (t_start, t_stop) of the motion if execute() returned it."""
        pass

    def on_waypoint(self, result):
        pass


@dataclass
class WaypointResult:
    index: int
    goal: object        # Pose2
    reached: bool
    tag_based: bool     # had at least one tag update during this waypoint
    pose: object        # estimated Pose2 when done
    sigmas: tuple
    iters: int
    tags_used: list = field(default_factory=list)
    note: str = ''


class Navigator:
    """look() -> (accepted {id: TagObs}, rejected {id: reason});
    execute(step) runs it and may return its (t_start, t_stop);
    guard(pose, move) -> False stops a drive with Replan (HW4; None = no check)."""

    def __init__(self, estimator, calib, params, look, execute, log=None, guard=None):
        self.estimator = estimator
        self.calib = calib
        self.p = params
        self.look = look
        self.execute = execute
        self.log = log or NavLog()
        self.guard = guard
        self.all_rejected_looks = 0

    def pose(self):
        return self.estimator.pose()

    def update_from_look(self, goal_index):
        """One look -> estimator update. Returns ids that corrected the pose."""
        accepted, rejected = self.look()
        records = [TagRecord(None, REJECTED, 0.0, f'tag {i}: {why}')
                   for i, why in rejected.items()]
        records += self.estimator.update(accepted)
        self.log.on_look(goal_index, records, self.estimator)     # log before a halt
        self.check_consistency(records)
        return [r.obs.id for r in records if r.action == UPDATE]

    def check_consistency(self, records):
        actions = {r.action for r in records}
        if UPDATE in actions:
            self.all_rejected_looks = 0
        elif GATE in actions:
            self.all_rejected_looks += 1
        if self.all_rejected_looks >= 2:
            raise NavigationHalt('two looks in a row with every known tag rejected by the gate')

    def predict(self, move):
        self.estimator.predict(move)

    def act(self, goal_index, move):
        """Time, execute and predict one move. Returns the Step, or None if it has no T."""
        step = to_step(move, self.calib, self.p)
        if step.T is None:
            return None
        before = self.pose()
        if self.guard is not None and move.kind == 'drive' and not self.guard(before, move):
            raise Replan(before, move)
        timing = self.execute(step)
        self.predict(step_motion(step, self.p.drive_gain))
        self.log.on_step(goal_index, step, before, self.pose(),
                         self.estimator.pose_cov(), timing)
        return step

    def choose_move(self, goal, tag_based, searched):
        """Next move, and the id of the tag it searches for (None if not a search)."""
        pose, landmarks = self.pose(), self.estimator.landmarks()
        move = next_move(pose, goal, self.p,
                         lambda m: not below_min_step(m, self.calib, self.p))
        if move is None and not tag_based and len(searched) < self.p.max_searches:
            move, tag_id = search_move(pose, landmarks, self.p, searched)
            return calibrated_spin(move, self.p), tag_id
        if move is None:
            return None, None
        return calibrated_spin(split_spin(pose, move, landmarks, self.p), self.p,
                               self.calib), None

    def result(self, index, goal, reached, tag_based, iters, used, note=''):
        r = WaypointResult(index, goal, reached, tag_based, self.pose(),
                           ekf.sigmas(self.estimator.pose_cov()), iters, sorted(used), note)
        self.log.on_waypoint(r)
        return r

    def run_goal(self, index, goal):
        used, searched = set(), set()
        for it in range(1, self.p.max_iters + 1):
            used.update(self.update_from_look(index))
            move, search_id = self.choose_move(goal, bool(used), searched)
            if move is None:
                note = '' if used else 'no tag seen; reached by prediction only'
                return self.result(index, goal, True, bool(used), it, used, note)
            if below_min_step(move, self.calib, self.p):
                # Only the final heading turn may end a goal this way; a too-small
                # aligning turn far from the vertex is a planning gap, not an arrival.
                return self.result(index, goal, position_done(self.pose(), goal, self.p),
                                   bool(used), it, used,
                                   f'remaining {move.kind} is below the smallest step')
            if self.act(index, move) is None:
                return self.result(index, goal, False, bool(used), it, used,
                                   f'no calibrated level for {move}')
            if search_id is not None:
                searched.add(search_id)
        return self.result(index, goal, False, bool(used), self.p.max_iters, used,
                           'max_iters reached')

    def run(self, goals):
        return [self.run_goal(i, g) for i, g in enumerate(goals, 1)]
