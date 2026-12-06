"""HW5 subsumption layer: five behaviors and the arbiter (no ROS).

Every step all layers see the new state (update), then the arbiter asks them from the
top down (propose) and the first active one wins (suppression). Stop outputs no move
(inhibition). fence_filter then shortens drives that would leave the fence.
"""
import dataclasses
import math
from dataclasses import dataclass, field

from robot_control.coverage import patch_goals
from robot_control.se2 import Pose2
from robot_control.stop_look import (
    below_min_step, calibrated_spin, Move, next_move, search_move, split_spin)

EPS = 1e-9


@dataclass
class CoverState:
    pose: Pose2
    sigma: tuple            # (sx, sy, stheta)
    tags_used: list         # ids that updated the EKF in this look
    coverage: float         # fraction of the arena
    elapsed_s: float
    step: int


@dataclass(frozen=True)
class Proposal:
    behavior: str           # 'stop' | 'fence' | 'localize' | 'sweep' | 'patch'
    move: object            # Move, or None for stop
    note: str = ''


@dataclass(frozen=True)
class Ctx:
    """What every behavior needs to turn a goal into one executable move."""

    params: object          # NavParams
    calib: object
    landmarks: tuple        # (Landmark)
    geom: object            # CoverGeom

    def feasible(self, move):
        return not below_min_step(move, self.calib, self.params)


@dataclass(frozen=True)
class Tolerances:
    lane_pos: float
    lane_ang: float         # rad
    pass_ang: float         # rad
    patch_pos: float
    patch_ang: float        # rad

    @classmethod
    def from_config(cls, e):
        r = math.radians
        return cls(float(e['lane_pos']), r(float(e['lane_ang_deg'])),
                   r(float(e['pass_ang_deg'])), float(e['patch_pos']),
                   r(float(e.get('patch_ang_deg', e['pass_ang_deg']))))


def goal_move(pose, goal, params, ctx):
    """One move towards goal (HW4 pipeline), or None when it counts as reached."""
    move = next_move(pose, goal, params, ctx.feasible)
    if move is None or not ctx.feasible(move):
        return None
    move = split_spin(pose, move, ctx.landmarks, params)
    return calibrated_spin(move, params, ctx.calib)


class Behavior:
    name = ''

    def update(self, state):
        """Sense: called every step, even when a higher layer wins."""

    def propose(self, state):
        return None


# ---------- L1 Sweep / L0 Patch ----------

def passed(pose, goal, heading, tol):
    """The robot is level with or beyond goal along `heading` (overshoot is fine)."""
    dx, dy = pose.x - goal.x, pose.y - goal.y
    return dx * math.cos(heading) + dy * math.sin(heading) >= -tol


class GoalFollower(Behavior):
    """Follow a list of LaneGoals; a goal whose next move is None (or too small) is done.

    'start' goals are reached as in HW4. 'pass' / 'end' goals sit on a straight track:
    once the robot is level with them (or past), only the end's turn is left.
    """

    def __init__(self, ctx):
        self.ctx = ctx
        self.goals = []
        self.index = 0

    def params_for(self, goal):
        raise NotImplementedError

    def travel_heading(self, goal):
        return goal.pose.theta

    def turns_at(self, goal):
        """Heading still to reach once a passed goal is level (False: none)."""
        return False

    def target(self, pose, goal, params):
        """Pose to steer to, or None when the goal is done."""
        g = goal.pose
        if goal.kind == 'start' or not passed(pose, g, self.travel_heading(goal),
                                              params.pos_tol):
            return g
        return Pose2(pose.x, pose.y, g.theta) if self.turns_at(goal) else None

    def follow(self, state):
        while self.index < len(self.goals):
            g = self.goals[self.index]
            params = self.params_for(g)
            aim = self.target(state.pose, g, params)
            move = None if aim is None else goal_move(state.pose, aim, params, self.ctx)
            if move is not None:
                return Proposal(self.name, move, f'{g.kind} {g.lane} (#{self.index})')
            self.index += 1
        return None


def lane_params(params, pos, ang, undershoot):
    """near_dist 0: never skip a lane goal for being beside the robot (HW4 near_skip)."""
    p = dataclasses.replace(params, pos_tol=pos, ang_tol=ang, near_dist=0.0)
    return p if undershoot else dataclasses.replace(p, undershoot_k=0.0, undershoot_c=0.0)


class Sweep(GoalFollower):
    name = 'sweep'

    def __init__(self, ctx, goals, tol):
        super().__init__(ctx)
        self.goals = list(goals)
        self.tol = tol
        self.lane_heading = {g.lane: g.pose.theta for g in self.goals if g.kind == 'start'}

    @property
    def done(self):
        return self.index >= len(self.goals)

    def travel_heading(self, goal):
        return self.lane_heading.get(goal.lane, goal.pose.theta)

    def turns_at(self, goal):
        return goal.kind == 'end'

    def params_for(self, goal):
        # A pass may be overshot (the next one is on the same line): drive the full way.
        if goal.kind == 'pass':
            return lane_params(self.ctx.params, self.tol.lane_pos, self.tol.pass_ang, False)
        return lane_params(self.ctx.params, self.tol.lane_pos, self.tol.lane_ang, True)

    def propose(self, state):
        return self.follow(state)


class Patch(GoalFollower):
    name = 'patch'

    def __init__(self, ctx, cmap, sweep, tol, min_area, max_rounds):
        super().__init__(ctx)
        self.cmap = cmap
        self.sweep = sweep
        self.tol = tol
        self.min_area = min_area
        self.max_rounds = max_rounds
        self.rounds = 0
        self.exhausted = False
        self.why = ''       # 'no holes' | 'patch rounds used' | 'lanes done' (0 rounds)
        self.history = []   # one entry per round, for plan.yaml

    def params_for(self, goal):
        return lane_params(self.ctx.params, self.tol.patch_pos, self.tol.patch_ang,
                           goal.kind == 'start')

    def new_round(self, state):
        """Plan the next round from the coverage map; False if there is nothing to do."""
        if self.rounds >= self.max_rounds:
            self.why = 'patch rounds used' if self.max_rounds else 'lanes done'
            return False
        holes = self.cmap.holes(self.min_area)
        if not holes:
            self.why = 'no holes'
            return False
        patches, self.goals = patch_goals(holes, state.pose, self.ctx.geom)
        self.index = 0
        self.rounds += 1
        self.history.append({'t': state.elapsed_s, 'step': state.step, 'round': self.rounds,
                             'coverage': state.coverage, 'holes': holes, 'patches': patches})
        return True

    def propose(self, state):
        if not self.sweep.done or self.exhausted:
            return None
        while True:
            p = self.follow(state)
            if p is not None:
                return p
            if not self.new_round(state):
                self.exhausted = True
                return None


# ---------- L2 Localize ----------

@dataclass(frozen=True)
class LocalizeCfg:
    enter_xy: float
    exit_xy: float
    enter_theta: float      # rad
    exit_theta: float       # rad
    no_tag_looks: int
    max_steps: int
    cooldown_steps: int = 0     # after an exit / give-up, steps before sigma can re-enter

    @classmethod
    def from_config(cls, c):
        r = math.radians
        return cls(float(c['enter_xy']), float(c['exit_xy']), r(float(c['enter_theta_deg'])),
                   r(float(c['exit_theta_deg'])), int(c['no_tag_looks']), int(c['max_steps']),
                   int(c.get('cooldown_steps', 0)))


class Localize(Behavior):
    """Turn towards tags when the estimate is uncertain or no tag was seen for a while.

    Hysteresis: enters above enter_*, leaves below exit_* (with a tag update). Gives up
    after max_steps or when no tag is left to search; stays off until a tag update with
    sigma below enter_* (far tags alone may never bring sigma below exit_*).
    """

    name = 'localize'

    def __init__(self, ctx, cfg):
        self.ctx = ctx
        self.cfg = cfg
        self.active = False
        self.gave_up = False
        self.searched = set()
        self.steps = 0
        self.no_tag = 0
        self.cooldown = 0

    def reset(self):
        self.active = False
        self.searched = set()
        self.steps = 0
        self.cooldown = self.cfg.cooldown_steps

    def update(self, state):
        sxy, sth = max(state.sigma[0], state.sigma[1]), state.sigma[2]
        c = self.cfg
        # A lower layer's turn raises sigma again: let it act before sigma can re-enter.
        cooling = self.cooldown > 0
        self.cooldown = max(self.cooldown - 1, 0)
        uncertain = (sxy > c.enter_xy or sth > c.enter_theta) and not cooling
        if state.tags_used:
            self.no_tag = 0
            if not uncertain:
                self.gave_up = False    # re-arm only once the estimate has recovered
            if self.active and sxy < c.exit_xy and sth < c.exit_theta:
                self.reset()
        else:
            self.no_tag += 1
        enter = uncertain or self.no_tag >= c.no_tag_looks
        if enter and not self.active and not self.gave_up:
            self.active = True

    def give_up(self):
        self.reset()
        self.gave_up = True

    def propose(self, state):
        if not self.active:
            return None
        if self.steps >= self.cfg.max_steps:
            self.give_up()
            return None
        p = self.ctx.params
        while True:
            move, tag_id = search_move(state.pose, self.ctx.landmarks, p, self.searched)
            if move is None:
                self.give_up()
                return None
            self.searched.add(tag_id)
            move = calibrated_spin(move, p, self.ctx.calib)
            if self.ctx.feasible(move):
                self.steps += 1
                return Proposal(self.name, move, f'search tag {tag_id}')


# ---------- L3 Fence ----------

def inside(p, rect, margin=0.0):
    return (rect.x0 + margin - EPS <= p[0] <= rect.x1 - margin + EPS
            and rect.y0 + margin - EPS <= p[1] <= rect.y1 - margin + EPS)


def recover_target(p, fence_rect, recover_in):
    """Nearest point of the fence, pushed recover_in further in."""
    r = fence_rect
    return (min(max(p[0], r.x0 + recover_in), r.x1 - recover_in),
            min(max(p[1], r.y0 + recover_in), r.y1 - recover_in))


def recover_move(pose, ctx, recover_in):
    """Turn to, then drive to, the recovery point (any final heading).

    If that point gives no move (already there, or closer than the smallest drive):
    head for the fence center instead.
    """
    r = ctx.geom.fence_rect
    params = dataclasses.replace(ctx.params, ang_tol=math.pi, near_dist=0.0)
    for tx, ty in (recover_target((pose.x, pose.y), r, recover_in), (r.cx, r.cy)):
        move = next_move(pose, Pose2(tx, ty, pose.theta), params, ctx.feasible)
        if move is not None:
            return calibrated_spin(move, params, ctx.calib)
    return None


class Fence(Behavior):
    name = 'fence'

    def __init__(self, ctx, recover_in):
        self.ctx = ctx
        self.recover_in = recover_in

    def propose(self, state):
        p = state.pose
        if inside((p.x, p.y), self.ctx.geom.fence_rect):
            return None
        move = recover_move(p, self.ctx, self.recover_in)
        if move is None:
            return None
        return Proposal(self.name, move, f'outside fence at ({p.x:.3f}, {p.y:.3f})')


def fence_filter(pose, proposal, ctx, overshoot, recover_in, guard_angle=0.0):
    """S node on the output: shorten a drive whose (1 + overshoot) end leaves the fence.

    The end is checked for headings theta and theta +- guard_angle (heading error and
    veer, e.g. along an edge). Too short after shortening (or starting outside and not
    heading in) -> the fence recovery move.
    """
    move = proposal.move
    if move is None or move.kind != 'drive':
        return proposal
    rect = ctx.geom.fence_rect
    d = move.value * (1.0 + overshoot)
    if not inside((pose.x, pose.y), rect):
        end = (pose.x + d * math.cos(pose.theta), pose.y + d * math.sin(pose.theta))
        if inside(end, rect):
            return proposal
        return _recover(pose, proposal, ctx, recover_in)
    reach = min(_ray_exit(pose.x, pose.y, math.cos(pose.theta + a), math.sin(pose.theta + a),
                          rect) for a in {0.0, guard_angle, -guard_angle})
    if d <= reach + EPS:
        return proposal
    short = Move('drive', reach / (1.0 + overshoot))
    if short.value > EPS and ctx.feasible(short):
        return Proposal('fence', short,
                        f'{proposal.behavior}: drive {move.value:.3f} -> {short.value:.3f}')
    return _recover(pose, proposal, ctx, recover_in)


def _recover(pose, proposal, ctx, recover_in):
    rec = recover_move(pose, ctx, recover_in)
    return Proposal('fence', rec, f'{proposal.behavior}: drive {proposal.move.value:.3f} '
                    '-> recover')


def _ray_exit(x, y, c, s, rect):
    """Distance along (c, s) from an inside point to the rectangle boundary."""
    t = math.inf
    for p0, d, lo, hi in ((x, c, rect.x0, rect.x1), (y, s, rect.y0, rect.y1)):
        if d > EPS:
            t = min(t, (hi - p0) / d)
        elif d < -EPS:
            t = min(t, (lo - p0) / d)
    return max(t, 0.0)


# ---------- L4 Stop ----------

@dataclass(frozen=True)
class StopCfg:
    target: float
    stop_at_target: bool
    time_limit_s: float


class Stop(Behavior):
    name = 'stop'

    def __init__(self, cfg, sweep, patch):
        self.cfg = cfg
        self.sweep = sweep
        self.patch = patch

    def reason(self, state):
        c = self.cfg
        if c.stop_at_target and state.coverage >= c.target:
            return 'target'
        if state.elapsed_s >= c.time_limit_s:
            return 'time'
        if self.patch.exhausted:
            return self.patch.why
        return None

    def propose(self, state):
        why = self.reason(state)
        return None if why is None else Proposal(self.name, None, why)


# ---------- arbiter ----------

@dataclass
class Arbiter:
    """Top-down priority: the first active layer suppresses all below it."""

    layers: list            # [Stop, Fence, Localize, Sweep, Patch]
    counts: dict = field(default_factory=dict)

    def decide(self, state):
        for layer in self.layers:
            layer.update(state)
        p = self._first(state)
        if p is None:
            # Lower layers may have just finished (e.g. Patch found no hole): ask Stop again.
            p = self.layers[0].propose(state) or Proposal('stop', None, 'no active behavior')
        self.counts[p.behavior] = self.counts.get(p.behavior, 0) + 1
        return p

    def _first(self, state):
        for layer in self.layers:
            p = layer.propose(state)
            if p is not None:
                return p
        return None


def build_layers(ctx, cover_cfg, beh_cfg, lane_goal_list, cmap):
    """nav.yaml cover: + behaviors: -> Arbiter with the five layers, top first."""
    tol = Tolerances.from_config(cover_cfg['exec'])
    sweep = Sweep(ctx, lane_goal_list, tol)
    patch = Patch(ctx, cmap, sweep, tol, float(cover_cfg['min_hole_area']),
                  int(cover_cfg['patch_rounds']))
    stop = Stop(StopCfg(float(cover_cfg['target']), bool(cover_cfg['stop_at_target']),
                        float(cover_cfg['time_limit_s'])), sweep, patch)
    fence = Fence(ctx, float(beh_cfg['fence']['recover_in']))
    loc = Localize(ctx, LocalizeCfg.from_config(beh_cfg['localize']))
    return Arbiter([stop, fence, loc, sweep, patch])
