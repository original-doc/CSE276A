import dataclasses
import math
import os

import pytest
import yaml
from sim_rover import make_calib

from robot_control.behaviors import (
    build_layers, CoverState, Ctx, Fence, fence_filter, goal_move, Localize, LocalizeCfg,
    Proposal, recover_target)
from robot_control.coverage import geom_from, lane_goals, lanes
from robot_control.coverage_map import CoverageMap
from robot_control.se2 import Pose2, wrap_angle
from robot_control.stop_look import Move, params_from_config
from robot_control.world import load_world

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'hw5')
WORLD = load_world(os.path.join(CONFIG, 'world.yaml'))
with open(os.path.join(CONFIG, 'nav.yaml')) as f:
    CFG = yaml.safe_load(f)
COVER, BEH = CFG['cover'], CFG['behaviors']
GEOM = geom_from(WORLD, COVER)
GOALS = lane_goals(lanes(GEOM), COVER['wp_spacing'])
L, W = WORLD.robot.length, WORLD.robot.width
OVER = COVER['exec']['guard_overshoot']
RECOVER = BEH['fence']['recover_in']
GOOD = (0.01, 0.01, math.radians(1.0))


@pytest.fixture
def ctx(tmp_path):
    return Ctx(params_from_config(CFG), make_calib(tmp_path),
               tuple(WORLD.landmarks.landmarks.values()), GEOM)


def state(pose, sigma=GOOD, tags=(1,), coverage=0.0, t=0.0, step=0):
    return CoverState(pose, sigma, list(tags), coverage, t, step)


def make(ctx, cover=None, goals=GOALS):
    cmap = CoverageMap(WORLD.arena, COVER['grid_res'])
    arb = build_layers(ctx, {**COVER, **(cover or {})}, BEH, goals, cmap)
    stop, fence, loc, sweep, patch = arb.layers
    return arb, cmap, stop, fence, loc, sweep, patch


START = Pose2(WORLD.start.x, WORLD.start.y, WORLD.start.theta)
MID = Pose2(1.5, 1.5, 0.0)


# ---------- arbitration ----------

def test_layer_order(ctx):
    arb = make(ctx)[0]
    assert [b.name for b in arb.layers] == ['stop', 'fence', 'localize', 'sweep', 'patch']


def test_sweep_when_nothing_else(ctx):
    arb = make(ctx)[0]
    p = arb.decide(state(START))
    assert p.behavior == 'sweep' and p.move.kind == 'drive'


def test_localize_suppresses_sweep(ctx):
    arb, *_ = make(ctx)
    p = arb.decide(state(MID, sigma=(0.1, 0.01, 0.01)))
    assert p.behavior == 'localize' and p.move.kind == 'spin'
    assert arb.counts == {'localize': 1}


def test_fence_suppresses_localize(ctx):
    arb = make(ctx)[0]
    p = arb.decide(state(Pose2(0.01, 1.5, 0.0), sigma=(0.1, 0.1, 0.1)))
    assert p.behavior == 'fence'


def test_stop_inhibits_everything(ctx):
    arb = make(ctx)[0]
    p = arb.decide(state(Pose2(0.01, 1.5, 0.0), sigma=(0.1, 0.1, 0.1), coverage=0.99))
    assert p == Proposal('stop', None, 'target')


# ---------- Stop ----------

def test_stop_conditions(ctx):
    _, _, stop, *_ = make(ctx)
    assert stop.propose(state(MID, coverage=COVER['target'])).note == 'target'
    assert stop.propose(state(MID, coverage=COVER['target'] - 0.01)) is None
    assert stop.propose(state(MID, t=1500.0)).note == 'time'
    _, _, stop2, *_ = make(ctx, cover={'stop_at_target': False})
    assert stop2.propose(state(MID, coverage=0.99)) is None


def test_stop_when_sweep_and_patch_finish_same_step(ctx):
    arb, cmap, stop, _, _, sweep, patch = make(ctx)
    cmap.counts[:] = 1                          # nothing to patch
    sweep.index = len(sweep.goals)
    p = arb.decide(state(MID, coverage=0.94))   # stop_at_target not reached
    assert patch.exhausted and p == Proposal('stop', None, 'no holes')


def test_stop_after_lanes_without_patching(ctx):
    arb, cmap, _, _, _, sweep, _ = make(ctx, cover={'patch_rounds': 0})   # max_lanes runs
    sweep.index = len(sweep.goals)
    assert arb.decide(state(MID)).note == 'lanes done'


# ---------- Localize ----------

def loc_layer(ctx, **over):
    return Localize(ctx, dataclasses.replace(LocalizeCfg.from_config(BEH['localize']), **over))


def step_loc(loc, s):
    loc.update(s)
    return loc.propose(s)


def test_localize_hysteresis(ctx):
    loc = loc_layer(ctx)
    assert step_loc(loc, state(MID, sigma=(0.06, 0.01, 0.01))) is None    # below enter
    assert step_loc(loc, state(MID, sigma=(0.09, 0.01, 0.01))) is not None
    assert step_loc(loc, state(MID, sigma=(0.06, 0.01, 0.01))) is not None  # above exit
    assert step_loc(loc, state(MID, sigma=(0.04, 0.01, 0.01), tags=())) is not None  # no tag
    assert step_loc(loc, state(MID, sigma=(0.04, 0.01, 0.01))) is None
    assert not loc.active and loc.steps == 0 and not loc.searched


def test_localize_heading_sigma(ctx):
    loc = loc_layer(ctx)
    assert step_loc(loc, state(MID, sigma=(0.01, 0.01, math.radians(9)))) is not None


def test_localize_after_looks_without_tags(ctx):
    loc = loc_layer(ctx)
    assert step_loc(loc, state(MID, tags=())) is None
    assert step_loc(loc, state(MID, tags=())) is None
    p = step_loc(loc, state(MID, tags=()))
    assert p.behavior == 'localize' and p.note.startswith('search tag')


def test_localize_searches_new_tags_then_gives_up(ctx):
    loc = loc_layer(ctx, max_steps=3, cooldown_steps=0)
    high = state(MID, sigma=(0.1, 0.1, 0.1), tags=())
    seen = []
    for _ in range(3):
        p = step_loc(loc, high)
        seen.append(int(p.note.split()[-1]))
    assert len(set(seen)) == 3                      # each search excludes earlier tags
    assert step_loc(loc, high) is None and loc.gave_up
    assert step_loc(loc, high) is None              # stays off without a tag update
    # far tags only: an update with sigma still high does not re-arm (F6 loop)
    assert step_loc(loc, state(MID, sigma=(0.1, 0.1, 0.1))) is None and loc.gave_up
    assert step_loc(loc, state(MID)) is None and not loc.gave_up     # recovered: re-armed
    assert step_loc(loc, high) is not None


def test_localize_cooldown_after_exit(ctx):
    loc = loc_layer(ctx, cooldown_steps=2)
    assert step_loc(loc, state(MID, sigma=(0.09, 0.01, 0.01))) is not None
    assert step_loc(loc, state(MID)) is None                         # exit
    spun = state(MID, sigma=(0.01, 0.01, math.radians(14)))          # a Sweep turn
    assert step_loc(loc, spun) is None
    assert step_loc(loc, spun) is None
    assert step_loc(loc, spun) is not None                           # cooldown over


def test_localize_gives_up_without_tags_to_search(ctx):
    loc = loc_layer(ctx)
    loc.update(state(MID, sigma=(0.1, 0.1, 0.1)))
    loc.searched = set(WORLD.landmarks.ids())
    assert loc.propose(state(MID)) is None and loc.gave_up


# ---------- Fence ----------

def test_fence_inactive_inside(ctx):
    assert Fence(ctx, RECOVER).propose(state(MID)) is None
    assert Fence(ctx, RECOVER).propose(state(START)) is None


def test_fence_recovery(ctx):
    fence = Fence(ctx, RECOVER)
    assert recover_target((0.01, 1.5), GEOM.fence_rect, RECOVER) == pytest.approx((0.08, 1.5))
    p = fence.propose(state(Pose2(0.01, 1.5, 0.0)))        # facing in: drive
    assert p.behavior == 'fence' and p.move.kind == 'drive' and p.move.value > 0
    q = fence.propose(state(Pose2(0.01, 1.5, math.pi)))    # facing out: turn first
    assert q.move.kind == 'spin'
    r = fence.propose(state(Pose2(2.99, 2.99, 0.0)))       # corner
    assert r.move == Move('spin', pytest.approx(-3 * math.pi / 4))   # cw to (2.92, 2.92)


def test_fence_filter_keeps_safe_moves(ctx):
    p = Proposal('sweep', Move('drive', 0.5))
    assert fence_filter(MID, p, ctx, OVER, RECOVER) is p
    s = Proposal('sweep', Move('spin', 1.0))
    assert fence_filter(Pose2(2.96, 1.5, 0.0), s, ctx, OVER, RECOVER) is s


def test_fence_filter_shortens(ctx):
    p = fence_filter(Pose2(2.5, 1.5, 0.0), Proposal('sweep', Move('drive', 0.5)), ctx,
                     OVER, RECOVER)
    assert p.behavior == 'fence' and 'sweep' in p.note
    assert p.move == Move('drive', pytest.approx(0.47 / (1 + OVER)))
    q = fence_filter(Pose2(1.5, 2.5, math.pi / 4), Proposal('patch', Move('drive', 0.75)),
                     ctx, OVER, RECOVER)
    end_y = 2.5 + q.move.value * (1 + OVER) * math.sin(math.pi / 4)
    assert end_y == pytest.approx(2.97)


def test_fence_filter_too_short_recovers(ctx):
    p = fence_filter(Pose2(2.96, 1.5, 0.0), Proposal('sweep', Move('drive', 0.3)), ctx,
                     OVER, RECOVER)
    assert p.behavior == 'fence' and 'recover' in p.note
    assert p.move.kind == 'spin'                            # inside: turn to the center
    out = fence_filter(Pose2(2.99, 1.5, math.pi), Proposal('sweep', Move('drive', 0.3)),
                       ctx, OVER, RECOVER)
    assert out.move == Move('drive', pytest.approx(0.3))    # outside, facing in: allowed


# ---------- Sweep ----------

def test_sweep_skips_reached_goal_in_same_step(ctx):
    *_, sweep, _ = make(ctx)
    p = sweep.propose(state(START))
    assert sweep.index == 1 and p.note.startswith('pass 0')
    assert p.move.kind == 'drive'


def test_sweep_turns_at_lane_end(ctx):
    *_, sweep, _ = make(ctx)
    end = next(i for i, g in enumerate(GOALS) if g.kind == 'end')
    sweep.index = end
    g = GOALS[end].pose
    p = sweep.propose(state(Pose2(g.x, g.y, 0.0)))
    assert p.move.kind == 'spin' and p.move.value > 0      # turn left to the next lane


def test_sweep_pass_tolerance_is_looser(ctx):
    *_, sweep, _ = make(ctx)
    g = GOALS[1].pose                                       # pass, heading 0
    sweep.index = 1
    sweep.propose(state(Pose2(g.x, g.y, math.radians(12))))     # 12 deg < pass 15 deg
    assert sweep.index == 2
    sweep.index = 0                                             # lane start: 8 deg
    sweep.propose(state(Pose2(START.x, START.y, math.radians(12))))
    assert sweep.index == 0


def test_goal_move_tiny_is_reached(ctx):
    g = Pose2(1.5, 1.5, 0.0)
    assert goal_move(Pose2(1.49, 1.5, math.radians(1)), g, ctx.params, ctx) is None


def test_sweep_done(ctx):
    *_, sweep, patch = make(ctx, goals=GOALS[:1])
    assert sweep.propose(state(START)) is None and sweep.done


# ---------- Patch ----------

def test_patch_waits_for_sweep(ctx):
    *_, patch = make(ctx)
    assert patch.propose(state(MID)) is None and not patch.exhausted


def test_patch_plans_round_from_holes(ctx):
    _, cmap, *_, sweep, patch = make(ctx)
    cmap.counts[:] = 1
    cmap.counts[:, 35:40] = 0                               # strip at y = 0.7-0.8
    sweep.index = len(sweep.goals)
    p = patch.propose(state(Pose2(2.9, 2.9, 0.0)))
    assert p.behavior == 'patch' and patch.rounds == 1
    assert len(patch.goals) == 2
    h = patch.history[0]
    assert h['round'] == 1 and len(h['holes']) == 1 and len(h['patches']) == 1
    patch.index = len(patch.goals)                          # round done, hole still there
    assert patch.propose(state(MID)) is not None and patch.rounds == 2
    patch.index = len(patch.goals)
    assert patch.propose(state(MID)) is None
    assert patch.exhausted and patch.why == 'patch rounds used'


# ---------- whole loop, perfect motion ----------

def apply(pose, move):
    if move.kind == 'spin':
        return pose._replace(theta=wrap_angle(pose.theta + move.value))
    return Pose2(pose.x + move.value * math.cos(pose.theta),
                 pose.y + move.value * math.sin(pose.theta), pose.theta)


def test_perfect_motion_reaches_target(ctx):
    arb, cmap, *_ = make(ctx)
    pose = START
    cmap.sweep((pose.x, pose.y), (pose.x, pose.y), L, W, pose.theta)
    for k in range(COVER['max_steps']):
        p = arb.decide(state(pose, coverage=cmap.fraction(), step=k))
        if p.move is None:
            break
        p = fence_filter(pose, p, ctx, OVER, RECOVER)
        new = apply(pose, p.move)
        if p.move.kind == 'drive':
            cmap.sweep((pose.x, pose.y), (new.x, new.y), L, W)
        pose = new
        f = GEOM.fence_rect
        assert f.x0 - 1e-6 <= pose.x <= f.x1 + 1e-6 and f.y0 - 1e-6 <= pose.y <= f.y1 + 1e-6
    assert p.behavior == 'stop' and p.note == 'target'
    assert cmap.fraction() >= COVER['target']
    assert set(arb.counts) == {'sweep', 'stop'}


# ---------- passed goals (F6) ----------

def test_overshot_pass_is_done(ctx):
    *_, sweep, _ = make(ctx)
    g = GOALS[1].pose                                       # pass on lane 0, +x
    sweep.index = 1
    p = sweep.propose(state(Pose2(g.x + 0.12, g.y + 0.02, 0.0)))   # 12 cm past it
    assert sweep.index == 2 and p.move.kind == 'drive'      # no turn-around


def test_overshot_lane_end_only_turns(ctx):
    *_, sweep, _ = make(ctx)
    end = next(i for i, g in enumerate(GOALS) if g.kind == 'end')
    sweep.index = end
    g = GOALS[end].pose
    p = sweep.propose(state(Pose2(g.x + 0.05, g.y, 0.0)))
    assert p.move.kind == 'spin' and p.move.value > 0 and sweep.index == end


def test_short_of_lane_end_drives_on(ctx):
    *_, sweep, _ = make(ctx)
    end = next(i for i, g in enumerate(GOALS) if g.kind == 'end')
    sweep.index = end
    g = GOALS[end].pose
    p = sweep.propose(state(Pose2(g.x - 0.09, g.y, math.radians(50))))   # HW4 would skip
    assert p.move.kind == 'spin' and p.move.value < 0       # turn back to drive the 9 cm


def test_pass_drives_full_length(ctx):
    *_, sweep, _ = make(ctx)
    p = sweep.propose(state(START))
    assert p.move == Move('drive', pytest.approx(GOALS[1].pose.x - START.x))   # no undershoot
