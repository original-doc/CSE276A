import dataclasses
import math
import os
import random

import pytest
import yaml

from robot_control.coverage import (
    center_limits, geom_from, lane_goals, lane_positions, lanes, order_patches, Patch,
    patch_goals, patch_segments)
from robot_control.coverage_map import CoverageMap, Hole
from robot_control.se2 import Pose2, wrap_angle
from robot_control.world import load_world

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'hw5')
WORLD = load_world(os.path.join(CONFIG, 'world.yaml'))
with open(os.path.join(CONFIG, 'nav.yaml')) as f:
    COVER = yaml.safe_load(f)['cover']


def geom(**over):
    return geom_from(WORLD, {**COVER, **over})


def ang_eq(a, b):
    return abs(wrap_angle(a - b)) < 1e-9


def in_fence(g, p):
    f = g.fence_rect
    return f.x0 < p[0] < f.x1 and f.y0 < p[1] < f.y1


def test_geom_lines_option_b():
    g = geom()
    assert (g.lane_lo, g.lane_hi) == pytest.approx((0.084, 2.916))
    assert (g.end_lo, g.end_hi) == pytest.approx((0.097, 2.903))
    f = g.fence_rect
    assert (f.x0, f.y0, f.x1, f.y1) == pytest.approx((0.03, 0.03, 2.97, 2.97))


def test_geom_margins():
    m = geom().margins()
    assert m['straight'] == pytest.approx(0.15)
    assert m['lane_end'] == pytest.approx(0.15)
    assert m['corner_spin'] == pytest.approx(0.234 - math.hypot(0.194, 0.168) / 2)
    assert m['worst'] == pytest.approx(0.18 - math.hypot(0.194, 0.168) / 2)
    assert m['worst'] == pytest.approx(0.052, abs=1e-3)


def test_default_lanes():
    ls = lanes(geom())
    assert len(ls) == 22
    vs = lane_positions(geom())
    gaps = [b - a for a, b in zip(vs, vs[1:])]
    assert max(gaps) <= 0.14
    assert gaps == pytest.approx([2.832 / 21] * 21)
    assert ls[0].a == pytest.approx((0.097, 0.084))
    assert ls[-1].a[1] == pytest.approx(2.916)
    for lane in ls:
        xs = sorted((lane.a[0], lane.b[0]))
        assert xs == pytest.approx([0.097, 2.903])
        assert lane.a[1] == lane.b[1]
    assert sum(lane.length for lane in ls) == pytest.approx(61.73, abs=0.01)


def test_lanes_alternate_direction():
    ls = lanes(geom())
    for lane in ls:
        assert ang_eq(lane.heading, 0.0 if lane.k % 2 == 0 else math.pi)
        assert ls[lane.k] is lane
    # each lane ends where the next one starts (same x)
    for a, b in zip(ls, ls[1:]):
        assert a.b[0] == pytest.approx(b.a[0])


def test_start_is_first_lane_start():
    first = lanes(geom())[0]
    assert first.a == pytest.approx((WORLD.start.x, WORLD.start.y))
    assert ang_eq(first.heading, WORLD.start.theta)


def test_edge_overlap_moves_lanes_out():
    g = geom(edge_overlap=0.03)
    assert (g.lane_lo, g.lane_hi) == pytest.approx((0.054, 2.946))
    assert (g.end_lo, g.end_hi) == pytest.approx((0.067, 2.933))
    assert lanes(g)[0].a == pytest.approx((0.067, 0.054))


def test_goal_kinds_and_headings():
    g = geom()
    ls = lanes(g)
    goals = lane_goals(ls, COVER['wp_spacing'])
    for lane in ls:
        mine = [q for q in goals if q.lane == lane.k]
        kinds = [q.kind for q in mine]
        assert kinds[0] == 'start' and kinds[-1] == 'end'
        assert set(kinds[1:-1]) == {'pass'}
        assert (mine[0].pose.x, mine[0].pose.y) == pytest.approx(lane.a)
        assert (mine[-1].pose.x, mine[-1].pose.y) == pytest.approx(lane.b)
        for q in mine[:-1]:
            assert ang_eq(q.pose.theta, lane.heading)
        steps = [math.dist(p.pose[:2], q.pose[:2]) for p, q in zip(mine, mine[1:])]
        assert max(steps) <= COVER['wp_spacing'] + 1e-9
        assert steps == pytest.approx([steps[0]] * len(steps))
        # end faces the next lane (+y), last lane keeps its own heading
        want = math.pi / 2 if lane.k + 1 < len(ls) else lane.heading
        assert ang_eq(mine[-1].pose.theta, want)
    assert all(in_fence(g, q.pose) for q in goals)


def test_axis_y_is_symmetric():
    gx, gy = geom(), geom(axis='y')
    lx, ly = lanes(gx), lanes(gy)
    assert len(lx) == len(ly)
    for a, b in zip(lx, ly):
        assert b.a == pytest.approx(a.a[::-1])
        assert b.b == pytest.approx(a.b[::-1])
    goals = lane_goals(ly, COVER['wp_spacing'])
    assert ang_eq(goals[0].pose.theta, math.pi / 2)
    assert ang_eq(goals[[q.kind for q in goals].index('end')].pose.theta, 0.0)


def test_lanes_outside_fence_raise():
    with pytest.raises(ValueError, match='fence'):
        geom(edge_overlap=0.06)            # lane_lo = 0.024 < fence 0.03
    with pytest.raises(ValueError, match='fence'):
        geom(fence=0.09)                   # fence beyond the lane line 0.084


def test_nonpositive_margin_raises():
    near = dataclasses.replace(WORLD, tag_offset=0.05)    # 0.05 + 0.03 - 0.128 < 0
    with pytest.raises(ValueError, match='margin'):
        geom_from(near, COVER)


def test_bad_axis_raises():
    with pytest.raises(ValueError, match='axis'):
        geom(axis='z')


# ---------- patches ----------

L, W = WORLD.robot.length, WORLD.robot.width


def hole(x0, y0, x1, y1):
    return Hole([], (x1 - x0) * (y1 - y0), ((x0 + x1) / 2, (y0 + y1) / 2), (x0, y0, x1, y1))


def covered_map(holes_at):
    """Fully covered map with rectangular holes cut out (cell edges)."""
    m = CoverageMap(WORLD.arena, COVER['grid_res'])
    m.counts[:] = 1
    for x0, y0, x1, y1 in holes_at:
        r = m.res
        m.counts[round(x0 / r):round(x1 / r), round(y0 / r):round(y1 / r)] = 0
    return m


def sweep_patches(m, patches):
    for p in patches:
        m.sweep(p.a, p.b, L, W, heading=p.heading)


def test_center_limits():
    g = geom()
    assert center_limits(g, True) == pytest.approx((0.097, 2.903, 0.084, 2.916))
    assert center_limits(g, False) == pytest.approx((0.084, 2.916, 0.097, 2.903))


def test_thin_hole_along_x():
    g = geom()
    (p,) = patch_segments(hole(0.0, 0.70, 3.0, 0.80), g)
    assert ang_eq(p.heading, 0.0)
    assert p.a == pytest.approx((0.097, 0.75))
    assert p.b == pytest.approx((2.903, 0.75))


def test_thin_hole_along_y_and_tie():
    g = geom()
    (p,) = patch_segments(hole(1.0, 1.0, 1.06, 1.5), g)
    assert ang_eq(p.heading, math.pi / 2)
    assert p.a == pytest.approx((1.03, 1.0)) and p.b == pytest.approx((1.03, 1.5))
    (q,) = patch_segments(hole(1.0, 1.0, 1.1, 1.1), g)       # square: lane axis
    assert ang_eq(q.heading, 0.0)
    (r,) = patch_segments(hole(1.0, 1.0, 1.1, 1.1), geom(axis='y'))
    assert ang_eq(r.heading, math.pi / 2)


def test_edge_hole_clipped_to_lane_limits():
    g = geom()
    (p,) = patch_segments(hole(1.0, 0.0, 2.0, 0.04), g)
    assert p.a == pytest.approx((1.0, 0.084)) and p.b == pytest.approx((2.0, 0.084))
    (q,) = patch_segments(hole(2.96, 1.0, 3.0, 1.6), g)      # right edge, along y
    assert q.a[0] == pytest.approx(2.916)
    m = covered_map([(1.0, 0.0, 2.0, 0.04), (2.96, 1.0, 3.0, 1.6)])
    sweep_patches(m, [p, q])
    assert m.holes() == []


def test_wide_hole_gets_parallel_passes():
    g = geom()
    box = (1.0, 1.0, 1.6, 1.4)                                # 0.4 across > w
    ps = patch_segments(hole(*box), g)
    assert len(ps) == 3                                       # ceil(0.232 / 0.14) + 1
    ys = [p.a[1] for p in ps]
    assert ys[0] == pytest.approx(1.0 + W / 2) and ys[-1] == pytest.approx(1.4 - W / 2)
    assert max(b - a for a, b in zip(ys, ys[1:])) <= COVER['lane_spacing_max'] + 1e-9
    m = covered_map([box])
    sweep_patches(m, ps)
    assert m.holes() == []


def test_order_nearest_first_and_orientation():
    far = Patch((2.0, 2.0), (2.5, 2.0), 0.0, 0.0, (0, 0))
    near = Patch((1.0, 0.5), (0.5, 0.5), math.pi, 0.0, (0, 0))
    mid = Patch((1.5, 1.0), (1.5, 1.5), math.pi / 2, 0.0, (0, 0))
    out = order_patches([far, near, mid], Pose2(0.0, 0.0, 0.0))
    assert [p.centroid for p in out] == [(0, 0)] * 3
    assert out[0].a == (0.5, 0.5) and ang_eq(out[0].heading, 0.0)    # flipped: nearer end
    assert out[1].a == (1.5, 1.0) and out[2].a == (2.0, 2.0)


def test_order_tie_uses_heading():
    seg = Patch((0.5, 1.0), (1.5, 1.0), 0.0, 0.0, (0, 0))
    (a,) = order_patches([seg], Pose2(1.0, 0.0, math.pi))
    assert a.a == (1.5, 1.0) and ang_eq(a.heading, math.pi)
    (b,) = order_patches([seg], Pose2(1.0, 0.0, 0.0))
    assert b.a == (0.5, 1.0)


def test_patch_goals_kinds():
    g = geom()
    holes = [hole(0.0, 0.7, 3.0, 0.8), hole(1.0, 2.0, 1.06, 2.5)]
    patches, goals = patch_goals(holes, Pose2(2.9, 2.9, 0.0), g)
    assert len(goals) == 2 * len(patches) == 4
    assert [q.kind for q in goals] == ['start', 'end'] * 2
    assert patches[0].centroid == pytest.approx((1.03, 2.25))     # nearer to the pose
    for k, p in enumerate(patches):
        s, e = goals[2 * k], goals[2 * k + 1]
        assert s.lane == e.lane == k
        assert s.pose[:2] == pytest.approx(p.a) and e.pose[:2] == pytest.approx(p.b)
        assert ang_eq(s.pose.theta, p.heading) and ang_eq(e.pose.theta, p.heading)
    assert all(in_fence(g, q.pose) for q in goals)


@pytest.mark.parametrize('seed', range(5))
def test_patching_noisy_lanes_closes_holes(seed):
    g = geom()
    rng = random.Random(seed)
    m = CoverageMap(WORLD.arena, COVER['grid_res'])
    for lane in lanes(g):
        e = rng.uniform(-0.05, 0.05)
        m.sweep((lane.a[0], lane.a[1] + e), (lane.b[0], lane.b[1] + e), L, W)
    holes = m.holes(COVER['min_hole_area'])
    assert holes
    patches, goals = patch_goals(holes, Pose2(2.9, 2.9, 0.0), g)
    assert all(in_fence(g, q.pose) for q in goals)
    sweep_patches(m, patches)
    assert m.holes(COVER['min_hole_area']) == []
