import dataclasses
import math
import os

import pytest
import yaml

from robot_control.coverage import geom_from, lane_goals, lane_positions, lanes
from robot_control.se2 import wrap_angle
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
