import math
import os

import pytest
import yaml

from robot_control.coverage import geom_from, lane_positions, lanes
from robot_control.coverage_map import CoverageMap
from robot_control.world import load_world

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'hw5')
WORLD = load_world(os.path.join(CONFIG, 'world.yaml'))
with open(os.path.join(CONFIG, 'nav.yaml')) as f:
    COVER = yaml.safe_load(f)['cover']
GEOM = geom_from(WORLD, COVER)
L, W = WORLD.robot.length, WORLD.robot.width
RES = COVER['grid_res']


def new_map():
    return CoverageMap(WORLD.arena, RES)


def area(m):
    return m.fraction() * WORLD.arena.w * WORLD.arena.h


def assert_rect_area(got, d):
    lo = (d + L - 2 * RES) * (W - 2 * RES)
    hi = (d + L + 2 * RES) * (W + 2 * RES)
    assert lo <= got <= hi, (got, (d + L) * W)


def test_grid_shape():
    m = new_map()
    assert m.counts.shape == (150, 150)
    assert m.center(0, 0) == pytest.approx((0.01, 0.01))
    assert m.fraction() == 0.0 and m.overlap() == 0.0


@pytest.mark.parametrize('a, b', [((0.5, 1.0), (1.5, 1.0)),     # along x
                                  ((1.0, 0.5), (1.0, 2.0)),     # along y
                                  ((0.6, 0.6), (2.0, 1.8))])    # diagonal
def test_single_sweep_area(a, b):
    m = new_map()
    m.sweep(a, b, L, W)
    assert_rect_area(area(m), math.dist(a, b))
    assert m.counts.max() == 1


def test_point_sweep_is_body():
    m = new_map()
    m.sweep((1.5, 1.5), (1.5, 1.5), L, W, heading=math.pi / 2)
    assert_rect_area(area(m), 0.0)
    ii, jj = m.counts.nonzero()
    x_span = (ii.max() - ii.min() + 1) * RES
    y_span = (jj.max() - jj.min() + 1) * RES
    assert x_span < y_span          # body turned 90 deg: width along x


def test_repeat_sweep_counts_but_not_coverage():
    m = new_map()
    first = m.sweep((0.5, 1.0), (1.5, 1.0), L, W)
    frac = m.fraction()
    again = m.sweep((0.5, 1.0), (1.5, 1.0), L, W)
    assert first > 0 and again == 0
    assert m.fraction() == frac
    assert m.counts.max() == 2
    assert m.overlap() == pytest.approx(1.0)


def test_sweep_clipped_to_arena():
    m = new_map()
    m.sweep((0.0, 0.0), (0.0, 0.0), L, W)      # 3/4 of the body is outside
    assert area(m) == pytest.approx(L * W / 4, abs=4 * RES * (L + W) / 2)
    before = m.counts.copy()
    assert m.sweep((-1.0, -1.0), (-0.5, -1.0), L, W) == 0   # all outside
    assert (m.counts == before).all()


def test_ideal_lanes_cover_everything():
    m = new_map()
    for lane in lanes(GEOM):
        m.sweep(lane.a, lane.b, L, W)
    assert m.fraction() == 1.0
    assert m.holes() == []
    assert 0.0 < m.overlap() < 0.5      # neighbor lanes overlap by w - s


def test_skipped_lane_leaves_one_hole():
    m = new_map()
    ls = lanes(GEOM)
    for lane in ls[:5] + ls[6:]:
        m.sweep(lane.a, lane.b, L, W)
    vs = lane_positions(GEOM)
    gap = (vs[6] - W / 2) - (vs[4] + W / 2)     # 2 s - w
    hs = m.holes()
    assert len(hs) == 1
    h = hs[0]
    assert h.area == pytest.approx(gap * 3.0, abs=2 * RES * 3.0)
    assert h.centroid == pytest.approx((1.5, vs[5]), abs=RES)
    assert (h.bbox[0], h.bbox[2]) == pytest.approx((0.0, 3.0))
    assert h.bbox[1] <= vs[4] + W / 2 + RES and h.bbox[3] >= vs[6] - W / 2 - RES


def test_holes_area_centroid_and_min_area():
    m = new_map()
    m.counts[:] = 1
    m.counts[10:20, 30:35] = 0          # 10 x 5 cells = 0.02 m^2
    m.counts[100:103, 100:103] = 0      # 3 x 3 cells = 0.0036 m^2
    m.counts[50, 50] = 0                # diagonal neighbors: two separate holes
    m.counts[51, 51] = 0
    hs = m.holes(0.0)
    assert len(hs) == 4
    hs = m.holes(COVER['min_hole_area'])
    assert len(hs) == 1
    h = hs[0]
    assert h.area == pytest.approx(0.02)
    assert len(h.cells) == 50
    assert h.centroid == pytest.approx((0.30, 0.65))
    assert h.bbox == pytest.approx((0.20, 0.60, 0.40, 0.70))


def test_start_once_does_not_double_count_joints():
    a, b, c = (0.5, 1.0), (1.2, 1.0), (1.9, 1.0)
    m = new_map()
    m.sweep(a, a, L, W)                         # body at the start
    m.sweep(a, b, L, W, start_once=True)
    m.sweep(b, c, L, W, start_once=True)
    assert m.counts.max() == 1 and m.overlap() == 0.0
    whole = new_map()
    whole.sweep(a, c, L, W)
    assert m.fraction() == whole.fraction()      # coverage is unchanged
    old = new_map()
    old.sweep(a, b, L, W)
    old.sweep(b, c, L, W)
    assert old.overlap() > 0.1                  # the joint counted twice


def test_start_once_marks_turned_body():
    m = new_map()
    m.sweep((1.5, 1.5), (1.5, 2.0), L, W, heading=math.pi / 2, start_once=True)
    full = new_map()
    full.sweep((1.5, 1.5), (1.5, 2.0), L, W)
    assert (m.counts > 0).sum() == (full.counts > 0).sum()   # start body still covered
    assert m.counts.max() == 1
