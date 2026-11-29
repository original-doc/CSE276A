import math
import os

import pytest
import yaml

from robot_control.se2 import wrap_angle
from robot_control.stop_look import params_from_config
from robot_control.world import load_world

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
WORLD5 = os.path.join(CONFIG, 'hw5', 'world.yaml')
WORLD4 = os.path.join(CONFIG, 'hw4', 'world.yaml')

# spec 2.2: id -> (x, y, yaw_deg)
TAGS = {
    0: (0.5, -0.15, 90), 1: (1.5, -0.15, 90), 2: (2.5, -0.15, 90),
    3: (3.15, 0.5, 180), 4: (3.15, 1.5, 180), 5: (3.15, 2.5, 180),
    6: (2.5, 3.15, -90), 7: (1.5, 3.15, -90), 8: (0.5, 3.15, -90),
    9: (-0.15, 2.5, 0), 10: (-0.15, 1.5, 0), 11: (-0.15, 0.5, 0),
}


def load_yaml(*parts):
    with open(os.path.join(CONFIG, *parts)) as f:
        return yaml.safe_load(f)


def test_hw5_world_tags():
    w = load_world(WORLD5)
    assert w.landmarks.ids() == list(range(12))
    for tid, (x, y, yaw) in TAGS.items():
        lm = w.landmarks.get(tid)
        assert (lm.x, lm.y) == pytest.approx((x, y))
        assert wrap_angle(lm.yaw - math.radians(yaw)) == pytest.approx(0.0, abs=1e-9)


def test_hw5_tags_face_into_arena_at_offset():
    w = load_world(WORLD5)
    a = w.arena
    for lm in w.landmarks.landmarks.values():
        out = max(a.x0 - lm.x, lm.x - a.x1, a.y0 - lm.y, lm.y - a.y1)
        assert out == pytest.approx(w.tag_offset)
        ahead = (lm.x + math.cos(lm.yaw), lm.y + math.sin(lm.yaw))
        assert math.dist(ahead, (a.cx, a.cy)) < math.dist((lm.x, lm.y), (a.cx, a.cy))


def test_hw5_world_fields():
    w = load_world(WORLD5)
    assert w.goal is None
    assert w.obstacles == []
    assert w.tag_offset == pytest.approx(0.15)
    assert (w.arena.x0, w.arena.y0, w.arena.x1, w.arena.y1) == pytest.approx((0, 0, 3, 3))
    assert (w.start.x, w.start.y, w.start.theta) == pytest.approx((0.097, 0.084, 0.0))
    assert (w.robot.length, w.robot.width) == pytest.approx((0.194, 0.168))
    assert w.landmarks.tag_size == pytest.approx(0.156)


def test_hw4_world_still_loads():
    w = load_world(WORLD4)
    assert w.goal == (2.5, 0.5)
    assert w.tag_offset == 0.0
    assert len(w.obstacles) == 1


def test_hw5_nav_config():
    cfg = load_yaml('hw5', 'nav.yaml')
    assert cfg['look']['max_dist'] == pytest.approx(3.5)
    assert cfg['control']['undershoot_c'] == pytest.approx(0.03)
    assert not {'plan', 'exec', 'fast'} & set(cfg)
    c = cfg['cover']
    assert c['edge_overlap'] == 0.0 and c['fence'] == pytest.approx(0.03)
    assert c['target'] == pytest.approx(0.95) and c['time_limit_s'] == 1500
    assert set(cfg['behaviors']) == {'localize', 'fence'}
    assert params_from_config(cfg).view_dist == pytest.approx(3.5)


def test_hw5_apriltag_ids_match_detector():
    tags = load_yaml('hw5', 'apriltag.yaml')['/**']['ros__parameters']['tag']
    nav = load_yaml('hw5', 'nav.yaml')
    assert tags['ids'] == nav['detector_ids'] == list(range(12))
    assert len(tags['frames']) == len(tags['sizes']) == 12
