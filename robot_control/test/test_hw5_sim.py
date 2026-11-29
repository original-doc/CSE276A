import dataclasses

import pytest
from sim_hw5 import load_yaml, measured_noise, NAV_YAML, run_hw5, WORLD_YAML

from robot_control.world import parse_world

WORLD = parse_world(load_yaml(WORLD_YAML))
NAV = load_yaml(NAV_YAML)
SEEDS = range(10)
TRUE_TARGET = 0.95      # the PDF's goal, on the true map


@pytest.fixture(scope='module')
def outcomes(tmp_path_factory):
    return [run_hw5(tmp_path_factory.mktemp(f's{s}'), s) for s in SEEDS]


@pytest.fixture(scope='module')
def no_overshoot(tmp_path_factory):
    """drive_gain 1.2 is wrong: the robot drives exactly what it is told."""
    noise = dataclasses.replace(measured_noise(), drive_scale=1.0)
    return [run_hw5(tmp_path_factory.mktemp(f'n{s}'), s, noise=noise) for s in range(5)]


def test_true_coverage_reaches_target(outcomes):
    for o in outcomes:
        s = o.summary
        assert s.halted == '' and s.stop_reason == 'target', (o.seed, s.stop_reason, s.halted)
        assert s.coverage_true >= TRUE_TARGET, (o.seed, s.coverage_true)


def test_stays_inside_and_clear_of_tags(outcomes):
    for o in outcomes:
        assert o.center_in_arena, o.seed
        assert o.tag_margin > 0.0, (o.seed, o.tag_margin)


def test_within_time_limit(outcomes):
    for o in outcomes:
        assert o.summary.elapsed_s < NAV['cover']['time_limit_s'], (o.seed, o.summary.elapsed_s)


def test_lanes_stay_near_their_lines(outcomes):
    for o in outcomes:
        assert max(o.lateral) < 0.15, (o.seed, max(o.lateral))
        assert sum(o.lateral) / len(o.lateral) < 0.05


def test_safe_when_drive_gain_is_wrong(no_overshoot):
    for o in no_overshoot:
        s = o.summary
        assert s.halted == '' and o.center_in_arena and o.tag_margin > 0.0, o.seed
        assert s.coverage_true >= TRUE_TARGET and s.elapsed_s < NAV['cover']['time_limit_s']
