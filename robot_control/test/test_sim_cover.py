import importlib.util
import math
import os
import sys

import numpy as np
import pytest
from sim_hw5 import load_yaml, NAV_YAML, run_hw5

HW5 = os.path.join(os.path.dirname(__file__), '..', '..', 'HW5')
sys.path.insert(0, HW5)
spec = importlib.util.spec_from_file_location('sim_cover', os.path.join(HW5, 'sim_cover.py'))
mc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mc)

NAV = load_yaml(NAV_YAML)


@pytest.fixture(scope='module')
def outcome(tmp_path_factory):
    return run_hw5(tmp_path_factory.mktemp('mc'), 1)


def test_expected_excess_matches_sampling():
    rng = np.random.default_rng(0)
    x = rng.normal(0.02, 0.05, 400_000)
    assert mc.expected_excess(0.02, 0.05, 0.033) == pytest.approx(
        np.maximum(x - 0.033, 0).mean(), rel=0.02)
    assert mc.expected_excess(0.05, 0.0, 0.033) == pytest.approx(0.017)
    assert mc.expected_excess(0.01, 0.0, 0.033) == 0.0


def test_no_seams_without_lateral_error(outcome):
    run = mc.pc.load_run(outcome.summary.run_dir)
    geom = mc.geom_from(run['world'], NAV['cover'])
    zero = {1: (0.0, 0.0, 10), -1: (0.0, 0.0, 10)}
    assert mc.predicted_seam_area(zero, geom, 22, 2.6) == 0.0
    # +x lanes 3 cm up, -x lanes 3 cm down: the 10 pairs with a -x lane below open by
    # 6 - (w - s) cm; the bottom edge (lane 0, +x) and the top edge (lane 21, -x) by 3 cm
    split = {1: (0.03, 0.0, 10), -1: (-0.03, 0.0, 10)}
    s = (geom.lane_hi - geom.lane_lo) / 21
    gap = 0.06 - (geom.width - s)
    assert mc.predicted_seam_area(split, geom, 22, 2.6) == pytest.approx(
        (10 * gap + 2 * 0.03) * 2.6)


def test_lane_of():
    assert mc.lane_of('pass 5 (#27)') == 5
    assert mc.lane_of('end 12 (#64)') == 12
    assert mc.lane_of('sweep: drive 0.650 -> 0.615') is None


def test_true_map_replay_matches_the_run(outcome):
    run = mc.pc.load_run(outcome.summary.run_dir)
    m = mc.true_map_at(run, outcome.trail, math.inf)
    assert np.array_equal(m.counts, run['counts_true'])


def test_lateral_errors_use_the_swept_lane(outcome):
    run = mc.pc.load_run(outcome.summary.run_dir)
    errors = mc.lateral_errors(run, outcome.trail)
    lanes = {k for k, _, _ in errors}
    assert len(lanes) == run['plan']['n_lanes']
    assert all(d == (1 if k % 2 == 0 else -1) for k, d, _ in errors)
    assert max(abs(e) for *_, e in errors) < 0.25


def test_main_writes_everything(tmp_path):
    rows = mc.main(['--seeds', '3', '--out', str(tmp_path)])
    assert len(rows) == 3
    for name in ('mc_coverage.png', 'mc_safety.png', 'mc_lateral.png'):
        assert (tmp_path / name).stat().st_size > 20_000
    text = (tmp_path / 'montecarlo.md').read_text()
    assert 'theorem 3' in text and 'runs with true coverage >= 95 %' in text
    assert len((tmp_path / 'montecarlo.csv').read_text().splitlines()) == 4
