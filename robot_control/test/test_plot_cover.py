import csv
import importlib.util
import os
import sys

import numpy as np
import pytest
from sim_hw5 import run_hw5

HW5 = os.path.join(os.path.dirname(__file__), '..', '..', 'HW5')
sys.path.insert(0, HW5)


def load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(HW5, f'{name}.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


pc = load('plot_cover')
ac = load('animate_cover')
RUN_FILES = ['trajectory.png', 'heatmap.png', 'coverage.png', 'behaviors.png', 'report.md']


@pytest.fixture(scope='module')
def sim_run(tmp_path_factory):
    return run_hw5(tmp_path_factory.mktemp('sim'), 0).summary.run_dir


def test_plan_figure(tmp_path):
    (path,) = pc.main(['--out', str(tmp_path)])
    assert path.name == 'plan.png' and path.stat().st_size > 30_000


def test_run_figures(sim_run, tmp_path):
    paths = pc.main(['--run', sim_run, '--out', str(tmp_path)])
    assert [p.name for p in paths] == RUN_FILES
    for p in paths[:-1]:
        assert p.stat().st_size > 20_000, p
    report = (tmp_path / 'report.md').read_text()
    assert 'coverage (truth, simulation)' in report and 'stop reason | target' in report


def test_run_figures_without_truth(sim_run, tmp_path):
    """A robot run has no counts_true and an empty coverage_true column."""
    import shutil
    robot = tmp_path / 'run_robot'
    shutil.copytree(sim_run, robot)
    npz = np.load(robot / 'coverage.npz')
    np.savez(robot / 'coverage.npz', res=npz['res'], counts=npz['counts'])
    rows = list(csv.DictReader(open(robot / 'coverage.csv')))
    with open(robot / 'coverage.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows({**r, 'coverage_true': ''} for r in rows)
    summ = pc.load_yaml(robot / 'summary.yaml')
    summ.pop('coverage_true')
    pc.yaml.safe_dump(summ, open(robot / 'summary.yaml', 'w'))
    paths = pc.plot_run(robot, tmp_path / 'fig')
    assert 'truth' not in (tmp_path / 'fig' / 'report.md').read_text()
    assert len(paths) == len(RUN_FILES)


def test_behavior_stats_add_up(sim_run):
    run = pc.load_run(sim_run)
    stats = pc.behavior_stats(run)
    assert sum(n for n, _ in stats.values()) == len(run['behaviors'])
    total = float(run['behaviors'][-1]['t']) - float(run['behaviors'][0]['t'])
    assert sum(s for _, s in stats.values()) == pytest.approx(total)
    assert stats == {b: v for b, v in stats.items() if b in pc.BEHAVIORS}


def test_replay_rebuilds_the_logged_map(sim_run):
    run = pc.load_run(sim_run)
    counts = ac.replay_counts(run)
    logged = run['counts']
    # same sweeps from the same estimates; only CSV rounding (0.1 mm, 0.01 deg) differs
    assert np.count_nonzero(counts != logged) < 0.002 * counts.size
    assert abs(np.count_nonzero(counts) - np.count_nonzero(logged)) < 0.001 * counts.size
    assert float(run['summary']['coverage']) == pytest.approx(
        np.count_nonzero(counts) / counts.size, abs=1e-3)


def test_frame_steps():
    assert ac.frame_steps(10, 1) == list(range(10))
    assert ac.frame_steps(10, 4) == [0, 4, 8, 9]
    assert ac.frame_steps(9, 4) == [0, 4, 8]


def test_video(sim_run, tmp_path):
    out = ac.main([sim_run, '--every', '60', '--fps', '4', '--dpi', '50',
                   '--out', str(tmp_path / 'replay.gif')])
    assert out.stat().st_size > 10_000
    from PIL import Image
    n = len(pc.load_run(sim_run)['behaviors'])
    assert Image.open(out).n_frames == len(ac.frame_steps(n, 60))
