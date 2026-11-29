import csv
import os

import numpy as np
import pytest
import yaml
from sim_hw3 import SimClock
from sim_rover import make_calib, SimNoise, SimRover

from robot_control.cover_run import CoverOptions, CoverSession
from robot_control.se2 import Pose2
from robot_control.world import parse_world

HERE = os.path.dirname(__file__)


def load(name):
    with open(os.path.join(HERE, '..', 'config', 'hw5', name)) as f:
        return yaml.safe_load(f)


CFG, WORLD_DATA = load('nav.yaml'), load('world.yaml')
WORLD = parse_world(WORLD_DATA)
# drive_gain is exact for the ideal rover
IDEAL = SimNoise(drive_scale=CFG['control']['drive_gain'], drive_sigma=0.0, drift=0.0,
                 spin_scale=1.0, spin_sigma=0.0,
                 obs_xy=0.0, obs_psi=0.0, max_dist=3.5)
FILES = ['config.yaml', 'plan.yaml', 'trajectory.csv', 'steps.csv', 'observations.csv',
         'behaviors.csv', 'coverage.csv', 'coverage.npz', 'summary.yaml', 'console.txt']


def with_cover(**over):
    return {**CFG, 'cover': {**CFG['cover'], **over}}


class Rig:
    """Ideal sim rover + fake clock / sleep / print for a CoverSession."""

    def __init__(self, tmp_path, cfg=CFG, opts=CoverOptions(countdown_s=1), start=None,
                 noise=IDEAL):
        self.rover = SimRover(WORLD.landmarks, start or WORLD.start,
                              np.random.default_rng(0), noise)
        self.clock, self.lines, self.executed = SimClock(), [], []
        self.session = CoverSession(
            cfg, WORLD_DATA, make_calib(tmp_path), self.look, self.execute,
            str(tmp_path / 'logs'), opts, run_config={'floor': 'sim'},
            true_pose=lambda: self.rover.true, sleep=self.sleep, out=self.lines.append,
            clock=self.clock)

    def look(self):
        self.clock.t += 1.0
        return self.rover.look()

    def execute(self, step):
        self.executed.append(step)
        t0 = self.clock.t
        self.clock.t += step.T
        self.rover.execute(step)
        return t0, self.clock.t

    def sleep(self, s):
        self.clock.t += s


def read_csv(run_dir, name):
    with open(os.path.join(run_dir, name)) as f:
        return list(csv.DictReader(f))


def read_yaml(run_dir, name):
    with open(os.path.join(run_dir, name)) as f:
        return yaml.safe_load(f)


def in_arena(p):
    return 0.0 <= p.x <= 3.0 and 0.0 <= p.y <= 3.0


@pytest.fixture(scope='module')
def full_run(tmp_path_factory):
    rig = Rig(tmp_path_factory.mktemp('full'), cfg=with_cover(stop_at_target=False))
    return rig, rig.session.run()


def test_ideal_run_covers_all_lanes(full_run):
    rig, s = full_run
    assert s.stop_reason == 'no holes' and s.halted == ''
    assert s.coverage >= 0.99 and s.coverage_true >= 0.99
    assert s.distance == pytest.approx(61.73 + 21 * 0.1349, abs=0.3)   # lanes + lane changes
    assert all(in_arena(p) for p in rig.rover.trail)


def test_logs_complete(full_run):
    _, s = full_run
    for name in FILES:
        assert os.path.exists(os.path.join(s.run_dir, name)), name
    plan = read_yaml(s.run_dir, 'plan.yaml')
    assert plan['n_lanes'] == 22 and len(plan['waypoints']) == 110
    assert plan['geometry']['margins']['worst'] == pytest.approx(0.0517, abs=1e-4)
    summ = read_yaml(s.run_dir, 'summary.yaml')
    assert summ['stop_reason'] == 'no holes' and summ['outside_fence_steps'] == 0
    beh_steps = summ['behaviors']
    assert sum(beh_steps.values()) == s.steps and beh_steps['stop'] == 1
    assert beh_steps['sweep'] > 0.8 * s.steps and beh_steps.get('localize', 0) < 20
    assert summ['counts']['look'] == s.steps
    beh = read_csv(s.run_dir, 'behaviors.csv')
    assert len(beh) == s.steps and beh[-1]['behavior'] == 'stop'
    cov = read_csv(s.run_dir, 'coverage.csv')
    assert len(cov) == summ['counts']['drive']
    fr = [float(r['coverage']) for r in cov]
    assert fr == sorted(fr) and fr[-1] == pytest.approx(s.coverage, abs=1e-4)
    npz = np.load(os.path.join(s.run_dir, 'coverage.npz'))
    assert npz['counts'].shape == npz['counts_true'].shape == (150, 150)
    assert read_yaml(s.run_dir, 'config.yaml')['floor'] == 'sim'


def test_stops_at_target(tmp_path):
    s = Rig(tmp_path).session.run()
    assert s.stop_reason == 'target'
    assert CFG['cover']['target'] <= s.coverage < CFG['cover']['target'] + 0.01


def test_max_lanes(tmp_path):
    rig = Rig(tmp_path, opts=CoverOptions(countdown_s=0, max_lanes=3))
    s = rig.session.run()
    assert s.stop_reason == 'lanes done'
    plan = read_yaml(s.run_dir, 'plan.yaml')
    assert plan['n_lanes'] == 3 and plan['patches'] == []
    assert rig.rover.true.y == pytest.approx(plan['lanes'][2][2], abs=0.06)
    assert s.coverage == pytest.approx(0.438 * 3 / 9, abs=0.01)    # y in [0, 0.438]


def test_time_limit(tmp_path):
    s = Rig(tmp_path, cfg=with_cover(time_limit_s=60)).session.run()
    assert s.stop_reason == 'time'
    assert read_csv(s.run_dir, 'behaviors.csv')[-1]['note'] == 'time'


def test_dry_run_never_moves(tmp_path):
    rig = Rig(tmp_path, opts=CoverOptions(dry_looks=3))
    out = rig.session.dry_run()
    assert rig.executed == []
    assert len(out) == 3
    # first lane hugs the bottom edge: the fence filter shortens the drive (guard angle)
    assert all(p.move.kind == 'drive' and 'sweep' in p.behavior + p.note for p in out)


def test_halt_writes_logs(tmp_path):
    # Truly 1 m from where the estimate starts: every tag is rejected by the gate.
    rig = Rig(tmp_path, start=Pose2(1.1, 1.1, 0.0))
    s = rig.session.run()
    assert s.stop_reason == 'halt' and 'gate' in s.halted
    summ = read_yaml(s.run_dir, 'summary.yaml')
    assert summ['stop_reason'] == 'halt' and 'gate' in summ['halted']
    assert any(line.startswith('HALT') for line in rig.lines)
