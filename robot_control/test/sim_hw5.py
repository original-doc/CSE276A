"""HW5 closed loop in simulation: CoverSession + SimRover in the 3 x 3 m arena, 12 tags outside.

measured_noise() = HW3 run errors (as sim_hw4) with the HW5 view range (max_dist 3.5 m).
real_calib() = the robot's calibration (study_wood2_hw2_ext: one drive level, cmd 0.3), so
level choice and step times are those of the robot (make_calib has a slow fine drive level).
"""
import math
import os
from dataclasses import dataclass

import numpy as np
import yaml
from sim_hw3 import SimClock
from sim_rover import SimNoise, SimRover

from robot_control.cover_run import CoverOptions, CoverSession
from robot_control.ol_model import Calibration
from robot_control.world import parse_world

HERE = os.path.dirname(__file__)
NAV_YAML = os.path.join(HERE, '..', 'config', 'hw5', 'nav.yaml')
WORLD_YAML = os.path.join(HERE, '..', 'config', 'hw5', 'world.yaml')
CALIB_YAML = os.path.join(HERE, '..', 'config', 'open_loop', 'study_wood2_hw2_ext.yaml')


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def real_calib():
    return Calibration.load(CALIB_YAML)


def measured_noise(max_dist=None):
    cfg = load_yaml(NAV_YAML)
    o = cfg['ekf']['obs']
    # drive_scale: robot run 11-30 (gain 1.2 drove ~0.9 of plan); HW3 said 1.2
    return SimNoise(drive_scale=1.08, drift=math.radians(5.0), spin_scale=0.86,
                    obs_xy=o['a'], obs_xy_b=o['b'], obs_psi=math.radians(o['c_deg']),
                    obs_psi_e=math.radians(o['e_deg']),
                    max_dist=max_dist or cfg['look']['max_dist'])


@dataclass
class Hw5Outcome:
    seed: int
    summary: object         # CoverSummary
    trail: list             # true Pose2 after every step
    center_in_arena: bool   # true robot center never left [0, 3]^2
    tag_margin: float       # min true body distance to the tag lines (m)
    lateral: list           # true distance to the lane line, sampled on each lane (m)


def corners(p, length, width):
    c, s = math.cos(p.theta), math.sin(p.theta)
    return [(p.x + c * u - s * v, p.y + s * u + c * v)
            for u in (-length / 2, length / 2) for v in (-width / 2, width / 2)]


def line_margin(pt, world):
    """Distance from pt to the square of tag lines (negative = beyond it)."""
    a, d = world.arena, world.tag_offset
    return min(pt[0] - a.x0 + d, a.x1 + d - pt[0], pt[1] - a.y0 + d, a.y1 + d - pt[1])


def true_tag_margin(rover, world):
    """Body to tag lines over the true trail: corners after drives, the r_robot disc on spins."""
    r = world.robot
    best = min(line_margin(q, world) for q in corners(rover.trail[0], r.length, r.width))
    for step, p in zip(rover.steps, rover.trail[1:]):
        if step.kind == 'spin':
            m = line_margin((p.x, p.y), world) - world.r_robot
        else:
            m = min(line_margin(q, world) for q in corners(p, r.length, r.width))
        best = min(best, m)
    return best


def lane_lateral(rover, plan):
    """True |offset| from the lane line after every drive along a lane (heading within 20 deg)."""
    lane_ys = sorted(lane[2] for lane in plan['lanes'])
    out = []
    for step, p in zip(rover.steps, rover.trail[1:]):
        if step.kind != 'drive' or abs(math.sin(p.theta)) > math.sin(math.radians(20)):
            continue
        out.append(min(abs(p.y - y) for y in lane_ys))
    return out


def run_hw5(tmp_path, seed, noise=None, cfg=None, log_root=None, opts=None):
    cfg = cfg or load_yaml(NAV_YAML)
    world_data = load_yaml(WORLD_YAML)
    world = parse_world(world_data)
    rover = SimRover(world.landmarks, world.start, np.random.default_rng(seed),
                     noise or measured_noise())
    clock = SimClock()

    def look():
        clock.t += 1.0
        return rover.look()

    def execute(step):
        t0 = clock.t
        clock.t += step.T
        rover.execute(step)
        return t0, clock.t

    session = CoverSession(cfg, world_data, real_calib(), look, execute,
                           str(log_root or tmp_path / 'logs'), opts or CoverOptions(countdown_s=0),
                           run_config={'sim': {'seed': seed}}, true_pose=lambda: rover.true,
                           sleep=lambda s: None, out=lambda s: None, clock=clock)
    summary = session.run()
    a = world.arena
    in_arena = all(a.x0 <= p.x <= a.x1 and a.y0 <= p.y <= a.y1 for p in rover.trail)
    plan = load_yaml(os.path.join(summary.run_dir, 'plan.yaml'))
    return Hw5Outcome(seed, summary, rover.trail, in_arena, true_tag_margin(rover, world),
                      lane_lateral(rover, plan))
