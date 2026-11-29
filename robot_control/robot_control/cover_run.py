"""HW5 run loop: boustrophedon coverage with a subsumption layer (no ROS).

CoverSession is everything hw5_cover does except ROS. Every step:
look -> EKF update -> coverage map (last drive) -> arbitrate -> fence_filter -> act.
look / execute / sleep / clock are injected (the simulation uses the same class).
"""
import math
import os
import time
from collections import Counter
from dataclasses import dataclass

import numpy as np

from robot_control.behaviors import build_layers, CoverState, Ctx, fence_filter, inside
from robot_control.coverage import geom_from, lane_goals, lane_positions, lanes
from robot_control.coverage_map import CoverageMap
from robot_control.ekf import noise_from_config, sigmas
from robot_control.estimator import LocalizationEstimator
from robot_control.nav_log import CoverLog, CsvNavLog, new_run_dir, TeeLog, write_yaml
from robot_control.plan_run import ActionCount, fmt_pose
from robot_control.stop_look import NavigationHalt, Navigator, NavLog, params_from_config
from robot_control.world import parse_world


@dataclass(frozen=True)
class CoverOptions:
    countdown_s: int = 3
    dry_looks: int = 3
    max_lanes: int = 0      # 0 = all lanes (E4 short tests: e.g. 3)


@dataclass
class CoverSummary:
    run_dir: str
    stop_reason: str
    steps: int
    elapsed_s: float
    distance: float
    coverage: float
    overlap: float
    coverage_true: float = None
    halted: str = ''


def r4(v):
    return round(float(v), 4)


def plan_record(geom, lane_list, goals):
    """plan.yaml: geometry, lanes and waypoints."""
    vs = lane_positions(geom)
    f = geom.fence_rect
    return {
        'geometry': {
            'axis': geom.axis, 'length': geom.length, 'width': geom.width,
            'edge_overlap': geom.overlap, 'fence': geom.fence,
            'lane_range': [r4(geom.lane_lo), r4(geom.lane_hi)],
            'end_range': [r4(geom.end_lo), r4(geom.end_hi)],
            'fence_rect': [r4(f.x0), r4(f.y0), r4(f.x1), r4(f.y1)],
            'margins': {k: r4(v) for k, v in geom.margins().items()},
        },
        'n_lanes': len(lane_list),
        'spacing': r4(vs[1] - vs[0]) if len(vs) > 1 else 0.0,
        'lane_length': r4(sum(lane.length for lane in lane_list)),
        'lanes': [[lane.k, r4(lane.a[0]), r4(lane.a[1]), r4(lane.b[0]), r4(lane.b[1])]
                  for lane in lane_list],
        'waypoints': [[g.kind, g.lane, r4(g.pose.x), r4(g.pose.y),
                       round(math.degrees(g.pose.theta), 2)] for g in goals],
        'patches': [],
    }


def patch_record(entry):
    """One Patch round (Patch.history entry) -> yaml-friendly dict."""
    return {
        't': round(entry['t'], 2), 'step': entry['step'], 'round': entry['round'],
        'coverage': r4(entry['coverage']),
        'holes': [{'area': r4(h.area), 'centroid': [r4(c) for c in h.centroid],
                   'bbox': [r4(v) for v in h.bbox]} for h in entry['holes']],
        'segments': [[r4(p.a[0]), r4(p.a[1]), r4(p.b[0]), r4(p.b[1])]
                     for p in entry['patches']],
    }


class CoverSession:
    """look() -> (accepted, rejected); execute(step) -> timing.

    true_pose() (simulation only) -> true Pose2, for a second, true coverage map.
    """

    def __init__(self, cfg, world_data, calib, look, execute, log_root, opts=CoverOptions(),
                 extra_logs=(), run_config=None, true_pose=None, sleep=time.sleep,
                 out=print, clock=time.monotonic):
        self.cfg = cfg
        self.cover_cfg = dict(cfg['cover'])
        if opts.max_lanes > 0:
            self.cover_cfg['patch_rounds'] = 0      # short test: stop after the lanes
        self.world_data = world_data
        self.world = parse_world(world_data)
        self.geom = geom_from(self.world, self.cover_cfg)
        self.lanes = lanes(self.geom)
        if opts.max_lanes > 0:
            self.lanes = self.lanes[:opts.max_lanes]
        self.goals = lane_goals(self.lanes, float(self.cover_cfg['wp_spacing']))
        self.calib = calib
        self.params = params_from_config(cfg)
        self.noise = noise_from_config(cfg['ekf'])
        self.look = look
        self.execute = execute
        self.log_root = log_root
        self.opts = opts
        self.extra_logs = list(extra_logs)
        self.run_config = run_config or {}
        self.true_pose = true_pose
        self.sleep = sleep
        self.out = out
        self.clock = clock
        self.run_dir = None
        self.console = None
        self.nav = None

    # ---------- setup ----------

    def new_estimator(self):
        return LocalizationEstimator(self.world.landmarks, self.world.start, self.noise)

    def new_map(self, pose):
        """Coverage map with the body at the start pose."""
        m = CoverageMap(self.world.arena, float(self.cover_cfg['grid_res']))
        r = self.world.robot
        m.sweep((pose.x, pose.y), (pose.x, pose.y), r.length, r.width, pose.theta)
        return m

    def layers(self, est, cmap):
        self.ctx = Ctx(self.params, self.calib, tuple(est.landmarks()), self.geom)
        return build_layers(self.ctx, self.cover_cfg, self.cfg['behaviors'], self.goals, cmap)

    def say(self, text):
        self.out(text)
        if self.console is not None:
            self.console.write(text + '\n')
            self.console.flush()

    def print_plan(self):
        m = self.geom.margins()
        self.say(f'=== {len(self.lanes)} lanes along {self.geom.axis}, '
                 f'{sum(lane.length for lane in self.lanes):.2f} m, {len(self.goals)} '
                 f'waypoints; margins {", ".join(f"{k} {v:.3f}" for k, v in m.items())}')

    # ---------- full run ----------

    def run(self):
        """Cover the arena; logs in <log_root>/run_<time>/. Returns a CoverSummary."""
        self.run_dir = new_run_dir(self.log_root)
        os.makedirs(self.run_dir)
        write_yaml(os.path.join(self.run_dir, 'config.yaml'),
                   {**self.run_config, 'max_lanes': self.opts.max_lanes,
                    'world': self.world_data, 'nav': self.cfg})
        self.console = open(os.path.join(self.run_dir, 'console.txt'), 'w')
        try:
            self.say(f'log: {self.run_dir}')
            return self.cover()
        except KeyboardInterrupt:
            self.say('Aborted (Ctrl-C).')
            raise
        finally:
            self.console.close()
            self.console = None

    def write_plan(self, patch):
        self.record['patches'] = [patch_record(e) for e in patch.history]
        write_yaml(os.path.join(self.run_dir, 'plan.yaml'), self.record)

    def cover(self):
        self.print_plan()
        est = self.new_estimator()
        cmap = self.new_map(self.world.start)
        true_map = self.new_map(self.true_pose()) if self.true_pose else None
        arb = self.layers(est, cmap)
        patch = arb.layers[-1]
        self.record = plan_record(self.geom, self.lanes, self.goals)
        self.write_plan(patch)

        csv_log = CsvNavLog(self.run_dir, self.world.start, sigmas(est.pose_cov()), self.clock)
        cover_log = CoverLog(self.run_dir)
        count = ActionCount()
        self.nav = Navigator(est, self.calib, self.params, self.look, self.execute,
                             TeeLog(csv_log, count, *self.extra_logs))
        self.countdown(self.opts.countdown_s)
        self.t0 = self.clock()
        loop = CoverLoop(self, est, cmap, true_map, arb, cover_log)
        try:
            loop.run()
        finally:
            csv_log.close()
            cover_log.close()
        summary = loop.summary(self.run_dir, self.clock() - self.t0)
        self.write_outputs(summary, loop, dict(count.counts), est)
        return summary

    def write_outputs(self, s, loop, counts, est):
        data = {'counts': loop.cmap.counts}
        if loop.true_map is not None:
            data['counts_true'] = loop.true_map.counts
        np.savez(os.path.join(self.run_dir, 'coverage.npz'), res=loop.cmap.res, **data)
        p = est.pose()
        sx, sy, st = sigmas(est.pose_cov())
        patch = loop.arb.layers[-1]
        out = {
            'stop_reason': s.stop_reason, 'halted': s.halted, 'steps': s.steps,
            'elapsed_s': round(s.elapsed_s, 2), 'distance': round(s.distance, 3),
            'counts': {k: int(counts.get(k, 0)) for k in ('drive', 'spin', 'look')},
            'behaviors': dict(loop.behaviors),
            'coverage': r4(s.coverage), 'overlap': r4(s.overlap),
            'coverage_before_patch': (None if loop.before_patch is None
                                      else r4(loop.before_patch)),
            'patch_rounds': patch.rounds,
            'outside_fence_steps': loop.outside_fence,
            'final_estimate': {'x': r4(p.x), 'y': r4(p.y),
                               'theta_deg': round(math.degrees(p.theta), 2),
                               'sigma': [r4(sx), r4(sy), round(math.degrees(st), 2)]},
        }
        if s.coverage_true is not None:
            out['coverage_true'] = r4(s.coverage_true)
        write_yaml(os.path.join(self.run_dir, 'summary.yaml'), out)
        self.say(f'=== {s.stop_reason} after {s.steps} steps, {s.elapsed_s:.1f} s, '
                 f'{s.distance:.2f} m: coverage {100 * s.coverage:.1f} % '
                 f'(overlap {100 * s.overlap:.1f} %); {counts.get("drive", 0)} drives, '
                 f'{counts.get("spin", 0)} spins, {counts.get("look", 0)} looks; '
                 f'behaviors {dict(loop.behaviors)}; log {self.run_dir}')

    def countdown(self, seconds):
        for i in range(seconds, 0, -1):
            self.say(f'starting in {i}...')
            self.sleep(1.0)

    # ---------- dry run ----------

    def dry_run(self):
        """Never moves: look a few times, print the estimate and what the arbiter would do."""
        self.print_plan()
        est = self.new_estimator()
        cmap = self.new_map(self.world.start)
        nav = Navigator(est, self.calib, self.params, self.look, self.execute, NavLog())
        out = []
        for k in range(1, self.opts.dry_looks + 1):
            arb = self.layers(est, cmap)     # fresh layers: the robot does not move
            ids = nav.update_from_look(k)
            sig = sigmas(est.pose_cov())
            state = CoverState(est.pose(), sig, ids, cmap.fraction(), 0.0, k)
            ex = self.cover_cfg['exec']
            p = fence_filter(state.pose, arb.decide(state), self.ctx,
                             float(ex['guard_overshoot']),
                             float(self.cfg['behaviors']['fence']['recover_in']),
                             math.radians(float(ex.get('guard_angle_deg', 0.0))))
            out.append(p)
            self.say(f'estimate {fmt_pose(state.pose)} sigma ({sig[0]:.3f}, {sig[1]:.3f}, '
                     f'{math.degrees(sig[2]):.1f} deg), tags {ids} -> {p.behavior}: '
                     f'{p.move} {p.note}')
        return out


class CoverLoop:
    """State of one run's step loop (kept out of CoverSession to keep it small)."""

    def __init__(self, sess, est, cmap, true_map, arb, log):
        self.s = sess
        self.est = est
        self.cmap = cmap
        self.true_map = true_map
        self.arb = arb
        self.log = log
        c = sess.cover_cfg
        self.overshoot = float(c['exec']['guard_overshoot'])
        self.recover_in = float(sess.cfg['behaviors']['fence']['recover_in'])
        self.guard_angle = math.radians(float(c['exec'].get('guard_angle_deg', 0.0)))
        self.max_steps = int(c['max_steps'])
        self.behaviors = Counter()
        self.distance = 0.0
        self.step = 0
        self.stop_reason = 'max_steps'
        self.halted = ''
        self.before_patch = None
        self.outside_fence = 0
        self.pending = None       # (estimate, true pose) before the last drive

    def now(self):
        return self.s.clock() - self.s.t0

    def run(self):
        nav = self.s.nav
        try:
            for self.step in range(1, self.max_steps + 1):
                ids = nav.update_from_look(self.step)
                self.sweep_last_drive()
                if not self.decide_and_act(ids):
                    return
        except NavigationHalt as e:
            self.stop_reason, self.halted = 'halt', str(e)
            self.s.say(f'HALT: {e}')
        self.sweep_last_drive()

    def sweep_last_drive(self):
        if self.pending is None:
            return
        (a, ta), b = self.pending, self.est.pose()
        r = self.s.world.robot
        new = self.cmap.sweep((a.x, a.y), (b.x, b.y), r.length, r.width, a.theta, True)
        if self.true_map is not None:
            tb = self.s.true_pose()
            self.true_map.sweep((ta.x, ta.y), (tb.x, tb.y), r.length, r.width, ta.theta, True)
        self.log.on_coverage(self.now(), self.step, self.distance, self.cmap, new,
                             self.true_map)
        self.pending = None

    def decide_and_act(self, ids):
        """One arbitration and one move. False = stop."""
        pose = self.est.pose()
        state = CoverState(pose, sigmas(self.est.pose_cov()), ids, self.cmap.fraction(),
                           self.now(), self.step)
        if not inside((pose.x, pose.y), self.s.geom.fence_rect):
            self.outside_fence += 1
        p = self.arb.decide(state)
        if p.move is not None:
            p = fence_filter(pose, p, self.s.ctx, self.overshoot, self.recover_in,
                             self.guard_angle)
        patch = self.arb.layers[-1]
        if len(patch.history) != len(self.s.record['patches']):
            self.s.write_plan(patch)
        if patch.history and self.before_patch is None:
            self.before_patch = patch.history[0]['coverage']
        self.behaviors[p.behavior] += 1
        self.log.on_decision(state.elapsed_s, state, p)
        self.s.say(f'[{self.step}] {p.behavior}: {p.move} {p.note} | est {fmt_pose(pose)} '
                   f'cov {100 * state.coverage:.1f} % tags {ids}')
        if p.move is None:
            self.stop_reason = p.note if p.behavior == 'stop' else f'{p.behavior}: no move'
            return False
        before = (pose, self.s.true_pose() if self.s.true_pose else None)
        step = self.s.nav.act(self.step, p.move)
        if step is None:
            self.stop_reason = f'no calibrated level for {p.move}'
            return False
        if step.kind == 'drive':
            self.distance += step.amount * self.s.params.drive_gain
            self.pending = before
        return True

    def summary(self, run_dir, elapsed):
        t = self.true_map.fraction() if self.true_map is not None else None
        return CoverSummary(run_dir, self.stop_reason, self.step, elapsed, self.distance,
                            self.cmap.fraction(), self.cmap.overlap(), t, self.halted)
