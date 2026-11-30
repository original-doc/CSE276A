"""HW5 coverage run: boustrophedon lanes + patching, subsumption behaviors, known-map EKF.
Needs perception (hw5 apriltag config) and motor_control (or use hw5_launch.py).

ros2 run robot_control hw5_cover [--ros-args -p dry_run:=true -p max_lanes:=3]

World (arena, tags 0.15 m outside the edges, start) in config/hw5/world.yaml: measure
the tags and the start. Logs go to HW5/logs/run_<time>/; replay them on the Mac with
HW5/plot_cover.py and HW5/animate_cover.py.
"""
import os
import statistics
import time

import yaml

from robot_control import ol_node
from robot_control.cover_run import CoverOptions, CoverSession
from robot_control.hw2_nav import PosePublisher, spin_in_background
from robot_control.ol_model import Calibration, DEFAULT_CALIB_DIR, ModelError
from robot_control.stop_look import NavigationHalt
from robot_control.tag_listener import TagListener
from robot_control.tag_obs import look_window

SRC = '~/ros2_ws/src/CSE276A'
DEFAULT_WORLD = f'{SRC}/robot_control/config/hw5/world.yaml'
DEFAULT_NAV = f'{SRC}/robot_control/config/hw5/nav.yaml'
DEFAULT_LOG_DIR = f'{SRC}/HW5/logs'


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


class Hw5CoverNode(ol_node.MotorNode):
    def __init__(self):
        super().__init__('hw5_cover')
        self.floor = self.param('floor', 'study_wood2_hw2_ext')
        self.paths = {
            'calib_dir': os.path.expanduser(self.param('calib_dir', DEFAULT_CALIB_DIR)),
            'world': os.path.expanduser(self.param('world', DEFAULT_WORLD)),
            'nav_config': os.path.expanduser(self.param('nav_config', DEFAULT_NAV)),
        }
        self.log_root = os.path.expanduser(self.param('log_dir', DEFAULT_LOG_DIR))
        self.dry_run = bool(self.param('dry_run', False))
        self.z_sign = int(self.param('tag_z_sign', 1))
        self.settle_s = self.float_param('settle_s', 0.5)   # run 11-30: 1.0 too slow
        self.run_ = self.runner(self.settle_s)
        self.opts = CoverOptions(max_lanes=int(self.param('max_lanes', 0)))
        self.cfg = load_yaml(self.paths['nav_config'])
        self.world_data = load_yaml(self.paths['world'])
        self.ids = set(self.cfg['detector_ids'])
        self.calib = Calibration.for_floor(self.paths['calib_dir'], self.floor)
        self.tags = TagListener(self, self.z_sign)
        run_config = {'floor': self.floor, 'tag_z_sign': self.z_sign,
                      'settle_s': self.settle_s, **self.paths}
        self.sess = CoverSession(self.cfg, self.world_data, self.calib, self.look,
                                 self.execute, self.log_root, self.opts, run_config=run_config)
        self.sess.extra_logs.append(PosePublisher(self, 'hw5/pose', 'world'))
        print(f'calibration: {self.calib.path}\nworld: {self.paths["world"]}\n'
              f'nav config: {self.paths["nav_config"]}\nstart: {self.sess.world.start}\n'
              f'max_lanes: {self.opts.max_lanes or "all"}  '
              f'drive_gain: {self.sess.params.drive_gain}')

    def look(self):
        """Stand still for one window (longer when frames are missing); averaged tags."""
        since = self.tags.now()
        accepted, rejected, raw, lat, ext = look_window(
            lambda: self.tags.collect(since), time.sleep, self.ids, self.cfg['look'])
        seen = ', '.join(f'{i}@{o.dist:.2f}m' for i, o in sorted(accepted.items()))
        lat_s = f', latency {statistics.median(lat):.2f} s' if lat else ''
        self.sess.say(f'  look: {len(raw)} frames{lat_s}'
                      + (f', extended x{ext}' if ext else '') + f', tags [{seen}]'
                      + (f', rejected {rejected}' if rejected else ''))
        return accepted, rejected

    def execute(self, step):
        self.sess.say(f'  {step.describe()}')
        _, timing = self.run_.run_step(step.kind, step.dir, step.cmd, step.T)
        return timing

    def run(self):
        if self.dry_run:
            self.sess.dry_run()
            return
        try:
            self.sess.run()
        finally:
            if self.sess.run_dir:
                print(f'log: {self.sess.run_dir}')


def main(args=None):
    ol_node.init(args)
    node, executor = None, None
    try:
        node = Hw5CoverNode()
        executor = spin_in_background(node)
        node.run()
    except NavigationHalt as e:     # dry run only; a run logs its halt and returns
        print(f'HALT: {e}')
    except (ModelError, ValueError, KeyError, OSError) as e:
        print(f'ERROR: {e}')
    except KeyboardInterrupt:
        print('\nAborted.')
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=1.0)
        ol_node.shutdown(node)
    return 0


if __name__ == '__main__':
    main()
