import math

import pytest

from robot_control.landmark_map import Landmark
from robot_control.localize import pose_from_tag, tag_from_pose
from robot_control.se2 import Pose2, to_child, wrap_angle
from robot_control.tag_obs import (
    aggregate, is_usable, look_window, make_obs, needs_more_frames, obs_from_transform,
    summarize,
)


def matrix_to_quat(R):
    """Rotation matrix -> (x, y, z, w); fine for the test rotations used here."""
    w = math.sqrt(max(0.0, 1 + R[0][0] + R[1][1] + R[2][2])) / 2
    if w > 1e-6:
        return ((R[2][1] - R[1][2]) / (4 * w), (R[0][2] - R[2][0]) / (4 * w),
                (R[1][0] - R[0][1]) / (4 * w), w)
    x = math.sqrt(max(0.0, 1 + R[0][0] - R[1][1] - R[2][2])) / 2
    return x, (R[0][1] + R[1][0]) / (4 * x), (R[0][2] + R[2][0]) / (4 * x), 0.0


def fake_transform(robot, lm, z_sign):
    """Translation and quaternion of a vertical tag in base_link, as TF would give."""
    tx, ty = to_child(robot, lm.x, lm.y)
    psi = lm.yaw - robot.theta
    n = (math.cos(psi), math.sin(psi), 0.0)
    z = [z_sign * v for v in n]
    y = (0.0, 0.0, z_sign * 1.0)
    x = (y[1] * z[2] - y[2] * z[1], y[2] * z[0] - y[0] * z[2], y[0] * z[1] - y[1] * z[0])
    R = [[x[i], y[i], z[i]] for i in range(3)]
    return (tx, ty, 0.0), matrix_to_quat(R)


TAG0 = Landmark(0, 1.5, 0.0, math.pi)


@pytest.mark.parametrize('z_sign', [1, -1])
def test_obs_from_transform_face_on(z_sign):
    t, q = fake_transform(Pose2(1.0, 0.0, 0.0), TAG0, z_sign)    # robot at WP1
    o = obs_from_transform(0, 5.0, t, q, z_sign)
    assert (o.x, o.y) == pytest.approx((0.5, 0.0))
    assert abs(wrap_angle(o.psi - math.pi)) < 1e-9        # normal points back at robot
    assert o.dist == pytest.approx(0.5)
    assert o.oblique == pytest.approx(0.0, abs=1e-9)


def test_wrong_z_sign_flips_normal():
    t, q = fake_transform(Pose2(1.0, 0.0, 0.0), TAG0, 1)
    o = obs_from_transform(0, 0.0, t, q, -1)
    assert o.psi == pytest.approx(0.0, abs=1e-9)
    assert o.oblique == pytest.approx(math.pi)


def test_oblique_angle():
    # tag 1 m ahead, normal pointing 45° off the line back to the robot
    o = make_obs(0, 0.0, 1.0, 0.0, math.radians(135))
    assert math.degrees(o.oblique) == pytest.approx(45.0)


def test_is_usable():
    assert is_usable(make_obs(0, 0, 1.0, 0.0, math.pi))
    assert not is_usable(make_obs(0, 0, 0.2, 0.0, math.pi))           # too close
    assert not is_usable(make_obs(0, 0, 3.5, 0.0, math.pi))           # too far
    assert not is_usable(make_obs(0, 0, 1.0, 0.0, math.radians(110)))  # 70° oblique


def test_summarize_median_and_seam():
    frames = [make_obs(1, t, 1.0 + d, 0.0, math.radians(a))
              for t, d, a in ((1, 0.0, 179), (2, 0.004, -179), (3, -0.004, 180), (4, 0.001, 179))]
    o, reason = summarize(frames)
    assert reason is None
    assert o.x == pytest.approx(1.0005)
    assert abs(wrap_angle(o.psi - math.pi)) < math.radians(0.6)
    assert (o.count, o.stamp) == (4, 4)


def test_summarize_rejects():
    few = [make_obs(1, 0, 1.0, 0.0, math.pi)] * 2
    assert summarize(few)[0] is None
    shaky = [make_obs(1, 0, 1.0 + d, 0.0, math.pi) for d in (0.0, 0.08, -0.08)]
    o, reason = summarize(shaky)
    assert o is None and 'unstable' in reason


def test_aggregate_splits_ids():
    frames = [make_obs(0, t, 1.0, 0.0, math.pi) for t in range(4)]
    frames += [make_obs(2, 0, 2.0, 0.0, math.pi)]
    accepted, rejected = aggregate(frames)
    assert list(accepted) == [0]
    assert list(rejected) == [2]


LOOK = {'window_s': 1.0, 'min_count': 3, 'max_spread': 0.02, 'min_dist': 0.25,
        'max_dist': 3.5, 'max_oblique_deg': 60.0, 'extend_s': 0.5, 'max_extends': 1,
        'want_tags': 2}


def frames(tag_id, n, t0=0):
    return [make_obs(tag_id, t0 + t, 1.0, 0.0, math.pi) for t in range(n)]


def test_needs_more_frames():
    acc, rej = aggregate(frames(0, 4) + frames(1, 2))
    assert needs_more_frames(frames(0, 4), acc, rej, 2)        # tag 1 short of frames
    assert not needs_more_frames(frames(0, 4), acc, rej, 1)    # one tag is enough
    assert needs_more_frames([], {}, {}, 2)                    # nothing came in
    assert not needs_more_frames(frames(0, 4), acc, {}, 2)     # nothing missing
    assert not needs_more_frames([], {}, {}, 0)


class FakeTags:
    """Frames arrive over time: collect() returns those in by the time waited so far."""

    def __init__(self, arrivals):
        self.arrivals, self.t, self.waits = arrivals, 0.0, []

    def wait(self, s):
        self.waits.append(s)
        self.t += s

    def collect(self):
        return [o for at, o in self.arrivals if at <= self.t], [0.3]


def test_look_window_extends_once_for_a_tag_short_of_frames():
    # run 11-30 step 175: tags 3, 4, 5 with 2 frames each -> no tag, Localize
    late = [(0.8, o) for o in frames(3, 2) + frames(4, 2)] + \
        [(1.3, o) for o in frames(3, 2, 10) + frames(4, 2, 10)]
    tags = FakeTags(late)
    acc, rej, raw, lat, ext = look_window(tags.collect, tags.wait, {3, 4}, LOOK)
    assert tags.waits == [1.0, 0.5] and ext == 1
    assert sorted(acc) == [3, 4] and not rej and len(raw) == 8 and lat == [0.3]


def test_look_window_no_extension_when_enough():
    tags = FakeTags([(0.5, o) for o in frames(3, 4) + frames(4, 4) + frames(5, 1)])
    acc, rej, *_, ext = look_window(tags.collect, tags.wait, {3, 4, 5}, LOOK)
    assert tags.waits == [1.0] and ext == 0 and sorted(acc) == [3, 4] and 5 in rej


def test_look_window_extends_at_most_max_extends():
    tags = FakeTags([])
    *_, ext = look_window(tags.collect, tags.wait, {3}, {**LOOK, 'max_extends': 2})
    assert tags.waits == [1.0, 0.5, 0.5] and ext == 2
    tags = FakeTags([])
    no_keys = {k: v for k, v in LOOK.items() if k not in ('extend_s', 'max_extends')}
    *_, ext = look_window(tags.collect, tags.wait, {3}, no_keys)   # HW2-HW4 configs
    assert tags.waits == [1.0] and ext == 0


@pytest.mark.parametrize('robot', [Pose2(1.0, 0.0, 0.0), Pose2(0.2, -0.3, 0.4),
                                   Pose2(1.1, 1.9, math.radians(170))])
def test_pose_from_tag_recovers_robot(robot):
    t, q = fake_transform(robot, TAG0, 1)
    est = pose_from_tag(obs_from_transform(0, 0, t, q, 1), TAG0)
    assert (est.x, est.y) == pytest.approx((robot.x, robot.y))
    assert abs(wrap_angle(est.theta - robot.theta)) < 1e-9


def test_tag_from_pose_recovers_map():
    robot = Pose2(0.3, 0.1, -0.2)
    t, q = fake_transform(robot, TAG0, 1)
    tag = tag_from_pose(obs_from_transform(0, 0, t, q, 1), robot)
    assert (tag.x, tag.y) == pytest.approx((TAG0.x, TAG0.y))
    assert abs(wrap_angle(tag.theta - TAG0.yaw)) < 1e-9
