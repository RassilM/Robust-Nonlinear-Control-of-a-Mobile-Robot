"""LiDAR localization by scan matching, and the consistency check of lidar_pose_node."""

import math
from types import SimpleNamespace

import pytest

pytest.importorskip('scipy')

from tb3_robust_control.lidar_localization import (compose, inverse,  # noqa: E402
                                                   LidarLocalization, PoseSmoother,
                                                   scan_to_points)

LIDAR = (-0.032, 0.0, 0.0)


def _box(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


WALLS = (_box(-2.0, -1.6, 2.3, 1.9) + _box(1.3, 0.9, 1.9, 1.5) + _box(-1.8, -1.4, -1.1, -0.8)
         + _box(0.6, -1.5, 0.8, -1.3) + _box(-1.9, 1.0, -1.5, 1.8))


def _scan_points(robot_pose):
    """LDS-01-like scan (360 beams, 3.5 m) of the furnished room, as points in the robot frame."""
    sx, sy, sth = compose(robot_pose, LIDAR)
    ranges = []
    for k in range(360):
        a = sth + math.radians(k)
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for (ax, ay), (bx, by) in WALLS:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((ax - sx) * ey - (ay - sy) * ex) / den
            u = ((ax - sx) * dy - (ay - sy) * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        ranges.append(best + 0.005 * math.sin(7 * k) if best < 3.5 else 0.0)
    return scan_to_points(ranges, 0.0, math.radians(1.0), 0.12, 3.5, LIDAR)


def _run(true_poses, odom_poses):
    loc = LidarLocalization()
    start_true = true_poses[0]
    for t, o in zip(true_poses, odom_poses):
        pose = loc.update(_scan_points(t), o)
    return loc, pose, compose(inverse(start_true), true_poses[-1])


def test_compose_and_inverse():
    a, b = (0.4, -1.2, 2.5), (1.0, 0.3, -2.9)
    assert compose(a, compose(inverse(a), b)) == pytest.approx(b)


def _straight(n=30, step=0.02, start=(0.3, -0.2, 0.4)):
    return [compose(start, (step * k, 0.0, 0.0)) for k in range(n)]


def test_localization_follows_the_motion():
    true = _straight()
    loc, pose, expected = _run(true, true)
    assert pose == pytest.approx(expected, abs=0.01)
    assert loc.rejected == 0


def test_localization_sees_a_slide_that_the_odometry_misses():
    """The robot is pushed 10 cm to its left while the wheels only see the forward motion."""
    odom = _straight()
    true = [compose(p, (0.0, min(max(k - 10, 0), 10) * 0.01, 0.0)) for k, p in enumerate(odom)]
    _, pose, expected = _run(true, odom)
    assert expected[1] == pytest.approx(0.10, abs=1e-9)
    assert pose[:2] == pytest.approx(expected[:2], abs=0.02)


def test_localization_corrects_an_odometry_that_overestimates_the_distance():
    """On the real robot the wheels measured 50 cm for 47 cm."""
    true = _straight()
    odom = [compose(true[0], (1.06 * 0.02 * k, 0.0, 0.0)) for k in range(30)]
    _, pose, expected = _run(true, odom)
    assert math.hypot(*pose[:2]) == pytest.approx(math.hypot(*expected[:2]), abs=0.015)


@pytest.mark.parametrize('slide', [(0.0, 0.4, 0.0), (0.0, -0.5, 0.0), (0.0, 0.0, 0.45),
                                   (0.2, -0.3, -0.4)])
def test_a_slide_larger_than_the_gate_is_found_by_the_relocalization(slide):
    """A strong gust moves the robot more than max_correction between two scans: the scans are
    rejected, then the search around the odometry finds the pose (before, every later scan was
    rejected and the pose stayed off by the slide for the rest of the run)."""
    odom = _straight(40)
    true = [p if k < 15 else compose(p, slide) for k, p in enumerate(odom)]
    loc, pose, expected = _run(true, odom)
    assert len(loc.relocalizations) == 1
    assert loc.relocalizations[0] == pytest.approx(slide, abs=0.01)
    assert loc.rejected == loc.cfg.relocalize_after - 1
    assert pose[:2] == pytest.approx(expected[:2], abs=0.01)
    assert pose[2] == pytest.approx(expected[2], abs=0.01)


def test_a_half_converged_match_does_not_become_a_keyframe():
    """30 cm along the motion: ICP only half converges (the walls across are too far from the
    prediction) but stays within the gate. Stored as a keyframe, this wrong pose made every later
    scan match it: the pose stayed 15 cm off. Not stored, the next scans finish the correction."""
    odom = _straight(40)
    true = [p if k < 15 else compose(p, (0.3, 0.0, 0.0)) for k, p in enumerate(odom)]
    _, pose, expected = _run(true, odom)
    assert pose[:2] == pytest.approx(expected[:2], abs=0.01)


def test_no_relocalization_without_a_clear_match():
    """Scans that match nowhere around the prediction (robot carried away, LiDAR masked) stay
    rejected: the pose follows the odometry and lidar_pose_node reports the localization lost."""
    import numpy as np
    rng = np.random.default_rng(0)
    odom = _straight(20)
    loc = LidarLocalization()
    for k, o in enumerate(odom):
        points = _scan_points(o) if k < 10 else rng.uniform(-3.0, 3.0, (300, 2))
        loc.update(points, o)
    assert loc.relocalizations == []
    assert loc.rejected_in_a_row == 10
    assert loc.pose == pytest.approx(compose(inverse(odom[0]), odom[-1]), abs=0.01)


def test_smoothing_adds_no_lag_to_the_motion_seen_by_the_odometry():
    smoother = PoseSmoother(0.5)
    for k in range(50):     # turning at 0.1 m/s, 0.5 rad/s, odometry at 25 Hz
        odom = (0.1 * k / 25 * math.cos(0.02 * k), 0.1 * k / 25 * math.sin(0.02 * k), 0.02 * k)
        assert smoother.update(k / 25, odom, compose((0.3, -0.1, 0.2), odom)) == \
            pytest.approx(compose((0.3, -0.1, 0.2), odom))


def test_smoothing_spreads_the_jump_of_a_scan_and_still_sees_a_slide():
    """A scan corrects the pose by 1 cm sideways (scan matching noise or a push)."""
    smoother = PoseSmoother(0.5)
    smoother.update(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    ys = [smoother.update(k / 25, (0.004 * k, 0.0, 0.0), (0.004 * k, 0.01, 0.0))[1]
          for k in range(1, 51)]
    assert ys[0] == pytest.approx(0.01 * 0.04 / 0.5)                 # 0.8 mm instead of 10 mm
    assert max(b - a for a, b in zip(ys, ys[1:])) < 0.001
    assert ys[-1] == pytest.approx(0.01, abs=0.0005)                  # all of it after 2 s
    assert PoseSmoother(0.0).update(1.0, (0.0, 0.0, 0.0), (0.0, 0.01, 0.0))[1] == 0.01


def warnings_at(ratios):
    """Times at which the consistency check warns: the robot drives at 0.12 m/s along x by the
    odometry, the LiDAR pose moves ratios[i] times as far during the i-th window of 2 s."""
    pytest.importorskip('rclpy')
    from tb3_robust_control.lidar_pose_node import LidarPoseNode
    warned = []
    node = SimpleNamespace(window=None, out=[], time=0.0,
                           get_logger=lambda: SimpleNamespace(warn=warned.append))
    node._now = lambda: node.time
    lidar, times = 0.0, []
    for k in range(30 * 2 * len(ratios) + 1):   # odometry at 30 Hz
        node.time = k / 30
        if k:
            lidar += ratios[(k - 1) // 60] * 0.12 / 30
        if LidarPoseNode._check_scale(node, (0.12 * k / 30, 0.0), (lidar, 0.0)):
            times.append(pytest.approx(node.time))
    assert len(warned) == len(times)
    return times


@pytest.mark.parametrize('scale, warned', [(1.0, []), (1.1, []), (0.6, [6.0]), (1.4, [6.0])])
def test_a_lasting_disagreement_with_the_odometry_is_reported_once(scale, warned):
    """A wrong range scale (slam_toolbox: 60 %) shortens every window: one warning at 6 s."""
    assert warnings_at([scale] * 5) == warned


@pytest.mark.parametrize('ratios', [
    [0.27, 0.66, 1.0, 1.0, 1.0],          # gust of 4 s right at the start (real: 0.27 in a window)
    [1.0, 0.3, 0.5, 1.0, 0.3, 0.6, 1.0],  # two gusts
    [0.5, 1.4, 0.5, 1.4, 0.5],            # pushed back and forth: not a scale error
])
def test_short_wheel_slips_are_not_reported(ratios):
    """The wind makes the wheels slip: the odometry counts a distance the robot did not travel."""
    assert warnings_at(ratios) == []


def test_a_slip_of_6_s_is_reported_like_a_scale_error():
    """It cannot be told from a scale error. Withdrawing the LiDAR pose then (blower holding the
    real robot for 6 s) lost the slides for the rest of the run: it is only reported."""
    assert warnings_at([1.0, 0.5, 0.6, 0.7, 1.0, 0.5, 0.5, 0.5]) == [8.0, 16.0]


def test_imu_odometry_integrates_the_wheel_speed_along_the_imu_heading():
    """Simulation: Gazebo's DiffDrive heading drifts when the wheels slip; the prior of the
    LiDAR matching is rebuilt like the real TurtleBot3 driver does (wheel speed, IMU heading)."""
    pytest.importorskip('rclpy')
    from tb3_robust_control.lidar_pose_node import LidarPoseNode
    node = SimpleNamespace(imu_odometry=True, imu_yaw=math.pi / 2, odom=[], twist=(0.0, 0.0),
                           rest_since=None, _now=lambda: 0.0, _publish=lambda: None)

    def odom(t, v, yaw_wheels):
        p = SimpleNamespace(position=SimpleNamespace(x=9.0, y=9.0),
                            orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw_wheels / 2),
                                                        w=math.cos(yaw_wheels / 2)))
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=t, nanosec=0)),
                               pose=SimpleNamespace(pose=p),
                               twist=SimpleNamespace(twist=SimpleNamespace(
                                   linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=0.0))))
    for t in range(3):
        LidarPoseNode._on_odom(node, odom(t, 0.1, yaw_wheels=0.3))    # wheel heading is wrong
    t, x, y, yaw = node.odom[-1]
    assert (x, y, yaw) == pytest.approx((0.0, 0.2, math.pi / 2))      # 2 s at 0.1 m/s along +y


def test_the_odometry_is_taken_at_the_middle_of_the_scan_revolution():
    from tb3_robust_control.lidar_localization import scan_time_reference
    # LDS-01: stamped at the end of a 0.2 s revolution (360 beams, 0.559 ms apart)
    assert scan_time_reference(10.0, 0.201, 5.59e-4, 360) == pytest.approx(10.0 - 0.1005)
    assert scan_time_reference(10.0, 0.0, 5.59e-4, 360) == pytest.approx(10.0 - 0.10062)
    assert scan_time_reference(10.0, 0.0, 0.0, 360) == 10.0          # Gazebo: instantaneous scans


def test_the_replay_tells_whether_the_published_lidar_pose_was_smoothed():
    from tb3_robust_control.lidar_replay import smoothed_fraction
    raw = [(0.001 * (k // 5), 0.0, 0.0) for k in range(100)]        # changes once per scan
    smooth = [(0.001 * k, 0.0, 0.0) for k in range(100)]           # changes at every message
    assert smoothed_fraction(raw) == pytest.approx(0.2, abs=0.02)
    assert smoothed_fraction(smooth) == pytest.approx(1.0)


@pytest.mark.parametrize('cause', ['disagreement', 'lost'])
def test_only_a_lost_lidar_falls_back_on_the_odometry_without_a_jump(cause):
    """Publishing nothing once the LiDAR was withdrawn made the controller stop the robot (Safety
    stop: no odometry); the pose now follows the odometry from the last LiDAR pose. A disagreement
    with the odometry (wheels slipping) keeps the LiDAR pose."""
    pytest.importorskip('rclpy')
    from builtin_interfaces.msg import Time
    from tb3_robust_control.lidar_pose_node import LidarPoseNode
    sent = []
    node = SimpleNamespace(
        localization=SimpleNamespace(pose=(0.0, 0.0, 0.0),
                                     pose_at=lambda o: (o[0] - 0.05, o[1] + 0.02, o[2])),
        fusion=SimpleNamespace(update=lambda t, odom, lidar, scan: lidar),
        odom=[], dead_reckoning=None, scan=None, lost=False, disagree=False,
        spawn=(0.0, 0.0, 0.0), base_frame='base_footprint', twist=(0.1, 0.0), tf=None,
        pub=SimpleNamespace(publish=sent.append),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)))
    node._check_scale = lambda odom_xy, lidar_xy: node.disagree
    for k in range(20):                         # odometry: 1 cm per step along x
        node.odom.append((k / 30, 0.01 * k, 0.0, 0.0))
        if k == 10:
            node.disagree = cause == 'disagreement'
            node.lost = cause == 'lost'
        LidarPoseNode._publish(node)
        if k == 12:     # LiDAR pose no longer followed: odometry moves it, slide (-5 cm) kept
            node.localization.pose_at = lambda o: (o[0] - 0.3, o[1], o[2])
    xs = [m.pose.pose.position.x for m in sent]
    assert len(xs) == 20
    assert xs[9] == pytest.approx(0.09 - 0.05)
    if cause == 'lost':
        assert xs[19] == pytest.approx(0.19 - 0.05)
        assert sent[19].pose.pose.position.y == pytest.approx(0.02)
    else:               # still the LiDAR pose
        assert xs[19] == pytest.approx(0.19 - 0.3)
        assert sent[19].pose.pose.position.y == pytest.approx(0.0)
