"""Fusions of the odometry and the LiDAR pose (pose_fusion) and their offline comparison."""

import math

import numpy as np
import pytest

from tb3_robust_control.lidar_localization import compose, PoseSmoother, ScanMatch
from tb3_robust_control.lidar_replay import fusion_metrics
from tb3_robust_control.pose_fusion import (AdaptiveSmoother, FUSIONS, make_fusion,
                                            matching_error, PoseEKF)

GOOD = ScanMatch(points=250, inliers=0.9, residual=0.010, accepted=True)


def _drive(fusion, lidar_offset=lambda t: (0.0, 0.0, 0.0), seconds=4.0, v=0.1, w=0.0):
    """Robot driving at (v, w); odometry at 25 Hz, a scan every 0.2 s seeing odometry o offset."""
    out = []
    for k in range(int(seconds * 25) + 1):
        t = k / 25
        th = w * t
        odom = ((v * t if w == 0 else v / w * math.sin(th)),
                (0.0 if w == 0 else v / w * (1 - math.cos(th))), th)
        scan = GOOD if k % 5 == 0 else None
        out.append(fusion.update(t, odom, compose(lidar_offset(t), odom), scan))
    return out


def test_matching_error_of_a_scan():
    assert matching_error(GOOD) == pytest.approx(0.010 / math.sqrt(225))
    assert matching_error(ScanMatch(100, 0.0, math.inf, False)) == math.inf


def test_adaptive_smoothing_is_slower_with_a_poorer_scan():
    smoother = AdaptiveSmoother(0.5, error_ref=0.0007)
    smoother.update(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    reference = ScanMatch(points=152, inliers=0.89, residual=0.0007 * math.sqrt(152 * 0.89),
                          accepted=True)
    smoother.update(0.04, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), reference)
    assert smoother.tau == pytest.approx(0.5)
    poor = ScanMatch(points=100, inliers=0.6, residual=0.015, accepted=True)
    smoother.update(0.08, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), poor)
    assert smoother.tau == pytest.approx(0.5 * matching_error(poor) / 0.0007)
    smoother.update(0.12, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
                    ScanMatch(30, 0.3, 0.05, accepted=True))
    assert smoother.tau == 1.5                                        # clipped
    smoother.update(0.16, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), ScanMatch(30, 0.1, 0.1, False))
    assert smoother.tau == 1.5                                        # rejected: unchanged


def test_ekf_follows_the_odometry_without_lag():
    ekf = PoseEKF()
    for pose, offset_free in zip(_drive(ekf, w=0.5), _drive(PoseSmoother(0.0), w=0.5)):
        assert pose == pytest.approx(offset_free, abs=1e-9)


def test_ekf_spreads_a_correction_and_follows_a_slide():
    """The LiDAR sees the robot 10 cm to the left of the odometry from t = 1 s (push)."""
    ekf = PoseEKF()
    ys = [p[1] for p in _drive(ekf, lambda t: (0.0, 0.10 if t >= 1.0 else 0.0, 0.0),
                               seconds=5.0)]
    steps = [b - a for a, b in zip(ys, ys[1:])]
    assert max(steps) < 0.01                       # no jump: at most 1 cm per odometry message
    assert ys[25 + 25] > 0.05                      # half of it within 1 s
    assert ys[-1] == pytest.approx(0.10, abs=0.005)


def test_ekf_trusts_a_scan_less_when_few_points_match():
    def first_correction(scan):
        ekf = PoseEKF()
        ekf.update(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        for k in range(1, 5):
            ekf.update(k / 25, (0.004 * k, 0.0, 0.0), (0.004 * k, 0.0, 0.0))
        ekf.cfg = ekf.cfg.__class__(spread=0.0)
        return ekf.update(5 / 25, (0.02, 0.0, 0.0), (0.02, 0.01, 0.0), scan)[1]
    good = first_correction(GOOD)
    poor = first_correction(ScanMatch(250, 0.3, 0.010, True))
    assert 0.0 < poor < good / 3


def test_ekf_weighs_the_lidar_more_when_the_robot_moves():
    rest, moving = PoseEKF(), PoseEKF()
    _drive(rest, v=0.0, seconds=2.0)
    _drive(moving, v=0.2, w=0.5, seconds=2.0)
    assert np.trace(moving.covariance) > np.trace(rest.covariance)
    assert np.allclose(moving.covariance, moving.covariance.T)
    assert np.all(np.linalg.eigvalsh(moving.covariance) > 0)


def test_ekf_heading_crosses_pi_without_a_jump():
    ekf = PoseEKF()
    poses = _drive(ekf, lambda t: (0.0, 0.0, 0.01), seconds=8.0, v=0.1, w=0.5)  # turns > pi
    headings = [p[2] for p in poses]
    assert max(abs(math.atan2(math.sin(b - a), math.cos(b - a)))
               for a, b in zip(headings, headings[1:])) < 0.05


def test_fusions_by_name():
    assert FUSIONS == ('smoother', 'adaptive', 'ekf')
    assert type(make_fusion('smoother', 0.5)) is PoseSmoother
    assert isinstance(make_fusion('adaptive'), AdaptiveSmoother)
    assert isinstance(make_fusion('ekf'), PoseEKF)
    with pytest.raises(ValueError):
        make_fusion('kalman')


def test_fusion_metrics_of_a_pose_that_follows_the_odometry():
    odom = [(t / 25, (0.004 * t, 0.0, 0.0)) for t in range(100)]
    corr = (0.01, -0.02, 0.003)
    published = [(t, o, compose(corr, o)) for t, o in odom]
    raw = [(t, compose(corr, o), o) for t, o in odom[::5]]
    m = fusion_metrics(published, raw)
    assert m['lateral_p99'] == pytest.approx(0.0, abs=1e-9)
    assert m['heading_p99'] == pytest.approx(0.0, abs=1e-9)
    assert m['gap_rms'] == pytest.approx(0.0, abs=1e-9)
