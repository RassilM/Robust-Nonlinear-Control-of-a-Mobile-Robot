"""Helpers of the LiDAR scale check (no ROS needed)."""

import math
from types import SimpleNamespace

from tb3_robust_control.check_lidar_scale import sector_range, verdict


def _scan(distance_of_angle):
    ranges = [distance_of_angle(k) for k in range(360)]
    return SimpleNamespace(ranges=ranges, angle_min=0.0, angle_increment=math.radians(1.0),
                           range_min=0.12, range_max=3.5)


def test_sector_range_is_the_median_around_the_direction_and_wraps():
    scan = _scan(lambda k: 2.0 if k <= 5 or k >= 355 else (1.0 if 85 <= k <= 95 else 0.0))
    assert sector_range(scan, 0.0) == 2.0
    assert sector_range(scan, 90.0) == 1.0
    assert math.isnan(sector_range(scan, 180.0))      # no valid echo


def test_verdict_tells_which_sensor_is_wrong():
    assert 'LiDAR distances are wrong' in verdict(0.50, 0.33, tape=0.50)
    assert 'odometry is wrong' in verdict(0.50, 0.33, tape=0.33)
    assert 'scan matching' in verdict(0.50, 0.50, tape=0.50)
    assert 'Measure the real distance' in verdict(0.50, 0.33)
