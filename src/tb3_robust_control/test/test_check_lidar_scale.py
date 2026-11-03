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


def _room_scan(pose, yaw_offset=0.0, mirrored=False, scale=1.0):
    """Scan of a furnished room for a robot at pose (x, y, yaw), LiDAR mounted with yaw_offset."""
    def box(x0, y0, x1, y1):
        return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)),
                ((x0, y1), (x0, y0))]
    walls = box(-2.0, -1.6, 2.3, 1.9) + box(1.3, 0.9, 1.9, 1.5) + box(-1.8, -1.4, -1.1, -0.8) \
        + box(0.6, -1.5, 0.8, -1.3)
    x, y, th = pose
    ranges = []
    for k in range(360):
        a = math.radians(k)
        direction = th + yaw_offset + (-a if mirrored else a)
        dx, dy = math.cos(direction), math.sin(direction)
        best = math.inf
        for (ax, ay), (bx, by) in walls:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((ax - x) * ey - (ay - y) * ex) / den
            u = ((ax - x) * dy - (ay - y) * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        r = scale * best
        ranges.append(r if 0.12 < r < 3.5 else 0.0)
    return SimpleNamespace(ranges=ranges, angle_min=0.0, angle_increment=math.radians(1.0),
                           range_min=0.12, range_max=3.5)


import pytest  # noqa: E402

from tb3_robust_control.check_lidar_scale import estimate_mounting  # noqa: E402


@pytest.mark.parametrize('yaw_deg, scale', [
    (0, 1.0), (180, 1.0), (120, 1.0), (-90, 1.0), (0, 0.65), (150, 0.8),
])
def test_estimate_mounting_recovers_the_lidar_orientation(yaw_deg, scale):
    start = (0.3, -0.2, 0.4)
    end = (start[0] + 0.47 * math.cos(0.4), start[1] + 0.47 * math.sin(0.4), 0.4)
    offset = math.radians(yaw_deg)
    before = [_room_scan(start, offset, False, scale)]
    after = [_room_scan(end, offset, False, scale)]
    yaw, k, score, nominal = estimate_mounting(before, after, (0.47, 0.0, 0.0))
    expected = (yaw_deg + 180) % 360 - 180
    assert abs((yaw - expected + 180) % 360 - 180) <= 5.0     # one straight motion: a few deg
    assert k == pytest.approx(scale, abs=0.05)
    assert score > 0.8


def test_rotated_scan_turns_every_beam():
    pytest.importorskip('sensor_msgs.msg')
    from sensor_msgs.msg import LaserScan
    from tb3_robust_control.scan_rotate_node import rotated
    scan = LaserScan(angle_min=0.0, angle_max=math.radians(359), angle_increment=math.radians(1),
                     range_min=0.12, range_max=3.5, ranges=[1.0] * 360)
    out = rotated(scan, math.radians(120))
    assert out.angle_min == pytest.approx(math.radians(120))
    assert out.angle_max - out.angle_min == pytest.approx(scan.angle_max - scan.angle_min)
    assert list(out.ranges) == list(scan.ranges)
    assert rotated(scan, math.radians(200)).angle_min == pytest.approx(math.radians(-160))
