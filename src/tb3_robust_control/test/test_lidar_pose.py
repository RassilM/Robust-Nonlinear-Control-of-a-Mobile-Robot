"""Anchoring of the LiDAR SLAM pose on the start of the reference (no ROS graph needed)."""

import math
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('tf2_ros')

from tb3_robust_control.disturbance_node import relative_pose  # noqa: E402
from tb3_robust_control.lidar_pose_node import compose, LidarPoseNode  # noqa: E402


def test_compose_inverts_relative_pose():
    a, b = (0.4, -1.2, 2.5), (1.0, 0.3, -2.9)
    assert compose(a, relative_pose(a, b)) == pytest.approx(b)


class Harness:
    """LidarPoseNode callbacks with a scripted SLAM transform and captured outputs."""

    def __init__(self, spawn=(0.0, 0.0, 0.983)):
        self.spawn, self.origin, self.rest_since, self.twist = spawn, None, None, (0.0, 0.0)
        self.map_frame, self.base_frame, self.waiting_logged = 'map', 'base_footprint', 0
        self.time, self.pose, self.published, self.transforms = 0.0, None, [], []
        self.odom_xy, self.window, self.moved, self.inconsistent = None, None, [0.0, 0.0], False
        self.pub = SimpleNamespace(publish=self.published.append)
        self.static_tf = SimpleNamespace(sendTransform=self.transforms.append)

    def get_clock(self):
        from builtin_interfaces.msg import Time
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(self.time * 1e9),
                                                           to_msg=Time))

    def get_logger(self):
        return SimpleNamespace(info=lambda text: None, error=lambda text: None)

    def _map_pose(self):
        return None if self.pose is None else (*self.pose, None)

    _on_odom = LidarPoseNode._on_odom
    _step = LidarPoseNode._step
    _consistent = LidarPoseNode._consistent
    _publish_world_tf = LidarPoseNode._publish_world_tf


def _odom(v, w, x=0.0, y=0.0):
    return SimpleNamespace(
        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=v),
                                                    angular=SimpleNamespace(z=w))),
        pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y))))


def _yaw(q):
    return 2 * math.atan2(q.z, q.w)


def test_lidar_pose_is_anchored_at_rest_on_the_start_of_the_reference():
    node = Harness()
    node.pose = (1.0, 2.0, 0.5)
    node._on_odom(_odom(0.1, 0.0))          # moving: no anchoring
    node.time = 1.0
    node._step()
    assert node.origin is None and not node.published
    node._on_odom(_odom(0.0, 0.0))          # at rest since t = 1 s
    node.time = 1.5
    node._step()
    assert node.origin == (1.0, 2.0, 0.5)
    pose = node.published[-1].pose.pose
    assert (pose.position.x, pose.position.y, _yaw(pose.orientation)) == pytest.approx(node.spawn)
    # 10 cm sideways in the map (a push) -> 10 cm sideways from the start pose in the world
    node.pose = (1.0 - 0.1 * math.sin(0.5), 2.0 + 0.1 * math.cos(0.5), 0.5)
    node._step()
    pose = node.published[-1].pose.pose
    assert (pose.position.x, pose.position.y) == pytest.approx(
        (-0.1 * math.sin(0.983), 0.1 * math.cos(0.983)))
    # world -> map transform maps the anchored map pose onto the start of the reference
    tf = node.transforms[-1].transform
    assert compose((tf.translation.x, tf.translation.y, _yaw(tf.rotation)),
                   node.origin) == pytest.approx(node.spawn)


@pytest.mark.parametrize('scale, published', [(1.0, True), (1.1, True), (0.6, False)])
def test_lidar_pose_is_withdrawn_when_it_disagrees_with_the_odometry(scale, published):
    """The real LDS-01 pose once moved 60 % of the odometry distance: it must not be used."""
    node = Harness()
    node.pose = (0.0, 0.0, 0.0)
    node._on_odom(_odom(0.0, 0.0))
    node.time = 0.5
    node._step()                                   # anchored at rest
    for k in range(1, 300):                        # 10 s at 0.12 m/s along x
        node.time = 0.5 + k / 30
        d = 0.12 * k / 30
        node._on_odom(_odom(0.12, 0.0, x=d))
        node.pose = (scale * d, 0.0, 0.0)
        node._step()
    assert node.inconsistent is not published
    last = node.published[-1].pose.pose.position
    assert (math.hypot(last.x, last.y) > 0.9 * scale * 1.19) is published
