"""Check force scheduling and ROS messages without a running ROS graph or Gazebo."""

from collections import deque
from importlib import import_module
import math
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('ros_gz_interfaces.msg')

Time = pytest.importorskip('builtin_interfaces.msg').Time
Odometry = pytest.importorskip('nav_msgs.msg').Odometry
disturbance_module = import_module('tb3_robust_control.disturbance_node')
controller_module = import_module('tb3_robust_control.controller_node')
DisturbanceInjectorNode = disturbance_module.DisturbanceInjectorNode
PARAMETERS = disturbance_module.PARAMETERS


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class InjectorHarness(DisturbanceInjectorNode):
    """Exercise the real callbacks with an explicit clock and captured publishers."""

    def __init__(self, **params):
        self.p = {**PARAMETERS, 'wind.enabled': True, 'wind.start': 10.0, **params}
        self.rng = np.random.default_rng(self.p['seed'])
        self.wind_force = (0.0, 0.0)
        self.wind_key = None
        self.n_persistent = 0
        self.pending_force = None
        self.odom_origin = None
        self.static_tf = SimpleNamespace(transforms=[])
        self.static_tf.sendTransform = self.static_tf.transforms.append
        self.robot_yaw = 0.0
        self.t0 = 0.0
        self.time = 0.0
        self.last_nominal_time = 0.0
        self.last_step_time = None
        self.nominal = (0.1, 0.0)
        self.queue = deque()
        self.delayed = self.lagged = (0.0, 0.0)
        for name in ('wrench_pub', 'clear_pub', 'wind_pub', 'cmd_pub', 'odom_pub'):
            setattr(self, name, Publisher())

    def _now(self):
        return self.time

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))

    def get_logger(self):
        return SimpleNamespace(info=lambda text: None)


@pytest.mark.parametrize('mode', ['gust', 'gusts', 'constant', 'turbulent'])
def test_no_force_before_start_or_when_disabled(mode):
    node = InjectorHarness(**{'wind.mode': mode})
    assert not node._wind_segment(9.99)[0]
    node.p['wind.enabled'] = False
    assert not node._wind_segment(20.0)[0]


def test_gust_boundaries():
    node = InjectorHarness(**{'wind.duration': 2.0})
    assert node._wind_segment(10.0)[0]
    assert node._wind_segment(11.99)[0]
    assert not node._wind_segment(12.0)[0]


def test_repeated_pushes_stop_after_requested_count():
    node = InjectorHarness(**{
        'wind.mode': 'gusts', 'wind.period': 5.0, 'wind.duration': 1.0, 'wind.count': 2})
    assert node._wind_segment(10.0) == (True, 0)
    assert not node._wind_segment(11.0)[0]
    assert node._wind_segment(15.0) == (True, 1)
    assert not node._wind_segment(20.0)[0]
    node.p['wind.count'] = 0
    assert node._wind_segment(100.0) == (True, 18)


@pytest.mark.parametrize('mode', ['constant', 'turbulent'])
def test_continuous_force_duration_zero_and_finite(mode):
    node = InjectorHarness(**{'wind.mode': mode, 'wind.duration': 0.0})
    assert node._wind_segment(1000.0)[0]
    node.p['wind.duration'] = 4.0
    assert node._wind_segment(13.99)[0]
    assert not node._wind_segment(14.0)[0]


def test_constant_force_sent_once_and_cleared_at_end():
    node = InjectorHarness(**{'wind.mode': 'constant', 'wind.force_y': 3.0})
    node._update_wind(10.0)
    node._update_wind(11.0)
    assert len(node.wrench_pub.messages) == 1
    assert node.wind_pub.messages[-1].wrench.force.y == 3.0
    node._update_wind(13.0)
    assert len(node.clear_pub.messages) == 1
    assert node.wind_force == (0.0, 0.0)


def test_robot_force_rotation_and_delta_do_not_accumulate():
    node = InjectorHarness(**{
        'wind.mode': 'constant', 'wind.frame': 'robot', 'wind.duration': 0.0, 'wind.force_y': 15.0})
    node._update_wind(10.0)
    node.robot_yaw = math.pi / 2
    node._update_wind(10.5)
    # Gazebo sums persistent messages; their total must equal the desired force.
    messages = node.wrench_pub.messages
    assert sum(m.wrench.force.x for m in messages) == pytest.approx(-15.0)
    assert sum(m.wrench.force.y for m in messages) == pytest.approx(0.0, abs=1e-12)
    assert node.wind_force == pytest.approx((-15.0, 0.0), abs=1e-12)


def test_turbulence_held_until_next_interval_and_reproducible():
    params = {'wind.mode': 'turbulent', 'wind.duration': 0.0, 'wind.std': 1.5,
              'wind.force_y': 2.0, 'wind.update_period': 0.5}
    a, b = InjectorHarness(**params), InjectorHarness(**params)
    for t in (10.0, 10.2, 10.5, 11.0):
        a._update_wind(t)
        b._update_wind(t)
        assert a.wind_force == b.wind_force
    assert len(a.wrench_pub.messages) == 3
    assert sum(m.wrench.force.x for m in a.wrench_pub.messages) == pytest.approx(a.wind_force[0])
    assert sum(m.wrench.force.y for m in a.wrench_pub.messages) == pytest.approx(a.wind_force[1])


def test_turbulence_keeps_few_persistent_wrenches_in_gazebo():
    node = InjectorHarness(**{'wind.mode': 'turbulent', 'wind.duration': 0.0, 'wind.std': 1.5,
                              'wind.force_y': 2.0, 'wind.update_period': 0.5})
    sent = []      # wrenches stored by Gazebo since the last clear
    for k in range(400):     # 40 s, one update every 0.1 s
        n_clear = len(node.clear_pub.messages)
        n_wrench = len(node.wrench_pub.messages)
        node._update_wind(10.0 + 0.1 * k)
        if len(node.clear_pub.messages) > n_clear:
            sent = []
        sent += node.wrench_pub.messages[n_wrench:]
        assert len(sent) <= disturbance_module.MAX_PERSISTENT_WRENCHES
        if node.pending_force is None:   # total stored force == force reported to the logs
            assert sum(m.wrench.force.x for m in sent) == pytest.approx(node.wind_force[0])
            assert sum(m.wrench.force.y for m in sent) == pytest.approx(node.wind_force[1])
    assert len(node.clear_pub.messages) > 5


def test_command_timeout_clears_force_and_resumption_reapplies_it():
    node = InjectorHarness(**{
        'wind.mode': 'constant', 'wind.duration': 0.0, 'wind.force_y': 3.0})
    node.time = node.last_nominal_time = 10.0
    node._step()
    node.time = 11.0
    node._step()
    assert node.wind_force == (0.0, 0.0)
    assert node.cmd_pub.messages[-1].twist.linear.x == 0.0
    assert len(node.clear_pub.messages) == 1
    node.last_nominal_time = 11.0
    node._step()
    assert node.wind_force == (0.0, 3.0)
    assert len(node.wrench_pub.messages) == 2


def test_wheel_odometry_and_sensor_drift_do_not_change_physical_heading():
    node = InjectorHarness(**{'feedback': 'odom', 'sensor.yaw_drift_rate': 0.2})
    truth = Odometry()
    truth.pose.pose.orientation.z = math.sin(math.pi / 4)
    truth.pose.pose.orientation.w = math.cos(math.pi / 4)
    node._on_true_pose(truth)
    node.time = 10.0
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    node._on_pose(odom, in_world_frame=False)
    assert node.robot_yaw == pytest.approx(math.pi / 2)
    measured = node.odom_pub.messages[-1].pose.pose.orientation
    assert 2 * math.atan2(measured.z, measured.w) == pytest.approx(2.0)


def test_rviz_body_transform_matches_true_pose():
    transforms = []
    node = SimpleNamespace(frame_id='world', publish_robot_tf=True, _now=lambda: 0.0,
                           robot_tf=SimpleNamespace(sendTransform=transforms.append))
    truth = Odometry()
    truth.header.stamp.sec = 12
    truth.pose.pose.position.x = 0.4
    truth.pose.pose.position.y = -0.2
    truth.pose.pose.position.z = 0.01
    truth.pose.pose.orientation.z = math.sin(0.5)
    truth.pose.pose.orientation.w = math.cos(0.5)
    controller_module.TrackingControllerNode._on_ground_truth(node, truth)
    transform = transforms[0]
    assert transform.header.frame_id == 'world'
    assert transform.child_frame_id == 'base_footprint'
    assert transform.header.stamp == truth.header.stamp
    assert transform.transform.translation.x == truth.pose.pose.position.x
    assert transform.transform.translation.y == truth.pose.pose.position.y
    assert transform.transform.translation.z == truth.pose.pose.position.z
    assert transform.transform.rotation == truth.pose.pose.orientation
    assert node.truth.theta == pytest.approx(1.0)


def _odom(x, y, yaw):
    msg = Odometry()
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return msg


def _measured(node):
    pose = node.odom_pub.messages[-1].pose.pose
    return pose.position.x, pose.position.y, 2 * math.atan2(pose.orientation.z, pose.orientation.w)


def test_real_robot_odometry_is_anchored_on_the_start_of_the_reference():
    """Wherever the odometry starts, the first pose is the start of the reference."""
    start = (0.0, 0.0, 0.98)
    node = InjectorHarness(**{'feedback': 'odom', 'anchor_odom': True, 'spawn_x': start[0],
                              'spawn_y': start[1], 'spawn_yaw': start[2]})
    origin = (1.0, 2.0, 0.5)
    node._on_pose(_odom(*origin), in_world_frame=False)
    assert _measured(node) == pytest.approx(start)
    # 10 cm forward and a 0.3 rad turn in the odometry -> same motion from the start pose
    node._on_pose(_odom(origin[0] + 0.1 * math.cos(0.5), origin[1] + 0.1 * math.sin(0.5), 0.8),
                  in_world_frame=False)
    assert _measured(node) == pytest.approx((0.1 * math.cos(0.98), 0.1 * math.sin(0.98), 1.28))
    # world -> odom transform published for RViz: maps the odometry origin onto the start pose
    tf = node.static_tf.transforms[-1].transform
    yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w)
    c, s = math.cos(yaw), math.sin(yaw)
    assert tf.translation.x + c * origin[0] - s * origin[1] == pytest.approx(start[0])
    assert tf.translation.y + s * origin[0] + c * origin[1] == pytest.approx(start[1])
    assert yaw + origin[2] == pytest.approx(start[2])


def test_shutdown_sends_zero_velocity():
    node = InjectorHarness()
    node.stop_robot()
    assert node.cmd_pub.messages
    assert all(m.twist.linear.x == 0.0 and m.twist.angular.z == 0.0 for m in node.cmd_pub.messages)


@pytest.mark.parametrize('pose, expected', [
    ((0.05, 0.0), None),
    ((0.5, 0.0), 'tracking error'),
    ((1.25, 0.9), 'outside'),
])
def test_controller_safety_stop(pose, expected):
    from tb3_robust_control.controllers import RobotState
    node = SimpleNamespace(safety_max_error=0.3, safety_zone_margin=0.2, zone=(0.0, 0.0, 2.0))
    ref = SimpleNamespace(x=pose[0] - 0.05 if expected != 'tracking error' else 0.0,
                          y=pose[1])
    reason = controller_module.TrackingControllerNode._safety_violation(
        node, RobotState(pose[0], pose[1], 0.0), ref)
    if expected is None:
        assert reason is None
    else:
        assert expected in reason


def test_controller_safety_is_off_by_default():
    from tb3_robust_control.controllers import RobotState
    node = SimpleNamespace(safety_max_error=0.0, safety_zone_margin=-1.0, zone=(0.0, 0.0, 2.0))
    ref = SimpleNamespace(x=0.0, y=0.0)
    assert controller_module.TrackingControllerNode._safety_violation(
        node, RobotState(5.0, 5.0, 0.0), ref) is None


@pytest.mark.parametrize('mode', ['stop', 'wait'])
def test_lost_odometry_stops_the_run_or_holds_the_robot_still(mode):
    """safety:=false (no_odometry: wait): the run goes on, the robot waits at a standstill."""
    from tb3_robust_control.trajectories import make_trajectory
    sent, applied, finished = [], [], []
    node = SimpleNamespace(
        done=False, measured=object(), t0=0.0, t_prev=0.9, duration=75.0, rate=30.0,
        trajectory=make_trajectory('figure8'), predictor=None, last_odom_time=0.2,
        safety_odom_timeout=0.5, no_odometry=mode, _now=lambda: 1.0,
        controller=SimpleNamespace(notify_applied=lambda v, w: applied.append((v, w))),
        _publish_cmd=lambda v, w: sent.append((v, w)),
        _finish=lambda reason=None, **kwargs: finished.append(reason),
        get_logger=lambda: SimpleNamespace(warn=lambda *a, **k: None,
                                           error=lambda *a, **k: None))
    controller_module.TrackingControllerNode._step(node)
    if mode == 'stop':
        assert 'no odometry' in finished[0]
    else:
        assert not finished
        assert sent == applied == [(0.0, 0.0)]


def test_lidar_feedback_is_passed_on_without_changing_the_physical_heading():
    """feedback: lidar - the LiDAR pose (/lidar/odom) is already in the world frame; the heading
    used for robot-frame forces stays the true one."""
    node = InjectorHarness(**{'feedback': 'lidar'})
    node.robot_yaw = 0.3
    node._on_pose(_odom(0.4, -0.2, 1.1), in_world_frame=True, true_pose=False)
    assert _measured(node) == pytest.approx((0.4, -0.2, 1.1))
    assert node.robot_yaw == 0.3


_WITHOUT_GAZEBO = """
import sys
sys.modules['ros_gz_interfaces'] = sys.modules['ros_gz_interfaces.msg'] = None   # not installed
import rclpy
from tb3_robust_control import disturbance_node as d
assert d.Entity is None
for wind in ('false', 'true'):
    rclpy.init(args=['--ros-args', '-p', 'feedback:=odom', '-p', 'anchor_odom:=true',
                     '-p', 'wind.enabled:=' + wind])
    try:
        d.DisturbanceInjectorNode().destroy_node()
        print('wind', wind, 'ok')
    except RuntimeError as exc:
        print('wind', wind, 'refused:', exc)
    rclpy.shutdown()
"""


def test_real_robot_injector_runs_without_the_gazebo_messages():
    """A PC driving the real robot may not have Gazebo: only the wind needs its messages."""
    import os
    import subprocess
    import sys
    env = {**os.environ, 'ROS_DOMAIN_ID': '97', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}
    out = subprocess.run([sys.executable, '-c', _WITHOUT_GAZEBO], env=env, capture_output=True,
                         text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    assert 'wind false ok' in out.stdout
    assert 'wind true refused: The wind needs ros_gz_interfaces' in out.stdout
