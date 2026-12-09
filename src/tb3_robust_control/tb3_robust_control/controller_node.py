"""ROS 2 node: trajectory tracking controller for the TurtleBot3.

Subscribes
    odom_topic          (nav_msgs/Odometry)       measured pose, world frame (possibly noisy)
    ground_truth_topic  (nav_msgs/Odometry)       true pose from Gazebo, used for logging only
    applied_cmd_topic   (geometry_msgs/TwistStamped) command actually sent to the robot (logging)
    /disturbance/wind   (geometry_msgs/WrenchStamped) external force applied by Gazebo (logging)
Publishes
    cmd_topic           (geometry_msgs/TwistStamped) nominal command (before disturbances)
    /reference/path, /reference/pose, /tracking/true_path, /tracking/measured_path,
    /tracking/zone (visualization_msgs/Marker): outline of the robot area (RViz)
    /tracking/error     (geometry_msgs/Vector3Stamped) e_x, e_y, e_theta (true pose)
At the end of the run, writes <log_dir>/<run_name>.csv and .json and prints the metrics.
Safety (real robot): the run stops early when the tracking error exceeds `safety.max_error`,
when the robot leaves the robot area by more than `safety.zone_margin`, or when no odometry has
been received for `safety.odom_timeout` seconds (Wi-Fi loss). All three are off by default. With
`safety.no_odometry: wait`, a lost odometry holds the robot still (zero command) until it comes
back instead of stopping the run.
"""

import csv
from datetime import datetime
import json
import math
import os
import signal
import subprocess
import sys

from geometry_msgs.msg import (
    Point, PoseStamped, TransformStamped, TwistStamped, Vector3Stamped, WrenchStamped)
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from .controllers import (make_controller, RobotState, saturate_box, saturate_diamond,
                          wrap_angle)
from .delay_predictor import DelayPredictor
from .metrics import compute_metrics, format_metrics
from .trajectories import make_trajectory

CSV_FIELDS = ['t', 'x_ref', 'y_ref', 'theta_ref', 'v_ref', 'w_ref',
              'x_meas', 'y_meas', 'theta_meas', 'x_true', 'y_true', 'theta_true',
              'v_cmd', 'w_cmd', 'v_applied', 'w_applied', 'wind_fx', 'wind_fy']


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def odom_to_state(msg: Odometry) -> RobotState:
    p, tw = msg.pose.pose, msg.twist.twist
    return RobotState(p.position.x, p.position.y, yaw_from_quaternion(p.orientation),
                      tw.linear.x, tw.angular.z)


class TrackingControllerNode(Node):

    def __init__(self):
        super().__init__('tracking_controller',
                         automatically_declare_parameters_from_overrides=True)
        p = self._param
        self.controller_name = p('controller', 'inh_smc')
        self.trajectory_name = p('trajectory', 'figure8')
        self.duration = p('duration', 180.0)
        self.rate = p('control_rate', 30.0)
        self.start_delay = p('start_delay', 2.0)
        self.saturation = p('saturation', 'diamond')
        wheel_radius = p('wheel_radius', 0.033)
        self.v_wheel_max = wheel_radius * p('wheel_max_rpm', 61.0) * 2.0 * math.pi / 60.0
        self.half_track = 0.5 * p('wheel_separation', 0.160)
        self.box_v_max = p('box_v_max', 0.22)
        self.box_w_max = p('box_w_max', 2.84)
        self.frame_id = p('frame_id', 'world')
        self.auto_shutdown = p('auto_shutdown', False)
        self.plot_results = p('plot_results', False)
        log_dir = os.path.expanduser(p('log_dir', '~/rnc_results'))
        run_name = p('run_name', '') or '_'.join([
            datetime.now().strftime('%Y%m%d_%H%M%S'), self.controller_name,
            self.trajectory_name, p('scenario', 'nominal')])
        self.log_path = os.path.join(log_dir, run_name)

        self.zone = (p('zone.center_x', 0.0), p('zone.center_y', 0.0), p('zone.size', 2.0))
        self.safety_max_error = p('safety.max_error', 0.0)       # [m], 0 = off
        self.safety_zone_margin = p('safety.zone_margin', -1.0)  # [m], < 0 = off
        self.safety_odom_timeout = p('safety.odom_timeout', 0.0)  # [s], 0 = off
        self.no_odometry = p('safety.no_odometry', 'stop')       # stop the run | wait for it
        # Delay predictor (real robot): control the pose the robot will have when the command acts
        delay = p('predictor.delay', 0.0)                        # [s], 0 = off
        self.predictor = DelayPredictor(
            delay, p('predictor.measurement_delay', 0.03), p('predictor.lag', 0.09)) \
            if delay > 0.0 else None
        # world -> base_footprint from the true pose, for RViz (simulation). On the real robot
        # base_footprint already has a parent (odom, from the robot driver).
        self.publish_robot_tf = p('publish_robot_tf', True)
        traj_params = {k: p(f'trajectory_params.{self.trajectory_name}.{k}', 0.0)
                       for k in ('period', 'radius', 'amplitude_x', 'amplitude_y')}
        self.trajectory = make_trajectory(self.trajectory_name, center_x=self.zone[0],
                                          center_y=self.zone[1], **traj_params)
        gains = {name: param.value for name, param in
                 self.get_parameters_by_prefix(f'gains.{self.controller_name}').items()}
        self.controller = make_controller(self.controller_name, **gains)

        self.cmd_pub = self.create_publisher(TwistStamped, p('cmd_topic', '/cmd_vel_nominal'), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ref_path_pub = self.create_publisher(Path, '/reference/path', latched)
        self.zone_pub = self.create_publisher(Marker, '/tracking/zone', latched)
        self.ref_pose_pub = self.create_publisher(PoseStamped, '/reference/pose', 10)
        self.true_path_pub = self.create_publisher(Path, '/tracking/true_path', 10)
        self.meas_path_pub = self.create_publisher(Path, '/tracking/measured_path', 10)
        self.error_pub = self.create_publisher(Vector3Stamped, '/tracking/error', 10)
        self.robot_tf = TransformBroadcaster(self)

        self.create_subscription(Odometry, p('odom_topic', '/odom_measured'), self._on_odom, 10)
        self.create_subscription(Odometry, p('ground_truth_topic', '/ground_truth/odom'),
                                 self._on_ground_truth, 10)
        self.create_subscription(TwistStamped, p('applied_cmd_topic', '/cmd_vel'),
                                 self._on_applied_cmd, 10)
        self.create_subscription(WrenchStamped, '/disturbance/wind', self._on_wind, 10)

        self.measured = None
        self.truth = None
        self.truth_time = None
        self.applied = (0.0, 0.0)
        self.wind = (0.0, 0.0)
        self.first_odom_time = None
        self.last_odom_time = None
        self.t0 = None
        self.t_prev = None
        self.rows = []
        self.true_path = Path()
        self.meas_path = Path()
        self.done = False
        self.timer = self.create_timer(1.0 / self.rate, self._step)
        self._publish_zone()

        self.get_logger().info(
            f'controller={self.controller_name} gains={gains} trajectory={self.trajectory_name} '
            f'(period {self.trajectory.period:.1f} s) duration={self.duration:.0f} s '
            f'saturation={self.saturation} -> logging to {self.log_path}.csv')

    # ------------------------------------------------------------------ helpers
    def _param(self, name, default):
        if not self.has_parameter(name):
            self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _pose_stamped(self, x, y, theta, stamp) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = stamp
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z = math.sin(theta / 2.0)
        msg.pose.orientation.w = math.cos(theta / 2.0)
        return msg

    def _saturate(self, v, w):
        if self.saturation == 'diamond':
            return saturate_diamond(v, w, self.v_wheel_max, self.half_track)
        if self.saturation == 'box':
            return saturate_box(v, w, self.box_v_max, self.box_w_max)
        return v, w

    def _publish_cmd(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.cmd_pub.publish(msg)

    # ---------------------------------------------------------------- callbacks
    def _on_odom(self, msg):
        self.measured = odom_to_state(msg)
        self.last_odom_time = self._now()
        if self.first_odom_time is None:
            self.first_odom_time = self.last_odom_time

    def _on_ground_truth(self, msg):
        self.truth = odom_to_state(msg)
        self.truth_time = self._now()
        if not self.publish_robot_tf:
            return
        # Draw the physical robot on the true path, independently of sensor noise
        # and wheel-odometry drift. robot_state_publisher supplies the body links.
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = self.frame_id
        transform.child_frame_id = 'base_footprint'
        pose = msg.pose.pose
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        self.robot_tf.sendTransform(transform)

    def _on_applied_cmd(self, msg):
        self.applied = (msg.twist.linear.x, msg.twist.angular.z)

    def _on_wind(self, msg):
        self.wind = (msg.wrench.force.x, msg.wrench.force.y)

    def _publish_zone(self):
        cx, cy, size = self.zone
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns, marker.id = 'zone', 0
        marker.type, marker.action = Marker.LINE_STRIP, Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.03
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.8, 0.1, 1.0
        h = size / 2.0
        for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h), (-h, -h)):
            marker.points.append(Point(x=cx + dx, y=cy + dy, z=0.0))
        self.zone_pub.publish(marker)

    def _publish_reference_path(self):
        path = Path()
        path.header.frame_id = self.frame_id
        path.header.stamp = self.get_clock().now().to_msg()
        n = max(2, int(self.duration / 0.2))
        for k in range(n + 1):
            ref = self.trajectory.sample(self.duration * k / n)
            path.poses.append(self._pose_stamped(ref.x, ref.y, ref.theta, path.header.stamp))
        self.ref_path_pub.publish(path)

    def _step(self):
        if self.done or self.measured is None:
            return
        now = self._now()
        if self.t0 is None:
            if now - self.first_odom_time < self.start_delay:
                return
            self.t0 = now
            self.controller.reset(self.trajectory.sample(0.0))
            if self.predictor is not None:
                self.predictor.reset()
            self._publish_reference_path()
            self.get_logger().info('Tracking started.' + (
                f' Delay predictor: {self.predictor.delay:.2f} s (reference '
                f'{self.predictor.lead:.2f} s ahead)' if self.predictor is not None else ''))
        t = now - self.t0
        if t > self.duration:
            self._finish()
            return
        dt = 1.0 / self.rate if self.t_prev is None else max(t - self.t_prev, 1e-4)
        self.t_prev = t

        ref = self.trajectory.sample(t)
        meas = self.measured
        silence = now - self.last_odom_time
        if 0.0 < self.safety_odom_timeout < silence and self.no_odometry == 'wait':
            self._publish_cmd(0.0, 0.0)
            self.controller.notify_applied(0.0, 0.0)
            self.get_logger().warn(
                f'No odometry for {silence:.1f} s: robot held still until it comes back '
                '(safety:=false)', throttle_duration_sec=2.0)
            return
        if 0.0 < self.safety_odom_timeout < silence:
            violation = (f'no odometry for {silence:.1f} s '
                         f'(safety.odom_timeout = {self.safety_odom_timeout} s)')
        else:
            violation = self._safety_violation(meas, ref)
        if violation:
            self.get_logger().error(f'Safety stop: {violation}. The robot is stopped.')
            self._finish(reason=violation)
            return
        if self.predictor is not None:
            # pose when this command acts, compared with the reference at that time
            v, w = self.controller.compute(dt, self.predictor.predict(now, meas),
                                           self.trajectory.sample(t + self.predictor.lead))
        else:
            v, w = self.controller.compute(dt, meas, ref)
        v, w = self._saturate(v, w)
        self.controller.notify_applied(v, w)
        if self.predictor is not None:
            self.predictor.record(now, v, w)
        self._publish_cmd(v, w)

        # Without a recent true pose (none on the real robot, or LiDAR pose withdrawn), the
        # measured pose is logged in its place
        fresh = self.truth is not None and now - self.truth_time < 0.5
        truth = self.truth if fresh else meas
        stamp = self.get_clock().now().to_msg()
        self.rows.append([t, ref.x, ref.y, ref.theta, ref.v, ref.w,
                          meas.x, meas.y, meas.theta, truth.x, truth.y, truth.theta,
                          v, w, self.applied[0], self.applied[1], self.wind[0], self.wind[1]])

        err = Vector3Stamped()
        err.header.stamp, err.header.frame_id = stamp, self.frame_id
        err.vector.x, err.vector.y = truth.x - ref.x, truth.y - ref.y
        err.vector.z = wrap_angle(truth.theta - ref.theta)
        self.error_pub.publish(err)
        self.ref_pose_pub.publish(self._pose_stamped(ref.x, ref.y, ref.theta, stamp))
        if len(self.rows) % max(1, int(self.rate / 5)) == 0:   # paths at ~5 Hz
            for path, pub, s in ((self.true_path, self.true_path_pub, truth),
                                 (self.meas_path, self.meas_path_pub, meas)):
                path.header.frame_id, path.header.stamp = self.frame_id, stamp
                path.poses.append(self._pose_stamped(s.x, s.y, s.theta, stamp))
                pub.publish(path)

    def _safety_violation(self, meas, ref):
        """Return why the run must stop, or None (pose measured by the controller)."""
        error = math.hypot(meas.x - ref.x, meas.y - ref.y)
        if 0.0 < self.safety_max_error < error:
            return f'tracking error {error:.2f} m > safety.max_error = {self.safety_max_error} m'
        cx, cy, size = self.zone
        outside = max(abs(meas.x - cx), abs(meas.y - cy)) - size / 2.0
        if self.safety_zone_margin >= 0.0 and outside > self.safety_zone_margin:
            return (f'robot {outside:.2f} m outside the {size} m robot area '
                    f'(safety.zone_margin = {self.safety_zone_margin} m)')
        return None

    def _finish(self, interrupted=False, reason=None):
        self.done = True
        try:
            for _ in range(3):
                self._publish_cmd(0.0, 0.0)
        except Exception:   # context already shut down (Ctrl+C)
            pass
        if len(self.rows) < 2:
            self.get_logger().warn('Run too short, nothing logged.')
            return
        os.makedirs(os.path.dirname(self.log_path), exist_ok=True)
        with open(self.log_path + '.csv', 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(CSV_FIELDS)
            writer.writerows(self.rows)
        cols = list(zip(*self.rows))
        t, xr, yr, xt, yt = cols[0], cols[1], cols[2], cols[9], cols[10]
        metrics = compute_metrics(t, [a - b for a, b in zip(xt, xr)],
                                  [a - b for a, b in zip(yt, yr)], cols[12], cols[13])
        with open(self.log_path + '.json', 'w') as f:
            json.dump({'controller': self.controller_name, 'trajectory': self.trajectory_name,
                       'metrics': metrics, 'safety_stop': reason}, f, indent=2)
        status = 'interrupted (partial run saved)' if interrupted else 'finished'
        if reason:
            status = f'stopped by safety ({reason}; partial run saved)'
        self.get_logger().info(f'Run {status}. {format_metrics(metrics)}')
        self.get_logger().info(f'Saved {self.log_path}.csv / .json '
                               f'(plot: ros2 run tb3_robust_control plot_results {self.log_path}.csv)')
        if self.plot_results:
            # A separate window remains available when the simulation shuts down.
            # Redirect its pipes so launch does not wait for the plot window to close.
            try:
                with open(self.log_path + '.plot.log', 'w') as log:
                    subprocess.Popen(
                        [sys.executable, '-m', 'tb3_robust_control.plot_results',
                         self.log_path + '.csv', '--save', self.log_path + '.png'],
                        stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                        start_new_session=True)
                self.get_logger().info(f'Result curves opening; PNG: {self.log_path}.png')
            except OSError as exc:
                self.get_logger().error(f'Could not open result curves: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = TrackingControllerNode()
    try:
        while rclpy.ok() and not (node.done and node.auto_shutdown):
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C reaches the node twice (terminal and launch): the second one must not
        # interrupt the saving of the partial run
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if not node.done:
            node._finish(interrupted=True)
    except RuntimeError:
        if rclpy.ok():
            raise
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if not node.done:
            node._finish(interrupted=True)
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
