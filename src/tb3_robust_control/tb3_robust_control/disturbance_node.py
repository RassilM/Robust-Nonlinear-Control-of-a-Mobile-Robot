"""ROS 2 node: injects disturbances and noise between the controller and the robot.

    controller --/cmd_vel_nominal--> [actuator disturbances] --/cmd_vel--> Gazebo
    controller <--/odom_measured---- [sensor noise]  <--/ground_truth/odom, /odom or /lidar/odom--
                                     [wind gust] --/world/<w>/wrench/persistent--> Gazebo

Every disturbance is configured with ROS parameters (see config/scenarios/*.yaml) and is
disabled by default. Times are measured from the first nominal command, i.e. from the
start of the tracking run.

Actuator side (what the robot really executes):
    v = gain_v * v_nom + bias_v + sine_amp_v sin(2 pi sine_freq t) + step_v [window] + N(0, noise_std_v)
    w = gain_w * w_nom + ... (same for w)
    then a pure delay `delay` [s] and a first-order lag of time constant `lag_tau` [s].
Sensor side (what the controller sees): the pose comes from the true pose of the robot
(`feedback: ground_truth`, like a motion capture system), from the wheel odometry
(`feedback: odom`, which drifts like on the real robot) or from the LiDAR localization of
lidar_pose_node (`feedback: lidar`, /lidar/odom), plus Gaussian noise on x, y, yaw,
v, w, a constant position bias and a yaw drift growing linearly in time.
With `anchor_odom: true` (real robot), the first odometry pose is taken as the spawn pose,
i.e. the start of the reference: the run starts wherever the robot has been placed.
With `publish_world_tf: true`, the node publishes the static transform world -> odom.
Physical: a horizontal force applied to the robot body by Gazebo (`wind.*` parameters):
    mode gust      one push of `force` during `duration` from `start`
    mode gusts     a push of `duration` every `period` seconds (`count` pushes, 0 = until the end)
    mode constant  a steady force from `start` (for `duration`, 0 = until the end)
    mode turbulent mean force + Gaussian fluctuations of std `std`, redrawn every `update_period`
The force (force_x, force_y) is expressed in the world frame (`frame: world`, e.g. a wind
from a fixed direction) or in the robot frame at the time it is applied (`frame: robot`,
e.g. force_y > 0 = push from the right side towards the left of the robot).
"""

from collections import deque
import math
import signal

from geometry_msgs.msg import TransformStamped, TwistStamped, WrenchStamped
from nav_msgs.msg import Odometry
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from tf2_ros import StaticTransformBroadcaster

try:    # Gazebo messages, only needed for the wind (a PC driving the real robot may lack them)
    from ros_gz_interfaces.msg import Entity, EntityWrench
except ImportError:
    Entity = EntityWrench = None

from .controller_node import yaw_from_quaternion

PARAMETERS = {
    'seed': 42,
    'feedback': 'ground_truth',
    'rate': 100.0,
    'cmd_timeout': 0.5,
    'spawn_x': 0.0, 'spawn_y': 0.0, 'spawn_yaw': 0.0,
    'anchor_odom': False,
    'cmd_out_topic': '/cmd_vel',
    'publish_world_tf': False,
    'world_name': 'rnc_world',
    'robot_name': 'burger',
    'actuator.gain_v': 1.0, 'actuator.gain_w': 1.0,
    'actuator.bias_v': 0.0, 'actuator.bias_w': 0.0,
    'actuator.sine_amp_v': 0.0, 'actuator.sine_amp_w': 0.0, 'actuator.sine_freq': 0.05,
    'actuator.step_v': 0.0, 'actuator.step_w': 0.0,
    'actuator.step_start': 60.0, 'actuator.step_duration': 10.0,
    'actuator.noise_std_v': 0.0, 'actuator.noise_std_w': 0.0,
    'actuator.delay': 0.0, 'actuator.lag_tau': 0.0,
    'sensor.pos_noise_std': 0.0, 'sensor.yaw_noise_std': 0.0,
    'sensor.vel_noise_std': 0.0, 'sensor.yaw_rate_noise_std': 0.0,
    'sensor.pos_bias_x': 0.0, 'sensor.pos_bias_y': 0.0, 'sensor.yaw_drift_rate': 0.0,
    'wind.enabled': False, 'wind.mode': 'gust', 'wind.frame': 'world',
    'wind.start': 70.0, 'wind.duration': 3.0, 'wind.force_x': 0.0, 'wind.force_y': 0.0,
    'wind.period': 20.0, 'wind.count': 0, 'wind.std': 0.0, 'wind.update_period': 0.5,
}
WIND_MODES = ('gust', 'gusts', 'constant', 'turbulent')
# Gazebo keeps every persistent wrench and resolves each one at every physics step: a turbulent
# wind sending a new increment every 0.5 s slowed the simulation down to half real time after
# 100 s. Beyond this number, the wrenches are cleared and the total force is sent again.
MAX_PERSISTENT_WRENCHES = 5


class DisturbanceInjectorNode(Node):

    def __init__(self):
        super().__init__('disturbance_injector')
        for name, default in PARAMETERS.items():   # dynamic typing: accept 1 as well as 1.0
            self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True))
        self.p = {name: self.get_parameter(name).value for name in PARAMETERS}
        self.rng = np.random.default_rng(self.p['seed'])
        if self.p['wind.mode'] not in WIND_MODES:
            raise ValueError(f'wind.mode must be one of {WIND_MODES}')
        if self.p['wind.frame'] not in ('world', 'robot'):
            raise ValueError("wind.frame must be 'world' or 'robot'")
        if self.p['wind.period'] <= 0.0 or self.p['wind.update_period'] <= 0.0:
            raise ValueError('wind.period and wind.update_period must be positive')
        for name in ('start', 'duration', 'std'):
            if not math.isfinite(self.p[f'wind.{name}']) or self.p[f'wind.{name}'] < 0.0:
                raise ValueError(f'wind.{name} must be finite and non-negative')
        for name in ('force_x', 'force_y', 'period', 'update_period'):
            if not math.isfinite(self.p[f'wind.{name}']):
                raise ValueError(f'wind.{name} must be finite')
        count = self.p['wind.count']
        if not isinstance(count, int) or isinstance(count, bool) or count < 0:
            raise ValueError('wind.count must be a non-negative integer')

        self.cmd_pub = self.create_publisher(TwistStamped, self.p['cmd_out_topic'], 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom_measured', 10)
        self.wind_pub = self.create_publisher(WrenchStamped, '/disturbance/wind', 10)
        world = self.p['world_name']
        if EntityWrench is not None:
            self.wrench_pub = self.create_publisher(
                EntityWrench, f'/world/{world}/wrench/persistent', 10)
            self.clear_pub = self.create_publisher(Entity, f'/world/{world}/wrench/clear', 10)
        elif self.p['wind.enabled']:
            raise RuntimeError('The wind needs ros_gz_interfaces (Gazebo): sudo apt install '
                               'ros-$ROS_DISTRO-ros-gz-interfaces')
        self.create_subscription(TwistStamped, '/cmd_vel_nominal', self._on_nominal, 10)
        if self.p['feedback'] == 'ground_truth':
            self.create_subscription(Odometry, '/ground_truth/odom',
                                     lambda msg: self._on_pose(msg, in_world_frame=True), 10)
        elif self.p['feedback'] in ('odom', 'lidar'):
            if self.p['feedback'] == 'odom':
                self.create_subscription(Odometry, '/odom',
                                         lambda msg: self._on_pose(msg, in_world_frame=False), 10)
            else:   # LiDAR localization (lidar_pose_node), already in the world frame
                self.create_subscription(Odometry, '/lidar/odom',
                                         lambda msg: self._on_pose(msg, in_world_frame=True,
                                                                   true_pose=False), 10)
            # Physical forces use the true heading even when the measured pose drifts.
            self.create_subscription(Odometry, '/ground_truth/odom', self._on_true_pose, 10)
        else:
            raise ValueError("feedback must be 'ground_truth', 'odom' or 'lidar'")

        self.nominal = (0.0, 0.0)
        self.last_nominal_time = None
        self.t0 = None
        self.queue = deque()          # (time, v, w) for the pure delay
        self.delayed = (0.0, 0.0)
        self.lagged = (0.0, 0.0)
        self.last_step_time = None
        self.wind_force = (0.0, 0.0)  # force currently applied by Gazebo (world frame)
        self.wind_key = None          # changes when the applied force must be recomputed
        self.n_persistent = 0         # persistent wrenches currently stored by Gazebo
        self.pending_force = None     # total force to send once a clear has been processed
        self.robot_yaw = self.p['spawn_yaw']  # true heading for robot-frame forces
        self.odom_origin = None       # first odometry pose (anchor_odom)
        self.static_tf = StaticTransformBroadcaster(self) if self.p['publish_world_tf'] else None
        if self.static_tf and not self.p['anchor_odom']:
            self._publish_world_tf((0.0, 0.0, 0.0))
        self.timer = self.create_timer(1.0 / self.p['rate'], self._step)
        active = [k for k, v in self.p.items()
                  if k.split('.')[0] in ('actuator', 'sensor', 'wind')
                  and v != PARAMETERS[k]]
        self.get_logger().info(f"Feedback: {self.p['feedback']}. Active disturbances: " + (', '.join(
            f'{k}={self.p[k]}' for k in active) if active else 'none (nominal)'))

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------------------------------------------------------- actuator side
    def _on_nominal(self, msg):
        now = self._now()
        if self.t0 is None:
            self.t0 = now
            if self.cmd_pub.get_subscription_count() == 0:
                self.get_logger().warn(
                    f"Nobody receives the commands on {self.p['cmd_out_topic']}: on the real "
                    'robot, start the watchdog (cmd_vel_watchdog.py) next to the bringup.')
        self.nominal = (msg.twist.linear.x, msg.twist.angular.z)
        self.last_nominal_time = now

    def _actuator_disturbance(self, t, v, w):
        a = self.p
        v = a['actuator.gain_v'] * v + a['actuator.bias_v']
        w = a['actuator.gain_w'] * w + a['actuator.bias_w']
        sine = math.sin(2.0 * math.pi * a['actuator.sine_freq'] * t)
        v += a['actuator.sine_amp_v'] * sine
        w += a['actuator.sine_amp_w'] * sine
        if a['actuator.step_start'] <= t < a['actuator.step_start'] + a['actuator.step_duration']:
            v += a['actuator.step_v']
            w += a['actuator.step_w']
        v += self._noise(a['actuator.noise_std_v'])
        w += self._noise(a['actuator.noise_std_w'])
        return v, w

    def _noise(self, std):
        return self.rng.normal(0.0, std) if std > 0.0 else 0.0

    def _step(self):
        now = self._now()
        if self.t0 is None:
            return
        t = now - self.t0
        dt = 1.0 / self.p['rate'] if self.last_step_time is None else now - self.last_step_time
        self.last_step_time = now

        stale = now - self.last_nominal_time > self.p['cmd_timeout']
        if stale:   # controller stopped (end of run): stop the robot, no disturbance
            if self.wind_force != (0.0, 0.0) or self.pending_force is not None:
                self._clear_wind()
            self._publish_wind()
            self.queue.clear()
            self.delayed = self.lagged = (0.0, 0.0)
            self._publish_cmd(0.0, 0.0)
            return

        self._update_wind(t)
        v, w = self._actuator_disturbance(t, *self.nominal)
        self.queue.append((now, v, w))
        while self.queue and now - self.queue[0][0] >= self.p['actuator.delay']:
            _, dv, dw = self.queue.popleft()
            self.delayed = (dv, dw)
        tau = self.p['actuator.lag_tau']
        if tau > 0.0:
            a = dt / (tau + dt)
            self.lagged = tuple(y + a * (u - y) for y, u in zip(self.lagged, self.delayed))
        else:
            self.lagged = self.delayed
        self._publish_cmd(*self.lagged)

    def _publish_cmd(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.cmd_pub.publish(msg)

    # ------------------------------------------------------- wind / external force
    def _wind_segment(self, t):
        """Return (active, key); the force is recomputed whenever the key changes."""
        a = self.p
        if not a['wind.enabled'] or t < a['wind.start']:
            return False, None
        dt0 = t - a['wind.start']
        mode, duration = a['wind.mode'], a['wind.duration']
        if mode == 'gust':
            return dt0 < duration, 0
        if mode == 'gusts':
            k = int(dt0 // a['wind.period'])
            active = (dt0 - k * a['wind.period'] < duration
                      and (a['wind.count'] <= 0 or k < a['wind.count']))
            return active, k
        # constant / turbulent: redrawn (turbulent) or re-oriented (robot frame) periodically
        active = duration == 0.0 or dt0 < duration
        varying = mode == 'turbulent' or a['wind.frame'] == 'robot'
        return active, int(dt0 // a['wind.update_period']) if varying else 0

    def _update_wind(self, t):
        a = self.p
        active, key = self._wind_segment(t)
        if not active:
            if self.wind_force != (0.0, 0.0) or self.pending_force is not None:
                self._clear_wind()
                self.get_logger().info('External force OFF')
            self.wind_key = None
        elif key != self.wind_key:
            fx, fy = float(a['wind.force_x']), float(a['wind.force_y'])
            if a['wind.mode'] == 'turbulent':
                fx += self._noise(a['wind.std'])
                fy += self._noise(a['wind.std'])
            if a['wind.frame'] == 'robot':
                c, s = math.cos(self.robot_yaw), math.sin(self.robot_yaw)
                fx, fy = c * fx - s * fy, s * fx + c * fy
            was_off = self.wind_force == (0.0, 0.0) and self.pending_force is None
            if self.n_persistent >= MAX_PERSISTENT_WRENCHES:
                # Clear now and send the total force at the next step, after the clear
                self._clear_wind()
                self.pending_force = (fx, fy)
            else:
                # Gazebo adds up persistent wrenches: send the difference with the current force
                self._send_wrench(fx - self.wind_force[0], fy - self.wind_force[1])
                self.wind_force = (fx, fy)
            self.wind_key = key
            if was_off:
                self.get_logger().info(
                    f"External force ON ({a['wind.mode']}): F=({fx:.1f}, {fy:.1f}) N in the world frame")
        elif self.pending_force is not None:
            self._send_wrench(*self.pending_force)
            self.wind_force, self.pending_force = self.pending_force, None
        self._publish_wind()

    def _send_wrench(self, fx, fy):
        msg = EntityWrench()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.entity.name = self.p['robot_name']
        msg.entity.type = Entity.MODEL
        msg.wrench.force.x, msg.wrench.force.y = float(fx), float(fy)
        self.wrench_pub.publish(msg)
        self.n_persistent += 1

    def _clear_wind(self):
        """Remove every persistent force applied to the robot."""
        msg = Entity()
        msg.name = self.p['robot_name']
        msg.type = Entity.MODEL
        self.clear_pub.publish(msg)
        self.wind_force = (0.0, 0.0)
        self.wind_key = None
        self.n_persistent = 0
        self.pending_force = None

    def _publish_wind(self):
        out = WrenchStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'world'
        out.wrench.force.x, out.wrench.force.y = self.wind_force
        self.wind_pub.publish(out)

    # ----------------------------------------------------------------- sensor side
    def _on_true_pose(self, msg: Odometry):
        self.robot_yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def _on_pose(self, msg: Odometry, in_world_frame: bool, true_pose: bool = True):
        """Express the pose in the world frame and add measurement errors.

        The wheel odometry starts at the spawn pose; the ground truth is already in the
        world frame. Velocities are in the robot body frame in both cases.
        """
        a = self.p
        t = 0.0 if self.t0 is None else self._now() - self.t0
        x0, y0, yaw0 = (0.0, 0.0, 0.0) if in_world_frame else (
            a['spawn_x'], a['spawn_y'], a['spawn_yaw'])
        px, py = msg.pose.pose.position.x, msg.pose.pose.position.y
        pyaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if not in_world_frame and a['anchor_odom']:
            if self.odom_origin is None:
                self.odom_origin = (px, py, pyaw)
                self.get_logger().info(
                    f'Odometry anchored: robot pose ({px:.3f}, {py:.3f}, {pyaw:.3f}) in odom = '
                    f"start of the reference ({x0:.3f}, {y0:.3f}, {yaw0:.3f}) in world")
                if self.static_tf:
                    self._publish_world_tf(self.odom_origin)
            px, py, pyaw = relative_pose(self.odom_origin, (px, py, pyaw))
        c, s = math.cos(yaw0), math.sin(yaw0)
        x = x0 + c * px - s * py + a['sensor.pos_bias_x']
        y = y0 + s * px + c * py + a['sensor.pos_bias_y']
        yaw = yaw0 + pyaw
        if in_world_frame and true_pose:
            self._on_true_pose(msg)
        yaw += a['sensor.yaw_drift_rate'] * t
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        if self.t0 is not None:   # noise only once the run has started
            x += self._noise(a['sensor.pos_noise_std'])
            y += self._noise(a['sensor.pos_noise_std'])
            yaw += self._noise(a['sensor.yaw_noise_std'])
            v += self._noise(a['sensor.vel_noise_std'])
            w += self._noise(a['sensor.yaw_rate_noise_std'])
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'world'
        out.child_frame_id = msg.child_frame_id
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z = math.sin(yaw / 2.0)
        out.pose.pose.orientation.w = math.cos(yaw / 2.0)
        out.twist.twist.linear.x, out.twist.twist.angular.z = v, w
        self.odom_pub.publish(out)

    def _publish_world_tf(self, origin):
        """Static transform world -> odom: the odometry pose `origin` is the spawn pose."""
        a = self.p
        ox, oy, oyaw = origin
        yaw = a['spawn_yaw'] - oyaw
        c, s = math.cos(yaw), math.sin(yaw)
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = 'world', 'odom'
        msg.transform.translation.x = a['spawn_x'] - (c * ox - s * oy)
        msg.transform.translation.y = a['spawn_y'] - (s * ox + c * oy)
        msg.transform.rotation.z = math.sin(yaw / 2.0)
        msg.transform.rotation.w = math.cos(yaw / 2.0)
        self.static_tf.sendTransform(msg)

    def stop_robot(self):
        """Send zero velocity a few times (end of the program, real robot safety)."""
        for _ in range(3):
            self._publish_cmd(0.0, 0.0)


def relative_pose(origin, pose):
    """Pose expressed in the frame of the pose `origin` (x, y, yaw)."""
    ox, oy, oyaw = origin
    x, y, yaw = pose
    c, s = math.cos(oyaw), math.sin(oyaw)
    dx, dy = x - ox, y - oy
    return c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(yaw - oyaw), math.cos(yaw - oyaw))


def interrupt_on_signals():
    """Raise KeyboardInterrupt on SIGINT and SIGTERM, even when the process was started with
    SIGINT ignored (background job): the robot must always receive the final zero velocity."""
    def handler(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, handler)
    signal.signal(signal.SIGTERM, handler)


def main(args=None):
    # Ctrl+C is handled here (not by rclpy) so that the context is still valid when the
    # zero velocity command is sent to the robot.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    interrupt_on_signals()
    node = DisturbanceInjectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # A queued subscription can be taken while the signal handler shuts down
        # the ROS context. Preserve runtime failures while the context is active.
        if rclpy.ok():
            raise
    finally:
        # Ctrl+C reaches the node twice (terminal and launch): ignore the second one
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            node.stop_robot()
            if node.wind_force != (0.0, 0.0):
                node._clear_wind()
        except Exception:   # context already shut down
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
