"""ROS 2 node: pose of the real robot from the LiDAR, published as the 'true' pose.

Each scan is matched with the previous ones (lidar_localization: ICP on recent keyframes,
starting from the wheel odometry). Unlike the odometry, this pose sees the robot slide (pushes,
wind). It is published on /lidar/odom (nav_msgs/Odometry, world frame) at the rate of the
odometry: on the real robot the controller logs it as the true pose, and with feedback:=lidar
(robot or simulation) the controller uses it. The corrections of the scan matching (a jump at
each scan) are spread over `smoothing` seconds (PoseSmoother): fed back raw, they made the
angular velocity command of the real robot oscillate. Parameter `fusion` (pose_fusion): smoother
(that fixed time constant), adaptive (time constant following the quality of each scan) or ekf
(Kalman filter of the odometry and the LiDAR; its covariance is published with the pose).
With publish_tf, the transform world -> odom is published for RViz (real robot; in Gazebo, RViz
shows the robot at its true pose).

With imu_odometry (simulation), the odometry used as the prior is recomputed like the driver of
the real robot does: wheel speed (/odom twist) integrated along the IMU heading (/imu). Gazebo's
DiffDrive odometry takes its heading from the wheels, which drifts when they slip.

Like the odometry in disturbance_node (anchor_odom), the pose of the first scan, taken while the
robot is at rest, is the start of the reference (spawn_x, spawn_y, spawn_yaw). The velocities
are copied from /odom.

Consistency check (warning only): over windows of 2 s, the distance travelled according to the
LiDAR is compared with the one of the odometry. When 3 windows in a row (6 s) all leave
[0.8, 1.25] on the same side, a warning is logged and the LiDAR pose is kept. A wrong LiDAR range
scale or a failing scan matching (slam_toolbox shrank the path to 60 %) changes every window from
the first metre, but so do the wheels as long as a blower holds the robot: they turn, the robot
does not move (27 to 58 % in the windows of the real runs). Withdrawing the LiDAR pose then
(rule of the runs of 9 December 2026) lost the slides for the rest of the lap, from 24 to 34 s:
the robot ended 11 cm from its start while RViz, showing the odometry, put it back on it.

Lost localization: after a slide larger than the scan matching follows, the localization searches
the pose around the odometry (lidar_localization, relocalization, logged as a warning). If no
scan is matched for `lost_timeout` seconds even so, the LiDAR is withdrawn.

Withdrawn LiDAR (error in the log): the published pose then follows the wheel odometry from the
last LiDAR pose (dead reckoning, the world -> odom correction is frozen), until the end of the run.
With feedback:=lidar the robot keeps tracking like with feedback:=odom: its slides are no longer
corrected, and after a lost localization the figure-eight is shifted by the slide that was not
found. Publishing nothing made the controller stop the robot (Safety stop: no odometry); on the
real robot, a strong blower then ended the run. In the log of the run, the 'true' pose is this
odometry from then on.
"""

import bisect
import math
import signal

import numpy as np

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from .controller_node import yaw_from_quaternion
from .lidar_localization import (compose, inverse, LidarLocalization, LocalizationConfig,
                                 scan_time_reference, scan_to_points)
from .pose_fusion import describe, make_fusion

REST_SPEED = 0.005      # [m/s]   the robot is at rest below these velocities...
REST_YAW_RATE = 0.02    # [rad/s]
REST_TIME = 0.3         # [s]     ... for this time
CHECK_WINDOW = 2.0      # [s]   consistency check between the LiDAR and odometry distances
CHECK_MIN_MOVE = 0.1    # [m]   windows where the odometry moved less are ignored
CHECK_RATIO = (0.8, 1.25)
CHECK_WINDOWS = 3       # windows in a row out of CHECK_RATIO (same side): warning
ODOM_HISTORY = 3.0      # [s]   odometry kept to interpolate it at the scan times
FALLBACK = ('From now on the pose follows the wheel odometry from the last LiDAR pose: the robot '
            'keeps tracking, but its slides are no longer corrected.')


def stamp_seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class LidarPoseNode(Node):

    def __init__(self):
        super().__init__('lidar_pose')
        self.spawn = tuple(self.declare_parameter(name, 0.0).value
                           for name in ('spawn_x', 'spawn_y', 'spawn_yaw'))
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        # Pose of the LiDAR on the robot; base_footprint -> base_scan from TF when available
        self.lidar_mount = [self.declare_parameter('lidar_x', -0.032).value, 0.0, 0.0]
        self.lidar_yaw = self.declare_parameter('lidar_yaw', 0.0).value
        self.mount_from_tf = False
        self.tf_buffer = Buffer()
        TransformListener(self.tf_buffer, self)
        self.tf = TransformBroadcaster(self) if self.declare_parameter('publish_tf', True).value \
            else None
        self.pub = self.create_publisher(Odometry, '/lidar/odom', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.imu_odometry = self.declare_parameter('imu_odometry', False).value
        self.imu_yaw = None
        if self.imu_odometry:
            self.create_subscription(
                Imu, '/imu', lambda m: setattr(self, 'imu_yaw', yaw_from_quaternion(m.orientation)),
                qos_profile_sensor_data)
        defaults = LocalizationConfig()
        self.localization = LidarLocalization(LocalizationConfig(
            keyframe_distance=self.declare_parameter(
                'keyframe_distance', defaults.keyframe_distance).value,
            keyframe_angle=self.declare_parameter('keyframe_angle', defaults.keyframe_angle).value,
            keyframes=self.declare_parameter('keyframes', defaults.keyframes).value))
        # smoother | adaptive | ekf, and the time constant [s] of the smoothers (0 = none)
        self.fusion = make_fusion(self.declare_parameter('fusion', 'smoother').value,
                                  self.declare_parameter('smoothing', 0.5).value)
        self.scan = None            # ScanMatch of a scan matched since the last published pose
        self.get_logger().info(
            f'LiDAR localization: {describe(self.fusion)}, '
            f'{self.localization.cfg.keyframes} keyframes, odometry taken at mid-scan')
        self.odom = []              # (stamp, x, y, yaw), robot clock
        self.twist = (0.0, 0.0)
        self.rest_since = None
        self.window = None          # (start time, odometry xy, LiDAR xy)
        self.out = []               # last windows out of CHECK_RATIO, same side: (odometry, LiDAR)
        self.last_report = None
        # Lost localization: no scan accepted (even by a relocalization) for lost_timeout [s]
        self.lost_timeout = self.declare_parameter('lost_timeout', 3.0).value
        self.last_accepted = None
        self.lost = False
        self.relocalizations_reported = 0
        self.dead_reckoning = None  # world <- odom correction, frozen when the LiDAR is withdrawn

    # ---------------------------------------------------------------- callbacks
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg):
        p = msg.pose.pose
        t = stamp_seconds(msg.header.stamp)
        if not self.imu_odometry:
            self.odom.append((t, p.position.x, p.position.y, yaw_from_quaternion(p.orientation)))
        elif self.imu_yaw is not None:
            # wheel speed along the IMU heading, as the TurtleBot3 driver does (use_imu)
            t0, x, y, _ = self.odom[-1] if self.odom else (t, 0.0, 0.0, 0.0)
            v = msg.twist.twist.linear.x
            self.odom.append((t, x + v * (t - t0) * math.cos(self.imu_yaw),
                              y + v * (t - t0) * math.sin(self.imu_yaw), self.imu_yaw))
        while self.odom and self.odom[-1][0] - self.odom[0][0] > ODOM_HISTORY:
            self.odom.pop(0)
        self.twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        at_rest = abs(self.twist[0]) < REST_SPEED and abs(self.twist[1]) < REST_YAW_RATE
        if not at_rest:
            self.rest_since = None
        elif self.rest_since is None:
            self.rest_since = self._now()
        self._publish()

    def _on_scan(self, msg):
        odom = self._odom_at(scan_time_reference(stamp_seconds(msg.header.stamp), msg.scan_time,
                                                 msg.time_increment, len(msg.ranges)))
        if odom is None:
            return
        if self.localization.pose is None:
            if self.rest_since is None or self._now() - self.rest_since < REST_TIME:
                return      # the first scan (start of the reference) is taken at rest
            self._read_mount()
            self.get_logger().info(
                f'LiDAR pose anchored on the start of the reference '
                f'{tuple(round(v, 3) for v in self.spawn)} (LiDAR at {self._mount()} on the robot)')
        points = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                                msg.range_max, self._mount())
        loc = self.localization
        loc.update(points, odom)
        self.scan = loc.last_match
        now = self._now()
        if len(loc.relocalizations) > self.relocalizations_reported:
            self.relocalizations_reported = len(loc.relocalizations)
            dx, dy, dth = loc.relocalizations[-1]
            self.get_logger().warn(
                f'LiDAR pose relocalized: correction of {100 * math.hypot(dx, dy):.0f} cm and '
                f'{math.degrees(dth):.0f} deg (slide larger than the scan matching follows from one '
                'scan to the next, or accumulated while the scans were masked)')
        if self.scan is None or self.scan.accepted:
            self.last_accepted = now
        elif now - self.last_accepted > self.lost_timeout and self.dead_reckoning is None:
            self.lost = True
            self.get_logger().error(
                f'LiDAR localization lost: no scan matched for {now - self.last_accepted:.1f} s, '
                f'even searching {loc.cfg.relocalize_radius:.1f} m and '
                f'{math.degrees(loc.cfg.relocalize_angle):.0f} deg around the odometry (robot '
                f'moved too far, or LiDAR masked). {FALLBACK}')
        if self.last_report is None or now - self.last_report > 10.0:
            self.last_report = now
            loc = self.localization
            self.get_logger().info(f'scan matching: {loc.accepted} accepted, {loc.rejected} '
                                   f'rejected, {len(loc.keyframes)} keyframes')

    # ------------------------------------------------------------------ helpers
    def _read_mount(self):
        try:
            tr = self.tf_buffer.lookup_transform(self.base_frame, 'base_scan', Time())
            t = tr.transform
            self.lidar_mount = [t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation)]
            self.mount_from_tf = True
        except Exception:   # no TF of the LiDAR: default Burger mounting
            pass

    def _mount(self):
        x, y, yaw = self.lidar_mount
        return round(x, 3), round(y, 3), round(yaw + self.lidar_yaw, 3)

    def _odom_at(self, t):
        """Odometry pose interpolated at time t (robot clock), None if out of the history."""
        times = [o[0] for o in self.odom]
        i = bisect.bisect_left(times, t)
        if i == 0 or i == len(times):
            return self.odom[-1][1:] if self.odom and 0.0 <= t - times[-1] < 0.1 else None
        (ta, xa, ya, tha), (tb, xb, yb, thb) = self.odom[i - 1], self.odom[i]
        f = (t - ta) / max(tb - ta, 1e-9)
        dth = math.atan2(math.sin(thb - tha), math.cos(thb - tha))
        return xa + f * (xb - xa), ya + f * (yb - ya), tha + f * dth

    def _publish(self):
        """LiDAR pose at the last odometry, in the world frame, and world -> odom."""
        loc = self.localization
        if loc.pose is None or not self.odom:
            return
        odom = self.odom[-1][1:]
        if self.dead_reckoning is None:
            pose = self.fusion.update(self.odom[-1][0], odom, loc.pose_at(odom), self.scan)
            self.scan = None
            self._check_scale(odom[:2], pose[:2])
            if self.lost:
                self.dead_reckoning = compose(pose, inverse(odom))     # LiDAR withdrawn
        if self.dead_reckoning is not None:
            pose = compose(self.dead_reckoning, odom)
        wx, wy, wyaw = compose(self.spawn, pose)
        stamp = self.get_clock().now().to_msg()
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'world'
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = wx, wy
        msg.pose.pose.orientation.z = math.sin(wyaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(wyaw / 2.0)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = self.twist
        cov = getattr(self.fusion, 'covariance', None) if self.dead_reckoning is None else None
        if cov is not None:     # x, y, yaw of the 6 x 6 covariance, in the world frame
            c, s = math.cos(self.spawn[2]), math.sin(self.spawn[2])
            rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
            cov = rot @ cov @ rot.T
            for i, a in enumerate((0, 1, 5)):
                for j, b in enumerate((0, 1, 5)):
                    msg.pose.covariance[6 * a + b] = float(cov[i, j])
        self.pub.publish(msg)
        if self.tf is None:
            return
        tx, ty, tyaw = compose(self.spawn, compose(pose, inverse(odom)))
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id, tf.child_frame_id = 'world', 'odom'
        tf.transform.translation.x, tf.transform.translation.y = tx, ty
        tf.transform.rotation.z = math.sin(tyaw / 2.0)
        tf.transform.rotation.w = math.cos(tyaw / 2.0)
        self.tf.sendTransform(tf)

    def _check_scale(self, odom_xy, lidar_xy):
        """Compare the distances travelled according to the LiDAR and to the odometry.

        Returns True (and logs a warning, once per episode) when CHECK_WINDOWS windows in a row
        disagree on the same side. The LiDAR pose is kept.
        """
        now = self._now()
        if self.window is None:
            self.window = (now, odom_xy, lidar_xy)
            return False
        t0, odom0, lidar0 = self.window
        if now - t0 < CHECK_WINDOW:
            return False
        self.window = (now, odom_xy, lidar_xy)
        d_odom, d_lidar = math.dist(odom_xy, odom0), math.dist(lidar_xy, lidar0)
        if d_odom < CHECK_MIN_MOVE:
            return False
        ratio = d_lidar / d_odom
        if CHECK_RATIO[0] <= ratio <= CHECK_RATIO[1]:
            self.out = []
            return False
        if self.out and (d_lidar < d_odom) != (self.out[-1][1] < self.out[-1][0]):
            self.out = []               # shorter then longer: not a scale error
        self.out.append((d_odom, d_lidar))
        if len(self.out) != CHECK_WINDOWS:
            return False
        ratio = sum(d for _, d in self.out) / sum(d for d, _ in self.out)
        self.get_logger().warn(
            f'The LiDAR pose moved {100 * ratio:.0f} % of the distance measured by the odometry '
            f'for {CHECK_WINDOWS * CHECK_WINDOW:.0f} s: wheels slipping (robot held by the wind), '
            'or, if this comes back all along the run, wrong LiDAR mounting or range scale '
            '(check_lidar_scale). The LiDAR pose is kept.')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = LidarPoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # Ctrl+C arrives twice (terminal, launch)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
