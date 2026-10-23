"""ROS 2 node: pose of the real robot from LiDAR SLAM, published as the 'true' pose.

slam_toolbox (config/slam_lidar.yaml) matches the LiDAR scans with the map of the room it
builds during the run, and corrects the wheel odometry (transform map -> odom). Unlike the
odometry, this pose sees the robot slide (pushes, wind). This node reads map -> base_footprint
and publishes it on /ground_truth/odom (nav_msgs/Odometry, world frame), so that the controller
logs it as the true pose, or uses it as feedback (robot.launch.py feedback:=lidar).

Like the odometry in disturbance_node (anchor_odom), the first pose, taken while the robot is
at rest, is the start of the reference (spawn_x, spawn_y, spawn_yaw). The static transform
world -> map is published for RViz. The velocities are copied from /odom.

Consistency check: over windows of 2 s, the distance travelled according to the LiDAR must stay
close to the one of the odometry (a slip only adds a few cm). If, after 0.5 m, the ratio of the
two leaves [0.8, 1.25] (wrong LiDAR model or range scale, failing scan matching), the pose is no
longer published: with feedback:=lidar the controller then stops the robot (no odometry).
"""

import math
import signal

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

from .controller_node import yaw_from_quaternion
from .disturbance_node import relative_pose

REST_SPEED = 0.005      # [m/s]   the robot is at rest below these velocities...
REST_YAW_RATE = 0.02    # [rad/s]
REST_TIME = 0.3         # [s]     ... for this time
CHECK_WINDOW = 2.0      # [s]   consistency check between the LiDAR and odometry distances
CHECK_MIN_MOVE = 0.1    # [m]   windows where the odometry moved less are ignored
CHECK_AFTER = 0.5       # [m]   odometry distance before the ratio is judged
CHECK_RATIO = (0.8, 1.25)


def compose(a, b):
    """Pose b expressed in the frame of pose a, back to a's parent frame: a o b."""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    yaw = math.atan2(math.sin(ath + bth), math.cos(ath + bth))
    return ax + c * bx - s * by, ay + s * bx + c * by, yaw


class LidarPoseNode(Node):

    def __init__(self):
        super().__init__('lidar_pose')
        self.spawn = tuple(self.declare_parameter(name, 0.0).value
                           for name in ('spawn_x', 'spawn_y', 'spawn_yaw'))
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        rate = self.declare_parameter('rate', 30.0).value
        self.tf_buffer = Buffer()
        TransformListener(self.tf_buffer, self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, '/ground_truth/odom', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.twist = (0.0, 0.0)
        self.odom_xy = None
        self.window = None          # (start time, odometry xy, LiDAR xy)
        self.moved = [0.0, 0.0]     # distances travelled over the windows: odometry, LiDAR
        self.inconsistent = False
        self.rest_since = None
        self.origin = None          # map pose of the robot at the start of the run
        self.waiting_logged = 0
        self.create_timer(1.0 / rate, self._step)

    def _on_odom(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        at_rest = abs(self.twist[0]) < REST_SPEED and abs(self.twist[1]) < REST_YAW_RATE
        if not at_rest:
            self.rest_since = None
        elif self.rest_since is None:
            self.rest_since = now

    def _map_pose(self):
        try:
            tr = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except Exception:   # SLAM not started yet
            return None
        t = tr.transform
        return t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation), tr.header.stamp

    def _step(self):
        pose = self._map_pose()
        if pose is None:
            if self.waiting_logged % 90 == 0:
                self.get_logger().info(f'Waiting for the SLAM transform {self.map_frame} -> '
                                       f'{self.base_frame}...')
            self.waiting_logged += 1
            return
        x, y, yaw, stamp = pose
        if self.origin is None:
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.rest_since is None or now - self.rest_since < REST_TIME:
                return      # anchor only while the robot stands still
            self.origin = (x, y, yaw)
            self._publish_world_tf()
            self.get_logger().info(
                f'LiDAR pose anchored: ({x:.3f}, {y:.3f}, {yaw:.3f}) in {self.map_frame} = start '
                f'of the reference {tuple(round(v, 3) for v in self.spawn)} in world')
        if self.inconsistent or not self._consistent((x, y)):
            return
        wx, wy, wyaw = compose(self.spawn, relative_pose(self.origin, (x, y, yaw)))
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = wx, wy
        msg.pose.pose.orientation.z = math.sin(wyaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(wyaw / 2.0)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = self.twist
        self.pub.publish(msg)

    def _consistent(self, lidar_xy):
        """Compare the distances travelled according to the LiDAR and to the odometry."""
        if self.odom_xy is None:
            return True
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.window is None:
            self.window = (now, self.odom_xy, lidar_xy)
            return True
        t0, odom0, lidar0 = self.window
        if now - t0 < CHECK_WINDOW:
            return True
        d_odom = math.dist(self.odom_xy, odom0)
        if d_odom >= CHECK_MIN_MOVE:
            self.moved[0] += d_odom
            self.moved[1] += math.dist(lidar_xy, lidar0)
        self.window = (now, self.odom_xy, lidar_xy)
        if self.moved[0] < CHECK_AFTER:
            return True
        ratio = self.moved[1] / self.moved[0]
        if CHECK_RATIO[0] <= ratio <= CHECK_RATIO[1]:
            return True
        self.inconsistent = True
        self.get_logger().error(
            f'The LiDAR pose moved {100 * ratio:.0f} % of the distance measured by the odometry: '
            'wrong LiDAR model (LDS_MODEL) or range scale, or failing scan matching. The LiDAR '
            'pose is no longer published (with feedback:=lidar, the robot stops).')
        return False

    def _publish_world_tf(self):
        """Static transform world -> map such that the start pose in map is the spawn pose."""
        tx, ty, tyaw = compose(self.spawn, relative_pose(self.origin, (0.0, 0.0, 0.0)))
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = 'world', self.map_frame
        msg.transform.translation.x, msg.transform.translation.y = tx, ty
        msg.transform.rotation.z = math.sin(tyaw / 2.0)
        msg.transform.rotation.w = math.cos(tyaw / 2.0)
        self.static_tf.sendTransform(msg)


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
