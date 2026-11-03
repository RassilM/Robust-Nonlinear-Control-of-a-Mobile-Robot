"""ROS 2 node: rotate the LiDAR scan by a fixed yaw (LiDAR mounted rotated on the robot).

/scan -> /scan_rotated, with angle_min increased by `yaw` [rad]: the beams keep their ranges but
point `yaw` further counterclockwise, as if the LiDAR was mounted as in the robot model. The
yaw is measured with `ros2 run tb3_robust_control check_lidar_scale`.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def rotated(scan, yaw):
    """Copy of the scan with every beam turned by yaw (angles kept in [-pi, pi))."""
    out = LaserScan()
    out.header = scan.header
    out.angle_min = (scan.angle_min + yaw + math.pi) % (2.0 * math.pi) - math.pi
    out.angle_max = out.angle_min + (scan.angle_max - scan.angle_min)
    out.angle_increment = scan.angle_increment
    out.time_increment, out.scan_time = scan.time_increment, scan.scan_time
    out.range_min, out.range_max = scan.range_min, scan.range_max
    out.ranges, out.intensities = scan.ranges, scan.intensities
    return out


class ScanRotateNode(Node):

    def __init__(self):
        super().__init__('scan_rotate')
        self.yaw = self.declare_parameter('yaw', 0.0).value
        self.pub = self.create_publisher(LaserScan, '/scan_rotated', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda m: self.pub.publish(rotated(m, self.yaw)),
                                 qos_profile_sensor_data)
        self.get_logger().info(f'/scan -> /scan_rotated, turned by {math.degrees(self.yaw):+.1f} deg')


def main(args=None):
    rclpy.init(args=args)
    node = ScanRotateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
