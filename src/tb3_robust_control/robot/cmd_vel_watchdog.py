#!/usr/bin/env python3
"""Velocity watchdog, to run ON THE ROBOT (Raspberry Pi), next to turtlebot3_bringup.

    python3 cmd_vel_watchdog.py

Relays /cmd_vel_watchdog (commands sent by the PC, geometry_msgs/TwistStamped) to /cmd_vel and
sends zero velocity when no command has arrived for 0.3 s. The TurtleBot3 firmware only stops
the motors when the driver on the Raspberry Pi stops: if the Wi-Fi between the PC and the robot
drops, the robot would otherwise keep the last velocity it received.

The message type of /cmd_vel is the one of the TurtleBot3 driver (turtlebot3_node): Twist on
ROS 2 Humble, TwistStamped on Jazzy (`--type twist|stamped` to force it, e.g. for a driver with
another node name). Nothing is relayed before the driver is found.
Needs only ROS 2 (rclpy, Humble or newer), no build.
"""

import argparse
import signal
import sys

from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node

TIMEOUT = 0.3   # [s] stop the robot after this time without command
RATE = 20.0     # [Hz] watchdog check
TYPES = {'geometry_msgs/msg/Twist': Twist, 'geometry_msgs/msg/TwistStamped': TwistStamped}


def driver_message_type(subscriptions):
    """Twist or TwistStamped: type of the subscription of the TurtleBot3 driver (turtlebot3_node)
    to /cmd_vel, from a TopicEndpointInfo list; None while the driver is not running."""
    for info in subscriptions:
        if info.node_name == 'turtlebot3_node' and info.topic_type in TYPES:
            return TYPES[info.topic_type]
    return None


class Watchdog(Node):

    def __init__(self, forced_type=None):
        super().__init__('cmd_vel_watchdog')
        self.msg_type = forced_type
        self.pub = None
        self.last = None
        self.stopped = True
        self.waiting_logged = 0
        self.create_subscription(TwistStamped, '/cmd_vel_watchdog', self.on_cmd, 10)
        self.create_timer(1.0 / RATE, self.check)
        if forced_type:
            self._create_publisher()

    def _create_publisher(self):
        self.pub = self.create_publisher(self.msg_type, '/cmd_vel', 10)
        self.get_logger().info(
            f'Relaying /cmd_vel_watchdog -> /cmd_vel ({self.msg_type.__name__}), robot stopped '
            f'after {TIMEOUT} s without command.')

    def on_cmd(self, msg):
        if self.pub is None:
            return     # driver not found yet: never move the robot blindly
        self.last = self.get_clock().now()
        if self.stopped:
            self.get_logger().info('Commands received from the PC.')
        self.stopped = False
        self.pub.publish(msg.twist if self.msg_type is Twist else msg)

    def check(self):
        if self.pub is None:
            self.msg_type = driver_message_type(self.get_subscriptions_info_by_topic('/cmd_vel'))
            if self.msg_type:
                self._create_publisher()
            elif self.waiting_logged % int(5 * RATE) == 0:
                self.get_logger().warn('Waiting for the TurtleBot3 driver (turtlebot3_node) on '
                                       '/cmd_vel: ros2 launch turtlebot3_bringup robot.launch.py')
            self.waiting_logged += 1
            return
        if self.stopped or self.last is None:
            return
        silence = (self.get_clock().now() - self.last).nanoseconds * 1e-9
        if silence > TIMEOUT:
            self.stop()
            self.get_logger().warn(f'No command for {silence:.1f} s: robot stopped.')

    def stop(self):
        if self.pub is None:
            return
        for _ in range(3):
            if self.msg_type is Twist:
                self.pub.publish(Twist())
            else:
                msg = TwistStamped()
                msg.header.frame_id = 'base_footprint'
                msg.header.stamp = self.get_clock().now().to_msg()
                self.pub.publish(msg)
        self.stopped = True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--type', choices=['twist', 'stamped'],
                        help='message type of /cmd_vel (default: the one of the TurtleBot3 driver)')
    args, _ = parser.parse_known_args(argv)   # the other arguments are left to ROS
    forced = {'twist': Twist, 'stamped': TwistStamped, None: None}[args.type]

    rclpy.init()

    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)     # also when started in the background
    signal.signal(signal.SIGTERM, interrupt)
    node = Watchdog(forced)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stop()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:   # already shut down
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
