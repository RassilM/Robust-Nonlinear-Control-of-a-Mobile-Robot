#!/usr/bin/env python3
"""Velocity watchdog, to run ON THE ROBOT (Raspberry Pi), next to turtlebot3_bringup.

    python3 cmd_vel_watchdog.py

Relays /cmd_vel_watchdog (commands sent by the PC) to /cmd_vel and sends zero velocity when
no command has arrived for 0.3 s. The TurtleBot3 firmware only stops the motors when the
driver on the Raspberry Pi stops: if the Wi-Fi between the PC and the robot drops, the robot
would otherwise keep the last velocity it received. Needs only ROS 2 (rclpy), no build.
"""

import signal
import sys

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

TIMEOUT = 0.3   # [s]
RATE = 20.0     # [Hz] watchdog check


class Watchdog(Node):

    def __init__(self):
        super().__init__('cmd_vel_watchdog')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(TwistStamped, '/cmd_vel_watchdog', self.on_cmd, 10)
        self.last = None
        self.stopped = True
        self.create_timer(1.0 / RATE, self.check)
        self.get_logger().info(f'Relaying /cmd_vel_watchdog -> /cmd_vel, stop after {TIMEOUT} s '
                               'without command.')

    def on_cmd(self, msg):
        self.last = self.get_clock().now()
        if self.stopped:
            self.get_logger().info('Commands received from the PC.')
        self.stopped = False
        self.pub.publish(msg)

    def check(self):
        if self.stopped or self.last is None:
            return
        silence = (self.get_clock().now() - self.last).nanoseconds * 1e-9
        if silence > TIMEOUT:
            self.stop()
            self.get_logger().warn(f'No command for {silence:.1f} s: robot stopped.')

    def stop(self):
        msg = TwistStamped()
        msg.header.frame_id = 'base_footprint'
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(msg)
        self.stopped = True


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)     # also when started in the background
    signal.signal(signal.SIGTERM, interrupt)
    node = Watchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
