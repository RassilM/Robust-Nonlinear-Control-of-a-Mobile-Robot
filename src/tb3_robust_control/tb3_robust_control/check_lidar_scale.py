"""Check the scale of the LiDAR against the wheel odometry and a tape measure.

    ros2 run tb3_robust_control check_lidar_scale

The robot drives straight forward by 50 cm according to its wheels (at 0.1 m/s), through the
watchdog running on the robot. Before and after, the distances seen by the LiDAR are averaged in
all directions: the obstacle in front of the robot must come closer by the distance travelled.
Then measure on the floor, with a tape, how far the robot really went (mark the floor at a
wheel before and after): the three numbers tell whether the LiDAR or the odometry is wrong.
Nothing else may send velocity commands meanwhile (stop the controller launch first).
"""

import argparse
import math
import signal
import statistics
import sys
import time

DISTANCE = 0.5        # [m]   forward distance according to the odometry
SPEED = 0.1           # [m/s]
MIN_CLEARANCE = 0.35  # [m]   stop if the LiDAR sees an obstacle closer than this in front
TIMEOUT = 12.0        # [s]


def sector_range(scan, angle_deg, half_width_deg=5.0):
    """Median of the valid ranges within +-half_width of a direction of the LiDAR frame."""
    values = []
    for i, r in enumerate(scan.ranges):
        a = math.degrees(scan.angle_min + i * scan.angle_increment)
        diff = (a - angle_deg + 180.0) % 360.0 - 180.0
        if abs(diff) <= half_width_deg and scan.range_min < r < scan.range_max:
            values.append(r)
    return statistics.median(values) if values else math.nan


def directions_report(before, after):
    """Change of the distance to the obstacles, every 30 degrees: [(angle, before, after)]."""
    rows = []
    for angle in range(0, 360, 30):
        b = statistics.median([sector_range(s, angle) for s in before])
        a = statistics.median([sector_range(s, angle) for s in after])
        rows.append((angle, b, a))
    return rows


def verdict(odom, lidar, tape=None):
    """Which of the odometry and the LiDAR is wrong, from the three distances [m]."""
    if tape is None:
        return (f'LiDAR / odometry = {lidar / odom:.2f}. Measure the real distance with a tape to '
                'know which one is wrong.')
    lines = [f'odometry / tape = {odom / tape:.2f}, LiDAR / tape = {lidar / tape:.2f}']
    if abs(odom / tape - 1.0) <= 0.1 and abs(lidar / tape - 1.0) > 0.1:
        lines.append('-> the odometry is right, the LiDAR distances are wrong '
                     f'(scale {lidar / tape:.2f}).')
    elif abs(lidar / tape - 1.0) <= 0.1 and abs(odom / tape - 1.0) > 0.1:
        lines.append('-> the LiDAR is right, the odometry is wrong '
                     f'(scale {odom / tape:.2f}: wheel radius, firmware or driver parameters).')
    elif abs(lidar / tape - 1.0) <= 0.1:
        lines.append('-> both agree with the tape: the LiDAR scale is right, the problem is in '
                     'the scan matching (SLAM).')
    else:
        lines.append('-> both disagree with the tape: check the measurement and repeat.')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--yes', action='store_true', help='do not ask for confirmation')
    parser.add_argument('--cmd-topic', default='/cmd_vel_watchdog')
    args = parser.parse_args(argv)

    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import LaserScan

    from .disturbance_node import interrupt_on_signals

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    interrupt_on_signals()
    node = Node('check_lidar_scale')
    pub = node.create_publisher(TwistStamped, args.cmd_topic, 10)
    state = {'odom': None, 'twist': (0.0, 0.0), 'scans': []}

    def on_odom(msg):
        p = msg.pose.pose.position
        state['odom'] = (p.x, p.y)
        state['twist'] = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    node.create_subscription(Odometry, '/odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', lambda m: state['scans'].append(m),
                             qos_profile_sensor_data)

    def publish(v):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = float(v)
        pub.publish(msg)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def scans(n):
        state['scans'].clear()
        deadline = time.monotonic() + 5.0
        while len(state['scans']) < n and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        return list(state['scans'])

    code = 1
    try:
        spin_for(1.0)
        if state['odom'] is None or not state['scans']:
            print('No /odom or /scan: is the robot bringup running, with the same ROS_DOMAIN_ID?',
                  file=sys.stderr)
            return 1
        if node.count_subscribers(args.cmd_topic) == 0:
            print(f'Nobody receives {args.cmd_topic}: start cmd_vel_watchdog.py on the robot.',
                  file=sys.stderr)
            return 1
        if node.count_publishers(args.cmd_topic) > 1:
            print(f'Another program publishes on {args.cmd_topic}: stop the controller launch.',
                  file=sys.stderr)
            return 1
        before = scans(10)
        front = statistics.median([sector_range(s, 0.0) for s in before])
        if front == front and front < DISTANCE + MIN_CLEARANCE:
            print(f'Only {front:.2f} m free in front of the robot: turn it towards a free space.')
            return 1
        print(f'The robot will drive straight forward by {100 * DISTANCE:.0f} cm at '
              f'{SPEED} m/s (free space in front according to the LiDAR: {front:.2f} m).\n'
              'Mark the floor now, for example with tape at the front of a wheel.')
        if not args.yes and input('Ready? [y/N] ').strip().lower() not in ('y', 'yes', 'o', 'oui'):
            print('Cancelled.')
            return 1
        start = state['odom']
        t0 = time.monotonic()
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            done = math.dist(state['odom'], start)
            ahead = sector_range(state['scans'][-1], 0.0) if state['scans'] else math.nan
            if done >= DISTANCE - 0.005:
                break
            if ahead == ahead and ahead < MIN_CLEARANCE:
                print(f'Obstacle at {ahead:.2f} m in front: stopped.')
                break
            if time.monotonic() - t0 > TIMEOUT:
                print('Timeout: the robot does not move as expected, stopped.')
                break
            publish(min(SPEED, max(0.03, 2.0 * (DISTANCE - done))))
        for _ in range(5):
            publish(0.0)
            spin_for(0.02)
        spin_for(1.5)       # let the robot stop and the odometry settle
        odom_distance = math.dist(state['odom'], start)
        after = scans(10)
        rows = directions_report(before, after)
        print(f'\nDistance travelled according to the odometry: {100 * odom_distance:.1f} cm')
        print('Distance to the obstacles seen by the LiDAR (LiDAR frame, 0 = front, 90 = left):')
        for angle, b, a in rows:
            print(f'  {angle:3d} deg: {b:5.2f} m -> {a:5.2f} m   change {100 * (a - b):+6.1f} cm')
        lidar_distance = rows[0][1] - rows[0][2]
        closest = max((r for r in rows if r[1] == r[1] and r[2] == r[2]),
                      key=lambda r: r[1] - r[2], default=None)
        if closest and closest[0] != 0 and closest[1] - closest[2] > lidar_distance + 0.05:
            print(f'Warning: the largest approach is at {closest[0]} deg, not in front: the LiDAR '
                  'may be mounted rotated with respect to the robot model.')
        print(f'\nThe obstacle in front came closer by {100 * lidar_distance:.1f} cm '
              f'(LiDAR) for {100 * odom_distance:.1f} cm of odometry.')
        answer = '' if args.yes else input('Distance measured on the floor with the tape [cm] '
                                           '(Enter to skip): ').strip().replace(',', '.')
        tape = float(answer) / 100.0 if answer else None
        print(verdict(odom_distance, lidar_distance, tape))
        code = 0
    except KeyboardInterrupt:
        print('Interrupted: robot stopped.')
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        for _ in range(5):
            publish(0.0)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
