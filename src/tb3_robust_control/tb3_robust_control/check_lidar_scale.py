"""Check the scale of the LiDAR against the wheel odometry and a tape measure.

    ros2 run tb3_robust_control check_lidar_scale

The robot drives straight forward by 50 cm according to its wheels (at 0.1 m/s), through the
watchdog running on the robot. Before and after, the distances seen by the LiDAR are averaged in
all directions: the obstacle in front of the robot must come closer by the distance travelled.
Then measure on the floor, with a tape, how far the robot really went (tape on the floor
against the back of the robot before, distance tape-robot after): the three numbers tell whether
the LiDAR or the odometry is wrong. The scans are also matched with the motion to find the yaw
of the LiDAR on the robot (a LiDAR mounted rotated is corrected with robot.launch.py lidar_yaw:=).
The safety checks use the closest obstacle in any direction.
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
FREE_AROUND = 0.6     # [m]   free space required around the robot before moving (any direction:
#                             the LiDAR may be mounted rotated, its 'front' is not trusted)
MIN_CLEARANCE = 0.25  # [m]   stop if the LiDAR sees an obstacle closer than this, in any direction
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


def closest_obstacle(scan):
    """Smallest valid range of a scan, in any direction."""
    valid = [r for r in scan.ranges if scan.range_min < r < scan.range_max]
    return min(valid) if valid else math.inf


def directions_report(before, after):
    """Change of the distance to the obstacles, every 30 degrees: [(angle, before, after)]."""
    rows = []
    for angle in range(0, 360, 30):
        b = statistics.median([sector_range(s, angle) for s in before])
        a = statistics.median([sector_range(s, angle) for s in after])
        rows.append((angle, b, a))
    return rows


def scan_points(scans):
    """Points (N x 2 array) of a list of scans, in the LiDAR frame."""
    import numpy as np
    pts = []
    for s in scans:
        r = np.asarray(s.ranges, dtype=float)
        a = s.angle_min + s.angle_increment * np.arange(r.size)
        ok = (r > s.range_min) & (r < s.range_max)
        pts.append(np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1))
    return np.concatenate(pts) if pts else np.zeros((0, 2))


def estimate_mounting(before, after, motion, cell=0.02):
    """Orientation and range scale of the LiDAR, from scans before and after a known motion.

    motion = (dx, dy, dyaw): displacement of the robot (odometry) in its initial frame. For each
    candidate yaw of the LiDAR on the robot and range scale k (measured range = k x true range),
    the 'after' points are moved into the initial frame and compared with the 'before' points.
    A straight motion cannot tell a mirrored scan from a normal one: that is not searched.
    Returns (yaw_deg, k, score, nominal_score): score = fraction of matching points;
    nominal_score = the same for the expected mounting (yaw 0, k = 1).
    """
    import numpy as np
    b, a = scan_points(before), scan_points(after)
    if len(b) < 20 or len(a) < 20:
        raise ValueError('not enough LiDAR points')
    offset = 1 << 20

    def keys(points):
        ij = np.floor(points / cell).astype(np.int64)
        return (ij[:, 0] + offset) * (2 * offset) + (ij[:, 1] + offset)

    cells = np.floor(b / cell).astype(np.int64)
    grid = np.unique(np.concatenate([keys((cells + [di, dj] + 0.5) * cell)
                                     for di in (-1, 0, 1) for dj in (-1, 0, 1)]))
    dx, dy, dyaw = motion
    c, s = np.cos(dyaw), np.sin(dyaw)

    def score(yaw, k):
        cy, sy = np.cos(yaw), np.sin(yaw)
        p = a / k                                                       # true geometry
        q = np.stack([cy * p[:, 0] - sy * p[:, 1], sy * p[:, 0] + cy * p[:, 1]], axis=1)
        w = np.stack([c * q[:, 0] - s * q[:, 1] + dx, s * q[:, 0] + c * q[:, 1] + dy], axis=1)
        w = np.stack([cy * w[:, 0] + sy * w[:, 1], -sy * w[:, 0] + cy * w[:, 1]], axis=1) * k
        return float(np.isin(keys(w), grid).mean())

    best = max((score(math.radians(yaw), k), yaw, k)
               for yaw in range(0, 360, 2) for k in (0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.15, 1.3, 1.5))
    _, yaw0, k0 = best
    best = max([best] + [(score(math.radians(yaw0 + 0.5 * i), k0 + 0.02 * j),
                          yaw0 + 0.5 * i, k0 + 0.02 * j)
                         for i in range(-4, 5) for j in range(-6, 7) if k0 + 0.02 * j > 0.3])
    sc, yaw, k = best
    return (yaw + 180.0) % 360.0 - 180.0, k, sc, score(0.0, 1.0)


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


def motion_in_start_frame(start, start_yaw, end, end_yaw):
    c, s = math.cos(start_yaw), math.sin(start_yaw)
    dx, dy = end[0] - start[0], end[1] - start[1]
    return c * dx + s * dy, -s * dx + c * dy, end_yaw - start_yaw


def report_mounting(before, after, start, start_yaw, end, end_yaw):
    """Print the orientation of the LiDAR found by matching the scans with the motion."""
    motion = motion_in_start_frame(start, start_yaw, end, end_yaw)
    try:
        yaw, scale, score, nominal = estimate_mounting(before, after, motion)
    except ValueError as exc:
        print(f'LiDAR mounting not estimated: {exc}')
        return
    print(f'\nScan matching with the odometry motion: LiDAR yaw {yaw:+.1f} deg, range scale '
          f'{scale:.2f} ({100 * score:.0f} % of the points match; {100 * nominal:.0f} % for the '
          'expected mounting: yaw 0, scale 1)')
    if abs(yaw) > 5.0:
        print(f'-> The LiDAR is mounted rotated by {yaw:+.0f} deg with respect to the robot model: '
              f'turn it back on its support, or give lidar_yaw:={math.radians(yaw):.3f} to '
              'robot.launch.py.')
    if abs(scale - 1.0) > 0.08:
        print(f'-> The LiDAR ranges are {scale:.2f} times the real distances.')


def save_scans(before, after, start, start_yaw, end, end_yaw):
    """Keep the scans for a later analysis (~/rnc_results/lidar_check_<date>.json)."""
    import json
    import os
    from datetime import datetime
    path = os.path.expanduser(
        f"~/rnc_results/lidar_check_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json")
    os.makedirs(os.path.dirname(path), exist_ok=True)

    def dump(s):
        return {'angle_min': s.angle_min, 'angle_increment': s.angle_increment,
                'range_min': s.range_min, 'range_max': s.range_max, 'ranges': list(s.ranges)}
    with open(path, 'w') as f:
        json.dump({'before': [dump(s) for s in before], 'after': [dump(s) for s in after],
                   'start': [*start, start_yaw], 'end': [*end, end_yaw]}, f)
    print(f'Scans saved in {path}')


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
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        state['odom'] = (p.x, p.y)
        state['yaw'] = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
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
        closest = min(closest_obstacle(sc) for sc in before)
        if closest < FREE_AROUND:
            print(f'Obstacle at {closest:.2f} m from the robot: put it where at least '
                  f'{FREE_AROUND:.1f} m are free all around.')
            return 1
        print(f'The robot will drive straight forward by {100 * DISTANCE:.0f} cm at '
              f'{SPEED} m/s (closest obstacle: {closest:.2f} m).\n'
              'Mark the floor now: tape on the floor against the back of the robot.')
        if not args.yes and input('Ready? [y/N] ').strip().lower() not in ('y', 'yes', 'o', 'oui'):
            print('Cancelled.')
            return 1
        start, start_yaw = state['odom'], state['yaw']
        t0 = time.monotonic()
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            done = math.dist(state['odom'], start)
            near = closest_obstacle(state['scans'][-1]) if state['scans'] else math.inf
            if done >= DISTANCE - 0.005:
                break
            if near < MIN_CLEARANCE:
                print(f'Obstacle at {near:.2f} m: stopped.')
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
        save_scans(before, after, start, start_yaw, state['odom'], state['yaw'])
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
        report_mounting(before, after, start, start_yaw, state['odom'], state['yaw'])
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
