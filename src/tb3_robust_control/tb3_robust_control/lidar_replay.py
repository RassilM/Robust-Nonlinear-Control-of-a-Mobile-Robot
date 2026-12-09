"""Replay a recorded run (robot.launch.py record:=true) through the LiDAR localization, offline.

    ros2 run tb3_robust_control lidar_replay ~/rnc_results/<run>_bag [--keyframes N] [--fusions]

Reads /scan and /odom from the rosbag, runs lidar_localization exactly as lidar_pose_node does
(odometry interpolated at each scan time, Burger LiDAR mounting) and compares the LiDAR pose with
the odometry: ratio of the distances from the start (about 0.94-0.95 on the robot of the project,
whose wheels measure 50 cm for 47 cm), largest gap, and the gap at the end of the run. Nothing is
published: the robot is not needed.

It also checks the conditions of the run: number of valid LiDAR points per scan (about 250 in the
room of the project; below 150 the matching gets noisy: walls beyond 3.5 m, dark surfaces or a
dirty LiDAR window), and whether the LiDAR pose published during the run was smoothed (the
world -> odom transform of lidar_pose_node then changes at every odometry message, not only once
per scan).

With --fusions, the pose sent to the controller is rebuilt at every odometry message, as
lidar_pose_node does, with each fusion of pose_fusion (smoother, adaptive, ekf), and compared:
- agitation: motion added to the odometry at each message, across the robot (99 % below, mm)
  and in heading (99 % below, mrad), and the mean speed of these lateral additions (mm/s). The
  controller turns to follow them: this is what made the real robot oscillate.
- gap to a non-causal reference: the odometry corrected by the LiDAR corrections averaged over
  +-0.5 s around each time, the best estimate without a ground truth (RMS and max, mm). A fusion
  that is late on a slide, or that lets the scan noise through, moves away from it.
"""

import argparse
import bisect
import math
import statistics
import sys

from .lidar_localization import (compose, inverse, LidarLocalization, LocalizationConfig,
                                 scan_time_reference, scan_to_points)
from .pose_fusion import FUSIONS, make_fusion

LIDAR_MOUNT = (-0.032, 0.0, 0.0)     # base_footprint -> base_scan on the TurtleBot3 Burger


def read_bag(path):
    """(scans, odometry) of a rosbag: scans = [(stamp, msg)], odometry = [(stamp, x, y, yaw)]."""
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from sensor_msgs.msg import LaserScan

    from .controller_node import yaw_from_quaternion

    from tf2_msgs.msg import TFMessage

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    scans, odom, live = [], [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/tf':
            for tr in deserialize_message(data, TFMessage).transforms:
                if (tr.header.frame_id, tr.child_frame_id) == ('world', 'odom'):
                    q = tr.transform
                    live.append((q.translation.x, q.translation.y,
                                 yaw_from_quaternion(q.rotation)))
        elif topic == '/scan':
            m = deserialize_message(data, LaserScan)
            scans.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m))
        elif topic == '/odom':
            m = deserialize_message(data, Odometry)
            p = m.pose.pose
            odom.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.position.x,
                         p.position.y, yaw_from_quaternion(p.orientation)))
    return scans, odom, live


def valid_points(scan):
    low = max(scan.range_min, 0.12)
    return sum(1 for r in scan.ranges if math.isfinite(r) and low < r < scan.range_max)


def smoothed_fraction(live):
    """Fraction of the live world -> odom messages that change it (smoothed: ~1, raw: ~0.2)."""
    changes = [math.hypot(*compose(inverse(a), b)[:2]) > 1e-6 for a, b in zip(live, live[1:])]
    return sum(changes) / len(changes) if changes else math.nan


def odom_at(odom, t):
    times = [o[0] for o in odom]
    i = min(max(bisect.bisect_left(times, t), 1), len(odom) - 1)
    (ta, xa, ya, tha), (tb, xb, yb, thb) = odom[i - 1], odom[i]
    f = (t - ta) / max(tb - ta, 1e-9)
    return xa + f * (xb - xa), ya + f * (yb - ya), \
        tha + f * math.atan2(math.sin(thb - tha), math.cos(thb - tha))


def replay(scans, odom, config=LocalizationConfig()):
    """[(time from the first scan, LiDAR pose, odometry pose)], both from the first scan pose."""
    loc = LidarLocalization(config)
    start = odom_at(odom, scans[0][0])
    rows = []
    for stamp, m in scans:
        o = odom_at(odom, scan_time_reference(stamp, m.scan_time, m.time_increment, len(m.ranges)))
        pose = loc.update(scan_to_points(m.ranges, m.angle_min, m.angle_increment, m.range_min,
                                         m.range_max, LIDAR_MOUNT), o)
        rows.append((stamp - scans[0][0], pose, compose(inverse(start), o)))
    return rows, loc


def fuse(scans, odom, fusion, config=LocalizationConfig()):
    """Pose sent to the controller at every odometry message, as lidar_pose_node computes it.

    Returns [(time, odometry pose, fused pose)] and [(scan time, raw LiDAR pose, odometry pose)].
    """
    loc = LidarLocalization(config)
    published, raw = [], []
    k, match = 0, None
    for stamp, x, y, yaw in odom:
        while k < len(scans) and scans[k][0] <= stamp:
            t, m = scans[k]
            k += 1
            o = odom_at(odom, scan_time_reference(t, m.scan_time, m.time_increment, len(m.ranges)))
            loc.update(scan_to_points(m.ranges, m.angle_min, m.angle_increment, m.range_min,
                                      m.range_max, LIDAR_MOUNT), o)
            match = loc.last_match
            raw.append((t, loc.pose, o))
        if loc.pose is None:
            continue
        o = (x, y, yaw)
        published.append((stamp, o, fusion.update(stamp, o, loc.pose_at(o), match)))
        match = None
    return published, raw


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def fusion_metrics(published, raw, window=0.5):
    """Agitation and gap to the non-causal reference of a fused pose (see the module doc)."""
    lat, head, speed = [], [], []
    for (t0, o0, p0), (t1, o1, p1) in zip(published, published[1:]):
        extra = compose(inverse(compose(inverse(o0), o1)), compose(inverse(p0), p1))
        lat.append(abs(extra[1]))
        head.append(abs(extra[2]))
        if t1 > t0:
            speed.append(abs(extra[1]) / (t1 - t0))
    # correction world <- odometry of each scan, averaged over +-window around each time
    times = [t for t, _, _ in raw]
    corr = [compose(p, inverse(o)) for _, p, o in raw]
    gaps = []
    for t, o, p in published:
        a, b = bisect.bisect_left(times, t - window), bisect.bisect_right(times, t + window)
        if b - a < 3 or t - window < times[0] or t + window > times[-1]:
            continue
        cs = corr[a:b]
        th = cs[0][2] + statistics.fmean(_wrap(c[2] - cs[0][2]) for c in cs)
        ref = compose((statistics.fmean(c[0] for c in cs), statistics.fmean(c[1] for c in cs),
                       th), o)
        gaps.append(math.hypot(p[0] - ref[0], p[1] - ref[1]))

    def pct(values, q):
        return sorted(values)[min(len(values) - 1, int(q * len(values)))]
    return {'lateral_p99': pct(lat, 0.99), 'heading_p99': pct(head, 0.99),
            'lateral_speed': statistics.fmean(speed),
            'gap_rms': math.sqrt(statistics.fmean(g * g for g in gaps)), 'gap_max': max(gaps)}


def summary(rows):
    ratios = [math.hypot(*p[:2]) / math.hypot(*o[:2]) for _, p, o in rows
              if math.hypot(*o[:2]) > 0.2]
    gaps = [math.hypot(p[0] - o[0], p[1] - o[1]) for _, p, o in rows]
    return {'ratio': statistics.median(ratios) if ratios else math.nan,
            'max_gap': max(gaps), 'final_gap': gaps[-1]}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag')
    parser.add_argument('--keyframes', type=int, default=LocalizationConfig.keyframes)
    parser.add_argument('--fusions', action='store_true',
                        help='compare the fusions of the odometry and the LiDAR (pose_fusion)')
    parser.add_argument('--smoothing', type=float, default=0.5,
                        help='time constant of the smoothers [s] for --fusions')
    args = parser.parse_args(argv)
    scans, odom, live = read_bag(args.bag)
    if not scans or not odom:
        print('No /scan or /odom in this bag.', file=sys.stderr)
        return 1
    points = statistics.median(valid_points(m) for _, m in scans)
    print(f'{points:.0f} valid LiDAR points per scan (median)'
          + ('  <- few points: walls beyond 3.5 m, dark surfaces or dirty LiDAR window?'
             if points < 150 else ''))
    if len(live) > 50:
        f = smoothed_fraction(live)
        print('LiDAR pose published during the run: '
              + ('smoothed' if f > 0.6 else 'NOT smoothed (changes once per scan: '
                 'lidar_smoothing:=0 or a version without the smoothing)')
              + f' ({100 * f:.0f} % of the messages change it)')
    rows, loc = replay(scans, odom, LocalizationConfig(keyframes=args.keyframes))
    s = summary(rows)
    print(f'{len(scans)} scans, {loc.accepted} matched, {loc.rejected} rejected, '
          f'{len(loc.keyframes)} keyframes kept')
    print(f"LiDAR / odometry distance from the start: {s['ratio']:.3f} (median)")
    print(f"gap LiDAR - odometry: max {100 * s['max_gap']:.1f} cm, at the end "
          f"{100 * s['final_gap']:.1f} cm")
    if args.fusions:
        print(f'\n{"fusion":10s} {"lateral 99%":>12s} {"heading 99%":>12s} {"lat. speed":>11s} '
              f'{"gap RMS":>8s} {"gap max":>8s}')
        for name in FUSIONS:
            published, raw = fuse(scans, odom, make_fusion(name, args.smoothing),
                                  LocalizationConfig(keyframes=args.keyframes))
            m = fusion_metrics(published, raw)
            print(f"{name:10s} {1000 * m['lateral_p99']:9.2f} mm "
                  f"{1000 * m['heading_p99']:7.2f} mrad {1000 * m['lateral_speed']:6.1f} mm/s "
                  f"{1000 * m['gap_rms']:5.1f} mm {1000 * m['gap_max']:5.1f} mm")
    return 0


if __name__ == '__main__':
    sys.exit(main())
