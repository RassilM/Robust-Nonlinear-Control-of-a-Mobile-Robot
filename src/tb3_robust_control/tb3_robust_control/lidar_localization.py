"""LiDAR localization by scan matching (ICP) on recent keyframes, corrected wheel odometry.

Pure Python + numpy/scipy, used by lidar_pose_node and testable offline on recorded data.

Each scan is matched (point-to-point ICP) with the points of the last keyframes, starting from
the pose predicted by the wheel odometry since the previous scan. The result is the pose of the
robot in the frame of its pose at the first scan. A new keyframe is stored every
`keyframe_distance` / `keyframe_angle`. Unlike the odometry, this pose sees the robot slide.

Why not slam_toolbox: on the real TurtleBot3 (LDS-01, furnished room), slam_toolbox processing a
scan every 2 to 10 cm moved only 0.5-0.6 times the real distance (and was right only when it
processed a scan every 50 cm, too seldom to see a push). Matching every scan with keyframes
gives the right distance (0.95 x odometry, the tape measure gave 0.94).
"""

from dataclasses import dataclass
import math

import numpy as np


def compose(a, b):
    """a o b for poses (x, y, yaw)."""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    yaw = math.atan2(math.sin(ath + bth), math.cos(ath + bth))
    return ax + c * bx - s * by, ay + s * bx + c * by, yaw


def inverse(a):
    x, y, th = a
    c, s = math.cos(th), math.sin(th)
    return -c * x - s * y, s * x - c * y, -th


def transform(points, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return np.stack([c * points[:, 0] - s * points[:, 1] + x,
                     s * points[:, 0] + c * points[:, 1] + y], axis=1)


def scan_time_reference(stamp, scan_time, time_increment, beams):
    """Time at which to take the odometry pose of a scan: the middle of its revolution.

    The LDS-01 driver stamps a scan when its revolution ends: its beams were measured during
    the 0.2 s before. Taking the odometry at the stamp offsets the whole scan by half a
    revolution (2 deg at 0.4 rad/s); taking it at the middle halved the largest heading
    corrections on the recorded runs. Gazebo scans are instantaneous (scan_time = 0).
    """
    duration = scan_time if scan_time > 0.0 else max(time_increment, 0.0) * beams
    return stamp - duration / 2.0


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, lidar_pose):
    """Valid beams as points in the robot frame (base_footprint)."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r > max(range_min, 0.12)) & (r < range_max)
    pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
    return transform(pts, lidar_pose)


def icp(source, target_tree, target, init, iterations=20, max_dist=0.15):
    """Point-to-point ICP of source (robot frame) on target (map frame), from pose init.

    Returns (pose, inlier fraction, median residual [m]).
    """
    pose = init
    inliers, residual = 0.0, math.inf
    for _ in range(iterations):
        moved = transform(source, pose)
        dist, idx = target_tree.query(moved)
        cut = min(max_dist, max(0.03, float(np.percentile(dist, 75))))
        keep = dist < cut
        if keep.sum() < 20:
            return pose, 0.0, math.inf
        a, b = moved[keep], target[idx[keep]]
        ma, mb = a.mean(axis=0), b.mean(axis=0)
        h = (a - ma).T @ (b - mb)
        u, _, vt = np.linalg.svd(h)
        r = vt.T @ u.T
        if np.linalg.det(r) < 0:
            vt[1] *= -1
            r = vt.T @ u.T
        dth = math.atan2(r[1, 0], r[0, 0])
        t = mb - r @ ma
        pose = compose((float(t[0]), float(t[1]), dth), pose)
        inliers, residual = float(keep.mean()), float(np.median(dist))
        if abs(dth) < 1e-4 and np.hypot(*t) < 1e-4:
            break
    return pose, inliers, residual


@dataclass
class ScanMatch:
    """Quality of the scan matching of one scan (used by the fusions of pose_fusion)."""
    points: int             # valid points of the scan
    inliers: float          # fraction of them matching the local map
    residual: float         # median distance to the map [m]
    accepted: bool          # False: rejected, the pose followed the odometry


@dataclass
class LocalizationConfig:
    keyframe_distance: float = 0.20     # [m]   new keyframe after this motion...
    keyframe_angle: float = 0.25        # [rad] ... or this rotation
    keyframes: int = 10                 # local map: the last keyframes
    min_inliers: float = 0.5            # reject a match with fewer matching points
    max_correction: float = 0.25        # [m]   reject a match moving the pose more than this
    max_correction_angle: float = 0.3   # [rad] ... or turning it more than this


class LidarLocalization:
    """Pose of the robot from scans and wheel odometry (see the module docstring)."""

    def __init__(self, config=LocalizationConfig()):
        self.cfg = config
        self.keyframes = []         # (pose, points in the map frame)
        self.map_points = None
        self.tree = None
        self.pose = None            # corrected pose at the last scan (map frame)
        self.odom = None            # odometry pose at the last scan
        self.accepted = self.rejected = 0
        self.last_match = None      # ScanMatch of the last scan

    def _rebuild(self):
        from scipy.spatial import cKDTree
        self.map_points = np.concatenate([p for _, p in self.keyframes])
        self.tree = cKDTree(self.map_points)

    def update(self, points, odom_pose):
        """Process one scan (points in the robot frame) taken at odometry pose odom_pose.

        Returns the corrected pose (map frame = robot pose at the first scan).
        """
        if self.pose is None:
            self.pose, self.odom = (0.0, 0.0, 0.0), odom_pose
            self.keyframes = [(self.pose, points)]
            self._rebuild()
            return self.pose
        prior = compose(self.pose, compose(inverse(self.odom), odom_pose))
        pose, inliers, residual = icp(points, self.tree, self.map_points, prior)
        dx, dy, dth = compose(inverse(prior), pose)
        good = (inliers >= self.cfg.min_inliers and math.hypot(dx, dy) <= self.cfg.max_correction
                and abs(dth) <= self.cfg.max_correction_angle)
        self.last_match = ScanMatch(len(points), inliers, residual, good)
        if good:
            self.accepted += 1
        else:
            self.rejected += 1
            pose = prior
        self.pose, self.odom = pose, odom_pose
        kx, ky, kth = compose(inverse(self.keyframes[-1][0]), pose)
        if good and (math.hypot(kx, ky) > self.cfg.keyframe_distance
                     or abs(kth) > self.cfg.keyframe_angle):
            self.keyframes.append((pose, transform(points, pose)))
            self.keyframes = self.keyframes[-self.cfg.keyframes:]
            self._rebuild()
        return pose

    def pose_at(self, odom_pose):
        """Corrected pose for a newer odometry pose (between two scans)."""
        if self.pose is None:
            return None
        return compose(self.pose, compose(inverse(self.odom), odom_pose))


class PoseSmoother:
    """Complementary filter: odometry for the fast motion, LiDAR pose for the slow corrections.

    Between two scans the LiDAR pose follows the odometry, and at each scan (5 Hz on the LDS-01)
    it jumps by the correction of the scan matching: 4 mm median, up to 2 cm, on the real robot.
    Fed back to the controller, each jump makes the angular velocity command jump by about
    0.2 rad/s (oscillations of the real robot). The smoothed pose moves with the odometry
    increments and goes towards the LiDAR pose with the time constant `tau`: the jumps are
    spread over tau, while a slide (push, wind) is still seen, tau later.
    """

    def __init__(self, tau):
        self.tau = tau
        self.pose = self.odom = self.time = None

    def update(self, time, odom_pose, lidar_pose, scan=None):
        """Fused pose at odom_pose (scan: ScanMatch of a scan matched since the last call)."""
        if self.pose is None or self.tau <= 0.0:
            self.pose = lidar_pose
        else:
            predicted = compose(self.pose, compose(inverse(self.odom), odom_pose))
            f = min(1.0, max(0.0, time - self.time) / self.tau)
            (px, py, pth), (lx, ly, lth) = predicted, lidar_pose
            dth = math.atan2(math.sin(lth - pth), math.cos(lth - pth))
            self.pose = compose((px + f * (lx - px), py + f * (ly - py), pth + f * dth),
                                (0.0, 0.0, 0.0))
        self.odom, self.time = odom_pose, time
        return self.pose
