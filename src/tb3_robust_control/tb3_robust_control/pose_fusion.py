"""Fusion of the odometry and of the LiDAR scan matching: the pose sent to the controller.

lidar_pose_node calls `update(time, odom_pose, lidar_pose, scan)` at every odometry message
(25 Hz on the TurtleBot3). odom_pose is the odometry of the robot (wheel distance along the IMU
heading, as the TurtleBot3 driver computes it). lidar_pose is the pose of the scan matching
(lidar_localization), moved with the odometry since the last scan. scan is the ScanMatch of a
scan matched since the previous call, None otherwise. Three fusions (parameter `fusion`):

- smoother (PoseSmoother, lidar_localization): follows the odometry and goes towards the LiDAR
  pose with a fixed time constant tau. The version validated on the real robot.
- adaptive (AdaptiveSmoother): the same, with tau scaled at each scan by the expected error of
  the scan matching, residual / sqrt(matched points): fewer or worse matched points, slower.
- ekf (PoseEKF): extended Kalman filter on (x, y, heading). The odometry predicts, with an
  uncertainty that grows with the distance and the rotation (wheels, IMU) and with time (slides);
  each accepted scan corrects, with an uncertainty that grows when few points match. The weight
  of the LiDAR follows: high when the robot moves, low at rest or with a poor scan.

Measured on the recorded runs of the real robot (lidar_replay): at rest, the corrections of the
scan matching are 2 mm and 0.06 deg (standard deviation per scan), whatever the number of points
(103 to 259 per scan): this is the noise of the LiDAR pose. Moving, the odometry adds about 5 %
of the distance travelled (wheels: 50 cm measured for 47 cm; LiDAR mounted 2.5 deg off).
"""

from dataclasses import dataclass
import math

import numpy as np

from .lidar_localization import compose, inverse, PoseSmoother

FUSIONS = ('smoother', 'adaptive', 'ekf')


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def matching_error(scan):
    """Expected error of the scan matching [m]: median residual / sqrt(matched points)."""
    matched = scan.inliers * scan.points
    if matched < 1.0 or not math.isfinite(scan.residual):
        return math.inf
    return scan.residual / math.sqrt(matched)


class AdaptiveSmoother(PoseSmoother):
    """PoseSmoother whose time constant follows the quality of each scan.

    tau = tau_ref * error / error_ref, between tau_min and tau_max: for a Kalman filter with a
    constant odometry drift, the best time constant is proportional to the error of the
    measurement. error_ref is the median error of the fan run of the real robot made with the
    validated tau = 0.5 s (fan_lidar_4: 152 points per scan, 0.70 mm).
    """

    def __init__(self, tau, error_ref=0.0007, tau_min=0.25, tau_max=1.5):
        super().__init__(tau)
        self.tau_ref, self.error_ref = tau, error_ref
        self.tau_min, self.tau_max = tau_min, tau_max

    def update(self, time, odom_pose, lidar_pose, scan=None):
        if scan is not None and scan.accepted and self.tau_ref > 0.0:
            ratio = matching_error(scan) / self.error_ref
            self.tau = min(self.tau_max, max(self.tau_min, self.tau_ref * ratio))
        return super().update(time, odom_pose, lidar_pose)


@dataclass
class EKFConfig:
    lidar_std: float = 0.003            # [m]   error of the LiDAR pose per scan, each axis
    lidar_heading_std: float = 0.002    # [rad] ... heading
    inliers_ref: float = 0.85           # below this fraction of matched points, the error grows
    distance_std: float = 0.05          # odometry: error along the motion, fraction of the distance
    lateral_std: float = 0.05           # ... across the motion, fraction of the distance
    heading_std: float = 0.02           # ... heading, fraction of the rotation (IMU)
    heading_per_m: float = 0.02         # ... heading, [rad] per m travelled
    slip_std: float = 0.003             # [m/sqrt(s)]   slides (push, wind) not seen by the wheels
    heading_drift_std: float = 0.001    # [rad/sqrt(s)] drift of the IMU heading
    spread: float = 0.2                 # [s] each correction is applied over this time (no jump)


class PoseEKF:
    """Extended Kalman filter: odometry (wheels + IMU heading) predicts, the LiDAR corrects.

    State: pose (x, y, heading) in the frame of the LiDAR localization, covariance P.
    Prediction at each odometry message with its increment u (robot frame):
        x <- x o u,   P <- F P F' + G Q G'
    Q (robot frame): (distance_std * ds)^2 + slip_std^2 * dt along and across the motion,
    (heading_std * |dth| + heading_per_m * ds)^2 + heading_drift_std^2 * dt for the heading.
    Correction at each accepted scan with the LiDAR pose z:
        K = P (P + R)^-1,   x <- x + K (z - x),   P <- (I - K) P (I - K)' + K R K'
    R grows as (inliers_ref / inliers)^2 when fewer points match. The correction K (z - x) is
    applied over `spread` seconds: a jump of the pose would make the angular velocity command
    jump (oscillations of the real robot before PoseSmoother).
    """

    def __init__(self, config=EKFConfig()):
        self.cfg = config
        self.x = None
        self.P = None
        self.odom = self.time = None
        self.pending = np.zeros(3)      # correction not yet applied to the output
        self.pending_time = None

    @property
    def covariance(self):
        return self.P

    def measurement_noise(self, scan):
        c = self.cfg
        factor = (c.inliers_ref / max(scan.inliers, 0.05)) ** 2 if scan.inliers < c.inliers_ref \
            else 1.0
        return np.diag([c.lidar_std ** 2, c.lidar_std ** 2, c.lidar_heading_std ** 2]) * factor

    def _predict(self, u, dt):
        c = self.cfg
        th = self.x[2]
        co, si = math.cos(th), math.sin(th)
        F = np.array([[1.0, 0.0, -si * u[0] - co * u[1]],
                      [0.0, 1.0, co * u[0] - si * u[1]],
                      [0.0, 0.0, 1.0]])
        G = np.array([[co, -si, 0.0], [si, co, 0.0], [0.0, 0.0, 1.0]])
        ds = math.hypot(u[0], u[1])
        slip = c.slip_std ** 2 * dt
        Q = np.diag([(c.distance_std * ds) ** 2 + slip, (c.lateral_std * ds) ** 2 + slip,
                     (c.heading_std * abs(u[2]) + c.heading_per_m * ds) ** 2
                     + c.heading_drift_std ** 2 * dt])
        self.x = np.array(compose(tuple(self.x), u))
        self.P = F @ self.P @ F.T + G @ Q @ G.T

    def _correct(self, z, R):
        innovation = np.array(z) - self.x
        innovation[2] = _wrap(innovation[2])
        K = self.P @ np.linalg.inv(self.P + R)
        step = K @ innovation
        self.x = self.x + step
        self.x[2] = _wrap(self.x[2])
        A = np.eye(3) - K
        self.P = A @ self.P @ A.T + K @ R @ K.T
        return step

    def _remaining(self, time):
        if self.pending_time is None or self.cfg.spread <= 0.0:
            return 0.0
        return max(0.0, 1.0 - (time - self.pending_time) / self.cfg.spread)

    def update(self, time, odom_pose, lidar_pose, scan=None):
        if self.x is None:
            self.x = np.array(lidar_pose, dtype=float)
            self.P = np.diag([self.cfg.lidar_std ** 2, self.cfg.lidar_std ** 2,
                              self.cfg.lidar_heading_std ** 2])
        else:
            self._predict(compose(inverse(self.odom), odom_pose), max(0.0, time - self.time))
            if scan is not None and scan.accepted:
                step = self._correct(lidar_pose, self.measurement_noise(scan))
                self.pending = self.pending * self._remaining(time) + step
                self.pending_time = time
        self.odom, self.time = odom_pose, time
        x, y, th = self.x - self.pending * self._remaining(time)
        return float(x), float(y), _wrap(float(th))


def make_fusion(name, tau=0.5):
    """Fusion by name (FUSIONS); tau: time constant of the smoothers."""
    if name == 'smoother':
        return PoseSmoother(tau)
    if name == 'adaptive':
        return AdaptiveSmoother(tau)
    if name == 'ekf':
        return PoseEKF()
    raise ValueError(f'unknown LiDAR fusion {name!r}: {" | ".join(FUSIONS)}')


def describe(fusion):
    """Startup log text of a fusion."""
    if isinstance(fusion, AdaptiveSmoother):
        return (f'adaptive smoothing {fusion.tau_ref} s ({fusion.tau_min}-{fusion.tau_max} s '
                f'with the scan quality)')
    if isinstance(fusion, PoseSmoother):
        return f'smoothing {fusion.tau} s'
    return 'EKF odometry + IMU + LiDAR'
