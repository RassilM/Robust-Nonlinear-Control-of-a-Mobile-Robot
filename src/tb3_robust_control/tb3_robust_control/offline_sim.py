"""Lightweight closed-loop simulation of a unicycle (no ROS, no Gazebo).

Used by the unit tests and for quick gain tuning before running Gazebo.

`GAZEBO_ACTUATION` reproduces the response of the simulated TurtleBot3 Burger, identified with
open-loop steps in Gazebo Harmonic (wheel friction 1.0): the linear acceleration is limited to
1 m/s^2 (DiffDrive plugin), the yaw rate can only change at about 1.2 rad/s^2 (the wheels slip,
about 0.36 rad/s^2 with wheel_friction 0.3), and while the yaw rate lags behind its command the
robot also moves along its axis: v_body = v - (L/2) (w_cmd - w_body). Without these limits,
gains that are unstable in Gazebo look fine offline.
"""

from collections import deque
from dataclasses import dataclass, field
import math
import random

from .controllers import RobotState, saturate_diamond
from .metrics import compute_metrics


@dataclass
class OfflineConfig:
    duration: float = 90.0
    control_rate: float = 30.0
    substeps: int = 10
    v_max: float = 0.2108          # 61 rpm * 2 pi / 60 * 0.033 m (TurtleBot3 Burger firmware)
    half_track: float = 0.080
    actuator_tau: float = 0.0      # first-order lag of the wheel velocity loop [s]
    gain_v: float = 1.0            # multiplicative actuator errors (wrong r / L)
    gain_w: float = 1.0
    disturbance: callable = field(default=None)   # f(t) -> (dv, dw), added to the inputs
    drift: callable = field(default=None)         # f(t) -> (vx, vy): sliding velocity, world frame
    initial_offset: tuple = (0.0, 0.0, 0.0)       # (dx, dy, dtheta) of the robot at t = 0
    accel_limit: float = 0.0       # max linear acceleration of the wheels [m/s^2], 0 = none
    meas_delay_steps: int = 0      # measurement delay, in control periods
    meas_hold_steps: int = 1       # a new measurement every N control periods (slower odometry)
    meas_noise: tuple = (0.0, 0.0, 0.0)           # std of the noise on (x and y, theta, v)
    seed: int = 0
    yaw_accel_limit: float = 0.0   # max yaw acceleration [rad/s^2] (wheel slip), 0 = none
    slip_coupling: bool = False    # yaw-rate lag turned into linear motion (Gazebo TurtleBot3)
    cmd_delay_steps: int = 0       # actuation delay: a command acts N control periods after sent
    predictor: object = None       # DelayPredictor: control the predicted pose (ref. at t + lead)


# Response of the Gazebo TurtleBot3 Burger with wheel_friction 1.0 (see the module docstring).
GAZEBO_ACTUATION = dict(accel_limit=1.0, yaw_accel_limit=1.2, slip_coupling=True)


def simulate(controller, trajectory, cfg: OfflineConfig = OfflineConfig()):
    """Return a list of dicts (t, ref, pose, command) sampled at the control rate."""
    dt = 1.0 / cfg.control_rate
    h = dt / cfg.substeps
    ref0 = trajectory.sample(0.0)
    x = ref0.x + cfg.initial_offset[0]
    y = ref0.y + cfg.initial_offset[1]
    th = ref0.theta + cfg.initial_offset[2]
    v_real, w_real, v_body = 0.0, 0.0, 0.0
    controller.reset(ref0)
    if cfg.predictor is not None:
        cfg.predictor.reset()
    rng = random.Random(cfg.seed)
    measurements = deque()
    sent = deque()                  # commands on their way to the wheels (actuation delay)
    log = []
    steps = int(cfg.duration * cfg.control_rate)
    for k in range(steps):
        t = k * dt
        ref = trajectory.sample(t)
        n_p, n_th, n_v = cfg.meas_noise
        if k % max(1, cfg.meas_hold_steps) == 0 or not measurements:
            held = RobotState(x + rng.gauss(0.0, n_p) if n_p else x,
                              y + rng.gauss(0.0, n_p) if n_p else y,
                              th + rng.gauss(0.0, n_th) if n_th else th,
                              v_body + rng.gauss(0.0, n_v) if n_v else v_body, w_real)
        measurements.append(held)
        while len(measurements) > cfg.meas_delay_steps + 1:
            measurements.popleft()
        if cfg.predictor is not None:
            state = cfg.predictor.predict(t, measurements[0])
            v_cmd, w_cmd = controller.compute(dt, state, trajectory.sample(t + cfg.predictor.lead))
        else:
            v_cmd, w_cmd = controller.compute(dt, measurements[0], ref)
        v_cmd, w_cmd = saturate_diamond(v_cmd, w_cmd, cfg.v_max, cfg.half_track)
        controller.notify_applied(v_cmd, w_cmd)
        if cfg.predictor is not None:
            cfg.predictor.record(t, v_cmd, w_cmd)
        log.append({'t': t, 'ref': ref, 'x': x, 'y': y, 'theta': th,
                    'v_cmd': v_cmd, 'w_cmd': w_cmd})
        sent.append((v_cmd, w_cmd))
        v_cmd, w_cmd = sent.popleft() if len(sent) > cfg.cmd_delay_steps else (0.0, 0.0)
        for j in range(cfg.substeps):
            tj = t + j * h
            dv, dw = cfg.disturbance(tj) if cfg.disturbance else (0.0, 0.0)
            v_target = cfg.gain_v * v_cmd + dv
            w_target = cfg.gain_w * w_cmd + dw
            v_new, w_new = v_target, w_target
            if cfg.actuator_tau > 0.0:
                a = h / (cfg.actuator_tau + h)
                v_new = v_real + a * (v_target - v_real)
                w_new = w_real + a * (w_target - w_real)
            if cfg.accel_limit > 0.0:
                dv_max = cfg.accel_limit * h
                v_new = max(v_real - dv_max, min(v_real + dv_max, v_new))
            if cfg.yaw_accel_limit > 0.0:
                dw_max = cfg.yaw_accel_limit * h
                w_new = max(w_real - dw_max, min(w_real + dw_max, w_new))
            v_real, w_real = v_new, w_new
            v_body = v_real
            if cfg.slip_coupling:
                v_body -= cfg.half_track * (w_target - w_real)
            vx, vy = cfg.drift(tj) if cfg.drift else (0.0, 0.0)
            x += h * (v_body * math.cos(th) + vx)
            y += h * (v_body * math.sin(th) + vy)
            th += h * w_real
    return log


def recovery_time(log, t_from: float, threshold: float = 0.01, t_to: float = None):
    """Time after `t_from` until the position error stays below `threshold` [m] (until `t_to`).

    Returns 0 if the error never exceeds the threshold, and inf if it does not recover.
    """
    rows = [r for r in log if r['t'] >= t_from and (t_to is None or r['t'] <= t_to)]
    last_above = None
    for r in rows:
        if math.hypot(r['x'] - r['ref'].x, r['y'] - r['ref'].y) > threshold:
            last_above = r['t']
    if last_above is None:
        return 0.0
    if last_above >= rows[-1]['t']:
        return math.inf
    return last_above - t_from


def tracking_metrics(log, t_start: float = 0.0):
    """Metrics of `metrics.compute_metrics` for a log returned by `simulate`."""
    return compute_metrics([r['t'] for r in log],
                           [r['x'] - r['ref'].x for r in log],
                           [r['y'] - r['ref'].y for r in log],
                           [r['v_cmd'] for r in log],
                           [r['w_cmd'] for r in log], t_start)
