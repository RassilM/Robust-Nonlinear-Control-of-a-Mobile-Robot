"""Lightweight closed-loop simulation of a unicycle (no ROS, no Gazebo).

Used by the unit tests and for quick gain tuning before running Gazebo.
"""

from dataclasses import dataclass, field
import math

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
    initial_offset: tuple = (0.0, 0.0, 0.0)       # (dx, dy, dtheta) of the robot at t = 0


def simulate(controller, trajectory, cfg: OfflineConfig = OfflineConfig()):
    """Return a list of dicts (t, ref, pose, command) sampled at the control rate."""
    dt = 1.0 / cfg.control_rate
    h = dt / cfg.substeps
    ref0 = trajectory.sample(0.0)
    x = ref0.x + cfg.initial_offset[0]
    y = ref0.y + cfg.initial_offset[1]
    th = ref0.theta + cfg.initial_offset[2]
    v_real, w_real = 0.0, 0.0
    controller.reset(ref0)
    log = []
    steps = int(cfg.duration * cfg.control_rate)
    for k in range(steps):
        t = k * dt
        ref = trajectory.sample(t)
        v_cmd, w_cmd = controller.compute(dt, RobotState(x, y, th, v_real, w_real), ref)
        v_cmd, w_cmd = saturate_diamond(v_cmd, w_cmd, cfg.v_max, cfg.half_track)
        controller.notify_applied(v_cmd, w_cmd)
        log.append({'t': t, 'ref': ref, 'x': x, 'y': y, 'theta': th,
                    'v_cmd': v_cmd, 'w_cmd': w_cmd})
        for j in range(cfg.substeps):
            tj = t + j * h
            dv, dw = cfg.disturbance(tj) if cfg.disturbance else (0.0, 0.0)
            v_target = cfg.gain_v * v_cmd + dv
            w_target = cfg.gain_w * w_cmd + dw
            if cfg.actuator_tau > 0.0:
                a = h / (cfg.actuator_tau + h)
                v_real += a * (v_target - v_real)
                w_real += a * (w_target - w_real)
            else:
                v_real, w_real = v_target, w_target
            x += h * v_real * math.cos(th)
            y += h * v_real * math.sin(th)
            th += h * w_real
    return log


def tracking_metrics(log, t_start: float = 0.0):
    """Metrics of `metrics.compute_metrics` for a log returned by `simulate`."""
    return compute_metrics([r['t'] for r in log],
                           [r['x'] - r['ref'].x for r in log],
                           [r['y'] - r['ref'].y for r in log],
                           [r['v_cmd'] for r in log],
                           [r['w_cmd'] for r in log], t_start)
