"""Delay predictor: propagation of the measured pose with the commands already sent."""

import math

import pytest

from tb3_robust_control.controllers import make_controller, RobotState
from tb3_robust_control.delay_predictor import DelayPredictor
from tb3_robust_control.offline_sim import OfflineConfig, simulate
from tb3_robust_control.trajectories import make_trajectory

# Real TurtleBot3 (open-loop identification on the odometry pose): a command acts about 0.2 s
# after it is sent, the measured pose is about 0.03 s old, wheel velocity lag 0.09 s
REAL_ROBOT = dict(cmd_delay_steps=6, meas_delay_steps=1, actuator_tau=0.09, accel_limit=1.77,
                  yaw_accel_limit=13.8)


def test_without_commands_the_robot_is_assumed_at_rest():
    p = DelayPredictor(0.24)
    assert p.lead == pytest.approx(0.21)
    s = RobotState(0.3, -0.2, 1.0)
    assert p.predict(5.0, s) == s
    assert DelayPredictor(0.0).predict(5.0, s) == s


def test_constant_command_moves_the_pose_along_the_arc_of_the_whole_delay():
    """Steady (v, w): the robot moves during the measurement delay and until the command acts."""
    p = DelayPredictor(0.24, measurement_delay=0.03, lag=0.09)
    v, w = 0.1, 0.5
    for k in range(300):                        # 10 s at 30 Hz: the lag has settled
        p.record(k / 30, v, w)
    t = 299 / 30
    out = p.predict(t, RobotState(0.0, 0.0, 0.0))
    d = 0.24                                    # measured at t - 0.03, predicted at t + 0.21
    assert out.theta == pytest.approx(w * d, abs=1e-6)
    assert out.x == pytest.approx(v / w * math.sin(w * d), abs=1e-5)
    assert out.y == pytest.approx(v / w * (1 - math.cos(w * d)), abs=1e-5)
    assert (out.v, out.w) == pytest.approx((v, w))     # velocities when the command acts


def test_a_new_command_has_not_acted_yet():
    """A command sent less than `lead` ago does not move the predicted pose."""
    p = DelayPredictor(0.24, measurement_delay=0.03, lag=0.0)
    p.record(0.0, 0.0, 0.0)
    p.record(1.0, 0.2, 0.0)                     # acts from 1.21 s
    assert p.predict(1.0, RobotState(0.0, 0.0, 0.0)).x == pytest.approx(0.0)
    # at t = 1.1 s: moves from 1.21 to 1.31 s
    assert p.predict(1.1, RobotState(0.0, 0.0, 0.0)).x == pytest.approx(0.2 * 0.1)


def test_the_history_stays_short():
    p = DelayPredictor(0.24)
    for k in range(3000):
        p.record(k / 30, 0.1, 0.0)
    assert len(p.times) < 60


def _tracking_rmse(cmd_delay_steps, predictor, measured_velocity=False):
    cfg = OfflineConfig(duration=40.0, **{**REAL_ROBOT, 'cmd_delay_steps': cmd_delay_steps},
                        predictor=DelayPredictor(0.24) if predictor else None)
    log = simulate(make_controller('inh_smc_tuned', use_measured_velocity=measured_velocity),
                   make_trajectory('figure8'), cfg)
    e = [math.hypot(r['x'] - r['ref'].x, r['y'] - r['ref'].y) for r in log if r['t'] > 5]
    return math.sqrt(sum(x * x for x in e) / len(e))


@pytest.mark.parametrize('cmd_delay_steps', [4, 6, 12])     # 0.13, 0.2 (model) and 0.4 s
@pytest.mark.parametrize('measured_velocity', [False, True])
def test_the_predictor_halves_the_tracking_error_of_the_delayed_robot(cmd_delay_steps,
                                                                      measured_velocity):
    without, with_predictor = (_tracking_rmse(cmd_delay_steps, p, measured_velocity)
                               for p in (False, True))
    assert with_predictor < 0.65 * without
