"""Closed-loop tests on a unicycle model (no ROS needed): `python3 -m pytest test/`."""

import math

import pytest

from tb3_robust_control.controllers import make_controller, RobotState, saturate_diamond
from tb3_robust_control.offline_sim import OfflineConfig, recovery_time, simulate, tracking_metrics
from tb3_robust_control.trajectories import make_trajectory, TRAJECTORIES

CONTROLLERS = ['kanayama', 'fbsmc', 'inh_smc', 'inh_smc_tuned']


@pytest.mark.parametrize('name', sorted(TRAJECTORIES))
def test_start_pose_is_the_reference_at_t0(name):
    traj = make_trajectory(name, center_x=0.3, center_y=-0.2)
    ref = traj.sample(0.0)
    assert traj.start_pose() == pytest.approx((ref.x, ref.y, ref.theta))
    assert ref.v > 0.03


@pytest.mark.parametrize('name', sorted(TRAJECTORIES))
def test_trajectories_fit_in_the_2m_robot_area(name):
    traj = make_trajectory(name)
    for k in range(4000):
        ref = traj.sample(k * traj.period / 4000)
        assert max(abs(ref.x), abs(ref.y)) <= 0.8 + 1e-9


@pytest.mark.parametrize('name', sorted(TRAJECTORIES))
def test_trajectory_derivatives_are_consistent(name):
    traj, h = make_trajectory(name), 1e-5
    for t in (3.0, 17.0, 41.0):
        a, b, r = traj.sample(t - h), traj.sample(t + h), traj.sample(t)
        assert (b.x - a.x) / (2 * h) == pytest.approx(r.vx, abs=1e-6)
        assert (b.y - a.y) / (2 * h) == pytest.approx(r.vy, abs=1e-6)
        assert (b.vx - a.vx) / (2 * h) == pytest.approx(r.ax, abs=1e-6)
        assert (b.vy - a.vy) / (2 * h) == pytest.approx(r.ay, abs=1e-6)


@pytest.mark.parametrize('name', sorted(TRAJECTORIES))
def test_references_respect_wheel_limits(name):
    traj = make_trajectory(name)
    for k in range(2000):
        ref = traj.sample(k * traj.period / 2000)
        assert ref.v + 0.08 * abs(ref.w) < 0.2108


def test_diamond_saturation_keeps_curvature():
    v, w = saturate_diamond(0.3, 2.0, 0.2108, 0.08)
    assert abs(v) + 0.08 * abs(w) == pytest.approx(0.2108)
    assert w / v == pytest.approx(2.0 / 0.3)


@pytest.mark.parametrize('controller', CONTROLLERS)
def test_nominal_tracking(controller):
    log = simulate(make_controller(controller), make_trajectory('figure8'),
                   OfflineConfig(duration=90.0))
    assert tracking_metrics(log)['max_error'] < 0.01


@pytest.mark.parametrize('controller', CONTROLLERS)
def test_converges_from_initial_offset(controller):
    log = simulate(make_controller(controller), make_trajectory('figure8'),
                   OfflineConfig(duration=180.0, initial_offset=(0.3, -0.3, 0.5)))
    final = log[-1]
    assert math.hypot(final['x'] - final['ref'].x, final['y'] - final['ref'].y) < 0.02


@pytest.mark.parametrize('controller', ['fbsmc', 'inh_smc', 'inh_smc_tuned'])
def test_robust_to_bounded_matched_disturbance(controller):
    def disturbance(t):
        return 0.03 * math.sin(0.5 * t), 0.2 * math.sin(0.3 * t)

    cfg = OfflineConfig(duration=180.0, disturbance=disturbance, actuator_tau=0.15,
                        gain_v=0.95, gain_w=1.10)
    metrics = tracking_metrics(simulate(make_controller(controller),
                                        make_trajectory('figure8'), cfg), t_start=30.0)
    assert metrics['max_error'] < 0.06


def _lateral_push(t):
    """The robot slides at 0.12 m/s along +y during 1 s (a push of about 12 cm)."""
    return (0.0, 0.12) if 15.0 <= t < 16.0 else (0.0, 0.0)


def test_tuned_controller_returns_much_faster_after_a_push():
    cfg = OfflineConfig(duration=75.0, accel_limit=1.0, meas_delay_steps=1,
                        actuator_tau=0.05, drift=_lateral_push)
    traj = make_trajectory('figure8')
    paper = recovery_time(simulate(make_controller('inh_smc'), traj, cfg), 16.0, 0.01)
    tuned = recovery_time(simulate(make_controller('inh_smc_tuned'), traj, cfg), 16.0, 0.01)
    assert tuned < 6.0
    assert tuned < paper / 5.0


def test_tuned_controller_is_stable_with_delay_and_actuator_lag():
    def disturbance(t):
        sine = math.sin(2.0 * math.pi * 0.05 * t)
        return 0.02 * sine, 0.2 * sine + (0.3 if 30.0 <= t < 40.0 else 0.0)

    cfg = OfflineConfig(duration=75.0, accel_limit=1.0, meas_delay_steps=3, actuator_tau=0.15,
                        disturbance=disturbance)
    log = simulate(make_controller('inh_smc_tuned'), make_trajectory('figure8'), cfg)
    assert tracking_metrics(log, t_start=5.0)['max_error'] < 0.05


def test_damped_inverse_stays_bounded_at_zero_speed():
    controller = make_controller('inh_smc_tuned')
    ref = make_trajectory('figure8').sample(10.0)
    controller.reset(ref)
    controller.v_state = 0.0
    _, w = controller.compute(1.0 / 30.0, RobotState(ref.x + 0.05, ref.y - 0.05, ref.theta, 0.0), ref)
    assert math.isfinite(w)
    assert w == 0.0        # damped inverse: lat * v / (v^2 + eps^2) with v = 0


def test_recovery_time():
    log = simulate(make_controller('inh_smc'), make_trajectory('circle'), OfflineConfig(duration=10.0))
    assert recovery_time(log, 2.0, 0.01) == 0.0
