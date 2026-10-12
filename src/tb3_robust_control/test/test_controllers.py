"""Closed-loop tests on a unicycle model (no ROS needed): `python3 -m pytest test/`."""

import math

import pytest

from tb3_robust_control.controllers import make_controller, saturate_diamond
from tb3_robust_control.offline_sim import OfflineConfig, simulate, tracking_metrics
from tb3_robust_control.trajectories import make_trajectory, TRAJECTORIES

CONTROLLERS = ['kanayama', 'fbsmc', 'inh_smc']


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


@pytest.mark.parametrize('controller', ['fbsmc', 'inh_smc'])
def test_robust_to_bounded_matched_disturbance(controller):
    def disturbance(t):
        return 0.03 * math.sin(0.5 * t), 0.2 * math.sin(0.3 * t)

    cfg = OfflineConfig(duration=180.0, disturbance=disturbance, actuator_tau=0.15,
                        gain_v=0.95, gain_w=1.10)
    metrics = tracking_metrics(simulate(make_controller(controller),
                                        make_trajectory('figure8'), cfg), t_start=30.0)
    assert metrics['max_error'] < 0.06
