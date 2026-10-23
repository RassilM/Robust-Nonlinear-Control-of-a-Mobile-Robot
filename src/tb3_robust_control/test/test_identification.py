"""Identification of the actuation on synthetic data (no ROS needed)."""

import math
import random

import pytest

from tb3_robust_control.identification import (analyze, check_controllers, offline_config_kwargs,
                                               step_sequence)

pytest.importorskip('numpy')


def synthetic_rows(delay=0.08, tau=0.06, accel_v=1.0, accel_w=3.0, gain_v=0.95, gain_w=1.0,
                   odom_rate=20.0, noise=0.003, seed=0):
    """Rows like those written by the identification node, for a known actuator."""
    rng = random.Random(seed)
    seq = step_sequence()
    bounds, acc = [], 0.0
    for d, v, w in seq:
        acc += d
        bounds.append((acc, v, w))

    def command(t):
        for end, v, w in bounds:
            if t < end:
                return v, w
        return 0.0, 0.0

    h = 0.001
    y = {'v': 0.0, 'w': 0.0}
    rows, odom = [], {'odom_t': float('nan'), 'v': 0.0, 'w': 0.0}
    next_odom, next_row = 0.0, 0.0
    for k in range(int(acc / h)):
        t = k * h
        v_d, w_d = command(t - delay) if t >= delay else (0.0, 0.0)
        for ch, target, a in (('v', gain_v * v_d, accel_v), ('w', gain_w * w_d, accel_w)):
            dy = (target - y[ch]) * min(1.0, h / tau) if tau > 0 else target - y[ch]
            y[ch] += max(-a * h, min(a * h, dy))
        if t >= next_odom:
            odom = {'odom_t': t, 'v': y['v'] + rng.gauss(0, noise),
                    'w': y['w'] + rng.gauss(0, 3 * noise)}
            next_odom += 1.0 / odom_rate
        if t >= next_row:
            v_c, w_c = command(t)
            rows.append({'t': t, 'v_cmd': v_c, 'w_cmd': w_c, 'x': 0.0, 'y': 0.0, 'yaw': 0.0,
                         **odom})
            next_row += 1.0 / 50.0
    return rows


def test_identification_recovers_the_actuator():
    ident = analyze(synthetic_rows())
    assert ident['odom_rate'] == pytest.approx(20.0, rel=0.05)
    for ch, accel, gain in (('v', 1.0, 0.95), ('w', 3.0, 1.0)):
        r = ident[ch]
        assert r['gain'] == pytest.approx(gain, abs=0.03)
        assert r['delay'] == pytest.approx(0.08, abs=0.04)
        assert r['accel'] == pytest.approx(accel, rel=0.35)


def test_identification_of_a_fast_actuator_has_no_acceleration_limit():
    ident = analyze(synthetic_rows(delay=0.05, tau=0.0, accel_v=math.inf, accel_w=math.inf))
    assert ident['w']['accel'] >= 8.0
    assert ident['w']['delay'] == pytest.approx(0.05, abs=0.04)


def test_offline_check_flags_the_unbounded_high_gain_law():
    """With a Gazebo-like yaw acceleration limit, the first high-gain tuning (no bound on the
    correction) must be reported unstable and the current tuning stable."""
    ident = analyze(synthetic_rows(delay=0.05, tau=0.0, accel_v=1.0, accel_w=1.2))
    assert offline_config_kwargs(ident)['meas_hold_steps'] == 2   # 20 Hz odometry, 30 Hz control
    old = dict(k1=1.0, k2=1.0, upsilon1=2.0, mu=1.14, nu_max=0.0, integral_zone=0.0)
    _, report = check_controllers(ident, {'inh_smc_tuned': {}}, duration=60.0)
    assert all(r['stable'] for r in report['inh_smc_tuned'].values())
    _, report = check_controllers(ident, {'inh_smc_tuned': old}, duration=60.0)
    assert not all(r['stable'] for r in report['inh_smc_tuned'].values())
