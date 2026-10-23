"""Open-loop identification of the TurtleBot3 actuation, then an offline check of the controllers.

    ros2 run tb3_robust_control identify_robot                    # run the steps, save a CSV
    ros2 run tb3_robust_control identify_robot --analyze FILE.csv # analyze an existing CSV

The robot first turns on the spot (steps of the yaw rate up to 2 rad/s), then moves at most
20 cm forward and backward: keep a free circle of about 0.5 m around it. The commands go
through the watchdog running on the robot (robot/cmd_vel_watchdog.py). Nothing else may
publish velocity commands during the sequence (stop the controller launch first).

For every step of the command, the analysis measures on /odom the delay, the time constant,
the maximal acceleration and the steady-state gain of the response. The offline simulator
(offline_sim) is then run with this actuation for each controller: a controller that is not
stable there must not be run on the robot.
"""

import argparse
import csv
from datetime import datetime
import json
import math
import os
import signal
import statistics
import sys
import time

CONTROL_RATE = 30.0     # [Hz] rate of the tracking controller (config/controllers.yaml)
REST = 1.5              # [s] pause between two steps


def step_sequence(scale: float = 1.0):
    """(duration [s], v [m/s], w [rad/s]) segments of the identification run."""
    seq = [(2.0, 0.0, 0.0)]
    for w in (0.5, -0.5, 1.0, -1.0, 2.0, -2.0):           # turns on the spot
        seq += [(2.0, 0.0, scale * w), (REST, 0.0, 0.0)]
    seq += [(0.5, 0.0, scale * (1.0 if k % 2 == 0 else -1.0)) for k in range(6)]   # 1 Hz square
    seq += [(REST, 0.0, 0.0)]
    for v in (0.1, -0.1, 0.2, -0.2):                       # at most 20 cm forward/backward
        seq += [(1.0, scale * v, 0.0), (REST, 0.0, 0.0)]
    return seq


# --------------------------------------------------------------------------- analysis
# Actuator model fitted on each channel (v and w):
#   y = g u(t - delay) filtered by a first-order lag `tau`, with |dy/dt| <= accel.
DELAYS = [0.01 * k for k in range(31)]                                            # [s]
TAUS = [0.0, 0.01, 0.02, 0.03, 0.05, 0.07, 0.1, 0.13, 0.16, 0.2, 0.25, 0.3, 0.4]  # [s]
ACCELS = [0.3 * 1.1 ** k for k in range(52)] + [math.inf]   # 0.3 to 42, ratio 1.1
FIT_DT = 0.005


def _unique_samples(rows, key):
    """Measured samples (time of reception, value), one per odometry message."""
    out, last = [], None
    for r in rows:
        if r['odom_t'] != last and not math.isnan(r['odom_t']):
            out.append((r['odom_t'], r[key]))
            last = r['odom_t']
    return out


def _measured_samples(rows, key, cmd_key):
    """Odometry samples without the outliers, and the number of outliers.

    Older TurtleBot3 drivers (ROS 2 Humble) do not wrap the IMU heading difference: when the
    heading crosses +-pi, the yaw rate of /odom jumps to about 2 pi / 40 ms = 150 rad/s.
    """
    bound = 2.0 * max(abs(r[cmd_key]) for r in rows) + 0.5
    samples = _unique_samples(rows, key)
    kept = [(t, y) for t, y in samples if abs(y) <= bound]
    return kept, len(samples) - len(kept)


def _relative_noise(rows, samples, cmd_key):
    """Standard deviation of the measured velocity in steady state, relative to the command."""
    ratios = []
    switches = [i for i in range(1, len(rows)) if rows[i][cmd_key] != rows[i - 1][cmd_key]]
    for k, i in enumerate(switches):
        t_end = rows[switches[k + 1]]['t'] if k + 1 < len(switches) else rows[-1]['t']
        cmd = rows[i][cmd_key]
        tail = [y for t, y in samples if t_end - 0.6 <= t < t_end]
        if abs(cmd) >= 0.05 and t_end - rows[i]['t'] >= 0.9 and len(tail) >= 4:
            ratios.append(statistics.pstdev(tail) / abs(cmd))
    return statistics.median(ratios) if ratios else 0.0


def _steady_state_gain(rows, samples, cmd_key):
    """Median ratio measured / commanded velocity over the end of the long steps."""
    gains = []
    switches = [i for i in range(1, len(rows)) if rows[i][cmd_key] != rows[i - 1][cmd_key]]
    for k, i in enumerate(switches):
        t_end = rows[switches[k + 1]]['t'] if k + 1 < len(switches) else rows[-1]['t']
        cmd = rows[i][cmd_key]
        if abs(cmd) < 0.05 or t_end - rows[i]['t'] < 0.9:
            continue
        tail = [y for t, y in samples if t_end - 0.4 <= t < t_end]
        if len(tail) >= 2:
            gains.append(statistics.fmean(tail) / cmd)
    if not gains:
        raise ValueError('no settled step: is /odom moving?')
    return statistics.median(gains)


def _fit_rms(u, idx_meas, y_meas, d, tau, acc):
    """RMS error between the measured samples and the model, for arrays of parameters."""
    import numpy as np
    shift = np.round(d / FIT_DT).astype(int)
    alpha = np.where(tau > 0.0, FIT_DT / np.maximum(tau, 1e-9), 1.0).clip(max=1.0)
    step_max = acc * FIT_DT
    y = np.zeros(d.size)
    sse = np.zeros(d.size)
    j = 0
    for i in range(int(idx_meas[-1]) + 1):
        y += np.clip(alpha * (u[np.maximum(i - shift, 0)] - y), -step_max, step_max)
        while j < idx_meas.size and idx_meas[j] == i:
            sse += (y - y_meas[j]) ** 2
            j += 1
    return np.sqrt(sse / j)


def _best(rms, d):
    """Index of the best fit; among equivalent fits, the largest delay (the safe choice:
    with odometry at ~20 Hz, delays shorter than the sample period cannot be told apart)."""
    import numpy as np
    candidates = np.flatnonzero(rms <= rms.min() * (1.0 + 1e-3) + 1e-12)
    return int(candidates[np.argmax(d[candidates])])


def fit_channel(rows, cmd_key, meas_key):
    """Fit (delay, tau, accel) of the actuator model on one channel: coarse grid, then a
    finer grid around the best point."""
    import numpy as np
    samples, outliers = _measured_samples(rows, meas_key, cmd_key)
    if len(samples) < 20:
        raise ValueError(f'too few odometry samples ({len(samples)})')
    gain = _steady_state_gain(rows, samples, cmd_key)
    t_cmd = np.array([r['t'] for r in rows])
    u_cmd = np.array([r[cmd_key] for r in rows])
    t_fine = np.arange(int(t_cmd[-1] / FIT_DT) + 1) * FIT_DT
    u = gain * u_cmd[np.clip(np.searchsorted(t_cmd, t_fine, side='right') - 1, 0, None)]
    u[t_fine < t_cmd[0]] = 0.0
    t_meas = np.array([t for t, _ in samples])
    y_meas = np.array([y for _, y in samples])
    keep = (t_meas >= 0.0) & (t_meas < t_fine[-1])
    idx_meas, y_meas = np.round(t_meas[keep] / FIT_DT).astype(int), y_meas[keep]

    d, tau, acc = (a.ravel() for a in np.meshgrid(DELAYS, TAUS, ACCELS, indexing='ij'))
    rms = _fit_rms(u, idx_meas, y_meas, d, tau, acc)
    k = _best(rms, d)
    d0, tau0, acc0 = d[k], tau[k], acc[k]
    fine_d = [max(0.0, d0 + 0.005 * i) for i in range(-6, 7)]
    fine_tau = sorted({max(0.0, tau0 + dt) for dt in (-0.02, -0.01, 0.0, 0.01, 0.02)})
    fine_acc = ([acc0] if math.isinf(acc0) else
                [acc0 * 1.1 ** (i / 5) for i in range(-5, 6)])
    d, tau, acc = (a.ravel() for a in np.meshgrid(fine_d, fine_tau, fine_acc, indexing='ij'))
    rms = _fit_rms(u, idx_meas, y_meas, d, tau, acc)
    k = _best(rms, d)
    return {'delay': float(d[k]), 'tau': float(tau[k]), 'accel': float(acc[k]),
            'gain': float(gain), 'fit_rms': float(rms[k]), 'samples': int(y_meas.size),
            'outliers': outliers, 'noise': _relative_noise(rows, samples, cmd_key)}


def analyze(rows):
    """Identify the actuation (v and w channels) from the rows written by the node."""
    result = {ch: fit_channel(rows, cmd, meas) for ch, cmd, meas in
              (('v', 'v_cmd', 'v'), ('w', 'w_cmd', 'w'))}
    odom_t = [t for t, _ in _unique_samples(rows, 'w')]
    periods = [b - a for a, b in zip(odom_t, odom_t[1:])]
    result['odom_rate'] = 1.0 / statistics.median(periods)
    return result


def offline_config_kwargs(ident):
    """OfflineConfig arguments reproducing the identified actuation.

    The fitted delay (command -> measured response) becomes a measurement delay: in the loop
    both are equivalent. The odometry is held between two messages (`meas_hold_steps`).
    """
    def finite(a):
        return 0.0 if math.isinf(a) else a

    return dict(
        meas_delay_steps=round(max(ident['v']['delay'], ident['w']['delay']) * CONTROL_RATE),
        meas_hold_steps=max(1, round(CONTROL_RATE / ident['odom_rate'])),
        actuator_tau=max(ident['v']['tau'], ident['w']['tau']),
        accel_limit=finite(ident['v']['accel']),
        yaw_accel_limit=finite(ident['w']['accel']),
        gain_v=ident['v']['gain'],
        gain_w=ident['w']['gain'],
    )


MAX_ERROR = 0.30      # [m] a stable controller stays within this error in every scenario...
FINAL_ERROR = 0.05    # [m] ... and is back below this mean error over the last 15 s
# (with a loop delay d, the robot lags the reference by about v d: 2.5 cm at 0.1 m/s for 250 ms)


def check_controllers(ident, gains_by_controller, duration=75.0):
    """Offline simulation of each controller with the identified actuation.

    Scenarios: nominal (with the measured velocity noise), extra sensor noise, and a 10 cm
    sideways slide (a push seen by the sensor). Returns the OfflineConfig arguments and, per
    controller and scenario, the max error, the mean error over the last 15 s and whether the
    controller is considered stable (bounded and converging, see MAX_ERROR and FINAL_ERROR).
    """
    from .controllers import make_controller
    from .offline_sim import OfflineConfig, simulate
    from .trajectories import make_trajectory

    actuation = offline_config_kwargs(ident)
    v_noise = ident['v'].get('noise', 0.0) * 0.1     # std at 0.1 m/s (noise grows with speed)
    scenarios = {
        'nominal': {'meas_noise': (0.0, 0.0, v_noise)},
        'noise': {'meas_noise': (0.005, 0.01, max(0.005, v_noise))},
        'push': {'meas_noise': (0.0, 0.0, v_noise),
                 'drift': lambda t: (0.0, 0.1) if 15.0 <= t < 16.0 else (0.0, 0.0)},
    }
    traj = make_trajectory('figure8')
    variants = {}
    for name, gains in gains_by_controller.items():
        variants[name] = (name, gains)
        if name in ('inh_smc', 'inh_smc_tuned', 'fbsmc'):
            # same law fed with the commanded velocity (robot.launch.py measured_velocity:=false)
            variants[f'{name} (cmd v)'] = (name, {**gains, 'use_measured_velocity': False})
    report = {}
    for label, (name, gains) in variants.items():
        report[label] = {}
        for scenario, kwargs in scenarios.items():
            log = simulate(make_controller(name, **gains), traj,
                           OfflineConfig(duration=duration, **actuation, **kwargs))
            errors = [math.hypot(r['x'] - r['ref'].x, r['y'] - r['ref'].y) for r in log]
            tail = [e for r, e in zip(log, errors) if r['t'] >= duration - 15.0]
            max_error, final = max(errors), statistics.fmean(tail)
            report[label][scenario] = {'max_error': max_error, 'final_error': final,
                                       'stable': max_error < MAX_ERROR and final < FINAL_ERROR}
    return actuation, report


# ---------------------------------------------------------------------------- ROS node
def run_identification(args):
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions

    from .controller_node import yaw_from_quaternion
    from .disturbance_node import interrupt_on_signals

    sequence = step_sequence(args.scale)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    interrupt_on_signals()
    node = Node('identify_robot')
    pub = node.create_publisher(TwistStamped, args.cmd_topic, 10)
    last = {'odom_t': float('nan'), 'v': 0.0, 'w': 0.0, 'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    t_start = [None]

    def on_odom(msg):
        now = time.monotonic()
        tw, pose = msg.twist.twist, msg.pose.pose
        last.update(odom_t=now - (t_start[0] or now), v=tw.linear.x, w=tw.angular.z,
                    x=pose.position.x, y=pose.position.y,
                    yaw=yaw_from_quaternion(pose.orientation))
        last['received'] = True

    node.create_subscription(Odometry, args.odom_topic, on_odom, qos_profile_sensor_data)

    def publish(v, w):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        pub.publish(msg)

    rows = []
    try:
        deadline = time.monotonic() + 10.0
        while 'received' not in last and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if 'received' not in last:
            print(f'No message on {args.odom_topic} after 10 s: is the robot bringup running, '
                  'with the same ROS_DOMAIN_ID?', file=sys.stderr)
            return 1
        if node.count_subscribers(args.cmd_topic) == 0:
            print(f'Nobody receives {args.cmd_topic}: start cmd_vel_watchdog.py on the robot '
                  '(or use --cmd-topic /cmd_vel).', file=sys.stderr)
            return 1
        others = node.count_publishers(args.cmd_topic) - 1
        if others > 0:
            print(f'{others} other publisher(s) on {args.cmd_topic}: stop the controller '
                  'launch (or teleop) first.', file=sys.stderr)
            return 1
        total = sum(d for d, _, _ in sequence)
        print(f'Identification: {total:.0f} s. The robot turns on the spot, then moves up to '
              f'{20 * args.scale:.0f} cm forward and backward.')
        if not args.yes and input('Is the area around the robot clear? [y/N] ').strip().lower() \
                not in ('y', 'yes', 'o', 'oui'):
            print('Cancelled.')
            return 1
        t_start[0] = time.monotonic()
        last['odom_t'] = float('nan')
        bounds, acc = [], 0.0
        for d, v, w in sequence:
            acc += d
            bounds.append((acc, v, w))
        period = 1.0 / 50.0
        k = 0
        while True:
            t = time.monotonic() - t_start[0]
            while k < len(bounds) and t >= bounds[k][0]:
                k += 1
            if k == len(bounds):
                break
            _, v, w = bounds[k]
            publish(v, w)
            rows.append({'t': t, 'v_cmd': v, 'w_cmd': w, **{key: last[key] for key in
                         ('odom_t', 'v', 'w', 'x', 'y', 'yaw')}})
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(max(0.0, period - (time.monotonic() - t_start[0] - t)))
    except KeyboardInterrupt:
        print('Interrupted: robot stopped.')
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        for _ in range(5):
            publish(0.0, 0.0)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()

    if not rows:
        return 1
    out = os.path.expanduser(args.out or os.path.join(
        '~/rnc_results', f"identification_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f'Saved {out}')
    return report(out, args.params)


# ------------------------------------------------------------------------------ report
def load_rows(path):
    with open(path, newline='') as f:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]


def load_gains(params_file):
    import yaml
    if not params_file:
        from ament_index_python.packages import get_package_share_directory
        params_file = os.path.join(get_package_share_directory('tb3_robust_control'),
                                   'config', 'controllers.yaml')
    with open(params_file) as f:
        cfg = yaml.safe_load(f)['tracking_controller']['ros__parameters']
    return {name: cfg['gains'].get(name, {}) for name in ('inh_smc', 'inh_smc_tuned')}


def report(path, params_file=None):
    ident = analyze(load_rows(path))
    print(f"\nOdometry rate: {ident['odom_rate']:.1f} Hz")
    print(f"{'':3s} {'delay':>8s} {'tau':>8s} {'max accel':>16s} {'gain':>6s} {'noise':>6s} "
          f"{'fit rms':>8s} {'outliers':>8s}")
    for ch, unit in (('v', 'm/s^2'), ('w', 'rad/s^2')):
        r = ident[ch]
        accel = 'none' if math.isinf(r['accel']) else f"{r['accel']:.2f}"
        print(f"{ch:3s} {1000 * r['delay']:6.0f}ms {1000 * r['tau']:6.0f}ms {accel:>8s} {unit:7s} "
              f"{r['gain']:6.2f} {100 * r['noise']:5.0f}% {r['fit_rms']:8.3f} {r['outliers']:8d}")
    if ident['w']['outliers']:
        print(f"  {ident['w']['outliers']} yaw-rate sample(s) ignored: jumps of 2 pi when the heading "
              'crosses +-pi (old TurtleBot3 driver, see the guide)')
    delay = max(ident['v']['delay'], ident['w']['delay'])
    print(f'  With this delay, the robot lags the reference by about {100 * delay * 0.1:.1f} cm '
          'at 0.1 m/s.')
    actuation, results = check_controllers(ident, load_gains(params_file))
    print('\nOffline check with this actuation (figure-eight; max error / mean error over the '
          'last 15 s):')
    verdict = {}
    for name, res in results.items():
        verdict[name] = all(r['stable'] for r in res.values())
        print(f'  {name:20s} ' + '  '.join(
            f"{k} {1000 * r['max_error']:.0f}/{1000 * r['final_error']:.0f} mm"
            for k, r in res.items())
            + ('  -> OK' if verdict[name] else '  -> NOT STABLE: do not run it on the robot'))
    print('  (cmd v): the law uses the commanded velocity instead of the measured one, better when '
          'the odometry velocity is noisy: robot.launch.py measured_velocity:=false')
    with open(os.path.splitext(path)[0] + '.json', 'w') as f:
        json.dump({'identification': ident, 'offline_actuation': actuation,
                   'offline_max_error': results, 'offline_ok': verdict}, f, indent=2)
    return 0 if verdict.get('inh_smc_tuned', True) or verdict.get('inh_smc_tuned (cmd v)', True) else 2


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--analyze', metavar='CSV', help='analyze an existing identification CSV')
    parser.add_argument('--scale', type=float, default=1.0,
                        help='scale of the steps, 0 < scale <= 1 (default 1)')
    parser.add_argument('--yes', action='store_true', help='do not ask for confirmation')
    parser.add_argument('--out', help='CSV file (default ~/rnc_results/identification_<date>.csv)')
    parser.add_argument('--params', help='controller parameters (default: config/controllers.yaml)')
    parser.add_argument('--cmd-topic', default='/cmd_vel_watchdog',
                        help='velocity topic (default: through the watchdog running on the robot)')
    parser.add_argument('--odom-topic', default='/odom')
    args = parser.parse_args(argv)
    if not 0.0 < args.scale <= 1.0:
        parser.error('--scale must be in (0, 1]')
    if args.analyze:
        return report(args.analyze, args.params)
    return run_identification(args)


if __name__ == '__main__':
    sys.exit(main())
