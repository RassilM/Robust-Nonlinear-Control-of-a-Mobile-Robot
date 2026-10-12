"""Run a batch of headless Gazebo experiments and summarize the metrics.

Usage:
    ros2 run tb3_robust_control run_experiments \
        --controllers inh_smc fbsmc kanayama --scenarios nominal wind_gust combined

Every (controller, scenario) pair is simulated without GUI (real time, so one figure-8
run of 180 s takes about 3 minutes). Results are written to <out>/<controller>_<trajectory>_
<scenario>.csv/.json, and a summary table is printed and saved to <out>/summary.csv.
"""

import argparse
import csv
from datetime import datetime
import json
import os
import subprocess
import sys

KEYS = ['IAE_x', 'IAE_y', 'ISE_x', 'ISE_y', 'RMSE', 'max_error', 'P_avg']


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--controllers', nargs='+', default=['inh_smc', 'fbsmc', 'kanayama'])
    parser.add_argument('--scenarios', nargs='+', default=['nominal'])
    parser.add_argument('--trajectory', default='figure8')
    parser.add_argument('--duration', type=float, default=180.0)
    parser.add_argument('--feedback', default='ground_truth', choices=['ground_truth', 'odom'])
    parser.add_argument('--launch-args', nargs='*', default=[], metavar='NAME:=VALUE',
                        help='extra launch arguments, e.g. wheel_friction:=0.3 world:=empty')
    parser.add_argument('--out', default=os.path.expanduser(
        f"~/rnc_results/batch_{datetime.now().strftime('%Y%m%d_%H%M%S')}"))
    args = parser.parse_args(argv)

    os.makedirs(args.out, exist_ok=True)
    runs = [(c, s) for s in args.scenarios for c in args.controllers]
    summary = []
    for k, (controller, scenario) in enumerate(runs, 1):
        name = f'{controller}_{args.trajectory}_{os.path.splitext(os.path.basename(scenario))[0]}'
        print(f'[{k}/{len(runs)}] {name} ...', flush=True)
        cmd = ['ros2', 'launch', 'tb3_robust_control', 'simulation.launch.py',
               'gui:=false', 'rviz:=false', 'auto_shutdown:=true',
               f'controller:={controller}', f'scenario:={scenario}',
               f'trajectory:={args.trajectory}', f'duration:={args.duration}',
               f'feedback:={args.feedback}', f'log_dir:={args.out}', f'run_name:={name}',
               *args.launch_args]
        with open(os.path.join(args.out, name + '.log'), 'w') as log:
            subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT,
                           timeout=args.duration + 120)
        result = os.path.join(args.out, name + '.json')
        if not os.path.isfile(result):
            print(f'    FAILED, see {name}.log', file=sys.stderr)
            continue
        with open(result) as f:
            metrics = json.load(f)['metrics']
        summary.append({'controller': controller, 'scenario': scenario, **metrics})
        print('    ' + '  '.join(f'{key}={metrics[key]:.4f}' for key in KEYS), flush=True)

    if not summary:
        return 1
    with open(os.path.join(args.out, 'summary.csv'), 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['controller', 'scenario'] + KEYS)
        writer.writeheader()
        writer.writerows(summary)
    print(f"\n{'controller':<10} {'scenario':<22} " + ' '.join(f'{k:>9}' for k in KEYS))
    for row in summary:
        print(f"{row['controller']:<10} {row['scenario']:<22} "
              + ' '.join(f'{row[k]:9.4f}' for k in KEYS))
    print(f'\nResults in {args.out} (compare: ros2 run tb3_robust_control plot_results '
          f'{args.out}/*_{args.trajectory}_*.csv)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
