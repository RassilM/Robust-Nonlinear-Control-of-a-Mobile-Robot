"""Plot and compare tracking runs logged by the controller node.

Usage:
    ros2 run tb3_robust_control plot_results RUN.csv [RUN2.csv ...] [--save fig.png] [--no-show]

Prints the metrics table (IAE, ISE, RMSE, max error, P_avg, based on the true pose) and
plots the XY paths, the x / y tracking errors and the commands of every run.
"""

import argparse
import csv
import os
import re

from .metrics import compute_metrics


def load_run(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    return {key: [float(r[key]) for r in rows] for key in rows[0]}


def run_metrics(run, t_start=0.0):
    ex = [a - b for a, b in zip(run['x_true'], run['x_ref'])]
    ey = [a - b for a, b in zip(run['y_true'], run['y_ref'])]
    return compute_metrics(run['t'], ex, ey, run['v_cmd'], run['w_cmd'], t_start), ex, ey


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='+', help='run file(s) written by the controller node')
    parser.add_argument('--save', help='save the figure to this file (png, pdf, svg)')
    parser.add_argument('--no-show', action='store_true', help='do not open a window')
    parser.add_argument('--t-start', type=float, default=0.0,
                        help='ignore samples before this time for the metrics [s]')
    args = parser.parse_args(argv)

    import matplotlib
    if args.no_show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    # Legend label = file name without the leading date stamp
    runs = [(re.sub(r'^\d{8}_\d{6}_', '', os.path.splitext(os.path.basename(p))[0]), load_run(p))
            for p in args.csv]
    keys = ['IAE_x', 'IAE_y', 'ISE_x', 'ISE_y', 'RMSE', 'max_error', 'P_avg']
    width = max(len(name) for name, _ in runs)
    print(f"{'run':<{width}}  " + '  '.join(f'{k:>9}' for k in keys))

    fig, axes = plt.subplots(2, 2, figsize=(12, 9))
    ax_xy, ax_cmd, ax_ex, ax_ey = axes[0][0], axes[0][1], axes[1][0], axes[1][1]
    ax_xy.plot(runs[0][1]['x_ref'], runs[0][1]['y_ref'], 'k--', lw=1.2, label='reference', zorder=3)
    for name, run in runs:
        metrics, ex, ey = run_metrics(run, args.t_start)
        print(f'{name:<{width}}  ' + '  '.join(f'{metrics[k]:9.4f}' for k in keys))
        line, = ax_xy.plot(run['x_true'], run['y_true'], lw=1.2, label=name)
        ax_ex.plot(run['t'], ex, color=line.get_color(), lw=1.0, label=name)
        ax_ey.plot(run['t'], ey, color=line.get_color(), lw=1.0, label=name)
        ax_cmd.plot(run['t'], run['v_cmd'], color=line.get_color(), lw=1.0, label=f'{name}: v')
        ax_cmd.plot(run['t'], run['w_cmd'], color=line.get_color(), lw=0.8, ls=':',
                    label=f'{name}: ω')
        wind = [abs(fx) + abs(fy) > 0 for fx, fy in zip(run['wind_fx'], run['wind_fy'])]
        if any(wind):
            t_on = [t for t, on in zip(run['t'], wind) if on]
            for ax in (ax_ex, ax_ey):
                ax.axvspan(t_on[0], t_on[-1], color='tab:red', alpha=0.1)

    ax_xy.set(title='Path (true pose)', xlabel='x [m]', ylabel='y [m]', aspect='equal')
    ax_cmd.set(title='Commands', xlabel='t [s]', ylabel='v [m/s], ω [rad/s]')
    ax_ex.set(title='Tracking error x', xlabel='t [s]', ylabel='e_x [m]')
    ax_ey.set(title='Tracking error y', xlabel='t [s]', ylabel='e_y [m]')
    for ax in (ax_xy, ax_cmd, ax_ex, ax_ey):
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    if args.save:
        fig.savefig(args.save, dpi=150)
        print(f'Figure saved to {args.save}')
    if not args.no_show:
        plt.show()


if __name__ == '__main__':
    main()
