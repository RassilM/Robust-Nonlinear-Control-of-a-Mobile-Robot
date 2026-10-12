"""Plot tracking results: paths, pose errors, velocities, external forces and metrics.

Usage:
    ros2 run tb3_robust_control plot_results --latest
    ros2 run tb3_robust_control plot_results RUN.csv [RUN2.csv ...] [--save fig.png] [--no-show]
"""

import argparse
import csv
import math
import os
from pathlib import Path
import re

from .metrics import compute_metrics

REQUIRED_COLUMNS = {
    't', 'x_ref', 'y_ref', 'theta_ref', 'v_ref', 'w_ref', 'x_meas', 'y_meas',
    'x_true', 'y_true', 'theta_true', 'v_cmd', 'w_cmd', 'v_applied', 'w_applied', 'wind_fx', 'wind_fy',
}


def load_run(path):
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        missing = REQUIRED_COLUMNS - set(reader.fieldnames or [])
        if missing:
            raise ValueError(f'{path}: not a tracking log (missing columns: {sorted(missing)})')
        rows = list(reader)
    if len(rows) < 2:
        raise ValueError(f'{path}: at least two samples are needed')
    try:
        run = {key: [float(r[key]) for r in rows] for key in rows[0]}
    except (ValueError, TypeError) as exc:
        raise ValueError(f'{path}: invalid numeric data') from exc
    if not all(math.isfinite(x) for values in run.values() for x in values):
        raise ValueError(f'{path}: non-finite data')
    if any(b <= a for a, b in zip(run['t'], run['t'][1:])):
        raise ValueError(f'{path}: time is not increasing; check for competing simulation clocks')
    return run


def latest_run(log_dir):
    """Find the most recent trajectory CSV, excluding batch summary tables."""
    root = Path(log_dir).expanduser()
    candidates = []
    for path in root.rglob('*.csv'):
        with path.open(newline='') as f:
            fields = next(csv.reader(f), [])
        if REQUIRED_COLUMNS <= set(fields):
            candidates.append(path)
    if not candidates:
        raise ValueError(f'No tracking CSV found in {root}')
    return max(candidates, key=lambda p: p.stat().st_mtime_ns)


def run_metrics(run, t_start=0.0):
    ex = [a - b for a, b in zip(run['x_true'], run['x_ref'])]
    ey = [a - b for a, b in zip(run['y_true'], run['y_ref'])]
    return compute_metrics(run['t'], ex, ey, run['v_cmd'], run['w_cmd'], t_start), ex, ey


def force_windows(run):
    """Return separate force windows, preserving gaps between repeated pushes."""
    windows, start = [], None
    for t, fx, fy in zip(run['t'], run['wind_fx'], run['wind_fy']):
        active = math.hypot(fx, fy) > 0.0
        if active and start is None:
            start = t
        elif not active and start is not None:
            windows.append((start, t))
            start = None
    if start is not None:
        windows.append((start, run['t'][-1]))
    return windows


def fit_plot_window(fig):
    """Keep the interactive report within the screen; exports retain their full size."""
    window = getattr(fig.canvas.manager, 'window', None)
    if hasattr(window, 'screen'):  # Qt
        screen = window.screen().availableGeometry()
        width, height = screen.width(), screen.height()
    elif hasattr(window, 'winfo_screenwidth'):  # Tk
        width, height = window.winfo_screenwidth(), window.winfo_screenheight()
    else:
        return
    w, h = fig.get_size_inches()
    scale = min(1.0, (width - 80) / (w * fig.dpi), (height - 150) / (h * fig.dpi))
    if scale > 0.0 and scale < 1.0:
        fig.set_size_inches(w * scale, h * scale, forward=True)
        fig.tight_layout(rect=(0, 0, 1, 0.96))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='*', help='tracking CSV file(s)')
    parser.add_argument('--latest', action='store_true', help='plot the most recently saved tracking run')
    parser.add_argument('--log-dir', default='~/rnc_results',
                        help='search directory for --latest (recursive)')
    parser.add_argument('--save', help='save the figure (png, pdf, svg)')
    parser.add_argument('--no-show', action='store_true', help='do not open a window')
    parser.add_argument('--t-start', type=float, default=0.0,
                        help='ignore samples before this time for the metrics [s]')
    args = parser.parse_args(argv)
    if bool(args.csv) == args.latest:
        parser.error('provide CSV file(s) or --latest')
    if not math.isfinite(args.t_start):
        parser.error('--t-start must be finite')
    try:
        paths = [latest_run(args.log_dir)] if args.latest else [Path(p).expanduser() for p in args.csv]
        runs = [(re.sub(r'^\d{8}_\d{6}_', '', p.stem), load_run(p)) for p in paths]
        results = [run_metrics(run, args.t_start) for _, run in runs]
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    for path in paths:
        print(f'CSV: {path}')

    import matplotlib
    if args.no_show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    keys = ['IAE_x', 'IAE_y', 'ISE_x', 'ISE_y', 'RMSE', 'max_error', 'P_avg']
    width = max(len(name) for name, _ in runs)
    print(f"{'run':<{width}}  " + '  '.join(f'{k:>9}' for k in keys))

    fig, axes = plt.subplots(3, 3, figsize=(17, 12))
    ax_xy, ax_ep, ax_heading = axes[0]
    ax_ex, ax_ey, ax_force = axes[1]
    ax_v, ax_w, ax_metrics = axes[2]
    time_axes = (ax_ep, ax_heading, ax_ex, ax_ey, ax_force, ax_v, ax_w)
    reference = runs[0][1]
    ax_xy.plot(reference['x_ref'], reference['y_ref'], 'k--', lw=1.3, label='Reference', zorder=3)
    metric_text = []
    for (name, run), (metrics, ex, ey) in zip(runs, results):
        print(f'{name:<{width}}  ' + '  '.join(f'{metrics[k]:9.4f}' for k in keys))
        t = run['t']
        line, = ax_xy.plot(run['x_true'], run['y_true'], lw=1.4, label=f'{name}: ground truth')
        color = line.get_color()
        ax_xy.plot(run['x_meas'], run['y_meas'], color=color, ls=':', alpha=0.6,
                   lw=0.9, label=f'{name}: measured')
        ep = [math.hypot(x, y) for x, y in zip(ex, ey)]
        heading = [math.atan2(math.sin(a - b), math.cos(a - b))
                   for a, b in zip(run['theta_true'], run['theta_ref'])]
        for ax, values in ((ax_ep, ep), (ax_heading, heading), (ax_ex, ex), (ax_ey, ey)):
            ax.plot(t, values, color=color, lw=1.0, label=name)
        for ax, ref_key, cmd_key, applied_key in (
                (ax_v, 'v_ref', 'v_cmd', 'v_applied'), (ax_w, 'w_ref', 'w_cmd', 'w_applied')):
            ax.plot(t, run[ref_key], color=color, ls='--', lw=0.9, label=f'{name}: reference')
            ax.plot(t, run[cmd_key], color=color, lw=1.0, label=f'{name}: command')
            ax.plot(t, run[applied_key], color=color, ls=':', lw=0.9, label=f'{name}: applied')
        ax_force.plot(t, run['wind_fx'], color=color, lw=1.0, label=f'{name}: Fx')
        ax_force.plot(t, run['wind_fy'], color=color, ls='--', lw=1.0, label=f'{name}: Fy')
        for start, end in force_windows(run):
            for ax in time_axes:
                ax.axvspan(start, end, color=color, alpha=0.06)
        metric_text.append(
            f'{name}\n'
            f"  RMSE = {metrics['RMSE']:.4f} m ; max = {metrics['max_error']:.4f} m\n"
            f"  IAE x/y = {metrics['IAE_x']:.4f} / {metrics['IAE_y']:.4f} m·s\n"
            f"  ISE x/y = {metrics['ISE_x']:.4f} / {metrics['ISE_y']:.4f} m²·s\n"
            f"  P_avg = {metrics['P_avg']:.4f}")

    ax_xy.set(title='Trajectory', xlabel='x [m]', ylabel='y [m]', aspect='equal')
    ax_ep.set(title='Position error', ylabel='√(ex² + ey²) [m]')
    ax_heading.set(title='Heading error (wrapped to [−π, π])', ylabel='eθ [rad]')
    ax_ex.set(title='x error: ground truth − reference', ylabel='ex [m]')
    ax_ey.set(title='y error: ground truth − reference', ylabel='ey [m]')
    ax_force.set(title='Commanded external forces (world frame)', ylabel='Force [N]')
    ax_v.set(title='Linear velocity', ylabel='v [m/s]')
    ax_w.set(title='Angular velocity', ylabel='ω [rad/s]')
    for ax in time_axes:
        ax.set_xlabel('Time [s]')
    for ax in axes.flat:
        if ax is ax_metrics:
            continue
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=7)
    ax_metrics.axis('off')
    ax_metrics.set_title(f'Metrics (ground truth, t ≥ {args.t_start:g} s)')
    ax_metrics.text(0.0, 0.97, '\n\n'.join(metric_text), va='top', fontsize=8,
                    transform=ax_metrics.transAxes)
    ax_metrics.text(0.0, 0.0, 'P_avg = mean(v_cmd² + ω_cmd²)\n'
                    'Shaded regions indicate external-force intervals.',
                    fontsize=8, transform=ax_metrics.transAxes)
    fig.suptitle('Trajectory tracking results', fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    if args.save:
        fig.savefig(os.path.expanduser(args.save), dpi=150)
        print(f'Figure saved to {args.save}')
    if not args.no_show:
        fit_plot_window(fig)
        plt.show()
    plt.close(fig)


if __name__ == '__main__':
    main()
