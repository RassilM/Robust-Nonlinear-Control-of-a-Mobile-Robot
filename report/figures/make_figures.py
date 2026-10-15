"""Generate the data figures of report.tex from the validation runs.

Usage:
    python3 report/figures/make_figures.py [RUN_DIR]

RUN_DIR defaults to ~/rnc_results/wind_validation_20261012 (subfolders mu1/ and mu03/).
"""

import csv
import math
import os
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

plt.rcParams.update({
    'font.family': 'serif', 'font.size': 9, 'axes.grid': True, 'grid.alpha': 0.3,
    'legend.fontsize': 8, 'figure.dpi': 150,
})
OUT = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else
                          '~/rnc_results/wind_validation_20261012')


def load(sub, scenario):
    path = os.path.join(RUNS, sub, f'inh_smc_figure8_{scenario}.csv')
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def position_error(run):
    return [math.hypot(xt - xr, yt - yr) for xt, xr, yt, yr in
            zip(run['x_true'], run['x_ref'], run['y_true'], run['y_ref'])]


def force_windows(run):
    windows, start = [], None
    for t, fx, fy in zip(run['t'], run['wind_fx'], run['wind_fy']):
        on = math.hypot(fx, fy) > 0.0
        if on and start is None:
            start = t
        elif not on and start is not None:
            windows.append((start, t))
            start = None
    if start is not None:
        windows.append((start, run['t'][-1]))
    return windows


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, name))
    plt.close(fig)
    print('wrote', name)


def fig_nominal():
    run = load('mu1', 'nominal')
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.0, 2.9),
                                   gridspec_kw={'width_ratios': [1, 1.35]})
    ax1.plot([-1, 1, 1, -1, -1], [-1, -1, 1, 1, -1], color='#e0a800', lw=2, label='robot area')
    ax1.plot(run['x_ref'], run['y_ref'], 'k--', lw=1.2, label='reference')
    ax1.plot(run['x_true'], run['y_true'], color='tab:blue', lw=1.0, label='true path')
    ax1.plot(run['x_ref'][0], run['y_ref'][0], 'ko', ms=3)
    ax1.set(xlabel='$x$ [m]', ylabel='$y$ [m]', aspect='equal', xlim=(-1.15, 1.15), ylim=(-1.15, 1.15))
    ax1.legend(loc='lower left', fontsize=7)
    ax2.plot(run['t'], [1000 * e for e in position_error(run)], color='tab:blue', lw=0.9)
    ax2.set(xlabel='$t$ [s]', ylabel=r'$\|e_p\|$ [mm]')
    save(fig, 'tracking_nominal.pdf')


def fig_push():
    nominal, push = load('mu1', 'nominal'), load('mu1', 'push_lateral')
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7.0, 3.6), sharex=True,
                                   gridspec_kw={'height_ratios': [1, 2]})
    ax1.plot(push['t'], [math.hypot(fx, fy) for fx, fy in zip(push['wind_fx'], push['wind_fy'])],
             color='tab:red', lw=1.0)
    ax1.set(ylabel=r'$\|F\|$ [N]')
    ax2.plot(nominal['t'], [1000 * e for e in position_error(nominal)], color='gray', lw=0.9,
             label='nominal')
    ax2.plot(push['t'], [1000 * e for e in position_error(push)], color='tab:red', lw=1.0,
             label='push_lateral (15 N, 1 s, every 20 s)')
    for a, b in force_windows(push):
        for ax in (ax1, ax2):
            ax.axvspan(a, b, color='tab:red', alpha=0.12)
    ax2.set(xlabel='$t$ [s]', ylabel=r'$\|e_p\|$ [mm]')
    ax2.legend(loc='upper right')
    save(fig, 'push_lateral.pdf')


def fig_wind():
    nominal, constant, turbulent = (load('mu03', s) for s in
                                    ('nominal', 'wind_constant', 'wind_turbulent'))
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(7.0, 4.0), sharex=True,
                                   gridspec_kw={'height_ratios': [1, 1.6]})
    ax1.plot(turbulent['t'], turbulent['wind_fx'], color='tab:purple', lw=0.9, label='$F_x$ (turbulent)')
    ax1.plot(turbulent['t'], turbulent['wind_fy'], color='tab:green', lw=0.9, label='$F_y$ (turbulent)')
    ax1.plot(constant['t'], constant['wind_fy'], color='k', ls='--', lw=0.9, label='$F_y$ (constant)')
    ax1.set(ylabel='force [N]')
    ax1.legend(loc='upper left', ncol=3, fontsize=7)
    for run, color, label in ((nominal, 'gray', 'nominal'), (constant, 'k', 'wind_constant (3 N)'),
                              (turbulent, 'tab:green', 'wind_turbulent (2 N mean, 1.5 N std)')):
        ax2.plot(run['t'], [1000 * e for e in position_error(run)], color=color, lw=0.9, label=label)
    ax2.set(xlabel='$t$ [s]', ylabel=r'$\|e_p\|$ [mm]')
    ax2.legend(loc='upper left', fontsize=7)
    save(fig, 'wind_slippery.pdf')


def fig_diamond():
    v_bar, half_track = 0.2108, 0.08
    w_bar = v_bar / half_track
    fig, ax = plt.subplots(figsize=(3.4, 3.4))
    ax.fill([v_bar, 0, -v_bar, 0], [0, w_bar, 0, -w_bar], color='tab:blue', alpha=0.15)
    ax.plot([v_bar, 0, -v_bar, 0, v_bar], [0, w_bar, 0, -w_bar, 0], color='tab:blue', lw=1.4,
            label=r'wheel limits $|v| + \frac{L}{2}|\omega| \leq \bar v$')
    ax.plot([0.22, 0.22, -0.22, -0.22, 0.22], [2.84, -2.84, -2.84, 2.84, 2.84], color='tab:orange',
            ls='--', lw=1.2, label='box limits of the paper')
    v, w = 0.18, 1.6                 # infeasible command
    k = v_bar / (abs(v) + half_track * abs(w))
    ax.annotate('', xy=(v * k, w * k), xytext=(v, w),
                arrowprops={'arrowstyle': '->', 'color': 'k', 'lw': 1.0})
    ax.plot([v], [w], 'kx', ms=5)
    ax.plot([v * k], [w * k], 'ko', ms=3)
    ax.plot([0, v], [0, w], color='k', lw=0.5, ls=':')
    ax.set(xlabel='$v$ [m/s]', ylabel=r'$\omega$ [rad/s]', xlim=(-0.3, 0.3), ylim=(-3.2, 3.2))
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.22), fontsize=7, ncol=1, frameon=False)
    save(fig, 'diamond.pdf')


if __name__ == '__main__':
    fig_nominal()
    fig_push()
    fig_wind()
    fig_diamond()
