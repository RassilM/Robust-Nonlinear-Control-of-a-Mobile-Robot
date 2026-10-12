"""Validate recorded data and results, including noise and repeated force windows."""

import csv
import math
import os

import pytest

from tb3_robust_control.plot_results import force_windows, latest_run, load_run, main, run_metrics


def write_run(path):
    fields = ['t', 'x_ref', 'y_ref', 'theta_ref', 'v_ref', 'w_ref', 'x_meas', 'y_meas',
              'x_true', 'y_true', 'theta_true', 'v_cmd', 'w_cmd', 'v_applied', 'w_applied',
              'wind_fx', 'wind_fy']
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for t in (0.0, 1.0, 2.0):
            row = dict.fromkeys(fields, 0.0)
            row.update(t=t, x_true=0.1, y_true=0.2, x_meas=10.0, y_meas=-10.0,
                       v_cmd=0.1, w_cmd=0.2, wind_fy=3.0 if t == 1.0 else 0.0)
            writer.writerow(row)


def test_metrics_use_true_pose_even_with_large_sensor_errors(tmp_path):
    path = tmp_path / 'run.csv'
    write_run(path)
    metrics, ex, ey = run_metrics(load_run(path))
    assert metrics['RMSE'] == pytest.approx(math.hypot(0.1, 0.2))
    assert metrics['IAE_x'] == pytest.approx(0.2)
    assert metrics['ISE_y'] == pytest.approx(0.08)
    assert ex == [0.1] * 3
    assert ey == [0.2] * 3


def test_latest_ignores_summary_and_finds_nested_run(tmp_path):
    first = tmp_path / 'first.csv'
    nested = tmp_path / 'batch'
    nested.mkdir()
    last = nested / 'last.csv'
    summary = nested / 'summary.csv'
    write_run(first)
    write_run(last)
    summary.write_text('controller,scenario,RMSE\ninh_smc,nominal,0.001\n')
    os.utime(first, (1, 1))
    os.utime(last, (2, 2))
    os.utime(summary, (3, 3))
    assert latest_run(tmp_path) == last


def test_force_windows_preserve_inactive_gaps_and_include_final_force():
    run = {'t': [0, 1, 2, 3, 4, 5, 6], 'wind_fx': [0, 3, 0, 0, 0, 0, 0],
           'wind_fy': [0, 0, 0, 2, 0, 4, 4]}
    assert force_windows(run) == [(1, 2), (3, 4), (5, 6)]


@pytest.mark.parametrize('problem', ['summary', 'empty', 'clock', 'nan'])
def test_invalid_logs_produce_clear_errors(tmp_path, problem):
    path = tmp_path / 'run.csv'
    write_run(path)
    if problem == 'summary':
        path.write_text('controller,RMSE\ninh_smc,0.1\n')
    elif problem == 'empty':
        path.write_text(path.read_text().splitlines()[0] + '\n')
    else:
        text = path.read_text()
        text = text.replace('\n2.0,', '\n0.0,') if problem == 'clock' else text.replace('0.1', 'nan')
        path.write_text(text)
    with pytest.raises(ValueError):
        load_run(path)


def test_report_can_be_exported_from_latest_without_a_display(tmp_path):
    pytest.importorskip('matplotlib')
    write_run(tmp_path / 'run.csv')
    output = tmp_path / 'results.svg'
    main(['--latest', '--log-dir', str(tmp_path), '--save', str(output), '--no-show'])
    report = output.read_text()
    for label in ('Trajectory', 'Position error', 'Heading error', 'Commanded external forces',
                  'Linear velocity', 'Angular velocity', 'RMSE', 'P_avg'):
        assert label in report
