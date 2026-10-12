"""Tracking performance metrics (same definitions as in Rehman et al., 2025, Table 1)."""

import math


def compute_metrics(t, ex, ey, v_cmd, w_cmd, t_start: float = 0.0) -> dict:
    """Metrics over samples with t >= t_start.

    IAE_x/y : integral of |e_x|, |e_y|          ISE_x/y : integral of e_x^2, e_y^2
    RMSE    : root mean square position error   max_error : max position error
    P_avg   : average control effort, mean(v^2 + w^2)
    """
    idx = [k for k, tk in enumerate(t) if tk >= t_start]
    if len(idx) < 2:
        raise ValueError('not enough samples to compute metrics')
    iae_x = iae_y = ise_x = ise_y = 0.0
    for a, b in zip(idx[:-1], idx[1:]):
        dt = t[b] - t[a]
        iae_x += abs(ex[a]) * dt
        iae_y += abs(ey[a]) * dt
        ise_x += ex[a] ** 2 * dt
        ise_y += ey[a] ** 2 * dt
    ep = [math.hypot(ex[k], ey[k]) for k in idx]
    return {
        'IAE_x': iae_x,
        'IAE_y': iae_y,
        'ISE_x': ise_x,
        'ISE_y': ise_y,
        'RMSE': math.sqrt(sum(e * e for e in ep) / len(ep)),
        'max_error': max(ep),
        'P_avg': sum(v_cmd[k] ** 2 + w_cmd[k] ** 2 for k in idx) / len(idx),
    }


def format_metrics(metrics: dict) -> str:
    return '  '.join(f'{k}={v:.4f}' for k, v in metrics.items())
