"""Step-response based system identification (first/second order fits)."""
from __future__ import annotations

import numpy as np


def step_response_metrics(time, response, settle_band=0.02):
    """(final_value, rise_time_10_90, settling_time, overshoot_pct)."""
    time = np.asarray(time, dtype=float)
    y = np.asarray(response, dtype=float)
    final = float(np.mean(y[-max(1, len(y) // 10):]))
    lo, hi = 0.1 * final, 0.9 * final
    try:
        t_lo = float(time[np.searchsorted(y, lo)])
        t_hi = float(time[np.searchsorted(y, hi)])
        rise = t_hi - t_lo
    except IndexError:
        rise = float("nan")
    outside = np.abs(y - final) > settle_band * abs(final)
    settling = float(time[outside][-1] + (time[1] - time[0])) \
        if outside.any() else 0.0
    # overshoot baseline is the last sample, not the averaged final value,
    # so a monotonic (first-order) response reports exactly zero overshoot
    overshoot = float(max(0.0, (y.max() - y[-1]) / abs(y[-1])) * 100.0)
    return final, rise, settling, overshoot


def fit_first_order(time, response, u_final):
    """Fit y = K u (1 - exp(-t/tau)); returns (K, tau).

    Uses the 63.2% crossing as the initial tau, then refines with a
    log-domain least squares on ln(1 - y/K).
    """
    time = np.asarray(time, dtype=float)
    y = np.asarray(response, dtype=float)
    K = float(y[-1] / u_final)
    target = 0.632 * y[-1]
    idx = int(np.searchsorted(y, target))
    tau0 = float(time[min(idx, len(time) - 1)])
    mask = (y < 0.98 * y[-1]) & (time > 1e-12)
    if mask.sum() > 2:
        z = np.log(np.clip(1.0 - y[mask] / y[-1], 1e-12, None))
        slope, intercept = np.polyfit(time[mask], z, 1)
        tau = -1.0 / slope if slope < -1e-9 else tau0
    else:
        tau = tau0
    return K, float(tau)


def fit_second_order(time, response, u_final):
    """Approximate (zeta, omega_n) from overshoot and peak time."""
    time = np.asarray(time, dtype=float)
    y = np.asarray(response, dtype=float)
    final = float(y[-1])
    peak = float(y.max())
    overshoot = (peak - final) / abs(final)
    if overshoot <= 1e-6:
        # overdamped: fall back to the first-order estimate
        K, tau = fit_first_order(time, response, u_final)
        return 1.0, 1.0 / max(tau, 1e-9)
    zeta = float(np.sqrt(np.log(overshoot ** 2) ** 2
                         / (np.pi ** 2 + np.log(overshoot ** 2) ** 2)))
    t_peak = float(time[int(np.argmax(y))])
    omega_n = np.pi / (t_peak * np.sqrt(max(1.0 - zeta ** 2, 1e-9)))
    return zeta, float(omega_n)


def simulate_first_order(K, tau, u_final, time):
    """Analytic first-order step response."""
    time = np.asarray(time, dtype=float)
    return K * u_final * (1.0 - np.exp(-time / max(tau, 1e-12)))
