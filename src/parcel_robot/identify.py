"""Fit motor dynamics parameters from measured or demo step-response data."""
import numpy as np
from scipy.optimize import least_squares
from .dynamics import simulate_motor, parameter_summary


def identify_motor(dataframe):
    required = {"time_s", "input_v", "speed_rad_s"}
    missing = required - set(dataframe.columns)
    if missing:
        raise ValueError(f"Missing columns: {sorted(missing)}")
    t = dataframe.time_s.to_numpy(float)
    u = dataframe.input_v.to_numpy(float)
    y = dataframe.speed_rad_s.to_numpy(float)
    if len(t) < 10 or np.any(np.diff(t) <= 0):
        raise ValueError("Need at least 10 samples with increasing timestamps")

    # Velocity-only data identify ratios K/J, b/J and Tc/J, not the
    # absolute torque/inertia scale separately. Fit those observable ratios.
    def residual(logp):
        accel_gain, viscous_ratio, coulomb_ratio = np.exp(logp)
        pred = simulate_motor(t, u, 1.0, accel_gain, viscous_ratio, coulomb_ratio)
        return pred - y

    initial = np.log([2.5, 3.5, 0.12])
    fit = least_squares(residual, initial, max_nfev=500)
    ratios = np.exp(fit.x)
    pred = simulate_motor(t, u, 1.0, *ratios)
    rmse = float(np.sqrt(np.mean((pred - y) ** 2)))
    accel_gain, viscous_ratio, coulomb_ratio = map(float, ratios)
    summary = {
        "input_acceleration_gain_per_v": accel_gain,
        "viscous_friction_ratio_per_s": viscous_ratio,
        "coulomb_friction_ratio_rad_s2": coulomb_ratio,
        "time_constant_s": 1.0 / viscous_ratio,
        "steady_state_gain_rad_s_per_v": accel_gain / viscous_ratio,
        "identifiability_note": "Velocity-only data identify K/J, b/J and Tc/J; absolute inertia and torque constants require an independent calibration."
    }
    return ratios, pred, rmse, summary
