"""Simple DC motor velocity model with viscous and Coulomb friction."""
from __future__ import annotations
import numpy as np


def simulate_motor(time_s, input_v, inertia, motor_constant, viscous_friction,
                   coulomb_friction, initial_speed=0.0):
    """Integrate J*w_dot = K*u - b*w - Tc*sign(w) using forward Euler."""
    t = np.asarray(time_s, dtype=float)
    u = np.asarray(input_v, dtype=float)
    if t.ndim != 1 or len(t) != len(u) or len(t) < 2:
        raise ValueError("time_s and input_v must be equal-length 1-D arrays")
    if np.any(np.diff(t) <= 0):
        raise ValueError("time_s must be strictly increasing")
    if inertia <= 0:
        raise ValueError("inertia must be positive")
    w = np.zeros_like(t)
    w[0] = initial_speed
    for i, dt in enumerate(np.diff(t)):
        friction = viscous_friction * w[i] + coulomb_friction * np.sign(w[i])
        accel = (motor_constant * u[i] - friction) / inertia
        w[i + 1] = w[i] + dt * accel
    return w


def parameter_summary(params):
    J, K, b, tc = map(float, params)
    return {"inertia_kg_m2": J, "motor_constant_nm_per_v": K,
            "viscous_friction_nms": b, "coulomb_friction_nm": tc,
            "time_constant_s": J / b, "steady_state_gain_rad_s_per_v": K / b}
