"""PID velocity tracking simulation with anti-windup and actuator saturation."""
import numpy as np


def run_pid(time_s, reference_rad_s, params, kp=0.9, ki=1.8, kd=0.015,
            voltage_limit=6.0):
    t = np.asarray(time_s, float)
    ref = np.asarray(reference_rad_s, float)
    J, K, b, tc = 1.0, *map(float, params)
    speed = np.zeros_like(t)
    voltage = np.zeros_like(t)
    integral = 0.0
    previous_error = 0.0
    for i in range(len(t) - 1):
        dt = t[i + 1] - t[i]
        error = ref[i] - speed[i]
        derivative = (error - previous_error) / dt if i else 0.0
        raw = kp * error + ki * integral + kd * derivative
        voltage[i] = np.clip(raw, -voltage_limit, voltage_limit)
        # Conditional integration avoids winding up against the voltage limit.
        if abs(raw) < voltage_limit or np.sign(error) != np.sign(raw):
            integral += error * dt
        friction = b * speed[i] + tc * np.sign(speed[i])
        speed[i + 1] = speed[i] + dt * (K * voltage[i] - friction) / J
        previous_error = error
    voltage[-1] = voltage[-2]
    return speed, voltage
