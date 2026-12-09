"""End-to-end reproducible demonstration pipeline."""
from pathlib import Path
import json
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from .dynamics import simulate_motor
from .identify import identify_motor
from .control import run_pid


def generate_demo_data(out_path, seed=23):
    rng = np.random.default_rng(seed)
    dt = 0.005
    t = np.arange(0, 4.0 + dt, dt)
    u = np.where(t < 0.15, 0.0, 3.0)
    u = np.where(t >= 2.1, -2.0, u)
    true = (0.014, 0.041, 0.052, 0.0018)
    speed = simulate_motor(t, u, *true)
    measured = speed + rng.normal(0, 0.025, len(t))
    df = pd.DataFrame({"time_s": t, "input_v": u, "speed_rad_s": measured,
                       "signal_source": "synthetic_demo"})
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    df.to_csv(out_path, index=False)
    return df, true


def run_pipeline(root, data_path=None):
    root = Path(root)
    results = root / "results"
    figures = results / "figures"
    figures.mkdir(parents=True, exist_ok=True)
    if data_path is None:
        data, true_params = generate_demo_data(root / "data/demo/motor_step_response.csv")
    else:
        data = pd.read_csv(data_path)
        true_params = None
    params, fitted, fit_rmse, summary = identify_motor(data)
    data_out = data.copy()
    data_out["identified_model_speed_rad_s"] = fitted
    data_out.to_csv(results / "identified_step_response.csv", index=False)

    # Compare a second deterministic reference trace with the identified twin.
    t = data.time_s.to_numpy(float)
    u = data.input_v.to_numpy(float)
    sim = simulate_motor(t, u, 1.0, *params)
    comparison_rmse = float(np.sqrt(np.mean((data.speed_rad_s.to_numpy() - sim) ** 2)))

    # PID test: command a forward/reverse speed profile using the identified model.
    ref = np.where(t < 1.6, 1.8, np.where(t < 2.6, 0.0, -1.2))
    tracked, voltage = run_pid(t, ref, params, kp=2.0, ki=8.0, kd=0.01)
    pid_rmse = float(np.sqrt(np.mean((ref - tracked) ** 2)))
    summary.update({"fit_rmse_rad_s": fit_rmse,
                    "reference_comparison_rmse_rad_s": comparison_rmse,
                    "pid_tracking_rmse_rad_s": pid_rmse,
                    "sample_count": int(len(data)),
                    "sample_period_s": float(np.median(np.diff(t))),
                    "input_data_source": str(data.signal_source.iloc[0]) if "signal_source" in data else "user_supplied"})
    pd.DataFrame({"time_s": t, "reference_rad_s": ref,
                  "simulated_speed_rad_s": tracked, "motor_voltage_v": voltage}).to_csv(results / "pid_tracking.csv", index=False)
    (results / "identification_metrics.json").write_text(json.dumps(summary, indent=2))

    fig, ax = plt.subplots(figsize=(9, 4.8))
    ax.plot(t, data.speed_rad_s, label="Input response data", linewidth=1)
    ax.plot(t, fitted, label="Identified motor model", linewidth=2)
    ax.set(xlabel="Time (s)", ylabel="Angular speed (rad/s)", title="Motor step-response identification")
    ax.grid(True, alpha=.3); ax.legend(); fig.tight_layout()
    fig.savefig(figures / "motor_identification.png", dpi=160); plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4.8))
    ax.plot(t, data.speed_rad_s, label="Reference response", linewidth=1)
    ax.plot(t, sim, label="Simulation twin", linewidth=2)
    ax.set(xlabel="Time (s)", ylabel="Angular speed (rad/s)", title=f"Simulation-to-reference comparison (RMSE={comparison_rmse:.3f} rad/s)")
    ax.grid(True, alpha=.3); ax.legend(); fig.tight_layout()
    fig.savefig(figures / "simulation_comparison.png", dpi=160); plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4.8))
    ax.plot(t, ref, "--", label="Target speed")
    ax.plot(t, tracked, label="PID response")
    ax.set(xlabel="Time (s)", ylabel="Angular speed (rad/s)", title=f"PID velocity tracking (RMSE={pid_rmse:.3f} rad/s)")
    ax.grid(True, alpha=.3); ax.legend(); fig.tight_layout()
    fig.savefig(figures / "pid_tracking.png", dpi=160); plt.close(fig)
    return summary
