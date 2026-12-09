from pathlib import Path
import numpy as np
import pandas as pd
from parcel_robot.dynamics import simulate_motor
from parcel_robot.identify import identify_motor
from parcel_robot.pipeline import run_pipeline


def test_motor_model_has_expected_shape_and_finite_values():
    t = np.linspace(0, 1, 201)
    u = np.ones_like(t) * 2
    y = simulate_motor(t, u, .01, .04, .05, .001)
    assert y.shape == t.shape
    assert np.isfinite(y).all()
    assert y[-1] > y[0]


def test_identification_recovers_reasonable_positive_parameters(tmp_path):
    from parcel_robot.pipeline import generate_demo_data
    df, _ = generate_demo_data(tmp_path / "demo.csv")
    params, pred, rmse, summary = identify_motor(df)
    assert np.all(params > 0)
    assert len(pred) == len(df)
    assert rmse < 0.5
    assert summary["time_constant_s"] > 0


def test_pipeline_writes_results(tmp_path):
    summary = run_pipeline(tmp_path)
    assert summary["sample_count"] > 100
    assert (tmp_path / "results/identification_metrics.json").exists()
    assert (tmp_path / "results/figures/motor_identification.png").exists()
    assert (tmp_path / "results/figures/simulation_comparison.png").exists()
    assert (tmp_path / "results/figures/pid_tracking.png").exists()
