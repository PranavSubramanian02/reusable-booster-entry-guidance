import json
from pathlib import Path
import pandas as pd

OUT_DIR = Path("outputs")
FIG_DIR = OUT_DIR / "figures"


def test_required_outputs_exist():
    for fname in [
        "nominal_plant.csv",
        "nominal_guidance.csv",
        "monte_carlo_120.csv",
        "convergence_check.csv",
        "rk4_openloop_convergence.csv",
        "audit_summary.json",
    ]:
        assert (OUT_DIR / fname).exists(), f"Missing output {fname}"

    expected_figs = [
        "fig01_nominal_telemetry.png",
        "fig02_guidance_mode_vs_time.png",
        "fig03_control_response_and_rates.png",
        "fig04_predicted_errors_vs_time.png",
        "fig05_control_authority.png",
        "fig06_saturation_history.png",
        "fig07_pred_handoff_downrange_vs_cycle.png",
        "fig08_pred_handoff_crossrange_vs_cycle.png",
        "fig09_pred_handoff_velocity.png",
        "fig10_pred_peak_q.png",
        "fig11_pred_peak_load_factor.png",
        "fig12_predictor_iterations.png",
        "fig13_truth_vs_nav_position.png",
        "fig14_truth_vs_nav_velocity.png",
        "fig15_position_estimation_errors.png",
        "fig16_velocity_and_param_estimation_errors.png",
        "fig17_timestamps_and_latency.png",
        "fig18a_mc_handoff_and_constraints.png",
        "fig18b_mc_modes_and_robustness.png",
        "fig19_rk4_convergence.png",
    ]
    for fig in expected_figs:
        p = FIG_DIR / fig
        assert p.exists() and p.stat().st_size > 10_000, f"Missing or empty figure {fig}"


def test_nominal_constraints_and_latency():
    g = pd.read_csv(OUT_DIR / "nominal_guidance.csv")
    p = pd.read_csv(OUT_DIR / "nominal_plant.csv")
    lat = g["t_exec_s"] - g["t_meas_s"]
    assert (lat.iloc[1:] - 0.20).abs().max() < 1e-6
    assert p["q_pa"].max() <= 65_000.0
    assert p["spec_force_mps2"].max() <= 5.5 * 9.80665
    assert p["mass_kg"].min() >= 24_500.0
    assert abs(p["z_m"].iloc[-1] - 3000.0) < 1e-6


def test_monte_carlo_audit_contracts():
    mc = pd.read_csv(OUT_DIR / "monte_carlo_120.csv")
    assert len(mc) == 120
    assert mc["seed"].nunique() == 120
    assert mc["cmd_viol"].sum() == 0
    assert mc["rate_viol"].sum() == 0
    assert mc["prop_viol"].sum() == 0
    assert mc["q_viol"].sum() == 0
    assert mc["g_viol"].sum() == 0
    assert mc["valid_mode_before_handoff"].sum() == 120

    summary = json.loads((OUT_DIR / "audit_summary.json").read_text())
    assert summary["mc"]["infeasible_on_fails"] == summary["mc"]["fails_total"]
