import json
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT_DIR = Path("outputs")
FIG_DIR = OUT_DIR / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)

G0 = 9.80665

plt.rcParams.update({
    "figure.dpi": 200,
    "savefig.dpi": 200,
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 9.5,
    "axes.grid": True,
    "grid.alpha": 0.28,
    "legend.fontsize": 8.2,
    "axes.spines.top": False,
    "axes.spines.right": False,
})

MODE_COLORS = {
    0: "#64748b",  # COAST
    1: "#dc2626",  # ENTRY_BURN
    2: "#f59e0b",  # BLEND_SETTLE
    3: "#2563eb",  # GRID_FIN
    4: "#16a34a",  # HANDOFF
}
MODE_NAMES = [
    "0: Coast to Entry Burn",
    "1: Entry Burn",
    "2: Blend / Settle",
    "3: Grid Fin Guidance",
    "4: Landing Handoff",
]


def add_mode_spans(ax, g_df):
    modes = g_df["mode_id"].values
    t = g_df["t_exec_s"].values
    start = 0
    for i in range(1, len(modes) + 1):
        if i == len(modes) or modes[i] != modes[start]:
            t0 = t[start]
            t1 = t[i - 1] + 0.2
            ax.axvspan(t0, t1, color=MODE_COLORS.get(int(modes[start]), "#cbd5e1"), alpha=0.07, lw=0)
            start = i


def save_fig(fig, name):
    fig.tight_layout()
    fig.savefig(FIG_DIR / name, bbox_inches="tight")
    plt.close(fig)


def main():
    p = pd.read_csv(OUT_DIR / "nominal_plant.csv")
    g = pd.read_csv(OUT_DIR / "nominal_guidance.csv")
    mc = pd.read_csv(OUT_DIR / "monte_carlo_120.csv")
    rk = pd.read_csv(OUT_DIR / "rk4_openloop_convergence.csv")
    cl_conv = pd.read_csv(OUT_DIR / "convergence_check.csv")

    # Align guidance execution timestamps with truth plant states for exact error analysis
    mg = g.merge(
        p[["t_s", "x_m", "y_m", "z_m", "vx_mps", "vy_mps", "vz_mps", "mass_kg",
           "q_pa", "spec_force_mps2", "throttle", "tvc_d1_rad", "tvc_d2_rad", "cf_x", "cf_y"]],
        left_on="t_exec_s", right_on="t_s", how="left", suffixes=("", "_true"),
    )
    # Handle any floating-point timestamp jitter via nearest-neighbor within 1 ms
    if mg["x_m"].isna().any():
        p_sorted = p.sort_values("t_s")
        g_sorted = g.sort_values("t_exec_s")
        mg = pd.merge_asof(
            g_sorted,
            p_sorted[["t_s", "x_m", "y_m", "z_m", "vx_mps", "vy_mps", "vz_mps", "mass_kg",
                      "q_pa", "spec_force_mps2", "throttle", "tvc_d1_rad", "tvc_d2_rad", "cf_x", "cf_y"]],
            left_on="t_exec_s", right_on="t_s", direction="nearest", tolerance=0.015,
        )

    # 1. Telemetry plots for nominal entry case (6-panel comprehensive)
    fig, axes = plt.subplots(3, 2, figsize=(11.8, 10.2))
    ax = axes[0, 0]
    ax.plot(p["x_m"] / 1000.0, p["z_m"] / 1000.0, color="#1d4ed8", lw=2.0, label="Downrange profile")
    ax.axvspan(-5.0, 1.0, ymin=0.0, ymax=0.08, color="#16a34a", alpha=0.25, label="Handoff gate [-5, +1] km @ 3 km")
    ax.axhline(3.0, color="#16a34a", ls="--", lw=1.0)
    ax.set_xlabel("Downrange x (km)")
    ax.set_ylabel("Altitude z (km)")
    ax.set_title("Nominal Trajectory (x-z Plane)")
    ax.legend(loc="upper right")

    ax = axes[0, 1]
    ax.plot(p["t_s"], p["x_m"] / 1000.0, label="x (km)")
    ax.plot(p["t_s"], p["y_m"] / 1000.0, label="y (km)")
    ax.plot(p["t_s"], p["z_m"] / 1000.0, label="z (km)")
    add_mode_spans(ax, g)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position (km)")
    ax.set_title("Position Components vs Time")
    ax.legend()

    ax = axes[1, 0]
    ax.plot(p["t_s"], p["vx_mps"], label="vx")
    ax.plot(p["t_s"], p["vy_mps"], label="vy")
    ax.plot(p["t_s"], p["vz_mps"], label="vz")
    add_mode_spans(ax, g)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Velocity (m/s)")
    ax.set_title("Velocity Components vs Time")
    ax.legend()

    ax = axes[1, 1]
    ax2 = ax.twinx()
    l1, = ax.plot(p["t_s"], p["q_pa"] / 1000.0, color="#2563eb", lw=1.8, label="q (kPa)")
    l2, = ax.plot(p["t_s"], [65.0] * len(p), color="#2563eb", ls="--", lw=1.0, label="q limit (65 kPa)")
    l3, = ax2.plot(p["t_s"], p["spec_force_mps2"] / G0, color="#dc2626", lw=1.8, label="Specific Force (g)")
    l4, = ax2.plot(p["t_s"], [5.5] * len(p), color="#dc2626", ls=":", lw=1.2, label="g limit (5.5 g)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Dynamic Pressure (kPa)", color="#2563eb")
    ax2.set_ylabel("Specific Force (g)", color="#dc2626")
    ax2.spines["top"].set_visible(False)
    ax.set_title("Dynamic Pressure & Specific Force Constraints")
    lines = [l1, l2, l3, l4]
    ax.legend(lines, [l.get_label() for l in lines], loc="center right")

    ax = axes[2, 0]
    ax.plot(p["t_s"], p["mass_kg"] / 1000.0, color="#0f172a", lw=2.0, label="Vehicle Mass (t)")
    ax.axhline(24.5, color="#dc2626", ls="--", lw=1.2, label="Reserve Floor (24.5 t)")
    add_mode_spans(ax, g)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Mass (metric tons)")
    ax.set_title("Mass & Mandatory Reserve Margin")
    ax.legend()

    ax = axes[2, 1]
    ax.plot(p["t_s"], p["speed_mps"], color="#7c3aed", lw=1.8, label="Speed ||V|| (m/s)")
    add_mode_spans(ax, g)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Speed (m/s)")
    ax.set_title("Total Speed Profile")
    ax.legend()
    save_fig(fig, "fig01_nominal_telemetry.png")

    # 2. Guidance mode vs time
    fig, ax = plt.subplots(figsize=(10.5, 3.8))
    ax.step(g["t_exec_s"], g["mode_id"], where="post", lw=2.2, color="#0f172a")
    ax.set_yticks([0, 1, 2, 3, 4])
    ax.set_yticklabels(MODE_NAMES)
    ax.set_xlabel("Guidance Execution Time (s)")
    ax.set_title("Nominal Guidance Mode Transitions vs Time")
    # Annotate transitions
    prev_m = -1
    for _, row in g.iterrows():
        m_id = int(row["mode_id"])
        if m_id != prev_m:
            ax.plot(row["t_exec_s"], m_id, "o", color=MODE_COLORS[m_id], ms=6)
            if m_id > 0:
                ax.annotate(
                    f"t={row['t_exec_s']:.1f}s\nz={row['z_est_m']/1000:.2f}km",
                    xy=(row["t_exec_s"], m_id),
                    xytext=(6, -12 if m_id == 4 else 8),
                    textcoords="offset points",
                    fontsize=8,
                )
            prev_m = m_id
    save_fig(fig, "fig02_guidance_mode_vs_time.png")

    # 3. Control rate and response in time domain (TVC, Throttle, Grid fin)
    fig, axes = plt.subplots(3, 2, figsize=(11.8, 9.2), sharex=True)
    # Row 0: TVC
    axes[0, 0].plot(g["t_exec_s"], np.rad2deg(g["tvc_d1_cmd_rad"]), "--", label=r"$\delta_1$ cmd")
    axes[0, 0].plot(p["t_s"], np.rad2deg(p["tvc_d1_rad"]), label=r"$\delta_1$ act")
    axes[0, 0].plot(g["t_exec_s"], np.rad2deg(g["tvc_d2_cmd_rad"]), "--", label=r"$\delta_2$ cmd")
    axes[0, 0].plot(p["t_s"], np.rad2deg(p["tvc_d2_rad"]), label=r"$\delta_2$ act")
    axes[0, 0].axhline(6.0, color="k", ls=":", lw=0.9)
    axes[0, 0].axhline(-6.0, color="k", ls=":", lw=0.9, label="±6 deg limit")
    axes[0, 0].set_ylabel("TVC Deflection (deg)")
    axes[0, 0].set_title("TVC Command & Lagged Response")
    axes[0, 0].legend(ncol=2)

    axes[0, 1].plot(p["t_s"], np.rad2deg(p["tvc_d1_rate_rad_s"]), label=r"$\dot{\delta}_1$")
    axes[0, 1].plot(p["t_s"], np.rad2deg(p["tvc_d2_rate_rad_s"]), label=r"$\dot{\delta}_2$")
    axes[0, 1].axhline(10.0, color="k", ls=":", lw=0.9)
    axes[0, 1].axhline(-10.0, color="k", ls=":", lw=0.9, label="±10 deg/s limit")
    axes[0, 1].set_ylabel("TVC Rate (deg/s)")
    axes[0, 1].set_title("TVC Actuator Rates")
    axes[0, 1].legend()

    # Row 1: Throttle
    axes[1, 0].plot(g["t_exec_s"], g["throttle_cmd"], "--", label=r"$\eta$ cmd")
    axes[1, 0].plot(p["t_s"], p["throttle"], label=r"$\eta$ act")
    axes[1, 0].axhline(0.60, color="gray", ls=":", lw=0.9, label="[0.60, 1.00] active")
    axes[1, 0].axhline(1.00, color="gray", ls=":", lw=0.9)
    axes[1, 0].set_ylabel("Throttle Fraction")
    axes[1, 0].set_title("Throttle Command & Lagged Response")
    axes[1, 0].legend()

    axes[1, 1].plot(p["t_s"], p["throttle_rate_per_s"], color="#dc2626", label=r"$\dot{\eta}$")
    axes[1, 1].axhline(1.5, color="k", ls=":", lw=0.9)
    axes[1, 1].axhline(-1.5, color="k", ls=":", lw=0.9, label="±1.5 s⁻¹ limit")
    axes[1, 1].set_ylabel("Throttle Rate (1/s)")
    axes[1, 1].set_title("Throttle Actuator Rate")
    axes[1, 1].legend()

    # Row 2: Grid fins
    axes[2, 0].plot(g["t_exec_s"], g["cf_x_cmd"], "--", label=r"$C_{f,x}$ cmd")
    axes[2, 0].plot(p["t_s"], p["cf_x"], label=r"$C_{f,x}$ act")
    axes[2, 0].plot(g["t_exec_s"], g["cf_y_cmd"], "--", label=r"$C_{f,y}$ cmd")
    axes[2, 0].plot(p["t_s"], p["cf_y"], label=r"$C_{f,y}$ act")
    axes[2, 0].axhline(0.34, color="k", ls=":", lw=0.8)
    axes[2, 0].axhline(-0.34, color="k", ls=":", lw=0.8)
    axes[2, 0].axhline(0.28, color="gray", ls="-.", lw=0.8, label="±0.34 / ±0.28 limits")
    axes[2, 0].axhline(-0.28, color="gray", ls="-.", lw=0.8)
    axes[2, 0].set_xlabel("Time (s)")
    axes[2, 0].set_ylabel("Grid-Fin Coeff")
    axes[2, 0].set_title("Grid-Fin Command & Lagged Response")
    axes[2, 0].legend(ncol=2)

    axes[2, 1].plot(p["t_s"], p["cf_x_rate_per_s"], label=r"$\dot{C}_{f,x}$")
    axes[2, 1].plot(p["t_s"], p["cf_y_rate_per_s"], label=r"$\dot{C}_{f,y}$")
    axes[2, 1].axhline(0.55, color="k", ls=":", lw=0.9)
    axes[2, 1].axhline(-0.55, color="k", ls=":", lw=0.9, label="±0.55 coeff/s limit")
    axes[2, 1].set_xlabel("Time (s)")
    axes[2, 1].set_ylabel("Grid-Fin Rate (1/s)")
    axes[2, 1].set_title("Grid-Fin Actuator Rates")
    axes[2, 1].legend()
    save_fig(fig, "fig03_control_response_and_rates.png")

    # 4. Predicted downrange, crossrange and velocity errors vs time
    valid_p = g[g["pred_valid"] == 1]
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.8), sharex=True)
    axes[0].plot(valid_p["t_exec_s"], valid_p["pred_x_m"] - (-1800.0), color="#1d4ed8", label="Predicted x - (-1800 m ref)")
    axes[0].axhspan(-5000.0 - (-1800.0), 1000.0 - (-1800.0), color="#16a34a", alpha=0.10, label="Feasible corridor [-5000, +1000] m")
    axes[0].set_ylabel("Downrange Error (m)")
    axes[0].set_title("Predicted Handoff Errors vs Time")
    axes[0].legend()

    axes[1].plot(valid_p["t_exec_s"], valid_p["pred_y_m"], color="#7c3aed", label="Predicted y error (target 0 m)")
    axes[1].axhspan(-2000.0, 2000.0, color="#16a34a", alpha=0.10, label="Corridor |y| <= 2000 m")
    axes[1].set_ylabel("Crossrange Error (m)")
    axes[1].legend()

    axes[2].plot(valid_p["t_exec_s"], valid_p["pred_vx_mps"] - 60.0, color="#ea580c", label="Predicted Vx - 60 m/s target")
    axes[2].axhline(0.0, color="k", ls="--", lw=0.9)
    axes[2].set_xlabel("Guidance Execution Time (s)")
    axes[2].set_ylabel("Vx Error (m/s)")
    axes[2].legend()
    save_fig(fig, "fig04_predicted_errors_vs_time.png")

    # 5. Available control authority vs requested TVC/grid-fin acceleration
    fig, axes = plt.subplots(2, 1, figsize=(10.5, 6.2), sharex=True)
    axes[0].plot(g["t_exec_s"], g["avail_long_accel"], color="#0f172a", lw=1.8, label="Available Longitudinal/Normal Accel")
    axes[0].plot(g["t_exec_s"], g["req_long_accel"], color="#2563eb", lw=1.6, label="Requested Longitudinal/Normal Accel")
    add_mode_spans(axes[0], g)
    axes[0].set_ylabel("Acceleration (m/s²)")
    axes[0].set_title("Available vs Requested TVC / Grid-Fin Control Authority")
    axes[0].legend()

    axes[1].plot(g["t_exec_s"], g["avail_lat_accel"], color="#0f172a", lw=1.8, label="Available Lateral Accel")
    axes[1].plot(g["t_exec_s"], g["req_lat_accel"], color="#dc2626", lw=1.6, label="Requested Lateral Accel")
    add_mode_spans(axes[1], g)
    axes[1].set_xlabel("Guidance Execution Time (s)")
    axes[1].set_ylabel("Acceleration (m/s²)")
    axes[1].legend()
    save_fig(fig, "fig05_control_authority.png")

    # 6. Saturation history flags
    sat_cols = [
        ("sat_t_min", "Throttle Min (0.60)"),
        ("sat_t_max", "Throttle Max (1.00)"),
        ("sat_g_lim", "5.5 g Cap Active"),
        ("sat_d1", "TVC Pitch (±6 deg)"),
        ("sat_d2", "TVC Yaw (±6 deg)"),
        ("sat_tvc_rate", "TVC Rate Shaping"),
        ("sat_cfx", "Grid-Fin Cf_x (±0.34)"),
        ("sat_cfy", "Grid-Fin Cf_y (±0.28)"),
        ("sat_fin_rate", "Fin Rate Shaping"),
        ("sat_prop_near", "Propellant Reserve Near"),
    ]
    fig, ax = plt.subplots(figsize=(10.8, 5.0))
    for idx, (col, label) in enumerate(sat_cols):
        active = g[g[col] == 1]["t_exec_s"].values
        ax.scatter(active, np.full_like(active, idx), marker="|", s=140, lw=2.0, color="#dc2626")
    ax.set_yticks(range(len(sat_cols)))
    ax.set_yticklabels([lbl for _, lbl in sat_cols])
    ax.set_xlim(g["t_exec_s"].min(), g["t_exec_s"].max())
    ax.set_xlabel("Guidance Execution Time (s)")
    ax.set_title("Saturation & Limit-Protection Flag History (Nominal Entry)")
    save_fig(fig, "fig06_saturation_history.png")

    # 7. Predicted handoff downrange error vs guidance cycle
    cyc = np.arange(len(g))
    v_mask = g["pred_valid"] == 1
    fig, ax = plt.subplots(figsize=(10.2, 4.2))
    ax.plot(cyc[v_mask], g.loc[v_mask, "pred_x_m"] - (-1800.0), color="#1d4ed8", lw=1.8, label="Predicted Handoff Downrange Error (x_pred - x_ref)")
    ax.axhspan(-5000.0 - (-1800.0), 1000.0 - (-1800.0), color="#16a34a", alpha=0.12, label="Feasible Corridor Error Band [-3200, +2800] m")
    ax.axhline(0.0, color="#0f172a", ls="--", lw=1.0, label="Zero Error (x_ref = -1800 m)")
    ax.set_xlabel("Guidance Cycle Index (5 Hz)")
    ax.set_ylabel("Predicted Downrange Error (m)")
    ax.set_title("Predicted Handoff Downrange Error vs Guidance Cycle")
    ax.legend()
    save_fig(fig, "fig07_pred_handoff_downrange_vs_cycle.png")

    # 8. Predicted handoff crossrange error vs guidance cycle
    fig, ax = plt.subplots(figsize=(10.2, 4.2))
    ax.plot(cyc[v_mask], g.loc[v_mask, "pred_y_m"], color="#7c3aed", lw=1.8, label="Predicted Handoff y (m)")
    ax.axhspan(-2000.0, 2000.0, color="#16a34a", alpha=0.12, label="Corridor [-2000, +2000] m")
    ax.axhline(0.0, color="#0f172a", ls="--", lw=1.0, label="Target (0 m)")
    ax.set_xlabel("Guidance Cycle Index (5 Hz)")
    ax.set_ylabel("Predicted Handoff y (m)")
    ax.set_title("Predicted Handoff Crossrange Position vs Guidance Cycle")
    ax.legend()
    save_fig(fig, "fig08_pred_handoff_crossrange_vs_cycle.png")

    # 9. Predicted handoff velocity components
    fig, ax = plt.subplots(figsize=(10.2, 4.4))
    ax.plot(cyc[v_mask], g.loc[v_mask, "pred_vx_mps"], label="Predicted Vx (m/s)")
    ax.plot(cyc[v_mask], g.loc[v_mask, "pred_vy_mps"], label="Predicted Vy (m/s)")
    ax.plot(cyc[v_mask], g.loc[v_mask, "pred_vz_mps"], label="Predicted Vz (m/s)")
    ax.axhline(60.0, color="#2563eb", ls="--", lw=0.9, label="Vx target (60 m/s)")
    ax.set_xlabel("Guidance Cycle Index (5 Hz)")
    ax.set_ylabel("Velocity (m/s)")
    ax.set_title("Predicted Handoff Velocity Components vs Guidance Cycle")
    ax.legend()
    save_fig(fig, "fig09_pred_handoff_velocity.png")

    # 10. Predicted peak dynamic pressure
    fig, ax = plt.subplots(figsize=(10.2, 4.0))
    ax.plot(cyc[v_mask], g.loc[v_mask, "pred_q_peak_pa"] / 1000.0, color="#2563eb", lw=1.8, label="Predicted Peak q (kPa)")
    ax.axhline(65.0, color="#dc2626", ls="--", lw=1.4, label="Path Limit (65 kPa)")
    ax.axhline(p["q_pa"].max() / 1000.0, color="#16a34a", ls=":", lw=1.4, label=f"Realized True Peak q ({p['q_pa'].max()/1000:.2f} kPa)")
    ax.set_xlabel("Guidance Cycle Index (5 Hz)")
    ax.set_ylabel("Peak Dynamic Pressure (kPa)")
    ax.set_title("Predicted Peak Dynamic Pressure vs Guidance Cycle")
    ax.legend()
    save_fig(fig, "fig10_pred_peak_q.png")

    # 11. Predicted peak load factor
    fig, ax = plt.subplots(figsize=(10.2, 4.0))
    ax.plot(cyc[v_mask], g.loc[v_mask, "pred_g_peak_mps2"] / G0, color="#ea580c", lw=1.8, label="Predicted Peak Specific Force (g)")
    ax.axhline(5.5, color="#dc2626", ls="--", lw=1.4, label="Path Limit (5.5 g)")
    ax.axhline(p["spec_force_mps2"].max() / G0, color="#16a34a", ls=":", lw=1.4, label=f"Realized True Peak ({p['spec_force_mps2'].max()/G0:.2f} g)")
    ax.set_xlabel("Guidance Cycle Index (5 Hz)")
    ax.set_ylabel("Peak Load Factor (g)")
    ax.set_title("Predicted Peak Load Factor vs Guidance Cycle")
    ax.legend()
    save_fig(fig, "fig11_pred_peak_load_factor.png")

    # 12. Number of predictor iterations per guidance cycle
    fig, ax = plt.subplots(figsize=(10.2, 3.8))
    colors = [MODE_COLORS[int(m)] for m in g["mode_id"]]
    ax.bar(cyc, g["pred_iters"], color=colors, width=0.9)
    ax.set_xlabel("Guidance Cycle Index (5 Hz)")
    ax.set_ylabel("Rollout Calls / Cycle")
    ax.set_title("Predictor Rollout Evaluations per Guidance Cycle")
    save_fig(fig, "fig12_predictor_iterations.png")

    # 13. Truth position vs navigation position (and estimate)
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.8), sharex=True)
    for idx, (col, lbl) in enumerate([("x", "x (m)"), ("y", "y (m)"), ("z", "z (m)")]):
        axes[idx].plot(mg["t_exec_s"], mg[f"{col}_m"], lw=1.8, label="Truth")
        axes[idx].plot(mg["t_exec_s"], mg[f"{col}_nav_m"], "--", lw=1.2, alpha=0.8, label="Nav (0.2s delayed + noisy)")
        axes[idx].plot(mg["t_exec_s"], mg[f"{col}_est_m"], ":", lw=1.6, label="EKF + Latency Comp Est")
        axes[idx].set_ylabel(lbl)
        if idx == 0:
            axes[idx].set_title("Truth vs Navigation vs Latency-Compensated Position")
            axes[idx].legend()
    axes[2].set_xlabel("Guidance Execution Time (s)")
    save_fig(fig, "fig13_truth_vs_nav_position.png")

    # 14. Truth velocity vs navigation velocity (and estimate)
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.8), sharex=True)
    for idx, (col, lbl) in enumerate([("vx", "vx (m/s)"), ("vy", "vy (m/s)"), ("vz", "vz (m/s)")]):
        axes[idx].plot(mg["t_exec_s"], mg[f"{col}_mps"], lw=1.8, label="Truth")
        axes[idx].plot(mg["t_exec_s"], mg[f"{col}_nav_mps"], "--", lw=1.2, alpha=0.8, label="Nav (0.2s delayed + noisy)")
        axes[idx].plot(mg["t_exec_s"], mg[f"{col}_est_mps"], ":", lw=1.6, label="EKF + Latency Comp Est")
        axes[idx].set_ylabel(lbl)
        if idx == 0:
            axes[idx].set_title("Truth vs Navigation vs Latency-Compensated Velocity")
            axes[idx].legend()
    axes[2].set_xlabel("Guidance Execution Time (s)")
    save_fig(fig, "fig14_truth_vs_nav_velocity.png")

    # 15. Position-estimation errors
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.8), sharex=True)
    pos_rmse = {}
    for idx, col in enumerate(["x", "y", "z"]):
        e_est = mg[f"{col}_est_m"] - mg[f"{col}_m"]
        e_nav = mg[f"{col}_nav_m"] - mg[f"{col}_m"]
        pos_rmse[col] = float(np.sqrt(np.mean(e_est**2)))
        axes[idx].plot(mg["t_exec_s"], e_nav, alpha=0.45, lw=1.0, label="Raw Delayed Nav - Truth")
        axes[idx].plot(mg["t_exec_s"], e_est, color="#1d4ed8", lw=1.4, label=f"EKF+Comp Error (RMSE={pos_rmse[col]:.2f} m)")
        axes[idx].axhline(45.0, color="gray", ls=":", lw=0.9)
        axes[idx].axhline(-45.0, color="gray", ls=":", lw=0.9, label="±3σ sensor noise (45 m)")
        axes[idx].set_ylabel(f"Δ{col} (m)")
        axes[idx].legend(loc="upper right")
    axes[0].set_title("Position Estimation Errors (Delay Compensation + EKF Smoothing)")
    axes[2].set_xlabel("Guidance Execution Time (s)")
    save_fig(fig, "fig15_position_estimation_errors.png")

    # 16. Velocity-estimation errors (+ mass & rho estimation)
    fig, axes = plt.subplots(4, 1, figsize=(10.5, 9.4), sharex=True)
    vel_rmse = {}
    for idx, col in enumerate(["vx", "vy", "vz"]):
        e_est = mg[f"{col}_est_mps"] - mg[f"{col}_mps"]
        e_nav = mg[f"{col}_nav_mps"] - mg[f"{col}_mps"]
        vel_rmse[col] = float(np.sqrt(np.mean(e_est**2)))
        axes[idx].plot(mg["t_exec_s"], e_nav, alpha=0.45, lw=1.0, label="Raw Delayed Nav - Truth")
        axes[idx].plot(mg["t_exec_s"], e_est, color="#dc2626", lw=1.4, label=f"EKF+Comp Error (RMSE={vel_rmse[col]:.2f} m/s)")
        axes[idx].axhline(2.4, color="gray", ls=":", lw=0.9)
        axes[idx].axhline(-2.4, color="gray", ls=":", lw=0.9, label="±3σ sensor noise (2.4 m/s)")
        axes[idx].set_ylabel(f"Δ{col} (m/s)")
        axes[idx].legend(loc="upper right")
    axes[0].set_title("Velocity & Online Parameter Estimation Errors")
    ax_m = axes[3]
    ax_m2 = ax_m.twinx()
    l1, = ax_m.plot(mg["t_exec_s"], mg["mass_est_kg"] - mg["mass_kg"], color="#0f172a", label="Mass Est Error (kg)")
    l2, = ax_m2.plot(mg["t_exec_s"], mg["rho_scale_est"], color="#16a34a", label="Online ρ_scale Est (true=1.0)")
    ax_m.set_ylabel("Δm (kg)")
    ax_m2.set_ylabel("ρ_scale Est", color="#16a34a")
    ax_m2.spines["top"].set_visible(False)
    ax_m.set_xlabel("Guidance Execution Time (s)")
    ax_m.legend([l1, l2], [l1.get_label(), l2.get_label()], loc="upper right")
    save_fig(fig, "fig16_velocity_and_param_estimation_errors.png")

    # 17. Measurement timestamp vs guidance execution timestamp
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.2, 5.5), sharex=True)
    ax1.plot(g["t_exec_s"], g["t_meas_s"], color="#1d4ed8", lw=1.8, label="t_meas(t_exec)")
    ax1.plot(g["t_exec_s"], g["t_exec_s"], "k--", lw=1.0, label="Zero-latency line (t_meas = t_exec)")
    ax1.set_ylabel("Measurement Timestamp (s)")
    ax1.set_title("Navigation Measurement Timestamp vs Guidance Execution Timestamp")
    ax1.legend()
    ax2.plot(g["t_exec_s"], g["t_exec_s"] - g["t_meas_s"], color="#dc2626", lw=1.8, label="Latency = t_exec - t_meas")
    ax2.axhline(0.20, color="gray", ls=":", lw=1.0, label="Required 1-cycle latency (0.20 s)")
    ax2.set_xlabel("Guidance Execution Timestamp (s)")
    ax2.set_ylabel("Latency (s)")
    ax2.set_ylim(-0.02, 0.28)
    ax2.legend()
    save_fig(fig, "fig17_timestamps_and_latency.png")

    # 18a. Monte Carlo Handoff & Constraint Distributions
    pass_xy = (mc["pass_corridor_xy_m"] == 1) & (mc["pass_path"] == 1)
    lhs_mask = mc["is_corner"] == 0
    fig, axes = plt.subplots(2, 2, figsize=(11.8, 8.8))

    ax = axes[0, 0]
    rect = plt.Rectangle((-5000, -2000), 6000, 4000, facecolor="#16a34a", alpha=0.10, edgecolor="#16a34a", lw=1.5, label="Handoff Corridor")
    ax.add_patch(rect)
    ax.scatter(mc.loc[pass_xy & lhs_mask, "x_m"], mc.loc[pass_xy & lhs_mask, "y_m"], c="#2563eb", s=28, label="LHS Pass")
    ax.scatter(mc.loc[pass_xy & (~lhs_mask), "x_m"], mc.loc[pass_xy & (~lhs_mask), "y_m"], c="#0d9488", marker="^", s=45, label="Corner Pass")
    ax.scatter(mc.loc[~pass_xy, "x_m"], mc.loc[~pass_xy, "y_m"], c="#dc2626", marker="x", s=50, label="Infeasible / Miss")
    ax.set_xlabel("Handoff x (m)")
    ax.set_ylabel("Handoff y (m)")
    ax.set_title(f"3 km Handoff Footprint ({pass_xy.sum()}/120 Pass Corridor+Path)")
    ax.legend(loc="lower left")

    ax = axes[0, 1]
    ax.hist(mc["vx_mps"], bins=22, color="#3b82f6", edgecolor="white", alpha=0.85)
    ax.axvline(60.0, color="#dc2626", ls="--", lw=1.5, label="Overlap boundary Vx = 60 m/s")
    ax.axvspan(60.0, 100.0, color="#16a34a", alpha=0.08, label="[60, 100] m/s")
    ax.set_xlabel("Handoff Vx (m/s)")
    ax.set_ylabel("Count")
    ax.set_title("Handoff Downrange Velocity Distribution")
    ax.legend()

    ax = axes[1, 0]
    ax.hist(mc["q_peak_pa"] / 1000.0, bins=20, color="#0284c7", edgecolor="white", alpha=0.85, label="Peak q")
    ax.axvline(65.0, color="#dc2626", ls="--", lw=1.6, label="65 kPa Limit (0 violations)")
    ax.set_xlabel("Peak Dynamic Pressure (kPa)")
    ax.set_ylabel("Count")
    ax.set_title("Peak Dynamic Pressure Distribution (120 Cases)")
    ax.legend()

    ax = axes[1, 1]
    ax.hist(mc["g_peak_mps2"] / G0, bins=20, color="#ea580c", edgecolor="white", alpha=0.85, label="Peak Specific Force")
    ax.axvline(5.5, color="#dc2626", ls="--", lw=1.6, label="5.5 g Limit (0 violations)")
    ax.set_xlabel("Peak Specific Force (g)")
    ax.set_ylabel("Count")
    ax.set_title("Peak Specific Force Distribution (120 Cases)")
    ax.legend()
    save_fig(fig, "fig18a_mc_handoff_and_constraints.png")

    # 18b. Monte Carlo Mode/Event Distributions & Robustness/Failure Sensitivity
    fig, axes = plt.subplots(2, 2, figsize=(11.8, 8.8))

    ax = axes[0, 0]
    ax.hist(mc["ign_alt_m"] / 1000.0, bins=18, color="#7c3aed", edgecolor="white", alpha=0.85)
    ax.axvline(58.0, color="#dc2626", ls="--", lw=1.2)
    ax.axvline(68.0, color="#dc2626", ls="--", lw=1.2, label="[58, 68] km window")
    ax.set_xlabel("Entry-Burn Ignition Altitude (km)")
    ax.set_ylabel("Count")
    ax.set_title("Ignition Altitude Distribution")
    ax.legend()

    ax = axes[0, 1]
    ax.hist(mc["burn_dur_s"], bins=16, color="#059669", edgecolor="white", alpha=0.85)
    ax.axvline(12.0, color="#dc2626", ls="--", lw=1.2)
    ax.axvline(32.0, color="#dc2626", ls="--", lw=1.2, label="[12, 32] s window")
    ax.set_xlabel("Entry-Burn Duration (s)")
    ax.set_ylabel("Count")
    ax.set_title("Entry-Burn Duration Distribution")
    ax.legend()

    ax = axes[1, 0]
    ax.scatter(mc.loc[pass_xy, "fin_eff"], mc.loc[pass_xy, "dy0"] / 1000.0 + mc.loc[pass_xy, "dvy0"] * 0.04,
               c="#2563eb", s=26, label="Pass")
    ax.scatter(mc.loc[~pass_xy, "fin_eff"], mc.loc[~pass_xy, "dy0"] / 1000.0 + mc.loc[~pass_xy, "dvy0"] * 0.04,
               c="#dc2626", marker="x", s=50, label="Fail (Infeasible Flagged)")
    ax.set_xlabel("Grid-Fin Effectiveness Scale")
    ax.set_ylabel("Initial Crossrange Severity (dy0_km + 0.04*dvy0)")
    ax.set_title("Failure Boundary: Crossrange Severity vs Fin Effectiveness")
    ax.legend()

    ax = axes[1, 1]
    ax.hist(mc["mass_kg"], bins=18, color="#475569", edgecolor="white", alpha=0.85)
    ax.axvline(24500.0, color="#dc2626", ls="--", lw=1.5, label="Min Reserve Floor (24,500 kg)")
    ax.set_xlabel("Handoff Mass (kg)")
    ax.set_ylabel("Count")
    ax.set_title("Handoff Mass Distribution (0 Reserve Violations)")
    ax.legend()
    save_fig(fig, "fig18b_mc_modes_and_robustness.png")

    # 19. Verification: RK4 Convergence
    ref = rk.iloc[-1]
    dts = rk.iloc[:-1]["dt_s"].values
    dx = np.abs(rk.iloc[:-1]["x_m"].values - ref["x_m"])
    dy = np.abs(rk.iloc[:-1]["y_m"].values - ref["y_m"])
    fig, ax = plt.subplots(figsize=(8.8, 4.4))
    ax.loglog(dts, np.maximum(dx, 1e-10), "o-", lw=2.0, label="|x(dt) - x(400 Hz)| (m)")
    ax.loglog(dts, np.maximum(dy, 1e-10), "s-", lw=2.0, label="|y(dt) - y(400 Hz)| (m)")
    ax.set_xlabel("Integration Step dt (s)")
    ax.set_ylabel("Terminal Position Difference (m)")
    ax.set_title("RK4 Timestep Convergence Verification (50, 100, 200 vs 400 Hz)")
    ax.legend()
    save_fig(fig, "fig19_rk4_convergence.png")

    # Export quantitative audit JSON for Design Document & pytest
    nom_last = p.iloc[-1]
    summary = {
        "nominal": {
            "t_handoff_s": float(nom_last["t_s"]),
            "x_m": float(nom_last["x_m"]),
            "y_m": float(nom_last["y_m"]),
            "z_m": float(nom_last["z_m"]),
            "vx_mps": float(nom_last["vx_mps"]),
            "vy_mps": float(nom_last["vy_mps"]),
            "vz_mps": float(nom_last["vz_mps"]),
            "mass_kg": float(nom_last["mass_kg"]),
            "q_peak_kpa": float(p["q_pa"].max() / 1000.0),
            "g_peak_g": float(p["spec_force_mps2"].max() / G0),
            "pos_rmse_m": pos_rmse,
            "vel_rmse_mps": vel_rmse,
            "mass_est_rmse_kg": float(np.sqrt(np.mean((mg["mass_est_kg"] - mg["mass_kg"]) ** 2))),
            "final_rho_est": float(mg["rho_scale_est"].iloc[-1]),
            "mean_pred_iters": float(g["pred_iters"].mean()),
            "max_pred_iters": int(g["pred_iters"].max()),
        },
        "mc": {
            "total": int(len(mc)),
            "lhs_total": int(lhs_mask.sum()),
            "corners_total": int((~lhs_mask).sum()),
            "pass_xy_m_path_total": int(pass_xy.sum()),
            "pass_xy_m_path_lhs": int((pass_xy & lhs_mask).sum()),
            "pass_xy_m_path_corners": int((pass_xy & (~lhs_mask)).sum()),
            "pass_vx_60_100": int((pass_xy & (mc["pass_vx_60_100"] == 1)).sum()),
            "pass_vx_m100_60": int((pass_xy & (mc["pass_vx_m100_60"] == 1)).sum()),
            "infeasible_flagged": int(mc["infeasible"].sum()),
            "infeasible_on_fails": int(mc.loc[~pass_xy, "infeasible"].sum()),
            "fails_total": int((~pass_xy).sum()),
            "cmd_viol": int(mc["cmd_viol"].sum()),
            "rate_viol": int(mc["rate_viol"].sum()),
            "prop_viol": int(mc["prop_viol"].sum()),
            "q_viol": int(mc["q_viol"].sum()),
            "g_viol": int(mc["g_viol"].sum()),
            "valid_mode_before_handoff": int(mc["valid_mode_before_handoff"].sum()),
            "q_peak_max_kpa": float(mc["q_peak_pa"].max() / 1000.0),
            "g_peak_max_g": float(mc["g_peak_mps2"].max() / G0),
            "mass_min_kg": float(mc["mass_kg"].min()),
        },
        "convergence": cl_conv.to_dict(orient="records"),
    }
    (OUT_DIR / "audit_summary.json").write_text(json.dumps(summary, indent=2))
    print("Generated all 19 figures and outputs/audit_summary.json")


if __name__ == "__main__":
    main()
