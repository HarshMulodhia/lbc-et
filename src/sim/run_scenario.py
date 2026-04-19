"""CLI entry point for running individual or all scenarios.

Usage
-----
# Single scenario (ODE backend, no robust mod):
    python -m src.sim.run_scenario --scenario 4

# Sigma-modification with custom config:
    python -m src.sim.run_scenario --scenario 4 --robust sigma --param 0.03 \\
        --config config/vehicle.yaml

# Run all scenarios:
    python -m src.sim.run_scenario --scenario all
"""
from __future__ import annotations
import argparse
import json
import sys
from pathlib import Path

import numpy as np

# Allow running as both a module and a script
_ROOT = Path(__file__).parent.parent.parent
sys.path.insert(0, str(_ROOT))

from src.scenarios import ScenarioID, get_scenario, ALL_SCENARIOS
from src.types import VehicleConfig, ControllerConfig, SimConfig
from src.experiments import run_experiment
from src.plots import (
    plot_q1b,
    plot_trajectory_3d,
    plot_attitude_errors,
    plot_parameter_estimates,
    plot_control_effort,
    plot_position_errors_3axis,
)
from src.utils.metrics import (
    compute_position_metrics,
    compute_attitude_metrics,
    compute_adaptation_metrics,
    compute_control_effort,
)


def load_config(
    config_path: Path | None,
) -> tuple[VehicleConfig, ControllerConfig, SimConfig]:
    """Load YAML config or return dataclass defaults."""
    vehicle = VehicleConfig()
    ctrl = ControllerConfig()
    sim = SimConfig()
    if config_path is None or not config_path.exists():
        return vehicle, ctrl, sim
    try:
        import yaml  # type: ignore[import]
    except ImportError:
        print("Warning: PyYAML not installed; using default config.", file=sys.stderr)
        return vehicle, ctrl, sim
    with open(config_path) as f:
        cfg = yaml.safe_load(f) or {}

    v = cfg.get("vehicle", {})
    if "mass_kg" in v:
        vehicle.mass_kg = float(v["mass_kg"])
    if "true_mass_kg" in v:
        vehicle.true_mass_kg = float(v["true_mass_kg"])
    if "inertia_kgm2" in v:
        vehicle.inertia_kgm2 = np.array(v["inertia_kgm2"], dtype=float)
    if "true_inertia_kgm2" in v:
        vehicle.true_inertia_kgm2 = np.array(v["true_inertia_kgm2"], dtype=float)

    c = cfg.get("controller", {})
    if "outer_bandwidth_rads" in c:
        ctrl.outer_bandwidth_rads = float(c["outer_bandwidth_rads"])
    if "damping_ratio" in c:
        ctrl.damping_ratio = float(c["damping_ratio"])
    if "gamma_T" in c:
        ctrl.gamma_T = float(c["gamma_T"])
    if "gamma_R" in c:
        ctrl.gamma_R = float(c["gamma_R"])
    if "inner_kR" in c:
        ctrl.inner_kR = np.array(c["inner_kR"], dtype=float)
    if "inner_kOmega" in c:
        ctrl.inner_kOmega = np.array(c["inner_kOmega"], dtype=float)
    if "theta_T_min" in c:
        ctrl.theta_T_min = float(c["theta_T_min"])
    if "theta_T_max" in c:
        ctrl.theta_T_max = float(c["theta_T_max"])
    if "theta_R_min" in c:
        ctrl.theta_R_min = np.array(c["theta_R_min"], dtype=float)
    if "theta_R_max" in c:
        ctrl.theta_R_max = np.array(c["theta_R_max"], dtype=float)

    s = cfg.get("simulation", {})
    if "dt_s" in s:
        sim.dt = float(s["dt_s"])
    if "duration_s" in s:
        sim.duration = float(s["duration_s"])

    return vehicle, ctrl, sim


def run_one(
    sid: ScenarioID,
    vehicle: VehicleConfig,
    ctrl: ControllerConfig,
    sim: SimConfig,
    robust: str,
    robust_param: float,
    out_dir: Path,
) -> dict:
    """Run a single scenario, save metrics JSON and plots."""
    scenario = get_scenario(sid, vehicle)
    sim_run = SimConfig(dt=sim.dt, duration=scenario.duration, gravity=sim.gravity)

    print(f"  [{sid.value}] {scenario.name}  (robust={robust}, param={robust_param}) ...")
    res = run_experiment(
        scenario, vehicle, ctrl, sim_run,
        robust=robust, robust_param=robust_param,
    )

    # Metrics
    pos_m = compute_position_metrics(res["t"], res["e_p"])
    att_m = compute_attitude_metrics(res["t"], res["e_R"])
    adapt_m = compute_adaptation_metrics(
        res["t"], res["theta_T_hist"], vehicle.true_mass_kg
    )
    effort_m = compute_control_effort(res["t"], res["u"], res["tau"])

    metrics = {
        "scenario": sid.name,
        "robust": robust,
        "robust_param": robust_param,
        "position_rms_m": round(pos_m.rms_error, 4),
        "position_peak_m": round(pos_m.peak_error, 4),
        "position_settling_s": round(pos_m.settling_time, 2),
        "attitude_rms_rad": round(att_m.rms_error, 4),
        "attitude_peak_rad": round(att_m.peak_error, 4),
        "mass_adapt_conv_s": round(adapt_m.convergence_time, 2),
        "mass_final_err_pct": round(adapt_m.final_estimation_error_pct, 2),
        "mean_thrust_N": round(effort_m.mean_thrust, 3),
        "rms_torque_Nm": round(effort_m.rms_torque, 4),
    }
    mpath = out_dir / f"scenario_{sid.value}_metrics.json"
    with open(mpath, "w") as f:
        json.dump(metrics, f, indent=2)
    print(f"    Metrics → {mpath}")

    # Plots
    sn = f"s{sid.value}"
    plot_q1b(res, out_dir)
    plot_trajectory_3d(
        res, f"Scenario {sid.value}: 3D Trajectory", f"{sn}_trajectory_3d", out_dir
    )
    plot_attitude_errors(
        res, f"Scenario {sid.value}: Attitude Errors", f"{sn}_attitude_errors", out_dir
    )
    plot_parameter_estimates(
        res, vehicle.true_mass_kg, vehicle.true_inertia_kgm2,
        f"Scenario {sid.value}: Parameter Estimates",
        f"{sn}_param_estimates", out_dir,
    )
    plot_control_effort(
        res, f"Scenario {sid.value}: Control Effort", f"{sn}_control_effort", out_dir
    )
    plot_position_errors_3axis(
        res, f"Scenario {sid.value}: Position Errors", f"{sn}_pos_errors", out_dir
    )
    return res


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        description="Run quadrotor MRAC scenario(s)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--scenario", type=str, default="0",
                        help="Scenario number 0–6 or 'all'")
    parser.add_argument("--backend", choices=["ode"], default="ode",
                        help="Simulation backend (pybullet requires URDF)")
    parser.add_argument("--config", type=Path, default=None,
                        help="Path to YAML config file")
    parser.add_argument("--robust", choices=["none", "deadzone", "sigma"],
                        default="none")
    parser.add_argument("--param", type=float, default=0.0,
                        help="Robust modification parameter (epsilon or sigma)")
    parser.add_argument("--output", type=Path, default=Path("results"),
                        help="Output directory for plots and metrics")
    args = parser.parse_args(argv)

    out_dir = args.output
    out_dir.mkdir(parents=True, exist_ok=True)

    vehicle, ctrl, sim = load_config(args.config)

    sids = ALL_SCENARIOS if args.scenario == "all" else [ScenarioID(int(args.scenario))]
    for sid in sids:
        run_one(sid, vehicle, ctrl, sim, args.robust, args.param, out_dir)

    print(f"\nDone. Results saved to {out_dir}/")


if __name__ == "__main__":
    main()
