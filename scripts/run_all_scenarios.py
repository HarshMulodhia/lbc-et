#!/usr/bin/env python3
"""Batch runner for all paper benchmark scenarios.

Usage
-----
    python scripts/run_all_scenarios.py
    python scripts/run_all_scenarios.py --config config/vehicle.yaml --output_dir results/
"""
from __future__ import annotations
import argparse
import sys
from pathlib import Path

# Ensure repo root is on the Python path when run as a script
sys.path.insert(0, str(Path(__file__).parent.parent))

from src.sim.run_scenario import load_config, run_one
from src.scenarios import ScenarioID

# Paper benchmark set (docs/05_pybullet_simulation.md §6):
# (ScenarioID, robust_method, robust_param)
PAPER_RUNS: list[tuple[ScenarioID, str, float]] = [
    (ScenarioID.NOMINAL_HOVER,         "none",     0.0),
    (ScenarioID.STEP_POSITION,         "none",     0.0),
    (ScenarioID.FIGURE8,               "none",     0.0),
    (ScenarioID.MASS_STEP_HOVER,       "none",     0.0),
    (ScenarioID.MASS_STEP_TRAJECTORY,  "none",     0.0),
    # Wind robustness – three variants
    (ScenarioID.WIND_DISTURBANCE,      "none",     0.0),
    (ScenarioID.WIND_DISTURBANCE,      "deadzone", 0.35),
    (ScenarioID.WIND_DISTURBANCE,      "sigma",    0.03),
]


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run all benchmark scenarios for the paper",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--config", type=Path, default=Path("config/vehicle.yaml"))
    parser.add_argument("--output_dir", type=Path, default=Path("results"))
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=True)
    vehicle, ctrl, sim = load_config(args.config)

    print(f"Running {len(PAPER_RUNS)} scenario run(s) → {args.output_dir}/")
    for sid, robust, param in PAPER_RUNS:
        tag = f"{sid.name.lower()}_{robust}"
        sub_dir = args.output_dir / tag
        sub_dir.mkdir(exist_ok=True)
        run_one(sid, vehicle, ctrl, sim, robust, param, sub_dir)

    print("\nAll scenarios complete.")


if __name__ == "__main__":
    main()
