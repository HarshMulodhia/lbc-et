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
from src.scenarios import ScenarioID, ALL_SCENARIOS

def build_benchmark_runs(
    deadzone_epsilon: float,
    sigma_value: float,
) -> list[tuple[ScenarioID, str, float]]:
    """Return full benchmark matrix over all scenarios and robust methods."""
    robust_grid = [
        ("none", 0.0),
        ("deadzone", deadzone_epsilon),
        ("sigma", sigma_value),
    ]
    return [
        (sid, robust, param)
        for sid in ALL_SCENARIOS
        for robust, param in robust_grid
    ]


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run all benchmark scenarios for the paper",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--config", type=Path, default=Path("config/vehicle.yaml"))
    parser.add_argument("--output_dir", type=Path, default=Path("results"))
    parser.add_argument(
        "--deadzone_epsilon",
        type=float,
        default=0.03,
        help="Dead-zone robust modification epsilon parameter",
    )
    parser.add_argument(
        "--sigma",
        type=float,
        default=0.01,
        help="Sigma-modification parameter",
    )
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=True)
    vehicle, ctrl, sim = load_config(args.config)
    benchmark_runs = build_benchmark_runs(args.deadzone_epsilon, args.sigma)

    print(f"Running {len(benchmark_runs)} scenario run(s) → {args.output_dir}/")
    for sid, robust, param in benchmark_runs:
        tag = f"{sid.name.lower()}_{robust}"
        sub_dir = args.output_dir / tag
        sub_dir.mkdir(exist_ok=True)
        run_one(sid, vehicle, ctrl, sim, robust, param, sub_dir)

    print("\nAll scenarios complete.")


if __name__ == "__main__":
    main()
