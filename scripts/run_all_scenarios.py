#!/usr/bin/env python3
"""Batch runner for all paper benchmark scenarios.

Usage
-----
    python scripts/run_all_scenarios.py
    python scripts/run_all_scenarios.py --config config/vehicle.yaml --output_dir results/
    python scripts/run_all_scenarios.py --backend pybullet --robust-config config/robust_params.yaml
"""
from __future__ import annotations
import argparse
import sys
from pathlib import Path

# Ensure repo root is on the Python path when run as a script
sys.path.insert(0, str(Path(__file__).parent.parent))

from src.sim.run_scenario import load_config, load_robust_config, run_one
from src.scenarios import ScenarioID, ALL_SCENARIOS

def build_benchmark_runs() -> list[tuple[ScenarioID, str]]:
    """Return full benchmark matrix over all scenarios and robust methods."""
    robust_grid = ["none", "deadzone", "sigma"]
    return [
        (sid, robust)
        for sid in ALL_SCENARIOS
        for robust in robust_grid
    ]


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run all benchmark scenarios for the paper",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--config", type=Path, default=Path("config/vehicle.yaml"))
    parser.add_argument("--robust-config", type=Path, default=Path("config/robust_params.yaml"))
    parser.add_argument("--output_dir", type=Path, default=Path("results"))
    parser.add_argument("--backend", choices=["ode", "pybullet"], default="ode")
    parser.add_argument("--gui", action="store_true",
                        help="Enable PyBullet GUI (used with --backend pybullet)")
    args = parser.parse_args()

    backend_root = args.output_dir / args.backend
    backend_root.mkdir(parents=True, exist_ok=True)
    vehicle, ctrl, sim = load_config(args.config)
    robust_cfg = load_robust_config(args.robust_config)
    benchmark_runs = build_benchmark_runs()

    print(f"Running {len(benchmark_runs)} scenario run(s) -> {backend_root}/")
    for sid, robust in benchmark_runs:
        tag = f"{sid.name.lower()}_{robust}"
        sub_dir = backend_root / tag
        sub_dir.mkdir(exist_ok=True)
        run_one(
            sid, vehicle, ctrl, sim, robust, sub_dir,
            robust_cfg=robust_cfg, backend=args.backend, use_gui=args.gui,
        )

    print("\nAll scenarios complete.")


if __name__ == "__main__":
    main()
