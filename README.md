# LBC End-Term Project - Quadrotor Differential Flatness + MRAC

This repository contains a **modular simulation framework** for a **6-DOF quadrotor** controller that combines:

1. **Differential flatness** feedforward from flat outputs $\sigma=(x,y,z,\psi)^\top$
2. **MRAC** adaptation for payload-driven uncertainty in inverse mass and inverse inertia
3. **Robust adaptive modifications**: dead-zone and $$\sigma$$-modification, with projection bounds

## Implemented model

The simulation integrates the rigid-body dynamics:

$$
 m\ddot{\mathbf p}=-mg\mathbf e_z + T\mathbf R\mathbf e_z + d_T,
 \qquad
 \mathbf J\dot{\mathbf\Omega}=-\mathbf\Omega\times(\mathbf J\mathbf\Omega)+\tau+d_R,
 \qquad
 \dot{\mathbf R}=\mathbf R[\mathbf\Omega]_\times.
$$

Uncertain parameters adapted online:

- $$\theta_T = 1/m$$
- $$\theta_R = (J_{xx}^{-1},J_{yy}^{-1},J_{zz}^{-1})^\top$$

## Flatness feedforward

From $$\mathbf p_d,\dot{\mathbf p}_d,\ddot{\mathbf p}_d,\psi_d$$:

$$
\mathbf t_d=\ddot{\mathbf p}_d+g\mathbf e_z,
\quad
T_{ff}=m\|\mathbf t_d\|,
\quad
\hat{\mathbf z}_{B,d}=\mathbf t_d/\|\mathbf t_d\|,
$$

with $$\mathbf R_d$$ constructed from $$\hat{\mathbf z}_{B,d}$$ and desired heading.

## MRAC + robust laws

- Translational and rotational tracking errors are computed each step.
- Adaptive updates use Lyapunov-style regressors from the docs (`docs/03_mrac_robust.md`, `main.tex`).
- Optional robust modifications:
  - `robust_method='deadzone'`
  - `robust_method='sigma'`

## Requirements

- Python 3.9+
- numpy, scipy, matplotlib
- PyYAML (optional, for YAML config loading)
- pybullet (optional, for the PyBullet backend)

Install core dependencies:

```bash
pip install numpy scipy matplotlib
```

## Repository structure

```
src/
  types.py          – shared dataclasses (FlatReference, VehicleState, …)
  flatness.py       – flat_reference, figure8_reference, flatness_map
  dynamics.py       – Euler ODE integrator (step_dynamics)
  controllers.py    – TranslationalMRAC, RotationalMRAC
  scenarios.py      – scenario registry (ScenarioID, get_scenario)
  experiments.py    – run_experiment() simulation loop
  plots.py          – all plotting functions
  utils/
    math_utils.py   – skew, vee, unit, orthonormalize
    logger.py       – SimLogger
    metrics.py      – position/attitude/adaptation/effort metrics
  sim/
    pybullet_backend.py  – QuadrotorPyBullet, MotorModel, PayloadMode
    run_scenario.py      – CLI entry point
    ode_backend.py       – stub (ODE logic is in experiments.py)
config/
  vehicle.yaml      – YAML configuration snapshot
scripts/
  run_all_scenarios.py  – batch runner for all paper benchmarks
tests/
  test_math_utils.py
  test_flatness.py
  test_scenarios.py
assets/
  quadrotor.urdf    – heavy-duty quadrotor URDF for PyBullet
main.py             – legacy single-file script (unchanged)
```

## Run a single scenario (CLI)

```bash
# Scenario 0 – baseline sinusoid, no robust mod
python -m src.sim.run_scenario --scenario 0

# Scenario 4 – mass-step at hover, sigma-modification
python -m src.sim.run_scenario --scenario 4 --robust sigma --param 0.01 \
    --config config/vehicle.yaml --output results/

# All scenarios
python -m src.sim.run_scenario --scenario all
```

## Run all paper benchmarks

```bash
# Runs every scenario with each robust mode:
#   none (param=0), deadzone (epsilon=0.03), sigma (sigma=0.01)
python scripts/run_all_scenarios.py --config config/vehicle.yaml --output_dir results/
```

## Run tests

```bash
python -m pytest tests/ -q
```

## Legacy single-file run

```bash
python main.py        # writes PDF plots to plots/
```

## Key files

- `main.py`: original end-to-end flatness + MRAC simulation (unchanged)
- `main.tex`: in-depth mathematical methods and control logic
- `docs/`: design, stability, and roadmap documentation
