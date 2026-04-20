# Simulation Implementation

## Overview

The project includes both a single-file prototype simulation (`main.py`) and a planned PyBullet-based simulation stack described in the documentation.[cite:2][cite:6][cite:7]
The implemented prototype focuses on integrating the 6-DOF rigid-body model, flatness-based reference generation, cascaded MRAC controller, and logging/plotting of key metrics.[cite:3]
The PyBullet specification defines how this logic will be embedded in a physics engine with a URDF-based quadrotor, actuator dynamics, and scenario management.[cite:7]

## Prototype Simulation in `main.py`

### Time Stepping and State Integration

The prototype simulation in `main.py` evolves the quadrotor state \((\bm p, \bm v, \bm R, \bm\Omega)\) using a fixed time step \(\Delta t\).[cite:1][cite:3]
At each step, the following operations are performed:

1. **Reference generation:** A helper function computes the flat outputs and derivatives \((\bm p_d, \dot{\bm p}_d, \ddot{\bm p}_d, \dddot{\bm p}_d, \ddddot{\bm p}_d, \psi_d, \dot\psi_d, \ddot\psi_d)\) for the chosen trajectory (hover, step, or figure-8).[cite:3]
2. **Flatness map:** The flatness layer converts these references into feedforward signals \((T_{ff}, \bm R_d, \bm\Omega_d, \dot{\bm\Omega}_d)\).[cite:3]
3. **Outer-loop control:** The translational MRAC computes the commanded thrust \(T_{cmd}\) and updates the inverse-mass estimate \(\hat\theta_T\).[cite:4]
4. **Inner-loop control:** The rotational MRAC computes the commanded torque \(\bm\tau_{cmd}\) and updates the inverse-inertia estimates \(\hat{\bm\theta}_R\).[cite:4]
5. **Dynamics integration:** The plant integrator updates \(\bm p, \bm v, \bm R, \bm\Omega\) according to the discrete-time approximation of the continuous dynamics, including any injected disturbances.[cite:3]
6. **Logging:** Tracking errors, parameter estimates, and control inputs are stored for later analysis and plotting.[cite:2]

Attitude integration uses an \(SO(3)\)-compatible update followed by SVD-based orthonormalisation to keep \(\bm R\) on the rotation manifold numerically.[cite:3]

### Scenarios and Configuration

The prototype allows selecting between different scenarios and robustness configurations via arguments or configuration structures in `src/experiments.py` and `src/scenarios.py`.[cite:2]
Examples include

- Nominal hover at a fixed position and yaw.[cite:6]
- Step changes in position to probe translational dynamics.[cite:6]
- Smooth figure-8 trajectories to test flatness feedforward and rotational agility.[cite:6]
- Payload changes and external disturbances to exercise the adaptive and robust logic.[cite:7]

Controller parameters (bandwidths, damping ratios, adaptation gains, projection bounds, and robustness mode/parameter) are defined in configuration objects (`ControllerConfig`, `VehicleConfig`) and passed into the MRAC classes.[cite:2][cite:4]

### Outputs and Plots

The prototype simulation produces time histories of

- position and reference position,
- attitude and reference attitude,
- tracking errors \(\bm e_p, \bm e_R\),
- thrust and torque commands,
- parameter estimates \(\hat\theta_T, \hat{\bm\theta}_R\).[cite:2][cite:4]

Plotting utilities in `src/plots.py` generate figures comparing trajectories, errors, and adaptation behaviour across different robustness modes (`none`, `deadzone`, `sigma`).[cite:2]
These plots are used to visually confirm the Lyapunov-based robustness claims and to tune controller gains.[cite:5][cite:7]

## PyBullet-Based Simulation Stack

The `docs/05_pybullet_simulation.md` document specifies a higher-fidelity simulation stack built around PyBullet.[cite:5][cite:7]
Although not fully implemented in the `working` branch, it defines the target architecture and interfaces that the existing controller and dynamics code will plug into.[cite:7]

### Physics Engine and URDF Model

- Physics engine: PyBullet with a 1 ms simulation time step and gravity \(g = 9.81\,\text{m/s}^2\) in the negative world \(z\)-direction.[cite:7]
- Quadrotor URDF: a rigid-body model with configurable mass and inertia, four rotor joints, and optional payload attachments located at the centre of mass.[cite:7]
- Payload modes: `rigidly_mounted` (mass and inertia adjusted at episode start) and `slung_load` (payload attached via joint constraint, planned for future phases).[cite:7]

### Actuator and Disturbance Models

- Actuators: each rotor modelled as a first-order lag between commanded and applied thrust with time constant \(\tau_m \approx 0.02\,\text{s}\).[cite:7]
- Disturbances: external forces and torques applied through PyBullet APIs to emulate wind and unmodelled dynamics, matching the disturbance structures used in the robustness analysis.[cite:7]

### Scenario Runner and Logging

The PyBullet stack is designed to run a scenario matrix similar to the prototype but with higher physical fidelity:[cite:7]

- Nominal hover, step responses, smooth figure-8 trajectories, payload changes, and wind disturbances.
- Batch execution via `scripts/run_all_scenarios.py`, which sweeps over robustness modes and parameters.
- Logging of all relevant signals (states, references, controls, parameter estimates, error norms) at the simulation rate to CSV or HDF5 for post-processing.[cite:7]

Post-processing scripts compute metrics such as RMS and peak position/attitude errors, adaptation convergence times, and control effort, and generate plots for comparison across scenarios and robustness settings.[cite:7]

## Integration of Controller and Simulation

Both the prototype and planned PyBullet simulation share the same conceptual integration pattern:[cite:2][cite:7]

- The dynamics and controller modules (`src/dynamics.py`, `src/controllers.py`, `src/flatness.py`) are kept independent of the simulation backend.[cite:2]
- A thin adapter layer (`src/sim/` and orchestration scripts) is responsible for:
  - stepping the physics engine or numerical integrator,
  - converting between simulation states and `VehicleState` structures,
  - invoking the flatness and MRAC controllers to obtain \(T_{cmd}, \bm\tau_{cmd}\),
  - applying these commands as forces/torques (PyBullet) or directly integrating the rigid-body model (prototype).

This separation allows the same controller and mathematical model to be tested first in the lightweight prototype and then in the more realistic PyBullet environment with minimal code duplication.[cite:2][cite:3][cite:7]
