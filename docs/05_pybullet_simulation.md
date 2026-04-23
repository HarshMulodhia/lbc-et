# PyBullet Simulation Specification

## 1. Objectives

The simulation serves three purposes:

1. **Validation** – verify that the Flatness + MRAC controller achieves the performance
   bounds derived analytically (UUB tracking errors, bounded parameter estimates).
2. **Scenario testing** – exercise the controller under nominal conditions, sudden
   payload changes, and external disturbances before hardware deployment.
3. **Parameter tuning** – sweep adaptation gains, bandwidth settings, and σ-modification
   values in a repeatable, physics-consistent environment.

---

## 2. Simulation Environment

### 2.1 Physics Engine

* **PyBullet** (`pybullet` Python package, Bullet Physics 2.x).
* Simulation time step: **Δt_sim = 1 ms** (1000 Hz).
* Gravity: **g = 9.81 m/s²** in the −z_W direction.
* Collision detection: enabled for ground plane; optional for obstacles.

### 2.2 Quadrotor URDF

A URDF (Unified Robot Description Format) file will be created under `assets/quadrotor.urdf`
with the following features:

| Feature | Specification |
|---|---|
| Body shape | Box or cylindrical chassis |
| CoM | Coincides with geometric centre |
| Inertia | Diagonal tensor from nominal vehicle parameters |
| Rotors | 4 virtual joints (spin, no geometry collision) |
| Mass | `m₀ = 3.2 kg` (heavy-duty baseline, configurable) |
| Arm length | `l = 0.30 m` |

### 2.3 Actuator Model

Each rotor is modelled as a **first-order lag** on the thrust command:

```
τ_m · dF_i/dt + F_i = F_i_cmd                               (S1)
```

with `τ_m = 0.02 s` (20 ms motor time constant). In PyBullet this is implemented by
applying external forces and torques at each rotor position using
`pybullet.applyExternalForce` / `pybullet.applyExternalTorque`.

### 2.4 Payload Model

Two payload modes are supported:

| Mode | Implementation | Use case |
|---|---|---|
| `rigidly_mounted` | Modify URDF mass/inertia at episode start | Sudden mass change at t = t_change |
| `slung_load` | Attach a second body via a joint constraint in PyBullet | Cable-suspended pendulum dynamics (future work) |

For the initial validation campaign, only the `rigidly_mounted` mode is used.

---

## 3. Scenario Matrix

### 3.1 Scenario 1 — Nominal Hover

**Purpose**: Verify steady-state stability and PD-like settling.

| Parameter | Value |
|---|---|
| Trajectory | Hold p_d = (0, 0, 1.5) m, ψ_d = 0 rad |
| Initial state | p₀ = (0, 0, 0), v₀ = 0, R₀ = I |
| Payload | None (m = m₀) |
| Duration | 10 s |
| Pass criterion | ‖e_p‖_∞ < 0.01 m after t = 2 s |

### 3.2 Scenario 2 — Step Trajectory (Position Step)

**Purpose**: Verify step-response characteristics; measure overshoot and settling time.

| Parameter | Value |
|---|---|
| Trajectory | Step from (0,0,1) to (2,0,1) m at t = 2 s |
| Payload | None |
| Duration | 15 s |
| Pass criterion | Settling within ±0.05 m in < 3 s; no oscillation after 5 s |

### 3.3 Scenario 3 — Smooth 3-D Trajectory (Figure-8)

**Purpose**: Validate flatness feedforward quality under aggressive manoeuvring.

| Parameter | Value |
|---|---|
| Trajectory | Lemniscate (figure-8) in horizontal plane at z = 1.5 m; period 10 s; amplitude 1 m |
| ψ_d | Tangential heading |
| Payload | None |
| Duration | 30 s (3 laps) |
| Pass criterion | RMS position error < 0.05 m; max torque < τ_max |

### 3.4 Scenario 4 — Sudden Payload Addition (Mass Step)

**Purpose**: Validate MRAC mass adaptation; core project scenario.

| Parameter | Value |
|---|---|
| Trajectory | Hold hover at (0, 0, 1.5) m |
| Payload change | At t = 5 s: add m_L = 0.5 kg (≈ 33% increase) |
| Duration | 20 s |
| Pass criterion | Altitude drop < 0.2 m; re-convergence within 5 s; m̂ converges within 10% of true mass |

### 3.5 Scenario 5 — Payload Change During Trajectory

**Purpose**: Worst-case combined scenario.

| Parameter | Value |
|---|---|
| Trajectory | Figure-8 as in Scenario 3 |
| Payload change | At t = 10 s: add m_L = 0.3 kg; at t = 20 s: remove |
| Duration | 35 s |
| Pass criterion | RMS position error increases < 3× nominal during adaptation transient |

### 3.6 Scenario 6 — External Wind Disturbance

**Purpose**: Validate σ-modification robustness against bounded disturbances.

| Parameter | Value |
|---|---|
| Trajectory | Hover at (0, 0, 1.5) m |
| Disturbance | Sinusoidal wind force: **d** = d_max sin(2πt/T_d) **e**_x with d_max = 2 N, T_d = 5 s |
| Duration | 30 s |
| Pass criterion | ‖e_p‖_∞ < c₁ d_max as predicted by theory; parameter estimates remain in projection bounds |

---

## 4. Metrics

### 4.1 Position Tracking

| Metric | Definition |
|---|---|
| RMS position error | sqrt(1/T ∫₀ᵀ ‖e_p‖² dt) |
| Peak position error | max_{t∈[0,T]} ‖e_p(t)‖ |
| Settling time (step) | First t such that ‖e_p‖ < δ_settle for all t' > t |
| Steady-state error | mean ‖e_p(t)‖ for t ∈ [T−2, T] |

### 4.2 Attitude Tracking

| Metric | Definition |
|---|---|
| RMS attitude error | sqrt(1/T ∫₀ᵀ ‖e_R‖² dt) using geometric error (M3) |
| Peak attitude error | max ‖e_R‖ |

### 4.3 Adaptation Performance

| Metric | Definition |
|---|---|
| Mass estimation error | |m_hat(t) − m_true| / m_true × 100% |
| Adaptation convergence time | Time for mass estimation error to fall below 5% |
| Parameter bound violation | Count of time steps where θ̂ leaves projection bounds (must be zero) |

### 4.4 Control Effort

| Metric | Definition |
|---|---|
| Total thrust mean | mean T_cmd(t) |
| Torque RMS | sqrt(1/T ∫₀ᵀ ‖τ_cmd‖² dt) |
| Rotor speed headroom | (ω_max − max ω_i) / ω_max × 100% |

---

## 5. Logging and Post-Processing

All quantities logged at simulation rate (1 kHz) to a CSV or HDF5 file:

```
t, p_x, p_y, p_z, v_x, v_y, v_z,
R_flat (9 values), Omega_x, Omega_y, Omega_z,
p_d_x, p_d_y, p_d_z,
T_cmd, tau_x, tau_y, tau_z,
omega_1, omega_2, omega_3, omega_4,
theta_hat_T, Theta_hat_R_x, Theta_hat_R_y, Theta_hat_R_z,
e_p_norm, e_R_norm
```

Post-processing scripts (in `scripts/analyse_results.py`) will compute all metrics
from Section 4 and generate plots using Matplotlib.

---

## 6. Software Setup

### 6.1 Dependencies (planned `requirements.txt`)

```
pybullet>=3.2.5
numpy>=1.24
scipy>=1.11
matplotlib>=3.7
```

### 6.2 Running a Scenario

```bash
python -m src.sim.run_scenario --scenario 4 --config config/vehicle.yaml --output results/s4.h5
```

### 6.3 Reproducing All Scenarios

```bash
python scripts/run_all_scenarios.py --config config/vehicle.yaml --output_dir results/
```

The batch script executes a full robust-method matrix for each scenario:

* `robust=none`, parameter `0.0`
* `robust=deadzone`, parameter `epsilon=0.03`
* `robust=sigma`, parameter `sigma=0.01`

This produces `3 × N_scenarios` result folders (`N_scenarios = 7` by default).

---

## 7. Model Fidelity Assumptions and Limitations

| Assumption | Impact | Planned mitigation |
|---|---|---|
| Perfect state measurement | No sensor noise in Phase 1 | Add IMU + GPS noise model in Phase 3 |
| Rigid payload at CoM | No pendulum dynamics | Slung-load URDF in Phase 4 |
| No aerodynamic drag | Optimistic at high speed | Rotor drag extension (see F23 in flatness doc) |
| No ground effect | Underestimates hover thrust near ground | Add ground-effect scaling in altitude < 0.5 m |
| Motor dynamics (first-order only) | Ignores electronic speed controller (ESC) delays | Add ESC PWM model if needed |

---

## 8. References

1. E. Coumans and Y. Bai, "PyBullet, a Python module for physics simulation for games,
   robotics and machine learning," http://pybullet.org, 2016–2021.
2. D. Mellinger and V. Kumar, "Minimum snap trajectory generation and control for
   quadrotors," *ICRA 2011*.
3. D. Falanga, E. Mueggler, M. Faessler, and D. Scaramuzza, "Aggressive quadrotor flight
   through narrow gaps with onboard sensing and computing using active vision," *ICRA 2017*.
