# Integration Design: Flatness + MRAC Signal Flow

## 1. Purpose

This document specifies how the differential-flatness trajectory module and the MRAC
stabilising controller are composed into a single control stack. It defines the interface
contracts between every module so that each can be developed and tested in isolation.

---

## 2. Module Inventory

| Module | File (planned) | Responsibility |
|---|---|---|
| `TrajectoryPlanner` | `src/trajectory/planner.py` | Generate smooth σ(t) satisfying C⁴ and non-free-fall constraints |
| `FlatnessMap` | `src/flatness/flatness_map.py` | Compute (T_ff, R_d, Ω_d, dΩ_d/dt) from σ and its derivatives |
| `TranslationalMRAC` | `src/control/translational_mrac.py` | Outer loop: position + velocity tracking, mass adaptation |
| `RotationalMRAC` | `src/control/rotational_mrac.py` | Inner loop: attitude + angular-rate tracking, inertia adaptation |
| `ControlMixer` | `src/control/mixer.py` | Map (T_cmd, τ_cmd) → ω_i² → ω_i via Γ⁻¹ |
| `QuadrotorPlant` | `src/sim/pybullet_plant.py` | PyBullet wrapper; step physics, return full state |
| `StateEstimator` | `src/estimation/state_estimator.py` | (Phase 4+) EKF/UKF for real sensor fusion |
| `Logger` | `src/utils/logger.py` | Record all signals for post-processing |

---

## 3. Data Types and Interface Contracts

All inter-module data is exchanged as named Python `dataclass` instances (or NumPy arrays
with documented shapes). The canonical types are:

### 3.1 `FlatReference`

```python
@dataclass
class FlatReference:
    p_d:   np.ndarray  # shape (3,) position [m]
    v_d:   np.ndarray  # shape (3,) velocity [m/s]
    a_d:   np.ndarray  # shape (3,) acceleration [m/s²]
    j_d:   np.ndarray  # shape (3,) jerk [m/s³]
    s_d:   np.ndarray  # shape (3,) snap [m/s⁴]
    psi_d:    float    # yaw [rad]
    dpsi_d:   float    # yaw rate [rad/s]
    ddpsi_d:  float    # yaw acceleration [rad/s²]
```

### 3.2 `FeedforwardSignals`

```python
@dataclass
class FeedforwardSignals:
    T_ff:   float       # collective thrust [N]
    R_d:    np.ndarray  # shape (3,3) desired rotation
    Omega_d: np.ndarray # shape (3,) desired angular velocity in B [rad/s]
    dOmega_d: np.ndarray# shape (3,) desired angular accel in B [rad/s²]
```

### 3.3 `VehicleState`

```python
@dataclass
class VehicleState:
    p:   np.ndarray  # shape (3,) position [m]
    v:   np.ndarray  # shape (3,) velocity [m/s]
    R:   np.ndarray  # shape (3,3) rotation matrix
    Omega: np.ndarray# shape (3,) angular velocity in B [rad/s]
```

### 3.4 `ControlOutput`

```python
@dataclass
class ControlOutput:
    T_cmd:   float       # collective thrust command [N]
    tau_cmd: np.ndarray  # shape (3,) torque command [N·m]
```

### 3.5 `AdaptiveState`

```python
@dataclass
class AdaptiveState:
    theta_hat_T: float       # estimated 1/m_hat
    Theta_hat_R: np.ndarray  # shape (3,) estimated (J_xx⁻¹, J_yy⁻¹, J_zz⁻¹)
```

---

## 4. Signal Flow Diagram

```
t (time)
│
▼
┌───────────────────────────────────────┐
│           TrajectoryPlanner           │  Input: waypoints / analytic function
│  Output: FlatReference (p_d...s_d,    │
│          ψ_d, dψ_d, ddψ_d)            │
└──────────────────┬────────────────────┘
                   │ FlatReference
                   ▼
┌───────────────────────────────────────┐
│             FlatnessMap               │  Pure algebraic computation, stateless
│  Output: FeedforwardSignals           │
│          (T_ff, R_d, Ω_d, dΩ_d/dt)   │
└──────────┬────────────────────────────┘
           │ FeedforwardSignals                VehicleState
           │                           ┌──────────────────────┐
           │                           │    QuadrotorPlant    │
           │                           │    (PyBullet)        │
           │                    ┌──────┤ output: VehicleState │
           │                    │      └──────────────────────┘
           ▼                    │
┌─────────────────────────┐     │ VehicleState
│   TranslationalMRAC     │◄────┘
│  Inputs:                │
│    FeedforwardSignals   │
│    VehicleState         │
│    AdaptiveState (prev) │
│  Outputs:               │
│    T_cmd (float)        │
│    AdaptiveState (upd.) │
└───────────┬─────────────┘
            │ T_cmd
            ▼
┌─────────────────────────┐
│    RotationalMRAC       │◄────── VehicleState + FeedforwardSignals
│  Outputs:               │
│    tau_cmd (3,)         │
│    AdaptiveState (upd.) │
└───────────┬─────────────┘
            │ ControlOutput (T_cmd, tau_cmd)
            ▼
┌─────────────────────────┐
│      ControlMixer       │  Solves Γ⁻¹ u = ω²
│  Output: ω_i² array (4)│
└───────────┬─────────────┘
            │ motor commands
            ▼
┌─────────────────────────┐
│    QuadrotorPlant       │  pybullet.stepSimulation()
│   (PyBullet)            │
└─────────────────────────┘
```

---

## 5. Timing and Update Rates

| Loop | Recommended rate | Rationale |
|---|---|---|
| Trajectory planner | 50 Hz | Smooth reference; low compute |
| Flatness map | 500 Hz (with outer MRAC) | Runs inside control loop |
| Translational MRAC | 100–200 Hz | Outer bandwidth ω_n_p ≤ 4 rad/s |
| Rotational MRAC | 500–1000 Hz | Inner bandwidth ω_n_R ≤ 40 rad/s |
| PyBullet physics step | 500–1000 Hz (≥ inner rate) | Nyquist stability |
| Logger | Same as fastest loop | Captures all signals |

Time-scale separation is critical: the inner rotational loop must be at least 5× faster
than the outer translational loop to justify the hierarchical (cascaded) controller design.

---

## 6. Initialisation Sequence

```
1. Load vehicle parameters (m₀, J₀, k_T, k_Q, l) from config file.
2. Initialise PyBullet, load URDF, set gravity.
3. Initialise TrajectoryPlanner with waypoints.
4. Initialise FlatnessMap (stateless, no initialisation needed).
5. Initialise TranslationalMRAC:
      θ̂_T(0) = 1/m₀    (nominal inverse mass)
      P_T from Lyapunov equation A_m_pᵀ P_T + P_T A_m_p = -Q_T
6. Initialise RotationalMRAC:
      Θ̂_R(0) = diag(J₀_xx⁻¹, J₀_yy⁻¹, J₀_zz⁻¹)
      P_R from corresponding Lyapunov equation
7. Start simulation loop.
```

---

## 7. Error Handling and Safeguards

| Condition | Detection | Action |
|---|---|---|
| Thrust singularity ‖t_d‖ < ε_T | Check in FlatnessMap | Log warning; clamp ẑ_B_d to previous value |
| Rotor speed exceeds ω_max | Check in ControlMixer | Saturate and log; flag for trajectory replanning |
| Mass estimate outside [m_min, m_max] | Projection in MRAC | Projection operator prevents this automatically |
| PyBullet divergence (position > bound) | Check in plant wrapper | Terminate episode, log final state |
| dt ≤ 0 or dt > dt_max | Check in each MRAC update | Raise ValueError (matches current test in `test_quadrotor_control.py`) |

---

## 8. Configuration File Schema (Planned)

```yaml
# config/vehicle.yaml
vehicle:
  mass_kg: 1.5
  inertia_kgm2: [0.0082, 0.0082, 0.0149]   # Jxx, Jyy, Jzz
  arm_length_m: 0.17
  k_thrust: 3.16e-10   # N·(rad/s)⁻²
  k_torque: 7.94e-12   # N·m·(rad/s)⁻²
  max_rotor_speed_rads: 2618.0

controller:
  outer_bandwidth_rads: 3.0
  inner_bandwidth_rads: 20.0
  gamma_T: 1.0
  gamma_R: [0.5, 0.5, 0.5]
  sigma_T: 0.02
  sigma_R: 0.02
  mass_bounds_kg: [0.8, 5.0]

simulation:
  dt_s: 0.001
  duration_s: 30.0
  gravity_mps2: 9.81
```

---

## 9. Testing Strategy for Integration

| Test level | Description | Tool |
|---|---|---|
| Unit | Each module tested in isolation with mock inputs | `unittest` / `pytest` |
| Integration | FlatnessMap + MRAC without PyBullet (math-in-the-loop) | `pytest` + numerical simulation |
| System | Full closed-loop in PyBullet | PyBullet + logging + metric evaluation |
| Regression | Automated on every commit | GitHub Actions |
