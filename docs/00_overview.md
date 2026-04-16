# Project Overview: Quadrotor Control Under Payload Uncertainty

## 1. Project Goal

Design, analyse, and simulate a **full 6-DOF quadrotor controller** that handles unknown
payload changes while tracking aggressive, smooth trajectories. The approach exploits two
complementary ideas:

| Property | Role |
|---|---|
| **Differential Flatness** | Maps any smooth desired position + yaw trajectory to exact feedforward thrust and attitude commands without solving an ODE. |
| **Model Reference Adaptive Control (MRAC) with Robust Modifications** | Tracks the flatness-derived reference while estimating and rejecting payload-induced mass/inertia uncertainty online. |

The simulation environment is **PyBullet** (rigid-body physics, actuator models, optional
contact forces for slung-load scenarios).

---

## 2. Architecture Shift from the Current Code-Base

### Current state (`quadrotor_control.py`)

* 1-D altitude-only PD controller.
* Scalar online mass estimator (gradient-descent, no stability proof).
* No attitude dynamics, no trajectory generation, no 3-D position control.

### Target architecture (this project)

```
┌─────────────────────────────────────────────────────┐
│              Trajectory Planner                     │
│  (smooth position + yaw reference, ψ_d(t))         │
└──────────────┬──────────────────────────────────────┘
               │ flat outputs: p_d, dp_d, ddp_d, dddp_d, ddddp_d, ψ_d, dψ_d
               ▼
┌─────────────────────────────────────────────────────┐
│        Differential Flatness Map                    │
│  Computes: T_ff (feedforward thrust)                │
│            R_d  (desired rotation matrix)           │
│            Ω_d  (desired body-angular-rate)         │
│            dΩ_d (desired angular-acceleration)      │
└──────────────┬──────────────────────────────────────┘
               │ (T_ff, R_d, Ω_d, dΩ_d)
               ▼
┌─────────────────────────────────────────────────────┐
│         MRAC Stabilising Controller                 │
│  Outer loop: translational MRAC  →  T_cmd           │
│  Inner loop: rotational MRAC     →  τ_cmd (torques) │
│  Adaptation law: θ_hat updated online               │
│  Robust modifier: σ-modification / projection       │
└──────────────┬──────────────────────────────────────┘
               │ (T_cmd, τ_cmd) → individual rotor speeds ω_i
               ▼
┌─────────────────────────────────────────────────────┐
│             PyBullet Plant                          │
│  6-DOF rigid-body, motor dynamics, optional load   │
└─────────────────────────────────────────────────────┘
```

---

## 3. Document Map

| File | Contents |
|---|---|
| `01_math_foundations.md` | Notation, coordinate frames, full 6-DOF dynamics, assumptions |
| `02_differential_flatness.md` | Flatness property proof sketch, flat-output map, feedforward derivation |
| `03_mrac_robust.md` | Reference model design, adaptive laws, σ-modification, projection |
| `04_integration_design.md` | Signal flow between modules, interface contracts, data types |
| `05_pybullet_simulation.md` | Simulation objectives, model fidelity, scenario matrix, metrics |
| `06_implementation_roadmap.md` | Staged implementation plan, acceptance criteria, testing strategy |
| `07_lyapunov_stability.md` | Full step-by-step Lyapunov analysis: translational loop, rotational loop (SO(3)), combined UUB proof, residual set, PE convergence |

---

## 4. Acceptance Criteria for the Documentation Phase

1. **Mathematical completeness** – every symbol used in the control law is defined; every
   equation has a clear derivation or a cited reference.
2. **Consistent notation** – a single notation table in `01_math_foundations.md` governs all
   documents; no symbol is used with two different meanings.
3. **Traceability** – each mathematical object maps to a named Python module/class/function
   in the implementation roadmap.
4. **Simulation readiness** – the PyBullet spec document contains enough detail that an
   independent developer could set up the environment from scratch.
5. **Peer review pass** – at least one document review cycle completed before Phase 1
   coding begins.

---

## 5. References

1. D. Mellinger and V. Kumar, "Minimum snap trajectory generation and control for quadrotors," *ICRA 2011*.
2. M. Faessler, A. Franchi, and D. Scaramuzza, "Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag," *RA-L 2018*.
3. K. S. Narendra and A. M. Annaswamy, *Stable Adaptive Systems*, Prentice-Hall, 1989.
4. E. Lavretsky and K. A. Wise, *Robust and Adaptive Control*, Springer, 2013.
5. PyBullet documentation: <https://pybullet.org/wordpress/>.
