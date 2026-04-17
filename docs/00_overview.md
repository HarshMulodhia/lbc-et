# Project Overview: Quadrotor Control Under Payload Uncertainty

## 1. Project Goal

Design, analyse, and simulate a quadrotor controller that tracks smooth 3D trajectories under payload uncertainty by combining:

| Property | Role |
|---|---|
| **Differential Flatness** | Converts flat outputs $$\sigma=(x,y,z,\psi)^\top$$ into feedforward $$(T_{ff}, R_d, \Omega_d, \dot\Omega_d)$$. |
| **MRAC + Robust Modifications** | Adapts inverse mass/inertia online and keeps estimates bounded under disturbance. |

---

## 2. Current Implementation State

### Implemented prototype (`main.py`)

- Single-file end-to-end simulation of 6-DOF rigid-body quadrotor dynamics.
- Flatness reference generator and flatness map.
- Cascaded MRAC structure:
  - outer translational loop for thrust command
  - inner rotational loop for torque command
- Robust options in adaptation:
  - dead-zone
  - $$\sigma$$-modification
  - projection bounds
- Automated scenario sweeps and plot generation to `plots/`.

### Documentation linkage

- `main.tex` now contains in-depth control logic and method details aligned with the code.
- `README.md` reflects current run instructions and outputs.

---

## 3. Architecture (Current)

```
Trajectory / Flat Outputs σ(t)
            │
            ▼
   Differential Flatness Map
   (T_ff, R_d, Ω_d, dΩ_d)
            │
            ▼
 Translational MRAC (outer)
            │ T_cmd
            ▼
  Rotational MRAC (inner)
            │ τ_cmd
            ▼
   6-DOF Plant Integration
            │
            ▼
    Logged metrics + plots
```

---

## 4. Document Map

| File | Contents |
|---|---|
| `01_math_foundations.md` | Core notation and rigid-body model |
| `02_differential_flatness.md` | Flatness map derivation and requirements |
| `03_mrac_robust.md` | MRAC design and robust adaptation laws |
| `04_integration_design.md` | Signal contracts and module-level interfaces |
| `05_pybullet_simulation.md` | Full-environment simulation design (future modular stack) |
| `06_implementation_roadmap.md` | Updated implementation status and next steps |
| `07_lyapunov_stability.md` | Stability analysis details |

---

## 5. References

1. D. Mellinger and V. Kumar, "Minimum snap trajectory generation and control for quadrotors," *ICRA 2011*.
2. M. Faessler, A. Franchi, and D. Scaramuzza, "Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag," *RA-L 2018*.
3. K. S. Narendra and A. M. Annaswamy, *Stable Adaptive Systems*, 1989.
4. E. Lavretsky and K. A. Wise, *Robust and Adaptive Control*, 2013.
