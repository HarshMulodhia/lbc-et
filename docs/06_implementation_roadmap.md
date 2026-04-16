# Implementation Roadmap

## 1. Overview

The project is split into **six staged phases**. Each phase ends with a set of passing
automated tests and a documentation review checkpoint. Code changes do not begin until
the documentation phase (Phase 0) is signed off.

```
Phase 0: Documentation (current)
Phase 1: Core dynamics and model layer
Phase 2: Differential flatness and trajectory planner
Phase 3: MRAC controller (outer + inner loops)
Phase 4: PyBullet simulation environment
Phase 5: Validation, tuning, and analysis
Phase 6: Extensions (drag model, slung load, state estimator)
```

---

## 2. Phase 0 — Documentation *(current phase)*

**Goal**: Produce a complete, consistent, and peer-reviewed set of design documents so
that any competent control engineer can implement the system without ambiguity.

### Deliverables

| File | Status |
|---|---|
| `docs/00_overview.md` | ✓ |
| `docs/01_math_foundations.md` | ✓ |
| `docs/02_differential_flatness.md` | ✓ |
| `docs/03_mrac_robust.md` | ✓ |
| `docs/04_integration_design.md` | ✓ |
| `docs/05_pybullet_simulation.md` | ✓ |
| `docs/06_implementation_roadmap.md` | ✓ (this file) |

### Acceptance Criteria

- [ ] All symbols in every document are defined in `01_math_foundations.md`.
- [ ] No symbol is used with two different meanings across documents.
- [ ] Every equation has an index (e.g., (M3)) that is referenced at least once.
- [ ] All assumptions (A1–A7) are listed in `01_math_foundations.md` and referenced where relied upon.
- [ ] PyBullet spec is detailed enough for an independent developer to reproduce the environment.
- [ ] At least one documentation review cycle completed.

---

## 3. Phase 1 — Core Dynamics and Model Layer

**Goal**: Implement the vehicle model (parameter dataclass, actuation mixer, URDF) and
the kinematic utilities used by all higher-level modules.

### New files

```
src/
  __init__.py
  models/
    __init__.py
    vehicle_params.py      # VehicleParams dataclass (mass, inertia, k_T, k_Q, l)
    actuation_mixer.py     # Γ matrix, Γ⁻¹, ω² clipping
assets/
    quadrotor.urdf
config/
    vehicle.yaml
tests/
    test_actuation_mixer.py
```

### Key equations implemented

* Mixer matrix ***Γ*** (foundations eq. in `01_math_foundations.md` section 2.2).
* Inverse mixer ***Γ***⁻¹ with per-rotor ω_max clipping.
* SO(3) utility: `skew(v)`, `vee(M)`, `rotation_error_R(R, R_d)`.

### Acceptance Criteria

- [ ] `test_actuation_mixer.py` passes: hover thrust maps to equal rotor speeds; known torques map to correct differential.
- [ ] `VehicleParams` raises `ValueError` for non-physical inputs (negative mass, non-positive inertia).
- [ ] SO(3) utilities: `R = expm(skew(ω) * dt)` stays on SO(3) (‖Rᵀ R − I‖ < 1e-10).

---

## 4. Phase 2 — Differential Flatness and Trajectory Planner

**Goal**: Implement the algebraic flatness map and a minimum-snap polynomial trajectory
planner.

### New files

```
src/
  flatness/
    __init__.py
    flatness_map.py        # FlatnessMap: FlatReference → FeedforwardSignals
  trajectory/
    __init__.py
    planner.py             # TrajectoryPlanner: waypoints → FlatReference(t)
    polynomial.py          # Minimum-snap polynomial segment utilities
tests/
    test_flatness_map.py
    test_trajectory_planner.py
```

### Key equations implemented

* Equations (F7)–(F17) from `02_differential_flatness.md`.
* Non-free-fall guard: raise `FlatnessSingularityError` if ‖**t**_d‖ < ε_T.
* Minimum-snap polynomial: degree-7 piecewise polynomial, boundary conditions at waypoints.

### Acceptance Criteria

- [ ] For a constant desired acceleration `a_d` with known R_d, `FlatnessMap` recovers the analytically expected T_ff, R_d within 1e-8.
- [ ] `rotation_error_R(R_d, R_d) == 0` (self-consistency).
- [ ] Polynomial trajectory satisfies C⁴ continuity at internal waypoints (numerical derivative test).
- [ ] Non-free-fall guard triggers correctly for a_d = −g e_z.

---

## 5. Phase 3 — MRAC Controller

**Goal**: Implement the translational and rotational MRAC loops with σ-modification and
projection.

### New files

```
src/
  control/
    __init__.py
    reference_model.py     # Hurwitz A_m, Lyapunov P solution
    translational_mrac.py  # TranslationalMRAC (outer loop)
    rotational_mrac.py     # RotationalMRAC (inner loop)
    mixer.py               # ControlMixer (wraps actuation_mixer)
tests/
    test_translational_mrac.py
    test_rotational_mrac.py
    test_projection.py
```

### Key equations implemented

* Reference model (M1)–(M2) and (M5) from `03_mrac_robust.md`.
* Adaptive update laws (M11), (M12).
* σ-modification (M13).
* Projection operator (M16).
* Deadzone (M17, optional).

### Acceptance Criteria

- [ ] With true parameters and no disturbance, both MRAC loops achieve ‖e_p‖ → 0 (numerical simulation, not PyBullet).
- [ ] With 33% mass increase, translational MRAC converges m̂ within 5% of true value in simulated 10 s.
- [ ] Projection operator: θ̂ never leaves [θ_min, θ_max] across 1000 random inputs.
- [ ] σ-modification: parameter estimates remain bounded for non-PE input with simulated bounded disturbance.
- [ ] `dt_s ≤ 0` raises `ValueError` (regression test from current `test_quadrotor_control.py`).

---

## 6. Phase 4 — PyBullet Simulation Environment

**Goal**: Integrate all modules into a runnable PyBullet closed-loop simulation.

### New files

```
src/
  sim/
    __init__.py
    pybullet_plant.py      # QuadrotorPlant: load URDF, step, return VehicleState
    run_scenario.py        # CLI entry point
    scenario_config.py     # Scenario dataclass
  utils/
    __init__.py
    logger.py              # Logger: CSV / HDF5
scripts/
    run_all_scenarios.py
    analyse_results.py
tests/
    test_pybullet_plant.py
    test_run_scenario.py
```

### Acceptance Criteria

- [ ] `test_pybullet_plant.py`: hover scenario runs for 5 s without divergence.
- [ ] All 6 scenarios from `05_pybullet_simulation.md` execute without runtime errors.
- [ ] Logger records all required signals; CSV round-trip test passes.
- [ ] `run_all_scenarios.py` is idempotent (running twice produces identical results to within floating-point rounding).

---

## 7. Phase 5 — Validation, Tuning, and Analysis

**Goal**: Evaluate all scenarios against acceptance criteria; tune gains; produce plots
for documentation.

### Tasks

1. Run all 6 scenarios with nominal gains.
2. Compare metrics (Section 4 of `05_pybullet_simulation.md`) against pass criteria.
3. If any scenario fails, iterate on gain tuning (grid search on γ_T, ω_n_p, σ_T).
4. Generate final plots and update README with summary results.

### Acceptance Criteria

- [ ] Scenarios 1–6 all meet their pass criteria (Section 3 of `05_pybullet_simulation.md`).
- [ ] Adaptation convergence time for Scenario 4 < 5 s.
- [ ] No parameter bound violations in any scenario.
- [ ] Analysis notebook / script produces all required plots.

---

## 8. Phase 6 — Extensions (Post-Validation)

**Goal**: Extend the framework with higher-fidelity features.

| Extension | Documents updated | New module |
|---|---|---|
| Rotor drag correction | `02_differential_flatness.md` §7 | `flatness/drag_correction.py` |
| Slung-load payload | `05_pybullet_simulation.md` §2.4 | `sim/slung_load.py` |
| IMU + GPS state estimator | New `docs/07_state_estimation.md` | `estimation/state_estimator.py` |
| Nonlinear reference model | Update `03_mrac_robust.md` | `control/nonlinear_reference_model.py` |

---

## 9. Test Strategy Summary

| Phase | Test type | Framework |
|---|---|---|
| 0 | Manual doc review | N/A |
| 1 | Unit tests | `pytest` |
| 2 | Unit + property tests | `pytest` + `hypothesis` |
| 3 | Unit + integration (math-in-the-loop) | `pytest` |
| 4 | System tests (PyBullet) | `pytest` + PyBullet |
| 5 | Scenario validation | Custom scripts |
| 6 | Regression after each extension | GitHub Actions CI |

All tests are organised under `tests/` and run with:

```bash
python -m pytest tests/ -v
```

---

## 10. Dependency Management

```
# requirements.txt (planned)
pybullet>=3.2.5
numpy>=1.24
scipy>=1.11
matplotlib>=3.7
hypothesis>=6.0     # property-based testing (Phase 2+)
pyyaml>=6.0         # config loading
h5py>=3.8           # HDF5 logging (Phase 4)
```

No dependency will be added until the phase that requires it; a security advisory check
will be run before adding each new package.

---

## 11. Backward Compatibility with Current Code

The existing `PayloadAwareController` and `test_quadrotor_control.py` are **preserved
without modification** until Phase 3 is complete. Once the new `TranslationalMRAC`
passes all current tests (altitude + mass adaptation equivalence tests), the legacy class
may be deprecated but not deleted. This ensures no regression in the minimum viable
controller.
