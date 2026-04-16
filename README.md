# lbc-et

Project: **Control of quadrotor under payload uncertainty**

## Current Status

A minimal payload-robust altitude controller is available as the starting point:

- `PayloadAwareController` (`quadrotor_control.py`) — PD altitude tracking with
  online mass estimation to adapt to unknown payload changes.
- `test_quadrotor_control.py` — unit tests for hover behaviour, mass adaptation,
  and input validation.

Run tests:

```bash
python -m unittest -v
```

---

## Target Architecture

The project is evolving towards a full 6-DOF quadrotor control framework combining:

1. **Differential Flatness** — maps smooth position + yaw references directly to
   feedforward thrust, desired attitude, and angular-rate commands without integrating
   any ODE.
2. **Model Reference Adaptive Control (MRAC) with Robust Modifications** — tracks the
   flatness-derived reference while estimating unknown payload mass and inertia online,
   with σ-modification and projection operators for provably bounded parameter estimates.
3. **PyBullet Simulation** — closed-loop validation under nominal, payload-change, and
   disturbance scenarios.

---

## Documentation

All design documents live in the [`docs/`](docs/) folder:

| Document | Description |
|---|---|
| [`docs/00_overview.md`](docs/00_overview.md) | Project scope, architecture shift, document map, acceptance criteria |
| [`docs/01_math_foundations.md`](docs/01_math_foundations.md) | Notation, coordinate frames, 6-DOF dynamics, payload uncertainty model, assumptions |
| [`docs/02_differential_flatness.md`](docs/02_differential_flatness.md) | Flatness property, flat-output map (position/yaw → thrust/attitude/body-rates), feedforward derivation |
| [`docs/03_mrac_robust.md`](docs/03_mrac_robust.md) | Reference model, adaptive laws, σ-modification, projection operator, stability summary |
| [`docs/04_integration_design.md`](docs/04_integration_design.md) | Signal flow, module interfaces, data types, timing, initialisation sequence |
| [`docs/05_pybullet_simulation.md`](docs/05_pybullet_simulation.md) | Simulation objectives, model fidelity, 6-scenario test matrix, metrics, logging |
| [`docs/06_implementation_roadmap.md`](docs/06_implementation_roadmap.md) | Staged implementation plan (Phases 0–6), acceptance criteria per phase, test strategy |
| [`docs/07_lyapunov_stability.md`](docs/07_lyapunov_stability.md) | Full step-by-step Lyapunov analysis: translational loop, geometric rotational analysis (SO(3)), combined UUB theorem, residual set characterisation, persistent excitation convergence |

---

## Transition Path

```
Phase 0 (now) ── Documentation complete and reviewed
Phase 1       ── Core dynamics model layer (vehicle params, mixer, SO(3) utils)
Phase 2       ── Differential flatness map + minimum-snap trajectory planner
Phase 3       ── MRAC outer loop (translation) + inner loop (rotation)
Phase 4       ── PyBullet closed-loop simulation environment
Phase 5       ── Scenario validation and gain tuning
Phase 6       ── Extensions: rotor drag, slung load, state estimator
```

The existing `PayloadAwareController` is preserved without modification until Phase 3
introduces its full replacement (see `docs/06_implementation_roadmap.md` §11).

---

## References

1. D. Mellinger and V. Kumar, "Minimum snap trajectory generation and control for quadrotors," *ICRA 2011*.
2. M. Faessler, A. Franchi, and D. Scaramuzza, "Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag," *IEEE RA-L 2018*.
3. K. S. Narendra and A. M. Annaswamy, *Stable Adaptive Systems*, Prentice-Hall, 1989.
4. E. Lavretsky and K. A. Wise, *Robust and Adaptive Control*, Springer, 2013.
