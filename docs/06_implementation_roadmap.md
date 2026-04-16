# Implementation Roadmap

## 1. Current Status

The project now has a working single-file prototype in `main.py` implementing:

- Differential-flatness feedforward from flat outputs
- Translational and rotational MRAC structure
- Robust adaptive options (dead-zone and \(\sigma\)-modification)
- Projection-bounded parameter estimates
- Scenario sweeps and PDF plot outputs

`main.tex` and `README.md` are aligned to this implementation.

---

## 2. Completed Items

- [x] Core rigid-body simulation loop (position, velocity, attitude, angular rate)
- [x] Flat-output trajectory generation \((p_d, v_d, a_d, j_d, s_d, \psi_d, \dot\psi_d, \ddot\psi_d)\)
- [x] Flatness map to \((T_{ff}, R_d)\) with desired angular-rate extraction
- [x] MRAC-based translational adaptation for inverse mass
- [x] MRAC-style rotational adaptation for inverse inertia components
- [x] Robust adaptation toggles (`deadzone`, `sigma`) and projection bounds
- [x] Comparative plotting for baseline, disturbance, and robust parameter studies

---

## 3. Next Refactor Milestones (Modularisation)

### Phase A — Split `main.py` into modules

Target structure:

```
src/
  flatness/
  control/
  dynamics/
  utils/
```

Acceptance:

- Same numerical behavior as current `main.py` for fixed seed/settings.
- Public datatypes match `docs/04_integration_design.md` contracts.

### Phase B — Add test suite

Acceptance:

- Unit tests for flatness map, geometric error, projection, and adaptive updates.
- Regression test for end-to-end scenario outputs (key metrics bounded).

### Phase C — Integrate PyBullet plant

Acceptance:

- Replace internal plant integration with PyBullet adapter while preserving controller interface.
- Scenario matrix from `docs/05_pybullet_simulation.md` runs without runtime errors.

---

## 4. Validation Command (Current Prototype)

From repository root:

```bash
python main.py
```

Expected output: scenario logs in console and PDF plots in `plots/`.

---

## 5. Engineering Notes

- Keep notation consistent with `main.tex` and docs (`theta_T`, `theta_R`, `R_d`, `e_R`, `e_Ω`).
- Preserve robust bounds to prevent estimator drift under disturbance.
- Maintain numerical attitude orthonormalisation in integration.
