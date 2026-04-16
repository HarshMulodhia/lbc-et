# LBC Assignment 1 - Quadrotor Differential Flatness + MRAC

This repository now contains a single-file simulation (`main.py`) of a **6-DOF quadrotor** controller that combines:

1. **Differential flatness** feedforward from flat outputs \
   \(\sigma=(x,y,z,\psi)^\top\)
2. **MRAC** adaptation for payload-driven uncertainty in inverse mass and inverse inertia
3. **Robust adaptive modifications**: dead-zone and \(\sigma\)-modification, with projection bounds

## Implemented model

The simulation integrates the rigid-body dynamics:

\[
 m\ddot{\mathbf p}=-mg\mathbf e_z + T\mathbf R\mathbf e_z + d_T,
 \qquad
 \mathbf J\dot{\mathbf\Omega}=-\mathbf\Omega\times(\mathbf J\mathbf\Omega)+\tau+d_R,
 \qquad
 \dot{\mathbf R}=\mathbf R[\mathbf\Omega]_\times.
\]

Uncertain parameters adapted online:

- \(\theta_T = 1/m\)
- \(\theta_R = (J_{xx}^{-1},J_{yy}^{-1},J_{zz}^{-1})^\top\)

## Flatness feedforward

From \(\mathbf p_d,\dot{\mathbf p}_d,\ddot{\mathbf p}_d,\psi_d\):

\[
\mathbf t_d=\ddot{\mathbf p}_d+g\mathbf e_z,
\quad
T_{ff}=m\|\mathbf t_d\|,
\quad
\hat{\mathbf z}_{B,d}=\mathbf t_d/\|\mathbf t_d\|,
\]

with \(\mathbf R_d\) constructed from \(\hat{\mathbf z}_{B,d}\) and desired heading.

## MRAC + robust laws

- Translational and rotational tracking errors are computed each step.
- Adaptive updates use Lyapunov-style regressors from the docs (`docs/03_mrac_robust.md`, `main.tex`).
- Optional robust modifications:
  - `robust_method='deadzone'`
  - `robust_method='sigma'`

## Requirements

- Python 3.9+
- numpy
- scipy
- matplotlib

Install dependencies:

```bash
pip install numpy scipy matplotlib
```

## Run

From repository root:

```bash
python main.py
```

The script runs baseline and robust scenarios and writes PDF plots to `plots/`:

- `q1b_mrac.pdf`
- `q1c_gain_comparison.pdf`
- `q2a_drift.pdf`
- `q2c_deadzone.pdf`
- `q2c_sigma.pdf`
- `q2_comparison_disturbance.pdf`
- `q2d_deadzone_study.pdf`
- `q2d_sigma_study.pdf`
- `q2e_nodisturbance_comparison.pdf`

## Key files

- `main.py`: end-to-end flatness + MRAC simulation and plotting
- `main.tex`: in-depth mathematical methods and control logic
- `docs/`: supporting design, stability, and roadmap documentation
