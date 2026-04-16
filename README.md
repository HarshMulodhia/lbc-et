# LBC Assignment 1 - MRAC Simulation

This repository contains a simple Python implementation of a Model Reference Adaptive Controller (MRAC) for the roll dynamics of a delta-wing aircraft. The script simulates baseline and robust adaptive cases (dead-zone and σ-mod) and saves comparison plots.

## Roll dynamics and reference model

The simulated roll dynamics regulated by the differential aileron input \( \delta_a \) are

$$
\dot{\phi} = p, \qquad
\dot{p} = \theta_1 \phi + \theta_2 p + (\theta_3 |\phi| + \theta_4 |p|) p + \theta_5 \phi^3 + \theta_6 \delta_a.
$$

The reference model tracked in the MRAC design is

$$
\frac{\phi_m}{\phi_{\text{cmd}}} = \frac{\omega_n^2}{s^2 + 2 \zeta \omega_n s + \omega_n^2}, \qquad \omega_n = 1~\text{rad/s}, \ \zeta = 0.7,
$$

with \( p_m = \dot{\phi}_m \).

## Requirements

- Python 3.9+
- numpy
- scipy
- matplotlib

Install dependencies (if needed):

```bash
pip install numpy scipy matplotlib
```

## How to run

From the repository root:

```bash
python main.py
```

The script will:
1. Run the baseline MRAC case and a higher-gain variant.
2. Add a bounded disturbance to demonstrate parameter drift.
3. Apply two robust adaptive modifications (dead-zone and σ-mod).
4. Save plots for each case under `plots/`:
   - Tracking error \( \phi - \phi_m \)
   - Parameter estimation error norm \( \lVert \hat{\theta} - \theta \rVert \)
   - Differential aileron command \( \delta_a \)

## Key files

- `main.py`: MRAC implementation and simulation runner.
- `ASSIGNMENT.md`: Markdown version of the original assignment PDF.
- `ell8101_26_assignment1.pdf`: Original assignment statement.

## Notes

- Simulation duration and adaptation gain can be adjusted via `MRAC` initialization (`gamma_val`, `T`, `dt`).
- Control effectiveness is safeguarded from crossing zero during adaptation to maintain stability in the simulation.
