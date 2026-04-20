# Robustness Analysis

## Adaptive and Robust Elements

The controller uses model reference adaptive control (MRAC) in both translational and rotational loops to compensate for uncertainty in inverse mass and inverse inertia.[cite:3][cite:5]
Pure gradient-based MRAC can suffer from parameter drift under bounded disturbances and lack of persistent excitation, so the project incorporates three robust modifications:

- **\(\sigma\)-modification:** leakage terms that pull parameter estimates toward zero to prevent unbounded growth.[cite:3]
- **Dead-zone modification:** freezes adaptation when errors are below a threshold, avoiding noise-driven parameter chattering.[cite:3]
- **Projection (clipping):** enforces hard bounds on parameter estimates to keep them within physically plausible ranges.[cite:3][cite:4]

These mechanisms are implemented in `TranslationalMRAC.compute` and `RotationalMRAC.compute` via conditional logic on the selected robust method and a scalar robustness parameter.[cite:4]

## Translational Loop Robustness

### Lyapunov Function

For the translational MRAC, a Lyapunov candidate is
\[
 V_T = \tfrac{1}{2} \bm x_T^\top \bm P_T \bm x_T + \tfrac{1}{2\gamma_T} \tilde\theta_T^2,
\]
where \(\bm x_T = (\bm e_p, \bm e_v)^\top\), \(\tilde\theta_T = \hat\theta_T - \theta_T\) is the parameter error, and \(\bm P_T\) solves
\[
 \bm A_{m,p}^\top \bm P_T + \bm P_T \bm A_{m,p} = -\bm Q_T,
\]
with \(\bm Q_T\) positive definite.[cite:5]

Under the ideal gradient adaptation law and in the absence of disturbances, the time derivative of \(V_T\) can be shown to satisfy
\[
 \dot V_T \le -\alpha_T \|\bm x_T\|^2,
\]
for some \(\alpha_T > 0\), implying asymptotic tracking of the reference model and convergence of \(\tilde\theta_T\) under persistent excitation.[cite:5]

### Effect of Robust Modifications

With bounded disturbances \(\bm d_T\) and robust modifications, the derivative of the Lyapunov function satisfies an inequality of the form
\[
 \dot V_T \le -\alpha_T V_T + \beta_T,
\]
where \(\beta_T\) depends on disturbance bounds and leakage terms.[cite:3][cite:5]
This yields **uniform ultimate boundedness (UUB)** of \(\bm x_T\) and \(\tilde\theta_T\): both converge to a ball whose radius grows with the disturbance magnitude and shrinks with more conservative adaptation gains and leakage parameters.[cite:5]

In implementation, the robustness parameter for the translational loop is

- Interpreted as a dead-zone threshold \(\varepsilon_T\) when `robust="deadzone"`:
  - if \(\|\bm x_T\| \le \varepsilon_T\), set \(\dot{\hat\theta}_T = 0\).[cite:4]
- Interpreted as a leakage weight \(\sigma_T\) when `robust="sigma"`:
  - subtract \(\sigma_T \gamma_T \hat\theta_T\) from \(\dot{\hat\theta}_T\).[cite:4]

Projection enforces bounds \([\theta_{T,\min}, \theta_{T,\max}]\) at every step via clipping, guaranteeing that the mass estimate remains within a physically meaningful interval.[cite:4]

## Rotational Loop Robustness

### Lyapunov Function

For the rotational MRAC, the analysis uses a composite Lyapunov candidate
\[
 V_R = k_R \Psi(\bm R_d, \bm R) + \tfrac{1}{2} \bm e_\Omega^\top \bm e_\Omega
 + \tfrac{1}{2} (\hat{\bm\theta}_R - \bm\theta_R)^\top \bm\Gamma_R^{-1} (\hat{\bm\theta}_R - \bm\theta_R),
\]
where \(\Psi(\bm R_d, \bm R)\) is a configuration error function on \(SO(3)\) satisfying quadratic bounds in \(\|\bm e_R\|\), and \(k_R > 0\) and \(\bm\Gamma_R\) are design constants.[cite:5]

Under the ideal adaptation law
\[
 \dot{\hat{\bm\theta}}_R = \bm\Gamma_R \, \bm\phi_R \odot \bm e_\Omega,
\]
and in the absence of disturbances, one can derive
\[
 \dot V_R \le -\alpha_R(\|\bm e_R\|^2 + \|\bm e_\Omega\|^2),
\]
with \(\alpha_R > 0\), implying asymptotic convergence of attitude and angular-velocity errors.[cite:5]

### Robust Modifications and Disturbances

With bounded rotational disturbances \(\bm d_R\) and robust terms in the adaptation law, the derivative of \(V_R\) satisfies
\[
 \dot V_R \le -\alpha_R V_R + \beta_R,
\]
leading again to UUB for \(\bm e_R, \bm e_\Omega\) and parameter errors.[cite:3][cite:5]

The rotational robustness parameter is used as

- Dead-zone threshold \(\varepsilon_R\) when `robust="deadzone"`:
  - if \(\|[\bm e_R; \bm e_\Omega]\| \le \varepsilon_R\), freeze \(\dot{\hat{\bm\theta}}_R\).[cite:4]
- Leakage coefficient \(\sigma_R\) when `robust="sigma"`:
  - subtract \(\sigma_R \bm\Gamma_R \hat{\bm\theta}_R\) from \(\dot{\hat{\bm\theta}}_R\).[cite:4]

Projection bounds \([\theta_{R,\min}, \theta_{R,\max}]\) ensure that estimated inverse inertias remain positive and within plausible ranges, preventing numerically ill-conditioned inertia matrices.[cite:4]

## Composite Stability and UUB Tracking

The overall system combines translational and rotational loops with a flatness-based feedforward layer.[cite:3][cite:6]
A composite Lyapunov function of the form
\[
 V = V_T + V_R,
\]
can be constructed, and under standard cascade assumptions (inner loop significantly faster than outer loop) and bounded disturbances, one obtains
\[
 \dot V \le -\alpha V + \beta,
\]
for some positive constants \(\alpha, \beta\).[cite:3][cite:5]
This inequality implies that all closed-loop signals (tracking errors and parameter-estimation errors) are uniformly ultimately bounded, with the ultimate bound shrinking as disturbance magnitudes decrease.[cite:5]

In the disturbance-free case with sufficient excitation of the regressors, the standard MRAC theory predicts convergence of the parameter estimates to their true values, so that the closed-loop behaviour exactly matches the chosen reference models.[cite:3]

## Scenario-Based Robustness Evaluation

The robustness properties are evaluated in simulation through a matrix of scenarios defined in the PyBullet simulation specification:[cite:7]

- **Nominal hover and step responses:** validate baseline tracking performance and settling behaviour without payload or wind.
- **Sudden payload addition and removal:** test mass adaptation when the payload changes stepwise; criteria include altitude drop, re-convergence time, and accuracy of the mass estimate.[cite:7]
- **Aggressive figure-8 trajectories:** examine tracking under high accelerations and rapid attitude changes, checking RMS errors and torque limits.[cite:7]
- **Wind-disturbance scenarios:** apply sinusoidal external forces to probe the effect of bounded disturbances on tracking errors and parameter estimates under different robust methods.[cite:7]

For each scenario, metrics such as RMS and peak position error, attitude error, parameter bound violations, and control effort are logged and compared across different robustness configurations (`none`, `deadzone`, `sigma`).[cite:7]
The expectation from the analysis is that robust MRAC variants exhibit bounded tracking errors and parameter estimates that remain within projection bounds, even in the presence of sizable disturbances and payload changes.[cite:3][cite:7]
