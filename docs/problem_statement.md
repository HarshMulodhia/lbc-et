# Problem Statement: Quadrotor Control Under Payload Uncertainty

## Background and Motivation

Quadrotors are increasingly used for logistics, inspection, and aerial manipulation where the vehicle carries unknown or time-varying payloads.[cite:6] These payloads change the total mass and inertia, which directly affects thrust-to-acceleration mapping and rotational dynamics.[cite:3] Classical fixed-gain controllers tuned for a nominal vehicle often lose performance or even become unstable when the payload deviates significantly from the design point.[cite:3]

The project targets a heavy-duty quadrotor platform that must track smooth 3D trajectories while picking up and dropping payloads of up to roughly one-third of the nominal mass.[cite:7] The controller must remain stable and deliver bounded tracking errors despite uncertainty in mass and inertia and in the presence of bounded external disturbances (for example, wind or model mismatch).[cite:3]

## Formal Problem Description

We consider a rigid-body quadrotor with position \(\bm p \in \mathbb R^3\), velocity \(\bm v = \dot{\bm p}\), attitude \(\bm R \in SO(3)\), and body angular velocity \(\bm\Omega \in \mathbb R^3\).[cite:3] The control inputs are the collective thrust \(T \ge 0\) and body torques \(\bm\tau \in \mathbb R^3\).[cite:3] The 6-DOF dynamics including bounded disturbances are
\[
 m\ddot{\bm p} = -mg\bm e_z + T\bm R\bm e_z + \bm d_T,
\]
\[
 \bm J\dot{\bm\Omega} = -\bm\Omega\times(\bm J\bm\Omega) + \bm\tau + \bm d_R,
\]
\[
 \dot{\bm R} = \bm R[\bm\Omega]_\times,
\]
where \(m\) is the total mass, \(\bm J\) the inertia matrix, and \(\bm d_T, \bm d_R\) bounded disturbances.[cite:3]

An unknown payload modifies mass and inertia according to
\[
 m = m_0 + m_L, \qquad m_L \in [0, m_{L,\max}],
\]
\[
 \theta_T = \frac{1}{m}, \qquad \bm\theta_R = (J_{xx}^{-1}, J_{yy}^{-1}, J_{zz}^{-1})^\top,
\]
where \(m_0\) is the nominal airframe mass and \(m_L\) the unknown payload mass.[cite:3]
The controller does not know \(m_L\) or the exact inertia but maintains online estimates \(\hat\theta_T, \hat{\bm\theta}_R\).[cite:3]

### Tracking Objective

Given a sufficiently smooth reference trajectory for the flat outputs
\[
 \bm\sigma(t) = (x_d(t), y_d(t), z_d(t), \psi_d(t))^\top,
\]
with derivatives up to snap, the goal is to design a controller that ensures:

- **Position and yaw tracking:** the actual position and yaw follow \(\bm\sigma(t)\) with small bounded errors despite payload uncertainty and disturbances.[cite:3]
- **Attitude tracking:** the body attitude \(\bm R\) tracks a desired attitude \(\bm R_d(t)\) induced by the flatness map, with bounded geometric attitude and angular velocity errors.[cite:3]
- **Control feasibility:** commanded thrust and torques remain within actuator limits for all considered scenarios (hover, step, aggressive trajectories, and payload changes).[cite:7]

### Uncertainty and Disturbance Model

The uncertainty enters primarily through the inverse-mass and inverse-inertia parameters \(\theta_T, \bm\theta_R\).[cite:3] Additional bounded disturbances model unmodelled aerodynamics, rotor drag, and wind:

- Translational disturbance \(\bm d_T\): bounded in norm by a known constant, representing external forces such as wind gusts and coarse drag approximations.[cite:3]
- Rotational disturbance \(\bm d_R\): bounded in norm, representing unmodelled torques such as aerodynamic moments and payload-induced coupling.[cite:3]

The project assumes **perfect state feedback** (full knowledge of \(\bm p, \bm v, \bm R, \bm\Omega\)) for the core controller design; sensor noise models are deferred to later phases of the simulation work.[cite:7]

## Control Design Requirements

To solve the tracking problem under uncertainty, the controller must satisfy the following requirements:[cite:6]

- Exploit differential flatness of the quadrotor to construct dynamically feasible feedforward thrust and attitude commands from the flat outputs and their derivatives.[cite:3]
- Use model reference adaptive control (MRAC) to adapt inverse-mass and inverse-inertia parameters online so that the closed-loop behaviour follows chosen reference models for translation and rotation.[cite:3]
- Incorporate robust adaptive modifications (dead-zone, \(\sigma\)-modification, and projection) to keep parameter estimates bounded and prevent drift under disturbances and lack of persistent excitation.[cite:3]
- Achieve **uniformly ultimately bounded (UUB) tracking**: both tracking errors and parameter-estimation errors remain within computable bounds that shrink with disturbance magnitude.[cite:3]

## Simulation and Evaluation Goals

The project evaluates the controller in a high-fidelity simulation environment (PyBullet-based) using a matrix of scenarios: nominal hover, step responses, smooth figure-8 trajectories, sudden payload changes, and external wind disturbances.[cite:7]
For each scenario, metrics such as RMS and peak position error, attitude error, convergence of the mass and inertia estimates, and control effort are logged and analysed.[cite:7]

The ultimate goal is to demonstrate that the Flatness + MRAC + robust adaptation architecture can maintain accurate trajectory tracking and bounded parameter estimates across this scenario matrix, validating the theoretical Lyapunov-based guarantees in a realistic simulation setting.[cite:3][cite:7]
