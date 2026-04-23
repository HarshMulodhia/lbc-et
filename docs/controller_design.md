# Controller Design

## Cascaded Architecture

The project implements a cascaded controller with an outer translational loop and an inner rotational loop, both using model reference adaptive control (MRAC) around a differential-flatness-based feedforward manifold.[cite:3][cite:6]
The flatness map produces feedforward thrust and attitude $(T_{ff},  R_d, \Omega_d, \dot{\Omega}_d)$, while the MRAC loops generate corrective components to track chosen reference models in translation and rotation.[cite:3]

The architecture is

- Trajectory planner produces flat outputs $\sigma(t) = (x_d, y_d, z_d, \psi_d)^\top$and derivatives.[cite:6]
- Flatness map computes $T_{ff},  R_d, \Omega_d, \dot{\Omega}_d$.[cite:3]
- Translational MRAC produces a thrust command $T_{cmd}$from position/velocity errors and adapts the inverse-mass $\hat\theta_T = 1/\hat m$.[cite:4]
- Rotational MRAC produces a torque command $\tau_{cmd}$from attitude/rate errors and adapts inverse-inertia estimates $\hat{\theta}_R$.[cite:4]

## Translational MRAC (Outer Loop)

### Reference Model

The outer loop treats the commanded specific force as the control input and defines position and velocity errors
$$
  e_p =  p -  p_d, \qquad  e_v =  v - \dot{ p}_d,
$$
with error state $x_T = ( e_p,  e_v)^\top \in \mathbb R^6$.[cite:3]
A second-order reference model is specified by
$$
 \dot{ x}_{m,p} =  A_{m,p}  x_{m,p} +  B_{m,p}  r_p,
$$
where, for each axis, the scalar model has natural frequency $\omega_n$and damping ratio $\zeta$.[cite:4]
In the implementation, $A_{m,p}$is constructed as a block-diagonal matrix of three identical 2-by-2 second-order blocks and $B_{m,p}$stacks zero and identity blocks to match the double-integrator structure.[cite:4]
The feedback gains are chosen as
$$
  K_{P,p} = \omega_n^2  I_3, \qquad  K_{D,p} = 2\zeta \omega_n  I_3.
$$

### Control Law

The feedback acceleration command is
$$
  a_{fb} = - K_{P,p}  e_p -  K_{D,p}  e_v,
$$
and the commanded specific force is
$$
  t_{cmd} = \ddot{ p}_d +  a_{fb} + g  e_z.
$$
To convert this into a thrust magnitude, the controller uses the adaptive inverse-mass estimate $\hat\theta_T$:
$$
 T_{cmd} = \frac{\| t_{cmd}\|}{\max(\hat\theta_T, \theta_{T,\min})}.
$$
This ensures that the commanded thrust respects a lower bound on $\hat\theta_T$to avoid excessive thrust when the mass estimate is poor.[cite:4]

### Adaptation Law

The adaptation objective is to make the translational error $x_T$follow the reference-model dynamics despite uncertainty in $\theta_T = 1/m$.[cite:3][cite:5]
A Lyapunov function of the form
$$
 V_T = \tfrac{1}{2}  x_T^\top  P_T  x_T + \tfrac{1}{2\gamma_T} \tilde\theta_T^2
$$
is used, where $P_T$solves the Lyapunov equation
$$
  A_{m,p}^\top  P_T +  P_T  A_{m,p} = - Q_T,
$$
for a chosen positive-definite $Q_T$.[cite:5]

The adaptation law uses the regressor
$$
 \phi_T = T_{cmd}  R  e_z,
$$
and the signal
$$
 \psi_T =  B_{m,p}^\top  P_T  x_T.
$$
The ideal gradient-adaptation law is
$$
 \dot{\hat\theta}_T = \gamma_T \, \phi_T^\top \psi_T,
$$
with gain $\gamma_T > 0$.[cite:3]
In the code, this is implemented as

- assemble $x_T$from $e_p,  e_v$,
- compute $\psi_T =  B_{m,p}^\top ( P_T  x_T)$,
- compute $\phi_T = T_{cmd}  R  e_z$,
- set $\dot{\hat\theta}_T = \gamma_T \phi_T^\top \psi_T$,
- update $\hat\theta_T$via Euler integration and projection.[cite:4]

## Rotational MRAC (Inner Loop)

### Geometric Error Definitions

The inner loop operates on $SO(3)$using geometric attitude and angular-velocity errors:[cite:3][cite:5]
$$
  e_R = \tfrac{1}{2}( R_d^\top  R -  R^\top  R_d)^\vee,
$$
$$
  e_\Omega = \Omega -  R^\top  R_d \Omega_d.
$$
These avoid singularities associated with Euler angles and provide a coordinate-free error representation suitable for Lyapunov analysis.[cite:5]

### Control Law

The rotational control law combines feedforward torque and geometric feedback.[cite:3][cite:4]
Let the estimated inertia matrix derived from the inverse-inertia estimates be
$$
 \hat{ J} = \operatorname{diag}(1/\hat\theta_{R,x}, 1/\hat\theta_{R,y}, 1/\hat\theta_{R,z}).
$$
The feedforward torque is
$$
 \tau_{ff} = \hat{ J} \dot{\Omega}_d + \Omega_d \times (\hat{ J} \Omega_d),
$$
and the feedback torque is
$$
 \tau_{fb} = - K_R  e_R -  K_\Omega  e_\Omega,
$$
with diagonal gain matrices $K_R$and $K_\Omega$.[cite:4]
The total commanded torque is
$$
 \tau_{cmd} = \tau_{ff} + \tau_{fb}.
$$

### Adaptation Law

For diagonal inertia adaptation, the rotational MRAC uses the regressor
$$
 \phi_R = \tau_{cmd} - \Omega \times (\hat{ J} \Omega),
$$
and an element-wise adaptation law
$$
 \dot{\hat{\theta}}_R = \gamma_R \, \phi_R \odot  e_\Omega,
$$
where $\gamma_R > 0$is a diagonal adaptation gain matrix and $\odot$denotes element-wise multiplication.[cite:3][cite:4]
In the implementation, the estimates are clamped to lie within specified bounds $[\theta_{R,\min}, \theta_{R,\max}]$after integration.[cite:4]

## Differential Flatness Feedforward

The controller relies on a flatness-based feedforward layer to convert the flat-output trajectory into physically consistent desired thrust and attitude.[cite:3]
Given $p_d, \dot{ p}_d, \ddot{ p}_d$and $\psi_d$, the flatness map computes

- $t_d = \ddot{ p}_d + g  e_z$,
- $T_{ff} = m\| t_d\|$,
- $\hat{ z}_{B,d} =  t_d / \| t_d\|$,
- $\hat{ h}_d = (\cos \psi_d, \sin \psi_d, 0)^\top$,
- orthonormal body axes and $R_d$as described in the mathematical modeling document.[cite:3]

Desired angular rates $\Omega_d$and accelerations $\dot{\Omega}_d$are computed from finite differences of $R_d(t)$, providing consistent feedforward signals to the rotational MRAC.[cite:3]

The overall logic is that the flatness layer handles nominal geometry and dynamic feasibility, while the MRAC loops provide robustness to payload-induced parameter changes and disturbances.[cite:3][cite:6]

## Implementation Mapping

The controller design is implemented in the `src/controllers.py` module and related types:[cite:2][cite:4]

- `TranslationalMRAC` encapsulates the outer-loop MRAC, including reference-model construction, Lyapunov matrix computation, control law, and inverse-mass adaptation.[cite:4]
- `RotationalMRAC` encapsulates the inner-loop MRAC, including geometric error computation, feedforward and feedback torque computation, and inverse-inertia adaptation.[cite:4]
- The `VehicleState`, `FlatReference`, `FeedforwardSignals`, `ControlOutput`, and `AdaptiveState` data structures in `src/types.py` define the interfaces between the flatness layer, controllers, and plant integration.[cite:2]

These design choices ensure that the controller remains modular, with clear separation between the mathematical design (documented in `main.tex` and the math docs) and the implementation details in the codebase.[cite:3][cite:5]
