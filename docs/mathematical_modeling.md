# Mathematical Modeling

## Rigid-Body Quadrotor Model

The project models the quadrotor as a rigid body with 6-DOF dynamics on the configuration space $SE(3) = SO(3) \times \mathbb R^3$.[cite:3] The state variables are

- Position $p = (x, y, z)^\top \in \mathbb R^3$ in the world frame.[cite:3]
- Velocity $v = \dot{p} \in \mathbb R^3$.[cite:3]
- Attitude $R \in SO(3)$, a rotation matrix mapping body-frame vectors to world-frame vectors.[cite:3]
- Body angular velocity $\Omega = (\Omega_x, \Omega_y, \Omega_z)^\top \in \mathbb R^3$.[cite:3]

The inputs are the collective thrust $T \ge 0$ and body torques $\tau = (\tau_\phi, \tau_\theta, \tau_\psi)^\top$.[cite:3]
The translational and rotational dynamics including disturbances are
$$
 m\ddot{p} = -mge_z + TRe_z + d_T,
$$
$$
 J\dot{\Omega} = -\Omega\times(J\Omega) + \tau + d_R,
$$
$$
 \dot{R} = R[\Omega]_\times,
$$
where $m$ is the total mass, $J$ the inertia matrix, and $d_T, d_R$ bounded disturbances representing unmodelled forces and torques.[cite:3]
The skew-symmetric matrix associated with $\Omega$ is
$$
[\Omega]_\times =
\begin{bmatrix}
0 & -\Omega_z & \Omega_y \\
\Omega_z & 0 & -\Omega_x \\
-\Omega_y & \Omega_x & 0
\end{bmatrix}.
$$

## Actuator and Mixer Model

Each rotor produces thrust $f_i = k_T \omega_i^2$, where $\omega_i$ is the rotor speed and $k_T$ a thrust coefficient.[cite:3]
Stacking $\omega_i^2$ into $\omega^2 = (\omega_1^2, \omega_2^2, \omega_3^2, \omega_4^2)^\top$, the mapping from rotor thrusts to total thrust and torques is
$$
 u = (T, \tau_\phi, \tau_\theta, \tau_\psi)^\top = \Gamma \, \omega^2,
$$
with mixer matrix
$$
 \Gamma =
 \begin{bmatrix}
 k_T & k_T & k_T & k_T \\
 -k_T l & k_T l & k_T l & -k_T l \\
 k_T l & -k_T l & k_T l & -k_T l \\
 -k_Q & k_Q & -k_Q & k_Q
 \end{bmatrix},
$$
where $l$ is the arm length and $k_Q$ the torque coefficient.[cite:3]
This algebraic map is used in the simulation to convert desired $T, \tau$ into rotor speeds subject to saturation.[cite:7]

## Uncertainty Parameterisation

Unknown payload modifies the mass and inertia of the system:[cite:3]
$$
 m = m_0 + m_L, \qquad m_L \in [0, m_{L,\max}],
$$
where $m_0$ is the nominal airframe mass and $m_L$ the unknown payload mass.
Rather than adapting $m$ and $J$ directly, the controller works with inverse parameters
$$
 \theta_T = \frac{1}{m}, \qquad \theta_R = (J_{xx}^{-1}, J_{yy}^{-1}, J_{zz}^{-1})^\top.
$$
These parameters enter linearly in the control laws and are the objects of adaptation: the controller maintains estimates $\hat\theta_T$ and $\hat{\theta}_R$.[cite:3]

## Differential Flatness Structure

The quadrotor is differentially flat with respect to the outputs
$$
 \sigma = (x, y, z, \psi)^\top,
$$
where $x, y, z$ are position coordinates and $\psi$ is yaw.[cite:3]
Given $\sigma(t)$ and its derivatives up to snap (fourth derivative of position), all states and inputs can be expressed algebraically.

Given desired position derivatives $p_d, \dot{p}_d, \ddot{p}_d$ and yaw $\psi_d$, the flatness map constructs a desired thrust direction and attitude:[cite:3]
$$
 t_d = \ddot{p}_d + ge_z, \qquad T_{ff} = m \|t_d\|, \qquad \hat{z}_{B,d} = \frac{t_d}{\|t_d\|}.
$$
A heading vector in the world frame is defined as
$$
 \hat{h}_d = (\cos \psi_d, \sin \psi_d, 0)^\top.
$$
From these, orthonormal body axes are constructed:
$$
 \hat{y}_{B,d} = \frac{\hat{z}_{B,d} \times \hat{h}_d}{\|\hat{z}_{B,d} \times \hat{h}_d\|}, \qquad
 \hat{x}_{B,d} = \hat{y}_{B,d} \times \hat{z}_{B,d},
$$
$$
 R_d = [\hat{x}_{B,d} \; \hat{y}_{B,d} \; \hat{z}_{B,d}] \in SO(3).
$$
Desired angular rates and accelerations are obtained from
$$
 [\Omega_d]_\times = R_d^\top \dot{R}_d, \qquad
 [\dot{\Omega}_d]_\times = R_d^\top \ddot{R}_d - [\Omega_d]_\times^2,
$$
which are implemented numerically using finite differences of $R_d(t)$.[cite:3]

## State and Error Definitions

For the translational loop, the project defines position and velocity tracking errors as
$$
 e_p = p - p_d, \qquad e_v = v - \dot{p}_d,
$$
and stacks them into a 6-dimensional error state $x_T = (e_p, e_v)^\top$.[cite:3]

For the rotational loop, geometric attitude and angular velocity errors are used:[cite:3]
$$
 e_R = \frac{1}{2}(R_d^\top R - R^\top R_d)^\vee, \qquad
 e_\Omega = \Omega - R^\top R_d \Omega_d.
$$
The map $(\cdot)^\vee$ is the inverse of the hat operator taking a skew-symmetric matrix in $\mathfrak{so}(3)$ to a vector in $\mathbb R^3$.[cite:4]

These error variables are the foundation for the MRAC design and Lyapunov analysis documented in the controller and stability documents.[cite:5]

## Discrete-Time Simulation Formulation

The continuous-time model is integrated in discrete time with a fixed step $\Delta t$.[cite:3] At each step, given current state, control commands, and disturbances, the simulator updates
$$
 p_{k+1} = p_k + \Delta t\, v_k,
$$
$$
 v_{k+1} = v_k + \Delta t\,\big[-ge_z + \theta_T T_{cmd} R_k e_z + d_T\big],
$$
$$
 \Omega_{k+1} = \Omega_k + \Delta t\,\theta_R \odot \big[-\Omega_k \times (J \Omega_k) + \tau_{cmd} + d_R\big],
$$
$$
 R_{k+1} = \operatorname{orthonormalize}\big(R_k + \Delta t\, R_k [\Omega_k]_\times\big),
$$
where $\odot$ denotes element-wise multiplication and $\operatorname{orthonormalize}(\cdot)$ is implemented via SVD-based re-orthonormalisation to keep $R \in SO(3)$ numerically.[cite:3]

This mathematical model underpins the controller design, robustness analysis, and simulation studies carried out in the rest of the project.[cite:3][cite:7]
