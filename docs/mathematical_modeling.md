# Mathematical Modeling

## Rigid-Body Quadrotor Model

The project models the quadrotor as a rigid body with 6-DOF dynamics on the configuration space \(SE(3) = SO(3) \times \mathbb R^3\).[cite:3] The state variables are

- Position \(\bm p = (x, y, z)^\top \in \mathbb R^3\) in the world frame.[cite:3]
- Velocity \(\bm v = \dot{\bm p} \in \mathbb R^3\).[cite:3]
- Attitude \(\bm R \in SO(3)\), a rotation matrix mapping body-frame vectors to world-frame vectors.[cite:3]
- Body angular velocity \(\bm\Omega = (\Omega_x, \Omega_y, \Omega_z)^\top \in \mathbb R^3\).[cite:3]

The inputs are the collective thrust \(T \ge 0\) and body torques \(\bm\tau = (\tau_\phi, \tau_\theta, \tau_\psi)^\top\).[cite:3]
The translational and rotational dynamics including disturbances are
\[
 m\ddot{\bm p} = -mg\bm e_z + T\bm R\bm e_z + \bm d_T,
\]
\[
 \bm J\dot{\bm\Omega} = -\bm\Omega\times(\bm J\bm\Omega) + \bm\tau + \bm d_R,
\]
\[
 \dot{\bm R} = \bm R[\bm\Omega]_\times,
\]
where \(m\) is the total mass, \(\bm J\) the inertia matrix, and \(\bm d_T, \bm d_R\) bounded disturbances representing unmodelled forces and torques.[cite:3]
The skew-symmetric matrix associated with \(\bm\Omega\) is
\[
[\bm\Omega]_\times =
\begin{bmatrix}
0 & -\Omega_z & \Omega_y \\
\Omega_z & 0 & -\Omega_x \\
-\Omega_y & \Omega_x & 0
\end{bmatrix}.
\]

## Actuator and Mixer Model

Each rotor produces thrust \(f_i = k_T \omega_i^2\), where \(\omega_i\) is the rotor speed and \(k_T\) a thrust coefficient.[cite:3]
Stacking \(\omega_i^2\) into \(\bm\omega^2 = (\omega_1^2, \omega_2^2, \omega_3^2, \omega_4^2)^\top\), the mapping from rotor thrusts to total thrust and torques is
\[
 \bm u = (T, \tau_\phi, \tau_\theta, \tau_\psi)^\top = \bm\Gamma \, \bm\omega^2,
\]
with mixer matrix
\[
 \bm\Gamma =
 \begin{bmatrix}
 k_T & k_T & k_T & k_T \\
 -k_T l & k_T l & k_T l & -k_T l \\
 k_T l & -k_T l & k_T l & -k_T l \\
 -k_Q & k_Q & -k_Q & k_Q
 \end{bmatrix},
\]
where \(l\) is the arm length and \(k_Q\) the torque coefficient.[cite:3]
This algebraic map is used in the simulation to convert desired \(T, \bm\tau\) into rotor speeds subject to saturation.[cite:7]

## Uncertainty Parameterisation

Unknown payload modifies the mass and inertia of the system:[cite:3]
\[
 m = m_0 + m_L, \qquad m_L \in [0, m_{L,\max}],
\]
where \(m_0\) is the nominal airframe mass and \(m_L\) the unknown payload mass.
Rather than adapting \(m\) and \(\bm J\) directly, the controller works with inverse parameters
\[
 \theta_T = \frac{1}{m}, \qquad \bm\theta_R = (J_{xx}^{-1}, J_{yy}^{-1}, J_{zz}^{-1})^\top.
\]
These parameters enter linearly in the control laws and are the objects of adaptation: the controller maintains estimates \(\hat\theta_T\) and \(\hat{\bm\theta}_R\).[cite:3]

## Differential Flatness Structure

The quadrotor is differentially flat with respect to the outputs
\[
 \bm\sigma = (x, y, z, \psi)^\top,
\]
where \(x, y, z\) are position coordinates and \(\psi\) is yaw.[cite:3]
Given \(\bm\sigma(t)\) and its derivatives up to snap (fourth derivative of position), all states and inputs can be expressed algebraically.

Given desired position derivatives \(\bm p_d, \dot{\bm p}_d, \ddot{\bm p}_d\) and yaw \(\psi_d\), the flatness map constructs a desired thrust direction and attitude:[cite:3]
\[
 \bm t_d = \ddot{\bm p}_d + g\bm e_z, \qquad T_{ff} = m \|\bm t_d\|, \qquad \hat{\bm z}_{B,d} = \frac{\bm t_d}{\|\bm t_d\|}.
\]
A heading vector in the world frame is defined as
\[
 \hat{\bm h}_d = (\cos \psi_d, \sin \psi_d, 0)^\top.
\]
From these, orthonormal body axes are constructed:
\[
 \hat{\bm y}_{B,d} = \frac{\hat{\bm z}_{B,d} \times \hat{\bm h}_d}{\|\hat{\bm z}_{B,d} \times \hat{\bm h}_d\|}, \qquad
 \hat{\bm x}_{B,d} = \hat{\bm y}_{B,d} \times \hat{\bm z}_{B,d},
\]
\[
 \bm R_d = [\hat{\bm x}_{B,d} \; \hat{\bm y}_{B,d} \; \hat{\bm z}_{B,d}] \in SO(3).
\]
Desired angular rates and accelerations are obtained from
\[
 [\bm\Omega_d]_\times = \bm R_d^\top \dot{\bm R}_d, \qquad
 [\dot{\bm\Omega}_d]_\times = \bm R_d^\top \ddot{\bm R}_d - [\bm\Omega_d]_\times^2,
\]
which are implemented numerically using finite differences of \(\bm R_d(t)\).[cite:3]

## State and Error Definitions

For the translational loop, the project defines position and velocity tracking errors as
\[
 \bm e_p = \bm p - \bm p_d, \qquad \bm e_v = \bm v - \dot{\bm p}_d,
\]
and stacks them into a 6-dimensional error state \(\bm x_T = (\bm e_p, \bm e_v)^\top\).[cite:3]

For the rotational loop, geometric attitude and angular velocity errors are used:[cite:3]
\[
 \bm e_R = \frac{1}{2}(\bm R_d^\top \bm R - \bm R^\top \bm R_d)^\vee, \qquad
 \bm e_\Omega = \bm\Omega - \bm R^\top \bm R_d \bm\Omega_d.
\]
The map \((\cdot)^\vee\) is the inverse of the hat operator taking a skew-symmetric matrix in \(\mathfrak{so}(3)\) to a vector in \(\mathbb R^3\).[cite:4]

These error variables are the foundation for the MRAC design and Lyapunov analysis documented in the controller and stability documents.[cite:5]

## Discrete-Time Simulation Formulation

The continuous-time model is integrated in discrete time with a fixed step \(\Delta t\).[cite:3] At each step, given current state, control commands, and disturbances, the simulator updates
\[
 \bm p_{k+1} = \bm p_k + \Delta t\, \bm v_k,
\]
\[
 \bm v_{k+1} = \bm v_k + \Delta t\,\big[-g\bm e_z + \theta_T T_{cmd} \bm R_k \bm e_z + \bm d_T\big],
\]
\[
 \bm\Omega_{k+1} = \bm\Omega_k + \Delta t\,\bm\theta_R \odot \big[-\bm\Omega_k \times (\bm J \bm\Omega_k) + \bm\tau_{cmd} + \bm d_R\big],
\]
\[
 \bm R_{k+1} = \operatorname{orthonormalize}\big(\bm R_k + \Delta t\, \bm R_k [\bm\Omega_k]_\times\big),
\]
where \(\odot\) denotes element-wise multiplication and \(\operatorname{orthonormalize}(\cdot)\) is implemented via SVD-based re-orthonormalisation to keep \(\bm R \in SO(3)\) numerically.[cite:3]

This mathematical model underpins the controller design, robustness analysis, and simulation studies carried out in the rest of the project.[cite:3][cite:7]
