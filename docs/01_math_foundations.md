# Mathematical Foundations

## 1. Notation Conventions

All documents in this project follow the conventions below. A symbol that appears in
more than one context always retains the same meaning.

### 1.1 Scalar, Vector, and Matrix Notation

| Style | Meaning | Example |
|---|---|---|
| Lower-case italic | Scalar | *m*, *g*, *t* |
| Lower-case bold | Column vector in R^n | **p**, **v**, **e** |
| Upper-case bold italic | Matrix | ***R***, ***J***, ***A*** |
| Hat accent | Unit vector | **ê**₁ |
| Dot accent | Time derivative | **ṗ** = d**p**/dt |
| Tilde | Skew-symmetric matrix from vector | **ω̃** = [**ω**]× |
| Hat over parameter | Estimated value | *m̂*, **θ̂** |
| Tilde over parameter | Estimation error | *m̃* = *m* − *m̂* |

### 1.2 Coordinate Frames

| Frame | Symbol | Origin | Axes |
|---|---|---|---|
| World (inertial) | W | Fixed point on ground | z_W points up; right-hand |
| Body | B | Centre of mass (CoM) of quadrotor | x_B points forward; z_B points up through rotor plane |

The orientation of B in W is described by the rotation matrix ***R*** ∈ SO(3), mapping
body-frame vectors to world-frame vectors:

```
v_W = R · v_B
```

### 1.3 Master Symbol Table

| Symbol | Units | Description |
|---|---|---|
| **p** = (x, y, z)ᵀ | m | CoM position in W |
| **v** = **ṗ** | m/s | CoM velocity in W |
| **a** = **v̇** | m/s² | CoM acceleration in W |
| ***R*** | — | Rotation matrix, B → W, ***R*** ∈ SO(3) |
| **Ω** = (Ω_x, Ω_y, Ω_z)ᵀ | rad/s | Angular velocity expressed in B (equivalently p, q, r) |
| **ω** = ***R*****Ω** | rad/s | Angular velocity expressed in W |
| Φ = (φ, θ, ψ)ᵀ | rad | Roll-pitch-yaw (ZYX Euler angles) |
| *m* | kg | Total mass (nominal + payload) |
| *m*₀ | kg | Nominal (bare) quadrotor mass |
| *m*_L | kg | Unknown payload mass |
| ***J*** | kg·m² | Inertia tensor in B (diagonal for symmetric quad) |
| *g* | m/s² | Gravitational acceleration (9.81) |
| *T* | N | Total collective thrust along z_B |
| **τ** = (τ_φ, τ_θ, τ_ψ)ᵀ | N·m | Body-frame torques |
| *k_T* | N·s² | Thrust coefficient (per rotor) |
| *k_Q* | N·m·s² | Reaction-torque coefficient (per rotor) |
| *l* | m | Arm length (motor to CoM) |
| ω_i | rad/s | Angular speed of rotor *i* (i = 1…4) |
| **e**_z | — | World z-axis unit vector (0, 0, 1)ᵀ |

---

## 2. Quadrotor Physical Model

### 2.1 Rotor Layout (+ configuration)

```
        x_B (forward)
         ↑
    4    |    1
     \   |   /
      ---+---
     /   |   \
    3    |    2
         → y_B (right)
```

Rotor numbering and spin directions (viewed from above):

| Rotor | Position | Spin |
|---|---|---|
| 1 | front-right | CCW |
| 2 | rear-right | CW |
| 3 | rear-left | CCW |
| 4 | front-left | CW |

### 2.2 Actuation Map

Each rotor produces thrust *f_i* = *k_T* ω_i² and a reaction torque *q_i* = ±*k_Q* ω_i²
(sign depends on spin direction). Collective thrust and body torques are:

```
T     =   k_T (ω₁² + ω₂² + ω₃² + ω₄²)
τ_φ   =   k_T · l · (−ω₁² + ω₂² + ω₃² − ω₄²)     [roll]
τ_θ   =   k_T · l · ( ω₁² − ω₂² + ω₃² − ω₄²)     [pitch]  (sign convention may vary)
τ_ψ   =   k_Q · (−ω₁² + ω₂² − ω₃² + ω₄²)          [yaw]
```

In matrix form, **u** = ***Γ*** **ω²** where **u** = (T, τ_φ, τ_θ, τ_ψ)ᵀ and

```
        ⎡ k_T    k_T    k_T    k_T  ⎤
        ⎢−k_T·l  k_T·l  k_T·l −k_T·l⎥
Γ  =   ⎢ k_T·l −k_T·l  k_T·l −k_T·l⎥
        ⎣−k_Q    k_Q   −k_Q    k_Q  ⎦
```

***Γ*** is invertible (assuming *l* ≠ 0, *k_T* ≠ 0, *k_Q* ≠ 0), so desired **u** maps
uniquely to desired squared rotor speeds **ω²** = ***Γ***⁻¹ **u**.

---

## 3. Equations of Motion

### 3.1 Translational Dynamics (Newton's 2nd Law in W)

```
m · a = m · p̈ = −m · g · e_z + T · R · e_z               (1)
```

where **R****e**_z is the world-frame thrust direction (third column of ***R***).

Equivalently:

```
p̈ = −g · e_z + (T/m) · R · e_z                            (2)
```

### 3.2 Rotational Dynamics (Euler's Equation in B)

```
J · Ω̇ = −Ω × (J · Ω) + τ                                  (3)
```

For a symmetric quadrotor (***J*** = diag(*J_xx*, *J_yy*, *J_zz*)):

```
J_xx · Ω̇_x  =  (J_yy − J_zz) · Ω_y · Ω_z  +  τ_φ
J_yy · Ω̇_y  =  (J_zz − J_xx) · Ω_x · Ω_z  +  τ_θ
J_zz · Ω̇_z  =  (J_xx − J_yy) · Ω_x · Ω_y  +  τ_ψ
```

where (Ω_x, Ω_y, Ω_z) are the roll, pitch, yaw angular rates in B (often denoted
(*p*, *q*, *r*) in flight-dynamics literature).

### 3.3 Kinematics: SO(3) Evolution

```
Ṙ = R · [Ω]×                                               (4)
```

where [**Ω**]× is the skew-symmetric cross-product matrix:

```
        ⎡   0   −Ω_z   Ω_y ⎤
[Ω]×  = ⎢  Ω_z   0    −Ω_x ⎥
        ⎣ −Ω_y  Ω_x    0   ⎦
```

### 3.4 Full State Vector

```
x = (p, v, R, Ω)  ∈  R³ × R³ × SO(3) × R³        (12 DOF)
```

Control inputs: **u** = (T, τ_φ, τ_θ, τ_ψ)ᵀ ∈ R⁴.

---

## 4. Payload Uncertainty Model

The payload is treated as a **point mass** rigidly attached at the CoM (conservative
approximation; slung-load dynamics are deferred to future work). The total mass is:

```
m = m₀ + m_L,   m_L ∈ [0, m_L_max]                        (5)
```

The inertia tensor shifts as:

```
J = J₀ + ΔJ(m_L)                                          (6)
```

For a symmetric load at the CoM, ***ΔJ*** ≈ **0** (ideal case). For an offset load the
parallel-axis theorem gives a non-zero ***ΔJ***; this is captured by the adaptive
parameter vector **θ** defined in `03_mrac_robust.md`.

The unknown parameter vector for the controller is:

```
θ = (1/m,  J_xx⁻¹,  J_yy⁻¹,  J_zz⁻¹)ᵀ ∈ R⁴               (7)
```

The nominal (known) parameter vector is **θ**₀ = (1/*m*₀, 1/*J*₀_xx, 1/*J*₀_yy, 1/*J*₀_zz*)ᵀ.

---

## 5. Assumptions

| # | Assumption | Justification / Relaxation path |
|---|---|---|
| A1 | Rigid body; no structural flexibility | Valid for commercial mini-quads; relaxed by adding first-mode vibration states. |
| A2 | Payload rigidly mounted at CoM | Simplifies inertia shift to scalar; relaxed in slung-load extension. |
| A3 | Rotor thrust/drag are algebraic functions of ω_i² | Neglects rotor flapping and induced-velocity dynamics. |
| A4 | Motor dynamics are first-order with fast time constant (τ_m ≪ τ_ctrl) | Allows motor dynamics to be absorbed into uncertainty bound. |
| A5 | All states are measurable (or can be reconstructed by a state estimator) | PyBullet provides full state; a real deployment requires an EKF / VIO pipeline. |
| A6 | External disturbances (wind) are bounded: ‖d‖ ≤ d_max | Required for robust MRAC stability guarantee. |
| A7 | Desired trajectory is at least four-times continuously differentiable (C⁴) | Needed for the flatness map to be smooth. |

---

## 6. Energy and Passivity Notes

Total mechanical energy:

```
E = ½ m ‖v‖² + m g z + ½ ΩᵀJΩ                             (8)
```

The system is not passive from (T, **τ**) to (**v**, **Ω**) due to the gravitational
potential and the cross-coupling **Ω** × (**J****Ω**). This motivates the energy-shaping
interpretation of the flatness feedforward, which pre-cancels the gravity term.

---

## 7. Key Identities Used Downstream

```
R ∈ SO(3):   Rᵀ R = I,   det(R) = +1                       (9)
[a×] b = a × b  (cross product)                             (10)
d/dt(Rᵀ v_W) = Rᵀ v̇_W − [Ω]× Rᵀ v_W                     (11)
```
