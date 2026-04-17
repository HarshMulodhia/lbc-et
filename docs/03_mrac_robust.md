# Model Reference Adaptive Control with Robust Modifications

## 1. Motivation

The flatness map provides exact feedforward signals for a **known** mass and inertia tensor.
When the quadrotor carries an unknown payload the true parameter vector

```
θ_true = (1/m_true,  J_xx⁻¹,  J_yy⁻¹,  J_zz⁻¹)ᵀ
```

differs from the nominal **θ**₀, causing tracking errors that grow unboundedly under a
pure feedforward policy. MRAC closes this loop by:

1. Defining a **reference model** that specifies the *desired closed-loop behaviour*.
2. Measuring the **tracking error** between the reference model and the real plant.
3. Running a stable **adaptation law** that drives the parameter estimate towards the
   true value online.
4. Adding **robust modifications** to prevent parameter drift in the presence of
   disturbances and unmodelled dynamics.

---

## 2. Control Architecture Overview

MRAC is applied to both the outer (translational) and inner (rotational) loops independently.

```
            Trajectory planner
                   │
                   │ σ(t), dσ/dt, d²σ/dt², ...
                   ▼
           Differential Flatness Map
                   │
           T_ff, R_d, Ω_d, dΩ_d/dt
                   │
          ┌────────┴──────────┐
          │  Translational     │  Inner loop feeds back
          │  MRAC (Outer)      │  desired attitude R_d
          │  state: e_p, e_v   │
          │  adaptive: θ̂_T     │
          └────────┬──────────┘
                   │ T_cmd
                   │
          ┌────────┴──────────┐
          │  Rotational MRAC   │
          │  (Inner Loop)      │
          │  state: e_R, e_Ω   │
          │  adaptive: θ̂_R     │
          └────────┬──────────┘
                   │ τ_cmd
                   ▼
              Mixer (Γ⁻¹)
                   │ ω_i²
                   ▼
             PyBullet Plant
```

---

## 3. Reference Model

The reference model is chosen to be a **stable linear system** that represents the
*ideal closed-loop tracking dynamics* in the absence of uncertainty.

### 3.1 Translational Reference Model

Position error **e**_p = **p** − **p**_d. Desired closed-loop dynamics:

```
ë_p + K_D_p ė_p + K_P_p e_p = 0                              (M1)
```

where ***K***_P_p, ***K***_D_p ∈ R^{3×3} are positive-definite diagonal gain matrices
(chosen to give critically damped or slightly underdamped poles with bandwidth ω_n_p).

Equivalently, the reference model tracks the *ideal* closed-loop state trajectory:

```
ẋ_m_p = A_m_p x_m_p + B_m_p r_p                             (M2)
```

with state **x**_m_p = (**e**_p, **ė**_p)ᵀ, system matrix

```
A_m_p = ⎡  0        I   ⎤
         ⎣ −K_P_p  −K_D_p⎦
```

and ***B***_m_p encoding the feedforward reference. All eigenvalues of ***A***_m_p lie
strictly in the open left-half plane; ***A***_m_p is Hurwitz.

### 3.2 Rotational Reference Model

Attitude error on SO(3): the *geometric* error is defined as

```
e_R = ½ (R_dᵀ R − Rᵀ R_d)^∨                                 (M3)
```

where (·)^∨ denotes the *vee* map (inverse of the skew-symmetric embedding).

Angular-rate error:

```
e_Ω = Ω − Rᵀ R_d Ω_d                                        (M4)
```

Desired closed-loop rotational dynamics (analogue of M1):

```
ė_Ω + K_D_R e_Ω + K_P_R e_R = 0                             (M5)
```

with positive-definite diagonal ***K***_P_R, ***K***_D_R ∈ R^{3×3}.

---

## 4. Plant Model in Error Coordinates

### 4.1 Translational Loop

Substituting the control input T_cmd = T_ff + ΔT into the translational dynamics:

```
ë_p = a_d − p̈
    = a_d − [−g e_z + (T_cmd/m) R e_z]
    = [θ_T − θ̂_T] (T_cmd R e_z) + disturbance terms         (M6)
```

where θ_T = 1/m is the true inverse-mass and θ̂_T is its estimate.

Defining the **translational regressor**:

```
φ_T(T_cmd, R) = T_cmd · R · e_z ∈ R³                         (M7)
```

the tracking error dynamics become:

```
ë_p = −K_D_p ė_p − K_P_p e_p + θ̃_T φ_T + d_T              (M8)
```

where θ̃_T = θ_T − θ̂_T is the parameter estimation error and **d**_T represents
bounded external disturbances and unmodelled dynamics.

### 4.2 Rotational Loop

Similarly, from Euler's equation (3) in `01_math_foundations.md`:

```
J Ω̇ = −Ω × (JΩ) + τ_cmd
```

Introducing the parameter estimates θ̂_R = (Ĵ_xx⁻¹, Ĵ_yy⁻¹, Ĵ_zz⁻¹)ᵀ and the
**rotational regressor**:

```
φ_R(τ_cmd, Ω) ∈ R³   (entries depend on current Ω and τ_cmd)
```

the rotational error dynamics take the same linear-in-the-parameters form:

```
ė_Ω = −K_D_R e_Ω − K_P_R e_R + Θ̃_R φ_R + d_R              (M9)
```

where **Θ̃**_R is the 3×3 matrix of rotational parameter errors.

---

## 5. Adaptive Control Laws

### 5.1 Translational Adaptive Update (Pure MRAC)

Choose the **Lyapunov function candidate**:

```
V_T = ½ x_Tᵀ P_T x_T + (1/2γ_T) θ̃_T²                      (M10)
```

where **x**_T = (**e**_p, **ė**_p)ᵀ, ***P***_T is the solution to the Lyapunov
equation ***A***_m_pᵀ ***P***_T + ***P***_T ***A***_m_p = −***Q***_T (***Q***_T > 0),
and γ_T > 0 is the adaptation gain.

Computing V̇_T along system trajectories and requiring V̇_T ≤ 0 yields the gradient
descent update law:

```
dθ̂_T/dt = γ_T · φ_Tᵀ B_m_pᵀ P_T x_T                        (M11)
```

where ***B***_m_p is the input matrix of the reference model (M2).

### 5.2 Rotational Adaptive Update

Analogously, define V_R and derive:

```
dΘ̂_R/dt = Γ_R · Ξ_R                                        (M12)
```

with ***Γ***_R a 3×3 positive-definite adaptation rate matrix and
Ξ_R = J⁻¹ φ_R e_Ωᵀ (defined in `07_lyapunov_stability.md`, eq. L44).

---

## 6. Robust Modifications

Pure MRAC (Section 5) guarantees parameter convergence only when the *persistent
excitation* (PE) condition holds AND disturbances are zero. Neither is guaranteed in
practice. The following robust modifications ensure **bounded parameter estimates** even
with non-PE inputs and bounded disturbances.

### 6.1 σ-Modification (Ioannou & Sun, 1996)

Add a damping term to the adaptation law:

```
dθ̂_T/dt = γ_T [φ_Tᵀ B_m_pᵀ P_T x_T  −  σ_T θ̂_T]          (M13)
```

The σ-term −σ_T **θ̂**_T acts as a "leakage" that pulls the estimate back towards zero
when the regressor is small. It prevents parameter *drift* (unbounded growth of **θ̂**_T
in the presence of disturbances) at the cost of a small *steady-state parameter error*.

**Design choice**: σ_T is typically chosen as σ_T = σ_T0 · ‖**θ̂**_T‖ (*modified
σ-modification*) which reduces leakage near the nominal value.

### 6.2 Projection Operator

Enforce known physical bounds on the parameter estimates:

```
θ_T ∈ Θ_T = [θ_T_min, θ_T_max]                              (M14)
```

For the translational loop this translates to:

```
θ_T_min = 1 / m_max,   θ_T_max = 1 / m_min                  (M15)
```

The **projection operator** Proj(·) modifies the adaptation law to keep **θ̂**_T inside
the convex set Θ_T:

```
dθ̂_T/dt = Proj(θ̂_T,  γ_T φ_Tᵀ B_m_pᵀ P_T x_T)             (M16)
```

where:

```
Proj(θ̂, τ) = τ           if  θ̂ ∈ interior(Θ_T)
             τ − ∇f·τ/‖∇f‖² · ∇f   if  θ̂ on boundary of Θ_T and τ·∇f > 0
```

(f is the boundary function; see Lavretsky & Wise Ch. 11 for the smooth version.)

**Properties of projection**:
* Guarantees θ̂_T ∈ Θ_T at all times (physical plausibility).
* Preserves the Lyapunov stability proof (V̇_T ≤ 0 still holds).
* Does not introduce parameter drift.

### 6.3 Deadzone Modification (Optional)

When the tracking error is below a threshold ε_dz (noise level), freeze adaptation:

```
dθ̂_T/dt = 0   if  ‖x_T‖ ≤ ε_dz                             (M17)
```

This prevents over-adaptation to sensor noise without affecting performance in the
large-error regime.

### 6.4 Combined Robust Update Law

The recommended implementation combines σ-modification and projection:

```
dθ̂_T/dt = Proj(θ̂_T,  γ_T [φ_Tᵀ B_m_pᵀ P_T x_T − σ_T θ̂_T])     (M18)
```

The same structure applies to the rotational loop with subscript R replacing T.

---

## 7. Stability Analysis

The complete step-by-step Lyapunov derivation (including all intermediate bounding steps,
the geometric rotational analysis on SO(3), the UUB proof, residual set characterisation,
and persistent-excitation convergence) is provided in
[`07_lyapunov_stability.md`](07_lyapunov_stability.md).
The key results are summarised here for reference.

### 7.1 Lyapunov Function (Combined)

The total Lyapunov function candidate is (eq. L52):

```
V = V_T + V_R
  = ½ x_Tᵀ P_T x_T  +  k_R Ψ(R_d, R)  +  ½ e_Ωᵀ e_Ω
  + 1/(2γ_T) θ̃_T²  +  ½ tr(Θ̃_Rᵀ Γ_R⁻¹ Θ̃_R)                 (M19)
```

where:
* ***P***_T > 0 solves the algebraic Lyapunov equation A_m_pᵀ P_T + P_T A_m_p = −Q_T.
* Ψ(R_d, R) = ½ tr(I − R_dᵀ R) is the geodesic attitude error function on SO(3).
* **x**_T = (**e**_p, **ė**_p)ᵀ is the augmented translational error state.
* θ̃_T = θ_T − θ̂_T and **Θ̃**_R = **Θ**_R − **Θ̂**_R are the parameter estimation errors.

V is positive definite and radially unbounded in (x_T, e_Ω, Ψ, θ̃_T, Θ̃_R) for Ψ < 1.

### 7.2 V̇ Under Ideal MRAC (No Disturbances)

The adaptation cross-terms cancel exactly via the gradient descent update law
(eqs. L9–L11 for translation; L43–L46 for rotation):

```
V̇_T = −½ x_Tᵀ Q_T x_T ≤ 0                                   (M21)
V̇_R = −e_Ωᵀ K_D_R e_Ω − e_Ωᵀ K_P_R e_R ≤ 0   (if gain cond. L49 holds)
```

Asymptotic convergence of both tracking errors to zero follows from Barbalat's Lemma.

### 7.3 V̇ Under σ-Modification and Bounded Disturbances

With the robust update law (M18) and bounded disturbances ‖d‖ ≤ d_max, the combined
derivative satisfies (eq. L53):

```
V̇ ≤ −α V + β                                                  (M22)
```

where α = min(α_T, α_R) > 0 and β = β_T + β_R depend on disturbance bounds and
σ-leakage constants (defined explicitly in `07_lyapunov_stability.md` eqs. L25, L51).

### 7.4 Stability Result

**Theorem** (formal statement in `07_lyapunov_stability.md` §5.3): Under Assumptions
A1–A7, with the robust update law (M18), projection (M16), Hurwitz ***A***_m_p, and
gain condition (L49), and assuming bounded disturbances ‖**d**_T‖ ≤ d_T_max,
‖**d**_R‖ ≤ d_R_max:

1. All closed-loop signals remain **uniformly ultimately bounded (UUB)**: every trajectory
   enters the compact residual set Ω = {V ≤ β/α} in finite time.
2. The tracking errors satisfy (eq. L56):

```
lim sup_{t→∞} ‖e_p(t)‖ ≤ Δ_p(d_T_max, σ_T)
lim sup_{t→∞} ‖e_R(t)‖ ≤ Δ_R(d_R_max, σ_R)                  (M20)
```

   where Δ_p, Δ_R → 0 as disturbances and σ-leakage → 0.

3. Parameter estimates remain in the projection sets: θ̂_T ∈ Θ_T and Θ̂_R ∈ Θ_R at all
   times (guaranteed by the projection operator).

4. If disturbances vanish AND the **persistent excitation** condition holds, the parameter
   estimates converge to their true values exponentially (eq. L61).

---

## 8. Parameter Tuning Guidelines

| Parameter | Effect | Tuning guideline |
|---|---|---|
| ω_n_p (outer bandwidth) | Tracking speed vs. actuator saturation | Start at 2–4 rad/s; increase until T_cmd saturates |
| ω_n_R (inner bandwidth) | Attitude tracking speed | Set 5–10× outer bandwidth for time-scale separation |
| γ_T (translational adapt. gain) | Speed of mass estimation | Start at 1.0; increase until oscillation, then back off |
| γ_R (rotational adapt. gain) | Speed of inertia estimation | Start at 0.5; similar procedure |
| σ_T (σ-modification gain) | Robustness vs. steady-state error | σ_T ≈ 0.01–0.1 is typical |
| m_min, m_max (projection bounds) | Physical plausibility | m_min = 0.8 m₀, m_max = m₀ + m_L_max |

---

## 9. Comparison with Current Implementation

| Aspect | Current (`PayloadAwareController`) | Target (MRAC) |
|---|---|---|
| DOF | 1-D altitude only | 6-DOF (position + attitude) |
| Stability guarantee | Heuristic PD, no proof | UUB via Lyapunov theorem |
| Disturbance handling | None | σ-modification + projection |
| Trajectory tracking | Altitude setpoint only | Smooth 3-D trajectory + yaw |
| Parameter estimates | Scalar mass only | Full 4-vector (mass + 3 inertia) |

---

## 10. References

1. K. S. Narendra and A. M. Annaswamy, *Stable Adaptive Systems*, Prentice-Hall, 1989.
2. P. A. Ioannou and J. Sun, *Robust Adaptive Control*, Prentice-Hall, 1996.
3. E. Lavretsky and K. A. Wise, *Robust and Adaptive Control*, Springer, 2013.
4. T. Lee, M. Leok, and N. H. McClamroch, "Geometric Tracking Control of a Quadrotor
   UAV on SE(3)," *IEEE CDC* 2010.
5. Z. T. Dydek, A. M. Annaswamy, and E. Lavretsky, "Adaptive Control of Quadrotor
   UAVs: A Design Trade Study," *IEEE TCST* 2013.
