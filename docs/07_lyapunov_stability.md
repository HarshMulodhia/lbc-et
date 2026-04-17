# Lyapunov Stability Analysis

This document provides the complete, step-by-step Lyapunov stability analysis for the
Flatness + MRAC quadrotor control system. It covers:

1. The translational (outer) loop under ideal MRAC.
2. The translational loop with σ-modification and bounded disturbances (UUB proof).
3. The rotational (inner) loop using the geometric Lyapunov approach on SO(3).
4. The rotational loop with MRAC adaptation.
5. The combined closed-loop system.
6. Residual set characterisation.
7. Parameter convergence under persistent excitation.

All notation follows `01_math_foundations.md`. Equation numbers continue the (L*) series
to avoid collision with (M*) numbers used in `03_mrac_robust.md`.

---

## 1. Preliminaries

### 1.1 Lyapunov Stability Definitions (Reminder)

Let ẋ = f(x, t) with equilibrium x* = 0.

| Property | Condition |
|---|---|
| **Stable (Lyapunov)** | ∃ V > 0 such that V̇ ≤ 0 along trajectories |
| **Asymptotically stable** | Stable AND V̇ < 0 (strictly) for x ≠ 0 |
| **Uniformly ultimately bounded (UUB)** | ∃ compact set Ω, ∃ T < ∞ such that x(t) ∈ Ω for all t ≥ T |
| **Exponentially stable** | ‖x(t)‖ ≤ k ‖x(0)‖ e^{−αt} for some k, α > 0 |

For MRAC with bounded disturbances the achievable result is UUB (Section 3).
Exponential convergence requires persistent excitation (Section 7).

### 1.2 Key Lemma: Lyapunov Equation

Since ***A***_m_p is Hurwitz, for any ***Q***_T > 0 there exists a unique ***P***_T > 0
satisfying:

```
A_m_pᵀ P_T + P_T A_m_p = −Q_T                                (L1)
```

This is the **algebraic Lyapunov equation**. Its solution bounds:

```
λ_min(P_T) ‖x‖² ≤ xᵀ P_T x ≤ λ_max(P_T) ‖x‖²              (L2)
```

An identical statement holds for the rotational loop with subscript R.

---

## 2. Translational Loop — Ideal MRAC (No Disturbances)

### 2.1 System in Error Coordinates

Augmented state: **x**_T = (**e**_p, **ė**_p)ᵀ ∈ R⁶. From (M8) with d_T = 0:

```
ẋ_T = A_m_p x_T + B_m_p θ̃_T φ_T                             (L3)
```

where:
* ***A***_m_p = [[0, I]; [−***K***_P_p, −***K***_D_p]] is Hurwitz.
* ***B***_m_p = [[0]; [***I***₃]] ∈ R^{6×3} (thrust acts on acceleration sub-state).
* θ̃_T = θ_T − θ̂_T is the scalar inverse-mass estimation error.
* **φ**_T = T_cmd ***R*** **e**_z ∈ R³ is the translational regressor (M7).

### 2.2 Lyapunov Function Candidate

```
V_T = ½ x_Tᵀ P_T x_T + 1/(2γ_T) θ̃_T²                       (L4)
```

**Positivity**: V_T > 0 for (x_T, θ̃_T) ≠ 0 since ***P***_T > 0 and γ_T > 0.

**Radially unbounded**: V_T → ∞ as ‖(x_T, θ̃_T)‖ → ∞.

### 2.3 Time Derivative Along Trajectories

```
V̇_T = ½ ẋ_Tᵀ P_T x_T + ½ x_Tᵀ P_T ẋ_T + 1/γ_T θ̃_T θ̃̇_T    (L5)
```

Substitute (L3):

```
V̇_T = ½ x_Tᵀ (A_m_pᵀ P_T + P_T A_m_p) x_T
     + x_Tᵀ P_T B_m_p θ̃_T φ_T
     + 1/γ_T θ̃_T θ̃̇_T                                         (L6)
```

Apply (L1):

```
V̇_T = −½ x_Tᵀ Q_T x_T
     + θ̃_T (φ_Tᵀ B_m_pᵀ P_T x_T)
     + 1/γ_T θ̃_T θ̃̇_T                                         (L7)
```

Since θ_T is constant, θ̃̇_T = −θ̂̇_T. Define the **scalar signal**:

```
ξ_T = φ_Tᵀ B_m_pᵀ P_T x_T   ∈ R                              (L8)
```

Equation (L7) becomes:

```
V̇_T = −½ x_Tᵀ Q_T x_T + θ̃_T ξ_T − 1/γ_T θ̃_T θ̂̇_T           (L9)
```

### 2.4 Cancellation via the Adaptation Law

The ideal MRAC update law (M11) is:

```
θ̂̇_T = γ_T ξ_T                                               (L10)
```

Substituting into (L9):

```
V̇_T = −½ x_Tᵀ Q_T x_T + θ̃_T ξ_T − θ̃_T ξ_T
     = −½ x_Tᵀ Q_T x_T                                        (L11)
```

**The cross-terms cancel exactly.** This is the fundamental MRAC cancellation.

### 2.5 Stability Result (No Disturbances)

Since ***Q***_T > 0:

```
V̇_T = −½ x_Tᵀ Q_T x_T ≤ −½ λ_min(Q_T) ‖x_T‖² ≤ 0           (L12)
```

**Conclusion**: V_T is non-increasing. Therefore:
* **x**_T and θ̃_T are bounded for all time.
* **x**_T ∈ L₂ (square-integrable), because ∫₀^∞ ‖x_T‖² dt ≤ 2V_T(0)/λ_min(Q_T) < ∞.

Note: V̇_T = 0 is possible when **x**_T = 0 even if θ̃_T ≠ 0. Asymptotic convergence of
the tracking error requires an additional argument (Barbalat's Lemma, Section 2.6) or the
persistent excitation condition (Section 7).

### 2.6 Tracking Error Convergence via Barbalat's Lemma

**Barbalat's Lemma**: If f(t) is uniformly continuous and ∫₀^∞ f(t) dt < ∞, then
f(t) → 0 as t → ∞.

From (L12): ∫₀^∞ ‖x_T(t)‖² dt < ∞ (i.e., x_T ∈ L₂).

From (L3): ẋ_T is bounded (since x_T, θ̃_T, φ_T are bounded), so ‖x_T(t)‖² is uniformly
continuous.

By Barbalat's Lemma: ‖x_T(t)‖² → 0 as t → ∞, i.e., **e**_p(t) → 0 and **ė**_p(t) → 0.

**The tracking error converges to zero asymptotically under ideal MRAC (no disturbances).**

---

## 3. Translational Loop — Robust MRAC with σ-Modification and Disturbances

### 3.1 System with Disturbances

```
ẋ_T = A_m_p x_T + B_m_p (θ̃_T φ_T + d_T)                     (L13)
```

where ‖**d**_T(t)‖ ≤ d_T_max < ∞ for all t (Assumption A6).

### 3.2 Modified Lyapunov Derivative

Following the same steps as Section 2.3:

```
V̇_T = −½ x_Tᵀ Q_T x_T + θ̃_T ξ_T − 1/γ_T θ̃_T θ̂̇_T
     + x_Tᵀ P_T B_m_p d_T                                     (L14)
```

### 3.3 σ-Modification Update Law

The robust update law (M13)/(M18) is:

```
θ̂̇_T = γ_T (ξ_T − σ_T θ̂_T)                                  (L15)
```

Substituting into (L14):

```
V̇_T = −½ x_Tᵀ Q_T x_T
     + θ̃_T ξ_T − θ̃_T (ξ_T − σ_T θ̂_T)
     + x_Tᵀ P_T B_m_p d_T

     = −½ x_Tᵀ Q_T x_T + σ_T θ̃_T θ̂_T + x_Tᵀ P_T B_m_p d_T  (L16)
```

### 3.4 Bounding the σ-Leakage Term

Write θ̂_T = θ_T − θ̃_T:

```
σ_T θ̃_T θ̂_T = σ_T θ̃_T (θ_T − θ̃_T) = σ_T θ̃_T θ_T − σ_T θ̃_T²  (L17)
```

Apply Young's inequality to the first term (ab ≤ a²/2 + b²/2):

```
σ_T |θ̃_T| |θ_T| ≤ σ_T/2 θ̃_T² + σ_T/2 θ_T²                  (L18)
```

Substituting back:

```
σ_T θ̃_T θ̂_T ≤ −σ_T/2 θ̃_T² + σ_T/2 θ_T_max²               (L19)
```

where θ_T_max = 1/m_min is the maximum possible inverse mass.

### 3.5 Bounding the Disturbance Term

```
|x_Tᵀ P_T B_m_p d_T| ≤ ‖P_T B_m_p‖ ‖x_T‖ d_T_max             (L20)
```

Apply Young's inequality: c₁ ab ≤ (c₁/4ε) a² + c₁ε b² for any ε > 0. Choose
ε = λ_min(Q_T) / (4 ‖P_T B_m_p‖²):

```
‖P_T B_m_p‖ ‖x_T‖ d_T_max
  ≤ λ_min(Q_T)/4 · ‖x_T‖²  +  ‖P_T B_m_p‖² d_T_max² / λ_min(Q_T)   (L21)
```

### 3.6 Combined Bound

Collecting (L16), (L19), and (L21):

```
V̇_T ≤ −½ λ_min(Q_T) ‖x_T‖²
      − σ_T/2 θ̃_T²
      + λ_min(Q_T)/4 · ‖x_T‖²
      + β_T                                                     (L22)
```

where the **disturbance + leakage constant** is:

```
β_T = σ_T/2 · θ_T_max² + ‖P_T B_m_p‖² d_T_max² / λ_min(Q_T)  (L23)
```

Simplify:

```
V̇_T ≤ −¼ λ_min(Q_T) ‖x_T‖² − σ_T/2 θ̃_T² + β_T               (L24)
```

Express the negative definite part in terms of V_T using (L2):

```
¼ λ_min(Q_T) ‖x_T‖² ≥ ¼ λ_min(Q_T)/λ_max(P_T) · (½ x_Tᵀ P_T x_T)
```

```
σ_T/2 θ̃_T² = σ_T γ_T/2 · 1/(2γ_T) · 2θ̃_T² ≥ σ_T γ_T · 1/(2γ_T) θ̃_T²
```

Define the decay rate:

```
α_T = min( λ_min(Q_T) / (2 λ_max(P_T)),   σ_T γ_T )  > 0       (L25)
```

Then:

```
V̇_T ≤ −α_T V_T + β_T                                           (L26)
```

### 3.7 Uniformly Ultimately Bounded (UUB) Proof

Equation (L26) is a scalar differential inequality. By the comparison lemma:

```
V_T(t) ≤ (V_T(0) − β_T/α_T) e^{−α_T t} + β_T/α_T            (L27)
```

**Conclusions**:

1. **V_T is bounded**: V_T(t) ≤ max(V_T(0), β_T/α_T) for all t ≥ 0.
2. **Exponential convergence to a ball**: V_T(t) ≤ β_T/α_T + ε for all t ≥ T(ε), where:

```
T(ε) = (1/α_T) ln((V_T(0) − β_T/α_T) / ε)                    (L28)
```

3. **UUB residual set**: All trajectories enter and remain in:

```
Ω_T = { (x_T, θ̃_T) : V_T ≤ β_T/α_T }                         (L29)
```

4. **Tracking error bound**:

```
lim sup_{t→∞} ‖e_p(t)‖ ≤ sqrt( 2β_T / (α_T λ_min(P_T)) )    (L30)
```

which is proportional to d_T_max (disturbance) and σ_T (leakage), as stated
informally in (M20) of `03_mrac_robust.md`.

### 3.8 Projection Operator Compatibility

The projection operator (M16) satisfies the **key inequality**:

```
θ̃_T [Proj(θ̂_T, τ) − τ] ≤ 0   for all τ ∈ R                  (L31)
```

(Lavretsky & Wise, Lemma 11.1). This means adding the projection can only make V̇_T
*smaller*, so inequality (L26) remains valid with projection applied. Furthermore,
projection guarantees θ̂_T ∈ Θ_T at all times, which upper-bounds θ_T_max in (L23)
and tightens the residual set estimate.

---

## 4. Rotational Loop — Geometric Lyapunov Analysis

### 4.1 Attitude Error Function

The standard quadratic Lyapunov function does not apply directly to SO(3) because
SO(3) is not a vector space. Instead, use the **geodesic attitude error function**:

```
Ψ(R_d, R) = ½ tr(I − R_dᵀ R)                                  (L32)
```

**Properties**:

```
0 ≤ Ψ ≤ 1   (equals 0 iff R = R_d;  equals 1 iff R and R_d are antipodal)
```

The level set Ψ < 1 is an open neighbourhood of R_d on SO(3); the analysis is valid
within this neighbourhood.

The time derivative of Ψ along the attitude kinematics Ṙ = R [Ω]× is:

```
dΨ/dt = ½ tr(−R_dᵀ Ṙ) = ½ tr(−R_dᵀ R [Ω]×)
       = ½ tr(−(R_dᵀ R − Rᵀ R_d) [Ω]×)

       = e_Rᵀ e_Ω                                               (L33)
```

where **e**_R = ½(***R***_dᵀ ***R*** − ***R***ᵀ ***R***_d)^∨ (geometric attitude error,
eq. M3) and **e**_Ω = **Ω** − ***R***ᵀ ***R***_d **Ω**_d (angular rate error, eq. M4).

### 4.2 Lyapunov Function for the Rotational Loop

```
V_R = k_R Ψ(R_d, R) + ½ e_Ωᵀ e_Ω + 1/(2) tr(Θ̃_Rᵀ Γ_R⁻¹ Θ̃_R)  (L34)
```

where:
* k_R > 0 is a weight on the attitude error.
* Θ̃_R = Θ_R − Θ̂_R is the 3×3 inertia parameter estimation error matrix.
* ***Γ***_R > 0 is the adaptation rate matrix.

**Positivity**: V_R > 0 for (Ψ, **e**_Ω, **Θ̃**_R) ≠ 0 in the region Ψ < 1.

### 4.3 Angular Rate Error Dynamics

From Euler's equation (3) and the definition of **e**_Ω:

```
ė_Ω = Ω̇ − d/dt(Rᵀ R_d Ω_d)                                   (L35)
```

Expanding Ω̇ using the torque control law:

```
J Ω̇ = −Ω × (JΩ) + τ_cmd                                       (L36)
```

The control law is designed as (see `03_mrac_robust.md` §2):

```
τ_cmd = τ_ff + Δτ_fb
      = Ĵ (dΩ_d/dt) + Ω × (ĴΩ) − K_D_R e_Ω − K_P_R e_R       (L37)
```

where **Ĵ** = diag(***Θ̂***_R)⁻¹ are the estimated inertia values.

Substituting into (L36) and writing ***J*** = ***Ĵ*** + ***J̃*** (true = estimated + error):

```
J ė_Ω = −Ω × (JΩ) + Ĵ (dΩ_d/dt) + Ω × (ĴΩ)
        − K_D_R e_Ω − K_P_R e_R + J (d/dt)(Rᵀ R_d Ω_d)  terms  (L38)
```

After cancellations, in the linear-in-parameters form with regressor **φ**_R:

```
ė_Ω = −K_D_R e_Ω − K_P_R e_R + J⁻¹ Θ̃_R φ_R + d_R            (L39)
```

where **Θ̃**_R **φ**_R captures the inertia estimation error terms and **d**_R represents
residual disturbances.

### 4.4 Time Derivative of V_R

```
V̇_R = k_R e_Rᵀ e_Ω
     + e_Ωᵀ ė_Ω
     + tr(Θ̃_Rᵀ Γ_R⁻¹ Θ̃̇_R)                                   (L40)
```

Using (L33) for the first term and (L39) for ė_Ω:

```
V̇_R = k_R e_Rᵀ e_Ω
     + e_Ωᵀ (−K_D_R e_Ω − K_P_R e_R + J⁻¹ Θ̃_R φ_R + d_R)
     + tr(Θ̃_Rᵀ Γ_R⁻¹ Θ̃̇_R)                                   (L41)
```

Collecting terms:

```
V̇_R = −e_Ωᵀ K_D_R e_Ω
     + (k_R − 1) e_Rᵀ e_Ω
     − e_Ωᵀ K_P_R e_R
     + e_Ωᵀ J⁻¹ Θ̃_R φ_R
     + e_Ωᵀ d_R
     + tr(Θ̃_Rᵀ Γ_R⁻¹ Θ̃̇_R)                                   (L42)
```

Choose **k_R = 1** (standard choice that eliminates the cross-coupling term):

```
V̇_R = −e_Ωᵀ K_D_R e_Ω − e_Ωᵀ K_P_R e_R
     + e_Ωᵀ J⁻¹ Θ̃_R φ_R + e_Ωᵀ d_R
     + tr(Θ̃_Rᵀ Γ_R⁻¹ Θ̃̇_R)                                   (L43)
```

### 4.5 Rotational Adaptation Law and Cancellation

Define the rotational regressor signal:

```
Ξ_R = J⁻¹ φ_R e_Ωᵀ   ∈ R^{3×3}                               (L44)
```

The ideal adaptation law (M12) is:

```
Θ̂̇_R = Γ_R Ξ_R   ⟹   Θ̃̇_R = −Θ̂̇_R = −Γ_R Ξ_R               (L45)
```

The adaptation cross-term:

```
e_Ωᵀ J⁻¹ Θ̃_R φ_R + tr(Θ̃_Rᵀ Γ_R⁻¹ Θ̃̇_R)
= tr(Θ̃_Rᵀ Ξ_Rᵀ) + tr(Θ̃_Rᵀ Γ_R⁻¹ (−Γ_R Ξ_R))
= tr(Θ̃_Rᵀ Ξ_Rᵀ) − tr(Θ̃_Rᵀ Ξ_R)
= 0   (since tr(Aᵀ) = tr(A))                                   (L46)
```

**The rotational adaptation cross-terms cancel identically.**

### 4.6 Rotational Stability Result (No Disturbances)

With d_R = 0 and the adaptation law (L45):

```
V̇_R = −e_Ωᵀ K_D_R e_Ω − e_Ωᵀ K_P_R e_R                      (L47)
```

This is **not** immediately sign-definite in (e_R, e_Ω) because of the cross term.
To check definiteness, form the augmented vector **z**_R = (**e**_R, **e**_Ω)ᵀ and write:

```
V̇_R ≤ −z_Rᵀ M_R z_R                                           (L48)
```

where:

```
M_R = ½ ⎡   0         K_P_R ⎤  +  ⎡ 0       0    ⎤
         ⎣K_P_Rᵀ     2K_D_R ⎦     ⎣ 0   K_D_R    ⎦

     = ½ ⎡     0       K_P_R ⎤
         ⎣ K_P_R    2K_D_R  ⎦
```

***M***_R is positive definite if and only if both **K_D_R** and
**K_D_R − ¼ K_P_R K_D_R⁻¹ K_P_R** are positive definite (Schur complement condition).
For diagonal gains this simplifies to:

```
k_D_R_i > k_P_R_i² / (4 k_D_R_i)   →   k_D_R_i > k_P_R_i / 2   for each axis i   (L49)
```

**Condition (L49) is the gain design requirement for rotational stability.**

Under (L49), V̇_R ≤ −λ_min(***M***_R) ‖**z**_R‖² ≤ 0, so **e**_R and **e**_Ω are
bounded and converge to zero by Barbalat's Lemma (same argument as Section 2.6).

### 4.7 Rotational Loop UUB (With σ-Modification and Disturbances)

Adding σ-modification Θ̂̇_R = Γ_R (Ξ_R − σ_R Θ̂_R) and following identical steps
to Section 3 (replacing scalars with trace-inner-products):

```
V̇_R ≤ −α_R V_R + β_R                                          (L50)
```

where:

```
α_R = min( 2λ_min(M_R) / λ_max(I + Γ_R⁻¹),   σ_R )  > 0
β_R = σ_R/2 · ‖Θ_R_max‖_F² + ‖d_R‖_max² / (2 λ_min(K_D_R))  (L51)
```

(‖·‖_F is the Frobenius norm.) By the same comparison-lemma argument as (L27), all
rotational signals are UUB with residual set V_R ≤ β_R/α_R.

---

## 5. Combined Closed-Loop Stability

### 5.1 Combined Lyapunov Function

Define the total Lyapunov function as the sum:

```
V = V_T + V_R
  = ½ x_Tᵀ P_T x_T  +  k_R Ψ(R_d, R)  +  ½ e_Ωᵀ e_Ω
  + 1/(2γ_T) θ̃_T²  +  ½ tr(Θ̃_Rᵀ Γ_R⁻¹ Θ̃_R)                 (L52)
```

**Positivity**: V > 0 for (x_T, e_Ω, Ψ, θ̃_T, Θ̃_R) ≠ 0 (in the region Ψ < 1).

### 5.2 Time Derivative

Because the translational and rotational loops are coupled only through the desired
attitude ***R***_d (which is computed from the flatness map, not from closed-loop
states), the cross-loop terms do not appear in V̇:

```
V̇ = V̇_T + V̇_R
   ≤ −α_T V_T + β_T − α_R V_R + β_R
   ≤ −α V + β                                                  (L53)
```

where α = min(α_T, α_R) > 0 and β = β_T + β_R.

### 5.3 Closed-Loop UUB Theorem

**Theorem** (Formal statement):

Consider the quadrotor system (eq. 1–4 in `01_math_foundations.md`) under Assumptions
A1–A7, with the control law (L37), flatness feedforward (F7–F13 in
`02_differential_flatness.md`), and the combined robust adaptation law (M18). Assume:

* ***A***_m_p is Hurwitz (gain condition on ***K***_P_p, ***K***_D_p).
* Gain condition (L49) holds (rotational stability condition).
* Disturbances are bounded: ‖**d**_T‖ ≤ d_T_max, ‖**d**_R‖ ≤ d_R_max.
* Initial attitude error satisfies Ψ(***R***_d(0), ***R***(0)) < 1.

Then:

1. **All closed-loop signals are uniformly ultimately bounded (UUB)**:

```
‖x_T(t)‖, ‖e_Ω(t)‖, |θ̃_T(t)|, ‖Θ̃_R(t)‖_F ≤ c_∞ < ∞   ∀t ≥ 0   (L54)
```

2. **Exponential convergence to the residual set**: V(t) satisfies:

```
V(t) ≤ (V(0) − β/α) e^{−αt} + β/α                            (L55)
```

3. **Tracking error ultimate bound**:

```
lim sup_{t→∞} ‖e_p(t)‖ ≤ Δ_p(d_T_max, σ_T)
lim sup_{t→∞} ‖e_R(t)‖ ≤ Δ_R(d_R_max, σ_R)                  (L56)
```

where Δ_p → 0 and Δ_R → 0 as d_T_max → 0 and σ_T → 0.

4. **Parameter estimates remain in the projection set**:

```
θ̂_T(t) ∈ Θ_T,   Θ̂_R(t) ∈ Θ_R   ∀t ≥ 0                      (L57)
```

---

## 6. Residual Set Characterisation

The ultimate bound on the tracking error depends on the design parameters as follows.

### 6.1 Translational Residual

From (L30):

```
Δ_p = sqrt( 2β_T / (α_T λ_min(P_T)) )

    = sqrt( 2(σ_T θ_T_max²/2 + ‖P_T B_m_p‖² d_T_max²/λ_min(Q_T)) /
            (min(λ_min(Q_T)/(2λ_max(P_T)), σ_T γ_T) · λ_min(P_T)) )   (L58)
```

**Design trade-off**:
* Increasing σ_T → reduces drift risk → increases Δ_p (steady-state error).
* Increasing γ_T → faster adaptation → larger α_T → smaller Δ_p.
* Increasing ***K***_P_p, ***K***_D_p → larger ***Q***_T → smaller Δ_p, but higher
  control effort.

### 6.2 Rotational Residual

```
Δ_R = sqrt( 2β_R / (α_R · k_R) )                              (L59)
```

The same trade-offs apply with σ_R, γ_R, ***K***_P_R, ***K***_D_R.

### 6.3 Minimising the Residual Set

The residual set shrinks as:
* Disturbance bounds d_T_max, d_R_max → 0 (cleaner environment).
* σ-leakage gains σ_T, σ_R → 0 (but this risks parameter drift without projection).
* Adaptation gains γ_T, γ_R → ∞ (but this can cause numerical issues and excite noise).
* Bandwidth gains are increased within actuator saturation limits.

The **projection operator** enforces physical bounds on the estimates without introducing
leakage, offering a better trade-off than σ-modification alone when parameter bounds are
known tightly.

---

## 7. Persistent Excitation and Parameter Convergence

### 7.1 Definition of Persistent Excitation

The regressor **φ**_T(t) is **persistently exciting (PE)** if there exist T, α_PE > 0:

```
∫_t^{t+T} φ_T(τ) φ_Tᵀ(τ) dτ ≥ α_PE I   ∀t ≥ 0              (L60)
```

Intuitively, the regressor must not collapse to a lower-dimensional subspace over any
time window of length T.

### 7.2 Exponential Parameter Convergence Under PE

**Theorem** (PE → exponential convergence, Narendra & Annaswamy 1989, Thm 4.1):

If the ideal adaptation law (L10) is used (no disturbances, no σ-modification) and
**φ**_T is PE with constants T, α_PE, then:

```
|θ̃_T(t)|² ≤ c · |θ̃_T(0)|² · e^{−α_PE_eff t}                 (L61)
```

for some constants c > 0, α_PE_eff > 0 (which depend on T, α_PE, γ_T, and the
eigenvalues of ***P***_T).

### 7.3 Excitation from Trajectory Design

For the quadrotor, the translational regressor is **φ**_T = T_cmd ***R*** **e**_z. This
vector traces a path in R³ as the vehicle manoeuvres. PE is guaranteed when:
* The desired trajectory contains sufficient 3-D motion (not just constant-altitude
  hover).
* The yaw angle ψ_d varies (rotates **R** **e**_z in the horizontal plane).
* A minimum-snap figure-8 or helix trajectory provides PE in all three axes.

For hover at constant attitude, **φ**_T is a constant vector (not PE), so only bounded
tracking (not parameter convergence) is guaranteed. This is why Scenario 4 in
`05_pybullet_simulation.md` checks adaptation during flight rather than pure hover.

### 7.4 Combined PE + σ-Modification

When both PE holds and σ-modification is active, the parameter estimate satisfies:

```
|θ̃_T(t)| ≤ c₁ e^{−α_eff t} |θ̃_T(0)| + c₂ σ_T              (L62)
```

The first term decays exponentially (PE effect); the second is the irreducible leakage
bias. Setting σ_T = 0 after the estimates have converged (time-varying σ) eliminates
the bias while retaining drift protection during the transient.

---

## 8. Summary of Stability Properties

| Property | Condition | Result |
|---|---|---|
| Boundedness (x_T, θ̃_T) | Ideal MRAC, d = 0 | Lyapunov non-increasing (L12) |
| Tracking error → 0 | Ideal MRAC, d = 0 | Barbalat's Lemma |
| UUB tracking + parameters | σ-mod + projection, d ≤ d_max | Exponential convergence to Ω_T (L27) |
| Attitude stability | Gain cond. (L49) + d_R = 0 | V̇_R ≤ 0 (L47), Barbalat |
| Combined UUB | Both loops, d ≤ d_max | V̇ ≤ −αV + β (L53) |
| Parameter convergence | PE + d = 0 | Exponential (L61) |
| Physical parameter bounds | Projection operator | Always enforced (L57) |

### Gain Design Summary

For the stability conditions to hold simultaneously:

1. Choose ***K***_P_p, ***K***_D_p so that ***A***_m_p is Hurwitz (e.g., critically
   damped poles at −ω_n_p).
2. Solve the Lyapunov equation (L1) for ***P***_T given a choice of ***Q***_T = ***I*** (or
   scaled identity).
3. Choose ***K***_P_R, ***K***_D_R satisfying condition (L49): k_D_R_i > k_P_R_i / 2
   for each axis.
4. Choose γ_T, γ_R large enough for fast adaptation but small enough to avoid numerical
   oscillation.
5. Choose σ_T, σ_R ∈ (0.01, 0.1) based on expected disturbance level.
6. Verify the residual bound (L58)–(L59) is within acceptable tracking tolerance.

---

## 9. Relationship to the Geometric Approach (Lee et al. 2010)

The rotational analysis in Section 4 follows the *geometric* approach of Lee, Leok, and
McClamroch (2010), which works directly on SO(3) without Euler-angle singularities. The
key differences from a linearised attitude Lyapunov analysis are:

* The error function Ψ replaces a quadratic term ‖Φ − Φ_d‖² and is globally defined on
  SO(3) except at antipodal configurations.
* The cross-term cancellation (L46) relies on the trace inner product on SO(3), which
  has no direct Euclidean analogue.
* The almost-global stability result (valid for Ψ < 1, i.e., attitude error < 180°)
  is the best achievable on SO(3) without hybrid switching (Bhat & Bernstein 2000).

---

## 10. References

1. K. S. Narendra and A. M. Annaswamy, *Stable Adaptive Systems*, Prentice-Hall, 1989.
   (Chapters 3–4: stability theory, PE condition.)
2. P. A. Ioannou and J. Sun, *Robust Adaptive Control*, Prentice-Hall, 1996.
   (Chapter 4: σ-modification and UUB proofs.)
3. E. Lavretsky and K. A. Wise, *Robust and Adaptive Control*, Springer, 2013.
   (Chapter 11: projection operator; Chapter 9: Barbalat's Lemma.)
4. T. Lee, M. Leok, and N. H. McClamroch, "Geometric Tracking Control of a Quadrotor
   UAV on SE(3)," *IEEE CDC* 2010. (Geometric Lyapunov function on SO(3).)
5. S. P. Bhat and D. S. Bernstein, "A topological obstruction to continuous global
   stabilization of rotational motion and the unwinding phenomenon," *Systems & Control
   Letters*, 39(1), 2000. (Impossibility of globally smooth stabilisation on SO(3).)
6. H. K. Khalil, *Nonlinear Systems*, 3rd ed., Prentice-Hall, 2002.
   (Chapter 4: Lyapunov stability; Chapter 9: input-to-state stability and UUB.)
