# Differential Flatness of the Quadrotor

## 1. What Is Differential Flatness?

A system ẋ = f(x, u) is **differentially flat** if there exists an output **σ** (the *flat
output*) such that:

1. Every system state **x** and input **u** can be expressed as algebraic functions of
   **σ** and a finite number of its time derivatives — *without integrating any ODE*.
2. Conversely, any smooth trajectory of **σ** satisfying the required differentiability
   corresponds to a feasible state-input trajectory.

Flatness converts the hard "trajectory generation" problem (solving an ODE) into the easy
"curve generation" problem (picking a smooth curve in flat-output space).

---

## 2. Flat Output of the Quadrotor

For the quadrotor model defined in `01_math_foundations.md` (with Assumptions A1–A7),
the flat output is the 4-vector:

```
σ = (x, y, z, ψ)ᵀ   ∈   R³ × S¹                            (F1)
```

where (x, y, z) is the CoM position in W and ψ is the yaw angle.

**Claim**: Given σ(t) ∈ C⁴ (four times continuously differentiable), the full state
(**p**, **v**, ***R***, **Ω**) and collective thrust *T* can be recovered algebraically.

Body torques **τ** require one additional derivative (snap of position), i.e., σ ∈ C⁴ is
sufficient for open-loop feasibility.

---

## 3. Flat-Output Map: From σ to (x, u)

### 3.1 Step 0 — Position, velocity, acceleration (free from the definition)

```
p_d = (x_d, y_d, z_d)ᵀ                                      (F2)
v_d = dp_d/dt = ṗ_d                                          (F3)
a_d = dv_d/dt = p̈_d    (second derivative of position)       (F4)
j_d = da_d/dt = p⃛_d    (jerk)                               (F5)
s_d = dj_d/dt = p⃜_d    (snap)                               (F6)
```

### 3.2 Step 1 — Desired thrust magnitude and direction

From the translational dynamics equation (2) in `01_math_foundations.md`:

```
(T/m) · R · e_z = a_d + g · e_z  ≜  t_d                     (F7)
```

where **t**_d is the *desired specific force vector* (acceleration + gravity compensation).

Collective thrust:

```
T_ff = m · ‖t_d‖                                             (F8)
```

Desired thrust direction (z_B in W):

```
ẑ_B_d = t_d / ‖t_d‖                                         (F9)
```

**Singularity**: if **a**_d = −*g* **e**_z exactly (free-fall), ‖**t**_d‖ = 0 and
the thrust direction is undefined. This case must be excluded by trajectory design
(assumption A7 implicitly requires ‖**t**_d‖ > ε > 0).

### 3.3 Step 2 — Desired rotation matrix

The yaw angle ψ_d (from σ) defines the desired heading direction:

```
ĥ_d = (cos ψ_d, sin ψ_d, 0)ᵀ   (heading unit vector in W)  (F10)
```

Desired x_B and y_B axes are constructed to be orthonormal to ẑ_B_d while
respecting the heading:

```
ŷ_B_d = (ẑ_B_d × ĥ_d) / ‖ẑ_B_d × ĥ_d‖                    (F11)
x̂_B_d = ŷ_B_d × ẑ_B_d                                      (F12)
```

Desired rotation matrix (columns are the desired body axes in W):

```
R_d = [x̂_B_d | ŷ_B_d | ẑ_B_d]   ∈ SO(3)                   (F13)
```

### 3.4 Step 3 — Desired angular velocity Ω_d

Differentiating Ṙ = R[Ω]× (eq. 4 in foundations):

```
Ṙ_d = R_d · [Ω_d]×     →     [Ω_d]× = R_dᵀ · Ṙ_d           (F14)
```

To compute ***Ṙ***_d analytically, differentiate each column of ***R***_d with respect
to the flat outputs. Define the intermediate derivative:

```
ṫ_d = j_d   (jerk of position, third time-derivative of p_d)  (F15)
```

Then:

```
d/dt(ẑ_B_d) = (ṫ_d − (ẑ_B_d · ṫ_d) ẑ_B_d) / ‖t_d‖          (F16)
```

Differentiating (F11–F12) yields d(ŷ_B_d)/dt and d(x̂_B_d)/dt in closed form.
Collecting these into ***Ṙ***_d and applying (F14) gives **Ω**_d expressed in B.

### 3.5 Step 4 — Desired angular acceleration dΩ_d/dt

Differentiating (F14) once more:

```
[dΩ_d/dt]× = R_dᵀ · R̈_d − [Ω_d]×²                          (F17)
```

***R̈***_d requires the *snap* **s**_d of position. The expressions are algebraically
involved but straightforward to implement symbolically.

### 3.6 Summary of Feedforward Signals

| Signal | Expression | Requires up to |
|---|---|---|
| T_ff | m · ‖a_d + g e_z‖ | Acceleration (p̈) |
| R_d | [x̂_B_d | ŷ_B_d | ẑ_B_d] | Acceleration (p̈) + ψ_d |
| Ω_d | from Ṙ_d | Jerk (p⃛) + ψ̇_d |
| dΩ_d/dt | from R̈_d | Snap (p⃜) + ψ̈_d |

---

## 4. Trajectory Space Requirements

For the flatness map to produce bounded, smooth feedforward signals, the desired
trajectory must satisfy:

```
σ(t) ∈ C⁴[t₀, t_f]                                          (F18)
‖a_d(t) + g e_z‖ ≥ ε_T > 0  ∀ t ∈ [t₀, t_f]               (F19)  (non-free-fall)
```

Minimum-snap polynomial trajectories (degree ≥ 7 piecewise) automatically satisfy (F18).
Condition (F19) must be verified at the planning stage and can be enforced as a constraint
in the optimisation.

---

## 5. Feedforward + Feedback Decomposition

The MRAC controller (see `03_mrac_robust.md`) uses the feedforward signals as a *reference
trajectory* for the closed-loop system. The control law is decomposed as:

```
T_cmd   = T_ff   + ΔT_fb                                     (F20)
τ_cmd   = τ_ff   + Δτ_fb                                     (F21)
```

where:

```
τ_ff = J_hat · (dΩ_d/dt)  +  Ω_d × (J_hat · Ω_d)           (F22)
```

is the feedforward torque computed from estimated inertia ***Ĵ***, and **Δ**T_fb,
**Δτ**_fb are the adaptive feedback corrections computed by MRAC.

---

## 6. Geometric Interpretation

The differential flatness map has a clean geometric meaning:

1. The desired acceleration **a**_d + *g***e**_z *points along* the desired z_B axis —
   the quadrotor must tilt to aim its thrust vector at the desired acceleration.
2. The yaw constraint fixes the remaining rotational degree of freedom, defining the full
   ***R***_d uniquely (up to the singularity in F19).
3. The jerk (time-rate-of-change of acceleration) drives the required *tilting rate*
   (angular velocity **Ω**_d); fast jerk demands fast attitude changes.
4. Snap drives the required *tilting acceleration* (**dΩ**_d/dt), linking trajectory
   aggressiveness directly to the torque demand.

---

## 7. Flatness Under Rotor Drag (Extended Model)

Faessler et al. (2018) show that the addition of translational drag terms
(*−k_D* **v**) preserves flatness, with a modified thrust direction:

```
ẑ_B_d  (drag) = (t_d − k_D v_d / m) / ‖t_d − k_D v_d / m‖  (F23)
```

This extension is recommended for hover-to-agile-flight scenarios where aerodynamic drag
is non-negligible. Implementation of (F23) is planned for Phase 3 (see
`06_implementation_roadmap.md`).

---

## 8. References

1. D. Mellinger and V. Kumar, "Minimum snap trajectory generation and control for
   quadrotors," *ICRA 2011*.
2. M. Faessler, A. Franchi, and D. Scaramuzza, "Differential Flatness of Quadrotor
   Dynamics Subject to Rotor Drag," *IEEE RA-L*, vol. 3, no. 2, 2018.
3. R. M. Murray, M. Rathinam, and W. Slotine, "Differential Flatness of Mechanical
   Control Systems: A Catalog of Prototype Systems," *ASME IMECE* 1995.
