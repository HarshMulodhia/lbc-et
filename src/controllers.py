"""Translational and rotational MRAC loops.

Implements the control laws from docs/03_mrac_robust.md:
  - TranslationalMRAC: outer loop, adapts θ̂_T = 1/m̂  (eq. M11/M13/M18)
  - RotationalMRAC:    inner loop, adapts Θ̂_R = (Ĵxx⁻¹,Ĵyy⁻¹,Ĵzz⁻¹)  (eq. M12)

Reference model matrices A_m, B_m, P are named to match the docs and main.tex.

Sign convention and normalization
----------------------------------
Tracking error:  x_T = [e_p, e_v] = [p - p_d, v - v_d]  (actual MINUS desired)
Angular error:   e_Ω = Ω - R^T R_d Ω_d             (actual MINUS desired)

With these conventions the Lyapunov analysis (V = x^T P x / 2 + θ̃^2 / (2γ))
yields:

  dθ̂_T/dt = -γ_T * (φ_T^T ψ_T)  / (1 + ||φ_T||^2)       (M11-norm)
  dΘ̂_R/dt = -γ_R * (φ_R ⊙ e_Ω)   / (1 + ||φ_R||^2)       (M12-norm)

where ψ_T = B_m^T P x_T  (shape 3) and φ_T = T_k R e_z  (shape 3).

The normalization denominator (1 + ||φ||^2) is the standard regressor
normalization from Ioannou & Sun (1996) §4.4.  It is critical here because
φ_T = T_k * R e_z grows with the commanded thrust.  Without normalization,
when T_k is large (e.g. during a step-position transient), the single-step
update  dt * γ_T * ||φ_T|| * ||ψ_T||  can exceed the entire projection
range [θ_min, θ_max], saturating the estimate in one step and causing
the closed-loop system to diverge.

Sign derivation (negative for both loops):
  Define parameter error  θ̃_T = θ̂_T - θ_true.
  The velocity error dynamics contain the matched uncertainty term
  +θ̃_T * φ_T  (regardless of the sign convention used for x_T).
  Substituting into dV/dt and requiring the θ̃_T cross term to vanish:

    dV/dt ⊇ θ̃_T * [φ_Tᵀ ψ_T + θ̂_T_dot / γ_T]  = 0
    => θ̂_T_dot = -γ_T * (φ_T · ψ_T)    [NEGATIVE sign]

  This is independent of whether x_T = actual-desired or desired-actual.
"""
from __future__ import annotations
import numpy as np
import scipy.linalg
from numpy.typing import NDArray
from typing import Literal

from .types import (
    VehicleState, FlatReference, FeedforwardSignals,
    ControlOutput, AdaptiveState, ControllerConfig, VehicleConfig,
)
from .utils.math_utils import vee

RobustMethod = Literal["none", "deadzone", "sigma"]

_EZ = np.array([0.0, 0.0, 1.0])
_G = 9.81


class TranslationalMRAC:
    """Outer (translational) MRAC loop.

    Adapts inverse-mass estimate θ̂_T to minimise position/velocity tracking
    error.

    Lyapunov function (eq. M10):
        V_T = ½ x_Tᵀ P_T x_T + (1/2γ_T) θ̃_T²

    Adaptation law with x_T = actual - desired and regressor normalization (eq. M11-norm):
        dθ̂_T/dt = -γ_T * (φ_Tᵀ ψ_T) / (1 + ||φ_T||²)

    With sigma-modification (eq. M18-norm):
        dθ̂_T/dt = -γ_T * (φ_Tᵀ ψ_T + σ θ̂_T) / (1 + ||φ_T||²)

    With dead-zone (eq. M13):
        dθ̂_T/dt = above expression  if ||x_T|| > ε,  else 0
    """

    def __init__(self, vehicle: VehicleConfig, ctrl: ControllerConfig):
        self.vehicle = vehicle
        self.ctrl = ctrl
        wn = ctrl.outer_bandwidth_rads
        zeta = ctrl.damping_ratio

        self.KP_p = (wn ** 2) * np.eye(3)
        self.KD_p = (2.0 * zeta * wn) * np.eye(3)

        # Reference model A_m_p (6×6) and B_m_p (6×3) — eq. M2
        self.Am_p = np.block([
            [np.zeros((3, 3)), np.eye(3)],
            [-self.KP_p,       -self.KD_p],
        ])
        self.Bm_p = np.vstack([np.zeros((3, 3)), np.eye(3)])

        # Lyapunov P_T: A_m_pᵀ P_T + P_T A_m_p = -Q_T
        Q = np.diag([3.0, 3.0, 3.0, 1.0, 1.0, 1.0])
        self.P_p = scipy.linalg.solve_continuous_lyapunov(self.Am_p.T, -Q)

        # Precompute B_m_p^T P_p (3×6) for efficiency
        self._BmTP = self.Bm_p.T @ self.P_p

        # Maximum thrust = 3 g * true_mass_kg (physical ceiling)
        self._T_max = 3.0 * float(vehicle.true_mass_kg) * _G

    def compute(
        self,
        state: VehicleState,
        ref: FlatReference,
        ff: FeedforwardSignals,
        adaptive: AdaptiveState,
        dt: float,
        robust: RobustMethod = "none",
        robust_param: float = 0.0,
    ) -> tuple[ControlOutput, AdaptiveState]:
        theta_T_hat = adaptive.theta_hat_T
        Theta_hat_R = adaptive.Theta_hat_R

        e_p = state.p - ref.p_d
        e_v = state.v - ref.v_d

        a_fb = -self.KP_p @ e_p - self.KD_p @ e_v
        t_cmd = ref.a_d + a_fb + _G * _EZ
        t_cmd_norm = float(np.linalg.norm(t_cmd))

        T_k_raw = t_cmd_norm / max(theta_T_hat, self.ctrl.theta_T_min)
        T_k = float(np.clip(T_k_raw, 0.0, self._T_max))

        # x_T = [e_p, e_v]  (actual minus desired)
        x_T = np.hstack((e_p, e_v))
        # psi_T = B_m_p^T P_T x_T  (shape 3)
        psi_T = self._BmTP @ x_T
        # phi_T = T_k * R e_z  (matched regressor, shape 3)
        phi_T = T_k * (state.R @ _EZ)

        # Regressor normalization: prevents single-step saturation when T_k is large.
        # Without this, dt * gamma * ||phi_T|| * ||psi_T|| can exceed the projection
        # range in one step during transients (see module docstring).
        norm_factor = 1.0 + float(np.dot(phi_T, phi_T))

        # Negative sign: Lyapunov-consistent for both x_T sign conventions.
        # See module docstring for the full derivation.
        theta_T_dot = -self.ctrl.gamma_T * float(np.dot(phi_T, psi_T))

        if robust == "deadzone":
            if np.linalg.norm(x_T) <= robust_param:
                theta_T_dot = 0.0
                norm_factor = 1.0  # no update
        elif robust == "sigma":
            # sigma-mod leak added inside the normalised bracket
            theta_T_dot -= robust_param * self.ctrl.gamma_T * theta_T_hat

        theta_T_dot /= norm_factor

        theta_T_hat_new = float(np.clip(
            theta_T_hat + dt * theta_T_dot,
            self.ctrl.theta_T_min,
            self.ctrl.theta_T_max,
        ))

        new_adaptive = AdaptiveState(
            theta_hat_T=theta_T_hat_new,
            Theta_hat_R=Theta_hat_R.copy(),
        )
        return ControlOutput(T_cmd=float(T_k), tau_cmd=np.zeros(3), t_cmd_vec=t_cmd), new_adaptive


class RotationalMRAC:
    """Inner (rotational) MRAC loop.

    Adapts inverse-inertia estimates Θ̂_R to minimise attitude/rate tracking
    error.

    Adaptation law with e_Ω = Ω - R^T R_d Ω_d (actual - desired) and
    regressor normalization:
        dΘ̂_R/dt = -γ_R · (φ_R ⊙ e_Ω) / (1 + ||φ_R||²)
    """

    def __init__(self, vehicle: VehicleConfig, ctrl: ControllerConfig):
        self.vehicle = vehicle
        self.ctrl = ctrl
        self.KR = np.diag(ctrl.inner_kR)
        self.KOmega = np.diag(ctrl.inner_kOmega)
        # Per-axis torque saturation ceiling.
        _g = 9.81
        self._tau_max = 2.0 * float(vehicle.true_mass_kg) * _g * float(vehicle.arm_length_m)

    def compute(
        self,
        state: VehicleState,
        ff: FeedforwardSignals,
        T_cmd: float,
        adaptive: AdaptiveState,
        dt: float,
        robust: RobustMethod = "none",
        robust_param: float = 0.0,
    ) -> tuple[ControlOutput, AdaptiveState]:
        theta_T_hat = adaptive.theta_hat_T
        Theta_hat_R = adaptive.Theta_hat_R.copy()

        R_d = ff.R_d
        Omega_d = ff.Omega_d
        dOmega_d = ff.dOmega_d

        # Geometric errors on SO(3) (eq. M3, M4)
        e_R = 0.5 * vee(R_d.T @ state.R - state.R.T @ R_d)
        # e_Omega = actual - desired
        e_Omega = state.Omega - state.R.T @ R_d @ Omega_d

        theta_R_clamped = np.clip(Theta_hat_R, self.ctrl.theta_R_min, self.ctrl.theta_R_max)
        J_hat = np.diag(1.0 / theta_R_clamped)

        tau_ff = J_hat @ dOmega_d + np.cross(Omega_d, J_hat @ Omega_d)
        tau_fb = -self.KR @ e_R - self.KOmega @ e_Omega
        tau_k_raw = tau_ff + tau_fb

        # Saturate torque command to physical authority
        tau_k = np.clip(tau_k_raw, -self._tau_max, self._tau_max)

        # Rotational regressor φ_R
        phi_R = tau_k - np.cross(state.Omega, J_hat @ state.Omega)

        # Regressor normalization: same rationale as translational loop.
        norm_factor_R = 1.0 + float(np.dot(phi_R, phi_R))

        # Negative sign: Lyapunov-consistent for e_Omega = actual - desired.
        Theta_R_dot = -self.ctrl.gamma_R * phi_R * e_Omega  # element-wise

        if robust == "deadzone":
            if np.linalg.norm(np.hstack((e_R, e_Omega))) <= robust_param:
                Theta_R_dot[:] = 0.0
                norm_factor_R = 1.0
        elif robust == "sigma":
            Theta_R_dot -= robust_param * self.ctrl.gamma_R * Theta_hat_R

        Theta_R_dot /= norm_factor_R

        Theta_hat_R_new = np.clip(
            Theta_hat_R + dt * Theta_R_dot,
            self.ctrl.theta_R_min,
            self.ctrl.theta_R_max,
        )

        new_adaptive = AdaptiveState(
            theta_hat_T=theta_T_hat,
            Theta_hat_R=Theta_hat_R_new,
        )
        return ControlOutput(T_cmd=float(T_cmd), tau_cmd=tau_k, t_cmd_vec=None), new_adaptive
