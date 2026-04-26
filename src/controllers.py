"""Translational and rotational MRAC loops.

Implements the control laws from docs/03_mrac_robust.md:
  - TranslationalMRAC: outer loop, adapts θ̂_T = 1/m̂  (eq. M11/M13/M18)
  - RotationalMRAC:    inner loop, adapts Θ̂_R = (Ĵxx⁻¹,Ĵyy⁻¹,Ĵzz⁻¹)  (eq. M12)

Reference model matrices A_m, B_m, P are named to match the docs and main.tex.

Sign convention note
--------------------
Tracking error is defined as   x_T = [e_p, e_v] = [p - p_d, v - v_d]
(actual MINUS desired, consistent with the error dynamics in the plant).

With this convention the velocity error dynamics are:

  d/dt [e_p]   =  A_m [e_p]  +  B_m_p ( theta_T * phi_T_vec  +  a_fb - theta_T_hat * phi_T_vec )
      [e_v]           [e_v]

where phi_T_vec = T_k * R e_z  is the matched regressor column.

The Lyapunov function V = 1/2 x_T^T P x_T + (1/2 gamma_T) theta_tilde_T^2
yields (after completing the dV/dt <= 0 argument):

  d theta_hat_T / dt  =  +gamma_T * phi_T^T * psi_T      (M11)

where  psi_T = B_m_p^T P x_T  (shape 3)  and  phi_T = T_k * R e_z  (shape 3).

Note the POSITIVE sign: because x_T = actual - desired, the cross term in
dV/dt that must be cancelled is  +theta_tilde_T * (phi_T^T psi_T), so the
adaptation law must have a +gamma_T prefactor (not -gamma_T).

Conversely for the rotational loop the angular-velocity error is
  e_Omega = Omega - R^T R_d Omega_d   (actual minus desired)
and the Lyapunov analysis yields:
  d Theta_hat_R / dt  =  -gamma_R * phi_R \odot e_Omega   (M12)
(negative sign for the same reason: e_Omega is actual minus desired).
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

    Adaptation law with x_T = actual - desired (eq. M11):
        dθ̂_T/dt = +γ_T * φ_Tᵀ ψ_T   (positive sign, see module docstring)

    With sigma-modification (eq. M18):
        dθ̂_T/dt = +γ_T * (φ_Tᵀ ψ_T  -  σ θ̂_T)

    With dead-zone (eq. M13):
        dθ̂_T/dt = +γ_T * φ_Tᵀ ψ_T   if ||x_T|| > ε,  else 0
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
        psi_T = self.Bm_p.T @ (self.P_p @ x_T)
        # phi_T = T_k * R e_z  (matched regressor, shape 3)
        phi_T = T_k * (state.R @ _EZ)

        # FIX: positive sign because x_T = actual - desired.
        # See module docstring for the full Lyapunov argument.
        # (Previous code had -gamma_T which is correct only when x_T = desired - actual.)
        theta_T_dot = +self.ctrl.gamma_T * float(phi_T @ psi_T)

        if robust == "deadzone":
            if np.linalg.norm(x_T) <= robust_param:
                theta_T_dot = 0.0
        elif robust == "sigma":
            # sigma-mod leak: -sigma * gamma_T * theta_hat_T
            # (sign of leak is always negative regardless of base-term sign)
            theta_T_dot -= robust_param * self.ctrl.gamma_T * theta_T_hat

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

    Adaptation law with e_Omega = Omega - R^T R_d Omega_d (actual - desired):
        dΘ̂_R/dt = -γ_R · φ_R ⊙ e_Ω   (negative sign, see module docstring)
    """

    def __init__(self, vehicle: VehicleConfig, ctrl: ControllerConfig):
        self.vehicle = vehicle
        self.ctrl = ctrl
        self.KR = np.diag(ctrl.inner_kR)
        self.KOmega = np.diag(ctrl.inner_kOmega)
        # Per-axis torque saturation ceiling.
        # 2 * m * g * l is a generous but finite bound that prevents runaway
        # feedback torques from escaping into the actuator model.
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
        # e_Omega = actual - desired (consistent with x_T convention)
        e_Omega = state.Omega - state.R.T @ R_d @ Omega_d

        theta_R_clamped = np.clip(Theta_hat_R, self.ctrl.theta_R_min, self.ctrl.theta_R_max)
        J_hat = np.diag(1.0 / theta_R_clamped)

        tau_ff = J_hat @ dOmega_d + np.cross(Omega_d, J_hat @ Omega_d)
        tau_fb = -self.KR @ e_R - self.KOmega @ e_Omega
        tau_k_raw = tau_ff + tau_fb

        # Saturate torque command to physical authority before adaptation
        # and before returning to the plant.
        tau_k = np.clip(tau_k_raw, -self._tau_max, self._tau_max)

        # Rotational regressor φ_R
        phi_R = tau_k - np.cross(state.Omega, J_hat @ state.Omega)

        # FIX: negative sign because e_Omega = actual - desired.
        # See module docstring for the full Lyapunov argument.
        # (Previous code had +gamma_R which is correct only when e_Omega = desired - actual.)
        Theta_R_dot = -self.ctrl.gamma_R * phi_R * e_Omega  # element-wise

        if robust == "deadzone":
            if np.linalg.norm(np.hstack((e_R, e_Omega))) <= robust_param:
                Theta_R_dot[:] = 0.0
        elif robust == "sigma":
            # sigma-mod leak: -sigma * gamma_R * Theta_hat_R
            Theta_R_dot -= robust_param * self.ctrl.gamma_R * Theta_hat_R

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
