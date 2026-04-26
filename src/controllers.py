"""Translational and rotational MRAC loops.

Implements the control laws from docs/03_mrac_robust.md:
  - TranslationalMRAC: outer loop, adapts θ̂_T = 1/m̂  (eq. M11/M13/M18)
  - RotationalMRAC:    inner loop, adapts Θ̂_R = (Ĵxx⁻¹,Ĵyy⁻¹,Ĵzz⁻¹)  (eq. M12)

Reference model matrices A_m, B_m, P are named to match the docs and main.tex.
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

    Adaptation law (eq. M11/M13/M18):
        dθ̂_T/dt = Proj(θ̂_T, γ_T [φ_Tᵀ B_m_pᵀ P_T x_T − σ_T θ̂_T])
    """

    def __init__(self, vehicle: VehicleConfig, ctrl: ControllerConfig):
        self.vehicle = vehicle
        self.ctrl = ctrl
        wn = ctrl.outer_bandwidth_rads
        zeta = ctrl.damping_ratio

        self.KP_p = (wn ** 2) * np.eye(3)
        self.KD_p = (2.0 * zeta * wn) * np.eye(3)

        # Reference model A_m_p (6×6) and B_m_p (6×3) — eq. M2
        # Correct block structure for x_T = [e_p, e_v] = [px,py,pz,vx,vy,vz]
        #   ẋ_T = [ė_p, ė_v] = [e_v, -K_P e_p - K_D e_v]
        self.Am_p = np.block([
            [np.zeros((3, 3)), np.eye(3)],
            [-self.KP_p,       -self.KD_p],
        ])
        self.Bm_p = np.vstack([np.zeros((3, 3)), np.eye(3)])

        # Lyapunov P_T: A_m_pᵀ P_T + P_T A_m_p = -Q_T
        Q = np.diag([3.0, 3.0, 3.0, 1.0, 1.0, 1.0])
        self.P_p = scipy.linalg.solve_continuous_lyapunov(self.Am_p.T, -Q)

        # Maximum thrust = 3 g * true_mass_kg (physical ceiling, prevents blow-up)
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
        """Compute thrust command and update θ̂_T.

        Returns
        -------
        (ControlOutput with T_cmd, tau=zeros), updated AdaptiveState
        """
        theta_T_hat = adaptive.theta_hat_T
        Theta_hat_R = adaptive.Theta_hat_R

        e_p = state.p - ref.p_d
        e_v = state.v - ref.v_d

        # Feedback acceleration command
        a_fb = -self.KP_p @ e_p - self.KD_p @ e_v
        t_cmd = ref.a_d + a_fb + _G * _EZ
        t_cmd_norm = float(np.linalg.norm(t_cmd))

        # Raw thrust from specific-force magnitude / estimated inverse-mass
        T_k_raw = t_cmd_norm / max(theta_T_hat, self.ctrl.theta_T_min)

        # Clamp to physical ceiling [0, 3g * true_mass] to prevent blow-up
        T_k = float(np.clip(T_k_raw, 0.0, self._T_max))

        # Adaptation signal (eq. M11)
        x_T = np.hstack((e_p, e_v))
        psi_T = self.Bm_p.T @ (self.P_p @ x_T)      # (3,)
        phi_T = T_k * (state.R @ _EZ)               # (3,) — use clamped T_k

        # CORE FIX: sign of adaptation. The Lyapunov derivative requires
        #   θ̇̂_T = -γ_T φ_Tᵀ ψ_T   (minus sign), so that θ̃_T (tilde) decreases
        # along trajectories. The previous implementation used a '+' sign,
        # which drove θ̂_T toward the projection bound instead of the true value.
        theta_T_dot = -self.ctrl.gamma_T * float(phi_T @ psi_T)

        # Robust modifications
        if robust == "deadzone":
            if np.linalg.norm(x_T) <= robust_param:
                theta_T_dot = 0.0
        elif robust == "sigma":
            theta_T_dot -= robust_param * self.ctrl.gamma_T * theta_T_hat

        # Euler integrate + projection (eq. M14–M16)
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

    Adaptation law (eq. M12):
        dΘ̂_R/dt = γ_R · φ_R ⊙ e_Ω  (element-wise)
    """

    def __init__(self, vehicle: VehicleConfig, ctrl: ControllerConfig):
        self.vehicle = vehicle
        self.ctrl = ctrl
        self.KR = np.diag(ctrl.inner_kR)
        self.KOmega = np.diag(ctrl.inner_kOmega)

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
        """Compute torque command and update Θ̂_R.

        Returns
        -------
        (ControlOutput with T_cmd, tau_cmd), updated AdaptiveState
        """
        theta_T_hat = adaptive.theta_hat_T
        Theta_hat_R = adaptive.Theta_hat_R.copy()

        R_d = ff.R_d
        Omega_d = ff.Omega_d
        dOmega_d = ff.dOmega_d

        # Geometric errors on SO(3) (eq. M3, M4)
        e_R = 0.5 * vee(R_d.T @ state.R - state.R.T @ R_d)
        e_Omega = state.Omega - state.R.T @ R_d @ Omega_d

        # Estimated inertia (inverse from estimates)
        theta_R_clamped = np.clip(Theta_hat_R, self.ctrl.theta_R_min, self.ctrl.theta_R_max)
        J_hat = np.diag(1.0 / theta_R_clamped)

        # Rotational command: feedforward + geometric feedback
        tau_ff = J_hat @ dOmega_d + np.cross(Omega_d, J_hat @ Omega_d)
        tau_fb = -self.KR @ e_R - self.KOmega @ e_Omega
        tau_k = tau_ff + tau_fb

        # Rotational regressor φ_R
        phi_R = tau_k - np.cross(state.Omega, J_hat @ state.Omega)
        Theta_R_dot = self.ctrl.gamma_R * phi_R * e_Omega  # element-wise

        # Robust modifications
        if robust == "deadzone":
            if np.linalg.norm(np.hstack((e_R, e_Omega))) <= robust_param:
                Theta_R_dot[:] = 0.0
        elif robust == "sigma":
            Theta_R_dot -= robust_param * self.ctrl.gamma_R * Theta_hat_R

        # Integrate + projection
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
