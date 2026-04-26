"""Translational and rotational MRAC loops.

Implements the control laws from docs/03_mrac_robust.md:
  - TranslationalMRAC: outer loop, adapts \u03b8\u0302_T = 1/m\u0302  (eq. M11/M13/M18)
  - RotationalMRAC:    inner loop, adapts \u0398\u0302_R = (J\u0302xx\u207b\u00b9,J\u0302yy\u207b\u00b9,J\u0302zz\u207b\u00b9)  (eq. M12)

Reference model matrices A_m, B_m, P are named to match the docs and main.tex.

Sign convention and normalization
----------------------------------
Tracking error:  x_T = [e_p, e_v] = [p - p_d, v - v_d]  (actual MINUS desired)
Angular error:   e_\u03a9 = \u03a9 - R^T R_d \u03a9_d             (actual MINUS desired)

With these conventions the Lyapunov analysis (V = x^T P x / 2 + \u03b8\u0303^2 / (2\u03b3))
yields:

  d\u03b8\u0302_T/dt = +\u03b3_T * (\u03c6_T^T \u03c8_T)  / (1 + ||\u03c6_T||^2)       (M11-norm)
  d\u0398\u0302_R/dt = -\u03b3_R * (\u03c6_R \u2299 e_\u03a9)   / (1 + ||\u03c6_R||^2)       (M12-norm)

where \u03c8_T = B_m^T P x_T  (shape 3) and \u03c6_T = T_k R e_z  (shape 3).

The normalization denominator (1 + ||\u03c6||^2) is the standard regressor
normalization from Ioannou & Sun (1996) \u00a74.4.  It is critical here because
\u03c6_T = T_k * R e_z grows with the commanded thrust.  Without normalization,
when T_k is large (e.g. during a step-position transient), the single-step
update  dt * \u03b3_T * ||\u03c6_T|| * ||\u03c8_T||  can exceed the entire projection
range [\u03b8_min, \u03b8_max], saturating the estimate in one step and causing
the closed-loop system to diverge.

Sign derivation (positive for translational):
  \u0117_v = v\u0307 - v\u0307_d contains +\u03b8_true * T_k * R e_z  (the matched uncertainty term).
  Substituting \u0117\u0302_T and \u03b8\u0303_T = \u03b8_true - \u03b8\u0302_T into dV/dt and requiring
  the cross term to vanish gives:
    d\u03b8\u0302_T/dt = +\u03b3_T (\u03c6_T \u00b7 \u03c8_T)    [positive sign]
  (the negative sign is correct only if x_T is defined as desired minus actual).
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

    Adapts inverse-mass estimate \u03b8\u0302_T to minimise position/velocity tracking
    error.

    Lyapunov function (eq. M10):
        V_T = \u00bd x_T\u1d40 P_T x_T + (1/2\u03b3_T) \u03b8\u0303_T\u00b2

    Adaptation law with x_T = actual - desired and regressor normalization (eq. M11-norm):
        d\u03b8\u0302_T/dt = +\u03b3_T * (\u03c6_T\u1d40 \u03c8_T) / (1 + ||\u03c6_T||\u00b2)

    With sigma-modification (eq. M18-norm):
        d\u03b8\u0302_T/dt = +\u03b3_T * (\u03c6_T\u1d40 \u03c8_T - \u03c3 \u03b8\u0302_T) / (1 + ||\u03c6_T||\u00b2)

    With dead-zone (eq. M13):
        d\u03b8\u0302_T/dt = above expression  if ||x_T|| > \u03b5,  else 0
    """

    def __init__(self, vehicle: VehicleConfig, ctrl: ControllerConfig):
        self.vehicle = vehicle
        self.ctrl = ctrl
        wn = ctrl.outer_bandwidth_rads
        zeta = ctrl.damping_ratio

        self.KP_p = (wn ** 2) * np.eye(3)
        self.KD_p = (2.0 * zeta * wn) * np.eye(3)

        # Reference model A_m_p (6\u00d76) and B_m_p (6\u00d73) \u2014 eq. M2
        self.Am_p = np.block([
            [np.zeros((3, 3)), np.eye(3)],
            [-self.KP_p,       -self.KD_p],
        ])
        self.Bm_p = np.vstack([np.zeros((3, 3)), np.eye(3)])

        # Lyapunov P_T: A_m_p\u1d40 P_T + P_T A_m_p = -Q_T
        Q = np.diag([3.0, 3.0, 3.0, 1.0, 1.0, 1.0])
        self.P_p = scipy.linalg.solve_continuous_lyapunov(self.Am_p.T, -Q)

        # Precompute B_m_p^T P_p (3\u00d76) for efficiency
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

        # Positive sign: Lyapunov-consistent for x_T = actual - desired convention.
        # See module docstring for the full derivation.
        theta_T_dot = self.ctrl.gamma_T * float(np.dot(phi_T, psi_T))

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

    Adapts inverse-inertia estimates \u0398\u0302_R to minimise attitude/rate tracking
    error.

    Adaptation law with e_\u03a9 = \u03a9 - R^T R_d \u03a9_d (actual - desired) and
    regressor normalization:
        d\u0398\u0302_R/dt = -\u03b3_R \u00b7 (\u03c6_R \u2299 e_\u03a9) / (1 + ||\u03c6_R||\u00b2)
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

        # Rotational regressor \u03c6_R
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
