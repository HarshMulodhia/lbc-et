"""ODE-based rigid-body plant integration.

6-DOF quadrotor dynamics (docs/01_math_foundations.md):
    ṗ = v
    v̇ = -g e_z + θ_T (T_cmd R e_z) + d_p
    Ṙ = R [Ω]_×
    J Ω̇ = -Ω × (JΩ) + τ_cmd + d_τ

where θ_T = 1/m_true and J = diag(1/θ_R_true).
"""
from __future__ import annotations
import numpy as np
from numpy.typing import NDArray

from .types import VehicleState, ControlOutput, VehicleConfig
from .utils.math_utils import skew, orthonormalize

_EZ = np.array([0.0, 0.0, 1.0])
def step_dynamics(
    state: VehicleState,
    control: ControlOutput,
    config: VehicleConfig,
    dt: float,
    gravity: float = 9.81,
    d_p: NDArray | None = None,
    d_tau: NDArray | None = None,
) -> VehicleState:
    """Euler-integrate one step of 6-DOF rigid-body dynamics.

    Parameters
    ----------
    state:   current VehicleState
    control: ControlOutput (T_cmd, tau_cmd)
    config:  VehicleConfig — uses true_mass_kg / true_inertia_kgm2
    dt:      time step [s]
    d_p:     translational disturbance [m/s²], shape (3,)
    d_tau:   rotational disturbance torque [N·m], shape (3,)

    Returns
    -------
    VehicleState at t + dt
    """
    if d_p is None:
        d_p = np.zeros(3)
    if d_tau is None:
        d_tau = np.zeros(3)

    theta_T_true = 1.0 / config.true_mass_kg
    theta_R_true = 1.0 / config.true_inertia_kgm2          # (3,)
    J_true = np.diag(1.0 / theta_R_true)

    p, v, R, Omega = state.p, state.v, state.R, state.Omega
    T_cmd, tau_cmd = control.T_cmd, control.tau_cmd

    # Translational dynamics
    a = -gravity * _EZ + theta_T_true * (T_cmd * (R @ _EZ)) + d_p
    p_new = p + dt * v
    v_new = v + dt * a

    # Rotational dynamics (J diagonal → J⁻¹ = diag(θ_R_true))
    rot_rhs = -np.cross(Omega, J_true @ Omega) + tau_cmd + d_tau
    Omega_dot = theta_R_true * rot_rhs
    Omega_new = Omega + dt * Omega_dot

    R_new = orthonormalize(R + dt * (R @ skew(Omega)))

    return VehicleState(p=p_new, v=v_new, R=R_new, Omega=Omega_new)
