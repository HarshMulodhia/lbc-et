"""Shared dataclasses for inter-module data exchange.

All types match the contracts in docs/04_integration_design.md §3.
"""
from __future__ import annotations
from dataclasses import dataclass, field
import numpy as np
from numpy.typing import NDArray


@dataclass
class FlatReference:
    """Flat-output trajectory signals at one instant (§3.1)."""
    p_d: NDArray       # (3,) position [m]
    v_d: NDArray       # (3,) velocity [m/s]
    a_d: NDArray       # (3,) acceleration [m/s²]
    j_d: NDArray       # (3,) jerk [m/s³]
    s_d: NDArray       # (3,) snap [m/s⁴]
    psi_d: float       # yaw [rad]
    dpsi_d: float      # yaw rate [rad/s]
    ddpsi_d: float     # yaw acceleration [rad/s²]


@dataclass
class FeedforwardSignals:
    """Flatness-map outputs (§3.2)."""
    T_ff: float         # collective thrust feedforward [N]
    R_d: NDArray        # (3,3) desired rotation matrix ∈ SO(3)
    Omega_d: NDArray    # (3,) desired body angular velocity [rad/s]
    dOmega_d: NDArray   # (3,) desired body angular acceleration [rad/s²]


@dataclass
class VehicleState:
    """Full rigid-body state (§3.3)."""
    p: NDArray       # (3,) position [m]
    v: NDArray       # (3,) velocity [m/s]
    R: NDArray       # (3,3) rotation matrix ∈ SO(3)
    Omega: NDArray   # (3,) body angular velocity [rad/s]


@dataclass
class ControlOutput:
    """Control commands (§3.4)."""
    T_cmd: float        # collective thrust [N]
    tau_cmd: NDArray    # (3,) torque command [N·m]


@dataclass
class AdaptiveState:
    """Online parameter estimates (§3.5).

    theta_hat_T  = 1/m_hat  (inverse mass, scalar)
    Theta_hat_R  = (Jxx⁻¹, Jyy⁻¹, Jzz⁻¹)  (inverse diagonal inertia)
    """
    theta_hat_T: float
    Theta_hat_R: NDArray   # (3,)


@dataclass
class VehicleConfig:
    """Plant parameters (docs/04_integration_design.md §8)."""
    mass_kg: float = 1.50
    inertia_kgm2: NDArray = field(
        default_factory=lambda: np.array([0.028, 0.030, 0.045])
    )
    arm_length_m: float = 0.17
    k_thrust: float = 3.16e-10
    k_torque: float = 7.94e-12
    max_rotor_speed_rads: float = 2618.0
    # True (unknown) plant parameters
    true_mass_kg: float = 1.85
    true_inertia_kgm2: NDArray = field(
        default_factory=lambda: np.array([0.032, 0.034, 0.055])
    )


@dataclass
class ControllerConfig:
    """MRAC and reference-model gains (docs/03_mrac_robust.md §8)."""
    outer_bandwidth_rads: float = 1.8
    damping_ratio: float = 0.85
    inner_kR: NDArray = field(default_factory=lambda: np.array([5.0, 5.0, 3.0]))
    inner_kOmega: NDArray = field(default_factory=lambda: np.array([2.0, 2.0, 1.4]))
    gamma_T: float = 2.0
    gamma_R: float = 1.0
    # Projection bounds (inverse mass range)
    theta_T_min: float = 1.0 / 3.0
    theta_T_max: float = 1.0 / 0.7
    # Projection bounds (inverse inertia per axis)
    theta_R_min: NDArray = field(
        default_factory=lambda: 1.0 / np.array([0.070, 0.070, 0.100])
    )
    theta_R_max: NDArray = field(
        default_factory=lambda: 1.0 / np.array([0.010, 0.010, 0.015])
    )


@dataclass
class SimConfig:
    """Simulation timing and physics constants."""
    dt: float = 0.01
    duration: float = 40.0
    gravity: float = 9.81
