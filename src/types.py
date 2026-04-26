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
    t_cmd_vec: NDArray | None = None  # commanded specific-force vector in world frame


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
    mass_kg: float = 3.20
    inertia_kgm2: NDArray = field(
        default_factory=lambda: np.array([0.090, 0.095, 0.160])
    )
    arm_length_m: float = 0.30
    k_thrust: float = 3.16e-10
    k_torque: float = 7.94e-12
    max_rotor_speed_rads: float = 2618.0
    # True (unknown) plant parameters
    true_mass_kg: float = 3.65
    true_inertia_kgm2: NDArray = field(
        default_factory=lambda: np.array([0.105, 0.112, 0.185])
    )


@dataclass
class ControllerConfig:
    """MRAC and reference-model gains (docs/03_mrac_robust.md §8)."""
    outer_bandwidth_rads: float = 2.0
    damping_ratio: float = 0.9
    inner_kR: NDArray = field(default_factory=lambda: np.array([6.7, 7.2, 6.7]))
    inner_kOmega: NDArray = field(default_factory=lambda: np.array([1.5, 1.6, 2.0]))
    gamma_T: float = 2.0
    gamma_R: float = 1.0
    # Projection bounds (inverse mass range).
    # FIX C: lower theta_T_min from 1/6 to 1/10 so the projection floor
    # corresponds to an apparent mass of 10 kg (generous upper payload limit).
    # If theta_T_min were 1/6=0.1667 and the sigma-mod leak drove theta_hat_T
    # to the floor, T_k_raw = g/0.1667 = 58.8 N which exceeds the 3g clamp
    # and permanently saturates thrust, killing adaptation entirely.
    # theta_T_max raised to 1/1=1.0 to accommodate very light vehicles.
    theta_T_min: float = 1.0 / 10.0   # corresponds to max apparent mass of 10 kg
    theta_T_max: float = 1.0 / 1.0    # corresponds to min apparent mass of 1 kg
    # Projection bounds (inverse inertia per axis).
    # Widened symmetrically to match the relaxed mass bounds.
    # True Θ_R = 1/[0.105, 0.112, 0.185] ≈ [9.52, 8.93, 5.41], well inside.
    theta_R_min: NDArray = field(
        default_factory=lambda: np.array([2.0, 2.0, 1.0])
    )
    theta_R_max: NDArray = field(
        default_factory=lambda: np.array([40.0, 40.0, 25.0])
    )


@dataclass
class SimConfig:
    """Simulation timing and physics constants."""
    dt: float = 0.01
    duration: float = 40.0
    gravity: float = 9.81
