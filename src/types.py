"""Shared dataclasses for inter-module data exchange.

All types match the contracts in docs/04_integration_design.md §3.

IMPORTANT: the defaults in VehicleConfig and ControllerConfig must stay
in sync with config/vehicle.yaml so that direct dataclass instantiation
(used in unit tests and notebooks) produces the same vehicle and controller
as the YAML-loaded path in run_scenario.py.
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
    """Plant parameters (docs/04_integration_design.md §8).

    Rotor aerodynamic coefficients (must match config/vehicle.yaml):
      k_thrust = 3.16e-2  N·s²/rad²   →  F_i = k_thrust * ω_i²
      k_torque = 7.94e-3  N·m·s²/rad² →  M_i = k_torque * ω_i²
    These give F_rotor_max = 3.16e-2 * 2618² ≈ 216,500 N (capped by T_max=3mg
    in practice).  The old values 3.16e-10 / 7.94e-12 were wrong by ~8 orders
    of magnitude, limiting total thrust to < 0.01 N and causing the drone to
    fall immediately in PyBullet.
    """
    mass_kg: float = 3.20
    inertia_kgm2: NDArray = field(
        default_factory=lambda: np.array([0.090, 0.095, 0.160])
    )
    arm_length_m: float = 0.30
    # Corrected rotor coefficients (SI: N·s²/rad² and N·m·s²/rad²)
    k_thrust: float = 3.16e-2
    k_torque: float = 7.94e-3
    max_rotor_speed_rads: float = 2618.0
    # True (unknown) plant parameters
    true_mass_kg: float = 3.65
    true_inertia_kgm2: NDArray = field(
        default_factory=lambda: np.array([0.105, 0.112, 0.185])
    )


@dataclass
class ControllerConfig:
    """MRAC and reference-model gains (docs/03_mrac_robust.md §8).

    Defaults mirror config/vehicle.yaml exactly so that direct instantiation
    and the YAML-loaded path produce identical controllers.
    """
    outer_bandwidth_rads: float = 3.0
    damping_ratio: float = 1.0
    inner_kR: NDArray = field(default_factory=lambda: np.array([8.04, 8.64, 8.04]))
    inner_kOmega: NDArray = field(default_factory=lambda: np.array([1.8, 1.92, 2.4]))
    gamma_T: float = 1.8
    gamma_R: float = 1.0
    # Projection bounds — must strictly contain true inverse parameters.
    # true θ_T = 1/3.65 ≈ 0.274  →  inside [0.1667, 0.5]
    theta_T_min: float = 0.1667   # = 1/6.0 kg⁻¹
    theta_T_max: float = 0.5000   # = 1/2.0 kg⁻¹
    # true Θ_R = 1/[0.105, 0.112, 0.185] ≈ [9.52, 8.93, 5.41]  →  inside bounds
    theta_R_min: NDArray = field(
        default_factory=lambda: np.array([5.0, 5.0, 3.0])
    )
    theta_R_max: NDArray = field(
        default_factory=lambda: np.array([25.0, 25.0, 15.0])
    )


@dataclass
class SimConfig:
    """Simulation timing and physics constants."""
    dt: float = 0.01
    duration: float = 40.0
    gravity: float = 9.81
