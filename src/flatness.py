"""Differential-flatness reference generator and flatness map.

Implements:
  - flat_reference:    multi-frequency sinusoidal 3-D trajectory (original)
  - hover_reference:   stationary hover
  - step_reference:    position step between two points
  - figure8_reference: Bernoulli lemniscate figure-8 in horizontal plane
  - flatness_map:      algebraic σ → (T_ff, R_d, Ω_d, dΩ_d)

References: docs/02_differential_flatness.md, docs/04_integration_design.md §3.
"""
from __future__ import annotations
import numpy as np
from numpy.typing import NDArray

from .types import FlatReference, FeedforwardSignals
from .utils.math_utils import unit, orthonormalize, vee


# ---------------------------------------------------------------------------
# Reference trajectories
# ---------------------------------------------------------------------------

def flat_reference(t: float) -> FlatReference:
    """Multi-frequency sinusoidal trajectory (matches original main.py _flat_reference).

    Frequencies: w1=0.35, w2=0.23, w3=0.29, wy=0.17 rad/s.
    """
    w1, w2, w3, wy = 0.35, 0.23, 0.29, 0.17

    p_d = np.array([
        1.0 * np.sin(w1 * t),
        0.8 * np.sin(w2 * t + 0.4),
        1.2 + 0.35 * np.sin(w3 * t),
    ])
    v_d = np.array([
        1.0 * w1 * np.cos(w1 * t),
        0.8 * w2 * np.cos(w2 * t + 0.4),
        0.35 * w3 * np.cos(w3 * t),
    ])
    a_d = np.array([
        -1.0 * (w1 ** 2) * np.sin(w1 * t),
        -0.8 * (w2 ** 2) * np.sin(w2 * t + 0.4),
        -0.35 * (w3 ** 2) * np.sin(w3 * t),
    ])
    j_d = np.array([
        -1.0 * (w1 ** 3) * np.cos(w1 * t),
        -0.8 * (w2 ** 3) * np.cos(w2 * t + 0.4),
        -0.35 * (w3 ** 3) * np.cos(w3 * t),
    ])
    s_d = np.array([
        1.0 * (w1 ** 4) * np.sin(w1 * t),
        0.8 * (w2 ** 4) * np.sin(w2 * t + 0.4),
        0.35 * (w3 ** 4) * np.sin(w3 * t),
    ])
    psi_d = 0.35 * np.sin(wy * t)
    dpsi_d = 0.35 * wy * np.cos(wy * t)
    ddpsi_d = -0.35 * (wy ** 2) * np.sin(wy * t)

    return FlatReference(
        p_d=p_d, v_d=v_d, a_d=a_d, j_d=j_d, s_d=s_d,
        psi_d=float(psi_d), dpsi_d=float(dpsi_d), ddpsi_d=float(ddpsi_d),
    )


def hover_reference(t: float, position: NDArray | None = None) -> FlatReference:  # noqa: ARG001
    """Stationary hover at a fixed position (all derivatives zero)."""
    p = np.array([0.0, 0.0, 1.5]) if position is None else np.asarray(position, dtype=float)
    z = np.zeros(3)
    return FlatReference(
        p_d=p.copy(), v_d=z.copy(), a_d=z.copy(),
        j_d=z.copy(), s_d=z.copy(),
        psi_d=0.0, dpsi_d=0.0, ddpsi_d=0.0,
    )


def step_reference(
    t: float,
    t_step: float = 2.0,
    p_before: NDArray | None = None,
    p_after: NDArray | None = None,
) -> FlatReference:
    """Position step: hold p_before until t_step, then hold p_after."""
    p0 = np.array([0.0, 0.0, 1.0]) if p_before is None else np.asarray(p_before, dtype=float)
    p1 = np.array([2.0, 0.0, 1.0]) if p_after is None else np.asarray(p_after, dtype=float)
    p = p1 if t >= t_step else p0
    z = np.zeros(3)
    return FlatReference(
        p_d=p.copy(), v_d=z.copy(), a_d=z.copy(),
        j_d=z.copy(), s_d=z.copy(),
        psi_d=0.0, dpsi_d=0.0, ddpsi_d=0.0,
    )


def figure8_reference(
    t: float,
    amplitude: float = 1.0,
    period: float = 10.0,
    altitude: float = 1.5,
) -> FlatReference:
    """Bernoulli lemniscate (figure-8) trajectory in horizontal plane.

    Parametrization:
        x(t) = A sin(ω t)
        y(t) = A sin(ω t) cos(ω t) = (A/2) sin(2 ω t)
        z(t) = altitude  (constant)
    where ω = 2π / period.

    All translational derivatives are computed analytically.
    Yaw tracks the instantaneous heading angle.
    """
    omega = 2.0 * np.pi / period
    A = amplitude

    s = np.sin(omega * t)
    c = np.cos(omega * t)
    s2 = np.sin(2.0 * omega * t)
    c2 = np.cos(2.0 * omega * t)

    # position
    x = A * s
    y = (A / 2.0) * s2
    z = altitude

    # velocity
    xd = A * omega * c
    yd = A * omega * c2
    zd = 0.0

    # acceleration
    xdd = -A * omega ** 2 * s
    ydd = -2.0 * A * omega ** 2 * s2
    zdd = 0.0

    # jerk
    xddd = -A * omega ** 3 * c
    yddd = -4.0 * A * omega ** 3 * c2
    zddd = 0.0

    # snap
    xdddd = A * omega ** 4 * s
    ydddd = 8.0 * A * omega ** 4 * s2
    zdddd = 0.0

    # Yaw: tangent heading (with fallback for near-zero velocity)
    speed_h = np.hypot(xd, yd)
    if speed_h < 1e-6:
        psi_d = 0.0
        dpsi_d = 0.0
        ddpsi_d = 0.0
    else:
        psi_d = float(np.arctan2(yd, xd))
        # dpsi/dt = (xd*ydd - yd*xdd) / (xd² + yd²)
        denom = xd ** 2 + yd ** 2
        dpsi_d = float((xd * ydd - yd * xdd) / denom)
        # ddpsi/dt via quotient rule
        num = xd * ydd - yd * xdd
        dnum = xd * yddd - yd * xddd + xdd * ydd - ydd * xdd
        ddenom = 2.0 * (xd * xdd + yd * ydd)
        ddpsi_d = float((dnum * denom - num * ddenom) / (denom ** 2))

    return FlatReference(
        p_d=np.array([x, y, z]),
        v_d=np.array([xd, yd, zd]),
        a_d=np.array([xdd, ydd, zdd]),
        j_d=np.array([xddd, yddd, zddd]),
        s_d=np.array([xdddd, ydddd, zdddd]),
        psi_d=psi_d,
        dpsi_d=dpsi_d,
        ddpsi_d=ddpsi_d,
    )


# ---------------------------------------------------------------------------
# Flatness map
# ---------------------------------------------------------------------------

def rotation_from_thrust_vector(t_d: NDArray, psi_d: float) -> NDArray:
    """Compute desired rotation matrix from specific-force command and yaw."""
    z_B_d, _ = unit(t_d)
    h_d = np.array([np.cos(psi_d), np.sin(psi_d), 0.0])
    y_seed = np.cross(z_B_d, h_d)
    y_B_d, y_norm = unit(y_seed)
    if y_norm < 1e-8:
        y_B_d = np.array([0.0, 1.0, 0.0])
    x_B_d = np.cross(y_B_d, z_B_d)
    x_B_d, _ = unit(x_B_d)

    R_d = np.column_stack([x_B_d, y_B_d, z_B_d])
    return orthonormalize(R_d)


def _R_d_from_ref(ref: FlatReference) -> NDArray:
    """Compute desired rotation matrix R_d from flat reference."""
    ez = np.array([0.0, 0.0, 1.0])
    g = 9.81
    t_d = ref.a_d + g * ez
    return rotation_from_thrust_vector(t_d, ref.psi_d)


def flatness_map(
    ref: FlatReference,
    mass: float,
    ref_next: FlatReference | None = None,
    ref_next2: FlatReference | None = None,
    dt: float = 0.01,
) -> FeedforwardSignals:
    """Algebraic flatness map: FlatReference → FeedforwardSignals.

    Computes T_ff and R_d from (a_d, psi_d).
    If ref_next and ref_next2 are supplied, Omega_d and dOmega_d are computed
    via first-order finite differences of R_d (matching main.py behaviour).

    Parameters
    ----------
    ref:        FlatReference at time t
    mass:       nominal mass [kg] used for T_ff = m ‖t_d‖
    ref_next:   FlatReference at t + dt  (optional)
    ref_next2:  FlatReference at t + 2*dt  (optional)
    dt:         finite-difference step [s]
    """
    ez = np.array([0.0, 0.0, 1.0])
    g = 9.81

    t_d = ref.a_d + g * ez
    _, t_norm = unit(t_d)
    T_ff = mass * t_norm

    R_d = _R_d_from_ref(ref)

    if ref_next is not None and ref_next2 is not None:
        R_d_n1 = _R_d_from_ref(ref_next)
        R_d_n2 = _R_d_from_ref(ref_next2)

        R_d_dot = (R_d_n1 - R_d) / dt
        Omega_d = vee(R_d.T @ R_d_dot)

        R_d_dot_n1 = (R_d_n2 - R_d_n1) / dt
        Omega_d_n1 = vee(R_d_n1.T @ R_d_dot_n1)
        dOmega_d = (Omega_d_n1 - Omega_d) / dt
    else:
        Omega_d = np.zeros(3)
        dOmega_d = np.zeros(3)

    return FeedforwardSignals(T_ff=float(T_ff), R_d=R_d, Omega_d=Omega_d, dOmega_d=dOmega_d)
