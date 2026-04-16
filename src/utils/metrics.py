"""Post-processing metrics for simulation logs.

Metrics match docs/05_pybullet_simulation.md §4.
"""
from __future__ import annotations
import numpy as np
from numpy.typing import NDArray
from dataclasses import dataclass


@dataclass
class PositionMetrics:
    rms_error: float
    peak_error: float
    settling_time: float
    steady_state_error: float


@dataclass
class AttitudeMetrics:
    rms_error: float
    peak_error: float


@dataclass
class AdaptationMetrics:
    mass_estimation_error_pct: NDArray
    convergence_time: float
    final_estimation_error_pct: float


@dataclass
class ControlEffortMetrics:
    mean_thrust: float
    rms_torque: float


def compute_position_metrics(
    t: NDArray, e_p: NDArray, delta_settle: float = 0.05
) -> PositionMetrics:
    """Position tracking metrics (docs §4.1)."""
    e_norm = np.linalg.norm(e_p, axis=1)
    T = max(t[-1] - t[0], 1e-9)
    dt = np.diff(t)
    rms = float(np.sqrt(np.sum(e_norm[:-1] ** 2 * dt) / T))
    peak = float(np.max(e_norm))
    exceeded = np.where(e_norm > delta_settle)[0]
    settling = float(t[exceeded[-1]]) if len(exceeded) > 0 else 0.0
    mask = t >= (t[-1] - 2.0)
    ss = float(np.mean(e_norm[mask])) if mask.any() else float(e_norm[-1])
    return PositionMetrics(rms_error=rms, peak_error=peak,
                           settling_time=settling, steady_state_error=ss)


def compute_attitude_metrics(t: NDArray, e_R: NDArray) -> AttitudeMetrics:
    """Attitude tracking metrics (docs §4.2)."""
    e_norm = np.linalg.norm(e_R, axis=1)
    T = max(t[-1] - t[0], 1e-9)
    dt = np.diff(t)
    rms = float(np.sqrt(np.sum(e_norm[:-1] ** 2 * dt) / T))
    peak = float(np.max(e_norm))
    return AttitudeMetrics(rms_error=rms, peak_error=peak)


def compute_adaptation_metrics(
    t: NDArray,
    theta_hat_T: NDArray,
    true_mass: float,
    threshold_pct: float = 5.0,
) -> AdaptationMetrics:
    """MRAC mass estimation metrics (docs §4.3)."""
    m_hat = 1.0 / theta_hat_T
    err_pct = np.abs(m_hat - true_mass) / true_mass * 100.0
    below = np.where(err_pct < threshold_pct)[0]
    conv_time = float(t[below[0]]) if len(below) > 0 else float(t[-1])
    return AdaptationMetrics(
        mass_estimation_error_pct=err_pct,
        convergence_time=conv_time,
        final_estimation_error_pct=float(err_pct[-1]),
    )


def compute_control_effort(
    t: NDArray, T_cmd: NDArray, tau: NDArray
) -> ControlEffortMetrics:
    """Control effort metrics (docs §4.4)."""
    mean_T = float(np.mean(T_cmd))
    tau_norm = np.linalg.norm(tau, axis=1)
    T_span = max(t[-1] - t[0], 1e-9)
    dt = np.diff(t)
    rms_tau = float(np.sqrt(np.sum(tau_norm[:-1] ** 2 * dt) / T_span))
    return ControlEffortMetrics(mean_thrust=mean_T, rms_torque=rms_tau)
