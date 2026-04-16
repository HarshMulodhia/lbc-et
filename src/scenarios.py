"""Scenario registry (docs/05_pybullet_simulation.md §3).

Each scenario is a dataclass specifying:
  - trajectory generator
  - payload schedule
  - disturbance function
  - duration
  - pass/fail criteria
"""
from __future__ import annotations
import enum
import numpy as np
from dataclasses import dataclass, field
from typing import Callable, Optional
from numpy.typing import NDArray

from .types import FlatReference, VehicleConfig
from .flatness import (
    flat_reference, hover_reference, step_reference, figure8_reference
)


class ScenarioID(enum.IntEnum):
    BASELINE_SINUSOID = 0
    NOMINAL_HOVER = 1
    STEP_POSITION = 2
    FIGURE8 = 3
    MASS_STEP_HOVER = 4
    MASS_STEP_TRAJECTORY = 5
    WIND_DISTURBANCE = 6


@dataclass
class PayloadEvent:
    """A payload mass change at a given time."""
    t_change: float    # [s]
    delta_mass: float  # kg added (positive) or removed (negative)


@dataclass
class PassCriteria:
    max_position_error: Optional[float] = None
    max_altitude_drop: Optional[float] = None
    rms_position_error: Optional[float] = None
    reconvergence_time: Optional[float] = None


@dataclass
class Scenario:
    """Complete scenario specification."""
    id: ScenarioID
    name: str
    description: str
    duration: float
    ref_fn: Callable[[float], FlatReference]
    payload_events: list[PayloadEvent] = field(default_factory=list)
    disturbance_fn: Optional[Callable[[float], tuple]] = None
    pass_criteria: PassCriteria = field(default_factory=PassCriteria)
    initial_altitude: float = 0.9


def _sinusoidal_wind(d_max: float = 2.0, T_d: float = 5.0) -> Callable:
    """Sinusoidal translational wind disturbance (docs §3.6)."""
    def fn(t: float) -> tuple[NDArray, NDArray]:
        force = np.array([d_max * np.sin(2.0 * np.pi * t / T_d), 0.0, 0.0])
        return force, np.zeros(3)
    return fn


def _multiaxis_disturbance() -> Callable:
    """Multi-axis sinusoidal disturbance matching main.py __main__ block."""
    def fn(t: float) -> tuple[NDArray, NDArray]:
        d_p = np.array([
            0.08 * np.sin(0.8 * t),
            0.06 * np.cos(0.7 * t),
            0.10 * np.sin(1.3 * t),
        ])
        d_tau = np.array([
            0.015 * np.sin(1.1 * t),
            0.015 * np.cos(0.9 * t),
            0.010 * np.sin(1.7 * t),
        ])
        return d_p, d_tau
    return fn


def get_scenario(
    sid: ScenarioID, vehicle: Optional[VehicleConfig] = None  # noqa: ARG001
) -> Scenario:
    """Return the Scenario object for the given ScenarioID."""
    if sid == ScenarioID.BASELINE_SINUSOID:
        return Scenario(
            id=sid, name="Baseline Sinusoid",
            description="Original multi-frequency sinusoidal trajectory from main.py",
            duration=40.0,
            ref_fn=flat_reference,
            pass_criteria=PassCriteria(rms_position_error=0.5),
            initial_altitude=0.9,
        )
    if sid == ScenarioID.NOMINAL_HOVER:
        return Scenario(
            id=sid, name="Nominal Hover",
            description="Steady-state stability at hover (docs §3.1)",
            duration=10.0,
            ref_fn=hover_reference,
            pass_criteria=PassCriteria(max_position_error=0.01),
            initial_altitude=1.5,
        )
    if sid == ScenarioID.STEP_POSITION:
        return Scenario(
            id=sid, name="Step Position",
            description="Step from (0,0,1) to (2,0,1) at t=2 s (docs §3.2)",
            duration=15.0,
            ref_fn=lambda t: step_reference(t, t_step=2.0),
            pass_criteria=PassCriteria(max_position_error=0.05),
            initial_altitude=1.0,
        )
    if sid == ScenarioID.FIGURE8:
        return Scenario(
            id=sid, name="Figure-8",
            description="Lemniscate figure-8 trajectory (docs §3.3)",
            duration=30.0,
            ref_fn=lambda t: figure8_reference(t, amplitude=1.0, period=10.0),
            pass_criteria=PassCriteria(rms_position_error=0.05),
            initial_altitude=1.5,
        )
    if sid == ScenarioID.MASS_STEP_HOVER:
        return Scenario(
            id=sid, name="Mass Step at Hover",
            description="Hover + payload addition at t=5 s (docs §3.4)",
            duration=20.0,
            ref_fn=hover_reference,
            payload_events=[PayloadEvent(t_change=5.0, delta_mass=0.5)],
            pass_criteria=PassCriteria(max_altitude_drop=0.2, reconvergence_time=5.0),
            initial_altitude=1.5,
        )
    if sid == ScenarioID.MASS_STEP_TRAJECTORY:
        return Scenario(
            id=sid, name="Mass Step During Trajectory",
            description="Figure-8 + add 0.3 kg at t=10 s, remove at t=20 s (docs §3.5)",
            duration=35.0,
            ref_fn=lambda t: figure8_reference(t, amplitude=1.0, period=10.0),
            payload_events=[
                PayloadEvent(t_change=10.0, delta_mass=0.3),
                PayloadEvent(t_change=20.0, delta_mass=-0.3),
            ],
            pass_criteria=PassCriteria(rms_position_error=0.15),
            initial_altitude=1.5,
        )
    if sid == ScenarioID.WIND_DISTURBANCE:
        return Scenario(
            id=sid, name="Wind Disturbance",
            description="Hover with sinusoidal wind disturbance (docs §3.6)",
            duration=30.0,
            ref_fn=hover_reference,
            disturbance_fn=_sinusoidal_wind(d_max=2.0, T_d=5.0),
            pass_criteria=PassCriteria(max_position_error=0.5),
            initial_altitude=1.5,
        )
    raise ValueError(f"Unknown ScenarioID: {sid}")


ALL_SCENARIOS = list(ScenarioID)
