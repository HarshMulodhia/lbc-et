"""Payload-robust vertical control for a quadrotor.

The controller tracks desired altitude while adapting its internal
mass estimate to compensate for unknown payload changes.
"""

from __future__ import annotations

from dataclasses import dataclass

_MIN_ACCEL_DENOMINATOR = 1e-6


@dataclass
class PayloadAwareController:
    """PD altitude controller with online payload (mass) estimation."""

    base_mass_kg: float
    gravity_mps2: float = 9.81
    kp: float = 4.0
    kd: float = 2.0
    adaptation_rate: float = 0.05
    min_mass_kg: float = 0.1
    max_mass_kg: float = 20.0

    def __post_init__(self) -> None:
        self._estimated_mass_kg = self.base_mass_kg

    @property
    def estimated_mass_kg(self) -> float:
        return self._estimated_mass_kg

    def update(
        self,
        desired_altitude_m: float,
        desired_velocity_mps: float,
        measured_altitude_m: float,
        measured_velocity_mps: float,
        measured_accel_mps2: float,
        dt_s: float,
    ) -> float:
        if dt_s <= 0:
            raise ValueError("dt_s must be positive")

        altitude_error = desired_altitude_m - measured_altitude_m
        velocity_error = desired_velocity_mps - measured_velocity_mps
        desired_accel = self.kp * altitude_error + self.kd * velocity_error

        thrust_n = self._estimated_mass_kg * (self.gravity_mps2 + desired_accel)
        thrust_n = max(0.0, thrust_n)

        accel_balance = self.gravity_mps2 + measured_accel_mps2
        if accel_balance <= _MIN_ACCEL_DENOMINATOR:
            inferred_mass = self._estimated_mass_kg
        else:
            inferred_mass = thrust_n / accel_balance
        mass_error = inferred_mass - self._estimated_mass_kg
        self._estimated_mass_kg += self.adaptation_rate * mass_error * dt_s
        self._estimated_mass_kg = min(
            self.max_mass_kg, max(self.min_mass_kg, self._estimated_mass_kg)
        )

        return thrust_n
