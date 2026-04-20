"""Experiment runner: orchestrates one closed-loop simulation episode.

Entry point: run_experiment()
"""
from __future__ import annotations
import copy
import numpy as np
from numpy.typing import NDArray
from typing import Optional

from .types import (
    VehicleState, VehicleConfig, ControllerConfig, SimConfig,
    AdaptiveState, ControlOutput,
)
from .flatness import flatness_map, rotation_from_thrust_vector
from .controllers import TranslationalMRAC, RotationalMRAC, RobustMethod
from .dynamics import step_dynamics
from .scenarios import Scenario
from .utils.logger import SimLogger
from .utils.math_utils import vee


def run_experiment(
    scenario: Scenario,
    vehicle: VehicleConfig,
    ctrl: ControllerConfig,
    sim: SimConfig,
    robust: RobustMethod = "none",
    robust_param: float = 0.0,
) -> dict:
    """Run one closed-loop ODE simulation episode.

    Parameters
    ----------
    scenario:     Scenario (trajectory, payload events, disturbances)
    vehicle:      VehicleConfig (nominal + true parameters)
    ctrl:         ControllerConfig (gains, projection bounds)
    sim:          SimConfig (dt, duration – duration overridden by scenario)
    robust:       "none" | "deadzone" | "sigma"
    robust_param: ε (deadzone) or σ (sigma-mod) value

    Returns
    -------
    dict with all logged arrays (legacy-compatible keys from main.py)
    """
    dt = sim.dt
    duration = scenario.duration
    n = int(duration / dt) + 1
    t_arr = np.linspace(0.0, duration, n)

    # Mutable copy of vehicle for payload events
    veh = copy.copy(vehicle)

    # Initial state
    p0 = np.array([0.0, 0.0, scenario.initial_altitude])
    state = VehicleState(
        p=p0.copy(), v=np.zeros(3), R=np.eye(3), Omega=np.zeros(3)
    )

    # Initial adaptive state (nominal values)
    adaptive = AdaptiveState(
        theta_hat_T=1.0 / vehicle.mass_kg,
        Theta_hat_R=1.0 / vehicle.inertia_kgm2.copy(),
    )

    trans_ctrl = TranslationalMRAC(vehicle, ctrl)
    rot_ctrl = RotationalMRAC(vehicle, ctrl)
    logger = SimLogger(n)

    # Sort payload events by time
    payload_events = sorted(scenario.payload_events, key=lambda e: e.t_change)
    payload_idx = 0

    for k, tk in enumerate(t_arr):
        # Apply payload events at their scheduled times
        while (payload_idx < len(payload_events)
               and tk >= payload_events[payload_idx].t_change):
            veh = copy.copy(veh)
            veh.true_mass_kg = float(veh.true_mass_kg + payload_events[payload_idx].delta_mass)
            payload_idx += 1

        # Flat reference at current and next two steps (for Ω_d, dΩ_d)
        ref = scenario.ref_fn(tk)
        ref_n1 = scenario.ref_fn(min(tk + dt, duration))
        ref_n2 = scenario.ref_fn(min(tk + 2.0 * dt, duration))

        # Flatness map
        ff = flatness_map(ref, mass=vehicle.mass_kg,
                          ref_next=ref_n1, ref_next2=ref_n2, dt=dt)

        # Outer loop: translational MRAC → T_cmd
        trans_out, adaptive = trans_ctrl.compute(
            state, ref, ff, adaptive, dt, robust=robust, robust_param=robust_param
        )
        T_cmd = trans_out.T_cmd

        # Use commanded thrust vector to define desired attitude for feedback
        if trans_out.t_cmd_vec is not None:
            ff.R_d = rotation_from_thrust_vector(trans_out.t_cmd_vec, ref.psi_d)

        # Inner loop: rotational MRAC → tau_cmd
        rot_out, adaptive = rot_ctrl.compute(
            state, ff, T_cmd, adaptive, dt, robust=robust, robust_param=robust_param
        )

        # Errors for logging
        e_p = state.p - ref.p_d
        e_v = state.v - ref.v_d
        e_R = 0.5 * vee(ff.R_d.T @ state.R - state.R.T @ ff.R_d)
        e_Omega = state.Omega - state.R.T @ ff.R_d @ ff.Omega_d

        logger.record(tk, state, ref, ff.R_d, rot_out, adaptive,
                      e_p, e_v, e_R, e_Omega)

        if k < n - 1:
            # Disturbance forces/torques
            if scenario.disturbance_fn is not None:
                out = scenario.disturbance_fn(tk)
                if isinstance(out, tuple) and len(out) == 2:
                    d_p = np.asarray(out[0], dtype=float)
                    d_tau = np.asarray(out[1], dtype=float)
                else:
                    d_p = np.asarray(out, dtype=float)
                    d_tau = np.zeros(3)
            else:
                d_p, d_tau = np.zeros(3), np.zeros(3)

            state = step_dynamics(state, rot_out, veh, dt, d_p=d_p, d_tau=d_tau)

    result = logger.to_dict()

    # Add parameter-error history (vs final true values)
    theta_T_true = 1.0 / veh.true_mass_kg
    theta_R_true = 1.0 / vehicle.true_inertia_kgm2
    err_T = np.abs(result["theta_T_hist"] - theta_T_true)
    err_R = np.linalg.norm(result["theta_R_hist"] - theta_R_true, axis=1)
    result["param_err"] = np.sqrt(err_T ** 2 + err_R ** 2)

    return result
