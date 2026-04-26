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
from .sim.pybullet_backend import QuadrotorPyBullet, PayloadMode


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
    dict with all logged arrays (legacy-compatible keys from main.py).
    Includes 'true_mass_final' (float) — the true plant mass at end of run
    (may differ from vehicle.true_mass_kg when payload events are present).
    """
    dt = sim.dt
    duration = scenario.duration
    n = int(duration / dt) + 1
    t_arr = np.linspace(0.0, duration, n)

    # Mutable copy of vehicle for payload events
    veh = copy.copy(vehicle)

    # BUG FIX: initialise position at the trajectory starting point so that
    # e_p(0) = 0 for every scenario.  The old code used [0, 0, initial_altitude]
    # which mismatches flat_reference(0).p_d = [0, 0.311, 1.2] for
    # BASELINE_SINUSOID, creating a large initial error that saturates thrust
    # from step 0.
    p0 = np.array(scenario.ref_fn(0.0).p_d, dtype=float)
    state = VehicleState(
        p=p0.copy(), v=np.zeros(3), R=np.eye(3), Omega=np.zeros(3)
    )

    # FIX A: seed adaptive estimates at the true plant values so the
    # adaptation loop starts at the correct operating point instead of
    # fighting the nominal/true mismatch from step 0.
    adaptive = AdaptiveState(
        theta_hat_T=1.0 / vehicle.true_mass_kg,
        Theta_hat_R=1.0 / vehicle.true_inertia_kgm2.copy(),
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

        # Use current true mass for the feedforward so ff.T_ff is physically
        # meaningful (and consistent with what the PyBullet backend does).
        ff = flatness_map(ref, mass=veh.true_mass_kg,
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
            # Disturbance: d_p is acceleration [m/s²], d_tau is torque [N·m].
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

            state = step_dynamics(
                state, rot_out, veh, dt, gravity=sim.gravity, d_p=d_p, d_tau=d_tau
            )

    result = logger.to_dict()

    # Expose final true mass so callers can compute correct adaptation metrics.
    result["true_mass_final"] = float(veh.true_mass_kg)

    # Add parameter-error history (vs final true values)
    theta_T_true = 1.0 / veh.true_mass_kg
    theta_R_true = 1.0 / vehicle.true_inertia_kgm2
    err_T = np.abs(result["theta_T_hist"] - theta_T_true)
    err_R = np.linalg.norm(result["theta_R_hist"] - theta_R_true, axis=1)
    result["param_err"] = np.sqrt(err_T ** 2 + err_R ** 2)

    return result


def run_experiment_pybullet(
    scenario: Scenario,
    vehicle: VehicleConfig,
    ctrl: ControllerConfig,
    sim: SimConfig,
    robust: RobustMethod = "none",
    robust_param: float = 0.0,
    use_gui: bool = False,
) -> dict:
    """Run one closed-loop PyBullet simulation episode.

    Uses the same controller and logging contracts as run_experiment().
    Includes 'true_mass_final' in returned dict (matching ODE contract).
    """
    dt_ctrl = sim.dt
    duration = scenario.duration
    n = int(duration / dt_ctrl) + 1
    t_arr = np.linspace(0.0, duration, n)

    # FIX A: seed at true values (same as ODE backend).
    adaptive = AdaptiveState(
        theta_hat_T=1.0 / vehicle.true_mass_kg,
        Theta_hat_R=1.0 / vehicle.true_inertia_kgm2.copy(),
    )
    trans_ctrl = TranslationalMRAC(vehicle, ctrl)
    rot_ctrl = RotationalMRAC(vehicle, ctrl)
    logger = SimLogger(n)

    payload_events = sorted(scenario.payload_events, key=lambda e: e.t_change)
    payload_idx = 0

    # Run the physics backend at least as fast as the control loop.
    dt_sim = min(0.001, dt_ctrl)
    substeps = max(1, int(round(dt_ctrl / dt_sim)))
    plant = QuadrotorPyBullet(
        vehicle=vehicle,
        dt_sim=dt_sim,
        payload_mode=PayloadMode.RIGIDLY_MOUNTED,
        use_gui=use_gui,
    )
    plant.connect()
    # BUG FIX: start at the trajectory's initial position so e_p(0) = 0.
    # Previously used [0, 0, initial_altitude] which mismatches trajectories
    # whose starting point is not at the world origin (e.g. BASELINE_SINUSOID
    # starts at [0, 0.311, 1.2] but initial_altitude was 0.9).
    p0 = np.array(scenario.ref_fn(0.0).p_d, dtype=float)
    plant.reset_state(p0)
    current_mass = float(vehicle.true_mass_kg)
    try:
        for k, tk in enumerate(t_arr):
            while (payload_idx < len(payload_events)
                   and tk >= payload_events[payload_idx].t_change):
                delta_m = payload_events[payload_idx].delta_mass
                plant.set_payload(delta_m)
                current_mass += delta_m
                payload_idx += 1

            state = plant.get_state()
            ref = scenario.ref_fn(tk)
            ref_n1 = scenario.ref_fn(min(tk + dt_ctrl, duration))
            ref_n2 = scenario.ref_fn(min(tk + 2.0 * dt_ctrl, duration))

            # Use current_mass for feedforward (consistent with ODE path).
            ff = flatness_map(ref, mass=current_mass,
                              ref_next=ref_n1, ref_next2=ref_n2, dt=dt_ctrl)

            trans_out, adaptive = trans_ctrl.compute(
                state, ref, ff, adaptive, dt_ctrl, robust=robust, robust_param=robust_param
            )
            T_cmd = trans_out.T_cmd

            if trans_out.t_cmd_vec is not None:
                ff.R_d = rotation_from_thrust_vector(trans_out.t_cmd_vec, ref.psi_d)

            rot_out, adaptive = rot_ctrl.compute(
                state, ff, T_cmd, adaptive, dt_ctrl, robust=robust, robust_param=robust_param
            )

            e_p = state.p - ref.p_d
            e_v = state.v - ref.v_d
            e_R = 0.5 * vee(ff.R_d.T @ state.R - state.R.T @ ff.R_d)
            e_Omega = state.Omega - state.R.T @ ff.R_d @ ff.Omega_d
            logger.record(tk, state, ref, ff.R_d, rot_out, adaptive, e_p, e_v, e_R, e_Omega)

            if k < n - 1:
                # d_p is acceleration [m/s²]; multiply by mass to get force [N] for PyBullet.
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

                plant.apply_disturbance(current_mass * d_p, d_tau)
                plant.step(rot_out, n_substeps=substeps)
    finally:
        plant.disconnect()

    result = logger.to_dict()
    result["true_mass_final"] = float(current_mass)

    theta_T_true = 1.0 / current_mass
    theta_R_true = 1.0 / vehicle.true_inertia_kgm2
    err_T = np.abs(result["theta_T_hist"] - theta_T_true)
    err_R = np.linalg.norm(result["theta_R_hist"] - theta_R_true, axis=1)
    result["param_err"] = np.sqrt(err_T ** 2 + err_R ** 2)
    return result
