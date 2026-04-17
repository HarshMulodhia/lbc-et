"""Simulation logger.

Records all signals at simulation rate, matching the schema from
docs/05_pybullet_simulation.md §5.
"""
from __future__ import annotations
import numpy as np
from numpy.typing import NDArray

from ..types import VehicleState, ControlOutput, AdaptiveState, FlatReference


class SimLogger:
    """Accumulates per-step simulation signals into numpy arrays."""

    def __init__(self, n_steps: int):
        self.n = n_steps
        self.k = 0
        self.t = np.zeros(n_steps)
        self.p = np.zeros((n_steps, 3))
        self.v = np.zeros((n_steps, 3))
        self.R = np.zeros((n_steps, 3, 3))
        self.Omega = np.zeros((n_steps, 3))
        self.p_d = np.zeros((n_steps, 3))
        self.R_d = np.zeros((n_steps, 3, 3))
        self.T_cmd = np.zeros(n_steps)
        self.tau = np.zeros((n_steps, 3))
        self.theta_hat_T = np.zeros(n_steps)
        self.Theta_hat_R = np.zeros((n_steps, 3))
        self.e_p = np.zeros((n_steps, 3))
        self.e_v = np.zeros((n_steps, 3))
        self.e_R = np.zeros((n_steps, 3))
        self.e_Omega = np.zeros((n_steps, 3))

    def record(
        self,
        t: float,
        state: VehicleState,
        ref: FlatReference,
        R_d: NDArray,
        control: ControlOutput,
        adaptive: AdaptiveState,
        e_p: NDArray,
        e_v: NDArray,
        e_R: NDArray,
        e_Omega: NDArray,
    ) -> None:
        """Record one step."""
        k = self.k
        if k >= self.n:
            return
        self.t[k] = t
        self.p[k] = state.p
        self.v[k] = state.v
        self.R[k] = state.R
        self.Omega[k] = state.Omega
        self.p_d[k] = ref.p_d
        self.R_d[k] = R_d
        self.T_cmd[k] = control.T_cmd
        self.tau[k] = control.tau_cmd
        self.theta_hat_T[k] = adaptive.theta_hat_T
        self.Theta_hat_R[k] = adaptive.Theta_hat_R
        self.e_p[k] = e_p
        self.e_v[k] = e_v
        self.e_R[k] = e_R
        self.e_Omega[k] = e_Omega
        self.k += 1

    def to_dict(self) -> dict:
        """Return dict of all logged arrays (legacy-compatible keys from main.py)."""
        n = self.k
        e_z = self.p[:n, 2] - self.p_d[:n, 2]
        e_R_norm = np.linalg.norm(self.e_R[:n], axis=1)
        e_Omega_norm = np.linalg.norm(self.e_Omega[:n], axis=1)

        t = self.t[:n]
        p_d_z = self.p_d[:n, 2]
        xm_v = np.gradient(p_d_z, t) if n > 1 else np.zeros(n)

        return dict(
            t=t,
            p=self.p[:n],
            v=self.v[:n],
            R=self.R[:n],
            Omega=self.Omega[:n],
            p_d=self.p_d[:n],
            R_d=self.R_d[:n],
            T_cmd=self.T_cmd[:n],
            tau=self.tau[:n],
            theta_hat_T=self.theta_hat_T[:n],
            Theta_hat_R=self.Theta_hat_R[:n],
            e_p=self.e_p[:n],
            e_v=self.e_v[:n],
            e_R=self.e_R[:n],
            e_Omega=self.e_Omega[:n],
            e_R_norm=e_R_norm,
            e_Omega_norm=e_Omega_norm,
            # Legacy keys
            x=np.column_stack([self.p[:n, 2], self.v[:n, 2]]),
            xm=np.column_stack([p_d_z, xm_v]),
            e=e_z,
            u=self.T_cmd[:n],
            r=p_d_z,
            Kx_hist=np.column_stack([
                self.theta_hat_T[:n],
                np.linalg.norm(self.Theta_hat_R[:n], axis=1),
            ]),
            Kr_hist=self.theta_hat_T[:n],
            Theta_hist=self.Theta_hat_R[:n],
            theta_T_hist=self.theta_hat_T[:n],
            theta_R_hist=self.Theta_hat_R[:n],
        )
