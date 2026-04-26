"""PyBullet simulation backend (docs/05_pybullet_simulation.md §2).

Implements:
  - QuadrotorPyBullet: loads URDF, applies force/torque, steps physics at 1 kHz
  - MotorModel: first-order lag (τ_m dF_i/dt + F_i = F_i_cmd)
  - PayloadMode enum: NONE / RIGIDLY_MOUNTED / SLUNG_LOAD (scaffolded)

Install PyBullet with: pip install pybullet
"""
from __future__ import annotations
import enum
import numpy as np
from numpy.typing import NDArray
from pathlib import Path
from typing import Optional

from ..types import VehicleState, ControlOutput, VehicleConfig

_EZ = np.array([0.0, 0.0, 1.0])


class PayloadMode(enum.Enum):
    """Payload attachment modes (docs §2.4)."""
    NONE = "none"
    RIGIDLY_MOUNTED = "rigidly_mounted"
    SLUNG_LOAD = "slung_load"        # future work


try:
    import pybullet as pb
    import pybullet_data as _pb_data
    _PYBULLET_AVAILABLE = True
except ImportError:
    pb = None          # type: ignore[assignment]
    _pb_data = None    # type: ignore[assignment]
    _PYBULLET_AVAILABLE = False


class MotorModel:
    """First-order lag motor model for n_rotors rotors (docs §2.3).

    Discrete update: F_i[k+1] = F_i[k] + (dt/τ_m)(F_i_cmd - F_i[k])
    """

    def __init__(self, tau_m: float = 0.02, n_rotors: int = 4):
        self.tau_m = tau_m
        self.F = np.zeros(n_rotors)

    def step(self, F_cmd: NDArray, dt: float) -> NDArray:
        """Apply motor lag and return actual rotor forces."""
        self.F = self.F + (dt / self.tau_m) * (F_cmd - self.F)
        return self.F.copy()


class QuadrotorPyBullet:
    """PyBullet-based quadrotor plant.

    Loads assets/quadrotor.urdf (heavy-duty platform), applies T_cmd /
    tau_cmd as external force/torque at dt_sim resolution (default 1 kHz).
    Base mass/inertia are aligned with vehicle.true_* parameters at connect().

    Parameters
    ----------
    vehicle:      VehicleConfig
    urdf_path:    Path to URDF (default: <repo>/assets/quadrotor.urdf)
    dt_sim:       physics step [s]  (default 0.001 = 1 kHz)
    payload_mode: PayloadMode
    use_gui:      enable PyBullet GUI window
    """

    def __init__(
        self,
        vehicle: VehicleConfig,
        urdf_path: Optional[Path] = None,
        dt_sim: float = 0.001,
        payload_mode: PayloadMode = PayloadMode.NONE,
        use_gui: bool = False,
    ):
        if not _PYBULLET_AVAILABLE:
            raise ImportError(
                "pybullet is not installed. Run: pip install pybullet"
            )
        self.vehicle = vehicle
        self.dt_sim = dt_sim
        self.payload_mode = payload_mode
        self._use_gui = use_gui
        self._motor = MotorModel(tau_m=0.02, n_rotors=4)

        # 4-rotor plus-frame mixing matrix Γ ∈ R^{4×4}
        # rows: [F_total, τ_x, τ_y, τ_z] in terms of rotor forces F_i [N]
        l = vehicle.arm_length_m
        k_t = max(float(vehicle.k_thrust), 1e-12)
        c_tau = float(vehicle.k_torque) / k_t
        self._Gamma = np.array([
            [1.0,       1.0,       1.0,       1.0],
            [0.0,       l,         0.0,      -l],
            [-l,        0.0,       l,         0.0],
            [c_tau,    -c_tau,     c_tau,    -c_tau],
        ])
        self._Gamma_inv = np.linalg.pinv(self._Gamma)

        # FIX 1: per-rotor force upper bound from physical rotor limits.
        # F_max = k_thrust * omega_max^2  (each rotor).
        self._F_rotor_max = float(vehicle.k_thrust) * float(vehicle.max_rotor_speed_rads) ** 2

        # FIX 2: vehicle-level thrust and torque ceilings (consistent with
        # TranslationalMRAC and a sensible rotational authority).
        _g = 9.81
        self._T_max = 3.0 * float(vehicle.true_mass_kg) * _g
        # Per-axis torque limit: 2 * m * g * arm (generous but finite).
        self._tau_max = 2.0 * float(vehicle.true_mass_kg) * _g * float(vehicle.arm_length_m)

        if urdf_path is None:
            urdf_path = Path(__file__).parent.parent.parent / "assets" / "quadrotor.urdf"
        self._urdf_path = urdf_path
        self._client: Optional[int] = None
        self._body_id: Optional[int] = None

    def _require_connected(self) -> tuple[int, int]:
        if self._client is None or self._body_id is None:
            raise RuntimeError("PyBullet backend is not connected. Call connect() first.")
        return self._client, self._body_id

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def connect(self) -> None:
        """Initialise PyBullet, load plane + URDF, configure physics."""
        mode = pb.GUI if self._use_gui else pb.DIRECT
        self._client = pb.connect(mode)
        pb.setAdditionalSearchPath(_pb_data.getDataPath(),
                                   physicsClientId=self._client)
        pb.setGravity(0, 0, -9.81, physicsClientId=self._client)
        pb.setTimeStep(self.dt_sim, physicsClientId=self._client)
        pb.loadURDF("plane.urdf", physicsClientId=self._client)

        if not self._urdf_path.exists():
            raise FileNotFoundError(
                f"URDF not found: {self._urdf_path}\n"
                "Create or copy a quadrotor URDF to assets/quadrotor.urdf"
            )
        self._body_id = pb.loadURDF(
            str(self._urdf_path),
            basePosition=[0.0, 0.0, 1.5],
            physicsClientId=self._client,
        )
        pb.changeDynamics(
            self._body_id,
            -1,
            mass=float(self.vehicle.true_mass_kg),
            localInertiaDiagonal=self.vehicle.true_inertia_kgm2.tolist(),
            physicsClientId=self._client,
        )

    def disconnect(self) -> None:
        """Disconnect from PyBullet server."""
        if self._client is not None:
            pb.disconnect(physicsClientId=self._client)
            self._client = None
            self._body_id = None

    # ------------------------------------------------------------------
    # Payload
    # ------------------------------------------------------------------

    def set_payload(self, delta_mass: float) -> None:
        """Change body mass to simulate rigidly-mounted payload."""
        if self.payload_mode != PayloadMode.RIGIDLY_MOUNTED:
            raise ValueError(
                "set_payload() requires payload_mode=RIGIDLY_MOUNTED"
            )
        if self._body_id is None:
            raise RuntimeError("Call connect() before set_payload()")
        dyn = pb.getDynamicsInfo(self._body_id, -1,
                                 physicsClientId=self._client)
        new_mass = float(dyn[0]) + delta_mass
        pb.changeDynamics(
            self._body_id, -1,
            mass=max(new_mass, 0.1),
            physicsClientId=self._client,
        )

    def reset_state(self, position: NDArray) -> None:
        """Reset base pose, zero base velocity, and pre-spool motors to hover.

        The MotorModel integrates from its current F state each substep.
        If F starts at zero (the default), the drone free-falls for the
        entire motor time-constant transient (~5 × τ_m = 0.1 s) before
        developing enough thrust to hover.  With the 10 substeps per
        control step used in the scenario runner this causes an immediate
        ground strike on the first step.

        Fix: seed F to the per-rotor hover equilibrium so T_actual ≈ mg
        from the very first substep.
        """
        client, body_id = self._require_connected()
        quat = [0.0, 0.0, 0.0, 1.0]
        pb.resetBasePositionAndOrientation(
            body_id,
            np.asarray(position, dtype=float).tolist(),
            quat,
            physicsClientId=client,
        )
        pb.resetBaseVelocity(
            body_id,
            linearVelocity=[0.0, 0.0, 0.0],
            angularVelocity=[0.0, 0.0, 0.0],
            physicsClientId=client,
        )
        # Pre-spool motors to hover equilibrium: each of the 4 rotors
        # carries 1/4 of the total hover thrust (m * g).
        hover_F_per_rotor = float(self.vehicle.true_mass_kg) * 9.81 / 4.0
        self._motor.F = np.ones(4) * hover_F_per_rotor

    # ------------------------------------------------------------------
    # State / stepping
    # ------------------------------------------------------------------

    def get_state(self) -> VehicleState:
        """Read position, velocity, orientation from PyBullet.

        NOTE: pb.getBaseVelocity() returns angular velocity in the WORLD
        frame, but the controller (error computation, feedforward torque,
        and adaptive update) all expect Omega in the BODY frame.
        Transform: Omega_body = R^T @ Omega_world.
        Linear velocity is already in world frame, which matches what the
        controller expects for state.v.
        """
        client, body_id = self._require_connected()
        pos, orn = pb.getBasePositionAndOrientation(
            body_id, physicsClientId=client
        )
        lin_vel, ang_vel = pb.getBaseVelocity(
            body_id, physicsClientId=client
        )
        R = np.array(pb.getMatrixFromQuaternion(orn)).reshape(3, 3)
        # BUG FIX: ang_vel from PyBullet is in world frame; rotate to body frame.
        Omega_body = R.T @ np.array(ang_vel, dtype=float)
        return VehicleState(
            p=np.array(pos, dtype=float),
            v=np.array(lin_vel, dtype=float),
            R=R,
            Omega=Omega_body,
        )

    def _control_to_rotor_forces(self, control: ControlOutput) -> NDArray:
        """Map (T_cmd, tau_cmd) → 4 rotor force commands via Γ⁻¹.

        FIX: clip rotor forces to [0, F_rotor_max] (not just ≥ 0) so that
        large torque commands cannot produce arbitrarily large rotor forces
        that sum to an unbounded net thrust after mixing.
        """
        # FIX 2a: saturate tau_cmd per-axis before inverse mixing so that
        # huge geometric feedback errors (during divergence) do not escape
        # into the actuator model.
        tau_sat = np.clip(control.tau_cmd, -self._tau_max, self._tau_max)
        u = np.array([control.T_cmd, *tau_sat])
        F_cmd = self._Gamma_inv @ u
        # FIX 1: clip both below (≥0) and above (≤F_rotor_max).
        return np.clip(F_cmd, 0.0, self._F_rotor_max)

    def apply_disturbance(self, force_world: NDArray, torque_body: NDArray) -> None:
        """Apply disturbance wrench once (for the next simulation step)."""
        client, body_id = self._require_connected()
        pb.applyExternalForce(
            body_id,
            -1,
            forceObj=np.asarray(force_world, dtype=float).tolist(),
            posObj=[0.0, 0.0, 0.0],
            flags=pb.WORLD_FRAME,
            physicsClientId=client,
        )
        pb.applyExternalTorque(
            body_id,
            -1,
            torqueObj=np.asarray(torque_body, dtype=float).tolist(),
            flags=pb.LINK_FRAME,
            physicsClientId=client,
        )

    def step(self, control: ControlOutput, n_substeps: int = 1) -> VehicleState:
        """Apply control and advance physics.

        Applies lagged thrust as a world-frame body force and lagged
        torque as a body-frame torque, then calls stepSimulation.

        The motor model is updated once per physics substep (dt = dt_sim)
        so that the effective motor time constant is independent of
        n_substeps.

        Parameters
        ----------
        control:    ControlOutput
        n_substeps: physics substeps per control call

        Returns
        -------
        VehicleState after stepping
        """
        client, body_id = self._require_connected()
        # Rotor force commands (clipped to [0, F_rotor_max])
        F_cmd = self._control_to_rotor_forces(control)

        for _ in range(n_substeps):
            # Update motor lag with the fixed physics time-step each substep
            F_actual = self._motor.step(F_cmd, self.dt_sim)

            # Reconstruct effective thrust and torque from physical rotor forces
            u_actual = self._Gamma @ F_actual
            # FIX 3: cap reconstructed thrust at the same ceiling used by
            # TranslationalMRAC so no energy source outside the controller
            # can push the vehicle to infinity.
            T_actual = float(np.clip(u_actual[0], 0.0, self._T_max))
            tau_actual = np.clip(u_actual[1:4], -self._tau_max, self._tau_max)

            # Read current orientation for world-frame thrust direction
            state = self.get_state()
            thrust_world = (state.R @ (T_actual * _EZ)).tolist()

            pb.applyExternalForce(
                body_id, -1,
                forceObj=thrust_world,
                posObj=[0.0, 0.0, 0.0],
                flags=pb.WORLD_FRAME,
                physicsClientId=client,
            )
            pb.applyExternalTorque(
                body_id, -1,
                torqueObj=tau_actual.tolist(),
                flags=pb.LINK_FRAME,
                physicsClientId=client,
            )
            pb.stepSimulation(physicsClientId=client)

        return self.get_state()
