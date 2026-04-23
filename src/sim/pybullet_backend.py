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
        # Note: URDF rotor links are visual; aggregate thrust/torque are
        # applied to the base body in this backend.
        # Rotor index convention:
        #   F0: +x (CCW), F1: +y (CW), F2: -x (CCW), F3: -y (CW)
        # τ_x = l(F1 - F3), τ_y = l(-F0 + F2), τ_z = k_q(F0 - F1 + F2 - F3)
        l = vehicle.arm_length_m
        # Aerodynamic yaw moment per rotor force: c_tau = tau_i / F_i.
        # k_thrust and k_torque are usually given per-omega^2, so their
        # ratio gives a consistent force-to-torque map.
        k_t = max(float(vehicle.k_thrust), 1e-12)
        c_tau = float(vehicle.k_torque) / k_t
        self._Gamma = np.array([
            [1.0,       1.0,       1.0,       1.0],
            [0.0,       l,         0.0,      -l],
            [-l,        0.0,       l,         0.0],
            [c_tau,    -c_tau,     c_tau,    -c_tau],
        ])
        self._Gamma_inv = np.linalg.pinv(self._Gamma)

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
        """Reset base pose and zero base velocity."""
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

    # ------------------------------------------------------------------
    # State / stepping
    # ------------------------------------------------------------------

    def get_state(self) -> VehicleState:
        """Read position, velocity, orientation from PyBullet."""
        client, body_id = self._require_connected()
        pos, orn = pb.getBasePositionAndOrientation(
            body_id, physicsClientId=client
        )
        lin_vel, ang_vel = pb.getBaseVelocity(
            body_id, physicsClientId=client
        )
        R = np.array(pb.getMatrixFromQuaternion(orn)).reshape(3, 3)
        return VehicleState(
            p=np.array(pos, dtype=float),
            v=np.array(lin_vel, dtype=float),
            R=R,
            Omega=np.array(ang_vel, dtype=float),
        )

    def _control_to_rotor_forces(self, control: ControlOutput) -> NDArray:
        """Map (T_cmd, tau_cmd) → 4 rotor force commands via Γ⁻¹."""
        u = np.array([control.T_cmd, *control.tau_cmd])
        F_cmd = self._Gamma_inv @ u
        return np.clip(F_cmd, 0.0, None)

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
        # Rotor force commands (clipped to ≥ 0)
        F_cmd = self._control_to_rotor_forces(control)

        for _ in range(n_substeps):
            # Update motor lag with the fixed physics time-step each substep
            F_actual = self._motor.step(F_cmd, self.dt_sim)

            # Reconstruct effective thrust and torque
            u_actual = self._Gamma @ F_actual
            T_actual = float(u_actual[0])
            tau_actual = u_actual[1:4]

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
