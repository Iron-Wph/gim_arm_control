"""Gravity compensation using Pinocchio dynamics."""

from typing import Optional

import numpy as np
import pinocchio as pin

from ..constants import ARM6_PEAK_TORQUES, ARM6_VELOCITY_LIMITS
from ..utils.urdf_loader import get_default_urdf_path, load_arm6_model


class GravityCompensator:
    """
    Computes gravity compensation torques using Pinocchio.

    This class computes the torques required to compensate for gravity
    acting on the robot. It can optionally include Coriolis/centrifugal
    terms and inertial terms for more complete dynamics compensation.

    Example:
        >>> from gim_arm_control.dynamics import GravityCompensator
        >>> import numpy as np
        >>> gc = GravityCompensator.from_urdf()
        >>> q = np.zeros(6)
        >>> tau_gravity = gc.compute(q)
    """

    def __init__(
        self,
        model: pin.Model,
        data: pin.Data,
        gravity_scale: float = 1.0,
        torque_limits: Optional[np.ndarray] = None,
        torque_limit: float = 0.0,
        torque_limit_ratio: float = 0.8,
        velocity_limits: Optional[np.ndarray] = None,
        peak_torques: Optional[np.ndarray] = None,
    ):
        """
        Initialize the gravity compensator.

        Args:
            model: Pinocchio model.
            data: Pinocchio data.
            gravity_scale: Scale factor for gravity (1.0 = full compensation).
            torque_limits: Optional torque limits for clamping output (legacy).
            torque_limit: Absolute torque limit in Nm (0.0 = use ratio instead).
            torque_limit_ratio: Ratio of peak torque to use as limit (default 0.8).
            velocity_limits: Optional per-joint velocity limits (rad/s).
            peak_torques: Per-joint peak torques (Nm). Defaults to ARM6_PEAK_TORQUES.
        """
        self.model = model
        self.data = data
        self.gravity_scale = gravity_scale
        self.torque_limits = torque_limits
        self.torque_limit = torque_limit
        self.torque_limit_ratio = torque_limit_ratio
        self.nv = model.nv

        # Peak torques for ratio-based limiting
        if peak_torques is not None:
            self.peak_torques = np.asarray(peak_torques, dtype=np.float64)
        else:
            # Use default ARM6 peak torques, truncate/pad if needed
            self.peak_torques = ARM6_PEAK_TORQUES[:self.nv].copy()
            if len(self.peak_torques) < self.nv:
                # Pad with last value if model has more joints
                pad_val = self.peak_torques[-1] if len(self.peak_torques) > 0 else 10.0
                self.peak_torques = np.concatenate([
                    self.peak_torques,
                    np.full(self.nv - len(self.peak_torques), pad_val)
                ])

        # Velocity limits
        if velocity_limits is not None:
            self.velocity_limits = np.asarray(velocity_limits, dtype=np.float64)
        else:
            # Use default ARM6 velocity limits, truncate/pad if needed
            self.velocity_limits = ARM6_VELOCITY_LIMITS[:self.nv].copy()
            if len(self.velocity_limits) < self.nv:
                pad_val = self.velocity_limits[-1] if len(self.velocity_limits) > 0 else 1.0
                self.velocity_limits = np.concatenate([
                    self.velocity_limits,
                    np.full(self.nv - len(self.velocity_limits), pad_val)
                ])

    @classmethod
    def from_urdf(
        cls,
        urdf_path: Optional[str] = None,
        gravity_scale: float = 1.0,
        torque_limits: Optional[np.ndarray] = None,
        torque_limit: float = 0.0,
        torque_limit_ratio: float = 0.8,
        velocity_limits: Optional[np.ndarray] = None,
        peak_torques: Optional[np.ndarray] = None,
    ) -> "GravityCompensator":
        """
        Create a GravityCompensator from a URDF file.

        Args:
            urdf_path: Path to URDF file. If None, uses default ARM6 URDF.
            gravity_scale: Scale factor for gravity (1.0 = full compensation).
            torque_limits: Optional torque limits for clamping output (legacy).
            torque_limit: Absolute torque limit in Nm (0.0 = use ratio instead).
            torque_limit_ratio: Ratio of peak torque to use as limit (default 0.8).
            velocity_limits: Optional per-joint velocity limits (rad/s).
            peak_torques: Per-joint peak torques (Nm).

        Returns:
            GravityCompensator instance.
        """
        if urdf_path is None:
            urdf_path = get_default_urdf_path()
        model, data = load_arm6_model(urdf_path)
        return cls(
            model,
            data,
            gravity_scale=gravity_scale,
            torque_limits=torque_limits,
            torque_limit=torque_limit,
            torque_limit_ratio=torque_limit_ratio,
            velocity_limits=velocity_limits,
            peak_torques=peak_torques,
        )

    def _apply_torque_limits(self, tau: np.ndarray) -> np.ndarray:
        """
        Apply torque limits matching ROS2 logic.

        If torque_limit > 0, uses that as the absolute limit.
        Otherwise, uses torque_limit_ratio * peak_torques per joint.

        Args:
            tau: Input torque vector (Nm), shape (nv,).

        Returns:
            Clamped torque vector, shape (nv,).
        """
        # Legacy torque_limits takes precedence if set
        if self.torque_limits is not None:
            return np.clip(tau, -self.torque_limits, self.torque_limits)

        # Skip if no limiting configured
        if self.torque_limit <= 0.0 and self.torque_limit_ratio <= 0.0:
            return tau

        clamped = np.zeros_like(tau)
        for i in range(len(tau)):
            peak = self.peak_torques[i] if i < len(self.peak_torques) else 10.0
            if self.torque_limit > 0.0:
                limit = self.torque_limit
            else:
                limit = self.torque_limit_ratio * peak
            clamped[i] = np.clip(tau[i], -limit, limit)
        return clamped

    def compute(
        self,
        q: np.ndarray,
        dq: Optional[np.ndarray] = None,
        ddq: Optional[np.ndarray] = None,
        include_coriolis: bool = False,
        include_inertia: bool = False,
    ) -> np.ndarray:
        """
        Compute gravity compensation torques.

        Args:
            q: Joint positions (radians), shape (nv,).
            dq: Joint velocities (rad/s), shape (nv,). Required if include_coriolis=True.
            ddq: Joint accelerations (rad/s^2), shape (nv,). Required if include_inertia=True.
            include_coriolis: If True, include Coriolis/centrifugal terms.
            include_inertia: If True, include inertia matrix term (M * ddq).

        Returns:
            Torque vector for gravity compensation, shape (nv,).

        Raises:
            ValueError: If dq/ddq not provided when required.
        """
        q = np.asarray(q, dtype=np.float64)

        if include_coriolis or include_inertia:
            if dq is None:
                raise ValueError("dq is required when include_coriolis or include_inertia is True")
            dq = np.asarray(dq, dtype=np.float64)

        if include_inertia:
            if ddq is None:
                raise ValueError("ddq is required when include_inertia is True")
            ddq = np.asarray(ddq, dtype=np.float64)

        # Compute gravity torques
        tau = pin.computeGeneralizedGravity(self.model, self.data, q).copy()
        tau *= self.gravity_scale

        # Add Coriolis/centrifugal terms if requested
        if include_coriolis:
            # nonLinearEffects computes C(q, dq) * dq + g(q)
            nle = pin.nonLinearEffects(self.model, self.data, q, dq)
            # Subtract gravity (already computed) to get just Coriolis
            g = pin.computeGeneralizedGravity(self.model, self.data, q)
            coriolis = nle - g
            tau += coriolis

        # Add inertia term if requested
        if include_inertia:
            # Compute mass matrix
            M = pin.crba(self.model, self.data, q)
            tau += M @ ddq

        # Apply torque limits
        tau = self._apply_torque_limits(tau)

        return tau

    def compute_gravity_only(self, q: np.ndarray) -> np.ndarray:
        """
        Compute pure gravity compensation torques (no Coriolis or inertia).

        This is a convenience method equivalent to compute(q) with defaults.

        Args:
            q: Joint positions (radians), shape (nv,).

        Returns:
            Gravity compensation torques, shape (nv,).
        """
        q = np.asarray(q, dtype=np.float64)
        tau = pin.computeGeneralizedGravity(self.model, self.data, q).copy()
        tau *= self.gravity_scale

        # Apply torque limits
        tau = self._apply_torque_limits(tau)

        return tau

    def compute_full_dynamics(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        ddq: np.ndarray,
    ) -> np.ndarray:
        """
        Compute full inverse dynamics torques (M*ddq + C*dq + g).

        Uses the Recursive Newton-Euler Algorithm (RNEA).

        Args:
            q: Joint positions (radians), shape (nv,).
            dq: Joint velocities (rad/s), shape (nv,).
            ddq: Joint accelerations (rad/s^2), shape (nv,).

        Returns:
            Full dynamics torques, shape (nv,).
        """
        q = np.asarray(q, dtype=np.float64)
        dq = np.asarray(dq, dtype=np.float64)
        ddq = np.asarray(ddq, dtype=np.float64)

        tau = pin.rnea(self.model, self.data, q, dq, ddq).copy()

        # Apply torque limits
        tau = self._apply_torque_limits(tau)

        return tau

    def get_mass_matrix(self, q: np.ndarray) -> np.ndarray:
        """
        Compute the joint-space mass matrix M(q).

        Args:
            q: Joint positions (radians), shape (nv,).

        Returns:
            Mass matrix, shape (nv, nv).
        """
        q = np.asarray(q, dtype=np.float64)
        return pin.crba(self.model, self.data, q).copy()

    def get_coriolis_matrix(self, q: np.ndarray, dq: np.ndarray) -> np.ndarray:
        """
        Compute the Coriolis matrix C(q, dq).

        Note: Pinocchio computes C(q, dq) * dq directly via nonLinearEffects.
        This method computes an approximation using finite differences.

        Args:
            q: Joint positions (radians), shape (nv,).
            dq: Joint velocities (rad/s), shape (nv,).

        Returns:
            Coriolis matrix, shape (nv, nv).
        """
        q = np.asarray(q, dtype=np.float64)
        dq = np.asarray(dq, dtype=np.float64)

        # Use computeCoriolisMatrix if available (Pinocchio >= 2.6)
        return pin.computeCoriolisMatrix(self.model, self.data, q, dq).copy()
