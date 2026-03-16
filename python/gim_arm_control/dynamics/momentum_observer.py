"""Momentum observer for external torque estimation using Pinocchio."""

from typing import Optional

import numpy as np
import pinocchio as pin

from ..constants import (
    DEFAULT_COULOMB_FRICTION,
    DEFAULT_VISCOUS_FRICTION,
    DEFAULT_COULOMB_DEADBAND,
)
from ..utils.urdf_loader import get_default_urdf_path, load_arm6_model


class MomentumObserver:
    """
    Momentum-based observer for estimating external joint torques.

    This class implements a generalized momentum observer that can estimate
    external torques acting on the robot. It uses the relationship between
    generalized momentum and applied torques to detect disturbances.

    The algorithm:
        p = M(q) * dq  (generalized momentum)
        dp/dt = tau_measured - nle(q, dq) + tau_ext

    By integrating and comparing with measured momentum, we can estimate tau_ext.

    Reference:
        De Luca, A., et al. "Collision detection and safe reaction with the
        DLR-III lightweight robot arm." IROS 2006.

    Example:
        >>> from gim_arm_control.dynamics import MomentumObserver
        >>> import numpy as np
        >>> observer = MomentumObserver.from_urdf(gain=10.0)
        >>> observer.reset(q=np.zeros(6), dq=np.zeros(6))
        >>> tau_ext = observer.update(q, dq, tau_measured, dt=0.002)
    """

    def __init__(
        self,
        model: pin.Model,
        data: pin.Data,
        gain: float = 10.0,
        gains: Optional[np.ndarray] = None,
        coulomb_friction: float = DEFAULT_COULOMB_FRICTION,
        coulomb_frictions: Optional[np.ndarray] = None,
        viscous_friction: float = DEFAULT_VISCOUS_FRICTION,
        viscous_frictions: Optional[np.ndarray] = None,
        coulomb_deadband: float = DEFAULT_COULOMB_DEADBAND,
        observe_mask: Optional[np.ndarray] = None,
        joint_multipliers: Optional[np.ndarray] = None,
    ):
        """
        Initialize the momentum observer.

        Args:
            model: Pinocchio model.
            data: Pinocchio data.
            gain: Observer gain scalar (higher = faster convergence, but more noise).
            gains: Per-joint observer gains. If provided, overrides `gain`.
            coulomb_friction: Coulomb friction coefficient scalar.
            coulomb_frictions: Per-joint Coulomb friction coefficients.
            viscous_friction: Viscous friction coefficient scalar.
            viscous_frictions: Per-joint viscous friction coefficients.
            coulomb_deadband: Velocity deadband below which Coulomb friction is zero.
            observe_mask: Boolean array indicating which joints to observe.
                          Unobserved joints have p_hat reset to actual momentum.
            joint_multipliers: Scale factor applied to output external torque per joint.
        """
        self.model = model
        self.data = data
        self.gain = gain
        self.nv = model.nv

        # Build per-joint gain vector
        self.gain_vector = self._build_vector(gain, gains)

        # Build per-joint friction vectors
        self.coulomb_vector = self._build_vector(coulomb_friction, coulomb_frictions)
        self.viscous_vector = self._build_vector(viscous_friction, viscous_frictions)

        # Coulomb deadband
        self.coulomb_deadband = coulomb_deadband

        # Observe mask: bool array, True = observe this joint
        if observe_mask is not None:
            self.observe_mask = np.asarray(observe_mask, dtype=bool)
            if len(self.observe_mask) != self.nv:
                raise ValueError(
                    f"observe_mask length {len(self.observe_mask)} != nv {self.nv}"
                )
        else:
            self.observe_mask = None

        # Joint multipliers for output scaling
        if joint_multipliers is not None:
            self.joint_multipliers = np.asarray(joint_multipliers, dtype=np.float64)
            if len(self.joint_multipliers) != self.nv:
                raise ValueError(
                    f"joint_multipliers length {len(self.joint_multipliers)} != nv {self.nv}"
                )
        else:
            self.joint_multipliers = None

        # Observer state: estimated momentum
        self.p_hat = np.zeros(self.nv)
        self._initialized = False

    def _build_vector(
        self,
        scalar: float,
        array: Optional[np.ndarray],
    ) -> np.ndarray:
        """Build per-joint vector from scalar or array."""
        if array is not None and len(array) == self.nv:
            return np.asarray(array, dtype=np.float64)
        return np.full(self.nv, scalar, dtype=np.float64)

    @classmethod
    def from_urdf(
        cls,
        urdf_path: Optional[str] = None,
        gain: float = 10.0,
        gains: Optional[np.ndarray] = None,
        coulomb_friction: float = DEFAULT_COULOMB_FRICTION,
        coulomb_frictions: Optional[np.ndarray] = None,
        viscous_friction: float = DEFAULT_VISCOUS_FRICTION,
        viscous_frictions: Optional[np.ndarray] = None,
        coulomb_deadband: float = DEFAULT_COULOMB_DEADBAND,
        observe_mask: Optional[np.ndarray] = None,
        joint_multipliers: Optional[np.ndarray] = None,
    ) -> "MomentumObserver":
        """
        Create a MomentumObserver from a URDF file.

        Args:
            urdf_path: Path to URDF file. If None, uses default ARM6 URDF.
            gain: Observer gain scalar.
            gains: Per-joint observer gains.
            coulomb_friction: Coulomb friction coefficient scalar.
            coulomb_frictions: Per-joint Coulomb friction coefficients.
            viscous_friction: Viscous friction coefficient scalar.
            viscous_frictions: Per-joint viscous friction coefficients.
            coulomb_deadband: Velocity deadband for Coulomb friction.
            observe_mask: Boolean array indicating which joints to observe.
            joint_multipliers: Scale factor for output external torque per joint.

        Returns:
            MomentumObserver instance.
        """
        if urdf_path is None:
            urdf_path = get_default_urdf_path()
        model, data = load_arm6_model(urdf_path)
        return cls(
            model,
            data,
            gain=gain,
            gains=gains,
            coulomb_friction=coulomb_friction,
            coulomb_frictions=coulomb_frictions,
            viscous_friction=viscous_friction,
            viscous_frictions=viscous_frictions,
            coulomb_deadband=coulomb_deadband,
            observe_mask=observe_mask,
            joint_multipliers=joint_multipliers,
        )

    def reset(
        self,
        q: Optional[np.ndarray] = None,
        dq: Optional[np.ndarray] = None,
    ) -> None:
        """
        Reset the observer state.

        Args:
            q: Initial joint positions. If None, assumes zero.
            dq: Initial joint velocities. If None, assumes zero.
        """
        if q is None:
            q = np.zeros(self.nv)
        if dq is None:
            dq = np.zeros(self.nv)

        q = np.asarray(q, dtype=np.float64)
        dq = np.asarray(dq, dtype=np.float64)

        # Initialize p_hat to actual momentum with symmetrized mass matrix
        M = pin.crba(self.model, self.data, q)
        M = M + M.T - np.diag(M.diagonal())  # Symmetrize
        self.p_hat = M @ dq
        self._initialized = True

    def update(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        tau_measured: np.ndarray,
        dt: float,
    ) -> np.ndarray:
        """
        Update the observer and return estimated external torque.

        Args:
            q: Current joint positions (radians), shape (nv,).
            dq: Current joint velocities (rad/s), shape (nv,).
            tau_measured: Measured/commanded joint torques (Nm), shape (nv,).
            dt: Time step (seconds).

        Returns:
            Estimated external torque, shape (nv,).

        Raises:
            RuntimeError: If reset() was not called first.
        """
        if not self._initialized:
            raise RuntimeError("Observer not initialized. Call reset() first.")

        q = np.asarray(q, dtype=np.float64)
        dq = np.asarray(dq, dtype=np.float64)
        tau_measured = np.asarray(tau_measured, dtype=np.float64)

        # Compute mass matrix with symmetrization (match ROS2)
        M = pin.crba(self.model, self.data, q)
        M = M + M.T - np.diag(M.diagonal())

        # Actual momentum
        p_actual = M @ dq

        # Compute nonlinear effects (Coriolis + gravity)
        # nle = C(q, dq) * dq + g(q)
        zero_dq = np.zeros(self.nv)
        nle = pin.rnea(self.model, self.data, q, dq, zero_dq)

        # Residual with per-joint gains (match ROS2)
        residual = self.gain_vector * (self.p_hat - p_actual)

        # Friction compensation with coulomb deadband (match ROS2)
        if self.coulomb_deadband > 0.0:
            sign_dq = np.where(
                np.abs(dq) >= self.coulomb_deadband,
                np.sign(dq),
                0.0,
            )
        else:
            sign_dq = np.sign(dq)

        tau_friction = self.coulomb_vector * sign_dq + self.viscous_vector * dq

        # Momentum dynamics:
        # dp_hat/dt = tau_measured - nle - residual - tau_friction
        dp_hat_dt = tau_measured - nle - residual - tau_friction

        # Integrate momentum estimate
        self.p_hat = self.p_hat + dp_hat_dt * dt

        # Apply observe mask: reset unobserved joints to actual momentum (match ROS2)
        if self.observe_mask is not None:
            self.p_hat[~self.observe_mask] = p_actual[~self.observe_mask]

        # External torque estimate is the residual
        # (positive residual = external torque in same direction)
        tau_ext = residual.copy()

        # Apply joint multipliers to output (match ROS2)
        if self.joint_multipliers is not None:
            tau_ext *= self.joint_multipliers

        return tau_ext

    def get_momentum(self) -> np.ndarray:
        """
        Get the current estimated momentum.

        Returns:
            Estimated generalized momentum, shape (nv,).
        """
        return self.p_hat.copy()

    def get_actual_momentum(self, q: np.ndarray, dq: np.ndarray) -> np.ndarray:
        """
        Compute the actual momentum from measurements.

        Args:
            q: Joint positions (radians), shape (nv,).
            dq: Joint velocities (rad/s), shape (nv,).

        Returns:
            Actual generalized momentum p = M(q) * dq, shape (nv,).
        """
        q = np.asarray(q, dtype=np.float64)
        dq = np.asarray(dq, dtype=np.float64)
        M = pin.crba(self.model, self.data, q)
        M = M + M.T - np.diag(M.diagonal())  # Symmetrize
        return M @ dq

    def compute_momentum_error(self, q: np.ndarray, dq: np.ndarray) -> np.ndarray:
        """
        Compute the error between estimated and actual momentum.

        Args:
            q: Joint positions (radians), shape (nv,).
            dq: Joint velocities (rad/s), shape (nv,).

        Returns:
            Momentum error (p_hat - p_actual), shape (nv,).
        """
        p_actual = self.get_actual_momentum(q, dq)
        return self.p_hat - p_actual


class CollisionDetector:
    """
    Simple collision detector using the momentum observer.

    Detects collisions by thresholding the estimated external torque.

    Example:
        >>> from gim_arm_control.dynamics.momentum_observer import CollisionDetector
        >>> detector = CollisionDetector.from_urdf(threshold=2.0)
        >>> detector.reset(q, dq)
        >>> collision, tau_ext = detector.update(q, dq, tau_measured, dt)
        >>> if collision:
        ...     print("Collision detected!")
    """

    def __init__(
        self,
        observer: MomentumObserver,
        threshold: float = 2.0,
        per_joint_threshold: Optional[np.ndarray] = None,
    ):
        """
        Initialize the collision detector.

        Args:
            observer: MomentumObserver instance.
            threshold: Global torque threshold for collision detection (Nm).
            per_joint_threshold: Optional per-joint thresholds, shape (nv,).
        """
        self.observer = observer
        self.threshold = threshold
        self.per_joint_threshold = per_joint_threshold

    @classmethod
    def from_urdf(
        cls,
        urdf_path: Optional[str] = None,
        gain: float = 10.0,
        gains: Optional[np.ndarray] = None,
        threshold: float = 2.0,
        per_joint_threshold: Optional[np.ndarray] = None,
        coulomb_friction: float = DEFAULT_COULOMB_FRICTION,
        coulomb_frictions: Optional[np.ndarray] = None,
        viscous_friction: float = DEFAULT_VISCOUS_FRICTION,
        viscous_frictions: Optional[np.ndarray] = None,
        coulomb_deadband: float = DEFAULT_COULOMB_DEADBAND,
        observe_mask: Optional[np.ndarray] = None,
        joint_multipliers: Optional[np.ndarray] = None,
    ) -> "CollisionDetector":
        """
        Create a CollisionDetector from a URDF file.

        Args:
            urdf_path: Path to URDF file.
            gain: Observer gain scalar.
            gains: Per-joint observer gains.
            threshold: Global torque threshold for collision detection.
            per_joint_threshold: Optional per-joint thresholds.
            coulomb_friction: Coulomb friction coefficient scalar.
            coulomb_frictions: Per-joint Coulomb friction coefficients.
            viscous_friction: Viscous friction coefficient scalar.
            viscous_frictions: Per-joint viscous friction coefficients.
            coulomb_deadband: Velocity deadband for Coulomb friction.
            observe_mask: Boolean array indicating which joints to observe.
            joint_multipliers: Scale factor for output external torque per joint.

        Returns:
            CollisionDetector instance.
        """
        observer = MomentumObserver.from_urdf(
            urdf_path,
            gain=gain,
            gains=gains,
            coulomb_friction=coulomb_friction,
            coulomb_frictions=coulomb_frictions,
            viscous_friction=viscous_friction,
            viscous_frictions=viscous_frictions,
            coulomb_deadband=coulomb_deadband,
            observe_mask=observe_mask,
            joint_multipliers=joint_multipliers,
        )
        return cls(observer, threshold, per_joint_threshold)

    def reset(
        self,
        q: Optional[np.ndarray] = None,
        dq: Optional[np.ndarray] = None,
    ) -> None:
        """Reset the underlying observer."""
        self.observer.reset(q, dq)

    def update(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        tau_measured: np.ndarray,
        dt: float,
    ) -> tuple:
        """
        Update the detector and check for collision.

        Args:
            q: Current joint positions.
            dq: Current joint velocities.
            tau_measured: Measured joint torques.
            dt: Time step.

        Returns:
            Tuple of (collision_detected: bool, tau_ext: np.ndarray).
        """
        tau_ext = self.observer.update(q, dq, tau_measured, dt)

        # Check for collision
        if self.per_joint_threshold is not None:
            collision = np.any(np.abs(tau_ext) > self.per_joint_threshold)
        else:
            collision = np.any(np.abs(tau_ext) > self.threshold)

        return collision, tau_ext

    def get_collision_joints(self, tau_ext: np.ndarray) -> np.ndarray:
        """
        Get indices of joints where collision is detected.

        Args:
            tau_ext: External torque estimate from update().

        Returns:
            Array of joint indices where |tau_ext| > threshold.
        """
        if self.per_joint_threshold is not None:
            return np.where(np.abs(tau_ext) > self.per_joint_threshold)[0]
        else:
            return np.where(np.abs(tau_ext) > self.threshold)[0]
