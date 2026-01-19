"""Momentum observer for external torque estimation using Pinocchio."""

from typing import Optional

import numpy as np
import pinocchio as pin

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
        coulomb_friction: Optional[np.ndarray] = None,
        viscous_friction: Optional[np.ndarray] = None,
    ):
        """
        Initialize the momentum observer.

        Args:
            model: Pinocchio model.
            data: Pinocchio data.
            gain: Observer gain (higher = faster convergence, but more noise).
            coulomb_friction: Coulomb friction coefficients per joint.
            viscous_friction: Viscous friction coefficients per joint.
        """
        self.model = model
        self.data = data
        self.gain = gain
        self.nv = model.nv

        # Friction parameters
        self.coulomb_friction = coulomb_friction
        self.viscous_friction = viscous_friction

        # Observer state: estimated momentum
        self.p_hat = np.zeros(self.nv)
        self._initialized = False

    @classmethod
    def from_urdf(
        cls,
        urdf_path: Optional[str] = None,
        gain: float = 10.0,
        coulomb_friction: Optional[np.ndarray] = None,
        viscous_friction: Optional[np.ndarray] = None,
    ) -> "MomentumObserver":
        """
        Create a MomentumObserver from a URDF file.

        Args:
            urdf_path: Path to URDF file. If None, uses default ARM6 URDF.
            gain: Observer gain.
            coulomb_friction: Coulomb friction coefficients per joint.
            viscous_friction: Viscous friction coefficients per joint.

        Returns:
            MomentumObserver instance.
        """
        if urdf_path is None:
            urdf_path = get_default_urdf_path()
        model, data = load_arm6_model(urdf_path)
        return cls(model, data, gain, coulomb_friction, viscous_friction)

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

        # Initialize p_hat to actual momentum
        M = pin.crba(self.model, self.data, q)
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

        # Compute mass matrix
        M = pin.crba(self.model, self.data, q)

        # Actual momentum
        p_actual = M @ dq

        # Compute nonlinear effects (Coriolis + gravity)
        # nle = C(q, dq) * dq + g(q)
        zero_dq = np.zeros(self.nv)
        nle = pin.rnea(self.model, self.data, q, dq, zero_dq)

        # Residual (proportional feedback)
        residual = self.gain * (self.p_hat - p_actual)

        # Friction compensation
        tau_friction = np.zeros(self.nv)
        if self.coulomb_friction is not None:
            tau_friction += self.coulomb_friction * np.sign(dq)
        if self.viscous_friction is not None:
            tau_friction += self.viscous_friction * dq

        # Momentum dynamics:
        # dp_hat/dt = tau_measured - nle - residual - tau_friction
        dp_hat_dt = tau_measured - nle - residual - tau_friction

        # Integrate momentum estimate
        self.p_hat = self.p_hat + dp_hat_dt * dt

        # External torque estimate is the residual
        # (positive residual = external torque in same direction)
        tau_ext = residual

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
        threshold: float = 2.0,
        per_joint_threshold: Optional[np.ndarray] = None,
        coulomb_friction: Optional[np.ndarray] = None,
        viscous_friction: Optional[np.ndarray] = None,
    ) -> "CollisionDetector":
        """
        Create a CollisionDetector from a URDF file.

        Args:
            urdf_path: Path to URDF file.
            gain: Observer gain.
            threshold: Global torque threshold for collision detection.
            per_joint_threshold: Optional per-joint thresholds.
            coulomb_friction: Coulomb friction coefficients.
            viscous_friction: Viscous friction coefficients.

        Returns:
            CollisionDetector instance.
        """
        observer = MomentumObserver.from_urdf(
            urdf_path, gain, coulomb_friction, viscous_friction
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
