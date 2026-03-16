"""
High-level GimArmController that unifies hardware interface, gravity compensation,
and momentum observer components.

This module provides a thread-safe controller class that manages the control loop
in a background thread, allowing users to read state and set commands asynchronously.

Example:
    >>> from gim_arm_control import GimArmController, ControllerConfig, ControlMode
    >>> config = ControllerConfig(can_interface="can0")
    >>> controller = GimArmController(config)
    >>> controller.start(return_to_zero=True)
    >>> controller.set_mode(ControlMode.GRAVITY_COMP)
    >>> reading = controller.get_reading()
    >>> controller.stop()
"""

import logging
import threading
import time
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import List, Optional, Tuple

import numpy as np

import gim_arm_control as gim

from .constants import (
    ARM6_PEAK_TORQUES,
    DEFAULT_COULOMB_DEADBAND,
    DEFAULT_COULOMB_FRICTION,
    DEFAULT_VISCOUS_FRICTION,
    GRIPPER_PEAK_TORQUE,
    VARIANT_DEFAULT_KD,
    VARIANT_DEFAULT_KP,
    VARIANT_PEAK_TORQUES,
)
from .utils.urdf_loader import get_urdf_path
from .dynamics import GravityCompensator, MomentumObserver

logger = logging.getLogger(__name__)


class ControlMode(Enum):
    """Control modes for the arm controller."""

    IDLE = auto()  # Hold position with high gains
    GRAVITY_COMP = auto()  # Gravity feedforward + damping (free-floating)
    MOMENTUM_OBSERVER = auto()  # Gravity + external torque estimation
    POSITION = auto()  # PD position control with gravity feedforward
    TORQUE = auto()  # Direct torque command


@dataclass
class ControllerConfig:
    """Configuration for GimArmController."""

    can_interface: str = "can0"
    arm_variant: str = "gim_arm"
    enable_gripper: bool = True
    gripper_type: str = "parallel"
    control_rate_hz: float = 500.0
    torque_limit_ratio: float = 0.8
    gravity_scale: float = 0.97
    observer_gain: float = 10.0
    gravity_comp_damping: float = 0.5
    urdf_path: Optional[str] = None

    # Feedforward scales (matching ROS2 parameters)
    inertia_scale: float = 1.0  # gravity_inertia_scale
    coriolis_scale: float = 1.0  # gravity_coriolis_scale
    external_torque_scale: float = 1.0  # momentum_observer_external_scale

    # Default gains for all modes (matching ROS2 hardware interface)
    # When None, auto-selected from VARIANT_DEFAULT_KP/KD based on arm_variant
    default_kp: Optional[np.ndarray] = None
    default_kd: Optional[np.ndarray] = None

    # Friction model parameters (matching ROS2)
    coulomb_friction: float = DEFAULT_COULOMB_FRICTION
    viscous_friction: float = DEFAULT_VISCOUS_FRICTION
    coulomb_deadband: float = DEFAULT_COULOMB_DEADBAND

    # Per-joint options for momentum observer (matching ROS2)
    observer_gains: Optional[np.ndarray] = None  # Per-joint observer gains
    coulomb_frictions: Optional[np.ndarray] = None  # Per-joint Coulomb friction
    viscous_frictions: Optional[np.ndarray] = None  # Per-joint viscous friction
    observe_mask: Optional[np.ndarray] = None  # Bool array: which joints to observe
    joint_multipliers: Optional[np.ndarray] = None  # Output scale per joint

    # Torque limiting (matching ROS2)
    torque_limit: float = 0.0  # Absolute torque limit (0 = use ratio)
    gravity_torque_limit: float = 0.0  # Absolute limit for gravity comp
    gravity_torque_limit_ratio: float = 0.8  # Ratio of peak for gravity comp
    peak_torques: Optional[np.ndarray] = None  # Per-joint peak torques

    # Gripper limits
    gripper_max_speed: float = 0.5  # rad/s in joint space, 0 = no limit
    gripper_peak_torque: float = GRIPPER_PEAK_TORQUE  # Nm, for torque clamping
    # Joint Speed limits
    joint_max_speed: Optional[np.ndarray] = field(
        default_factory=lambda: np.array([4.0, 3.0, 3.0, 3.0, 3.0, 3.0])
    )  # rad/s per joint, None = no limit

    # Feedforward mode (matching ROS2)
    feedforward_mode: str = (
        "gravity"  # "gravity", "gravity,inertia", "gravity,coriolis", "full"
    )

    # Debug options
    enable_motor_debug_log: bool = False

    def __post_init__(self):
        if self.default_kp is None:
            self.default_kp = VARIANT_DEFAULT_KP[self.arm_variant].copy()
        if self.default_kd is None:
            self.default_kd = VARIANT_DEFAULT_KD[self.arm_variant].copy()


@dataclass
class ArmReading:
    """Thread-safe snapshot of arm state."""

    position: np.ndarray  # (6,) rad
    velocity: np.ndarray  # (6,) rad/s
    effort: np.ndarray  # (6,) Nm
    external_torque: Optional[np.ndarray]  # (6,) Nm, None if observer not active
    timestamp: float  # time.time() when reading was taken
    has_fault: bool
    fault_joints: List[int]
    diagnostics: List[gim.MotorDiagnostics]
    gripper_position: Optional[float] = None
    gripper_velocity: Optional[float] = None
    gripper_effort: Optional[float] = None
    gripper_diagnostics: Optional[gim.MotorDiagnostics] = None


class GimArmController:
    """
    High-level controller for GIM robot arms.

    This class unifies the HardwareInterface (CAN communication),
    GravityCompensator (Pinocchio dynamics), and MomentumObserver
    (external torque estimation) into a single, thread-safe interface.

    The control loop runs in a background thread at the configured rate,
    allowing users to read state and set commands asynchronously.

    Example:
        >>> config = ControllerConfig(can_interface="can0")
        >>> controller = GimArmController(config)
        >>> controller.start(return_to_zero=True)
        >>> controller.set_mode(ControlMode.GRAVITY_COMP)
        >>>
        >>> while True:
        ...     reading = controller.get_reading()
        ...     print(f"Position: {reading.position}")
        ...     time.sleep(0.1)
        >>>
        >>> controller.stop()
    """

    def __init__(self, config: ControllerConfig):
        """
        Initialize the controller.

        Args:
            config: Controller configuration.
        """
        self._config = config
        self._dof = 6

        # Map variant and gripper type strings to enums
        variant_map = {
            "gim_arm": gim.Arm6Variant.GIM_ARM,
            "gim_arm_xl": gim.Arm6Variant.GIM_ARM_XL,
        }
        gripper_type_map = {
            "parallel": gim.GripperType.PARALLEL,
            "single_side": gim.GripperType.SINGLE_SIDE,
        }
        arm_variant = variant_map.get(
            config.arm_variant.lower(), gim.Arm6Variant.GIM_ARM
        )
        gripper_type_enum = gripper_type_map.get(
            config.gripper_type.lower(), gim.GripperType.PARALLEL
        )

        # Create hardware configuration
        self._arm_config = gim.create_arm6_config(arm_variant, gripper_type_enum)
        self._arm_config.can_interface = config.can_interface
        self._arm_config.enable_gripper = config.enable_gripper
        self._arm_config.torque_limit_ratio = config.torque_limit_ratio
        self._arm_config.gripper_max_speed = config.gripper_max_speed
        self._arm_config.gripper_peak_torque = config.gripper_peak_torque
        if config.joint_max_speed is not None:
            self._arm_config.joint_max_speed = list(config.joint_max_speed)

        # Store gripper positions from config
        self._gripper_joint_open = self._arm_config.gripper_joint_open
        self._gripper_joint_closed = self._arm_config.gripper_joint_closed

        # Hardware interface (created but not initialized yet)
        self._hw: Optional[gim._HardwareInterfaceBase] = None

        # Dynamics components (created lazily)
        self._gravity_comp: Optional[GravityCompensator] = None
        self._momentum_observer: Optional[MomentumObserver] = None

        # Parse feedforward mode once
        self._ff_gravity, self._ff_inertia, self._ff_coriolis = (
            self._parse_feedforward_mode()
        )

        # Control state
        self._mode = ControlMode.IDLE
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # Thread synchronization
        self._lock = threading.Lock()
        self._reading_lock = threading.Lock()
        self._command_lock = threading.Lock()

        # Cached reading (double-buffered for thread safety)
        self._reading: Optional[ArmReading] = None

        # Command buffers
        self._hold_position: Optional[np.ndarray] = None
        self._target_position: Optional[np.ndarray] = None
        self._target_velocity: Optional[np.ndarray] = None
        self._target_kp: Optional[np.ndarray] = None
        self._target_kd: Optional[np.ndarray] = None
        self._torque_command: Optional[np.ndarray] = None
        self._add_gravity_to_torque: bool = True
        self._gripper_position: float = 0.0

        # External torque estimate from observer
        self._external_torque: Optional[np.ndarray] = None

        self._cached_tau_ext: Optional[np.ndarray] = None

        # Desired trajectory for feedforward computation (from keyboard control)
        self._desired_q: Optional[np.ndarray] = None
        self._desired_dq: Optional[np.ndarray] = None
        self._desired_ddq: Optional[np.ndarray] = None
        self._has_feedforward_target: bool = False

        # Fault logging throttle
        self._last_fault_log_time: float = 0.0

    def _parse_feedforward_mode(self) -> Tuple[bool, bool, bool]:
        """Parse feedforward mode string like 'gravity,inertia,coriolis'.

        Returns:
            Tuple of (include_gravity, include_inertia, include_coriolis).
        """
        mode_str = self._config.feedforward_mode.lower()
        tokens = {t.strip() for t in mode_str.replace("|", ",").split(",") if t.strip()}
        if "full" in tokens:
            return (True, True, True)
        return ("gravity" in tokens, "inertia" in tokens, "coriolis" in tokens)

    def start(self, return_to_zero: bool = True, start_thread: bool = True) -> bool:
        """
        Initialize hardware and start the control loop.

        Args:
            return_to_zero: If True, move to zero position during enable.
            start_thread: If True (default), start the background control thread.
                If False, initialize hardware but don't start the thread, allowing
                the user to call step() from their own loop.

        Returns:
            True if started successfully, False otherwise.
        """
        with self._lock:
            if self._running:
                return True

            # Create hardware interface (re-derive enums from config strings)
            variant_map = {
                "gim_arm": gim.Arm6Variant.GIM_ARM,
                "gim_arm_xl": gim.Arm6Variant.GIM_ARM_XL,
            }
            gripper_type_map = {
                "parallel": gim.GripperType.PARALLEL,
                "single_side": gim.GripperType.SINGLE_SIDE,
            }
            arm_variant = variant_map.get(
                self._config.arm_variant.lower(), gim.Arm6Variant.GIM_ARM
            )
            gripper_type_enum = gripper_type_map.get(
                self._config.gripper_type.lower(), gim.GripperType.PARALLEL
            )

            arm_config = gim.create_arm6_config(arm_variant, gripper_type_enum)
            arm_config.can_interface = self._config.can_interface
            arm_config.enable_gripper = self._config.enable_gripper
            arm_config.torque_limit_ratio = self._config.torque_limit_ratio
            arm_config.gripper_max_speed = self._config.gripper_max_speed
            arm_config.gripper_peak_torque = self._config.gripper_peak_torque
            if self._config.joint_max_speed is not None:
                arm_config.joint_max_speed = list(self._config.joint_max_speed)

            # Update stored gripper positions
            self._gripper_joint_open = arm_config.gripper_joint_open
            self._gripper_joint_closed = arm_config.gripper_joint_closed

            self._hw = gim.HardwareInterface(arm_config)

            # Initialize
            if not self._hw.initialize():
                self._hw = None
                return False

            # Enable motors (always skip C++ return_to_zero; we handle it in Python)
            if not self._hw.enable(False):
                self._hw = None
                return False

            self._dof = self._hw.get_dof()

            # Get peak torques (use config or variant default)
            peak_torques = self._config.peak_torques
            if peak_torques is None:
                variant_torques = VARIANT_PEAK_TORQUES.get(
                    self._config.arm_variant.lower(), ARM6_PEAK_TORQUES
                )
                peak_torques = variant_torques[: self._dof].copy()

            # Auto-select URDF path based on variant if not specified
            urdf_path = self._config.urdf_path
            if urdf_path is None:
                try:
                    urdf_path = get_urdf_path(self._config.arm_variant)
                except (FileNotFoundError, ValueError):
                    urdf_path = None

            # Initialize dynamics components
            try:
                self._gravity_comp = GravityCompensator.from_urdf(
                    urdf_path=urdf_path,
                    gravity_scale=self._config.gravity_scale,
                    torque_limit=self._config.gravity_torque_limit,
                    torque_limit_ratio=self._config.gravity_torque_limit_ratio,
                    peak_torques=peak_torques,
                )
                self._momentum_observer = MomentumObserver.from_urdf(
                    urdf_path=urdf_path,
                    gain=self._config.observer_gain,
                    gains=self._config.observer_gains,
                    coulomb_friction=self._config.coulomb_friction,
                    coulomb_frictions=self._config.coulomb_frictions,
                    viscous_friction=self._config.viscous_friction,
                    viscous_frictions=self._config.viscous_frictions,
                    coulomb_deadband=self._config.coulomb_deadband,
                    observe_mask=self._config.observe_mask,
                    joint_multipliers=self._config.joint_multipliers,
                )
            except Exception as e:
                logger.warning("Failed to load dynamics model: %s", e)
                self._gravity_comp = None
                self._momentum_observer = None

            # Perform smooth return to zero if requested
            if return_to_zero:
                self.return_to_zero(duration=2.0)

            # Read initial state and set hold position
            self._hw.read()
            state = self._hw.get_state()
            self._hold_position = np.array(
                [state.joints[i].position for i in range(self._dof)]
            )

            # Initialize gripper position from hardware state
            if self._config.enable_gripper and state.gripper is not None:
                self._gripper_position = state.gripper.position

            # Initialize momentum observer
            if self._momentum_observer is not None:
                dq = np.array([state.joints[i].velocity for i in range(self._dof)])
                self._momentum_observer.reset(self._hold_position, dq)

            # Start control thread (if requested)
            self._running = True
            if start_thread:
                self._thread = threading.Thread(target=self._control_loop, daemon=True)
                self._thread.start()

            return True

    def stop(self) -> None:
        """Stop the control loop and disable hardware."""
        with self._lock:
            if not self._running:
                return

            self._running = False

        # Wait for thread to finish
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

        # Disable hardware
        if self._hw is not None:
            self._hw.disable()
            self._hw = None

    def is_running(self) -> bool:
        """Check if the controller is running."""
        return self._running

    @property
    def is_threaded(self) -> bool:
        """Return True if using internal background thread."""
        return self._thread is not None

    def step(self, dt: Optional[float] = None) -> ArmReading:
        """
        Execute a single control iteration (for external thread control).

        This method is intended for users who want to run the control loop
        from their own thread or main loop instead of using the internal
        background thread.

        Args:
            dt: Time step in seconds. If None, uses 1/control_rate_hz.

        Returns:
            ArmReading snapshot after this step.

        Raises:
            RuntimeError: If controller not started or if using internal thread.
        """
        if not self._running:
            raise RuntimeError("Controller not started. Call start() first.")

        if self._thread is not None:
            raise RuntimeError(
                "Cannot call step() when using internal thread. "
                "Use start(start_thread=False) to enable external thread control."
            )

        if dt is None:
            dt = 1.0 / self._config.control_rate_hz

        self._control_step(dt)

        with self._reading_lock:
            return self._reading

    def set_mode(self, mode: ControlMode) -> None:
        """
        Set the control mode.

        When switching to IDLE mode, the current position is captured as the hold position.
        When switching to MOMENTUM_OBSERVER mode, the observer is reset.

        Args:
            mode: The new control mode.
        """
        with self._lock:
            old_mode = self._mode
            self._mode = mode

            # Capture hold position when entering IDLE
            if mode == ControlMode.IDLE and old_mode != ControlMode.IDLE:
                if self._reading is not None:
                    self._hold_position = self._reading.position.copy()

            # Reset observer and capture hold position when entering MOMENTUM_OBSERVER
            if mode == ControlMode.MOMENTUM_OBSERVER:
                if self._reading is not None:
                    self._hold_position = self._reading.position.copy()
                self._observer_step_counter = 0
                self._cached_tau_ext = None
                self._prev_tau_ext = None
                if self._momentum_observer is not None and self._reading is not None:
                    self._momentum_observer.reset(
                        self._reading.position.copy(), self._reading.velocity.copy()
                    )

    def get_mode(self) -> ControlMode:
        """Get the current control mode."""
        with self._lock:
            return self._mode

    def get_reading(self) -> Optional[ArmReading]:
        """
        Get the latest arm reading (thread-safe).

        Returns:
            ArmReading snapshot, or None if not started.
        """
        with self._reading_lock:
            return self._reading

    def get_position(self) -> Optional[np.ndarray]:
        """Get current joint positions."""
        reading = self.get_reading()
        return reading.position.copy() if reading else None

    def get_velocity(self) -> Optional[np.ndarray]:
        """Get current joint velocities."""
        reading = self.get_reading()
        return reading.velocity.copy() if reading else None

    def get_effort(self) -> Optional[np.ndarray]:
        """Get current joint efforts (torques)."""
        reading = self.get_reading()
        return reading.effort.copy() if reading else None

    def get_gripper_position(self) -> Optional[float]:
        """Get current gripper position, or None if gripper not enabled or not started."""
        reading = self.get_reading()
        return reading.gripper_position if reading else None

    def get_external_torque(self) -> Optional[np.ndarray]:
        """Get estimated external torque from momentum observer."""
        reading = self.get_reading()
        if reading and reading.external_torque is not None:
            return reading.external_torque.copy()
        return None

    def set_position_target(
        self,
        position: np.ndarray,
        velocity: Optional[np.ndarray] = None,
        kp: Optional[np.ndarray] = None,
        kd: Optional[np.ndarray] = None,
    ) -> None:
        """
        Set position target for POSITION mode.

        Args:
            position: Target joint positions (rad), shape (dof,).
            velocity: Target joint velocities (rad/s), shape (dof,). Defaults to zero.
            kp: Position gains. Defaults to config.default_kp.
            kd: Velocity gains. Defaults to config.default_kd.
        """
        position = np.asarray(position, dtype=np.float64)
        if velocity is None:
            velocity = np.zeros(self._dof)
        else:
            velocity = np.asarray(velocity, dtype=np.float64)

        if kp is None:
            kp = self._config.default_kp.copy()
        else:
            kp = np.asarray(kp, dtype=np.float64)

        if kd is None:
            kd = self._config.default_kd.copy()
        else:
            kd = np.asarray(kd, dtype=np.float64)

        with self._command_lock:
            self._target_position = position.copy()
            self._target_velocity = velocity.copy()
            self._target_kp = kp.copy()
            self._target_kd = kd.copy()

    def set_torque_command(
        self,
        torque: np.ndarray,
        add_gravity_comp: bool = True,
    ) -> None:
        """
        Set torque command for TORQUE mode.

        Args:
            torque: Joint torques (Nm), shape (dof,).
            add_gravity_comp: If True, add gravity compensation to the command.
        """
        torque = np.asarray(torque, dtype=np.float64)

        with self._command_lock:
            self._torque_command = torque.copy()
            self._add_gravity_to_torque = add_gravity_comp

    def set_gripper(self, position: float) -> None:
        """
        Set gripper position.

        Args:
            position: Gripper position (0.0 = closed, 1.0 = open, or similar).
        """
        with self._command_lock:
            self._gripper_position = position

    def set_feedforward_target(
        self,
        q_desired: np.ndarray,
        dq_desired: np.ndarray,
        ddq_desired: Optional[np.ndarray] = None,
    ) -> None:
        """
        Set feedforward target for GRAVITY_COMP/MOMENTUM modes.

        This computes and sends feedforward torques based on the target state:
          τ_ff = g(q_des) + M(q_des)*ddq_des + C(q_des,dq_des)*dq_des - τ_ext (if momentum mode)

        This is the key insight for keyboard control: feedforward is computed from the
        target state (IK output), not actual robot state.

        Args:
            q_desired: Desired joint positions (rad), shape (dof,).
            dq_desired: Desired joint velocities (rad/s), shape (dof,).
            ddq_desired: Desired joint accelerations (rad/s^2), shape (dof,). Defaults to zero.
        """
        q_desired = np.asarray(q_desired, dtype=np.float64)
        dq_desired = np.asarray(dq_desired, dtype=np.float64)

        if ddq_desired is None:
            ddq_desired = np.zeros(self._dof)
        else:
            ddq_desired = np.asarray(ddq_desired, dtype=np.float64)

        with self._command_lock:
            self._desired_q = q_desired.copy()
            self._desired_dq = dq_desired.copy()
            self._desired_ddq = ddq_desired.copy()
            self._has_feedforward_target = True

    def clear_feedforward_target(self) -> None:
        """Clear the feedforward target (revert to using actual state for feedforward)."""
        with self._command_lock:
            self._has_feedforward_target = False
            self._desired_q = None
            self._desired_dq = None
            self._desired_ddq = None

    def get_gravity_torque(
        self, q: Optional[np.ndarray] = None
    ) -> Optional[np.ndarray]:
        """
        Get gravity compensation torque.

        Args:
            q: Joint positions. If None, uses current position.

        Returns:
            Gravity torque (Nm), or None if dynamics not available.
        """
        if self._gravity_comp is None:
            return None

        if q is None:
            reading = self.get_reading()
            if reading is None:
                return None
            q = reading.position

        return self._gravity_comp.compute_gravity_only(q)

    def get_mass_matrix(self, q: Optional[np.ndarray] = None) -> Optional[np.ndarray]:
        """
        Get the mass matrix M(q).

        Args:
            q: Joint positions. If None, uses current position.

        Returns:
            Mass matrix (dof x dof), or None if dynamics not available.
        """
        if self._gravity_comp is None:
            return None

        if q is None:
            reading = self.get_reading()
            if reading is None:
                return None
            q = reading.position

        return self._gravity_comp.get_mass_matrix(q)

    def reset_momentum_observer(self) -> None:
        """Reset the momentum observer state."""
        with self._lock:
            if self._momentum_observer is not None and self._reading is not None:
                self._momentum_observer.reset(
                    self._reading.position.copy(), self._reading.velocity.copy()
                )

    def get_dof(self) -> int:
        """Get the number of degrees of freedom."""
        return self._dof

    def has_gripper(self) -> bool:
        """Check if the gripper is enabled."""
        return self._config.enable_gripper

    @property
    def gripper_open_position(self) -> float:
        """Get the gripper open position in joint space."""
        return self._gripper_joint_open

    @property
    def gripper_closed_position(self) -> float:
        """Get the gripper closed position in joint space."""
        return self._gripper_joint_closed

    def move_to_position(
        self,
        target: np.ndarray,
        duration: float = 2.0,
        gripper_target: Optional[float] = None,
    ) -> bool:
        """
        Smoothly move arm to a target joint position using quintic interpolation.

        This method blocks until the motion is complete.

        Note: When using background thread mode (start_thread=True), this method
        is not supported during operation. Use start_thread=False or call this
        before starting the background thread.

        Args:
            target: Target joint positions (rad), array-like of length dof (6).
            duration: Time in seconds for the motion (default 2.0).
            gripper_target: Optional target gripper position in joint space.
                Only used if gripper is enabled.

        Returns:
            True if successful, False if hardware not initialized.

        Raises:
            RuntimeError: If called while background thread is active.
            ValueError: If target length doesn't match dof, or positions are
                out of bounds.
        """
        if self._hw is None:
            return False

        # Cannot safely call during background thread operation
        if self._thread is not None:
            raise RuntimeError(
                "move_to_position() cannot be called while background thread is active. "
                "Call stop() first, or use start_thread=False for manual control."
            )

        # Validate target
        target = np.asarray(target, dtype=np.float64)
        if target.shape != (self._dof,):
            raise ValueError(
                f"target must have length {self._dof}, got shape {target.shape}"
            )

        # Validate arm joint limits
        pos_min = np.array(self._arm_config.get_position_min_limits())
        pos_max = np.array(self._arm_config.get_position_max_limits())
        for i in range(self._dof):
            if target[i] < pos_min[i] or target[i] > pos_max[i]:
                raise ValueError(
                    f"Joint {i} target {target[i]:.4f} out of bounds "
                    f"[{pos_min[i]:.4f}, {pos_max[i]:.4f}]"
                )

        # Validate gripper target
        if gripper_target is not None and self._config.enable_gripper:
            grip_lo = min(self._gripper_joint_open, self._gripper_joint_closed)
            grip_hi = max(self._gripper_joint_open, self._gripper_joint_closed)
            if gripper_target < grip_lo or gripper_target > grip_hi:
                raise ValueError(
                    f"Gripper target {gripper_target:.4f} out of bounds "
                    f"[{grip_lo:.4f}, {grip_hi:.4f}]"
                )

        # Read current position
        self._hw.read()
        state = self._hw.get_state()
        start_pos = np.array([state.joints[i].position for i in range(self._dof)])

        # Get gripper start position (always read so we can interpolate)
        start_gripper = None
        if self._config.enable_gripper and state.gripper is not None:
            start_gripper = state.gripper.position

        dt = 1.0 / self._config.control_rate_hz
        total_steps = max(1, int(duration / dt))

        def smoothstep(t: float) -> float:
            """Quintic polynomial for smooth interpolation."""
            t = max(0.0, min(1.0, t))
            return 10 * t**3 - 15 * t**4 + 6 * t**5

        for step in range(total_steps + 1):
            t = step / total_steps
            blend = smoothstep(t)

            # Interpolate position
            pos = start_pos + (target - start_pos) * blend

            # Create command with position control + gravity feedforward
            cmd = gim.ArmCommand.create(self._dof, self._config.enable_gripper)

            # Compute gravity compensation at current interpolated position
            tau_g = np.zeros(self._dof)
            if self._gravity_comp is not None:
                tau_g = self._gravity_comp.compute_gravity_only(pos)

            for i in range(self._dof):
                cmd.joints[i].position = pos[i]
                cmd.joints[i].velocity = 0.0
                cmd.joints[i].effort = tau_g[i]
                cmd.joints[i].kp = self._config.default_kp[i]
                cmd.joints[i].kd = self._config.default_kd[i]

            # Interpolate gripper if target specified, otherwise hold current
            if start_gripper is not None:
                if gripper_target is not None:
                    cmd.gripper.position = (
                        start_gripper + (gripper_target - start_gripper) * blend
                    )
                else:
                    cmd.gripper.position = start_gripper

            # Send command
            self._hw.set_command(cmd)
            self._hw.write()

            # Read for next iteration (keeps hardware communication active)
            self._hw.read()

            # Sleep to maintain rate
            time.sleep(dt)

        return True

    def return_to_zero(self, duration: float = 2.0) -> bool:
        """
        Smoothly move arm to zero position using quintic interpolation.

        This is a convenience wrapper around move_to_position() that targets
        the zero joint configuration.

        Args:
            duration: Time in seconds for the motion (default 2.0).

        Returns:
            True if successful, False if hardware not initialized.

        Raises:
            RuntimeError: If called while background thread is active.
        """
        return self.move_to_position(
            np.zeros(self._dof),
            duration=duration,
            gripper_target=self._gripper_joint_open,
        )

    def _control_loop(self) -> None:
        """Background control loop running at control_rate_hz."""
        dt = 1.0 / self._config.control_rate_hz
        next_time = time.perf_counter()

        while self._running:
            self._control_step(dt)

            # Sleep until next iteration
            next_time += dt
            sleep_time = next_time - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                # Overrun - reset timing
                next_time = time.perf_counter()

    def _control_step(self, dt: float) -> None:
        """Execute a single control iteration."""
        if self._hw is None:
            return

        # Read state
        self._hw.read()
        state = self._hw.get_state()

        # Extract state as numpy arrays
        q = np.array([state.joints[i].position for i in range(self._dof)])
        dq = np.array([state.joints[i].velocity for i in range(self._dof)])
        tau_measured = np.array([state.joints[i].effort for i in range(self._dof)])

        # Get current mode
        with self._lock:
            mode = self._mode

        # Update momentum observer every step
        tau_ext = None
        if (
            mode == ControlMode.MOMENTUM_OBSERVER
            and self._momentum_observer is not None
        ):
            self._cached_tau_ext = self._momentum_observer.update(
                q, dq, tau_measured, dt
            )
            tau_ext = self._cached_tau_ext

        # Compute command based on mode
        cmd = gim.ArmCommand.create(self._dof, self._config.enable_gripper)

        if mode == ControlMode.IDLE:
            self._compute_idle_command(cmd, q, dq)
        elif mode == ControlMode.GRAVITY_COMP:
            self._compute_gravity_comp_command(cmd, q, dq)
        elif mode == ControlMode.MOMENTUM_OBSERVER:
            self._compute_momentum_command(cmd, q, dq, tau_ext)
        elif mode == ControlMode.POSITION:
            self._compute_position_command(cmd, q, dq)
        elif mode == ControlMode.TORQUE:
            self._compute_torque_command(cmd, q)

        # Set gripper command
        if self._config.enable_gripper:
            with self._command_lock:
                cmd.gripper.position = self._gripper_position

        # Write command
        self._hw.set_command(cmd)
        self._hw.write()

        # Extract gripper state
        gripper_pos = gripper_vel = gripper_eff = None
        gripper_diag = None
        if self._config.enable_gripper and state.gripper is not None:
            gripper_pos = state.gripper.position
            gripper_vel = state.gripper.velocity
            gripper_eff = state.gripper.effort
            gripper_diag = state.gripper_diagnostics

        # Check faults (include gripper if enabled)
        has_fault = state.has_any_fault()
        if gripper_diag is not None and gripper_diag.has_fault():
            has_fault = True

        if has_fault:
            now = time.time()
            if now - self._last_fault_log_time >= 0.5:
                self._last_fault_log_time = now
                for i in range(self._dof):
                    if state.diagnostics[i].has_fault():
                        logger.warning(
                            "Motor fault on joint %d: %s",
                            i + 1,
                            state.diagnostics[i].error_string(),
                        )
                if gripper_diag is not None and gripper_diag.has_fault():
                    logger.warning(
                        "Motor fault on gripper: %s", gripper_diag.error_string()
                    )

        # Update reading cache
        reading = ArmReading(
            position=q.copy(),
            velocity=dq.copy(),
            effort=tau_measured.copy(),
            external_torque=tau_ext.copy() if tau_ext is not None else None,
            timestamp=time.time(),
            has_fault=has_fault,
            fault_joints=[
                i for i in range(self._dof) if state.diagnostics[i].has_fault()
            ],
            diagnostics=list(state.diagnostics),
            gripper_position=gripper_pos,
            gripper_velocity=gripper_vel,
            gripper_effort=gripper_eff,
            gripper_diagnostics=gripper_diag,
        )

        with self._reading_lock:
            self._reading = reading

    def _compute_idle_command(
        self,
        cmd: gim.ArmCommand,
        q: np.ndarray,
        dq: np.ndarray,
    ) -> None:
        """Compute IDLE mode command (hold position)."""
        if self._hold_position is None:
            self._hold_position = q.copy()

        for i in range(self._dof):
            cmd.joints[i].position = self._hold_position[i]
            cmd.joints[i].velocity = 0.0
            cmd.joints[i].effort = 0.0
            cmd.joints[i].kp = self._config.default_kp[i]
            cmd.joints[i].kd = self._config.default_kd[i]

    def _compute_gravity_comp_command(
        self,
        cmd: gim.ArmCommand,
        q: np.ndarray,
        dq: np.ndarray,
    ) -> None:
        """Compute gravity compensation command with full dynamics.

        Computes feedforward torque based on feedforward_mode config:
          - "gravity": τ_ff = gravity_scale * g(q)
          - "gravity,inertia": τ_ff = gravity_scale * g(q) + inertia_scale * M(q)*ddq
          - "gravity,coriolis": τ_ff = gravity_scale * g(q) + coriolis_scale * C(q,dq)*dq
          - "full": all terms

        If a feedforward target has been set via set_feedforward_target(), uses that
        for dynamics computation AND enables position tracking with default_kp/kd.
        Otherwise uses actual state with pure feedforward (compliant mode).
        """
        # Check if we have a desired trajectory (from keyboard control)
        with self._command_lock:
            has_trajectory = self._has_feedforward_target
            if has_trajectory:
                q_dyn = self._desired_q.copy()
                dq_dyn = self._desired_dq.copy()
                ddq_dyn = self._desired_ddq.copy()
            else:
                q_dyn = q.copy()
                dq_dyn = dq.copy()
                ddq_dyn = np.zeros(self._dof)

        tau_ff = np.zeros(self._dof)

        if self._gravity_comp is not None:
            # Gravity term (already scaled internally by compute_gravity_only)
            if self._ff_gravity:
                tau_ff += self._gravity_comp.compute_gravity_only(q_dyn)

            # Inertia term: use raw (unscaled) RNEA and gravity for clean isolation
            if self._ff_inertia and np.any(np.abs(ddq_dyn) > 1e-6):
                raw_rnea = self._gravity_comp.compute_raw_rnea(
                    q_dyn, np.zeros_like(dq_dyn), ddq_dyn
                )
                raw_gravity = self._gravity_comp.compute_raw_gravity(q_dyn)
                tau_ff += self._config.inertia_scale * (raw_rnea - raw_gravity)

            # Coriolis term: same raw isolation pattern
            if self._ff_coriolis and np.any(np.abs(dq_dyn) > 1e-6):
                raw_rnea = self._gravity_comp.compute_raw_rnea(
                    q_dyn, dq_dyn, np.zeros_like(ddq_dyn)
                )
                raw_gravity = self._gravity_comp.compute_raw_gravity(q_dyn)
                tau_ff += self._config.coriolis_scale * (raw_rnea - raw_gravity)

        # When compliant mode (no trajectory): add damping to feedforward
        # When trajectory tracking: damping handled by motor kd feedback
        if not has_trajectory:
            tau_ff -= self._config.gravity_comp_damping * dq

        for i in range(self._dof):
            if has_trajectory:
                # Trajectory tracking mode: use desired position/velocity with feedback gains
                cmd.joints[i].position = q_dyn[i]
                cmd.joints[i].velocity = dq_dyn[i]
                cmd.joints[i].effort = tau_ff[i]
                cmd.joints[i].kp = self._config.default_kp[i]
                cmd.joints[i].kd = self._config.default_kd[i]
            else:
                # Compliant mode: pure feedforward, no position tracking
                cmd.joints[i].position = q[i]
                cmd.joints[i].velocity = 0.0
                cmd.joints[i].effort = tau_ff[i]
                cmd.joints[i].kp = 0.0
                cmd.joints[i].kd = 0.0

    def _compute_momentum_command(
        self,
        cmd: gim.ArmCommand,
        q: np.ndarray,
        dq: np.ndarray,
        tau_ext: Optional[np.ndarray],
    ) -> None:
        """Compute momentum observer command with external torque compensation.

        Matches the ROS2 architecture where the hardware interface always applies
        DEFAULT_KP/DEFAULT_KD for position holding, and the feedforward controller
        provides gravity + external torque compensation as effort:

          τ_motor = kp*(q_hold - q) + kd*(0 - dq) + τ_ff
          τ_ff = gravity_scale * g(q) [+ inertia/coriolis terms] - external_torque_scale * τ_ext
        """
        if self._hold_position is None:
            self._hold_position = q.copy()

        # Check if we have a desired trajectory (from keyboard control / IK)
        with self._command_lock:
            has_trajectory = self._has_feedforward_target
            if has_trajectory:
                q_dyn = self._desired_q.copy()
                dq_dyn = self._desired_dq.copy()
                ddq_dyn = self._desired_ddq.copy()
            else:
                q_dyn = q.copy()
                dq_dyn = dq.copy()
                ddq_dyn = np.zeros(self._dof)

        # Compute feedforward torque (same terms as gravity comp)
        tau_ff = np.zeros(self._dof)

        if self._gravity_comp is not None:
            if self._ff_gravity:
                tau_ff += self._gravity_comp.compute_gravity_only(q_dyn)

            if self._ff_inertia and np.any(np.abs(ddq_dyn) > 1e-6):
                raw_rnea = self._gravity_comp.compute_raw_rnea(
                    q_dyn, np.zeros_like(dq_dyn), ddq_dyn
                )
                raw_gravity = self._gravity_comp.compute_raw_gravity(q_dyn)
                tau_ff += self._config.inertia_scale * (raw_rnea - raw_gravity)

            if self._ff_coriolis and np.any(np.abs(dq_dyn) > 1e-6):
                raw_rnea = self._gravity_comp.compute_raw_rnea(
                    q_dyn, dq_dyn, np.zeros_like(ddq_dyn)
                )
                raw_gravity = self._gravity_comp.compute_raw_gravity(q_dyn)
                tau_ff += self._config.coriolis_scale * (raw_rnea - raw_gravity)

        # Subtract estimated external torque
        if tau_ext is not None:
            tau_ff -= self._config.external_torque_scale * tau_ext

        # Always apply default kp/kd for position holding (matching ROS2 hardware interface)
        for i in range(self._dof):
            if has_trajectory:
                cmd.joints[i].position = q_dyn[i]
                cmd.joints[i].velocity = dq_dyn[i]
            else:
                cmd.joints[i].position = self._hold_position[i]
                cmd.joints[i].velocity = 0.0
            cmd.joints[i].effort = tau_ff[i]
            cmd.joints[i].kp = self._config.default_kp[i]
            cmd.joints[i].kd = self._config.default_kd[i]

    def _compute_position_command(
        self,
        cmd: gim.ArmCommand,
        q: np.ndarray,
        dq: np.ndarray,
    ) -> None:
        """Compute position control command with gravity feedforward."""
        with self._command_lock:
            target_pos = self._target_position
            target_vel = self._target_velocity
            kp = self._target_kp
            kd = self._target_kd

        # Use current position if no target set
        if target_pos is None:
            target_pos = q.copy()
            target_vel = np.zeros(self._dof)
            kp = self._config.default_kp.copy()
            kd = self._config.default_kd.copy()

        # Compute gravity feedforward
        tau_g = np.zeros(self._dof)
        if self._gravity_comp is not None:
            tau_g = self._gravity_comp.compute_gravity_only(q)

        for i in range(self._dof):
            cmd.joints[i].position = target_pos[i]
            cmd.joints[i].velocity = target_vel[i]
            cmd.joints[i].effort = tau_g[i]  # Gravity feedforward
            cmd.joints[i].kp = kp[i]
            cmd.joints[i].kd = kd[i]

    def _compute_torque_command(
        self,
        cmd: gim.ArmCommand,
        q: np.ndarray,
    ) -> None:
        """Compute direct torque command."""
        with self._command_lock:
            torque = self._torque_command
            add_gravity = self._add_gravity_to_torque

        if torque is None:
            torque = np.zeros(self._dof)

        # Add gravity compensation if requested
        if add_gravity and self._gravity_comp is not None:
            tau_g = self._gravity_comp.compute_gravity_only(q)
            torque = torque + tau_g

        for i in range(self._dof):
            cmd.joints[i].position = q[i]  # Current position (not used with kp=0)
            cmd.joints[i].velocity = 0.0
            cmd.joints[i].effort = torque[i]
            cmd.joints[i].kp = 0.0
            cmd.joints[i].kd = 0.0
