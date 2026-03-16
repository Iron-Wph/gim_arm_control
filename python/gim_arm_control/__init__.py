"""
gim_arm_control - Python bindings for GIM robot arm control.

This package provides Python bindings for the gim_arm_control C++ library,
along with pure Python implementations of gravity compensation and momentum
observer using Pinocchio.

Example usage:
    >>> import gim_arm_control as gim
    >>> config = gim.create_arm6_config(gim.Arm6Variant.GIM_ARM)
    >>> config.can_interface = "can0"
    >>> arm = gim.HardwareInterface(config)
    >>> arm.initialize()
    >>> arm.enable()
    >>> # Control loop...
    >>> arm.disable()
"""

from ._gim_arm_control_ext import (
    # Enums
    MotorErrorCode,
    Arm6Variant,
    GripperType,
    # Structs
    JointState,
    MotorDiagnostics,
    ArmState,
    JointCommand,
    ArmCommand,
    # Classes
    ArmConfigBase,
    Arm6Config,
    HardwareInterface as _HardwareInterfaceBase,
    # Factory functions
    create_arm_config,
    create_arm6_config,
    create_hardware_interface,
    # Logging
    init_logging,
    set_log_level,
    # Utility functions
    is_fault_error,
    error_to_string,
)

from .dynamics import GravityCompensator, MomentumObserver
from .utils import ButterworthFilter, get_default_urdf_path, load_arm6_model
from .utils.urdf_loader import get_urdf_path
from .controller import GimArmController, ControllerConfig, ControlMode, ArmReading
from .constants import (
    ARM6_PEAK_TORQUES,
    ARM6_XL_PEAK_TORQUES,
    VARIANT_PEAK_TORQUES,
    ARM6_DEFAULT_KP,
    ARM6_DEFAULT_KD,
    ARM6_XL_DEFAULT_KP,
    ARM6_XL_DEFAULT_KD,
    VARIANT_DEFAULT_KP,
    VARIANT_DEFAULT_KD,
    DEFAULT_COULOMB_FRICTION,
    DEFAULT_VISCOUS_FRICTION,
    DEFAULT_COULOMB_DEADBAND,
    SINGLE_ARM6_JOINTS,
    GRIPPER_PEAK_TORQUE,
)


def HardwareInterface(config):
    """
    Create a HardwareInterface for robot arm control.

    This is a convenience wrapper around create_hardware_interface().

    Args:
        config: ArmConfigBase (or derived) configuration object.
                Note: ownership of config is transferred to the HardwareInterface.

    Returns:
        HardwareInterface instance.

    Example:
        >>> config = gim.create_arm6_config(gim.Arm6Variant.GIM_ARM)
        >>> config.can_interface = "can0"
        >>> arm = gim.HardwareInterface(config)
    """
    return create_hardware_interface(config)


__version__ = "1.0.0"

__all__ = [
    # Enums
    "MotorErrorCode",
    "Arm6Variant",
    "GripperType",
    "ControlMode",
    # Structs
    "JointState",
    "MotorDiagnostics",
    "ArmState",
    "JointCommand",
    "ArmCommand",
    "ControllerConfig",
    "ArmReading",
    # Classes
    "ArmConfigBase",
    "Arm6Config",
    "HardwareInterface",
    "GimArmController",
    # Factory functions
    "create_arm_config",
    "create_arm6_config",
    "create_hardware_interface",
    # Logging
    "init_logging",
    "set_log_level",
    # Utility functions
    "is_fault_error",
    "error_to_string",
    # Dynamics
    "GravityCompensator",
    "MomentumObserver",
    # Utils
    "ButterworthFilter",
    "get_default_urdf_path",
    "get_urdf_path",
    "load_arm6_model",
    # Constants
    "ARM6_PEAK_TORQUES",
    "ARM6_XL_PEAK_TORQUES",
    "VARIANT_PEAK_TORQUES",
    "ARM6_DEFAULT_KP",
    "ARM6_DEFAULT_KD",
    "ARM6_XL_DEFAULT_KP",
    "ARM6_XL_DEFAULT_KD",
    "VARIANT_DEFAULT_KP",
    "VARIANT_DEFAULT_KD",
    "DEFAULT_COULOMB_FRICTION",
    "DEFAULT_VISCOUS_FRICTION",
    "DEFAULT_COULOMB_DEADBAND",
    "SINGLE_ARM6_JOINTS",
    "GRIPPER_PEAK_TORQUE",
    "_HardwareInterfaceBase",
]
