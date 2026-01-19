"""URDF loading utilities for Pinocchio model creation."""

import os
from pathlib import Path
from typing import Optional, Tuple

import pinocchio as pin


def get_default_urdf_path() -> str:
    """
    Get the default URDF path for the ARM6 robot.

    Searches for the URDF in the following locations:
    1. Relative to this package: ../../assets/gim_arm_6dof/gim_arm_6dof.urdf
    2. Installed location: /usr/local/share/gim_arm_control/assets/gim_arm_6dof/gim_arm_6dof.urdf
    3. Environment variable: GIM_ARM_URDF_PATH

    Returns:
        Path to the URDF file.

    Raises:
        FileNotFoundError: If the URDF cannot be found.
    """
    # Check environment variable first
    env_path = os.environ.get("GIM_ARM_URDF_PATH")
    if env_path and os.path.isfile(env_path):
        return env_path

    # Get the directory containing this file
    this_dir = Path(__file__).parent

    # Search paths relative to the package
    search_paths = [
        # Relative to source tree (when installed in editable mode)
        this_dir.parent.parent.parent / "assets" / "gim_arm_6dof" / "gim_arm_6dof.urdf",
        # Installed location
        Path("/usr/local/share/gim_arm_control/assets/gim_arm_6dof/gim_arm_6dof.urdf"),
        # Common install prefix
        Path("/usr/share/gim_arm_control/assets/gim_arm_6dof/gim_arm_6dof.urdf"),
    ]

    for path in search_paths:
        if path.is_file():
            return str(path.resolve())

    raise FileNotFoundError(
        "Could not find gim_arm_6dof.urdf. "
        "Set GIM_ARM_URDF_PATH environment variable or ensure the URDF is installed."
    )


def load_arm6_model(
    urdf_path: Optional[str] = None,
    verbose: bool = False,
) -> Tuple[pin.Model, pin.Data]:
    """
    Load the ARM6 robot model using Pinocchio.

    Args:
        urdf_path: Path to the URDF file. If None, uses get_default_urdf_path().
        verbose: If True, print model information.

    Returns:
        Tuple of (pinocchio.Model, pinocchio.Data).

    Raises:
        FileNotFoundError: If the URDF cannot be found.
        RuntimeError: If the URDF cannot be parsed.
    """
    if urdf_path is None:
        urdf_path = get_default_urdf_path()

    if not os.path.isfile(urdf_path):
        raise FileNotFoundError(f"URDF not found: {urdf_path}")

    # Get the directory containing the URDF for mesh loading
    urdf_dir = os.path.dirname(urdf_path)

    # Build the model
    model = pin.buildModelFromUrdf(urdf_path)
    data = model.createData()

    if verbose:
        print(f"Loaded model from: {urdf_path}")
        print(f"  Model name: {model.name}")
        print(f"  Number of joints: {model.njoints}")
        print(f"  Number of DOF: {model.nv}")
        print(f"  Joint names: {[model.names[i] for i in range(model.njoints)]}")

    return model, data


def get_joint_names(model: pin.Model) -> list:
    """
    Get the list of joint names from a Pinocchio model.

    Args:
        model: Pinocchio model.

    Returns:
        List of joint names (excluding universe joint).
    """
    return [model.names[i] for i in range(1, model.njoints)]


def get_joint_limits(model: pin.Model) -> Tuple[list, list]:
    """
    Get joint position limits from a Pinocchio model.

    Args:
        model: Pinocchio model.

    Returns:
        Tuple of (lower_limits, upper_limits) as lists.
    """
    return list(model.lowerPositionLimit), list(model.upperPositionLimit)
