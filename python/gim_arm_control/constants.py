"""Robot-specific constants for ARM6."""

import numpy as np

# Peak torques for ARM6 joints (Nm)
# Joints 1-3: DM4340 motors (27 Nm peak torque)
# Joints 4-6: DM4310 motors (7 Nm peak torque)
ARM6_PEAK_TORQUES = np.array([27.0, 27.0, 27.0, 7.0, 7.0, 7.0])

# Peak torques for ARM6 XL joints (Nm)
# Joints 1-3: DM6248P motors (97 Nm peak torque)
# Joints 4-6: DM4310 motors (7 Nm peak torque)
ARM6_XL_PEAK_TORQUES = np.array([97.0, 97.0, 97.0, 7.0, 7.0, 7.0])

# Variant-to-peak-torques mapping
VARIANT_PEAK_TORQUES = {
    "gim_arm": ARM6_PEAK_TORQUES,
    "gim_arm_xl": ARM6_XL_PEAK_TORQUES,
}

# Gripper peak torque (Nm) - DM4310 motor
GRIPPER_PEAK_TORQUE = 1.0

# Default PD gains for ARM6 joints
ARM6_DEFAULT_KP = np.array([150.0, 250.0, 200.0, 40.75, 20.0, 10.0])
ARM6_DEFAULT_KD = np.array([10.0, 25.0, 20.0, 2.5, 0.75, 0.5])

# Default PD gains for ARM6 XL joints
ARM6_XL_DEFAULT_KP = np.array([150.0, 250.0, 200.0, 40.75, 20.0, 10.0])
ARM6_XL_DEFAULT_KD = np.array([10.0, 25.0, 20.0, 2.5, 0.75, 0.5])

# Variant-to-default-gains mapping
VARIANT_DEFAULT_KP = {"gim_arm": ARM6_DEFAULT_KP, "gim_arm_xl": ARM6_XL_DEFAULT_KP}
VARIANT_DEFAULT_KD = {"gim_arm": ARM6_DEFAULT_KD, "gim_arm_xl": ARM6_XL_DEFAULT_KD}

# Default friction parameters
DEFAULT_COULOMB_FRICTION = 0.05
DEFAULT_VISCOUS_FRICTION = 0.01
DEFAULT_COULOMB_DEADBAND = 0.01

# Joint names for single ARM6 configuration
SINGLE_ARM6_JOINTS = [
    "arm6_joint1",
    "arm6_joint2",
    "arm6_joint3",
    "arm6_joint4",
    "arm6_joint5",
    "arm6_joint6",
]
