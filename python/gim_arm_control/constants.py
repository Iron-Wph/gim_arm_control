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
