"""Robot-specific constants for ARM6."""

import numpy as np

# Peak torques for ARM6 joints (Nm)
# Joints 1-3: DM4340 motors (27 Nm peak torque)
# Joints 4-6: DM4310 motors (7 Nm peak torque)
ARM6_PEAK_TORQUES = np.array([27.0, 27.0, 27.0, 7.0, 7.0, 7.0])

# Velocity limits for ARM6 joints (rad/s)
ARM6_VELOCITY_LIMITS = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])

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
