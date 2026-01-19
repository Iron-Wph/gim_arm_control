# gim_arm_control Python Bindings

Python bindings for the GIM robot arm control library, with pure Python implementations of gravity compensation and momentum observer using Pinocchio.

## Installation

### Prerequisites

- Python >= 3.8
- C++17 compiler (gcc >= 7, clang >= 5)
- CMake >= 3.15
- Pinocchio (`pip install pin`)

### Install in editable mode (for development)

```bash
cd gim_arm_control/python
pip install -e .
```

### Install from source

```bash
cd gim_arm_control/python
pip install .
```

## Quick Start

### Basic Usage (without hardware)

```python
import gim_arm_control as gim
import numpy as np

# Create configuration
config = gim.create_arm6_config(gim.Arm6Variant.SINGLE)
print(f"DOF: {config.get_dof()}")
print(f"Position limits: {config.get_position_min_limits()}")

# Create command
cmd = gim.ArmCommand.create(6)
cmd.joints[0].position = 0.5
cmd.joints[0].kp = 60.0
cmd.joints[0].kd = 2.0
```

### Dynamics (without hardware)

```python
from gim_arm_control.dynamics import GravityCompensator
import numpy as np

# Create gravity compensator
gc = GravityCompensator.from_urdf()

# Compute gravity torques at home position
q = np.zeros(6)
tau_gravity = gc.compute(q)
print(f"Gravity torques at home: {tau_gravity}")

# Compute at a different configuration
q = np.array([0.0, -0.5, -0.5, 0.0, 0.0, 0.0])
tau_gravity = gc.compute(q)
print(f"Gravity torques: {tau_gravity}")
```

### Hardware Control

```python
import gim_arm_control as gim
import time

# Initialize logging
gim.init_logging("info")

# Create configuration
config = gim.create_arm6_config(gim.Arm6Variant.SINGLE)
config.can_interface = "can0"

# Create hardware interface
arm = gim.HardwareInterface(config)

# Initialize and enable
arm.initialize()
arm.enable(return_to_zero=True)

# Control loop
try:
    while True:
        arm.read()
        state = arm.get_state()

        cmd = gim.ArmCommand.create(arm.get_dof())
        for i in range(arm.get_dof()):
            cmd.joints[i].position = state.joints[i].position
            cmd.joints[i].velocity = 0.0
            cmd.joints[i].effort = 0.0

        arm.set_command(cmd)
        arm.write()

        time.sleep(0.002)  # 500 Hz
except KeyboardInterrupt:
    pass
finally:
    arm.disable()
```

### Gravity Compensation Example

```python
import gim_arm_control as gim
from gim_arm_control.dynamics import GravityCompensator
import numpy as np
import time

gim.init_logging("info")

# Setup
config = gim.create_arm6_config()
config.can_interface = "can0"
arm = gim.HardwareInterface(config)
gc = GravityCompensator.from_urdf()

arm.initialize()
arm.enable(return_to_zero=False)

# Control loop - arm floats
try:
    while True:
        arm.read()
        state = arm.get_state()

        q = np.array([state.joints[i].position for i in range(6)])
        dq = np.array([state.joints[i].velocity for i in range(6)])

        tau_gravity = gc.compute(q)
        tau_damping = -0.5 * dq

        cmd = gim.ArmCommand.create(6)
        for i in range(6):
            cmd.joints[i].position = q[i]
            cmd.joints[i].effort = tau_gravity[i] + tau_damping[i]
            cmd.joints[i].kp = 0.0  # No position control
            cmd.joints[i].kd = 0.5

        arm.set_command(cmd)
        arm.write()
        time.sleep(0.002)
except KeyboardInterrupt:
    pass
finally:
    arm.disable()
```

## API Reference

### Enums

- `MotorErrorCode`: Motor error codes (DISABLED, ENABLED, OVERVOLTAGE, etc.)
- `Arm6Variant`: Arm variant (SINGLE, LEFT, RIGHT)

### Classes

- `JointState`: Joint state (position, velocity, effort)
- `MotorDiagnostics`: Motor diagnostics (error_code, temperatures)
- `ArmState`: Complete arm state (joints, diagnostics, gripper)
- `JointCommand`: Joint command (position, velocity, effort, kp, kd)
- `ArmCommand`: Complete arm command
- `ArmConfigBase`: Base configuration class
- `Arm6Config`: ARM6 configuration
- `HardwareInterface`: Main hardware interface

### Dynamics Classes

- `GravityCompensator`: Computes gravity compensation torques
- `MomentumObserver`: Estimates external torques using momentum observer
- `CollisionDetector`: Detects collisions using momentum observer

### Factory Functions

- `create_arm_config(type)`: Create configuration by type string
- `create_arm6_config(variant)`: Create ARM6 configuration

### Utility Functions

- `init_logging(level)`: Initialize logging
- `set_log_level(level)`: Set log level
- `get_default_urdf_path()`: Get default URDF path
- `load_arm6_model(urdf_path)`: Load Pinocchio model

## Examples

Run the examples from the `examples/` directory:

```bash
# Basic position hold
python examples/basic_control.py --can can0 --variant single

# Gravity compensation (arm floats)
python examples/gravity_compensation.py --can can0

# With collision detection
python examples/gravity_compensation.py --can can0 --collision-detect
```

## Environment Variables

- `GIM_ARM_URDF_PATH`: Override the default URDF path for dynamics computations
