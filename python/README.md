# gim_arm_control Python Bindings

Python bindings for the GIM robot arm control library, with pure Python implementations of gravity compensation and momentum observer using Pinocchio.

## Installation

### Prerequisites

- Python >= 3.8
- C++17 compiler (gcc >= 7, clang >= 5)
- CMake >= 3.15
- Pinocchio (`pip install pin`)

### Install core library

```bash
cd gim_arm_control/python
pip install -e .          # editable mode (numpy + pinocchio latest)
pip install .             # from source
```

### Install with numpy 1.x compatibility

```bash
pip install -e ".[pin270]"   # pins pinocchio 2.7.0 + numpy < 2
```

### Install with example dependencies

```bash
pip install -e ".[examples]"          # adds placo + pynput
pip install -e ".[examples,pin270]"   # examples + numpy 1.x compat
```

## Quick Start

### Basic Usage (without hardware)

```python
import gim_arm_control as gim
import numpy as np

# Create configuration (default: SINGLE arm, PARALLEL gripper)
config = gim.create_arm6_config(gim.Arm6Variant.SINGLE)
print(f"DOF: {config.get_dof()}")
print(f"Position limits: {config.get_position_min_limits()}")

# Create configuration with a different gripper type
config = gim.create_arm6_config(gim.Arm6Variant.SINGLE, gim.GripperType.SINGLE_SIDE)
print(f"Gripper open position: {config.gripper_joint_open}")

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

### High-Level Controller (Recommended)

```python
from gim_arm_control import GimArmController, ControllerConfig, ControlMode
import time

# Create controller with configuration
config = ControllerConfig(
    can_interface="can0",
    enable_gripper=True,
    feedforward_mode="full",  # gravity + inertia + coriolis
)
controller = GimArmController(config)

# Start controller (runs control loop in background thread at 500 Hz)
controller.start(return_to_zero=True)
controller.set_mode(ControlMode.GRAVITY_COMP)

try:
    while True:
        # Thread-safe state reading
        reading = controller.get_reading()
        print(f"Position: {reading.position}")
        print(f"External torque: {reading.external_torque}")

        # For trajectory tracking (e.g., from IK solver):
        # controller.set_feedforward_target(q_desired, dq_desired, ddq_desired)

        time.sleep(0.1)
except KeyboardInterrupt:
    pass
finally:
    controller.stop()
```

### Control Modes

- `ControlMode.IDLE`: Hold position with high gains (no keyboard control)
- `ControlMode.GRAVITY_COMP`: Feedforward gravity/inertia/coriolis + damping (free-floating)
- `ControlMode.MOMENTUM_OBSERVER`: GRAVITY_COMP + external torque compensation
- `ControlMode.POSITION`: PD position control with gravity feedforward
- `ControlMode.TORQUE`: Direct torque command

### ControllerConfig Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `can_interface` | "can0" | CAN interface name |
| `arm_variant` | "single" | Arm variant: "single", "left", "right" |
| `enable_gripper` | True | Enable gripper control |
| `gripper_type` | "parallel" | Gripper type: "parallel", "single_side" |
| `control_rate_hz` | 500.0 | Control loop frequency |
| `feedforward_mode` | "gravity" | "gravity", "gravity,inertia", "gravity,coriolis", or "full" |
| `gravity_scale` | 1.0 | Gravity feedforward scaling |
| `inertia_scale` | 1.0 | Inertia feedforward scaling |
| `coriolis_scale` | 1.0 | Coriolis feedforward scaling |
| `observer_gain` | 10.0 | Momentum observer gain |
| `gravity_comp_damping` | 0.5 | Damping in compliant mode |
| `default_kp` | [60, 180, 100, 40.75, 6, 5.25] | Position gains (matches ROS2 hardware) |
| `default_kd` | [1.98, 5.26, 3.68, 1.9, 0.498, 0.396] | Velocity gains (matches ROS2 hardware) |

### GimArmController Methods

| Method | Description |
|--------|-------------|
| `start(return_to_zero)` | Initialize hardware and start control thread |
| `stop()` | Stop control thread and disable hardware |
| `set_mode(mode)` | Set control mode |
| `get_reading()` | Get thread-safe state snapshot (ArmReading) |
| `get_position()` | Get current joint positions |
| `get_velocity()` | Get current joint velocities |
| `get_effort()` | Get current joint efforts |
| `get_external_torque()` | Get estimated external torques |
| `set_position_target(pos, vel, kp, kd)` | Set target for POSITION mode |
| `set_torque_command(torque, add_gravity)` | Set command for TORQUE mode |
| `set_feedforward_target(q, dq, ddq)` | Set desired trajectory for dynamics feedforward |
| `set_gripper(position)` | Set gripper position |
| `get_gravity_torque(q)` | Get gravity compensation torque |
| `get_mass_matrix(q)` | Get mass matrix M(q) |

### Low-Level Gravity Compensation Example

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
- `GripperType`: Gripper type (PARALLEL, SINGLE_SIDE)
- `ControlMode`: Control modes (IDLE, GRAVITY_COMP, MOMENTUM_OBSERVER, POSITION, TORQUE)

### High-Level Classes

- `GimArmController`: Thread-safe controller with background control loop
- `ControllerConfig`: Configuration dataclass for GimArmController
- `ArmReading`: Thread-safe state snapshot (position, velocity, effort, external_torque, diagnostics)

### Low-Level Classes (C++ Bindings)

- `JointState`: Joint state (position, velocity, effort)
- `MotorDiagnostics`: Motor diagnostics (error_code, temperatures)
- `ArmState`: Complete arm state (joints, diagnostics, gripper)
- `JointCommand`: Joint command (position, velocity, effort, kp, kd)
- `ArmCommand`: Complete arm command
- `ArmConfigBase`: Base configuration class
- `Arm6Config`: ARM6 configuration
- `HardwareInterface`: Main hardware interface

### Dynamics Classes

- `GravityCompensator`: Computes gravity compensation torques using Pinocchio
- `MomentumObserver`: Estimates external torques using momentum observer
- `CollisionDetector`: Detects collisions using momentum observer thresholding

### Factory Functions

- `create_arm_config(type)`: Create configuration by type string
- `create_arm6_config(variant, gripper_type)`: Create ARM6 configuration with variant and gripper type

### Utility Functions

- `init_logging(level)`: Initialize logging
- `set_log_level(level)`: Set log level
- `get_default_urdf_path()`: Get default URDF path
- `load_arm6_model(urdf_path)`: Load Pinocchio model

## Examples

Run the examples from the `examples/` directory:

```bash
# Keyboard teleop with IK (recommended - uses GimArmController)
python examples/keyboard_control.py --can can0

# Keyboard teleop with single-side gripper
python examples/keyboard_control.py --can can0 --gripper-type single_side

# Gravity compensation with GimArmController
python examples/controller_demo.py --can can0

# Low-level gravity compensation (arm floats)
python examples/gravity_compensation.py --can can0

# With collision detection
python examples/gravity_compensation.py --can can0 --collision-detect

# Basic position hold (low-level HardwareInterface)
python examples/basic_control.py --can can0 --variant single
```

## Environment Variables

- `GIM_ARM_URDF_PATH`: Override the default URDF path for dynamics computations
