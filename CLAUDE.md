# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build Commands

```bash
# Configure and build (from project root)
mkdir -p build && cd build
cmake ..
make -j$(nproc)

# Run the example (requires CAN hardware)
./basic_control --can can0 --variant gim_arm
./basic_control --can can0 --variant gim_arm_xl
./basic_control --can can0 --variant gim_arm --gripper
./basic_control --can can0 --gripper --gripper-type single_side
```

## Architecture

This is a ROS-independent C++ hardware abstraction layer for controlling 6-DOF robot arms via CAN bus.

### Core Pattern

```
HardwareInterface (lifecycle + control loop)
    ├── ArmConfigBase (abstract) → Arm6Config (concrete)
    ├── ArmState (position/velocity/effort per joint + diagnostics)
    └── ArmCommand (position/velocity/effort/gains per joint)
            ↓
    arm6::can::socket::GimArm (low-level CAN driver)
```

### Control Loop Pattern

```cpp
arm.initialize();
arm.enable(true);  // optionally return to zero position

while (running) {
    arm.read();                    // Read state from motors
    auto& state = arm.get_state();

    auto cmd = ArmCommand::create(arm.get_dof());
    // ... compute commands ...

    arm.set_command(cmd);
    arm.write();                   // Send to motors
}
arm.disable();
```

### Key Design Decisions

- **Non-copyable/non-movable**: `HardwareInterface` owns hardware resources via RAII
- **State/command buffering**: Decoupled read-update-write cycle for deterministic timing
- **Safety enforcement**: Position limits and torque limits (default 80% of peak) applied in `write()`
- **Axis sign handling**: Joint-to-motor coordinate mapping handled internally
- **MIT control mode**: Commands use Damiao motor's MIT protocol (Kp, Kd, position, velocity, effort)

### Arm6Config Variants

- `GIM_ARM`: GIM ARM6 robot arm (default) — DM4340 motors J1-3 (27Nm peak)
- `GIM_ARM_XL`: GIM ARM6 XL robot arm — DM6248P motors J1-3 (97Nm peak), different axis signs and position limits

### Gripper Types

- `PARALLEL`: Parallel jaw gripper (default) — joint open: -0.20, motor open: 4.95
- `SINGLE_SIDE`: Single-side gripper (different linkage) — joint open: -0.40, motor open: 9.90

Gripper type is selectable independently of arm variant via `Arm6Config::GripperType` enum or `create_arm6_config(variant, gripper_type)`.

### Motor Configuration

- Joints 1-3: DM4340 motors (27 Nm peak torque)
- Joints 4-6: DM4310 motors (7 Nm peak torque)
- CAN IDs: Send 0x01-0x06, Receive 0x11-0x16
- Optional gripper on CAN IDs 0x07/0x17

### Error Handling

Motor error codes in `MotorErrorCode` enum: OVERVOLTAGE, UNDERVOLTAGE, OVERCURRENT, MOS_OVERTEMP, COIL_OVERTEMP, COMM_LOST, OVERLOAD. Check with `state.has_any_fault()` or `diagnostics[i].has_fault()`.

## Python Bindings

### Installation

```bash
cd python
pip install -e .  # Editable/development mode
```

### High-Level Controller (GimArmController)

Thread-safe controller with background control loop at 500 Hz:

```python
from gim_arm_control import GimArmController, ControllerConfig, ControlMode

config = ControllerConfig(can_interface="can0", feedforward_mode="full")
controller = GimArmController(config)
controller.start(return_to_zero=True)
controller.set_mode(ControlMode.GRAVITY_COMP)

# Read state (thread-safe)
reading = controller.get_reading()
print(f"Position: {reading.position}")
print(f"External torque: {reading.external_torque}")

# For trajectory tracking with IK
controller.set_feedforward_target(q_desired, dq_desired, ddq_desired)

controller.stop()
```

### Control Modes

- `IDLE`: Hold position with high gains
- `GRAVITY_COMP`: Feedforward gravity/inertia/coriolis + damping (free-floating)
- `MOMENTUM_OBSERVER`: GRAVITY_COMP + external torque compensation
- `POSITION`: PD position control with gravity feedforward
- `TORQUE`: Direct torque command

### ControllerConfig Key Parameters

- `arm_variant`: "gim_arm" or "gim_arm_xl" (arm variant selection)
- `gripper_type`: "parallel", "single_side" (gripper type selection)
- `feedforward_mode`: "gravity", "gravity,inertia", "gravity,coriolis", or "full"
- `default_kp/kd`: PD gains for all modes (matches ROS2 hardware interface)
- `observer_gain`: Momentum observer gain for external torque estimation
- `gravity_scale`, `inertia_scale`, `coriolis_scale`: Feedforward scaling

### Dynamics Components

```python
from gim_arm_control.dynamics import GravityCompensator, MomentumObserver

gc = GravityCompensator.from_urdf()
tau_gravity = gc.compute_gravity_only(q)
tau_full = gc.compute_full_dynamics(q, dq, ddq)  # M*ddq + C*dq + g
M = gc.get_mass_matrix(q)

observer = MomentumObserver.from_urdf(gain=10.0)
observer.reset(q, dq)
tau_ext = observer.update(q, dq, tau_measured, dt)
```

### Low-Level Hardware Interface

Direct access to C++ bindings (same pattern as C++):

```python
import gim_arm_control as gim

config = gim.create_arm6_config(gim.Arm6Variant.GIM_ARM)
config.can_interface = "can0"
arm = gim.HardwareInterface(config)

arm.initialize()
arm.enable(return_to_zero=True)

while running:
    arm.read()
    state = arm.get_state()
    cmd = gim.ArmCommand.create(arm.get_dof())
    # ... set cmd.joints[i].position, effort, kp, kd ...
    arm.set_command(cmd)
    arm.write()

arm.disable()
```

### Examples

```bash
python examples/keyboard_control.py --can can0  # Full keyboard teleop with IK
python examples/keyboard_control.py --can can0 --variant gim_arm_xl  # XL arm variant
python examples/keyboard_control.py --can can0 --gripper-type single_side  # With single-side gripper
python examples/gravity_compensation.py --can can0  # Compliant mode
python examples/gravity_compensation.py --can can0 --variant gim_arm_xl  # XL arm variant
python examples/basic_control.py --can can0  # Position hold
python examples/basic_control.py --can can0 --variant gim_arm_xl  # XL arm variant
```
