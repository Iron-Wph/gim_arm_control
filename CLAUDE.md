# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build Commands

```bash
# Configure and build (from project root)
mkdir -p build && cd build
cmake ..
make -j$(nproc)

# Run the example (requires CAN hardware)
./basic_control --can can0 --variant single
./basic_control --can can0 --variant left --gripper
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

- `SINGLE`: Default single arm (uses left arm limits)
- `LEFT`/`RIGHT`: For bimanual setups with different position limits

### Motor Configuration

- Joints 1-3: DM4340 motors (27 Nm peak torque)
- Joints 4-6: DM4310 motors (7 Nm peak torque)
- CAN IDs: Send 0x01-0x06, Receive 0x11-0x16
- Optional gripper on CAN IDs 0x07/0x17

### Error Handling

Motor error codes in `MotorErrorCode` enum: OVERVOLTAGE, UNDERVOLTAGE, OVERCURRENT, MOS_OVERTEMP, COIL_OVERTEMP, COMM_LOST, OVERLOAD. Check with `state.has_any_fault()` or `diagnostics[i].has_fault()`.
