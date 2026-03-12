# gim_arm_control

ROS-independent C++ and Python library for controlling 6-DOF robot arms via CAN bus. Supports Damiao motors (DM4340/DM4310) with MIT control mode.

## Features

- **Hardware Interface**: Low-level CAN communication with position, velocity, and torque control
- **Python Bindings**: Full access to hardware interface via nanobind
- **Dynamics**: Pinocchio-based gravity compensation and momentum observer
- **High-Level Controller**: Thread-safe `GimArmController` with multiple control modes
- **Safety**: Position limits, torque limits (default 80% of peak), fault detection

## Quick Start

### C++ (requires building)

```bash
mkdir -p build && cd build
cmake .. && make -j$(nproc)
./basic_control --can can0 --variant gim_arm
```

### Python

```bash
cd python && pip install -e .
python examples/keyboard_control.py --can can0
```

## Python Control Modes

```python
from gim_arm_control import GimArmController, ControllerConfig, ControlMode

controller = GimArmController(ControllerConfig(can_interface="can0"))
controller.start(return_to_zero=True)

# IDLE: Hold position with high gains
# GRAVITY_COMP: Free-floating with gravity/inertia/coriolis feedforward
# MOMENTUM_OBSERVER: GRAVITY_COMP + external torque compensation
# POSITION: PD control with gravity feedforward
# TORQUE: Direct torque command

controller.set_mode(ControlMode.GRAVITY_COMP)
reading = controller.get_reading()
controller.stop()
```

## Hardware

- **Joints 1-3**: DM4340 motors (27 Nm peak)
- **Joints 4-6**: DM4310 motors (7 Nm peak)
- **CAN IDs**: Send 0x01-0x06, Receive 0x11-0x16
- **Optional gripper**: CAN IDs 0x07/0x17

## Documentation

- [Python README](python/README.md) - Installation and API reference
- [CLAUDE.md](CLAUDE.md) - Architecture and development guide
