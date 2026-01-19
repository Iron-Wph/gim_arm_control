#!/usr/bin/env python3
"""
Demonstration of the GimArmController high-level API.

This example shows how to use the unified GimArmController class which
manages the control loop in a background thread.

Usage:
    python controller_demo.py --can can0
    python controller_demo.py --can can0 --gripper
    python controller_demo.py --can can0 --mode gravity_comp

Available modes:
    idle            - Hold current position with high gains
    gravity_comp    - Gravity compensation (arm feels weightless)
    momentum        - Gravity comp + external torque estimation
    position        - PD position control with gravity feedforward
    torque          - Direct torque control
"""

import argparse
import signal
import time

import numpy as np

from gim_arm_control import (
    GimArmController,
    ControllerConfig,
    ControlMode,
    init_logging,
)

# Global flag for clean shutdown
running = True


def signal_handler(_signum, _frame):
    global running
    running = False


def main():
    parser = argparse.ArgumentParser(
        description="GIM Arm Controller Demo",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument(
        "-c", "--can",
        default="can0",
        help="CAN interface (default: can0)"
    )
    parser.add_argument(
        "-g", "--gripper",
        action="store_true",
        help="Enable gripper"
    )
    parser.add_argument(
        "-m", "--mode",
        choices=["idle", "gravity_comp", "momentum", "position", "torque"],
        default="idle",
        help="Initial control mode (default: idle)"
    )
    parser.add_argument(
        "--gravity-scale",
        type=float,
        default=1.0,
        help="Scale factor for gravity compensation (default: 1.0)"
    )
    parser.add_argument(
        "--observer-gain",
        type=float,
        default=10.0,
        help="Momentum observer gain (default: 10.0)"
    )
    parser.add_argument(
        "--damping",
        type=float,
        default=0.5,
        help="Gravity compensation damping (default: 0.5)"
    )
    parser.add_argument(
        "--no-return-to-zero",
        action="store_true",
        help="Don't return to zero position on startup"
    )
    args = parser.parse_args()

    # Install signal handlers
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # Initialize logging
    init_logging("info")

    # Map mode string to enum
    mode_map = {
        "idle": ControlMode.IDLE,
        "gravity_comp": ControlMode.GRAVITY_COMP,
        "momentum": ControlMode.MOMENTUM_OBSERVER,
        "position": ControlMode.POSITION,
        "torque": ControlMode.TORQUE,
    }
    initial_mode = mode_map[args.mode]

    print("=== GIM Arm Controller Demo ===")
    print(f"CAN interface: {args.can}")
    print(f"Gripper: {'enabled' if args.gripper else 'disabled'}")
    print(f"Initial mode: {args.mode}")
    print(f"Gravity scale: {args.gravity_scale}")
    print(f"Observer gain: {args.observer_gain}")
    print(f"Damping: {args.damping}")
    print("\nPress Ctrl+C to exit")
    print("Press keys during runtime:")
    print("  '1' - IDLE mode (hold position)")
    print("  '2' - GRAVITY_COMP mode (free-floating)")
    print("  '3' - MOMENTUM_OBSERVER mode (gravity comp + torque estimation)")
    print("  '4' - POSITION mode (position control)")
    print("  '5' - TORQUE mode (direct torque)")
    print()

    # Create configuration
    config = ControllerConfig(
        can_interface=args.can,
        enable_gripper=args.gripper,
        gravity_scale=args.gravity_scale,
        observer_gain=args.observer_gain,
        gravity_comp_damping=args.damping,
    )

    # Create controller
    controller = GimArmController(config)

    # Start controller
    print("Starting controller...")
    if not controller.start(return_to_zero=not args.no_return_to_zero):
        print("Failed to start controller")
        return 1

    print(f"Controller started with {controller.get_dof()} DOF")

    # Set initial mode
    controller.set_mode(initial_mode)
    print(f"Set mode to: {initial_mode.name}")

    # For position mode demo, record initial position
    if initial_mode == ControlMode.POSITION:
        reading = controller.get_reading()
        if reading is not None:
            controller.set_position_target(reading.position)

    # Main loop - just read and display state
    print("\nStarting main loop...\n")
    print_interval = 1.0  # Print every second
    last_print_time = time.time()
    position_demo_phase = 0
    position_demo_time = time.time()

    try:
        while running:
            current_time = time.time()

            # Get reading
            reading = controller.get_reading()
            if reading is None:
                time.sleep(0.01)
                continue

            # Position mode demo: oscillate joint 1
            current_mode = controller.get_mode()
            if current_mode == ControlMode.POSITION:
                if current_time - position_demo_time > 3.0:
                    position_demo_time = current_time
                    position_demo_phase = (position_demo_phase + 1) % 2

                    target = reading.position.copy()
                    target[0] = 0.3 if position_demo_phase == 0 else -0.3
                    controller.set_position_target(target)

            # Torque mode demo: apply small sinusoidal torque on joint 1
            if current_mode == ControlMode.TORQUE:
                torque = np.zeros(controller.get_dof())
                torque[0] = 0.5 * np.sin(current_time * 2 * np.pi * 0.5)  # 0.5 Hz
                controller.set_torque_command(torque, add_gravity_comp=True)

            # Print status periodically
            if current_time - last_print_time >= print_interval:
                last_print_time = current_time

                # Format arrays for printing
                pos_str = ", ".join(f"{p:.3f}" for p in reading.position)
                vel_str = ", ".join(f"{v:.3f}" for v in reading.velocity)
                eff_str = ", ".join(f"{e:.2f}" for e in reading.effort)

                print(f"Mode: {current_mode.name}")
                print(f"  Position: [{pos_str}] rad")
                print(f"  Velocity: [{vel_str}] rad/s")
                print(f"  Effort:   [{eff_str}] Nm")

                # Print external torque if available
                if reading.external_torque is not None:
                    ext_str = ", ".join(f"{t:.2f}" for t in reading.external_torque)
                    print(f"  Ext torque: [{ext_str}] Nm")

                # Print faults if any
                if reading.has_fault:
                    print(f"  FAULT on joints: {reading.fault_joints}")

                # Print gravity torque for reference
                tau_g = controller.get_gravity_torque()
                if tau_g is not None:
                    tau_g_str = ", ".join(f"{t:.2f}" for t in tau_g)
                    print(f"  Gravity:  [{tau_g_str}] Nm")

                print()

            time.sleep(0.01)

    except KeyboardInterrupt:
        pass

    print("\nStopping controller...")
    controller.stop()
    print("Done.")
    return 0


if __name__ == "__main__":
    exit(main())
