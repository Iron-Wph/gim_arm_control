#!/usr/bin/env python3
"""
Basic example demonstrating the gim_arm_control Python bindings.

This example shows how to:
- Create and configure the hardware interface
- Initialize and enable the arm
- Run a simple control loop that holds the current position
- Cleanly shutdown on Ctrl+C

Usage:
    python basic_control.py --can can0 --variant single
    python basic_control.py --can can0 --variant left --gripper
"""

import argparse
import signal
import time

import gim_arm_control as gim

# Global flag for clean shutdown
running = True


def signal_handler(_signum, _frame):
    global running
    running = False


def main():
    parser = argparse.ArgumentParser(description="GIM Arm Control Basic Example")
    parser.add_argument(
        "-c", "--can",
        default="can0",
        help="CAN interface (default: can0)"
    )
    parser.add_argument(
        "-v", "--variant",
        choices=["single", "left", "right"],
        default="single",
        help="Arm variant (default: single)"
    )
    parser.add_argument(
        "-g", "--gripper",
        action="store_true",
        help="Enable gripper"
    )
    args = parser.parse_args()

    # Install signal handlers
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # Initialize logging
    gim.init_logging("info")

    # Map variant string to enum
    variant_map = {
        "single": gim.Arm6Variant.SINGLE,
        "left": gim.Arm6Variant.LEFT,
        "right": gim.Arm6Variant.RIGHT,
    }
    variant = variant_map[args.variant]

    print("=== GIM Arm Control Basic Example (Python) ===")
    print(f"CAN interface: {args.can}")
    print(f"Variant: {args.variant}")
    print(f"Gripper: {'enabled' if args.gripper else 'disabled'}")
    print("Press Ctrl+C to exit\n")

    # Create configuration
    config = gim.create_arm6_config(variant)
    config.can_interface = args.can
    config.enable_gripper = args.gripper
    config.torque_limit_ratio = 0.8  # 80% of peak torque

    # Create hardware interface
    arm = gim.HardwareInterface(config)

    # Initialize
    if not arm.initialize():
        print("Failed to initialize arm hardware interface")
        return 1

    # Enable motors (with return to zero)
    if not arm.enable(True):
        print("Failed to enable arm motors")
        return 1

    print(f"Arm enabled with {arm.get_dof()} DOF")
    print("Starting control loop at 500 Hz...\n")

    # Control loop parameters
    loop_period = 0.002  # 500 Hz
    print_interval = 500  # Print every 500 iterations (1 Hz)
    loop_count = 0
    next_time = time.perf_counter()

    # Main control loop
    while running:
        # Read current state from motors
        arm.read()
        state = arm.get_state()

        # Create command: hold current position
        cmd = gim.ArmCommand.create(arm.get_dof(), arm.has_gripper())

        for i in range(arm.get_dof()):
            cmd.joints[i].position = state.joints[i].position
            cmd.joints[i].velocity = 0.0
            cmd.joints[i].effort = 0.0

        # Set and write command
        arm.set_command(cmd)
        arm.write()

        # Print status periodically
        loop_count += 1
        if loop_count >= print_interval:
            loop_count = 0

            positions = [f"{state.joints[i].position:.3f}" for i in range(arm.get_dof())]
            print(f"Positions: [{', '.join(positions)}] rad")

            # Check for faults
            if state.has_any_fault():
                print("WARNING: Motor fault detected!")
                for i, diag in enumerate(state.diagnostics):
                    if diag.has_fault():
                        print(f"  Joint {i + 1}: {diag.error_string()}")

        # Sleep until next loop iteration
        next_time += loop_period
        sleep_time = next_time - time.perf_counter()
        if sleep_time > 0:
            time.sleep(sleep_time)

    print("\nShutting down...")

    # Disable motors
    arm.disable()

    print("Done.")
    return 0


if __name__ == "__main__":
    exit(main())
