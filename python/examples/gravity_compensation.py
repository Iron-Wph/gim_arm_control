#!/usr/bin/env python3
"""
Gravity compensation example using Pinocchio dynamics.

This example demonstrates how to:
- Use the GravityCompensator class to compute gravity torques
- Run a control loop where the arm "floats" (feels weightless)
- Optionally use the MomentumObserver for external torque detection

The arm will compensate for gravity, allowing you to freely move it by hand.
This is useful for kinesthetic teaching and lead-through programming.

Usage:
    python gravity_compensation.py --can can0
    python gravity_compensation.py --can can0 --collision-detect
"""

import argparse
import signal
import time

import numpy as np

import gim_arm_control as gim
from gim_arm_control.dynamics import GravityCompensator, MomentumObserver

# Global flag for clean shutdown
running = True


def signal_handler(_signum, _frame):
    global running
    running = False


def main():
    parser = argparse.ArgumentParser(description="GIM Arm Gravity Compensation Example")
    parser.add_argument(
        "-c", "--can",
        default="can0",
        help="CAN interface (default: can0)"
    )
    parser.add_argument(
        "-v", "--variant",
        choices=["gim_arm", "gim_arm_xl"],
        default="gim_arm",
        help="Arm variant (default: gim_arm)"
    )
    parser.add_argument(
        "-g", "--gripper",
        action="store_true",
        help="Enable gripper"
    )
    parser.add_argument(
        "--gravity-scale",
        type=float,
        default=1.0,
        help="Scale factor for gravity compensation (default: 1.0)"
    )
    parser.add_argument(
        "--kp",
        type=float,
        default=0.0,
        help="Position gain (default: 0.0 for pure gravity comp)"
    )
    parser.add_argument(
        "--kd",
        type=float,
        default=0.5,
        help="Damping gain (default: 0.5 for some damping)"
    )
    parser.add_argument(
        "--collision-detect",
        action="store_true",
        help="Enable collision detection using momentum observer"
    )
    parser.add_argument(
        "--collision-threshold",
        type=float,
        default=3.0,
        help="Collision detection threshold in Nm (default: 3.0)"
    )
    args = parser.parse_args()

    # Install signal handlers
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # Map variant string to enum
    variant_map = {"gim_arm": gim.Arm6Variant.GIM_ARM, "gim_arm_xl": gim.Arm6Variant.GIM_ARM_XL}
    variant_enum = variant_map[args.variant]

    # Initialize logging
    gim.init_logging("info")

    print("=== GIM Arm Gravity Compensation Example ===")
    print(f"CAN interface: {args.can}")
    print(f"Variant: {args.variant}")
    print(f"Gripper: {'enabled' if args.gripper else 'disabled'}")
    print(f"Gravity scale: {args.gravity_scale}")
    print(f"Kp: {args.kp}, Kd: {args.kd}")
    print(f"Collision detection: {'enabled' if args.collision_detect else 'disabled'}")
    print("Press Ctrl+C to exit\n")

    # Create configuration
    config = gim.create_arm6_config(variant_enum)
    config.can_interface = args.can
    config.enable_gripper = args.gripper
    config.torque_limit_ratio = 0.8

    # Create hardware interface
    arm = gim.HardwareInterface(config)

    # Get variant-aware URDF and peak torques
    from gim_arm_control.utils.urdf_loader import get_urdf_path
    from gim_arm_control.constants import VARIANT_PEAK_TORQUES
    urdf_path = get_urdf_path(args.variant)
    peak_torques = VARIANT_PEAK_TORQUES[args.variant]

    # Create gravity compensator
    try:
        gravity_comp = GravityCompensator.from_urdf(urdf_path=urdf_path, gravity_scale=args.gravity_scale)
        print(f"Loaded dynamics model with {gravity_comp.nv} DOF")
    except FileNotFoundError as e:
        print(f"Error loading URDF: {e}")
        return 1

    # Create momentum observer for collision detection (if enabled)
    momentum_observer = None
    if args.collision_detect:
        momentum_observer = MomentumObserver.from_urdf(urdf_path=urdf_path, gain=10.0)
        print("Momentum observer created for collision detection")

    # Initialize
    if not arm.initialize():
        print("Failed to initialize arm hardware interface")
        return 1

    # Enable motors (without return to zero - start from current position)
    if not arm.enable(False):
        print("Failed to enable arm motors")
        return 1

    print(f"Arm enabled with {arm.get_dof()} DOF")
    print("Arm should now feel weightless - try moving it by hand!")
    print("Starting control loop at 500 Hz...\n")

    # Control loop parameters
    loop_period = 0.002  # 500 Hz
    print_interval = 500  # Print every 500 iterations (1 Hz)
    loop_count = 0
    next_time = time.perf_counter()

    # Initialize momentum observer
    if momentum_observer is not None:
        arm.read()
        state = arm.get_state()
        q = np.array([state.joints[i].position for i in range(arm.get_dof())])
        dq = np.array([state.joints[i].velocity for i in range(arm.get_dof())])
        momentum_observer.reset(q, dq)

    # Main control loop
    collision_count = 0
    while running:
        # Read current state from motors
        arm.read()
        state = arm.get_state()

        # Extract state as numpy arrays
        dof = arm.get_dof()
        q = np.array([state.joints[i].position for i in range(dof)])
        dq = np.array([state.joints[i].velocity for i in range(dof)])
        tau_measured = np.array([state.joints[i].effort for i in range(dof)])

        # Compute gravity compensation torques
        tau_gravity = gravity_comp.compute_gravity_only(q)

        # Add damping term
        tau_damping = -args.kd * dq

        # Total feedforward torque
        tau_ff = tau_gravity + tau_damping

        # Create command
        cmd = gim.ArmCommand.create(dof, arm.has_gripper())

        for i in range(dof):
            cmd.joints[i].position = q[i]  # Current position
            cmd.joints[i].velocity = 0.0
            cmd.joints[i].effort = tau_ff[i]
            cmd.joints[i].kp = args.kp  # Position gain (0 for pure gravity comp)
            cmd.joints[i].kd = args.kd  # Velocity gain for damping

        # Set and write command
        arm.set_command(cmd)
        arm.write()

        # Collision detection
        tau_ext = None
        if momentum_observer is not None:
            tau_ext = momentum_observer.update(q, dq, tau_measured, loop_period)
            if np.any(np.abs(tau_ext) > args.collision_threshold):
                collision_count += 1

        # Print status periodically
        loop_count += 1
        if loop_count >= print_interval:
            loop_count = 0

            positions = [f"{q[i]:.3f}" for i in range(dof)]
            torques = [f"{tau_gravity[i]:.2f}" for i in range(dof)]
            print(f"q: [{', '.join(positions)}] rad")
            print(f"tau_g: [{', '.join(torques)}] Nm")

            if tau_ext is not None:
                ext_torques = [f"{tau_ext[i]:.2f}" for i in range(dof)]
                print(f"tau_ext: [{', '.join(ext_torques)}] Nm")
                if collision_count > 0:
                    print(f"Collisions detected: {collision_count}")
                    collision_count = 0

            # Check for faults
            if state.has_any_fault():
                print("WARNING: Motor fault detected!")
                for i, diag in enumerate(state.diagnostics):
                    if diag.has_fault():
                        print(f"  Joint {i + 1}: {diag.error_string()}")

            print()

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
