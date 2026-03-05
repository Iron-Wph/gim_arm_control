#!/usr/bin/env python3
"""
Keyboard control demo for GimArmController with Placo IK.

This script provides Cartesian keyboard control of the arm using Placo's
inverse kinematics solver, with direct hardware control via GimArmController.

Supports three active control modes with keyboard control:
- POSITION: Motor PD control with gravity feedforward
- GRAVITY_COMP: Full dynamics feedforward (g + M*ddq + C*dq)
- MOMENTUM_OBSERVER: Full dynamics + external torque compensation

Controls:
    Cartesian Position (POSITION/GRAVITY_COMP/MOMENTUM modes):
        W/S - Move X +/-  (forward/backward)
        A/D - Move Y +/-  (left/right)
        Q/E - Move Z -/+  (down/up)

    Cartesian Orientation:
        I/K - Pitch +/-
        J/L - Yaw +/-
        U/O - Roll +/-

    Gripper:
        Z/X - Gripper close/open

    Mode Switching:
        F1 - IDLE mode (hold position, no keyboard control)
        F2 - GRAVITY_COMP mode (full dynamics feedforward)
        F3 - MOMENTUM_OBSERVER mode (dynamics + ext torque compensation)
        F4 - POSITION mode (motor PD control)

    Other:
        B     - Toggle control frame (tool0 / link4)
        R     - Smooth reset to home position
        Space - Emergency stop (switch to IDLE)
        ESC   - Exit

Usage:
    python keyboard_control.py --can can0
    python keyboard_control.py --can can0 --no-gripper
    python keyboard_control.py --can can0 --mode gravity_comp
"""

import argparse
import math
import signal
import time
from pathlib import Path
from typing import Optional

import numpy as np
import pinocchio as pin
import placo
from gim_arm_control import (
    ControllerConfig,
    ControlMode,
    GimArmController,
    init_logging,
)
from pynput import keyboard

# Frame names (must match URDF)
EEF_FRAME = "arm6_tool0"
MID_FRAME = "arm6_link4"

# Control parameters
POSITION_STEP = 0.002  # meters per loop iteration when key held
ORIENTATION_STEP = 0.02  # radians per loop iteration when key held
GRIPPER_STEP = 0.01
DT = 0.01  # 100 Hz control loop
RESET_DURATION = 3.0  # seconds for smooth reset

# Global state
running = True
pressed_keys: set[str] = set()


def signal_handler(_signum, _frame):
    global running
    running = False


class ButterworthFilter:
    """Second-order Butterworth low-pass filter for smoothing."""

    def __init__(self, cutoff_hz: float, dt: float, size: int):
        self.cutoff = cutoff_hz
        self.dt = dt
        self.size = size
        self._compute_coeffs()
        self.x1 = np.zeros(size, dtype=np.float64)
        self.x2 = np.zeros(size, dtype=np.float64)
        self.y1 = np.zeros(size, dtype=np.float64)
        self.y2 = np.zeros(size, dtype=np.float64)

    def _compute_coeffs(self):
        if self.cutoff <= 0.0:
            self.b0, self.b1, self.b2 = 1.0, 0.0, 0.0
            self.a1, self.a2 = 0.0, 0.0
            return
        k = math.tan(math.pi * self.cutoff * self.dt)
        norm = 1.0 + math.sqrt(2.0) * k + k * k
        self.b0 = (k * k) / norm
        self.b1 = 2.0 * self.b0
        self.b2 = self.b0
        self.a1 = 2.0 * (k * k - 1.0) / norm
        self.a2 = (1.0 - math.sqrt(2.0) * k + k * k) / norm

    def process(self, x: np.ndarray) -> np.ndarray:
        if self.cutoff <= 0.0:
            return x.copy()
        y = (self.b0 * x + self.b1 * self.x1 + self.b2 * self.x2
             - self.a1 * self.y1 - self.a2 * self.y2)
        self.x2, self.x1 = self.x1.copy(), x.copy()
        self.y2, self.y1 = self.y1.copy(), y.copy()
        return y


def update_matrix(pos: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    """Create 4x4 transform matrix from position and RPY angles."""
    T = np.eye(4)
    T[:3, :3] = pin.rpy.rpyToMatrix(*rpy)
    T[:3, 3] = pos
    return T


def smoothstep(t: float) -> float:
    """Smooth interpolation using quintic polynomial."""
    t = max(0.0, min(1.0, t))
    return 10 * t**3 - 15 * t**4 + 6 * t**5


class KeyboardTeleop:
    """Keyboard teleop controller using Placo IK and GimArmController."""

    def __init__(
        self,
        controller: GimArmController,
        urdf_path: str,
    ):
        self.controller = controller
        self.dof = controller.get_dof()

        # Load Placo robot model
        self.robot = placo.RobotWrapper(urdf_path, placo.Flags.ignore_collisions)

        # Setup IK solver
        self.solver = placo.KinematicsSolver(self.robot)
        self.solver.mask_fbase(True)
        self.solver.dt = DT
        self.solver.enable_velocity_limits(True)
        self.solver.enable_joint_limits(True)

        # Add frame tasks
        self.ee_task = self.solver.add_frame_task(EEF_FRAME, np.eye(4))
        self.ee_task.configure(EEF_FRAME, "soft", 40.0, 40.0)
        self.mid_task = self.solver.add_frame_task(MID_FRAME, np.eye(4))
        self.mid_task.configure(MID_FRAME, "soft", 2.0, 0.5)

        # Get joint names (must match URDF)
        self.joint_names = [f"arm6_joint{i}" for i in range(1, 7)]

        # Initialize robot state from controller
        self._sync_from_hardware()

        # Get current poses
        eef_pose = self.robot.get_T_world_frame(EEF_FRAME)
        mid_pose = self.robot.get_T_world_frame(MID_FRAME)

        # Target states
        self.target_pos = eef_pose[:3, 3].copy()
        self.target_rpy = pin.rpy.matrixToRpy(eef_pose[:3, :3])
        self.target_pos_mid = mid_pose[:3, 3].copy()
        self.target_rpy_mid = pin.rpy.matrixToRpy(mid_pose[:3, :3])

        # Home positions (save initial)
        self.home_tool_pos = self.target_pos.copy()
        self.home_tool_rpy = self.target_rpy.copy()
        self.home_mid_pos = self.target_pos_mid.copy()
        self.home_mid_rpy = self.target_rpy_mid.copy()

        # Control state
        self.current_link = "tool0"  # or "mid"
        self.gripper_open = controller.gripper_open_position
        self.gripper_closed = controller.gripper_closed_position
        self.gripper_position = self.gripper_closed

        # Velocity and acceleration filtering (matching ROS2 arm6_keyboard_teleop.py)
        self.prev_joints = np.zeros(self.dof)
        self.prev_velocities = np.zeros(self.dof)
        self.velocity_filter = ButterworthFilter(4.0, DT, self.dof)
        self.accel_filter = ButterworthFilter(6.0, DT, self.dof)  # Match ROS2: 6.0 Hz

        # Reset state
        self.reset_steps = 0
        self.reset_total_steps = max(1, int(RESET_DURATION / DT))
        self.reset_tool_start = np.zeros(3)
        self.reset_mid_start = np.zeros(3)
        self.reset_tool_rpy_start = np.zeros(3)
        self.reset_mid_rpy_start = np.zeros(3)
        self.reset_gripper_start = self.gripper_closed

        # Keyboard listener
        self.listener: Optional[keyboard.Listener] = None

    def _sync_from_hardware(self):
        """Sync Placo model state from hardware reading."""
        reading = self.controller.get_reading()
        if reading is not None:
            for i, name in enumerate(self.joint_names):
                self.robot.set_joint(name, reading.position[i])
            self.robot.update_kinematics()

    def start_keyboard(self):
        """Start keyboard listener."""
        self.listener = keyboard.Listener(
            on_press=self._on_press,
            on_release=self._on_release
        )
        self.listener.start()

    def stop_keyboard(self):
        """Stop keyboard listener."""
        if self.listener:
            self.listener.stop()
            self.listener = None

    def _on_press(self, key):
        global running
        try:
            if hasattr(key, 'char') and key.char:
                pressed_keys.add(key.char.lower())
        except AttributeError:
            pass

        # Handle special keys
        if key == keyboard.Key.esc:
            running = False
            return False
        elif key == keyboard.Key.space:
            self.controller.set_mode(ControlMode.IDLE)
            print("EMERGENCY STOP - Switched to IDLE mode")
        elif key == keyboard.Key.f1:
            self._set_mode(ControlMode.IDLE)
        elif key == keyboard.Key.f2:
            self._set_mode(ControlMode.GRAVITY_COMP)
        elif key == keyboard.Key.f3:
            self._set_mode(ControlMode.MOMENTUM_OBSERVER)
        elif key == keyboard.Key.f4:
            self._set_mode(ControlMode.POSITION)

    def _on_release(self, key):
        try:
            if hasattr(key, 'char') and key.char:
                pressed_keys.discard(key.char.lower())
        except AttributeError:
            pass
        if key == keyboard.Key.esc:
            return False

    def _set_mode(self, mode: ControlMode):
        """Switch control mode and sync state."""
        self.controller.set_mode(mode)
        print(f"Mode: {mode.name}")

        # Sync Placo model when entering modes that use IK
        if mode in (ControlMode.POSITION, ControlMode.GRAVITY_COMP, ControlMode.MOMENTUM_OBSERVER):
            self._sync_from_hardware()
            # Update targets from current pose
            eef_pose = self.robot.get_T_world_frame(EEF_FRAME)
            mid_pose = self.robot.get_T_world_frame(MID_FRAME)
            self.target_pos = eef_pose[:3, 3].copy()
            self.target_rpy = pin.rpy.matrixToRpy(eef_pose[:3, :3])
            self.target_pos_mid = mid_pose[:3, 3].copy()
            self.target_rpy_mid = pin.rpy.matrixToRpy(mid_pose[:3, :3])
            # Reset velocity/acceleration state
            self.prev_joints = np.array([self.robot.get_joint(name) for name in self.joint_names])
            self.prev_velocities = np.zeros(self.dof)

    def step(self):
        """Process one control step."""
        # Handle frame toggle
        if "b" in pressed_keys:
            self.current_link = "mid" if self.current_link == "tool0" else "tool0"
            link_name = "Link4" if self.current_link == "mid" else "Tool0"
            print(f"Control frame -> {link_name}")
            pressed_keys.discard("b")

        # Modes that support keyboard control via IK
        active_modes = (ControlMode.POSITION, ControlMode.GRAVITY_COMP, ControlMode.MOMENTUM_OBSERVER)

        # Process motion keys in active control modes when not resetting
        if self.controller.get_mode() in active_modes and self.reset_steps == 0:
            pos = self.target_pos if self.current_link == "tool0" else self.target_pos_mid
            rpy = self.target_rpy if self.current_link == "tool0" else self.target_rpy_mid

            # Position control
            if "w" in pressed_keys:
                pos[0] += POSITION_STEP
            if "s" in pressed_keys:
                pos[0] -= POSITION_STEP
            if "a" in pressed_keys:
                pos[1] += POSITION_STEP
            if "d" in pressed_keys:
                pos[1] -= POSITION_STEP
            if "q" in pressed_keys:
                pos[2] -= POSITION_STEP
            if "e" in pressed_keys:
                pos[2] += POSITION_STEP

            # Orientation control
            if "i" in pressed_keys:
                rpy[1] += ORIENTATION_STEP
            if "k" in pressed_keys:
                rpy[1] -= ORIENTATION_STEP
            if "j" in pressed_keys:
                rpy[2] -= ORIENTATION_STEP
            if "l" in pressed_keys:
                rpy[2] += ORIENTATION_STEP
            if "u" in pressed_keys:
                rpy[0] += ORIENTATION_STEP
            if "o" in pressed_keys:
                rpy[0] -= ORIENTATION_STEP

            # Gripper control
            if "z" in pressed_keys:
                self.gripper_position = min(self.gripper_closed, self.gripper_position + GRIPPER_STEP)
            if "x" in pressed_keys:
                self.gripper_position = max(self.gripper_open, self.gripper_position - GRIPPER_STEP)

        # Handle reset
        if "r" in pressed_keys:
            self.reset_steps = self.reset_total_steps
            self.reset_tool_start[:] = self.target_pos
            self.reset_mid_start[:] = self.target_pos_mid
            self.reset_tool_rpy_start[:] = self.target_rpy
            self.reset_mid_rpy_start[:] = self.target_rpy_mid
            self.reset_gripper_start = self.gripper_position
            pressed_keys.discard("r")
            print(f"Starting {RESET_DURATION:.1f}s smooth reset to home...")

        # Process reset interpolation
        if self.reset_steps > 0:
            progress = 1.0 - (self.reset_steps / self.reset_total_steps)
            blend = smoothstep(progress)

            self.target_pos = self.reset_tool_start + (self.home_tool_pos - self.reset_tool_start) * blend
            self.target_pos_mid = self.reset_mid_start + (self.home_mid_pos - self.reset_mid_start) * blend
            self.target_rpy = self.reset_tool_rpy_start + (self.home_tool_rpy - self.reset_tool_rpy_start) * blend
            self.target_rpy_mid = self.reset_mid_rpy_start + (self.home_mid_rpy - self.reset_mid_rpy_start) * blend
            self.gripper_position = self.reset_gripper_start + (self.gripper_closed - self.reset_gripper_start) * blend

            self.reset_steps -= 1
            if self.reset_steps == 0:
                self.target_pos[:] = self.home_tool_pos
                self.target_rpy[:] = self.home_tool_rpy
                self.target_pos_mid[:] = self.home_mid_pos
                self.target_rpy_mid[:] = self.home_mid_rpy
                self.gripper_position = self.gripper_closed
                print("Reset complete.")

        # Update IK targets
        self.ee_task.T_world_frame = update_matrix(self.target_pos, self.target_rpy)
        self.mid_task.T_world_frame = update_matrix(self.target_pos_mid, self.target_rpy_mid)

        # Solve IK
        self.solver.solve(True)
        self.robot.update_kinematics()

        # Extract joint positions
        joints = np.array([self.robot.get_joint(name) for name in self.joint_names])

        # Compute filtered velocities
        raw_velocities = (joints - self.prev_joints) / DT
        velocities = self.velocity_filter.process(raw_velocities)

        # Compute filtered accelerations
        raw_accelerations = (velocities - self.prev_velocities) / DT
        accelerations = self.accel_filter.process(raw_accelerations)

        # Zero velocities/accelerations during reset (match ROS2)
        if self.reset_steps > 0:
            velocities = np.zeros_like(velocities)
            accelerations = np.zeros_like(accelerations)

        self.prev_joints = joints.copy()
        self.prev_velocities = velocities.copy()

        # Send to controller based on mode
        mode = self.controller.get_mode()

        if mode == ControlMode.POSITION:
            self.controller.set_position_target(joints, velocities)

        elif mode in (ControlMode.GRAVITY_COMP, ControlMode.MOMENTUM_OBSERVER):
            # Send feedforward target for dynamics computation
            self.controller.set_feedforward_target(joints, velocities, accelerations)

        # Gripper control for all active modes
        if mode in (ControlMode.POSITION, ControlMode.GRAVITY_COMP, ControlMode.MOMENTUM_OBSERVER):
            if self.controller.has_gripper():
                self.controller.set_gripper(self.gripper_position)

        return joints, velocities


def print_help():
    """Print control instructions."""
    print("""
=== Keyboard Teleop for GIM Arm (Placo IK) ===

Cartesian Position (all active modes):
  W/S - X +/- (forward/backward)
  A/D - Y +/- (left/right)
  Q/E - Z -/+ (down/up)

Cartesian Orientation:
  U/O - Roll +/-
  I/K - Pitch +/-
  J/L - Yaw +/-

Gripper:
  Z - Close gripper
  X - Open gripper

Mode Switching:
  F1 - IDLE (hold position, no keyboard control)
  F2 - GRAVITY_COMP (full dynamics feedforward: g + M*ddq + C*dq)
  F3 - MOMENTUM_OBSERVER (full dynamics + external torque compensation)
  F4 - POSITION (motor PD control + gravity feedforward)

Other:
  B     - Toggle control frame (Tool0 / Link4)
  R     - Smooth reset to home position
  Space - Emergency stop (IDLE mode)
  ESC   - Exit

""")


def print_status(ctrl: GimArmController, teleop: KeyboardTeleop):
    """Print current arm status."""
    reading = ctrl.get_reading()
    if reading is None:
        return

    mode = ctrl.get_mode()
    pos_str = ", ".join(f"{p:7.3f}" for p in reading.position)
    link_name = "Link4" if teleop.current_link == "mid" else "Tool0"

    # Get current EEF pose
    eef_pose = teleop.robot.get_T_world_frame(EEF_FRAME)
    xyz = eef_pose[:3, 3]
    rpy = pin.rpy.matrixToRpy(eef_pose[:3, :3])

    print(f"\n--- Status ({mode.name}) | Control: {link_name} ---")
    print(f"Joints:   [{pos_str}] rad")
    print(f"EEF XYZ:  [{xyz[0]:7.4f}, {xyz[1]:7.4f}, {xyz[2]:7.4f}] m")
    print(f"EEF RPY:  [{rpy[0]:7.3f}, {rpy[1]:7.3f}, {rpy[2]:7.3f}] rad")
    print(f"Gripper:  {teleop.gripper_position:.3f}")
    if reading.gripper_position is not None:
        print(f"Gripper motor: {reading.gripper_position:7.4f} rad")

    # Show external torque if available
    if reading.external_torque is not None:
        ext_str = ", ".join(f"{t:6.2f}" for t in reading.external_torque)
        print(f"Ext Torque: [{ext_str}] Nm")

    if reading.has_fault:
        print(f"FAULT on joints: {reading.fault_joints}")


def main():
    global running

    parser = argparse.ArgumentParser(
        description="Keyboard Teleop for GIM Arm (Placo IK)",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument("-c", "--can", default="can0", help="CAN interface (default: can0)")
    parser.add_argument("--no-gripper", action="store_true", help="Disable gripper")
    parser.add_argument(
        "-m", "--mode",
        choices=["idle", "gravity_comp", "momentum", "position"],
        default="position",
        help="Initial control mode (default: position)"
    )
    parser.add_argument(
        "-t", "--gripper-type",
        choices=["parallel", "single_side"],
        default="parallel",
        help="Gripper type (default: parallel)"
    )
    parser.add_argument("--urdf", type=str, default=None,
                        help="Path to URDF directory (auto-detected if not specified)")
    args = parser.parse_args()

    # Install signal handlers
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # Initialize logging
    init_logging("info")

    # Mode mapping
    mode_map = {
        "idle": ControlMode.IDLE,
        "gravity_comp": ControlMode.GRAVITY_COMP,
        "momentum": ControlMode.MOMENTUM_OBSERVER,
        "position": ControlMode.POSITION,
    }
    initial_mode = mode_map[args.mode]

    # Create configuration
    config = ControllerConfig(
        can_interface=args.can,
        enable_gripper=not args.no_gripper,
        gripper_type=args.gripper_type,
        # feedforward_mode="full",  # Enable g + M*ddq + C*dq for GRAVITY_COMP/MOMENTUM modes
    )

    # Create controller
    controller = GimArmController(config)

    # Start controller
    print("Starting controller...")
    if not controller.start(return_to_zero=True):
        print("Failed to start controller")
        return 1

    print(f"Controller started with {controller.get_dof()} DOF")
    if controller.has_gripper():
        print("Gripper enabled")

    # Find URDF path
    if args.urdf:
        urdf_path = args.urdf
    else:
        # Use the default URDF from gim_arm_control
        from gim_arm_control.utils.urdf_loader import get_default_urdf_path
        urdf_path = get_default_urdf_path()

    print(f"Loading Placo model from: {urdf_path}")

    # Create teleop controller
    try:
        teleop = KeyboardTeleop(controller, urdf_path)
    except Exception as e:
        print(f"Failed to initialize Placo IK: {e}")
        controller.stop()
        return 1

    # Set initial mode
    controller.set_mode(initial_mode)
    print(f"Initial mode: {initial_mode.name}")

    # Print help
    print_help()

    # Start keyboard listener
    teleop.start_keyboard()

    # Main loop
    print_interval = 1.0
    last_print_time = time.time()
    next_loop_time = time.perf_counter()

    try:
        while running:
            # Run control step
            teleop.step()

            # Print status periodically
            current_time = time.time()
            if current_time - last_print_time >= print_interval:
                last_print_time = current_time
                print_status(controller, teleop)

            # Maintain loop rate
            next_loop_time += DT
            sleep_time = next_loop_time - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        pass

    print("\nStopping...")
    teleop.stop_keyboard()
    controller.stop()
    print("Done.")
    return 0


if __name__ == "__main__":
    exit(main())
