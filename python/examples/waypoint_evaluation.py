#!/usr/bin/env python3
"""
Waypoint evaluation script for GimArmController.

This script evaluates control mode performance by commanding fixed Cartesian waypoints
and logging commanded vs measured positions.

Waypoint Sequence:
1. Phase 1 - Slow Ramp (3s): Smoothly move forward (+0.1m X) and up (+0.1m Z) using quintic interpolation
2. Phase 2a - Step Up (1s hold): Instantaneous step up by +0.1m Z, hold for settling
3. Phase 2b - Step Down (1s hold): Instantaneous step down by -0.1m Z, hold for settling
4. Phase 2c - Step Up (1s hold): Repeat step up by +0.1m Z
5. Phase 2d - Step Down (1s hold): Repeat step down by -0.1m Z

Total duration: 7 seconds (3s ramp + 4×1s steps)

Usage:
    python examples/waypoint_evaluation.py --can can0 --mode position --output position_results.csv
    python examples/waypoint_evaluation.py --can can0 --mode gravity_comp --output gc_results.csv
    python examples/waypoint_evaluation.py --can can0 --mode momentum --output momentum_results.csv
"""

import argparse
import csv
import math
import signal
import time
from dataclasses import dataclass
from typing import List

import numpy as np
import pinocchio as pin
import placo
from gim_arm_control import (
    ControllerConfig,
    ControlMode,
    GimArmController,
    init_logging,
)

# Frame names (must match URDF)
EEF_FRAME = "arm6_tool0"
MID_FRAME = "arm6_link4"

# Control parameters
DT = 0.01  # 100 Hz control loop

# Global state
running = True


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
        y = (
            self.b0 * x
            + self.b1 * self.x1
            + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2
        )
        self.x2, self.x1 = self.x1.copy(), x.copy()
        self.y2, self.y1 = self.y1.copy(), y.copy()
        return y


def smoothstep(t: float) -> float:
    """Smooth interpolation using quintic polynomial."""
    t = max(0.0, min(1.0, t))
    return 10 * t**3 - 15 * t**4 + 6 * t**5


def update_matrix(pos: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    """Create 4x4 transform matrix from position and RPY angles."""
    T = np.eye(4)
    T[:3, :3] = pin.rpy.rpyToMatrix(*rpy)
    T[:3, 3] = pos
    return T


@dataclass
class LogEntry:
    """Single log entry for CSV output."""

    timestamp: float
    phase: str
    cmd_eef_x: float
    cmd_eef_y: float
    cmd_eef_z: float
    cmd_q1: float
    cmd_q2: float
    cmd_q3: float
    cmd_q4: float
    cmd_q5: float
    cmd_q6: float
    meas_eef_x: float
    meas_eef_y: float
    meas_eef_z: float
    meas_q1: float
    meas_q2: float
    meas_q3: float
    meas_q4: float
    meas_q5: float
    meas_q6: float
    error_eef_x: float
    error_eef_y: float
    error_eef_z: float
    control_mode: str


class DataLogger:
    """Handles CSV logging with timestamped entries."""

    def __init__(self, output_path: str):
        self.output_path = output_path
        self.entries: List[LogEntry] = []

    def log(self, entry: LogEntry) -> None:
        """Add an entry to the log."""
        self.entries.append(entry)

    def save(self) -> None:
        """Save all entries to CSV file."""
        if not self.entries:
            print("No entries to save.")
            return

        fieldnames = [
            "timestamp",
            "phase",
            "cmd_eef_x",
            "cmd_eef_y",
            "cmd_eef_z",
            "cmd_q1",
            "cmd_q2",
            "cmd_q3",
            "cmd_q4",
            "cmd_q5",
            "cmd_q6",
            "meas_eef_x",
            "meas_eef_y",
            "meas_eef_z",
            "meas_q1",
            "meas_q2",
            "meas_q3",
            "meas_q4",
            "meas_q5",
            "meas_q6",
            "error_eef_x",
            "error_eef_y",
            "error_eef_z",
            "control_mode",
        ]

        with open(self.output_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for entry in self.entries:
                writer.writerow(
                    {
                        "timestamp": f"{entry.timestamp:.4f}",
                        "phase": entry.phase,
                        "cmd_eef_x": f"{entry.cmd_eef_x:.6f}",
                        "cmd_eef_y": f"{entry.cmd_eef_y:.6f}",
                        "cmd_eef_z": f"{entry.cmd_eef_z:.6f}",
                        "cmd_q1": f"{entry.cmd_q1:.6f}",
                        "cmd_q2": f"{entry.cmd_q2:.6f}",
                        "cmd_q3": f"{entry.cmd_q3:.6f}",
                        "cmd_q4": f"{entry.cmd_q4:.6f}",
                        "cmd_q5": f"{entry.cmd_q5:.6f}",
                        "cmd_q6": f"{entry.cmd_q6:.6f}",
                        "meas_eef_x": f"{entry.meas_eef_x:.6f}",
                        "meas_eef_y": f"{entry.meas_eef_y:.6f}",
                        "meas_eef_z": f"{entry.meas_eef_z:.6f}",
                        "meas_q1": f"{entry.meas_q1:.6f}",
                        "meas_q2": f"{entry.meas_q2:.6f}",
                        "meas_q3": f"{entry.meas_q3:.6f}",
                        "meas_q4": f"{entry.meas_q4:.6f}",
                        "meas_q5": f"{entry.meas_q5:.6f}",
                        "meas_q6": f"{entry.meas_q6:.6f}",
                        "error_eef_x": f"{entry.error_eef_x:.6f}",
                        "error_eef_y": f"{entry.error_eef_y:.6f}",
                        "error_eef_z": f"{entry.error_eef_z:.6f}",
                        "control_mode": entry.control_mode,
                    }
                )

        print(f"Saved {len(self.entries)} entries to {self.output_path}")


@dataclass
class WaypointPhase:
    """Defines a trajectory phase."""

    name: str
    duration: float  # seconds
    delta_x: float  # meters
    delta_y: float  # meters
    delta_z: float  # meters
    is_step: bool  # True for instantaneous step, False for smooth ramp


class WaypointGenerator:
    """Generates target positions for each phase."""

    def __init__(
        self,
        initial_pos: np.ndarray,
        initial_rpy: np.ndarray,
        ramp_amplitude: float = 0.1,
        step_amplitude: float = 0.1,
    ):
        self.initial_pos = initial_pos.copy()
        self.initial_rpy = initial_rpy.copy()
        self.ramp_amplitude = ramp_amplitude
        self.step_amplitude = step_amplitude

        # Define phases using amplitudes
        self.phases: List[WaypointPhase] = [
            WaypointPhase(
                "ramp", 3.0, ramp_amplitude, 0.0, ramp_amplitude, is_step=False
            ),
            WaypointPhase("step_up_1", 1.0, 0.0, 0.0, step_amplitude, is_step=True),
            WaypointPhase("step_down_1", 1.0, 0.0, 0.0, -step_amplitude, is_step=True),
            WaypointPhase("step_up_2", 1.0, 0.0, 0.0, step_amplitude, is_step=True),
            WaypointPhase("step_down_2", 1.0, 0.0, 0.0, -step_amplitude, is_step=True),
        ]

        # Build cumulative offsets for each phase
        self._build_phase_targets()

    def _build_phase_targets(self):
        """Build start/end positions for each phase."""
        self.phase_starts: List[np.ndarray] = []
        self.phase_ends: List[np.ndarray] = []
        self.phase_start_times: List[float] = []
        self.phase_end_times: List[float] = []

        current_pos = self.initial_pos.copy()
        current_time = 0.0

        for phase in self.phases:
            self.phase_starts.append(current_pos.copy())
            self.phase_start_times.append(current_time)

            # End position for this phase
            end_pos = current_pos.copy()
            end_pos[0] += phase.delta_x
            end_pos[1] += phase.delta_y
            end_pos[2] += phase.delta_z

            self.phase_ends.append(end_pos.copy())
            self.phase_end_times.append(current_time + phase.duration)

            current_pos = end_pos.copy()
            current_time += phase.duration

        self.total_duration = current_time

    def get_target(self, t: float) -> tuple:
        """Get target position and phase name at time t.

        Returns:
            Tuple of (target_pos, target_rpy, phase_name)
        """
        if t < 0:
            t = 0
        if t >= self.total_duration:
            # Return final position
            return self.phase_ends[-1].copy(), self.initial_rpy.copy(), "done"

        # Find current phase
        for i, phase in enumerate(self.phases):
            if t < self.phase_end_times[i]:
                start_pos = self.phase_starts[i]
                end_pos = self.phase_ends[i]
                phase_start_time = self.phase_start_times[i]

                # Time within phase
                t_phase = t - phase_start_time
                progress = t_phase / phase.duration

                if phase.is_step:
                    # Step: jump to end position immediately, then hold
                    target_pos = end_pos.copy()
                else:
                    # Ramp: smooth interpolation using quintic polynomial
                    blend = smoothstep(progress)
                    target_pos = start_pos + (end_pos - start_pos) * blend

                return target_pos, self.initial_rpy.copy(), phase.name

        # Fallback (should not reach here)
        return self.phase_ends[-1].copy(), self.initial_rpy.copy(), "done"

    def is_done(self, t: float) -> bool:
        """Check if all phases are complete."""
        return t >= self.total_duration


class WaypointEvaluator:
    """Main class orchestrating IK, control, and logging."""

    def __init__(
        self,
        controller: GimArmController,
        urdf_path: str,
        logger: DataLogger,
        mode: ControlMode,
        ramp_amplitude: float = 0.1,
        step_amplitude: float = 0.1,
    ):
        self.controller = controller
        self.logger = logger
        self.mode = mode
        self.dof = controller.get_dof()
        self.ramp_amplitude = ramp_amplitude
        self.step_amplitude = step_amplitude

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

        # Target states (orientation will be maintained)
        self.initial_pos = eef_pose[:3, 3].copy()
        self.initial_rpy = pin.rpy.matrixToRpy(eef_pose[:3, :3])
        self.mid_pos = mid_pose[:3, 3].copy()
        self.mid_rpy = pin.rpy.matrixToRpy(mid_pose[:3, :3])

        # Velocity and acceleration filtering
        self.prev_joints = np.zeros(self.dof)
        self.prev_velocities = np.zeros(self.dof)
        self.velocity_filter = ButterworthFilter(4.0, DT, self.dof)
        self.accel_filter = ButterworthFilter(6.0, DT, self.dof)

        # Initialize previous joints from current state
        reading = self.controller.get_reading()
        if reading is not None:
            self.prev_joints = reading.position.copy()

        # Create waypoint generator
        self.waypoint_gen = WaypointGenerator(
            self.initial_pos, self.initial_rpy, self.ramp_amplitude, self.step_amplitude
        )

        print(
            f"Initial EEF position: [{self.initial_pos[0]:.4f}, {self.initial_pos[1]:.4f}, {self.initial_pos[2]:.4f}] m"
        )
        print(
            f"Ramp amplitude: {self.ramp_amplitude:.3f} m, Step amplitude: {self.step_amplitude:.3f} m"
        )
        print(f"Total trajectory duration: {self.waypoint_gen.total_duration:.1f}s")

    def _sync_from_hardware(self):
        """Sync Placo model state from hardware reading."""
        reading = self.controller.get_reading()
        if reading is not None:
            for i, name in enumerate(self.joint_names):
                self.robot.set_joint(name, reading.position[i])
            self.robot.update_kinematics()

    def run(self) -> bool:
        """Run the evaluation sequence.

        Returns:
            True if completed successfully, False if interrupted.
        """
        global running

        # Set control mode
        self.controller.set_mode(self.mode)
        print(f"Control mode: {self.mode.name}")

        start_time = time.perf_counter()
        next_loop_time = start_time
        last_print_time = start_time

        while running and not self.waypoint_gen.is_done(
            time.perf_counter() - start_time
        ):
            current_time = time.perf_counter()
            t = current_time - start_time

            # Get target from waypoint generator
            target_pos, target_rpy, phase_name = self.waypoint_gen.get_target(t)

            # Update IK targets (keep mid-link target fixed)
            self.ee_task.T_world_frame = update_matrix(target_pos, target_rpy)
            self.mid_task.T_world_frame = update_matrix(self.mid_pos, self.mid_rpy)

            # Solve IK
            self.solver.solve(True)
            self.robot.update_kinematics()

            # Extract joint positions
            cmd_joints = np.array(
                [self.robot.get_joint(name) for name in self.joint_names]
            )

            # Compute filtered velocities
            raw_velocities = (cmd_joints - self.prev_joints) / DT
            velocities = self.velocity_filter.process(raw_velocities)

            # Compute filtered accelerations
            raw_accelerations = (velocities - self.prev_velocities) / DT
            accelerations = self.accel_filter.process(raw_accelerations)

            self.prev_joints = cmd_joints.copy()
            self.prev_velocities = velocities.copy()

            # Send to controller based on mode
            if self.mode == ControlMode.POSITION:
                self.controller.set_position_target(cmd_joints, velocities)
            elif self.mode in (ControlMode.GRAVITY_COMP, ControlMode.MOMENTUM_OBSERVER):
                self.controller.set_feedforward_target(
                    cmd_joints, velocities, accelerations
                )

            # Read measured state from controller
            reading = self.controller.get_reading()
            if reading is not None:
                meas_joints = reading.position

                # Compute measured EEF via FK
                for i, name in enumerate(self.joint_names):
                    self.robot.set_joint(name, meas_joints[i])
                self.robot.update_kinematics()
                meas_eef_pose = self.robot.get_T_world_frame(EEF_FRAME)
                meas_eef_pos = meas_eef_pose[:3, 3]

                # Compute commanded EEF position (from IK solution)
                for i, name in enumerate(self.joint_names):
                    self.robot.set_joint(name, cmd_joints[i])
                self.robot.update_kinematics()
                cmd_eef_pose = self.robot.get_T_world_frame(EEF_FRAME)
                cmd_eef_pos = cmd_eef_pose[:3, 3]

                # Compute error
                error = cmd_eef_pos - meas_eef_pos

                # Log entry
                entry = LogEntry(
                    timestamp=t,
                    phase=phase_name,
                    cmd_eef_x=cmd_eef_pos[0],
                    cmd_eef_y=cmd_eef_pos[1],
                    cmd_eef_z=cmd_eef_pos[2],
                    cmd_q1=cmd_joints[0],
                    cmd_q2=cmd_joints[1],
                    cmd_q3=cmd_joints[2],
                    cmd_q4=cmd_joints[3],
                    cmd_q5=cmd_joints[4],
                    cmd_q6=cmd_joints[5],
                    meas_eef_x=meas_eef_pos[0],
                    meas_eef_y=meas_eef_pos[1],
                    meas_eef_z=meas_eef_pos[2],
                    meas_q1=meas_joints[0],
                    meas_q2=meas_joints[1],
                    meas_q3=meas_joints[2],
                    meas_q4=meas_joints[3],
                    meas_q5=meas_joints[4],
                    meas_q6=meas_joints[5],
                    error_eef_x=error[0],
                    error_eef_y=error[1],
                    error_eef_z=error[2],
                    control_mode=self.mode.name,
                )
                self.logger.log(entry)

            # Print status periodically
            if current_time - last_print_time >= 0.5:
                last_print_time = current_time
                print(
                    f"  t={t:.2f}s | phase={phase_name} | target=[{target_pos[0]:.4f}, {target_pos[1]:.4f}, {target_pos[2]:.4f}]"
                )

            # Maintain loop rate
            next_loop_time += DT
            sleep_time = next_loop_time - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)

        return not self.waypoint_gen.is_done(time.perf_counter() - start_time)

    def return_to_initial(self, duration: float = 3.0) -> None:
        """Smoothly ramp the arm back to its initial EEF position.

        Args:
            duration: Time in seconds for the return motion (default 3.0).
        """
        global running

        print(f"Returning to initial position over {duration:.1f}s...")

        # Sync current state from hardware
        self._sync_from_hardware()

        # Get current EEF position
        current_eef_pose = self.robot.get_T_world_frame(EEF_FRAME)
        start_pos = current_eef_pose[:3, 3].copy()
        start_rpy = pin.rpy.matrixToRpy(current_eef_pose[:3, :3])

        # Target is the initial position
        target_pos = self.initial_pos.copy()
        target_rpy = self.initial_rpy.copy()

        # Reset filters for clean motion
        self.prev_joints = np.array(
            [self.robot.get_joint(name) for name in self.joint_names]
        )
        self.prev_velocities = np.zeros(self.dof)
        self.velocity_filter = ButterworthFilter(4.0, DT, self.dof)
        self.accel_filter = ButterworthFilter(6.0, DT, self.dof)

        start_time = time.perf_counter()
        next_loop_time = start_time

        while running:
            current_time = time.perf_counter()
            t = current_time - start_time

            if t >= duration:
                break

            # Compute blend using quintic smoothstep
            progress = t / duration
            blend = smoothstep(progress)

            # Interpolate position and orientation
            interp_pos = start_pos + (target_pos - start_pos) * blend
            interp_rpy = start_rpy + (target_rpy - start_rpy) * blend

            # Update IK targets
            self.ee_task.T_world_frame = update_matrix(interp_pos, interp_rpy)
            self.mid_task.T_world_frame = update_matrix(self.mid_pos, self.mid_rpy)

            # Solve IK
            self.solver.solve(True)
            self.robot.update_kinematics()

            # Extract joint positions
            cmd_joints = np.array(
                [self.robot.get_joint(name) for name in self.joint_names]
            )

            # Compute filtered velocities
            raw_velocities = (cmd_joints - self.prev_joints) / DT
            velocities = self.velocity_filter.process(raw_velocities)

            # Compute filtered accelerations
            raw_accelerations = (velocities - self.prev_velocities) / DT
            accelerations = self.accel_filter.process(raw_accelerations)

            self.prev_joints = cmd_joints.copy()
            self.prev_velocities = velocities.copy()

            # Send to controller based on mode
            if self.mode == ControlMode.POSITION:
                self.controller.set_position_target(cmd_joints, velocities)
            elif self.mode in (ControlMode.GRAVITY_COMP, ControlMode.MOMENTUM_OBSERVER):
                self.controller.set_feedforward_target(
                    cmd_joints, velocities, accelerations
                )

            # Maintain loop rate
            next_loop_time += DT
            sleep_time = next_loop_time - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)

        print("Return to initial position complete.")


def main():
    global running

    parser = argparse.ArgumentParser(
        description="Waypoint Evaluation for GIM Arm",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument(
        "-c", "--can", default="can0", help="CAN interface (default: can0)"
    )
    parser.add_argument(
        "-o",
        "--output",
        default="waypoint_eval.csv",
        help="Output CSV file (default: waypoint_eval.csv)",
    )
    parser.add_argument(
        "-m",
        "--mode",
        choices=["position", "gravity_comp", "momentum"],
        default="position",
        help="Control mode (default: position)",
    )
    parser.add_argument(
        "--urdf",
        type=str,
        default=None,
        help="Path to URDF directory (auto-detected if not specified)",
    )
    parser.add_argument(
        "--feedforward-mode",
        type=str,
        default="gravity",
        help="Feedforward mode for dynamics (default: gravity)",
    )
    parser.add_argument(
        "--ramp-amplitude",
        type=float,
        default=0.1,
        help="Ramp phase amplitude in meters for X and Z (default: 0.1)",
    )
    parser.add_argument(
        "--step-amplitude",
        type=float,
        default=0.1,
        help="Step phase amplitude in meters for Z (default: 0.1)",
    )
    args = parser.parse_args()

    # Install signal handlers
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # Initialize logging
    init_logging("info")

    # Mode mapping
    mode_map = {
        "position": ControlMode.POSITION,
        "gravity_comp": ControlMode.GRAVITY_COMP,
        "momentum": ControlMode.MOMENTUM_OBSERVER,
    }
    control_mode = mode_map[args.mode]

    # Create configuration
    config = ControllerConfig(
        can_interface=args.can,
        enable_gripper=False,
        feedforward_mode=args.feedforward_mode,
    )

    # Create controller
    controller = GimArmController(config)

    # Start controller
    print("Starting controller...")
    if not controller.start(return_to_zero=True):
        print("Failed to start controller")
        return 1

    print(f"Controller started with {controller.get_dof()} DOF")

    # Find URDF path
    if args.urdf:
        urdf_path = args.urdf
    else:
        from gim_arm_control.utils.urdf_loader import get_default_urdf_path

        urdf_path = get_default_urdf_path()

    print(f"Loading Placo model from: {urdf_path}")

    # Create data logger
    logger = DataLogger(args.output)

    # Create evaluator
    try:
        evaluator = WaypointEvaluator(
            controller,
            urdf_path,
            logger,
            control_mode,
            ramp_amplitude=args.ramp_amplitude,
            step_amplitude=args.step_amplitude,
        )
    except Exception as e:
        print(f"Failed to initialize evaluator: {e}")
        controller.stop()
        return 1

    # Run evaluation
    print("\nStarting waypoint evaluation...")
    print("Press Ctrl+C to stop early.")
    print("-" * 60)

    try:
        evaluator.run()
    except KeyboardInterrupt:
        pass

    print("-" * 60)
    print("\nEvaluation complete.")

    # Save data
    logger.save()

    # Return arm to initial EEF position
    evaluator.return_to_initial()

    # Stop controller
    print("Stopping controller...")
    controller.stop()
    print("Done.")

    return 0


if __name__ == "__main__":
    exit(main())
