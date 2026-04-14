/**
 * @file gim_arm_control_ext.cpp
 * @brief nanobind Python bindings for gim_arm_control library.
 */

#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/unique_ptr.h>
#include <nanobind/stl/vector.h>

#include <gim_arm_control/arm_config.hpp>
#include <gim_arm_control/arm_state.hpp>
#include <gim_arm_control/hardware_interface.hpp>
#include <gim_arm_control/logging.hpp>

namespace nb = nanobind;
using namespace nb::literals;
using namespace gim_arm_control;

NB_MODULE(_gim_arm_control_ext, m) {
  m.doc() = "Python bindings for GIM robot arm control library";

  // Suppress leak warnings - these are often false positives from Python
  // interpreter shutdown ordering, not actual memory leaks
  nb::set_leak_warnings(false);

  // ========== Enums ==========

  nb::enum_<MotorErrorCode>(m, "MotorErrorCode",
                            "Motor error codes from Damiao motors")
      .value("DISABLED", MotorErrorCode::DISABLED)
      .value("ENABLED", MotorErrorCode::ENABLED)
      .value("OVERVOLTAGE", MotorErrorCode::OVERVOLTAGE)
      .value("UNDERVOLTAGE", MotorErrorCode::UNDERVOLTAGE)
      .value("OVERCURRENT", MotorErrorCode::OVERCURRENT)
      .value("MOS_OVERTEMP", MotorErrorCode::MOS_OVERTEMP)
      .value("COIL_OVERTEMP", MotorErrorCode::COIL_OVERTEMP)
      .value("COMM_LOST", MotorErrorCode::COMM_LOST)
      .value("OVERLOAD", MotorErrorCode::OVERLOAD);

  nb::enum_<Arm6Config::Variant>(m, "Arm6Variant", "Arm variant selection")
      .value("GIM_ARM", Arm6Config::Variant::GIM_ARM, "GIM ARM6 robot arm")
      .value("GIM_ARM_XL", Arm6Config::Variant::GIM_ARM_XL,
             "GIM ARM6 XL robot arm (larger motors)");

  nb::enum_<Arm6Config::GripperType>(
      m, "GripperType", "Gripper type for different mechanical linkages")
      .value("PARALLEL", Arm6Config::GripperType::PARALLEL,
             "Parallel jaw gripper (original)")
      .value("SINGLE_SIDE", Arm6Config::GripperType::SINGLE_SIDE,
             "Single-side gripper (different linkage)");

  // ========== Structs ==========

  nb::class_<JointState>(m, "JointState", "State of a single joint")
      .def(nb::init<>())
      .def_rw("position", &JointState::position, "Position in radians")
      .def_rw("velocity", &JointState::velocity, "Velocity in rad/s")
      .def_rw("effort", &JointState::effort, "Torque in Nm")
      .def("__repr__", [](const JointState &s) {
        return "JointState(pos=" + std::to_string(s.position) +
               ", vel=" + std::to_string(s.velocity) +
               ", eff=" + std::to_string(s.effort) + ")";
      });

  nb::class_<MotorDiagnostics>(m, "MotorDiagnostics",
                               "Diagnostic information from a motor")
      .def(nb::init<>())
      .def_rw("error_code", &MotorDiagnostics::error_code,
              "Motor error/status code")
      .def_rw("mos_temperature", &MotorDiagnostics::mos_temperature,
              "MOSFET temperature (Celsius)")
      .def_rw("rotor_temperature", &MotorDiagnostics::rotor_temperature,
              "Rotor temperature (Celsius)")
      .def("has_fault", &MotorDiagnostics::has_fault,
           "Check if motor has a fault")
      .def("error_string", &MotorDiagnostics::error_string,
           "Get error description string")
      .def("__repr__", [](const MotorDiagnostics &d) {
        return "MotorDiagnostics(error=" + std::string(d.error_string()) +
               ", mos_temp=" + std::to_string(d.mos_temperature) +
               ", rotor_temp=" + std::to_string(d.rotor_temperature) + ")";
      });

  nb::class_<ArmState>(m, "ArmState", "Complete state of the arm")
      .def(nb::init<>())
      .def_prop_ro(
          "joints",
          [](const ArmState &s) {
            return std::vector<JointState>(s.joints); // Return copy
          },
          "State of each joint")
      .def_prop_ro(
          "diagnostics",
          [](const ArmState &s) {
            return std::vector<MotorDiagnostics>(s.diagnostics); // Return copy
          },
          "Diagnostics for each motor")
      .def_prop_ro(
          "gripper",
          [](const ArmState &s) {
            return s.gripper; // Return copy of optional
          },
          "Gripper state (if enabled)")
      .def_prop_ro(
          "gripper_diagnostics",
          [](const ArmState &s) {
            return s.gripper_diagnostics; // Return copy of optional
          },
          "Gripper diagnostics")
      .def("num_joints", &ArmState::num_joints,
           "Get number of joints (excluding gripper)")
      .def("has_any_fault", &ArmState::has_any_fault,
           "Check if any motor has a fault")
      .def("__repr__", [](const ArmState &s) {
        return "ArmState(joints=" + std::to_string(s.num_joints()) +
               ", has_fault=" + (s.has_any_fault() ? "True" : "False") + ")";
      });

  nb::class_<JointCommand>(m, "JointCommand", "Command for a single joint")
      .def(nb::init<>())
      .def_rw("position", &JointCommand::position,
              "Desired position in radians")
      .def_rw("velocity", &JointCommand::velocity, "Desired velocity in rad/s")
      .def_rw("effort", &JointCommand::effort, "Feedforward torque in Nm")
      .def_rw("kp", &JointCommand::kp, "Position gain (use default if < 0)")
      .def_rw("kd", &JointCommand::kd, "Velocity gain (use default if < 0)")
      .def("__repr__", [](const JointCommand &c) {
        return "JointCommand(pos=" + std::to_string(c.position) +
               ", vel=" + std::to_string(c.velocity) +
               ", eff=" + std::to_string(c.effort) + ")";
      });

  nb::class_<ArmCommand>(m, "ArmCommand", "Complete command for the arm")
      .def(nb::init<>())
      .def_rw("joints", &ArmCommand::joints, "Command for each joint")
      .def_rw("gripper", &ArmCommand::gripper, "Gripper command (if enabled)")
      .def_static("create", &ArmCommand::create, "dof"_a,
                  "has_gripper"_a = false,
                  "Create a command with specified DOF initialized to zero")
      .def("__repr__", [](const ArmCommand &c) {
        return "ArmCommand(joints=" + std::to_string(c.joints.size()) +
               ", has_gripper=" + (c.gripper.has_value() ? "True" : "False") +
               ")";
      });

  // ========== Configuration Classes ==========

  nb::class_<ArmConfigBase>(m, "ArmConfigBase",
                            "Base configuration interface for robot arms")
      .def_rw("can_interface", &ArmConfigBase::can_interface,
              "CAN interface name")
      .def_rw("enable_can_fd", &ArmConfigBase::enable_can_fd, "Enable CAN FD")
      .def_rw("torque_limit_ratio", &ArmConfigBase::torque_limit_ratio,
              "Torque limit as ratio of peak (0-1)")
      .def_rw("enforce_position_limits",
              &ArmConfigBase::enforce_position_limits,
              "Enforce position limits")
      .def_rw("gripper_max_speed", &ArmConfigBase::gripper_max_speed,
              "Max gripper speed in joint space rad/s (0 = unlimited)")
      .def_rw("gripper_peak_torque", &ArmConfigBase::gripper_peak_torque,
              "Gripper peak torque in Nm (default: 7.0)")
      .def_prop_rw(
          "joint_max_speed",
          [](const ArmConfigBase &self) {
            return std::vector<double>(self.joint_max_speed);
          },
          [](ArmConfigBase &self, std::vector<double> v) {
            self.joint_max_speed = std::move(v);
          },
          "Max joint speed in rad/s per joint (empty = unlimited, 0 "
          "per-element = unlimited for that joint)")
      .def("get_dof", &ArmConfigBase::get_dof,
           "Get number of degrees of freedom")
      .def("get_arm_type", &ArmConfigBase::get_arm_type, "Get arm type string")
      .def(
          "get_position_min_limits",
          [](const ArmConfigBase &self) {
            return std::vector<double>(self.get_position_min_limits());
          },
          "Get minimum position limits")
      .def(
          "get_position_max_limits",
          [](const ArmConfigBase &self) {
            return std::vector<double>(self.get_position_max_limits());
          },
          "Get maximum position limits")
      .def(
          "get_default_kp",
          [](const ArmConfigBase &self) {
            return std::vector<double>(self.get_default_kp());
          },
          "Get default Kp gains")
      .def(
          "get_default_kd",
          [](const ArmConfigBase &self) {
            return std::vector<double>(self.get_default_kd());
          },
          "Get default Kd gains")
      .def(
          "get_peak_torques",
          [](const ArmConfigBase &self) {
            return std::vector<double>(self.get_peak_torques());
          },
          "Get peak torques for each joint")
      .def(
          "get_axis_signs",
          [](const ArmConfigBase &self) {
            return std::vector<double>(self.get_axis_signs());
          },
          "Get axis sign conventions")
      .def("has_gripper", &ArmConfigBase::has_gripper,
           "Check if gripper is enabled")
      .def("get_gripper_kp", &ArmConfigBase::get_gripper_kp,
           "Get gripper Kp gain")
      .def("get_gripper_kd", &ArmConfigBase::get_gripper_kd,
           "Get gripper Kd gain")
      .def("get_gripper_peak_torque", &ArmConfigBase::get_gripper_peak_torque,
           "Get gripper peak torque in Nm");

  nb::class_<Arm6Config, ArmConfigBase>(
      m, "Arm6Config", "Configuration for the ARM6 6-DOF robot arm")
      .def(nb::init<>())
      .def(nb::init<Arm6Config::Variant>(), "variant"_a)
      .def(nb::init<Arm6Config::Variant, Arm6Config::GripperType>(),
           "variant"_a, "gripper_type"_a)
      .def_rw("variant", &Arm6Config::variant, "Arm variant")
      .def_rw("gripper_type", &Arm6Config::gripper_type, "Gripper type")
      .def_rw("enable_gripper", &Arm6Config::enable_gripper, "Enable gripper")
      .def_rw("gripper_send_can_id", &Arm6Config::gripper_send_can_id,
              "Gripper send CAN ID")
      .def_rw("gripper_recv_can_id", &Arm6Config::gripper_recv_can_id,
              "Gripper receive CAN ID")
      .def_rw("gripper_joint_closed", &Arm6Config::gripper_joint_closed,
              "Gripper joint closed position")
      .def_rw("gripper_joint_open", &Arm6Config::gripper_joint_open,
              "Gripper joint open position")
      .def_rw("gripper_motor_closed", &Arm6Config::gripper_motor_closed,
              "Gripper motor closed position")
      .def_rw("gripper_motor_open", &Arm6Config::gripper_motor_open,
              "Gripper motor open position")
      .def("set_variant", &Arm6Config::set_variant, "variant"_a,
           "Set the arm variant and update limits accordingly")
      .def("set_gripper_type", &Arm6Config::set_gripper_type, "type"_a,
           "Set the gripper type and update mapping accordingly")
      .def("gripper_joint_to_motor", &Arm6Config::gripper_joint_to_motor,
           "joint_value"_a, "Convert gripper joint value to motor radians")
      .def("gripper_motor_to_joint", &Arm6Config::gripper_motor_to_joint,
           "motor_radians"_a, "Convert motor radians to gripper joint value");

  // ========== Hardware Interface ==========

  nb::class_<HardwareInterface>(
      m, "HardwareInterface",
      "Standalone hardware interface for robot arm control")
      // Lifecycle
      .def("initialize", &HardwareInterface::initialize,
           "Initialize the hardware interface")
      .def("enable", &HardwareInterface::enable, "return_to_zero"_a = true,
           "Enable all motors and prepare for control")
      .def("disable", &HardwareInterface::disable, "Disable all motors")
      .def("is_enabled", &HardwareInterface::is_enabled,
           "Check if motors are currently enabled")
      .def("is_initialized", &HardwareInterface::is_initialized,
           "Check if interface has been initialized")
      // Control loop
      .def("read", &HardwareInterface::read, "timeout_us"_a = 500,
           "Read current state from all motors")
      .def("write", &HardwareInterface::write, "Write commands to all motors")
      .def(
          "get_state",
          [](const HardwareInterface &self) {
            return self.get_state(); // Returns copy - avoids ownership issues
          },
          "Get the current state (after calling read())")
      .def("set_command", &HardwareInterface::set_command, "cmd"_a,
           "Set the command to send (before calling write())")
      .def(
          "get_command",
          [](const HardwareInterface &self) {
            return self.get_command(); // Returns copy - avoids ownership issues
          },
          "Get the current command buffer")
      // Direct access
      .def("get_position", &HardwareInterface::get_position, "joint_index"_a,
           "Get position of a single joint (after read())")
      .def("get_velocity", &HardwareInterface::get_velocity, "joint_index"_a,
           "Get velocity of a single joint (after read())")
      .def("get_effort", &HardwareInterface::get_effort, "joint_index"_a,
           "Get effort/torque of a single joint (after read())")
      .def("set_position_command", &HardwareInterface::set_position_command,
           "joint_index"_a, "position"_a,
           "Set position command for a single joint")
      .def("set_velocity_command", &HardwareInterface::set_velocity_command,
           "joint_index"_a, "velocity"_a,
           "Set velocity command for a single joint")
      .def("set_effort_command", &HardwareInterface::set_effort_command,
           "joint_index"_a, "effort"_a, "Set effort command for a single joint")
      // Configuration
      .def("get_config", &HardwareInterface::get_config,
           nb::rv_policy::reference,
           "Get the configuration (read-only, do not store reference)")
      .def("get_dof", &HardwareInterface::get_dof,
           "Get number of DOF (excluding gripper)")
      .def("has_gripper", &HardwareInterface::has_gripper,
           "Check if gripper is enabled")
      // Utility
      .def("return_to_zero", &HardwareInterface::return_to_zero,
           "Command all joints to zero position");

  // ========== Factory Functions ==========

  m.def("create_arm_config", &create_arm_config, "type"_a,
        "Create an arm configuration by type string (e.g., 'arm6')");

  m.def("create_arm6_config", &create_arm6_config,
        "variant"_a = Arm6Config::Variant::GIM_ARM,
        "gripper_type"_a = Arm6Config::GripperType::PARALLEL,
        "Create an ARM6 configuration with specific variant and gripper type");

  m.def(
      "create_hardware_interface",
      [](std::unique_ptr<ArmConfigBase> config) {
        return std::make_unique<HardwareInterface>(std::move(config));
      },
      "config"_a, "Create a HardwareInterface with the given configuration");

  // ========== Logging ==========

  m.def("init_logging", &init_logging, "level"_a = "info",
        "Initialize the logging system");

  m.def("set_log_level", &set_log_level, "level"_a, "Set log level at runtime");

  // ========== Utility Functions ==========

  m.def("is_fault_error", &is_fault_error, "err"_a,
        "Check if an error code indicates a fault condition");

  m.def("error_to_string", &error_to_string, "err"_a,
        "Convert error code to human-readable string");
}
