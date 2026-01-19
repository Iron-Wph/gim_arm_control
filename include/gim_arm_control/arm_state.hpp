#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace gim_arm_control {

/**
 * @brief Motor error codes from Damiao motors.
 */
enum class MotorErrorCode : int {
    DISABLED = 0x0,
    ENABLED = 0x1,
    OVERVOLTAGE = 0x8,
    UNDERVOLTAGE = 0x9,
    OVERCURRENT = 0xA,
    MOS_OVERTEMP = 0xB,
    COIL_OVERTEMP = 0xC,
    COMM_LOST = 0xD,
    OVERLOAD = 0xE
};

/**
 * @brief Check if an error code indicates a fault condition.
 * @param err Error code from motor
 * @return true if this is a fault (not normal operation)
 */
inline bool is_fault_error(int err) {
    return err >= 0x8 && err <= 0xE;
}

/**
 * @brief Convert error code to human-readable string.
 * @param err Error code from motor
 * @return String description of the error
 */
inline const char* error_to_string(int err) {
    switch (err) {
        case 0x0: return "disabled";
        case 0x1: return "enabled";
        case 0x8: return "overvoltage";
        case 0x9: return "undervoltage";
        case 0xA: return "overcurrent";
        case 0xB: return "mos_overtemp";
        case 0xC: return "coil_overtemp";
        case 0xD: return "comm_lost";
        case 0xE: return "overload";
        default: return "unknown";
    }
}

/**
 * @brief State of a single joint (position, velocity, effort).
 */
struct JointState {
    double position = 0.0;   ///< Position in radians
    double velocity = 0.0;   ///< Velocity in rad/s
    double effort = 0.0;     ///< Torque in Nm
};

/**
 * @brief Diagnostic information from a motor.
 */
struct MotorDiagnostics {
    int error_code = 0;        ///< Motor error/status code
    int mos_temperature = 0;   ///< MOSFET temperature (Celsius)
    int rotor_temperature = 0; ///< Rotor temperature (Celsius)

    /**
     * @brief Check if motor has a fault.
     */
    bool has_fault() const { return is_fault_error(error_code); }

    /**
     * @brief Get error description string.
     */
    const char* error_string() const { return error_to_string(error_code); }
};

/**
 * @brief Complete state of the arm.
 */
struct ArmState {
    std::vector<JointState> joints;           ///< State of each joint
    std::vector<MotorDiagnostics> diagnostics; ///< Diagnostics for each motor
    std::optional<JointState> gripper;         ///< Gripper state (if enabled)
    std::optional<MotorDiagnostics> gripper_diagnostics; ///< Gripper diagnostics

    /**
     * @brief Get number of joints (excluding gripper).
     */
    size_t num_joints() const { return joints.size(); }

    /**
     * @brief Check if any motor has a fault.
     */
    bool has_any_fault() const {
        for (const auto& diag : diagnostics) {
            if (diag.has_fault()) return true;
        }
        if (gripper_diagnostics && gripper_diagnostics->has_fault()) return true;
        return false;
    }
};

/**
 * @brief Command for a single joint.
 */
struct JointCommand {
    double position = 0.0;   ///< Desired position in radians
    double velocity = 0.0;   ///< Desired velocity in rad/s
    double effort = 0.0;     ///< Feedforward torque in Nm
    double kp = -1.0;        ///< Position gain (use default if < 0)
    double kd = -1.0;        ///< Velocity gain (use default if < 0)
};

/**
 * @brief Complete command for the arm.
 */
struct ArmCommand {
    std::vector<JointCommand> joints;      ///< Command for each joint
    std::optional<JointCommand> gripper;   ///< Gripper command (if enabled)

    /**
     * @brief Create a command with specified DOF initialized to zero.
     * @param dof Number of degrees of freedom
     * @param has_gripper Whether to include gripper command
     */
    static ArmCommand create(size_t dof, bool has_gripper = false) {
        ArmCommand cmd;
        cmd.joints.resize(dof);
        if (has_gripper) {
            cmd.gripper = JointCommand{};
        }
        return cmd;
    }
};

}  // namespace gim_arm_control
