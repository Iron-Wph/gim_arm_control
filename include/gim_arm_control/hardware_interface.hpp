#pragma once

#include <arm6/can/socket/arm6.hpp>
#include <chrono>
#include <memory>

#include "arm_config.hpp"
#include "arm_state.hpp"

namespace gim_arm_control {

/**
 * @brief Standalone hardware interface for robot arm control.
 *
 * This class provides a simple, ROS-independent interface for controlling
 * robot arms using the arm6_can library. It wraps the low-level CAN
 * communication and adds:
 * - Configuration management
 * - Safety features (position/torque limits)
 * - State/command buffering
 * - Lifecycle management (init, enable, disable)
 *
 * Example usage:
 * @code
 *   auto config = gim_arm_control::create_arm6_config();
 *   config->can_interface = "can0";
 *
 *   gim_arm_control::HardwareInterface arm(std::move(config));
 *   arm.initialize();
 *   arm.enable();
 *
 *   // Control loop
 *   while (running) {
 *       arm.read();
 *       ArmState state = arm.get_state();
 *
 *       ArmCommand cmd = ArmCommand::create(arm.get_dof());
 *       // ... compute commands ...
 *       arm.set_command(cmd);
 *       arm.write();
 *   }
 *
 *   arm.disable();
 * @endcode
 */
class HardwareInterface {
public:
    /**
     * @brief Construct a new HardwareInterface with the given configuration.
     * @param config Configuration (ownership is transferred)
     */
    explicit HardwareInterface(std::unique_ptr<ArmConfigBase> config);

    /**
     * @brief Destructor - automatically disables motors if still enabled.
     */
    ~HardwareInterface();

    // Non-copyable, non-movable (owns hardware resources)
    HardwareInterface(const HardwareInterface&) = delete;
    HardwareInterface& operator=(const HardwareInterface&) = delete;
    HardwareInterface(HardwareInterface&&) = delete;
    HardwareInterface& operator=(HardwareInterface&&) = delete;

    // ========== Lifecycle Management ==========

    /**
     * @brief Initialize the hardware interface.
     *
     * Creates the CAN connection and initializes motor communication.
     * Must be called before enable().
     *
     * @return true if initialization succeeded
     * @return false if initialization failed
     */
    bool initialize();

    /**
     * @brief Enable all motors and prepare for control.
     *
     * Enables motor drivers and optionally moves to zero position.
     * Must call initialize() first.
     *
     * @param return_to_zero If true, command motors to position 0 after enabling
     * @return true if all motors enabled successfully
     * @return false if any motor failed to enable
     */
    bool enable(bool return_to_zero = true);

    /**
     * @brief Disable all motors.
     *
     * Sends disable command to all motors. Safe to call multiple times.
     */
    void disable();

    /**
     * @brief Check if motors are currently enabled.
     * @return true if motors are enabled and ready for control
     */
    bool is_enabled() const { return enabled_; }

    /**
     * @brief Check if interface has been initialized.
     * @return true if initialize() was called successfully
     */
    bool is_initialized() const { return initialized_; }

    // ========== Control Loop ==========

    /**
     * @brief Read current state from all motors.
     *
     * Updates the internal state buffer. Call get_state() to retrieve.
     * Typical control loop: read() -> get_state() -> compute -> set_command() -> write()
     *
     * @param timeout_us Timeout for receiving CAN responses (default: 500us)
     * @return true if all motors responded
     * @return false if any motor failed to respond (state may be stale)
     */
    bool read(int timeout_us = 500);

    /**
     * @brief Write commands to all motors.
     *
     * Sends the command buffer to motors using MIT control mode.
     * Call set_command() to update the command buffer before write().
     *
     * @return true if all commands sent successfully
     */
    bool write();

    /**
     * @brief Get the current state (after calling read()).
     * @return Current arm state
     */
    const ArmState& get_state() const { return state_; }

    /**
     * @brief Set the command to send (before calling write()).
     * @param cmd Command to send
     */
    void set_command(const ArmCommand& cmd);

    /**
     * @brief Get the current command buffer.
     * @return Current command
     */
    const ArmCommand& get_command() const { return command_; }

    // ========== Direct State/Command Access ==========

    /**
     * @brief Get position of a single joint (after read()).
     * @param joint_index Joint index (0 to DOF-1)
     * @return Joint position in radians
     */
    double get_position(size_t joint_index) const;

    /**
     * @brief Get velocity of a single joint (after read()).
     * @param joint_index Joint index (0 to DOF-1)
     * @return Joint velocity in rad/s
     */
    double get_velocity(size_t joint_index) const;

    /**
     * @brief Get effort/torque of a single joint (after read()).
     * @param joint_index Joint index (0 to DOF-1)
     * @return Joint effort in Nm
     */
    double get_effort(size_t joint_index) const;

    /**
     * @brief Set position command for a single joint.
     * @param joint_index Joint index (0 to DOF-1)
     * @param position Position in radians
     */
    void set_position_command(size_t joint_index, double position);

    /**
     * @brief Set velocity command for a single joint.
     * @param joint_index Joint index (0 to DOF-1)
     * @param velocity Velocity in rad/s
     */
    void set_velocity_command(size_t joint_index, double velocity);

    /**
     * @brief Set effort (feedforward torque) command for a single joint.
     * @param joint_index Joint index (0 to DOF-1)
     * @param effort Effort in Nm
     */
    void set_effort_command(size_t joint_index, double effort);

    // ========== Configuration Access ==========

    /**
     * @brief Get the configuration.
     * @return Reference to configuration (read-only after construction)
     */
    const ArmConfigBase& get_config() const { return *config_; }

    /**
     * @brief Get number of DOF (excluding gripper).
     */
    size_t get_dof() const { return config_->get_dof(); }

    /**
     * @brief Check if gripper is enabled.
     */
    bool has_gripper() const { return config_->has_gripper(); }

    // ========== Utility Methods ==========

    /**
     * @brief Command all joints to zero position.
     *
     * Sends a single command to move all joints to position 0.
     * Does not block until position reached.
     */
    void return_to_zero();

    /**
     * @brief Get direct access to underlying GimArm (advanced use).
     * @return Pointer to GimArm instance, or nullptr if not initialized
     */
    arm6::can::socket::GimArm* get_gim_arm() { return gim_arm_.get(); }

private:
    // Configuration
    std::unique_ptr<ArmConfigBase> config_;

    // State
    bool initialized_ = false;
    bool enabled_ = false;

    // Hardware interface
    std::unique_ptr<arm6::can::socket::GimArm> gim_arm_;

    // State and command buffers
    ArmState state_;
    ArmCommand command_;

    // Private helper methods
    void apply_axis_signs_to_state();
    void apply_axis_signs_to_command(std::vector<arm6::damiao_motor::MITParam>& params);
    void enforce_position_limits();
    void enforce_torque_limits(std::vector<arm6::damiao_motor::MITParam>& params);
    double clamp_position(size_t joint_index, double position);
    double clamp_torque(size_t joint_index, double torque);
    void enforce_joint_speed_limits();
    void enforce_gripper_speed_limit(double& gripper_joint_position);

    // Joint speed limit tracking
    std::vector<double> last_joint_cmd_positions_;
    bool joint_speed_limit_initialized_ = false;
    std::chrono::steady_clock::time_point last_joint_cmd_time_;

    // Gripper speed limit tracking
    double last_gripper_cmd_position_ = 0.0;
    bool gripper_speed_limit_initialized_ = false;
    std::chrono::steady_clock::time_point last_gripper_cmd_time_;
};

}  // namespace gim_arm_control
