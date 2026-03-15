#include "gim_arm_control/hardware_interface.hpp"
#include "gim_arm_control/logging.hpp"

#include <algorithm>
#include <chrono>
#include <thread>

namespace gim_arm_control {

HardwareInterface::HardwareInterface(std::unique_ptr<ArmConfigBase> config)
    : config_(std::move(config)) {
    // Initialize state and command buffers
    const size_t dof = config_->get_dof();
    state_.joints.resize(dof);
    state_.diagnostics.resize(dof);
    command_.joints.resize(dof);
    last_joint_cmd_positions_.resize(dof, 0.0);

    if (config_->has_gripper()) {
        state_.gripper = JointState{};
        state_.gripper_diagnostics = MotorDiagnostics{};
        command_.gripper = JointCommand{};
    }
}

HardwareInterface::~HardwareInterface() {
    if (enabled_) {
        disable();
    }
}

bool HardwareInterface::initialize() {
    if (initialized_) {
        GIM_LOG_WARN("HardwareInterface already initialized");
        return true;
    }

    GIM_LOG_INFO("Initializing HardwareInterface on {} with CAN-FD {}",
                 config_->can_interface,
                 config_->enable_can_fd ? "enabled" : "disabled");

    try {
        // Create GimArm instance
        gim_arm_ = std::make_unique<arm6::can::socket::GimArm>(
            config_->can_interface,
            config_->enable_can_fd
        );

        // Initialize arm motors
        gim_arm_->init_arm_motors(
            config_->get_motor_types(),
            config_->get_send_can_ids(),
            config_->get_recv_can_ids()
        );

        // Initialize gripper if enabled
        if (config_->has_gripper()) {
            GIM_LOG_INFO("Initializing gripper motor");
            gim_arm_->init_gripper_motor(
                config_->get_gripper_motor_type(),
                config_->get_gripper_send_can_id(),
                config_->get_gripper_recv_can_id()
            );

            // Pass gripper position mapping from config to low-level component
            const auto* arm6_config = dynamic_cast<const Arm6Config*>(config_.get());
            if (arm6_config) {
                gim_arm_->get_gripper().set_position_mapping(
                    arm6_config->gripper_joint_open,
                    arm6_config->gripper_joint_closed,
                    arm6_config->gripper_motor_open,
                    arm6_config->gripper_motor_closed
                );
            }
        }

        initialized_ = true;
        GIM_LOG_INFO("HardwareInterface initialized successfully ({} DOF, gripper: {})",
                     config_->get_dof(),
                     config_->has_gripper() ? "yes" : "no");
        return true;

    } catch (const std::exception& e) {
        GIM_LOG_ERROR("Failed to initialize HardwareInterface: {}", e.what());
        return false;
    }
}

bool HardwareInterface::enable(bool return_to_zero_flag) {
    if (!initialized_) {
        GIM_LOG_ERROR("Cannot enable: HardwareInterface not initialized");
        return false;
    }

    if (enabled_) {
        GIM_LOG_WARN("HardwareInterface already enabled");
        return true;
    }

    GIM_LOG_INFO("Enabling motors...");

    try {
        // Set callback mode to STATE for receiving position/velocity/torque
        gim_arm_->set_callback_mode_all(arm6::damiao_motor::CallbackMode::STATE);

        // Enable all motors
        gim_arm_->enable_all();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        gim_arm_->recv_all();

        enabled_ = true;

        // Reset speed limits so first write() seeds from command
        gripper_speed_limit_initialized_ = false;
        joint_speed_limit_initialized_ = false;

        // Return to zero position if requested
        if (return_to_zero_flag) {
            return_to_zero();
        }

        GIM_LOG_INFO("Motors enabled successfully");
        return true;

    } catch (const std::exception& e) {
        GIM_LOG_ERROR("Failed to enable motors: {}", e.what());
        return false;
    }
}

void HardwareInterface::disable() {
    if (!initialized_ || !gim_arm_) {
        return;
    }

    GIM_LOG_INFO("Disabling motors...");

    try {
        gim_arm_->disable_all();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        gim_arm_->recv_all();
        enabled_ = false;
        GIM_LOG_INFO("Motors disabled");
    } catch (const std::exception& e) {
        GIM_LOG_ERROR("Error during motor disable: {}", e.what());
    }
}

bool HardwareInterface::read(int timeout_us) {
    if (!initialized_ || !gim_arm_) {
        return false;
    }

    try {
        // Request and receive motor states
        gim_arm_->refresh_all();
        gim_arm_->recv_all(timeout_us);

        // Read arm joint states
        const auto& arm_motors = gim_arm_->get_arm().get_motors();
        const auto& axis_signs = config_->get_axis_signs();
        const size_t dof = config_->get_dof();

        for (size_t i = 0; i < dof && i < arm_motors.size(); ++i) {
            const double sign = axis_signs[i];
            state_.joints[i].position = sign * arm_motors[i].get_position();
            state_.joints[i].velocity = sign * arm_motors[i].get_velocity();
            state_.joints[i].effort = sign * arm_motors[i].get_torque();

            state_.diagnostics[i].error_code = arm_motors[i].get_state_err();
            state_.diagnostics[i].mos_temperature = arm_motors[i].get_state_tmos();
            state_.diagnostics[i].rotor_temperature = arm_motors[i].get_state_trotor();
        }

        // Read gripper state if enabled
        if (config_->has_gripper() && state_.gripper) {
            const auto& gripper_motors = gim_arm_->get_gripper().get_motors();
            if (!gripper_motors.empty()) {
                // Get Arm6Config for gripper mapping (if available)
                const auto* arm6_config = dynamic_cast<const Arm6Config*>(config_.get());

                double motor_pos = gripper_motors[0].get_position();
                if (arm6_config) {
                    state_.gripper->position = arm6_config->gripper_motor_to_joint(motor_pos);
                } else {
                    state_.gripper->position = motor_pos;
                }

                // Approximate velocity/effort scaling
                double motor_vel = gripper_motors[0].get_velocity();
                double motor_tau = gripper_motors[0].get_torque();
                // Simple pass-through for now
                state_.gripper->velocity = motor_vel;
                state_.gripper->effort = motor_tau;

                if (state_.gripper_diagnostics) {
                    state_.gripper_diagnostics->error_code = gripper_motors[0].get_state_err();
                    state_.gripper_diagnostics->mos_temperature = gripper_motors[0].get_state_tmos();
                    state_.gripper_diagnostics->rotor_temperature = gripper_motors[0].get_state_trotor();
                }
            }
        }

        return true;

    } catch (const std::exception& e) {
        GIM_LOG_ERROR("Error during read: {}", e.what());
        return false;
    }
}

bool HardwareInterface::write() {
    if (!initialized_ || !gim_arm_ || !enabled_) {
        return false;
    }

    try {
        // Enforce position limits on command buffer
        if (config_->enforce_position_limits) {
            enforce_position_limits();
        }

        // Enforce joint speed limits on command buffer
        enforce_joint_speed_limits();

        // Build MIT control parameters
        const size_t dof = config_->get_dof();
        const auto& axis_signs = config_->get_axis_signs();
        const auto& default_kp = config_->get_default_kp();
        const auto& default_kd = config_->get_default_kd();

        std::vector<arm6::damiao_motor::MITParam> arm_params;
        arm_params.reserve(dof);

        for (size_t i = 0; i < dof; ++i) {
            const auto& cmd = command_.joints[i];
            const double sign = axis_signs[i];

            // Use per-command gains if specified, otherwise use defaults
            double kp = (cmd.kp > 0) ? cmd.kp : default_kp[i];
            double kd = (cmd.kd > 0) ? cmd.kd : default_kd[i];

            // Apply axis sign to convert to hardware coordinates
            double hw_pos = sign * cmd.position;
            double hw_vel = sign * cmd.velocity;
            double hw_tau = sign * cmd.effort;

            arm_params.push_back({kp, kd, hw_pos, hw_vel, hw_tau});
        }

        // Enforce torque limits
        enforce_torque_limits(arm_params);

        // Send commands to arm motors
        gim_arm_->get_arm().mit_control_all(arm_params);

        // Handle gripper if enabled
        if (config_->has_gripper() && command_.gripper) {
            // Enforce gripper speed limit in joint space before conversion
            enforce_gripper_speed_limit(command_.gripper->position);

            const auto* arm6_config = dynamic_cast<const Arm6Config*>(config_.get());
            double motor_cmd = command_.gripper->position;
            if (arm6_config) {
                motor_cmd = arm6_config->gripper_joint_to_motor(command_.gripper->position);
            }

            double gripper_kp = config_->get_gripper_kp();
            double gripper_kd = config_->get_gripper_kd();
            double gripper_effort = command_.gripper->effort;

            // Host-side PD with torque clamping
            // We compute the PD torque here (instead of on the motor) so we can
            // clamp the total torque at every write cycle. Sending kp=0, kd=0
            // to the motor ensures it only applies our clamped effort.
            const auto& gripper_motors = gim_arm_->get_gripper().get_motors();
            if (!gripper_motors.empty()) {
                double motor_pos = gripper_motors[0].get_position();
                double motor_vel = gripper_motors[0].get_velocity();

                double tau = gripper_kp * (motor_cmd - motor_pos)
                           + gripper_kd * (0.0 - motor_vel)
                           + gripper_effort;

                // Clamp total gripper torque
                if (config_->torque_limit_ratio > 0.0) {
                    double gripper_limit = config_->torque_limit_ratio * config_->get_gripper_peak_torque();
                    if (std::abs(tau) > gripper_limit) {
                        GIM_LOG_DEBUG("Gripper torque limited: {:.3f} -> {:.3f} Nm (limit {:.3f})",
                                     tau, std::copysign(gripper_limit, tau), gripper_limit);
                        tau = std::copysign(gripper_limit, tau);
                    }
                }

                gim_arm_->get_gripper().mit_control_all(
                    {{0, 0, motor_cmd, 0, tau}}
                );
            } else {
                // Fallback: no motor state available, use motor-side PD
                gim_arm_->get_gripper().mit_control_all(
                    {{gripper_kp, gripper_kd, motor_cmd, 0, gripper_effort}}
                );
            }
        }

        return true;

    } catch (const std::exception& e) {
        GIM_LOG_ERROR("Error during write: {}", e.what());
        return false;
    }
}

void HardwareInterface::set_command(const ArmCommand& cmd) {
    const size_t dof = config_->get_dof();

    // Copy joint commands (up to DOF)
    for (size_t i = 0; i < dof && i < cmd.joints.size(); ++i) {
        command_.joints[i] = cmd.joints[i];
    }

    // Copy gripper command if present
    if (config_->has_gripper() && cmd.gripper) {
        command_.gripper = cmd.gripper;
    }
}

double HardwareInterface::get_position(size_t joint_index) const {
    if (joint_index >= state_.joints.size()) {
        return 0.0;
    }
    return state_.joints[joint_index].position;
}

double HardwareInterface::get_velocity(size_t joint_index) const {
    if (joint_index >= state_.joints.size()) {
        return 0.0;
    }
    return state_.joints[joint_index].velocity;
}

double HardwareInterface::get_effort(size_t joint_index) const {
    if (joint_index >= state_.joints.size()) {
        return 0.0;
    }
    return state_.joints[joint_index].effort;
}

void HardwareInterface::set_position_command(size_t joint_index, double position) {
    if (joint_index >= command_.joints.size()) {
        return;
    }
    command_.joints[joint_index].position = position;
}

void HardwareInterface::set_velocity_command(size_t joint_index, double velocity) {
    if (joint_index >= command_.joints.size()) {
        return;
    }
    command_.joints[joint_index].velocity = velocity;
}

void HardwareInterface::set_effort_command(size_t joint_index, double effort) {
    if (joint_index >= command_.joints.size()) {
        return;
    }
    command_.joints[joint_index].effort = effort;
}

void HardwareInterface::return_to_zero() {
    if (!initialized_ || !gim_arm_) {
        return;
    }

    GIM_LOG_INFO("Returning to zero position...");

    const size_t dof = config_->get_dof();
    const auto& default_kp = config_->get_default_kp();
    const auto& default_kd = config_->get_default_kd();

    std::vector<arm6::damiao_motor::MITParam> arm_params;
    for (size_t i = 0; i < dof; ++i) {
        arm_params.push_back({default_kp[i], default_kd[i], 0.0, 0.0, 0.0});
    }
    gim_arm_->get_arm().mit_control_all(arm_params);

    // Return gripper to closed position if enabled
    if (config_->has_gripper()) {
        const auto* arm6_config = dynamic_cast<const Arm6Config*>(config_.get());
        double gripper_pos = 0.0;
        if (arm6_config) {
            gripper_pos = arm6_config->gripper_joint_closed;
        }
        double gripper_kp = config_->get_gripper_kp();
        double gripper_kd = config_->get_gripper_kd();
        gim_arm_->get_gripper().mit_control_all(
            {{gripper_kp, gripper_kd, gripper_pos, 0.0, 0.0}}
        );
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    gim_arm_->recv_all();

    // Also update command buffer to zero
    for (auto& cmd : command_.joints) {
        cmd.position = 0.0;
        cmd.velocity = 0.0;
        cmd.effort = 0.0;
    }
    if (command_.gripper) {
        command_.gripper->position = 0.0;
        command_.gripper->velocity = 0.0;
        command_.gripper->effort = 0.0;
    }
}

void HardwareInterface::enforce_position_limits() {
    const size_t dof = config_->get_dof();
    const auto& min_limits = config_->get_position_min_limits();
    const auto& max_limits = config_->get_position_max_limits();

    for (size_t i = 0; i < dof; ++i) {
        double original = command_.joints[i].position;
        double clamped = clamp_position(i, original);
        if (clamped != original) {
            GIM_LOG_DEBUG("Joint {} position clamped: {:.3f} -> {:.3f} (limits: [{:.3f}, {:.3f}])",
                         i + 1, original, clamped, min_limits[i], max_limits[i]);
        }
        command_.joints[i].position = clamped;
    }
}

void HardwareInterface::enforce_torque_limits(std::vector<arm6::damiao_motor::MITParam>& params) {
    if (config_->torque_limit_ratio <= 0.0) {
        return;
    }

    const auto& peak_torques = config_->get_peak_torques();
    const size_t dof = config_->get_dof();

    for (size_t i = 0; i < dof && i < params.size(); ++i) {
        double peak = peak_torques[i];
        double limit = config_->torque_limit_ratio * peak;

        if (params[i].tau > limit) {
            GIM_LOG_WARN("Joint {} torque clamped: {:.3f} -> {:.3f} Nm (limit {:.3f})",
                        i + 1, params[i].tau, limit, limit);
            params[i].tau = limit;
        } else if (params[i].tau < -limit) {
            GIM_LOG_WARN("Joint {} torque clamped: {:.3f} -> {:.3f} Nm (limit {:.3f})",
                        i + 1, params[i].tau, -limit, limit);
            params[i].tau = -limit;
        }
    }
}

double HardwareInterface::clamp_position(size_t joint_index, double position) {
    const auto& min_limits = config_->get_position_min_limits();
    const auto& max_limits = config_->get_position_max_limits();

    if (joint_index >= min_limits.size()) {
        return position;
    }

    double min_limit = min_limits[joint_index];
    double max_limit = max_limits[joint_index];

    return std::max(min_limit, std::min(max_limit, position));
}

double HardwareInterface::clamp_torque(size_t joint_index, double torque) {
    if (config_->torque_limit_ratio <= 0.0) {
        return torque;
    }

    const auto& peak_torques = config_->get_peak_torques();
    if (joint_index >= peak_torques.size()) {
        return torque;
    }

    double limit = config_->torque_limit_ratio * peak_torques[joint_index];
    return std::max(-limit, std::min(limit, torque));
}

void HardwareInterface::enforce_joint_speed_limits() {
    if (config_->joint_max_speed.empty()) {
        return;  // Speed limiting disabled
    }

    auto now = std::chrono::steady_clock::now();
    const size_t dof = config_->get_dof();

    if (!joint_speed_limit_initialized_) {
        for (size_t i = 0; i < dof; ++i) {
            last_joint_cmd_positions_[i] = command_.joints[i].position;
        }
        last_joint_cmd_time_ = now;
        joint_speed_limit_initialized_ = true;
        return;
    }

    double dt = std::chrono::duration<double>(now - last_joint_cmd_time_).count();
    if (dt <= 0.0) {
        for (size_t i = 0; i < dof; ++i) {
            command_.joints[i].position = last_joint_cmd_positions_[i];
        }
        return;
    }

    for (size_t i = 0; i < dof; ++i) {
        double limit = (i < config_->joint_max_speed.size()) ? config_->joint_max_speed[i] : 0.0;
        if (limit <= 0.0) {
            last_joint_cmd_positions_[i] = command_.joints[i].position;
            continue;  // No limit for this joint
        }

        double max_delta = limit * dt;
        double requested = command_.joints[i].position;
        double delta = requested - last_joint_cmd_positions_[i];
        double clamped = requested;

        if (delta > max_delta) {
            clamped = last_joint_cmd_positions_[i] + max_delta;
        } else if (delta < -max_delta) {
            clamped = last_joint_cmd_positions_[i] - max_delta;
        }

        if (clamped != requested) {
            GIM_LOG_DEBUG("Joint {} speed limited: {:.4f} -> {:.4f} (max_delta: {:.4f}, dt: {:.4f})",
                         i + 1, requested, clamped, max_delta, dt);
            command_.joints[i].position = clamped;
        }

        last_joint_cmd_positions_[i] = command_.joints[i].position;
    }

    last_joint_cmd_time_ = now;
}

void HardwareInterface::enforce_gripper_speed_limit(double& gripper_joint_position) {
    if (config_->gripper_max_speed <= 0.0) {
        return;  // Speed limiting disabled
    }

    auto now = std::chrono::steady_clock::now();

    if (!gripper_speed_limit_initialized_) {
        last_gripper_cmd_position_ = gripper_joint_position;
        last_gripper_cmd_time_ = now;
        gripper_speed_limit_initialized_ = true;
        return;
    }

    double dt = std::chrono::duration<double>(now - last_gripper_cmd_time_).count();
    if (dt <= 0.0) {
        gripper_joint_position = last_gripper_cmd_position_;
        return;
    }

    double max_delta = config_->gripper_max_speed * dt;
    double requested = gripper_joint_position;
    double delta = requested - last_gripper_cmd_position_;
    double clamped = requested;

    if (delta > max_delta) {
        clamped = last_gripper_cmd_position_ + max_delta;
    } else if (delta < -max_delta) {
        clamped = last_gripper_cmd_position_ - max_delta;
    }

    if (clamped != requested) {
        GIM_LOG_DEBUG("Gripper speed limited: {:.4f} -> {:.4f} (max_delta: {:.4f}, dt: {:.4f})",
                     requested, clamped, max_delta, dt);
        gripper_joint_position = clamped;
    }

    last_gripper_cmd_position_ = gripper_joint_position;
    last_gripper_cmd_time_ = now;
}

}  // namespace gim_arm_control
