#pragma once

#include <arm6/damiao_motor/dm_motor_constants.hpp>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace gim_arm_control {

/**
 * @brief Base configuration interface for robot arms.
 *
 * This abstract class defines the interface for arm configurations.
 * New arm types can be added by creating derived classes.
 */
struct ArmConfigBase {
    // Common configuration
    std::string can_interface = "can0";
    bool enable_can_fd = true;
    double torque_limit_ratio = 0.8;
    bool enforce_position_limits = true;
    double gripper_max_speed = 0.0;  // rad/s in joint space, 0 = no limit
    double gripper_peak_torque = 7.0;  // Nm, for torque clamping
    std::vector<double> joint_max_speed;  // rad/s per joint, empty = no limit, 0 per-element = no limit for that joint

    virtual ~ArmConfigBase() = default;

    // Pure virtual methods - must be implemented by derived classes
    virtual size_t get_dof() const = 0;
    virtual std::string get_arm_type() const = 0;
    virtual const std::vector<double>& get_position_min_limits() const = 0;
    virtual const std::vector<double>& get_position_max_limits() const = 0;
    virtual const std::vector<double>& get_default_kp() const = 0;
    virtual const std::vector<double>& get_default_kd() const = 0;
    virtual const std::vector<double>& get_peak_torques() const = 0;
    virtual const std::vector<double>& get_axis_signs() const = 0;
    virtual const std::vector<arm6::damiao_motor::MotorType>& get_motor_types() const = 0;
    virtual const std::vector<uint32_t>& get_send_can_ids() const = 0;
    virtual const std::vector<uint32_t>& get_recv_can_ids() const = 0;

    // Optional gripper support
    virtual bool has_gripper() const { return false; }
    virtual uint32_t get_gripper_send_can_id() const { return 0; }
    virtual uint32_t get_gripper_recv_can_id() const { return 0; }
    virtual arm6::damiao_motor::MotorType get_gripper_motor_type() const {
        return arm6::damiao_motor::MotorType::DM4310;
    }
    virtual double get_gripper_kp() const { return 5.0; }
    virtual double get_gripper_kd() const { return 0.1; }
    virtual double get_gripper_peak_torque() const { return gripper_peak_torque; }
};

/**
 * @brief Configuration for the ARM6 6-DOF robot arm.
 */
class Arm6Config : public ArmConfigBase {
public:
    /**
     * @brief Arm variant selection.
     */
    enum class Variant {
        GIM_ARM,     ///< GIM ARM6 robot arm
        GIM_ARM_XL,  ///< GIM ARM6 XL robot arm (larger motors)
    };

    /**
     * @brief Gripper type for different mechanical linkages.
     */
    enum class GripperType {
        PARALLEL,     ///< Parallel jaw gripper (original)
        SINGLE_SIDE,  ///< Single-side gripper (different linkage)
    };

    Variant variant = Variant::GIM_ARM;
    GripperType gripper_type = GripperType::PARALLEL;

    // Gripper settings
    bool enable_gripper = false;
    uint32_t gripper_send_can_id = 0x07;
    uint32_t gripper_recv_can_id = 0x17;

    // Gripper mapping (joint space <-> motor space)
    // Values are set by update_gripper_for_type()
    double gripper_joint_closed;
    double gripper_joint_open;
    double gripper_motor_closed;
    double gripper_motor_open;

    Arm6Config() {
        update_config_for_variant();
        update_gripper_for_type();
    }

    explicit Arm6Config(Variant v) : variant(v) {
        update_config_for_variant();
        update_gripper_for_type();
    }

    Arm6Config(Variant v, GripperType gt) : variant(v), gripper_type(gt) {
        update_config_for_variant();
        update_gripper_for_type();
    }

    size_t get_dof() const override { return 6; }
    std::string get_arm_type() const override { return "arm6"; }

    const std::vector<double>& get_position_min_limits() const override {
        return position_min_limits_;
    }

    const std::vector<double>& get_position_max_limits() const override {
        return position_max_limits_;
    }

    const std::vector<double>& get_default_kp() const override {
        static const std::vector<double> kp = {60.0, 180.0, 100.0, 40.75, 6.0, 5.25};
        return kp;
    }

    const std::vector<double>& get_default_kd() const override {
        static const std::vector<double> kd = {1.98, 5.26, 3.68, 1.9, 0.498, 0.396};
        return kd;
    }

    const std::vector<double>& get_peak_torques() const override {
        return peak_torques_;
    }

    const std::vector<double>& get_axis_signs() const override {
        return axis_signs_;
    }

    const std::vector<arm6::damiao_motor::MotorType>& get_motor_types() const override {
        return motor_types_;
    }

    const std::vector<uint32_t>& get_send_can_ids() const override {
        static const std::vector<uint32_t> ids = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
        return ids;
    }

    const std::vector<uint32_t>& get_recv_can_ids() const override {
        static const std::vector<uint32_t> ids = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16};
        return ids;
    }

    // Gripper support
    bool has_gripper() const override { return enable_gripper; }
    uint32_t get_gripper_send_can_id() const override { return gripper_send_can_id; }
    uint32_t get_gripper_recv_can_id() const override { return gripper_recv_can_id; }
    arm6::damiao_motor::MotorType get_gripper_motor_type() const override {
        return arm6::damiao_motor::MotorType::DM4310;
    }
    double get_gripper_kp() const override { return 2.5; }
    double get_gripper_kd() const override { return 0.1; }
    double get_gripper_peak_torque() const override { return gripper_peak_torque; }

    /**
     * @brief Set the arm variant and update limits accordingly.
     * @param v Arm variant
     */
    void set_variant(Variant v) {
        variant = v;
        update_config_for_variant();
    }

    /**
     * @brief Set the gripper type and update mapping accordingly.
     * @param type Gripper type
     */
    void set_gripper_type(GripperType type) {
        gripper_type = type;
        update_gripper_for_type();
    }

    /**
     * @brief Convert gripper joint value to motor radians.
     * @param joint_value Gripper joint position
     * @return Motor position in radians
     */
    double gripper_joint_to_motor(double joint_value) const {
        double joint_range = gripper_joint_open - gripper_joint_closed;
        if (joint_range == 0.0) return gripper_motor_closed;
        double motor_range = gripper_motor_open - gripper_motor_closed;
        return gripper_motor_closed +
               (joint_value - gripper_joint_closed) * (motor_range / joint_range);
    }

    /**
     * @brief Convert motor radians to gripper joint value.
     * @param motor_radians Motor position in radians
     * @return Gripper joint position
     */
    double gripper_motor_to_joint(double motor_radians) const {
        double motor_range = gripper_motor_open - gripper_motor_closed;
        if (motor_range == 0.0) return gripper_joint_closed;
        double joint_range = gripper_joint_open - gripper_joint_closed;
        return gripper_joint_closed +
               (motor_radians - gripper_motor_closed) * (joint_range / motor_range);
    }

private:
    std::vector<double> position_min_limits_;
    std::vector<double> position_max_limits_;
    std::vector<double> peak_torques_;
    std::vector<double> axis_signs_;
    std::vector<arm6::damiao_motor::MotorType> motor_types_;

    void update_gripper_for_type() {
        switch (gripper_type) {
            case GripperType::SINGLE_SIDE:
                gripper_joint_closed = 0.0;
                gripper_joint_open = -0.20;
                gripper_motor_closed = 0.1;
                gripper_motor_open = -1.55;
                break;
            case GripperType::PARALLEL:
            default:
                gripper_joint_closed = 0.0;
                gripper_joint_open = -0.20;
                gripper_motor_closed = 0.0;
                gripper_motor_open = 4.95;
                break;
        }
    }

    void update_config_for_variant() {
        switch (variant) {
            case Variant::GIM_ARM_XL:
                motor_types_ = {
                    arm6::damiao_motor::MotorType::DM6248P,
                    arm6::damiao_motor::MotorType::DM6248P,
                    arm6::damiao_motor::MotorType::DM6248P,
                    arm6::damiao_motor::MotorType::DM4310,
                    arm6::damiao_motor::MotorType::DM4310,
                    arm6::damiao_motor::MotorType::DM4310
                };
                peak_torques_ = {97.0, 97.0, 97.0, 7.0, 7.0, 7.0};
                axis_signs_ = {1.0, 1.0, -1.0, -1.0, -1.0, -1.0};
                position_min_limits_ = {-1.4, -3.0, 0.0, -1.5, -1.5, -1.88};
                position_max_limits_ = {1.4, 0.0, 3.0, 1.5, 1.5, 1.90};
                break;
            case Variant::GIM_ARM:
            default:
                motor_types_ = {
                    arm6::damiao_motor::MotorType::DM4340,
                    arm6::damiao_motor::MotorType::DM4340,
                    arm6::damiao_motor::MotorType::DM4340,
                    arm6::damiao_motor::MotorType::DM4310,
                    arm6::damiao_motor::MotorType::DM4310,
                    arm6::damiao_motor::MotorType::DM4310
                };
                peak_torques_ = {27.0, 27.0, 27.0, 7.0, 7.0, 7.0};
                axis_signs_ = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
                position_min_limits_ = {-2.8, -3.14, -4.0, -1.4, -1.4, -1.8};
                position_max_limits_ = {2.8, 0.0, 0.0, 1.4, 1.4, 1.8};
                break;
        }
    }
};

/**
 * @brief Factory function to create arm configurations.
 * @param type Arm type string (e.g., "arm6")
 * @return Unique pointer to configuration, or nullptr if type unknown
 */
inline std::unique_ptr<ArmConfigBase> create_arm_config(const std::string& type) {
    if (type == "arm6") {
        return std::make_unique<Arm6Config>();
    }
    return nullptr;
}

/**
 * @brief Factory function to create ARM6 configuration with specific variant and gripper type.
 * @param variant Arm variant (GIM_ARM)
 * @param gripper_type Gripper type (PARALLEL, SINGLE_SIDE)
 * @return Unique pointer to Arm6Config
 */
inline std::unique_ptr<Arm6Config> create_arm6_config(
    Arm6Config::Variant variant = Arm6Config::Variant::GIM_ARM,
    Arm6Config::GripperType gripper_type = Arm6Config::GripperType::PARALLEL) {
    return std::make_unique<Arm6Config>(variant, gripper_type);
}

}  // namespace gim_arm_control
