/**
 * @file basic_control.cpp
 * @brief Basic example demonstrating the gim_arm_control hardware interface.
 *
 * This example shows how to:
 * - Create and configure the hardware interface
 * - Initialize and enable the arm
 * - Run a simple control loop that holds the current position
 * - Cleanly shutdown on Ctrl+C
 */

#include <gim_arm_control/hardware_interface.hpp>
#include <gim_arm_control/logging.hpp>

#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <thread>

// Global flag for clean shutdown
volatile bool g_running = true;

void signal_handler(int /*signum*/) {
    g_running = false;
}

void print_usage(const char* program) {
    std::cout << "Usage: " << program << " [options]\n"
              << "Options:\n"
              << "  -c, --can <interface>      CAN interface (default: can0)\n"
              << "  -v, --variant <type>       Arm variant: single, left, right (default: single)\n"
              << "  -g, --gripper              Enable gripper\n"
              << "  -t, --gripper-type <type>  Gripper type: parallel, single_side (default: parallel)\n"
              << "  -h, --help                 Show this help message\n";
}

int main(int argc, char** argv) {
    // Parse command line arguments
    std::string can_interface = "can0";
    gim_arm_control::Arm6Config::Variant variant = gim_arm_control::Arm6Config::Variant::SINGLE;
    gim_arm_control::Arm6Config::GripperType gripper_type = gim_arm_control::Arm6Config::GripperType::PARALLEL;
    bool enable_gripper = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "-c" || arg == "--can") && i + 1 < argc) {
            can_interface = argv[++i];
        } else if ((arg == "-v" || arg == "--variant") && i + 1 < argc) {
            std::string v = argv[++i];
            if (v == "left") {
                variant = gim_arm_control::Arm6Config::Variant::LEFT;
            } else if (v == "right") {
                variant = gim_arm_control::Arm6Config::Variant::RIGHT;
            } else {
                variant = gim_arm_control::Arm6Config::Variant::SINGLE;
            }
        } else if ((arg == "-t" || arg == "--gripper-type") && i + 1 < argc) {
            std::string gt = argv[++i];
            if (gt == "single_side") {
                gripper_type = gim_arm_control::Arm6Config::GripperType::SINGLE_SIDE;
            } else {
                gripper_type = gim_arm_control::Arm6Config::GripperType::PARALLEL;
            }
        } else if (arg == "-g" || arg == "--gripper") {
            enable_gripper = true;
        } else if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            return 0;
        }
    }

    // Install signal handler for clean shutdown
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    // Initialize logging
    gim_arm_control::init_logging("info");

    std::cout << "=== GIM Arm Control Basic Example ===\n";
    std::cout << "CAN interface: " << can_interface << "\n";
    std::cout << "Variant: " << (variant == gim_arm_control::Arm6Config::Variant::LEFT ? "left" :
                                  variant == gim_arm_control::Arm6Config::Variant::RIGHT ? "right" : "single") << "\n";
    std::cout << "Gripper: " << (enable_gripper ? "enabled" : "disabled") << "\n";
    std::cout << "Gripper type: " << (gripper_type == gim_arm_control::Arm6Config::GripperType::SINGLE_SIDE ? "single_side" : "parallel") << "\n";
    std::cout << "Press Ctrl+C to exit\n\n";

    // Create configuration
    auto config = gim_arm_control::create_arm6_config(variant, gripper_type);
    config->can_interface = can_interface;
    config->enable_gripper = enable_gripper;
    config->torque_limit_ratio = 0.8;  // 80% of peak torque

    // Create hardware interface
    gim_arm_control::HardwareInterface arm(std::move(config));

    // Initialize
    if (!arm.initialize()) {
        std::cerr << "Failed to initialize arm hardware interface\n";
        return 1;
    }

    // Enable motors (with return to zero)
    if (!arm.enable(true)) {
        std::cerr << "Failed to enable arm motors\n";
        return 1;
    }

    std::cout << "Arm enabled with " << arm.get_dof() << " DOF\n";
    std::cout << "Starting control loop at 500 Hz...\n\n";

    // Control loop parameters
    const auto loop_period = std::chrono::microseconds(2000);  // 500 Hz
    auto next_time = std::chrono::steady_clock::now();
    int print_counter = 0;

    // Main control loop
    while (g_running) {
        // Read current state from motors
        arm.read();
        const auto& state = arm.get_state();

        // Create command: hold current position
        gim_arm_control::ArmCommand cmd = gim_arm_control::ArmCommand::create(
            arm.get_dof(), arm.has_gripper());

        for (size_t i = 0; i < arm.get_dof(); ++i) {
            cmd.joints[i].position = state.joints[i].position;
            cmd.joints[i].velocity = 0.0;
            cmd.joints[i].effort = 0.0;
        }

        // Set and write command
        arm.set_command(cmd);
        arm.write();

        // Print status periodically (every 500 iterations = 1 Hz)
        if (++print_counter >= 500) {
            print_counter = 0;

            std::cout << "Positions: [";
            for (size_t i = 0; i < arm.get_dof(); ++i) {
                std::cout << std::fixed << std::setprecision(3)
                          << state.joints[i].position;
                if (i < arm.get_dof() - 1) std::cout << ", ";
            }
            std::cout << "] rad\n";

            // Check for faults
            if (state.has_any_fault()) {
                std::cout << "WARNING: Motor fault detected!\n";
                for (size_t i = 0; i < state.diagnostics.size(); ++i) {
                    if (state.diagnostics[i].has_fault()) {
                        std::cout << "  Joint " << i + 1 << ": "
                                  << state.diagnostics[i].error_string() << "\n";
                    }
                }
            }
        }

        // Sleep until next loop iteration
        next_time += loop_period;
        std::this_thread::sleep_until(next_time);
    }

    std::cout << "\nShutting down...\n";

    // Disable motors
    arm.disable();

    std::cout << "Done.\n";
    return 0;
}
