#pragma once

#include <spdlog/spdlog.h>
#include <string>

namespace gim_arm_control {

/**
 * @brief Initialize the logging system.
 * @param level Log level: "trace", "debug", "info", "warn", "error", "critical", "off"
 */
inline void init_logging(const std::string& level = "info") {
    spdlog::set_level(spdlog::level::from_str(level));
    spdlog::set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%^%l%$] [gim_arm] %v");
}

/**
 * @brief Set log level at runtime.
 * @param level Log level string
 */
inline void set_log_level(const std::string& level) {
    spdlog::set_level(spdlog::level::from_str(level));
}

// Convenience macros that include source location in debug builds
#define GIM_LOG_TRACE(...) SPDLOG_TRACE(__VA_ARGS__)
#define GIM_LOG_DEBUG(...) SPDLOG_DEBUG(__VA_ARGS__)
#define GIM_LOG_INFO(...) SPDLOG_INFO(__VA_ARGS__)
#define GIM_LOG_WARN(...) SPDLOG_WARN(__VA_ARGS__)
#define GIM_LOG_ERROR(...) SPDLOG_ERROR(__VA_ARGS__)
#define GIM_LOG_CRITICAL(...) SPDLOG_CRITICAL(__VA_ARGS__)

}  // namespace gim_arm_control
