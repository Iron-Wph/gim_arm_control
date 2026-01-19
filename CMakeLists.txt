cmake_minimum_required(VERSION 3.14)
project(gim_arm_control VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Options
option(BUILD_EXAMPLES "Build example executables" ON)
option(BUILD_TESTS "Build tests" OFF)

# Fetch spdlog
include(FetchContent)
FetchContent_Declare(
    spdlog
    GIT_REPOSITORY https://github.com/gabime/spdlog.git
    GIT_TAG v1.12.0
)
FetchContent_MakeAvailable(spdlog)

# arm6_can library (from existing ROS workspace)
# This path can be overridden via -DARM6_CAN_DIR=...
set(ARM6_CAN_DIR "/home/zzhao300/code/ros2_ws/src/arm6_ros2/arm6_can" CACHE PATH "Path to arm6_can library")

if(NOT EXISTS "${ARM6_CAN_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "arm6_can not found at ${ARM6_CAN_DIR}. Please set ARM6_CAN_DIR to the correct path.")
endif()

add_subdirectory(${ARM6_CAN_DIR} ${CMAKE_BINARY_DIR}/arm6_can EXCLUDE_FROM_ALL)

# Main library
add_library(gim_arm_control
    src/hardware_interface.cpp
)

target_include_directories(gim_arm_control
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(gim_arm_control
    PUBLIC arm6_can
    PRIVATE spdlog::spdlog_header_only
)

# Example executables
if(BUILD_EXAMPLES)
    add_executable(basic_control examples/basic_control.cpp)
    target_link_libraries(basic_control gim_arm_control spdlog::spdlog_header_only)
endif()

# Install targets (simplified - no export for now due to arm6_can subdirectory)
install(TARGETS gim_arm_control
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY assets/ DESTINATION share/gim_arm_control/assets)

if(BUILD_EXAMPLES)
    install(TARGETS basic_control RUNTIME DESTINATION bin)
endif()
