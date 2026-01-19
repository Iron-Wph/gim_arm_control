cmake_minimum_required(VERSION 3.14)
project(arm6_can VERSION 1.0.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(arm6_can
  src/arm6/can/socket/arm_component.cpp
  src/arm6/can/socket/gripper_component.cpp
  src/arm6/can/socket/arm6.cpp
  src/arm6/canbus/can_device_collection.cpp
  src/arm6/canbus/can_socket.cpp
  src/arm6/damiao_motor/dm_motor.cpp
  src/arm6/damiao_motor/dm_motor_control.cpp
  src/arm6/damiao_motor/dm_motor_device.cpp
  src/arm6/damiao_motor/dm_motor_device_collection.cpp
)

set_target_properties(arm6_can PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(arm6_can
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
