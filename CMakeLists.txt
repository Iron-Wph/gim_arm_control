cmake_minimum_required(VERSION 3.14)
project(gim_arm_control VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Options
option(BUILD_EXAMPLES "Build example executables" ON)
option(BUILD_TESTS "Build tests" OFF)

# Fetch spdlog
include(fetchcontent)
fetchcontent_declare(
  spdlog
  GIT_REPOSITORY https://github.com/gabime/spdlog.git
  GIT_TAG v1.12.0
)
fetchcontent_makeavailable(spdlog)

# arm6_can library (included in this repository)
add_subdirectory(arm6_can EXCLUDE_FROM_ALL)

# Main library
add_library(
  gim_arm_control
  src/hardware_interface.cpp
)

target_include_directories(
  gim_arm_control
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(
  gim_arm_control
  PUBLIC
    arm6_can
  PRIVATE
    spdlog::spdlog_header_only
)

# Example executables
if(BUILD_EXAMPLES)
  add_executable(basic_control examples/basic_control.cpp)
  target_link_libraries(
    basic_control
    gim_arm_control
    spdlog::spdlog_header_only
  )
endif()

# Install targets (simplified - no export for now due to arm6_can subdirectory)
install(
  TARGETS gim_arm_control
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY assets/ DESTINATION share/gim_arm_control/assets)

if(BUILD_EXAMPLES)
  install(TARGETS basic_control RUNTIME DESTINATION bin)
endif()
