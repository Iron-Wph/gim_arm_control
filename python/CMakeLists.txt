cmake_minimum_required(VERSION 3.15)
project(gim_arm_control_python LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Enable position-independent code for all targets.
# This is required for the Python extension.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Find Python and nanobind
find_package(
  Python 3.8
  COMPONENTS Interpreter Development.Module
  REQUIRED
)

# Try to import nanobind through Python
execute_process(
  COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
  OUTPUT_STRIP_TRAILING_WHITESPACE
  OUTPUT_VARIABLE nanobind_ROOT
  RESULT_VARIABLE _nanobind_result
)

if(_nanobind_result EQUAL 0 AND EXISTS "${nanobind_ROOT}")
  list(APPEND CMAKE_PREFIX_PATH "${nanobind_ROOT}")
endif()

find_package(nanobind CONFIG REQUIRED)

# Fetch spdlog (needed by gim_arm_control)
include(fetchcontent)
fetchcontent_declare(
  spdlog
  GIT_REPOSITORY https://github.com/gabime/spdlog.git
  GIT_TAG v1.12.0
)

# Use header-only spdlog to avoid PIC issues
set(SPDLOG_BUILD_PIC ON CACHE BOOL "" FORCE)
fetchcontent_makeavailable(spdlog)

# Build the parent gim_arm_control library
# We need to include the arm6_can subdirectory
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)

# Add arm6_can subdirectory
add_subdirectory(
  ${CMAKE_CURRENT_SOURCE_DIR}/../arm6_can
  ${CMAKE_CURRENT_BINARY_DIR}/arm6_can
  EXCLUDE_FROM_ALL
)

# Build gim_arm_control library
add_library(
  gim_arm_control_lib STATIC
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/hardware_interface.cpp
)

target_include_directories(
  gim_arm_control_lib
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
)

target_link_libraries(
  gim_arm_control_lib
  PUBLIC
    arm6_can
  PRIVATE
    spdlog::spdlog_header_only
)

# Build nanobind extension module
nanobind_add_module(
  _gim_arm_control_ext
  STABLE_ABI
  NB_STATIC
  src/gim_arm_control_ext.cpp
)

target_link_libraries(
  _gim_arm_control_ext
  PRIVATE
    gim_arm_control_lib
    spdlog::spdlog_header_only
)

# Install the extension module to the package directory
install(
  TARGETS _gim_arm_control_ext
  LIBRARY DESTINATION gim_arm_control
)
