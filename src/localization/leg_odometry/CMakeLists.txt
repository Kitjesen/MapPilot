cmake_minimum_required(VERSION 3.16)
project(lingtu_leg_odometry LANGUAGES CXX)

find_package(Eigen3 REQUIRED CONFIG)
include(CTest)
get_filename_component(_LINGTU_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)

# Zero-dependency Rust compute kernel for leg FK, Jacobian, and contact velocity math.
if(NOT TARGET lingtu_leg_odometry_core_rs)
  set(LINGTU_LEG_ODOMETRY_CORE_DIR "${_LINGTU_ROOT}/src/kernels/slam/leg_odometry_core")
  find_program(CARGO_EXECUTABLE cargo
    HINTS "$ENV{HOME}/.cargo/bin" "$ENV{USERPROFILE}/.cargo/bin"
    REQUIRED)
  if(DEFINED ENV{CARGO_TARGET_DIR} AND NOT "$ENV{CARGO_TARGET_DIR}" STREQUAL "")
    set(LINGTU_LEG_ODOMETRY_CORE_TARGET_DIR "$ENV{CARGO_TARGET_DIR}")
  else()
    set(LINGTU_LEG_ODOMETRY_CORE_TARGET_DIR "${_LINGTU_ROOT}/build/cargo-target")
  endif()
  if(WIN32)
    set(LINGTU_LEG_ODOMETRY_CORE_LIBRARY
        "${LINGTU_LEG_ODOMETRY_CORE_TARGET_DIR}/release/lingtu_leg_odometry_core_rs.lib")
  else()
    set(LINGTU_LEG_ODOMETRY_CORE_LIBRARY
        "${LINGTU_LEG_ODOMETRY_CORE_TARGET_DIR}/release/liblingtu_leg_odometry_core_rs.a")
  endif()
  add_custom_command(
    OUTPUT "${LINGTU_LEG_ODOMETRY_CORE_LIBRARY}"
    COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${LINGTU_LEG_ODOMETRY_CORE_TARGET_DIR}"
            "${CARGO_EXECUTABLE}" build --release
            --manifest-path "${LINGTU_LEG_ODOMETRY_CORE_DIR}/Cargo.toml"
    DEPENDS
      "${LINGTU_LEG_ODOMETRY_CORE_DIR}/Cargo.toml"
      "${LINGTU_LEG_ODOMETRY_CORE_DIR}/src/lib.rs"
      "${LINGTU_LEG_ODOMETRY_CORE_DIR}/include/lingtu_leg_odometry_core.h"
    VERBATIM)
  add_custom_target(lingtu_leg_odometry_core_rs_build
    DEPENDS "${LINGTU_LEG_ODOMETRY_CORE_LIBRARY}")
  add_library(lingtu_leg_odometry_core_rs STATIC IMPORTED GLOBAL)
  set_target_properties(lingtu_leg_odometry_core_rs PROPERTIES
    IMPORTED_LOCATION "${LINGTU_LEG_ODOMETRY_CORE_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${LINGTU_LEG_ODOMETRY_CORE_DIR}/include")
  if(WIN32)
    set_property(TARGET lingtu_leg_odometry_core_rs APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "ws2_32;userenv;bcrypt;ntdll;advapi32")
  elseif(UNIX)
    set_property(TARGET lingtu_leg_odometry_core_rs APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "dl;pthread;m")
  endif()
  add_dependencies(lingtu_leg_odometry_core_rs lingtu_leg_odometry_core_rs_build)
endif()

add_library(lingtu_leg_kinematics STATIC kinematics.cpp)
target_compile_features(lingtu_leg_kinematics PUBLIC cxx_std_17)
target_include_directories(lingtu_leg_kinematics PUBLIC "${_LINGTU_ROOT}/src")
target_link_libraries(lingtu_leg_kinematics
  PUBLIC Eigen3::Eigen
  PRIVATE lingtu_leg_odometry_core_rs)
if(MSVC)
  target_compile_options(lingtu_leg_kinematics PRIVATE /W4)
else()
  target_compile_options(lingtu_leg_kinematics PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(BUILD_TESTING)
  add_executable(test_leg_kinematics "${_LINGTU_ROOT}/tests/localization/cpp/leg_odometry/test_kinematics.cpp")
  target_link_libraries(test_leg_kinematics PRIVATE lingtu_leg_kinematics)
  add_test(NAME leg_kinematics COMMAND test_leg_kinematics)

  add_executable(leg_kinematics_probe "${_LINGTU_ROOT}/tests/localization/cpp/leg_odometry/kinematics_probe.cpp")
  target_include_directories(leg_kinematics_probe PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(leg_kinematics_probe PRIVATE lingtu_leg_kinematics)
endif()
