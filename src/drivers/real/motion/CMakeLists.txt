cmake_minimum_required(VERSION 3.16)
project(lingtu_driver LANGUAGES C CXX)
include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(CTest)

get_filename_component(_LINGTU_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../.." ABSOLUTE)
set(_LINGTU_DRIVER_TEST_DIR "${_LINGTU_ROOT}/tests/drivers/real/motion")

if(MSVC)
  set(_LINGTU_DRIVER_WARNINGS /W4)
else()
  set(_LINGTU_DRIVER_WARNINGS -Wall -Wextra -Wpedantic)
endif()

if(NOT TARGET lingtu_motion_core_rs)
  set(LINGTU_MOTION_CORE_DIR "${_LINGTU_ROOT}/src/kernels/drivers/motion_core")
  find_program(CARGO_EXECUTABLE cargo
    HINTS "$ENV{HOME}/.cargo/bin" "$ENV{USERPROFILE}/.cargo/bin"
    REQUIRED)
  if(DEFINED ENV{CARGO_TARGET_DIR} AND NOT "$ENV{CARGO_TARGET_DIR}" STREQUAL "")
    set(LINGTU_MOTION_CORE_TARGET_DIR "$ENV{CARGO_TARGET_DIR}")
  else()
    set(LINGTU_MOTION_CORE_TARGET_DIR "${_LINGTU_ROOT}/build/cargo-target")
  endif()
  if(WIN32)
    set(LINGTU_MOTION_CORE_LIBRARY
      "${LINGTU_MOTION_CORE_TARGET_DIR}/release/lingtu_motion_core_rs.lib")
  else()
    set(LINGTU_MOTION_CORE_LIBRARY
      "${LINGTU_MOTION_CORE_TARGET_DIR}/release/liblingtu_motion_core_rs.a")
  endif()
  add_custom_command(
    OUTPUT "${LINGTU_MOTION_CORE_LIBRARY}"
    COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${LINGTU_MOTION_CORE_TARGET_DIR}"
            "${CARGO_EXECUTABLE}" build --release
            --manifest-path "${LINGTU_MOTION_CORE_DIR}/Cargo.toml"
    DEPENDS
      "${LINGTU_MOTION_CORE_DIR}/Cargo.toml"
      "${LINGTU_MOTION_CORE_DIR}/include/lingtu_motion_core.h"
      "${LINGTU_MOTION_CORE_DIR}/src/lib.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/common.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/writer_gate.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/freshness.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/core.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/config.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/profile_switch.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/posture.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/status.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/ffi/mod.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/ffi/gates.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/ffi/config.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/ffi/profile_switch.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/ffi/posture.rs"
      "${LINGTU_MOTION_CORE_DIR}/src/ffi/status.rs"
    VERBATIM)
  add_custom_target(lingtu_motion_core_rs_build DEPENDS "${LINGTU_MOTION_CORE_LIBRARY}")
  add_library(lingtu_motion_core_rs STATIC IMPORTED GLOBAL)
  set_target_properties(lingtu_motion_core_rs PROPERTIES
    IMPORTED_LOCATION "${LINGTU_MOTION_CORE_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${LINGTU_MOTION_CORE_DIR}/include")
  if(WIN32)
    set_property(TARGET lingtu_motion_core_rs APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "ws2_32;userenv;bcrypt;ntdll;advapi32")
  elseif(UNIX)
    set_property(TARGET lingtu_motion_core_rs APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "dl;pthread;m")
  endif()
  add_dependencies(lingtu_motion_core_rs lingtu_motion_core_rs_build)
endif()

add_library(lingtu_driver_core STATIC
  cmd_vel_writer_gate.cpp
  command_freshness_gate.cpp
  profile_switch.cpp
  posture.cpp
  core.cpp
  config.cpp)
target_include_directories(lingtu_driver_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(lingtu_driver_core PUBLIC "${_LINGTU_ROOT}/src")
target_link_libraries(lingtu_driver_core PUBLIC lingtu_motion_core_rs)
target_compile_options(lingtu_driver_core PRIVATE ${_LINGTU_DRIVER_WARNINGS})

if(BUILD_TESTING)
  find_package(Threads REQUIRED)
  add_library(driver_loop_test OBJECT main.cpp)
  target_compile_definitions(driver_loop_test PRIVATE main=runDriver)
  target_link_libraries(driver_loop_test PRIVATE lingtu_driver_core)
  target_compile_options(driver_loop_test PRIVATE ${_LINGTU_DRIVER_WARNINGS})
  add_executable(test_driver_loop "${_LINGTU_DRIVER_TEST_DIR}/test_loop.cpp" status.cpp
    $<TARGET_OBJECTS:driver_loop_test>)
  target_link_libraries(test_driver_loop PRIVATE lingtu_driver_core Threads::Threads)
  target_compile_options(test_driver_loop PRIVATE ${_LINGTU_DRIVER_WARNINGS})
  add_test(NAME test_driver_latest COMMAND test_driver_loop latest)
  add_test(NAME test_driver_expired COMMAND test_driver_loop expired)
  add_test(NAME test_driver_clock COMMAND test_driver_loop clock)
  add_test(NAME test_driver_replace COMMAND test_driver_loop replace)
  add_test(NAME test_driver_stale COMMAND test_driver_loop stale)
  add_test(NAME test_driver_rejection COMMAND test_driver_loop rejection)
  add_test(NAME test_driver_unready COMMAND test_driver_loop unready)
  add_test(NAME test_driver_recovery COMMAND test_driver_loop recovery)
  add_test(NAME test_driver_writer_missing COMMAND test_driver_loop writer_missing)
  add_test(NAME test_driver_lease_idle COMMAND test_driver_loop lease_idle)
  add_test(NAME test_driver_lease_preempt COMMAND test_driver_loop lease_preempt)
  add_test(NAME test_driver_lease_release COMMAND test_driver_loop lease_release)

  add_executable(test_posture "${_LINGTU_DRIVER_TEST_DIR}/test_posture.cpp")
  target_link_libraries(test_posture PRIVATE lingtu_driver_core)
  target_compile_options(test_posture PRIVATE ${_LINGTU_DRIVER_WARNINGS})
  add_test(NAME test_posture COMMAND test_posture)
  add_executable(test_profile_switch "${_LINGTU_DRIVER_TEST_DIR}/test_profile_switch.cpp")
  target_link_libraries(test_profile_switch PRIVATE lingtu_driver_core)
  target_compile_options(test_profile_switch PRIVATE ${_LINGTU_DRIVER_WARNINGS})
  add_test(NAME test_profile_switch COMMAND test_profile_switch)
  add_executable(test_go2_acquisition
    "${_LINGTU_DRIVER_TEST_DIR}/test_go2_acquisition.cpp"
    robots/unitree/go2/go2.cpp)
  target_include_directories(test_go2_acquisition PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${_LINGTU_ROOT}/src"
    "${_LINGTU_DRIVER_TEST_DIR}/fake_unitree")
  target_compile_options(test_go2_acquisition PRIVATE ${_LINGTU_DRIVER_WARNINGS})
  target_link_libraries(test_go2_acquisition PRIVATE Threads::Threads)
  add_test(NAME test_go2_acquisition COMMAND test_go2_acquisition)

  add_executable(test_go2_joint_telemetry
    "${_LINGTU_DRIVER_TEST_DIR}/test_go2_joint_telemetry.cpp"
    robots/unitree/go2/go2.cpp)
  target_include_directories(test_go2_joint_telemetry PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${_LINGTU_ROOT}/src"
    "${_LINGTU_DRIVER_TEST_DIR}/fake_unitree")
  target_compile_options(test_go2_joint_telemetry PRIVATE ${_LINGTU_DRIVER_WARNINGS})
  target_link_libraries(test_go2_joint_telemetry PRIVATE Threads::Threads)
  add_test(NAME test_go2_joint_telemetry COMMAND test_go2_joint_telemetry)

  add_executable(test_driver_core
    "${_LINGTU_DRIVER_TEST_DIR}/test_core.cpp")
  target_link_libraries(test_driver_core PRIVATE lingtu_driver_core)
  target_compile_options(test_driver_core PRIVATE ${_LINGTU_DRIVER_WARNINGS})
  add_test(NAME test_driver_core COMMAND test_driver_core)

  add_executable(test_driver_status
    "${_LINGTU_DRIVER_TEST_DIR}/test_status.cpp"
    status.cpp)
  target_include_directories(test_driver_status PRIVATE "${_LINGTU_ROOT}/src")
  target_link_libraries(test_driver_status PRIVATE lingtu_driver_core)
  target_compile_options(test_driver_status PRIVATE ${_LINGTU_DRIVER_WARNINGS})
  add_test(NAME test_driver_status COMMAND test_driver_status)

  if(UNIX)
    include("${_LINGTU_ROOT}/cmake/LingTuZenoh.cmake")
    add_library(lingtu_driver_bus STATIC dds.cpp)
    target_include_directories(lingtu_driver_bus PUBLIC
      "${CMAKE_CURRENT_SOURCE_DIR}"
      "${_LINGTU_ROOT}/src")
    target_link_libraries(lingtu_driver_bus PUBLIC lingtu_zenoh_contracts_test)
    target_compile_options(lingtu_driver_bus PRIVATE ${_LINGTU_DRIVER_WARNINGS})

    add_executable(test_driver_dds "${_LINGTU_DRIVER_TEST_DIR}/test_dds.cpp")
    target_link_libraries(test_driver_dds PRIVATE lingtu_driver_bus Threads::Threads)
    target_compile_options(test_driver_dds PRIVATE ${_LINGTU_DRIVER_WARNINGS})
    add_test(NAME test_driver_dds COMMAND test_driver_dds)
  endif()
endif()

if(UNIX)
  set(_DRIVER_RUNTIME_DEFAULT ON)
else()
  set(_DRIVER_RUNTIME_DEFAULT OFF)
endif()
option(LINGTU_DRIVER_BUILD_RUNTIME "Build the native field motion driver" ${_DRIVER_RUNTIME_DEFAULT})
set(LINGTU_DRIVER_BACKEND "" CACHE STRING "Real robot driver: doso or go2")
set_property(CACHE LINGTU_DRIVER_BACKEND PROPERTY STRINGS doso go2)

set(_LINGTU_DRIVER_ROBOTS doso go2)

if(LINGTU_DRIVER_BUILD_RUNTIME)
  if(NOT LINGTU_DRIVER_BACKEND IN_LIST _LINGTU_DRIVER_ROBOTS)
    message(FATAL_ERROR
      "LINGTU_DRIVER_BACKEND must be doso or go2; got '${LINGTU_DRIVER_BACKEND}'")
  endif()
  if(NOT UNIX)
    message(FATAL_ERROR "lingtu_driver runtime is supported on Linux; build only tests on this host")
  endif()
  if(LINGTU_DRIVER_BACKEND STREQUAL "go2")
    set(LINGTU_UNITREE_SDK2_PREFIX "$ENV{LINGTU_UNITREE_SDK2_PREFIX}"
      CACHE PATH "Installed Unitree SDK2 prefix")
    if(NOT LINGTU_UNITREE_SDK2_PREFIX)
      set(LINGTU_UNITREE_SDK2_PREFIX "/opt/unitree_robotics")
    endif()
    list(PREPEND CMAKE_PREFIX_PATH "${LINGTU_UNITREE_SDK2_PREFIX}")
    find_package(unitree_sdk2 REQUIRED CONFIG)
  endif()
  include("${_LINGTU_ROOT}/cmake/LingTuZenoh.cmake")

  add_library(lingtu_driver_io STATIC
    dds.cpp)
  target_include_directories(lingtu_driver_io PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${_LINGTU_ROOT}/src")
  target_link_libraries(lingtu_driver_io PUBLIC
    lingtu_zenoh_contracts)

  if(LINGTU_DRIVER_BACKEND STREQUAL "doso")
    set(LINGTU_BRAINSTEM_CLIENT_PREFIX "$ENV{LINGTU_BRAINSTEM_CLIENT_PREFIX}"
      CACHE PATH "Installed Brainstem C++ Client SDK prefix")
    if(LINGTU_BRAINSTEM_CLIENT_PREFIX)
      list(PREPEND CMAKE_PREFIX_PATH "${LINGTU_BRAINSTEM_CLIENT_PREFIX}")
    endif()
    find_package(BrainstemClient CONFIG REQUIRED)
    include(CheckIncludeFileCXX)
    get_target_property(_BRAINSTEM_INCLUDE_DIRS brainstem::client
      INTERFACE_INCLUDE_DIRECTORIES)
    set(CMAKE_REQUIRED_INCLUDES "${_BRAINSTEM_INCLUDE_DIRS}")
    check_include_file_cxx("brainstem/external.hpp" LINGTU_BRAINSTEM_EXTERNAL_API)
    unset(CMAKE_REQUIRED_INCLUDES)

    target_sources(lingtu_driver_io PRIVATE robots/doso/doso.cpp)
    target_include_directories(lingtu_driver_io PUBLIC
      "${CMAKE_CURRENT_SOURCE_DIR}/robots/doso")
    target_link_libraries(lingtu_driver_io PUBLIC brainstem::client)
    if(LINGTU_BRAINSTEM_EXTERNAL_API)
      target_compile_definitions(lingtu_driver_io PRIVATE LINGTU_BRAINSTEM_EXTERNAL_API=1)
    endif()
  endif()

  if(LINGTU_DRIVER_BACKEND STREQUAL "go2")
    target_sources(lingtu_driver_io PRIVATE robots/unitree/go2/go2.cpp)
    target_link_libraries(lingtu_driver_io PUBLIC unitree_sdk2)
  endif()
  target_compile_options(lingtu_driver_io PRIVATE ${_LINGTU_DRIVER_WARNINGS})

  add_executable(lingtu_driver main.cpp status.cpp)
  target_link_libraries(lingtu_driver PRIVATE
    lingtu_driver_core
    lingtu_driver_io
    pthread)
  if(LINGTU_DRIVER_BACKEND STREQUAL "go2")
    set_target_properties(lingtu_driver PROPERTIES
      BUILD_RPATH "${LINGTU_UNITREE_SDK2_PREFIX}/lib"
      INSTALL_RPATH "${LINGTU_UNITREE_SDK2_PREFIX}/lib")
    target_link_options(lingtu_driver PRIVATE -Wl,--disable-new-dtags)
  endif()
  target_compile_options(lingtu_driver PRIVATE ${_LINGTU_DRIVER_WARNINGS})
  install(TARGETS lingtu_driver
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
      COMPONENT lingtu_runtime)

  if(BUILD_TESTING AND NOT TARGET test_driver_dds)
    add_executable(test_driver_dds "${_LINGTU_DRIVER_TEST_DIR}/test_dds.cpp")
    target_link_libraries(test_driver_dds PRIVATE lingtu_driver_io pthread)
    target_compile_options(test_driver_dds PRIVATE ${_LINGTU_DRIVER_WARNINGS})
    add_test(NAME test_driver_dds COMMAND test_driver_dds)
  endif()

  if(BUILD_TESTING AND NOT TARGET test_driver_status)
    add_executable(test_driver_status
      "${_LINGTU_DRIVER_TEST_DIR}/test_status.cpp"
      status.cpp)
    target_include_directories(test_driver_status PRIVATE
      "${CMAKE_CURRENT_SOURCE_DIR}"
      "${_LINGTU_ROOT}/src")
    target_link_libraries(test_driver_status PRIVATE lingtu_driver_core)
    target_compile_options(test_driver_status PRIVATE ${_LINGTU_DRIVER_WARNINGS})
    add_test(NAME test_driver_status COMMAND test_driver_status)
  endif()

  if(BUILD_TESTING AND LINGTU_DRIVER_BACKEND STREQUAL "doso" AND
     LINGTU_BRAINSTEM_EXTERNAL_API)
    set(_BRAINSTEM_API_ROOT
      "${CMAKE_CURRENT_SOURCE_DIR}/robots/doso/protocol/brainstem_api")
    set(_PROTO_CMS_FILE "${_BRAINSTEM_API_ROOT}/brainstem_api/cms.proto")
    set(_PROTO_COMMON_FILE "${_BRAINSTEM_API_ROOT}/brainstem_api/common.proto")
    set(_PROTO_RECOVERY_FILE "${_BRAINSTEM_API_ROOT}/brainstem_api/recovery.proto")
    set(_PROTO_OUT "${CMAKE_CURRENT_BINARY_DIR}/test_proto")
    set(_PROTO_GENERATED
      "${_PROTO_OUT}/brainstem_api/cms.pb.cc"
      "${_PROTO_OUT}/brainstem_api/cms.pb.h"
      "${_PROTO_OUT}/brainstem_api/cms.grpc.pb.cc"
      "${_PROTO_OUT}/brainstem_api/cms.grpc.pb.h"
      "${_PROTO_OUT}/brainstem_api/common.pb.cc"
      "${_PROTO_OUT}/brainstem_api/common.pb.h"
      "${_PROTO_OUT}/brainstem_api/recovery.pb.cc"
      "${_PROTO_OUT}/brainstem_api/recovery.pb.h")
    if(TARGET protobuf::protoc)
      set(_PROTOC "$<TARGET_FILE:protobuf::protoc>")
    else()
      set(_PROTOC "${Protobuf_PROTOC_EXECUTABLE}")
    endif()
    if(TARGET gRPC::grpc_cpp_plugin)
      set(_GRPC_CPP_PLUGIN "$<TARGET_FILE:gRPC::grpc_cpp_plugin>")
    else()
      find_program(_GRPC_CPP_PLUGIN NAMES grpc_cpp_plugin REQUIRED)
    endif()
    set(_PROTO_IMPORT_ARGS "--proto_path=${_BRAINSTEM_API_ROOT}")
    foreach(_PROTOBUF_INCLUDE IN LISTS Protobuf_INCLUDE_DIRS)
      list(APPEND _PROTO_IMPORT_ARGS "--proto_path=${_PROTOBUF_INCLUDE}")
    endforeach()
    add_custom_command(
      OUTPUT ${_PROTO_GENERATED}
      COMMAND "${CMAKE_COMMAND}" -E make_directory "${_PROTO_OUT}"
      COMMAND "${_PROTOC}"
        "--cpp_out=${_PROTO_OUT}"
        "--grpc_out=${_PROTO_OUT}"
        "--plugin=protoc-gen-grpc=${_GRPC_CPP_PLUGIN}"
        ${_PROTO_IMPORT_ARGS}
        "${_PROTO_COMMON_FILE}"
        "${_PROTO_RECOVERY_FILE}"
        "${_PROTO_CMS_FILE}"
      DEPENDS "${_PROTO_CMS_FILE}" "${_PROTO_COMMON_FILE}" "${_PROTO_RECOVERY_FILE}"
      VERBATIM)
    add_custom_target(lingtu_brainstem_test_protocol DEPENDS ${_PROTO_GENERATED})

    add_executable(test_driver_io
      "${_LINGTU_DRIVER_TEST_DIR}/test_doso_io.cpp"
      status.cpp)
    add_dependencies(test_driver_io lingtu_brainstem_test_protocol)
    target_include_directories(test_driver_io PRIVATE "${_PROTO_OUT}")
    target_link_libraries(test_driver_io PRIVATE
      lingtu_driver_core
      lingtu_driver_io
      pthread)
    target_compile_options(test_driver_io PRIVATE ${_LINGTU_DRIVER_WARNINGS})
    add_test(NAME test_driver_io COMMAND test_driver_io)
  endif()
endif()
