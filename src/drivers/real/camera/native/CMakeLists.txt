cmake_minimum_required(VERSION 3.16)
project(lingtu_camera_dds LANGUAGES C CXX)
include(GNUInstallDirs)

if(NOT UNIX)
  message(FATAL_ERROR "lingtu_camera_dds is a Linux robot-side runtime")
endif()

find_package(CycloneDDS REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(_LINGTU_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../../../..")
set(_LINGTU_IDL "${_LINGTU_ROOT}/src/message/idl/messages.idl")
include("${_LINGTU_ROOT}/cmake/LingTuDDS.cmake")
include("${_LINGTU_ROOT}/scripts/build/cmake/settings.cmake")
lingtu_add_dds_c_messages(lingtu_camera_dds_messages "${_LINGTU_IDL}")

add_executable(lingtu_camera_dds
  camera_dds.cpp)

target_include_directories(lingtu_camera_dds PRIVATE
  "${CMAKE_CURRENT_BINARY_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}"
  "${_LINGTU_ROOT}/src")

target_link_libraries(lingtu_camera_dds PRIVATE
  lingtu_settings
  CycloneDDS::ddsc
  lingtu_dds_contracts
  lingtu_camera_dds_messages
  pthread)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_libraries(lingtu_camera_dds PRIVATE rt)
endif()

target_compile_options(lingtu_camera_dds PRIVATE
  -Wall
  -Wextra
  -Wpedantic)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|ARM64)$")
  target_compile_options(lingtu_camera_dds PRIVATE -march=armv8-a+crc)
endif()

install(TARGETS lingtu_camera_dds
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    COMPONENT lingtu_runtime)

include(CTest)
if(BUILD_TESTING)
  find_package(Threads REQUIRED)
  set(_LINGTU_CAMERA_TESTS_DIR
    "${_LINGTU_ROOT}/tests/drivers/cpp/camera/native")
  add_executable(
    test_camera_record
    "${_LINGTU_CAMERA_TESTS_DIR}/test_camera_record.cpp")
  target_include_directories(test_camera_record PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}")
  target_compile_definitions(test_camera_record PRIVATE NDEBUG)
  target_compile_options(test_camera_record PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror)
  add_test(NAME lingtu_camera_record_contract COMMAND test_camera_record)

  add_executable(
    test_camera_record_writer
    "${_LINGTU_CAMERA_TESTS_DIR}/test_record_writer.cpp")
  target_include_directories(test_camera_record_writer PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}")
  target_compile_definitions(test_camera_record_writer PRIVATE NDEBUG)
  target_compile_options(test_camera_record_writer PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror)
  add_test(NAME lingtu_camera_record_writer COMMAND test_camera_record_writer)

  add_executable(
    test_camera_record_deadline
    "${_LINGTU_CAMERA_TESTS_DIR}/test_camera_record_deadline.cpp")
  target_include_directories(test_camera_record_deadline PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}")
  target_compile_definitions(test_camera_record_deadline PRIVATE NDEBUG)
  target_compile_options(test_camera_record_deadline PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Werror)
  target_link_libraries(test_camera_record_deadline PRIVATE Threads::Threads)
  add_test(
    NAME lingtu_camera_record_absolute_deadline
    COMMAND test_camera_record_deadline)
endif()
