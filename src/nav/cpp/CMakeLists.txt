cmake_minimum_required(VERSION 3.16)
project(lingtu_nav_cpp LANGUAGES C CXX)

if(WIN32 AND NOT MSVC)
  message(FATAL_ERROR
    "LingTu navigation supports MSVC-only native Windows builds. "
    "MinGW/MSYS/clang64 toolchains can mix incompatible runtimes and GTest "
    "artifacts from the host PATH. Reconfigure from src/nav/cpp with "
    "'cmake --preset windows-x64-nav-portable --fresh'.")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(CTest)
include(cmake/NavCoreTargets.cmake)

option(LINGTU_NAV_CPP_BUILD_TESTS
  "Build focused portable navigation C++ tests" ON)
option(LINGTU_NAV_CPP_BUILD_BENCHMARKS
  "Build optional navigation C++ micro-benchmarks" OFF)

add_library(lingtu_nav_velocity_smoother STATIC
  tracking/smoother.cpp)
add_library(LingTuNav::velocity_smoother ALIAS
  lingtu_nav_velocity_smoother)
target_compile_features(lingtu_nav_velocity_smoother PUBLIC cxx_std_17)
target_link_libraries(lingtu_nav_velocity_smoother PUBLIC "$<BUILD_INTERFACE:lingtu_settings>")
target_include_directories(lingtu_nav_velocity_smoother PUBLIC
  "$<BUILD_INTERFACE:${LINGTU_NAV_INCLUDE_DIR}>")
target_compile_options(lingtu_nav_velocity_smoother PRIVATE
  $<$<CXX_COMPILER_ID:MSVC>:/W4>
  $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic>)
set_target_properties(lingtu_nav_velocity_smoother PROPERTIES
  POSITION_INDEPENDENT_CODE ON)
lingtu_nav_enable_performance(lingtu_nav_velocity_smoother)

if(LINGTU_NAV_CPP_BUILD_TESTS OR LINGTU_NAV_CPP_BUILD_BENCHMARKS)
  set(LINGTU_NAV_TESTS_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/nav/cpp")
  set(LINGTU_EXPLORE_TESTS_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/explore/cpp")
  add_subdirectory(
    "${LINGTU_NAV_TESTS_DIR}"
    "${CMAKE_CURRENT_BINARY_DIR}/tests/nav")
  add_subdirectory(
    "${LINGTU_EXPLORE_TESTS_DIR}"
    "${CMAKE_CURRENT_BINARY_DIR}/tests/explore")
endif()
