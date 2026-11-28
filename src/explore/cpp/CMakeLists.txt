cmake_minimum_required(VERSION 3.16)
project(lingtu_explore_cpp LANGUAGES C CXX)

option(LINGTU_EXPLORE_CPP_BUILD_TESTS "Build LingTu explore C++ tests" OFF)
include("${CMAKE_CURRENT_LIST_DIR}/../../../scripts/build/cmake/settings.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/ExploreCoreRust.cmake")

add_library(lingtu_explore_core
  frontier.cpp
  semantic_views.cpp
  keypose_graph.cpp
  tare_policy.cpp)
set_target_properties(lingtu_explore_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_compile_features(lingtu_explore_core PUBLIC cxx_std_17)
target_link_libraries(lingtu_explore_core PUBLIC
  "$<BUILD_INTERFACE:lingtu_settings>"
  "$<BUILD_INTERFACE:lingtu_explore_core_rs>")
target_include_directories(lingtu_explore_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:include/explore/cpp>)
target_compile_options(lingtu_explore_core PUBLIC
  $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
# GCC 10.1 changed the C++17 ABI for std::pair / std::tuple return values
# (mandatory copy-elision).  Suppress the per-TU notice; it is informational
# only and does not indicate a code defect.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(lingtu_explore_core PRIVATE -Wno-psabi)
endif()

# ── Optional Zenoh transport ─────────────────────────────────────────────
# When ON, defines LINGTU_EXPLORE_HAS_DDS which enables TareDdsTransport
# in tare_dds.hpp and its nanobind bindings over lingtu_zenoh_bus.
option(LINGTU_EXPLORE_CPP_WITH_DDS
  "Enable native Zenoh transport for TARE exploration" OFF)

if(LINGTU_EXPLORE_CPP_WITH_DDS)
  set(_LINGTU_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../..")
  if(NOT TARGET lingtu_zenoh_contracts)
    include("${_LINGTU_ROOT}/cmake/LingTuZenoh.cmake")
  endif()
  target_compile_definitions(lingtu_explore_core PUBLIC LINGTU_EXPLORE_HAS_DDS)
  target_link_libraries(lingtu_explore_core PUBLIC lingtu_zenoh_contracts)
  target_include_directories(lingtu_explore_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../..>)
endif()

if(LINGTU_EXPLORE_CPP_BUILD_TESTS)
  enable_testing()
  add_subdirectory(
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/explore/cpp"
    "${CMAKE_CURRENT_BINARY_DIR}/tests")
endif()

# nanobind Python extension: exposes the C++ TarePolicy as lingtu_explore_kernel.
# Mirrors the optional Python-binding mode in src/nav/cpp/CMakeLists.txt. Off by default; built by
# scripts/build/build_explore_py.sh or by passing the option below.
option(LINGTU_EXPLORE_CPP_BUILD_PYTHON_BINDINGS
  "Build lingtu_explore_kernel Python bindings" OFF)
if(LINGTU_EXPLORE_CPP_BUILD_PYTHON_BINDINGS)
  find_package(Python COMPONENTS Interpreter Development QUIET)
endif()
if(LINGTU_EXPLORE_CPP_BUILD_PYTHON_BINDINGS AND Python_FOUND AND EXISTS "${Python_INCLUDE_DIRS}/Python.h")
  include(FetchContent)
  # nanobind replaces pybind11 for faster builds, smaller modules, and numpy zero-copy support.
  FetchContent_Declare(nanobind
    GIT_REPOSITORY https://github.com/wjakob/nanobind.git
    GIT_TAG        v2.12.0)
  FetchContent_MakeAvailable(nanobind)
  set(LINGTU_EXPLORE_BINDING_SOURCES
    bindings/bindings.cpp
    bindings/bind_types.cpp
    bindings/bind_tare.cpp)
  nanobind_add_module(lingtu_explore_kernel ${LINGTU_EXPLORE_BINDING_SOURCES})
  target_include_directories(lingtu_explore_kernel PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(lingtu_explore_kernel PRIVATE lingtu_explore_core)
  # Propagate transport availability to bindings so bind_tare.cpp can
  # conditionally register methods or raise RuntimeError.
  if(LINGTU_EXPLORE_CPP_WITH_DDS)
    target_compile_definitions(lingtu_explore_kernel PRIVATE LINGTU_EXPLORE_HAS_DDS)
  endif()
elseif(LINGTU_EXPLORE_CPP_BUILD_PYTHON_BINDINGS)
  message(WARNING "Skipping lingtu_explore_kernel Python bindings because Python development headers were not found")
endif()

install(FILES
  explore_contract.hpp
  tare_policy.hpp
  semantic_views.hpp
  DESTINATION include/explore/cpp)
