cmake_minimum_required(VERSION 3.16)
project(octoplanner3d_runtime LANGUAGES C CXX)
include(CTest)
include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

get_filename_component(LINGTU_NAV_CPP_DIR
  "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
include("${LINGTU_NAV_CPP_DIR}/../../../scripts/build/cmake/settings.cmake")

# Rust MLS core (direct PCD loading, surface extraction, sparse graph, session, verifier)
set(LINGTU_MLS_CORE_DIR "${LINGTU_NAV_CPP_DIR}/../../kernels/nav/mls_core")
find_program(CARGO_EXECUTABLE cargo REQUIRED)
if(DEFINED ENV{CARGO_TARGET_DIR} AND NOT "$ENV{CARGO_TARGET_DIR}" STREQUAL "")
  set(LINGTU_MLS_TARGET_DIR "$ENV{CARGO_TARGET_DIR}")
else()
  set(LINGTU_MLS_TARGET_DIR "${LINGTU_NAV_CPP_DIR}/../../../build/cargo-target")
endif()
if(WIN32)
  set(LINGTU_MLS_LIBRARY "${LINGTU_MLS_TARGET_DIR}/release/lingtu_mls_core.lib")
else()
  set(LINGTU_MLS_LIBRARY "${LINGTU_MLS_TARGET_DIR}/release/liblingtu_mls_core.a")
endif()
set(LINGTU_MLS_CORE_SOURCES
  "${LINGTU_MLS_CORE_DIR}/Cargo.toml"
  "${LINGTU_MLS_CORE_DIR}/src/lib.rs"
  "${LINGTU_MLS_CORE_DIR}/src/state.rs"
  "${LINGTU_MLS_CORE_DIR}/src/session.rs"
  "${LINGTU_MLS_CORE_DIR}/src/verify.rs"
  "${LINGTU_MLS_CORE_DIR}/src/ffi/mod.rs"
  "${LINGTU_MLS_CORE_DIR}/src/ffi/surface.rs"
  "${LINGTU_MLS_CORE_DIR}/src/ffi/graph.rs"
  "${LINGTU_MLS_CORE_DIR}/src/ffi/query.rs"
  "${LINGTU_MLS_CORE_DIR}/src/ffi/planner.rs"
  "${LINGTU_MLS_CORE_DIR}/src/ffi/session.rs"
  "${LINGTU_MLS_CORE_DIR}/src/ffi/smoothing.rs"
  "${LINGTU_MLS_CORE_DIR}/src/query.rs"
  "${LINGTU_MLS_CORE_DIR}/src/route_check.rs"
  "${LINGTU_MLS_CORE_DIR}/src/adjacency.rs"
  "${LINGTU_MLS_CORE_DIR}/src/corridor.rs"
  "${LINGTU_MLS_CORE_DIR}/src/edge_repair.rs"
  "${LINGTU_MLS_CORE_DIR}/src/edges.rs"
  "${LINGTU_MLS_CORE_DIR}/src/fast_grid.rs"
  "${LINGTU_MLS_CORE_DIR}/src/ground_query.rs"
  "${LINGTU_MLS_CORE_DIR}/src/nodes.rs"
  "${LINGTU_MLS_CORE_DIR}/src/cache.rs"
  "${LINGTU_MLS_CORE_DIR}/src/node_relocation.rs"
  "${LINGTU_MLS_CORE_DIR}/src/pcd.rs"
  "${LINGTU_MLS_CORE_DIR}/src/planner.rs"
  "${LINGTU_MLS_CORE_DIR}/src/smoothing.rs"
  "${LINGTU_MLS_CORE_DIR}/src/surfaces.rs"
  "${LINGTU_MLS_CORE_DIR}/src/stable_graph.rs"
  "${LINGTU_MLS_CORE_DIR}/src/voronoi_repair.rs"
  "${LINGTU_MLS_CORE_DIR}/include/lingtu_mls_core.h"
)
add_custom_command(
  OUTPUT "${LINGTU_MLS_LIBRARY}"
  COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${LINGTU_MLS_TARGET_DIR}"
          "${CARGO_EXECUTABLE}" build --release --lib
          --manifest-path "${LINGTU_MLS_CORE_DIR}/Cargo.toml"
  DEPENDS ${LINGTU_MLS_CORE_SOURCES}
  VERBATIM)
add_custom_target(lingtu_mls_core_build DEPENDS "${LINGTU_MLS_LIBRARY}")
add_library(lingtu_mls_core STATIC IMPORTED GLOBAL)
set_target_properties(lingtu_mls_core PROPERTIES
  IMPORTED_LOCATION "${LINGTU_MLS_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${LINGTU_MLS_CORE_DIR}/include")
if(WIN32)
  set_property(TARGET lingtu_mls_core APPEND PROPERTY
    INTERFACE_LINK_LIBRARIES "ws2_32;userenv;bcrypt;ntdll")
elseif(UNIX)
  set_property(TARGET lingtu_mls_core APPEND PROPERTY
    INTERFACE_LINK_LIBRARIES "dl;pthread;m")
endif()
add_dependencies(lingtu_mls_core lingtu_mls_core_build)

if(NOT TARGET lingtu_maps_artifacts)
  set(_OCTO_SAVED_BUILD_TESTING "${BUILD_TESTING}")
  set(BUILD_TESTING OFF)
  add_subdirectory(
    "${LINGTU_NAV_CPP_DIR}/../../maps"
    "${CMAKE_CURRENT_BINARY_DIR}/maps"
    EXCLUDE_FROM_ALL)
  set(BUILD_TESTING "${_OCTO_SAVED_BUILD_TESTING}")
  unset(_OCTO_SAVED_BUILD_TESTING)
endif()

add_library(octoplanner3d_runtime STATIC
  octoplanner3d_core.cpp
)
target_include_directories(octoplanner3d_runtime
  PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${LINGTU_NAV_CPP_DIR}"
  PRIVATE
    "${LINGTU_NAV_CPP_DIR}/../../maps/include"
)
target_link_libraries(octoplanner3d_runtime
  PUBLIC "$<BUILD_INTERFACE:lingtu_settings>"
  PRIVATE lingtu_mls_core lingtu_maps_artifacts
)
if(COMMAND lingtu_nav_enable_performance)
  lingtu_nav_enable_performance(octoplanner3d_runtime)
endif()

# Offline Rust CLI tools copied into the binary root so tools/bench/*.py and ctest find them
set(OCTOPLANNER3D_HEADLESS_BIN
  "${CMAKE_CURRENT_BINARY_DIR}/octoplanner3d_headless${CMAKE_EXECUTABLE_SUFFIX}")
set(OCTOPLANNER3D_VERIFY_PATH_BIN
  "${CMAKE_CURRENT_BINARY_DIR}/octoplanner3d_verify_path${CMAKE_EXECUTABLE_SUFFIX}")
add_custom_command(
  OUTPUT "${OCTOPLANNER3D_HEADLESS_BIN}" "${OCTOPLANNER3D_VERIFY_PATH_BIN}"
  COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${LINGTU_MLS_TARGET_DIR}"
          "${CARGO_EXECUTABLE}" build --release --bins
          --manifest-path "${LINGTU_MLS_CORE_DIR}/Cargo.toml"
  COMMAND "${CMAKE_COMMAND}" -E copy_if_different
          "${LINGTU_MLS_TARGET_DIR}/release/octoplanner3d_headless${CMAKE_EXECUTABLE_SUFFIX}"
          "${OCTOPLANNER3D_HEADLESS_BIN}"
  COMMAND "${CMAKE_COMMAND}" -E copy_if_different
          "${LINGTU_MLS_TARGET_DIR}/release/octoplanner3d_verify_path${CMAKE_EXECUTABLE_SUFFIX}"
          "${OCTOPLANNER3D_VERIFY_PATH_BIN}"
  DEPENDS
    lingtu_mls_core_build
    ${LINGTU_MLS_CORE_SOURCES}
    "${LINGTU_MLS_CORE_DIR}/src/bin/headless.rs"
    "${LINGTU_MLS_CORE_DIR}/src/bin/verify_path.rs"
  VERBATIM)
add_custom_target(octoplanner3d_cli_tools ALL
  DEPENDS "${OCTOPLANNER3D_HEADLESS_BIN}" "${OCTOPLANNER3D_VERIFY_PATH_BIN}")
add_dependencies(octoplanner3d_cli_tools lingtu_mls_core_build)
add_custom_target(octoplanner3d_headless)
add_dependencies(octoplanner3d_headless octoplanner3d_cli_tools)
add_custom_target(octoplanner3d_verify_path)
add_dependencies(octoplanner3d_verify_path octoplanner3d_cli_tools)

set(_OCTO_SAVED_RUNTIME_OUT "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}")
if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
  set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")
endif()
if(BUILD_TESTING)
  add_subdirectory(tests)
endif()
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${_OCTO_SAVED_RUNTIME_OUT}")
