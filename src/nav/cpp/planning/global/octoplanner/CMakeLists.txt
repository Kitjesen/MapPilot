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

# Rust MLS core (direct PCD loading + surface extraction + sparse graph + ground query)
set(LINGTU_MLS_CORE_DIR "${LINGTU_NAV_CPP_DIR}/../../kernels/nav/mls_core")
find_program(CARGO_EXECUTABLE cargo REQUIRED)
set(LINGTU_MLS_TARGET_DIR "${CMAKE_CURRENT_BINARY_DIR}/cargo-mls")
if(WIN32)
  set(LINGTU_MLS_LIBRARY "${LINGTU_MLS_TARGET_DIR}/release/lingtu_mls_core.lib")
else()
  set(LINGTU_MLS_LIBRARY "${LINGTU_MLS_TARGET_DIR}/release/liblingtu_mls_core.a")
endif()
add_custom_command(
  OUTPUT "${LINGTU_MLS_LIBRARY}"
  COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${LINGTU_MLS_TARGET_DIR}"
          "${CARGO_EXECUTABLE}" build --release --manifest-path "${LINGTU_MLS_CORE_DIR}/Cargo.toml"
  DEPENDS
    "${LINGTU_MLS_CORE_DIR}/Cargo.toml"
    "${LINGTU_MLS_CORE_DIR}/src/lib.rs"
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
    "${LINGTU_MLS_CORE_DIR}/src/surfaces.rs"
    "${LINGTU_MLS_CORE_DIR}/src/stable_graph.rs"
    "${LINGTU_MLS_CORE_DIR}/src/voronoi_repair.rs"
    "${LINGTU_MLS_CORE_DIR}/include/lingtu_mls_core.h"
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

add_library(octoplanner3d_global_planner STATIC
  planner.cpp
  planner_geometry.cpp
  mls_backend.cpp
  route_smoothing.cpp
)
target_include_directories(octoplanner3d_global_planner
  PUBLIC
    "${LINGTU_NAV_CPP_DIR}/../../maps/include"
    "${CMAKE_CURRENT_SOURCE_DIR}"
)
target_link_libraries(octoplanner3d_global_planner
  PUBLIC
    lingtu_mls_core
    "$<BUILD_INTERFACE:lingtu_settings>"
)

add_library(octoplanner3d_runtime STATIC
  octoplanner3d_core.cpp
)
target_include_directories(octoplanner3d_runtime
  PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${LINGTU_NAV_CPP_DIR}"
)
target_link_libraries(octoplanner3d_runtime
  PUBLIC "$<BUILD_INTERFACE:lingtu_settings>"
  PRIVATE octoplanner3d_global_planner
)
if(TARGET lingtu_maps_artifacts)
  target_link_libraries(octoplanner3d_runtime PRIVATE lingtu_maps_artifacts)
else()
  target_sources(octoplanner3d_runtime PRIVATE
    "${LINGTU_NAV_CPP_DIR}/../../maps/cpp/storage/no_go.cpp"
    "${LINGTU_NAV_CPP_DIR}/../../maps/cpp/io/json.cpp")
endif()
if(COMMAND lingtu_nav_enable_performance)
  lingtu_nav_enable_performance(octoplanner3d_global_planner)
  lingtu_nav_enable_performance(octoplanner3d_runtime)
endif()

# Offline CLI tools (keep build outputs in the binary root so scripts/tests find them)
set(_OCTO_SAVED_RUNTIME_OUT "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}")
if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
  set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")
endif()
add_subdirectory(tools)
if(BUILD_TESTING)
  add_subdirectory(tests)
endif()
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${_OCTO_SAVED_RUNTIME_OUT}")
