cmake_minimum_required(VERSION 3.16)

project(lingtu_maps LANGUAGES CXX)

include("${CMAKE_CURRENT_LIST_DIR}/../../scripts/build/cmake/settings.cmake")

include(CheckIPOSupported)
check_ipo_supported(
  RESULT LINGTU_MAPS_IPO_SUPPORTED
  OUTPUT LINGTU_MAPS_IPO_ERROR
  LANGUAGES CXX)

function(lingtu_maps_enable_performance target)
  target_compile_options(${target} PRIVATE
    $<$<AND:$<CONFIG:Release>,$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>>:-funroll-loops>)
  if(LINGTU_MAPS_IPO_SUPPORTED)
    set_target_properties(${target} PROPERTIES
      INTERPROCEDURAL_OPTIMIZATION_RELEASE ON
      INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO ON)
  endif()
endfunction()

add_library(lingtu_maps_contract INTERFACE)
target_link_libraries(lingtu_maps_contract INTERFACE "$<BUILD_INTERFACE:lingtu_settings>")
target_include_directories(
  lingtu_maps_contract
  INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_features(lingtu_maps_contract INTERFACE cxx_std_17)

# Zero-dependency Rust compute kernel backing the no-go policy seam.
if(NOT TARGET lingtu_map_core_rs)
  set(LINGTU_MAP_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../kernels/maps/map_core")
  find_program(CARGO_EXECUTABLE cargo REQUIRED)
  if(DEFINED ENV{CARGO_TARGET_DIR} AND NOT "$ENV{CARGO_TARGET_DIR}" STREQUAL "")
    set(LINGTU_MAP_CORE_TARGET_DIR "$ENV{CARGO_TARGET_DIR}")
  else()
    set(LINGTU_MAP_CORE_TARGET_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../build/cargo-target")
  endif()
  if(WIN32)
    set(LINGTU_MAP_CORE_LIBRARY "${LINGTU_MAP_CORE_TARGET_DIR}/release/lingtu_map_core_rs.lib")
  else()
    set(LINGTU_MAP_CORE_LIBRARY "${LINGTU_MAP_CORE_TARGET_DIR}/release/liblingtu_map_core_rs.a")
  endif()
  add_custom_command(
    OUTPUT "${LINGTU_MAP_CORE_LIBRARY}"
    COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${LINGTU_MAP_CORE_TARGET_DIR}"
            "${CARGO_EXECUTABLE}" build --release --manifest-path "${LINGTU_MAP_CORE_DIR}/Cargo.toml"
    DEPENDS
      "${LINGTU_MAP_CORE_DIR}/Cargo.toml"
      "${LINGTU_MAP_CORE_DIR}/src/lib.rs"
      "${LINGTU_MAP_CORE_DIR}/src/common.rs"
      "${LINGTU_MAP_CORE_DIR}/src/dufo.rs"
      "${LINGTU_MAP_CORE_DIR}/src/no_go.rs"
      "${LINGTU_MAP_CORE_DIR}/src/stairs.rs"
      "${LINGTU_MAP_CORE_DIR}/src/voxel.rs"
      "${LINGTU_MAP_CORE_DIR}/src/block_grid.rs"
      "${LINGTU_MAP_CORE_DIR}/src/rolling_occupancy.rs"
      "${LINGTU_MAP_CORE_DIR}/src/semantic_occupancy.rs"
      "${LINGTU_MAP_CORE_DIR}/src/pcd.rs"
      "${LINGTU_MAP_CORE_DIR}/src/grids.rs"
      "${LINGTU_MAP_CORE_DIR}/src/spatial_chunks.rs"
      "${LINGTU_MAP_CORE_DIR}/src/surface.rs"
      "${LINGTU_MAP_CORE_DIR}/src/exploration_projection.rs"
      "${LINGTU_MAP_CORE_DIR}/src/edit.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/mod.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/dufo.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/no_go.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/stairs.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/voxel.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/block_grid.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/rolling_occupancy.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/semantic_occupancy.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/pcd.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/grids.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/spatial_chunks.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/surface.rs"
      "${LINGTU_MAP_CORE_DIR}/src/ffi/exploration_edit.rs"
      "${LINGTU_MAP_CORE_DIR}/include/lingtu_map_core.h"
      "${LINGTU_MAP_CORE_DIR}/include/lingtu_map_core_dufo.h"
      "${LINGTU_MAP_CORE_DIR}/include/lingtu_map_core_semantic_occ.h"
      "${LINGTU_MAP_CORE_DIR}/include/lingtu_map_core_surface.h"
    VERBATIM)
  add_custom_target(lingtu_map_core_rs_build DEPENDS "${LINGTU_MAP_CORE_LIBRARY}")
  add_library(lingtu_map_core_rs STATIC IMPORTED GLOBAL)
  set_target_properties(lingtu_map_core_rs PROPERTIES
    IMPORTED_LOCATION "${LINGTU_MAP_CORE_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${LINGTU_MAP_CORE_DIR}/include")
  if(WIN32)
    set_property(TARGET lingtu_map_core_rs APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "ws2_32;userenv;bcrypt;ntdll;advapi32")
  elseif(UNIX)
    set_property(TARGET lingtu_map_core_rs APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "dl;pthread;m")
  endif()
  add_dependencies(lingtu_map_core_rs lingtu_map_core_rs_build)
endif()

# Minimal C++ no-go policy seam consumed by portable octoplanner3d_runtime.
# Live mapd, lingtu-mapctl, and prune live in Rust under src/kernels/maps/.
add_library(lingtu_maps_artifacts STATIC
  cpp/storage/no_go.cpp
)
target_link_libraries(lingtu_maps_artifacts PUBLIC lingtu_maps_contract lingtu_map_core_rs)
target_compile_definitions(lingtu_maps_artifacts PUBLIC LINGTU_HAS_MAP_CORE_RS=1)
set_target_properties(lingtu_maps_artifacts PROPERTIES
  POSITION_INDEPENDENT_CODE ON
)
lingtu_maps_enable_performance(lingtu_maps_artifacts)
