cmake_minimum_required(VERSION 3.16)

# Pure-Rust Zenoh 1.x + SHM + OMG XCDR1 transport target (`lingtu_zenoh_bus`).
# Zero system zenoh-c / zenoh-cpp / CycloneDDS / idlc installation required.

set(_LINGTU_ZENOH_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
set(_LINGTU_ZENOH_CRATE_DIR "${_LINGTU_ZENOH_ROOT}/src/kernels/transport/zenoh_bus")

if(NOT TARGET lingtu_zenoh_bus)
  find_program(CARGO_EXECUTABLE cargo
    HINTS "$ENV{HOME}/.cargo/bin" "$ENV{USERPROFILE}/.cargo/bin"
    REQUIRED)
  if(DEFINED ENV{LINGTU_ZENOH_BUS_TARGET_DIR} AND NOT "$ENV{LINGTU_ZENOH_BUS_TARGET_DIR}" STREQUAL "")
    set(_LINGTU_ZENOH_DEFAULT_TARGET_DIR "$ENV{LINGTU_ZENOH_BUS_TARGET_DIR}")
  elseif(DEFINED ENV{CARGO_TARGET_DIR} AND NOT "$ENV{CARGO_TARGET_DIR}" STREQUAL "")
    set(_LINGTU_ZENOH_DEFAULT_TARGET_DIR "$ENV{CARGO_TARGET_DIR}")
  else()
    set(_LINGTU_ZENOH_DEFAULT_TARGET_DIR "${_LINGTU_ZENOH_ROOT}/build/cargo-target")
  endif()
  set(LINGTU_ZENOH_BUS_TARGET_DIR "${_LINGTU_ZENOH_DEFAULT_TARGET_DIR}"
      CACHE PATH "Shared Cargo target directory for lingtu_zenoh_bus")
  if(WIN32)
    set(_LINGTU_ZENOH_BUS_LIB "${LINGTU_ZENOH_BUS_TARGET_DIR}/release/lingtu_zenoh_bus.lib")
    set(_LINGTU_ZENOH_BYPRODUCTS)
  else()
    set(_LINGTU_ZENOH_BUS_LIB "${LINGTU_ZENOH_BUS_TARGET_DIR}/release/liblingtu_zenoh_bus.a")
    if(NOT APPLE)
      set(_LINGTU_ZENOH_BUS_SHARED_LIB "${LINGTU_ZENOH_BUS_TARGET_DIR}/release/liblingtu_zenoh_bus.so")
      set(_LINGTU_ZENOH_BYPRODUCTS BYPRODUCTS "${_LINGTU_ZENOH_BUS_SHARED_LIB}")
    else()
      set(_LINGTU_ZENOH_BYPRODUCTS)
    endif()
  endif()

  add_custom_command(
    OUTPUT "${_LINGTU_ZENOH_BUS_LIB}"
    ${_LINGTU_ZENOH_BYPRODUCTS}
    COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${LINGTU_ZENOH_BUS_TARGET_DIR}"
            "${CARGO_EXECUTABLE}" build --release --lib --manifest-path "${_LINGTU_ZENOH_CRATE_DIR}/Cargo.toml"
    DEPENDS
      "${_LINGTU_ZENOH_CRATE_DIR}/Cargo.toml"
      "${_LINGTU_ZENOH_CRATE_DIR}/src/lib.rs"
      "${_LINGTU_ZENOH_CRATE_DIR}/src/cdr.rs"
      "${_LINGTU_ZENOH_CRATE_DIR}/src/qos.rs"
      "${_LINGTU_ZENOH_CRATE_DIR}/src/session.rs"
      "${_LINGTU_ZENOH_CRATE_DIR}/src/ffi.rs"
      "${_LINGTU_ZENOH_CRATE_DIR}/src/generated/mod.rs"
      "${_LINGTU_ZENOH_CRATE_DIR}/src/generated/messages.rs"
      "${_LINGTU_ZENOH_CRATE_DIR}/src/generated/topics.rs"
      "${_LINGTU_ZENOH_CRATE_DIR}/src/generated/enums.rs"
      "${_LINGTU_ZENOH_CRATE_DIR}/include/lingtu_zenoh_bus.h"
    COMMENT "Building Rust lingtu_zenoh_bus (Zenoh 1.x + SHM)"
    VERBATIM)

  add_custom_target(lingtu_zenoh_bus_build DEPENDS "${_LINGTU_ZENOH_BUS_LIB}")
  add_library(lingtu_zenoh_bus STATIC IMPORTED GLOBAL)
  set_target_properties(lingtu_zenoh_bus PROPERTIES
    IMPORTED_LOCATION "${_LINGTU_ZENOH_BUS_LIB}"
    INTERFACE_INCLUDE_DIRECTORIES "${_LINGTU_ZENOH_CRATE_DIR}/include")
  if(WIN32)
    set_property(TARGET lingtu_zenoh_bus APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "ws2_32;userenv;bcrypt;ntdll;advapi32;iphlpapi;secur32")
  elseif(UNIX)
    set_property(TARGET lingtu_zenoh_bus APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "dl;pthread;m;rt")
  endif()
  add_dependencies(lingtu_zenoh_bus lingtu_zenoh_bus_build)

  if(UNIX AND NOT APPLE AND DEFINED _LINGTU_ZENOH_BUS_SHARED_LIB)
    add_library(lingtu_zenoh_bus_shared SHARED IMPORTED GLOBAL)
    set_target_properties(lingtu_zenoh_bus_shared PROPERTIES
      IMPORTED_LOCATION "${_LINGTU_ZENOH_BUS_SHARED_LIB}"
      IMPORTED_NO_SONAME TRUE
      INTERFACE_INCLUDE_DIRECTORIES "${_LINGTU_ZENOH_CRATE_DIR}/include"
      INTERFACE_LINK_LIBRARIES "dl;pthread;m;rt")
    add_dependencies(lingtu_zenoh_bus_shared lingtu_zenoh_bus_build)
  endif()
endif()

if(NOT TARGET lingtu_zenoh_contracts)
  add_library(lingtu_zenoh_contracts INTERFACE)
  target_include_directories(lingtu_zenoh_contracts INTERFACE
    "${_LINGTU_ZENOH_ROOT}/src")
  target_link_libraries(lingtu_zenoh_contracts INTERFACE lingtu_zenoh_bus)
  target_compile_features(lingtu_zenoh_contracts INTERFACE cxx_std_17)
endif()

if(NOT TARGET lingtu_zenoh_contracts_test)
  add_library(lingtu_zenoh_contracts_test INTERFACE)
  if(UNIX AND NOT APPLE AND TARGET lingtu_zenoh_bus_shared)
    target_include_directories(lingtu_zenoh_contracts_test INTERFACE
      "${_LINGTU_ZENOH_ROOT}/src")
    target_link_libraries(lingtu_zenoh_contracts_test INTERFACE lingtu_zenoh_bus_shared)
    target_link_options(lingtu_zenoh_contracts_test INTERFACE
      "-Wl,-rpath,${LINGTU_ZENOH_BUS_TARGET_DIR}/release")
    target_compile_features(lingtu_zenoh_contracts_test INTERFACE cxx_std_17)
  else()
    target_link_libraries(lingtu_zenoh_contracts_test INTERFACE lingtu_zenoh_contracts)
  endif()
endif()
