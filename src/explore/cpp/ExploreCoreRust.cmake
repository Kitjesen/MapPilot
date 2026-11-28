include_guard(GLOBAL)

if(NOT TARGET lingtu_explore_core_rs)
  get_filename_component(_LINGTU_EXPLORE_CPP_ROOT "${CMAKE_CURRENT_LIST_DIR}" ABSOLUTE)
  get_filename_component(_LINGTU_EXPLORE_SRC_ROOT "${_LINGTU_EXPLORE_CPP_ROOT}/../.." ABSOLUTE)
  set(LINGTU_EXPLORE_CORE_RS_DIR "${_LINGTU_EXPLORE_SRC_ROOT}/kernels/explore/explore_core")
  find_program(CARGO_EXECUTABLE cargo REQUIRED)
  if(DEFINED ENV{CARGO_TARGET_DIR} AND NOT "$ENV{CARGO_TARGET_DIR}" STREQUAL "")
    set(LINGTU_EXPLORE_CORE_RS_TARGET_DIR "$ENV{CARGO_TARGET_DIR}")
  else()
    set(LINGTU_EXPLORE_CORE_RS_TARGET_DIR "${_LINGTU_EXPLORE_SRC_ROOT}/../build/cargo-target")
  endif()
  if(WIN32)
    set(LINGTU_EXPLORE_CORE_RS_LIBRARY
      "${LINGTU_EXPLORE_CORE_RS_TARGET_DIR}/release/lingtu_explore_core_rs.lib")
  else()
    set(LINGTU_EXPLORE_CORE_RS_LIBRARY
      "${LINGTU_EXPLORE_CORE_RS_TARGET_DIR}/release/liblingtu_explore_core_rs.a")
  endif()
  add_custom_command(
    OUTPUT "${LINGTU_EXPLORE_CORE_RS_LIBRARY}"
    COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${LINGTU_EXPLORE_CORE_RS_TARGET_DIR}"
            "${CARGO_EXECUTABLE}" build --release --manifest-path "${LINGTU_EXPLORE_CORE_RS_DIR}/Cargo.toml"
    DEPENDS
      "${LINGTU_EXPLORE_CORE_RS_DIR}/Cargo.toml"
      "${LINGTU_EXPLORE_CORE_RS_DIR}/src/lib.rs"
      "${LINGTU_EXPLORE_CORE_RS_DIR}/src/frontier.rs"
      "${LINGTU_EXPLORE_CORE_RS_DIR}/src/keypose_graph.rs"
      "${LINGTU_EXPLORE_CORE_RS_DIR}/src/tare_policy.rs"
      "${LINGTU_EXPLORE_CORE_RS_DIR}/src/semantic_views.rs"
      "${LINGTU_EXPLORE_CORE_RS_DIR}/include/lingtu_explore_core.h"
    VERBATIM)
  add_custom_target(lingtu_explore_core_rs_build DEPENDS "${LINGTU_EXPLORE_CORE_RS_LIBRARY}")
  add_library(lingtu_explore_core_rs STATIC IMPORTED GLOBAL)
  set_target_properties(lingtu_explore_core_rs PROPERTIES
    IMPORTED_LOCATION "${LINGTU_EXPLORE_CORE_RS_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${LINGTU_EXPLORE_CORE_RS_DIR}/include")
  if(WIN32)
    set_property(TARGET lingtu_explore_core_rs APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "ws2_32;userenv;bcrypt;ntdll;advapi32")
  elseif(UNIX)
    find_package(Threads REQUIRED)
    set_property(TARGET lingtu_explore_core_rs APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "dl;m" Threads::Threads)
  endif()
  add_dependencies(lingtu_explore_core_rs lingtu_explore_core_rs_build)
  if(TARGET lingtu_settings)
    target_link_libraries(lingtu_settings INTERFACE "$<BUILD_INTERFACE:lingtu_explore_core_rs>")
  endif()
endif()
