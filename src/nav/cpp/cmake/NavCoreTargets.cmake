include_guard(DIRECTORY)

get_filename_component(LINGTU_NAV_CPP_ROOT
  "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
get_filename_component(LINGTU_NAV_ROOT
  "${LINGTU_NAV_CPP_ROOT}/.." ABSOLUTE)
get_filename_component(LINGTU_SRC_ROOT
  "${LINGTU_NAV_ROOT}/.." ABSOLUTE)
include("${LINGTU_SRC_ROOT}/../scripts/build/cmake/settings.cmake")
include_directories("${LINGTU_SRC_ROOT}/maps/include")

set(LINGTU_NAV_INCLUDE_DIR "${LINGTU_NAV_CPP_ROOT}/include")
set(LINGTU_NAV_LOCAL_PLANNING_DIR "${LINGTU_NAV_CPP_ROOT}/planning/local")
set(LINGTU_NAV_GLOBAL_PLANNING_DIR "${LINGTU_NAV_CPP_ROOT}/planning/global")
set(LINGTU_NAV_TRACKING_DIR "${LINGTU_NAV_CPP_ROOT}/tracking")
set(LINGTU_NAV_TRAJECTORY_DIR "${LINGTU_NAV_CPP_ROOT}/trajectory")
set(LINGTU_NAV_NAVIGATION_DIR "${LINGTU_NAV_CPP_ROOT}/navigation")

option(LINGTU_ENABLE_IPO "Enable C++ LTO/IPO for nav targets" ON)
set(LINGTU_NAV_IPO_SUPPORTED FALSE)
if(LINGTU_ENABLE_IPO)
  include(CheckIPOSupported)
  check_ipo_supported(
    RESULT LINGTU_NAV_IPO_SUPPORTED
    OUTPUT LINGTU_NAV_IPO_ERROR
    LANGUAGES CXX)
endif()

function(lingtu_nav_enable_performance target)
  target_compile_options(${target} PRIVATE
    $<$<AND:$<CONFIG:Release>,$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>>:-funroll-loops>)
  if(LINGTU_ENABLE_IPO AND LINGTU_NAV_IPO_SUPPORTED)
    set_target_properties(${target} PROPERTIES
      INTERPROCEDURAL_OPTIMIZATION_RELEASE ON
      INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO ON)
  endif()
endfunction()

find_package(OpenMP QUIET)

if(WIN32)
  set(_LINGTU_EXISTING_NATIVE_DEPS
    "${LINGTU_SRC_ROOT}/../third_party/install/slam-windows/x64-windows")
  if(EXISTS "${_LINGTU_EXISTING_NATIVE_DEPS}/share/eigen3/Eigen3Config.cmake")
    list(PREPEND CMAKE_PREFIX_PATH "${_LINGTU_EXISTING_NATIVE_DEPS}")
  endif()
endif()
find_package(Eigen3 REQUIRED CONFIG)

if(NOT TARGET lingtu_nav_body)
  add_library(lingtu_nav_body STATIC
    "${LINGTU_NAV_CPP_ROOT}/collision/body.cpp"
    "${LINGTU_NAV_CPP_ROOT}/collision/body_io.cpp"
    "${LINGTU_NAV_CPP_ROOT}/collision/terrain.cpp")
  target_compile_features(lingtu_nav_body PUBLIC cxx_std_17)
  target_include_directories(lingtu_nav_body PUBLIC "${LINGTU_NAV_CPP_ROOT}")
  set_target_properties(lingtu_nav_body PROPERTIES POSITION_INDEPENDENT_CODE ON)
  lingtu_nav_enable_performance(lingtu_nav_body)
endif()

if(NOT TARGET lingtu_nav_core)
  set(LINGTU_NAV_CORE_DIR "${LINGTU_SRC_ROOT}/kernels/nav/nav_core")
  find_program(CARGO_EXECUTABLE cargo REQUIRED)
  if(DEFINED ENV{CARGO_TARGET_DIR} AND NOT "$ENV{CARGO_TARGET_DIR}" STREQUAL "")
    set(LINGTU_NAV_CORE_TARGET_DIR "$ENV{CARGO_TARGET_DIR}")
  else()
    set(LINGTU_NAV_CORE_TARGET_DIR "${LINGTU_SRC_ROOT}/../build/cargo-target")
  endif()
  if(WIN32)
    set(LINGTU_NAV_CORE_LIBRARY "${LINGTU_NAV_CORE_TARGET_DIR}/release/lingtu_nav_core.lib")
  else()
    set(LINGTU_NAV_CORE_LIBRARY "${LINGTU_NAV_CORE_TARGET_DIR}/release/liblingtu_nav_core.a")
  endif()
  add_custom_command(
    OUTPUT "${LINGTU_NAV_CORE_LIBRARY}"
    COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${LINGTU_NAV_CORE_TARGET_DIR}"
            "${CARGO_EXECUTABLE}" build --release --manifest-path "${LINGTU_NAV_CORE_DIR}/Cargo.toml"
    DEPENDS
      "${LINGTU_NAV_CORE_DIR}/Cargo.toml"
      "${LINGTU_NAV_CORE_DIR}/src/lib.rs"
      "${LINGTU_NAV_CORE_DIR}/src/body.rs"
      "${LINGTU_NAV_CORE_DIR}/src/control.rs"
      "${LINGTU_NAV_CORE_DIR}/src/local_map.rs"
      "${LINGTU_NAV_CORE_DIR}/src/motion_layer.rs"
      "${LINGTU_NAV_CORE_DIR}/src/nav_fsm.rs"
      "${LINGTU_NAV_CORE_DIR}/src/scan_grid.rs"
      "${LINGTU_NAV_CORE_DIR}/src/dyn_astar.rs"
      "${LINGTU_NAV_CORE_DIR}/src/bspline.rs"
      "${LINGTU_NAV_CORE_DIR}/src/lbfgs.rs"
      "${LINGTU_NAV_CORE_DIR}/src/bspline_opt.rs"
      "${LINGTU_NAV_CORE_DIR}/src/poly_traj.rs"
      "${LINGTU_NAV_CORE_DIR}/src/plan_manage.rs"
      "${LINGTU_NAV_CORE_DIR}/src/recovery.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/mod.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/body.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/bspline.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/bspline_opt.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/control.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/dyn_astar.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/local_map.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/motion_layer.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/nav_fsm.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/plan_manage.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/recovery.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/scan_grid.rs"
      "${LINGTU_NAV_CORE_DIR}/src/ffi/tests.rs"
      "${LINGTU_NAV_CORE_DIR}/include/lingtu_nav_core.h"
    VERBATIM)
  add_custom_target(lingtu_nav_core_build DEPENDS "${LINGTU_NAV_CORE_LIBRARY}")
  add_library(lingtu_nav_core STATIC IMPORTED GLOBAL)
  set_target_properties(lingtu_nav_core PROPERTIES
    IMPORTED_LOCATION "${LINGTU_NAV_CORE_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${LINGTU_NAV_CORE_DIR}/include")
  if(WIN32)
    set_property(TARGET lingtu_nav_core APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "ws2_32;userenv;bcrypt;ntdll")
  elseif(UNIX)
    find_package(Threads REQUIRED)
    set_property(TARGET lingtu_nav_core APPEND PROPERTY
      INTERFACE_LINK_LIBRARIES "dl;m" Threads::Threads)
  endif()
  add_dependencies(lingtu_nav_core lingtu_nav_core_build)
  if(TARGET lingtu_settings)
    target_link_libraries(lingtu_settings INTERFACE "$<BUILD_INTERFACE:lingtu_nav_core>")
  endif()
endif()
if(TARGET lingtu_nav_body AND TARGET lingtu_nav_core)
  target_link_libraries(lingtu_nav_body PRIVATE lingtu_nav_core)
endif()

# Shared navigation source root consumed by endpoint and test targets.
set(LINGTU_NAV_KERNEL_DIR "${LINGTU_NAV_CPP_ROOT}")

if(NOT TARGET lingtu_nav_spline)
  add_library(lingtu_nav_spline STATIC
    "${LINGTU_NAV_TRAJECTORY_DIR}/spline.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/upstream/bspline_opt/uniform_bspline.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/upstream/plan_manage/closed_loop_controller.cpp")
  target_compile_features(lingtu_nav_spline PUBLIC cxx_std_17)
  target_include_directories(lingtu_nav_spline PUBLIC
    "$<BUILD_INTERFACE:${LINGTU_NAV_CPP_ROOT}>"
    "$<BUILD_INTERFACE:${LINGTU_NAV_INCLUDE_DIR}>")
  target_link_libraries(lingtu_nav_spline PUBLIC Eigen3::Eigen "$<BUILD_INTERFACE:lingtu_settings>" PRIVATE lingtu_nav_core)
  set_target_properties(lingtu_nav_spline PROPERTIES
    POSITION_INDEPENDENT_CODE ON)
  target_compile_options(lingtu_nav_spline PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic>)
  lingtu_nav_enable_performance(lingtu_nav_spline)
endif()

if(NOT TARGET lingtu_nav_local_planner)
  add_library(lingtu_nav_local_planner STATIC
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/planner.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/task.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/backend.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/grid.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/upstream/bspline_opt/bspline_optimizer.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/upstream/path_searching/dyn_a_star.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/upstream/plan_env/grid_map.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/upstream/plan_manage/planner_manager.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/upstream/plan_manage/seed.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/upstream/plan_manage/retiming.cpp"
    "${LINGTU_NAV_LOCAL_PLANNING_DIR}/scan/upstream/traj_utils/polynomial_traj.cpp")
  add_library(LingTuNav::local_planner ALIAS lingtu_nav_local_planner)
  add_library(local_planner_cpp ALIAS lingtu_nav_local_planner)
  target_compile_features(lingtu_nav_local_planner PUBLIC cxx_std_17)
  target_include_directories(lingtu_nav_local_planner PUBLIC
    "$<BUILD_INTERFACE:${LINGTU_NAV_CPP_ROOT}>"
    "$<BUILD_INTERFACE:${LINGTU_NAV_INCLUDE_DIR}>")
  find_package(Threads REQUIRED)
  target_link_libraries(lingtu_nav_local_planner PUBLIC
    Threads::Threads
    Eigen3::Eigen
    lingtu_nav_body
    lingtu_nav_spline
    PRIVATE lingtu_nav_core)
  set_target_properties(lingtu_nav_local_planner PROPERTIES
    POSITION_INDEPENDENT_CODE ON)
  target_compile_options(lingtu_nav_local_planner PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic>)
  if(OpenMP_CXX_FOUND)
    target_link_libraries(lingtu_nav_local_planner PUBLIC
      OpenMP::OpenMP_CXX)
  endif()
  lingtu_nav_enable_performance(lingtu_nav_local_planner)
endif()

if(NOT TARGET lingtu_nav_follower)
  add_library(lingtu_nav_follower STATIC
    "${LINGTU_NAV_TRACKING_DIR}/follower.cpp")
  add_library(LingTuNav::follower ALIAS lingtu_nav_follower)
  target_compile_features(lingtu_nav_follower PUBLIC cxx_std_17)
  target_include_directories(lingtu_nav_follower PUBLIC
    "$<BUILD_INTERFACE:${LINGTU_NAV_CPP_ROOT}>"
    "$<BUILD_INTERFACE:${LINGTU_NAV_INCLUDE_DIR}>")
  target_link_libraries(lingtu_nav_follower PUBLIC "$<BUILD_INTERFACE:lingtu_settings>" PRIVATE lingtu_nav_spline lingtu_nav_core)
  set_target_properties(lingtu_nav_follower PROPERTIES
    POSITION_INDEPENDENT_CODE ON)
  target_compile_options(lingtu_nav_follower PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic>)
  lingtu_nav_enable_performance(lingtu_nav_follower)
endif()

if(NOT TARGET lingtu_nav_navigation)
  add_library(lingtu_nav_navigation STATIC
    "${LINGTU_NAV_NAVIGATION_DIR}/executor.cpp"
    "${LINGTU_NAV_NAVIGATION_DIR}/recovery.cpp"
    "${LINGTU_NAV_NAVIGATION_DIR}/stairs.cpp"
    "${LINGTU_NAV_NAVIGATION_DIR}/teleop_intent.cpp")
  add_library(LingTuNav::navigation ALIAS lingtu_nav_navigation)
  target_compile_features(lingtu_nav_navigation PUBLIC cxx_std_17)
  target_include_directories(lingtu_nav_navigation PUBLIC
    "$<BUILD_INTERFACE:${LINGTU_NAV_CPP_ROOT}>"
    "$<BUILD_INTERFACE:${LINGTU_NAV_INCLUDE_DIR}>")
  target_link_libraries(lingtu_nav_navigation PUBLIC
    lingtu_nav_follower
    lingtu_nav_local_planner
    PRIVATE lingtu_nav_core)
  set_target_properties(lingtu_nav_navigation PROPERTIES
    POSITION_INDEPENDENT_CODE ON)
  target_compile_options(lingtu_nav_navigation PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic>)
  lingtu_nav_enable_performance(lingtu_nav_navigation)
endif()
