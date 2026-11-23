cmake_minimum_required(VERSION 3.20)
project(map_optimization LANGUAGES CXX)
include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

get_filename_component(LINGTU_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)

add_library(map_optimization STATIC
  assembly.cpp
  constraints.cpp
  graph.cpp
  gravity_graph.cpp
  loop_constraints.cpp
  map.cpp
  pgo.cpp)
if(NOT TARGET lingtu_mapping_io)
  add_subdirectory(io)
endif()
find_package(Threads REQUIRED)
include("${LINGTU_ROOT}/scripts/build/cmake/gtsam.cmake")
target_include_directories(map_optimization PUBLIC "${LINGTU_ROOT}/src")
target_link_libraries(map_optimization PUBLIC Threads::Threads gtsam lingtu_mapping_io)

add_executable(lt_pgo pgo_cli.cpp)
target_link_libraries(lt_pgo PRIVATE map_optimization)
set_target_properties(lt_pgo PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")
install(TARGETS lt_pgo
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    COMPONENT lingtu_runtime)

add_executable(lt_loop_verify loop_cli.cpp)
target_link_libraries(lt_loop_verify PRIVATE map_optimization)

include(CTest)
if(BUILD_TESTING)
  set(LINGTU_MAP_OPTIMIZATION_TESTS_DIR
      "${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/localization/cpp/map_optimization")
  add_executable(pgo_test "${LINGTU_MAP_OPTIMIZATION_TESTS_DIR}/pgo_test.cpp")
  target_link_libraries(pgo_test PRIVATE map_optimization)
  add_test(NAME pgo_core COMMAND pgo_test)
  add_executable(loop_information_test
    "${LINGTU_MAP_OPTIMIZATION_TESTS_DIR}/loop_information_test.cpp")
  target_link_libraries(loop_information_test PRIVATE map_optimization)
  add_test(NAME loop_information COMMAND loop_information_test)
  add_executable(constraint_assembly_test
    "${LINGTU_MAP_OPTIMIZATION_TESTS_DIR}/constraint_assembly_test.cpp")
  target_link_libraries(constraint_assembly_test PRIVATE map_optimization)
  add_dependencies(constraint_assembly_test lt_pgo)
  add_test(NAME constraint_assembly
           COMMAND constraint_assembly_test $<TARGET_FILE:lt_pgo>)
endif()
