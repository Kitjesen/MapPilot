get_filename_component(LINGTU_REPO_ROOT
  "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
set(_EXPLORE_SRC "${LINGTU_REPO_ROOT}/src/explore/cpp")
include("${LINGTU_REPO_ROOT}/scripts/build/cmake/settings.cmake")
include("${_EXPLORE_SRC}/ExploreCoreRust.cmake")

function(lingtu_add_explore_test target)
  target_link_libraries(${target} PRIVATE lingtu_settings lingtu_explore_core_rs)
  target_compile_features(${target} PRIVATE cxx_std_17)
  target_compile_options(${target} PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /UNDEBUG>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -UNDEBUG>)
  add_test(NAME ${target} COMMAND ${target})
endfunction()

if(TARGET lingtu_explore_core)
  add_executable(test_tare_policy test_tare_policy.cpp)
  target_link_libraries(test_tare_policy PRIVATE lingtu_explore_core)
elseif(DEFINED LINGTU_NAV_CPP_ROOT)
  add_executable(test_tare_policy
    test_tare_policy.cpp
    "${_EXPLORE_SRC}/frontier.cpp"
    "${_EXPLORE_SRC}/keypose_graph.cpp"
    "${_EXPLORE_SRC}/tare_policy.cpp")
  target_include_directories(test_tare_policy PRIVATE "${_EXPLORE_SRC}")
endif()
if(TARGET test_tare_policy)
  lingtu_add_explore_test(test_tare_policy)
endif()

if(TARGET lingtu_explore_core)
  add_executable(test_semantic_views test_semantic_views.cpp)
  target_link_libraries(test_semantic_views PRIVATE lingtu_explore_core)
elseif(DEFINED LINGTU_NAV_CPP_ROOT)
  add_executable(test_semantic_views
    test_semantic_views.cpp
    "${_EXPLORE_SRC}/semantic_views.cpp"
    "${_EXPLORE_SRC}/frontier.cpp"
    "${_EXPLORE_SRC}/keypose_graph.cpp"
    "${_EXPLORE_SRC}/tare_policy.cpp")
  target_include_directories(test_semantic_views PRIVATE "${_EXPLORE_SRC}")
endif()
if(TARGET test_semantic_views)
  lingtu_add_explore_test(test_semantic_views)
endif()
