# Endpoint-focused tests. Production endpoint targets remain under ../../endpoint.

link_libraries(lingtu_settings)

set(_ENDPOINT_DIR "${LINGTU_NAV_CPP_ROOT}/endpoint")
set(_LINGTU_ROOT "${LINGTU_NAV_CPP_ROOT}/../../..")
set(_NAV_COMMANDS_CPP_DIR "${LINGTU_NAV_CPP_ROOT}/client")
set(_NAV_TESTS_DIR "${LINGTU_NAV_TESTS_DIR}")
set(_NAV_ENDPOINT_TESTS_DIR "${_NAV_TESTS_DIR}/endpoint")
set(_EXPLORE_CPP_DIR "${LINGTU_SRC_ROOT}/explore/cpp")
set(_LINGTU_EXPLORE_CPP_DIR "${_EXPLORE_CPP_DIR}")
set(_NAV_CPP_DIR "${LINGTU_NAV_CPP_ROOT}")
set(_NAV_CORE_DIR "${LINGTU_NAV_CPP_ROOT}")
set(_NAV_KERNEL_DIR "${LINGTU_NAV_KERNEL_DIR}")
set(_OCTOPLANNER3D_RUNTIME_DIR
  "${LINGTU_NAV_CPP_ROOT}/planning/global/octoplanner")
set(_EP_DIRS
  "${_ENDPOINT_DIR}"
  "${_ENDPOINT_DIR}/nav"
  "${_EXPLORE_CPP_DIR}"
  "${LINGTU_SRC_ROOT}")

function(lingtu_add_endpoint_test_target target)
  cmake_parse_arguments(ARG "THREADS;ASSERTIONS" "" "SOURCES;INCLUDES;LIBS" ${ARGN})
  add_executable(${target} ${ARG_SOURCES})
  target_include_directories(${target} PRIVATE
    "${CMAKE_CURRENT_BINARY_DIR}"
    "${_ENDPOINT_DIR}"
    "${_NAV_CORE_DIR}"
    "${_NAV_KERNEL_DIR}/include"
    "${_LINGTU_ROOT}/src"
    ${_EP_DIRS}
    ${ARG_INCLUDES})
  set(_libs ${ARG_LIBS})
  if(ARG_THREADS)
    list(APPEND _libs Threads::Threads)
  endif()
  if(_libs)
    target_link_libraries(${target} PRIVATE ${_libs})
  endif()
  lingtu_endpoint_enable_warnings(${target})
  if(ARG_ASSERTIONS AND COMMAND lingtu_endpoint_enable_assertions)
    lingtu_endpoint_enable_assertions(${target})
  endif()
endfunction()

if(LINGTU_NAV_CPP_BUILD_TESTS)
  find_package(Threads REQUIRED)

  if(TARGET lingtu_inspection_core)
    set(_INSPECTION_CORE_LIBS lingtu_inspection_core)
    set(_INSPECTION_CORE_SOURCES "")
    set(_INSPECTION_STORE_SOURCES "")
  else()
    set(_INSPECTION_CORE_LIBS "")
    set(_INSPECTION_CORE_SOURCES "${LINGTU_SRC_ROOT}/nav/inspection/inspection.cpp")
    set(_INSPECTION_STORE_SOURCES "${LINGTU_SRC_ROOT}/nav/inspection/store.cpp")
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_endpoint_config.cpp")
    lingtu_add_endpoint_test_target(test_nav_endpoint_config
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_endpoint_config.cpp"
        "${_ENDPOINT_DIR}/nav/app/config/parse.cpp"
        "${_ENDPOINT_DIR}/nav/app/config/build.cpp"
      LIBS lingtu_nav_follower lingtu_nav_local_planner)
    add_test(NAME test_nav_endpoint_config COMMAND test_nav_endpoint_config)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_sensor_batch_merge.cpp")
    lingtu_add_endpoint_test_target(test_sensor_batch_merge
      SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/test_sensor_batch_merge.cpp")
    add_test(NAME test_sensor_batch_merge COMMAND test_sensor_batch_merge)
  endif()

  set(_CADENCE_DRIVER_DIR "${LINGTU_NAV_CPP_ROOT}/../../drivers/real/motion")
  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_control_cadence.cpp")
    lingtu_add_endpoint_test_target(test_control_cadence
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_control_cadence.cpp"
        "${_ENDPOINT_DIR}/nav/status/control_loop_health.cpp"
        "${_CADENCE_DRIVER_DIR}/core.cpp"
        "${_CADENCE_DRIVER_DIR}/command_freshness_gate.cpp"
      INCLUDES "${_CADENCE_DRIVER_DIR}")
    add_test(NAME test_control_cadence COMMAND test_control_cadence)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_global_plan_task.cpp")
    lingtu_add_endpoint_test_target(test_global_plan_task THREADS
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_global_plan_task.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/task.cpp")
    add_test(NAME test_global_plan_task COMMAND test_global_plan_task)
  endif()

  if(TARGET lingtu_nav_rolling_segment
      AND EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_rolling_map_segment_executor.cpp")
    lingtu_add_endpoint_test_target(test_rolling_map_segment_executor
      SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/test_rolling_map_segment_executor.cpp"
      LIBS lingtu_nav_rolling_segment)
    add_test(
      NAME test_rolling_map_segment_executor
      COMMAND test_rolling_map_segment_executor)
  endif()

  if(TARGET lingtu_nav_rolling_segment
      AND EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_rolling_segment_lifecycle.cpp")
    lingtu_add_endpoint_test_target(test_rolling_segment_lifecycle
      SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/test_rolling_segment_lifecycle.cpp"
      LIBS lingtu_nav_rolling_segment)
    add_test(
      NAME test_rolling_segment_lifecycle
      COMMAND test_rolling_segment_lifecycle)
  endif()

  if(TARGET lingtu_nav_rolling_segment
      AND EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_rolling_segment_effect_coordinator.cpp")
    lingtu_add_endpoint_test_target(test_rolling_segment_effect_coordinator
      SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/test_rolling_segment_effect_coordinator.cpp"
      LIBS lingtu_nav_rolling_segment)
    add_test(
      NAME test_rolling_segment_effect_coordinator
      COMMAND test_rolling_segment_effect_coordinator)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_fsm.cpp")
    lingtu_add_endpoint_test_target(test_nav_fsm
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_fsm.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/fsm.cpp")
    add_test(NAME test_nav_fsm COMMAND test_nav_fsm)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_goal_plan_controller.cpp")
    lingtu_add_endpoint_test_target(test_goal_plan_controller THREADS
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_goal_plan_controller.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/task.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/plan.cpp")
    add_test(NAME test_goal_plan_controller COMMAND test_goal_plan_controller)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_goal_replan_runtime_coordinator.cpp")
    lingtu_add_endpoint_test_target(test_goal_replan_runtime_coordinator THREADS
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_goal_replan_runtime_coordinator.cpp"
        "${_ENDPOINT_DIR}/nav/command/cancel.cpp"
        "${_ENDPOINT_DIR}/nav/command/ingress.cpp"
        "${_ENDPOINT_DIR}/nav/safety/stop.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/task.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/fsm.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/plan.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/runtime.cpp")
    add_test(
      NAME test_goal_replan_runtime_coordinator
      COMMAND test_goal_replan_runtime_coordinator)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_goal_runtime_frame.cpp")
    lingtu_add_endpoint_test_target(test_goal_runtime_frame THREADS
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_goal_runtime_frame.cpp"
        "${_ENDPOINT_DIR}/nav/command/cancel.cpp"
        "${_ENDPOINT_DIR}/nav/safety/stop.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/task.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/fsm.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/plan.cpp"
        "${_ENDPOINT_DIR}/nav/app/goal/runtime.cpp"
      INCLUDES "${_ENDPOINT_DIR}/nav/status")
    add_test(NAME test_goal_runtime_frame COMMAND test_goal_runtime_frame)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_command_ingress_controller.cpp")
    lingtu_add_endpoint_test_target(test_command_ingress_controller
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_command_ingress_controller.cpp"
        "${_ENDPOINT_DIR}/nav/command/ingress.cpp")
    add_test(NAME test_command_ingress_controller COMMAND test_command_ingress_controller)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_motion_stop_barrier.cpp")
    lingtu_add_endpoint_test_target(test_motion_stop_barrier
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_motion_stop_barrier.cpp"
        "${_ENDPOINT_DIR}/nav/safety/stop.cpp")
    add_test(NAME test_motion_stop_barrier COMMAND test_motion_stop_barrier)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_control_loop_health.cpp"
      AND EXISTS "${_ENDPOINT_DIR}/nav/status/control_loop_health.cpp")
    lingtu_add_endpoint_test_target(test_control_loop_health
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_control_loop_health.cpp"
        "${_ENDPOINT_DIR}/nav/status/control_loop_health.cpp"
      INCLUDES "${_ENDPOINT_DIR}/nav/status")
    add_test(
      NAME test_control_loop_health
      COMMAND test_control_loop_health)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_status_publisher.cpp")
    lingtu_add_endpoint_test_target(test_nav_status_publisher THREADS
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_status_publisher.cpp"
        "${_ENDPOINT_DIR}/nav/status/nav_status_publisher.cpp"
        "${_ENDPOINT_DIR}/nav/status/nav_status_writer.cpp"
        "${_ENDPOINT_DIR}/nav/status/status_snapshot_file_writer.cpp"
      INCLUDES "${_ENDPOINT_DIR}/nav/status"
      LIBS lingtu_nav_local_planner lingtu_nav_follower)
    add_test(NAME test_nav_status_publisher COMMAND test_nav_status_publisher)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_navigation_state.cpp"
      AND EXISTS "${_ENDPOINT_DIR}/nav/status/navigation_state.cpp")
    lingtu_add_endpoint_test_target(test_navigation_state
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_navigation_state.cpp"
        "${_ENDPOINT_DIR}/nav/status/navigation_state.cpp")
    add_test(NAME test_navigation_state COMMAND test_navigation_state)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_commands.cpp"
      AND EXISTS "${_ENDPOINT_DIR}/nav/app/inspection/commands.cpp")
    lingtu_add_endpoint_test_target(test_inspection_command_coordinator
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_commands.cpp"
        "${_ENDPOINT_DIR}/nav/app/inspection/commands.cpp"
        ${_INSPECTION_CORE_SOURCES}
      INCLUDES
        "${LINGTU_NAV_INCLUDE_DIR}"
        "${_ENDPOINT_DIR}/nav/app/inspection"
      LIBS ${_INSPECTION_CORE_LIBS})
    add_test(
      NAME test_inspection_command_coordinator
      COMMAND test_inspection_command_coordinator)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_inspection_task_event_outbox.cpp")
    lingtu_add_endpoint_test_target(test_inspection_task_event_outbox ASSERTIONS
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_inspection_task_event_outbox.cpp"
        ${_INSPECTION_CORE_SOURCES}
      INCLUDES "${_ENDPOINT_DIR}/nav/app/inspection"
      LIBS ${_INSPECTION_CORE_LIBS})
    add_test(
      NAME test_inspection_task_event_outbox
      COMMAND test_inspection_task_event_outbox)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_runtime.cpp"
      AND EXISTS "${_ENDPOINT_DIR}/nav/app/inspection/runtime.cpp")
    lingtu_add_endpoint_test_target(test_inspection_runtime_controller
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_runtime.cpp"
        "${_ENDPOINT_DIR}/nav/app/inspection/runtime.cpp"
        ${_INSPECTION_CORE_SOURCES}
      INCLUDES "${_ENDPOINT_DIR}/nav/app/inspection"
      LIBS ${_INSPECTION_CORE_LIBS})
    add_test(
      NAME test_inspection_runtime_controller
      COMMAND test_inspection_runtime_controller)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_inspection_status_file_writer.cpp")
    lingtu_add_endpoint_test_target(test_inspection_status_file_writer THREADS
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_inspection_status_file_writer.cpp"
        "${_ENDPOINT_DIR}/nav/status/inspection_status_file_writer.cpp"
        "${_ENDPOINT_DIR}/nav/status/status_snapshot_file_writer.cpp"
        ${_INSPECTION_CORE_SOURCES}
        ${_INSPECTION_STORE_SOURCES}
      INCLUDES "${_ENDPOINT_DIR}/nav/status"
      LIBS ${_INSPECTION_CORE_LIBS})
    add_test(
      NAME test_inspection_status_file_writer
      COMMAND test_inspection_status_file_writer)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_teleop_safety.cpp")
    lingtu_add_endpoint_test_target(test_teleop_safety
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_teleop_safety.cpp"
        "${_ENDPOINT_DIR}/nav/safety/command.cpp"
      INCLUDES "${LINGTU_NAV_INCLUDE_DIR}"
      LIBS lingtu_nav_navigation)
    add_test(NAME test_teleop_safety COMMAND test_teleop_safety)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_teleop_tick_controller.cpp")
    lingtu_add_endpoint_test_target(test_teleop_tick_controller
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_teleop_tick_controller.cpp"
        "${_ENDPOINT_DIR}/nav/control/teleop.cpp"
        "${_ENDPOINT_DIR}/nav/control/diagnostics.cpp"
        "${_ENDPOINT_DIR}/nav/control/final.cpp"
        "${_ENDPOINT_DIR}/nav/control/authority.cpp"
        "${_ENDPOINT_DIR}/nav/input/planner.cpp"
        "${_ENDPOINT_DIR}/nav/input/obstacle.cpp"
        "${_ENDPOINT_DIR}/nav/safety/command.cpp"
      INCLUDES "${_ENDPOINT_DIR}/nav/status" "${_LINGTU_EXPLORE_CPP_DIR}"
      LIBS lingtu_nav_navigation lingtu_nav_velocity_smoother)
    add_test(NAME test_teleop_tick_controller COMMAND test_teleop_tick_controller)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_autonomy_tick_controller.cpp")
    lingtu_add_endpoint_test_target(test_autonomy_tick_controller
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_autonomy_tick_controller.cpp"
        "${_ENDPOINT_DIR}/nav/input/gate.cpp"
        "${_ENDPOINT_DIR}/nav/status/nav_status_writer.cpp"
        "${_ENDPOINT_DIR}/nav/status/status_snapshot_file_writer.cpp"
        "${_ENDPOINT_DIR}/nav/control/autonomy.cpp"
        "${_ENDPOINT_DIR}/nav/control/diagnostics.cpp"
        "${_ENDPOINT_DIR}/nav/control/final.cpp"
        "${_ENDPOINT_DIR}/nav/control/authority.cpp"
        "${_ENDPOINT_DIR}/nav/input/planner.cpp"
        "${_ENDPOINT_DIR}/nav/input/obstacle.cpp"
        "${_ENDPOINT_DIR}/nav/safety/command.cpp"
      INCLUDES "${_ENDPOINT_DIR}/nav/status"
      LIBS lingtu_nav_navigation lingtu_nav_velocity_smoother)
    add_test(NAME test_autonomy_tick_controller COMMAND test_autonomy_tick_controller)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_operator_motion_authority.cpp")
    lingtu_add_endpoint_test_target(test_operator_motion_authority
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_operator_motion_authority.cpp"
        "${_ENDPOINT_DIR}/nav/control/authority.cpp"
        "${_ENDPOINT_DIR}/nav/control/operator.cpp"
      INCLUDES "${LINGTU_NAV_INCLUDE_DIR}")
    add_test(NAME test_operator_motion_authority COMMAND test_operator_motion_authority)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_operator_motion_output_evidence.cpp")
    lingtu_add_endpoint_test_target(test_operator_motion_output_evidence
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_operator_motion_output_evidence.cpp"
        "${_ENDPOINT_DIR}/nav/control/operator.cpp"
      INCLUDES "${LINGTU_NAV_INCLUDE_DIR}")
    add_test(
      NAME test_operator_motion_output_evidence
      COMMAND test_operator_motion_output_evidence)
  endif()
endif()

if(LINGTU_NAV_CPP_BUILD_TESTS AND NOT LINGTU_NAV_CPP_BUILD_ENDPOINT)
  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_latest_slow_terrain_worker.cpp")
    lingtu_add_endpoint_test_target(test_latest_slow_terrain_worker THREADS
      SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/test_latest_slow_terrain_worker.cpp"
      INCLUDES "${LINGTU_SRC_ROOT}/maps/include")
    add_test(NAME test_latest_slow_terrain_worker COMMAND test_latest_slow_terrain_worker)
  endif()

  if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_motion_layer.cpp")
    lingtu_add_endpoint_test_target(test_motion_layer_portable
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_motion_layer.cpp"
        "${_ENDPOINT_DIR}/nav/input/obstacle.cpp"
      INCLUDES "${LINGTU_NAV_INCLUDE_DIR}")
    add_test(NAME test_motion_layer_portable COMMAND test_motion_layer_portable)
  endif()
endif()

if(LINGTU_NAV_CPP_BUILD_ENDPOINT)
  find_package(CycloneDDS REQUIRED)
  if(WIN32)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
  endif()

  if(LINGTU_NAV_CPP_BUILD_TESTS)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(
      NAME test_task_speed_endpoint
      COMMAND "${CMAKE_COMMAND}" -E env "PYTHONPATH=${_LINGTU_ROOT}/src"
        "${Python3_EXECUTABLE}" "${_NAV_TESTS_DIR}/test_task_speed_endpoint.py"
        --endpoint "$<TARGET_FILE:navd>"
        --client "$<TARGET_FILE:lingtu_nav_client>")
    set_tests_properties(test_task_speed_endpoint PROPERTIES TIMEOUT 45)

    if(TARGET octoplanner3d_runtime)
      lingtu_add_endpoint_test_target(test_semantic_view_query THREADS
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_semantic_view_query.cpp"
          "${_ENDPOINT_DIR}/nav/dds/runtime.cpp"
          "${_ENDPOINT_DIR}/nav/dds/codec.cpp"
          "${_ENDPOINT_DIR}/nav/dds/frame.cpp"
          "${_ENDPOINT_DIR}/nav/command/goal.cpp"
          "${_ENDPOINT_DIR}/nav/input/frame.cpp"
          "${_ENDPOINT_DIR}/nav/app/semantic/view_query.cpp"
          "${_ENDPOINT_DIR}/nav/input/active/octomap.cpp"
          "${_ENDPOINT_DIR}/nav/input/active/declared.cpp"
          "${_EXPLORE_CPP_DIR}/semantic_views.cpp"
          "${_EXPLORE_CPP_DIR}/frontier.cpp"
          "${_EXPLORE_CPP_DIR}/keypose_graph.cpp"
          "${_EXPLORE_CPP_DIR}/tare_policy.cpp"
        LIBS
          octoplanner3d_runtime octoplanner3d_global_planner
          lingtu_nav_local_planner lingtu_inspection_core lingtu_dds_messages lingtu_maps
          CycloneDDS::ddsc lingtu_dds_contracts)
      add_test(NAME test_semantic_view_query COMMAND test_semantic_view_query)
      if(WIN32)
        set_tests_properties(test_semantic_view_query PROPERTIES
          ENVIRONMENT "LINGTU_HOST_BOOT_ID=windows-ctest-host")
      endif()
    endif()

    lingtu_add_endpoint_test_target(test_nav_client THREADS
      SOURCES
        "${_NAV_TESTS_DIR}/test_client.cpp"
        "${_ENDPOINT_DIR}/nav/command/ingress.cpp"
      INCLUDES "${_NAV_COMMANDS_CPP_DIR}"
      LIBS lingtu_nav_client lingtu_dds_messages CycloneDDS::ddsc lingtu_dds_contracts)
    set(_NAV_CLIENT_TEST_CASES
      command_roundtrip domain_contract goal_status path_telemetry plan_preview
      map_scene exploration_commands exploration_events inspection_commands
      operator_identity operator_receipts operator_status external_bridge
      estop_bypass ack_replay source_stamp clock_anchor delayed_clock_ack
      concurrent_clients clock_rollback)
    foreach(_NAV_CLIENT_TEST_CASE IN LISTS _NAV_CLIENT_TEST_CASES)
      if(_NAV_CLIENT_TEST_CASE STREQUAL "command_roundtrip")
        set(_NAV_CLIENT_TEST_NAME test_nav_client)
      else()
        set(_NAV_CLIENT_TEST_NAME "test_nav_client_${_NAV_CLIENT_TEST_CASE}")
      endif()
      add_test(
        NAME "${_NAV_CLIENT_TEST_NAME}"
        COMMAND test_nav_client --case "${_NAV_CLIENT_TEST_CASE}")
      set_tests_properties("${_NAV_CLIENT_TEST_NAME}" PROPERTIES TIMEOUT 10)
    endforeach()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_motion_layer_basics.cpp")
      lingtu_add_endpoint_test_target(test_motion_layer_basics
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_motion_layer_basics.cpp"
          "${_ENDPOINT_DIR}/nav/input/obstacle.cpp")
      add_test(NAME test_motion_layer_basics COMMAND test_motion_layer_basics)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_motion_layer.cpp")
      lingtu_add_endpoint_test_target(test_motion_layer
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_motion_layer.cpp"
          "${_ENDPOINT_DIR}/nav/input/obstacle.cpp")
      add_test(NAME test_motion_layer COMMAND test_motion_layer)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_endpoint_messages.cpp")
      lingtu_add_endpoint_test_target(test_nav_endpoint_messages THREADS
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_endpoint_messages.cpp"
          "${_ENDPOINT_DIR}/nav/dds/codec.cpp"
          "${_ENDPOINT_DIR}/nav/command/goal.cpp"
          "${_ENDPOINT_DIR}/nav/dds/frame.cpp"
          "${_ENDPOINT_DIR}/nav/input/frame.cpp"
          "${_ENDPOINT_DIR}/nav/input/planner.cpp"
          "${_ENDPOINT_DIR}/nav/input/obstacle.cpp"
          "${_ENDPOINT_DIR}/nav/safety/command.cpp"
        LIBS lingtu_nav_local_planner lingtu_dds_messages CycloneDDS::ddsc)
      add_test(NAME test_nav_endpoint_messages COMMAND test_nav_endpoint_messages)
    endif()

    set(_DDS_RUNTIME_SOURCES
      "${_ENDPOINT_DIR}/nav/dds/runtime.cpp"
      "${_ENDPOINT_DIR}/nav/dds/codec.cpp"
      "${_ENDPOINT_DIR}/nav/dds/frame.cpp"
      "${_ENDPOINT_DIR}/nav/command/goal.cpp"
      "${_ENDPOINT_DIR}/nav/input/frame.cpp")
    set(_DDS_TEST_LIBS
      lingtu_inspection_core lingtu_nav_local_planner lingtu_dds_messages
      CycloneDDS::ddsc lingtu_dds_contracts)

    foreach(_dds_test IN ITEMS
        test_final_velocity_writer
        test_inspection_evidence_dds
        test_navigation_goal_status_dds
        test_simulation_clock_dds
        test_operator_motion_dds)
      if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/${_dds_test}.cpp")
        lingtu_add_endpoint_test_target(${_dds_test} THREADS
          SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/${_dds_test}.cpp" ${_DDS_RUNTIME_SOURCES}
          LIBS ${_DDS_TEST_LIBS})
        add_test(NAME ${_dds_test} COMMAND ${_dds_test})
        if(WIN32)
          set_tests_properties(${_dds_test} PROPERTIES
            ENVIRONMENT "LINGTU_HOST_BOOT_ID=windows-ctest-host")
        endif()
      endif()
    endforeach()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_inspection_evidence_bridge.cpp")
      lingtu_add_endpoint_test_target(test_inspection_evidence_bridge THREADS
        SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/test_inspection_evidence_bridge.cpp"
        LIBS lingtu_inspection_evidence_bridge lingtu_dds_messages CycloneDDS::ddsc
             lingtu_dds_contracts)
      add_test(
        NAME test_inspection_evidence_bridge
        COMMAND test_inspection_evidence_bridge)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_input_gate.cpp")
      lingtu_add_endpoint_test_target(test_input_gate
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_input_gate.cpp"
          "${_ENDPOINT_DIR}/nav/input/gate.cpp")
      add_test(NAME test_input_gate COMMAND test_input_gate)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_geofence.cpp")
      lingtu_add_endpoint_test_target(test_geofence
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_geofence.cpp"
          "${_ENDPOINT_DIR}/nav/safety/geofence.cpp")
      add_test(NAME test_geofence COMMAND test_geofence)
    endif()

    lingtu_add_endpoint_test_target(test_local_map_worker THREADS
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_local_map_worker.cpp"
        "${_ENDPOINT_DIR}/nav/input/pose.cpp"
        "${_ENDPOINT_DIR}/nav/input/map.cpp"
        "${_ENDPOINT_DIR}/nav/input/local_map_worker.cpp"
        "${_ENDPOINT_DIR}/nav/input/motion_worker.cpp"
        "${_ENDPOINT_DIR}/nav/input/health.cpp"
        "${_ENDPOINT_DIR}/nav/input/frame.cpp"
        "${_ENDPOINT_DIR}/nav/input/gate.cpp"
        "${_ENDPOINT_DIR}/nav/input/obstacle.cpp"
      LIBS lingtu_nav_core lingtu_nav_local_planner lingtu_nav_body lingtu_settings)
    add_test(NAME test_local_map_worker COMMAND test_local_map_worker)

    lingtu_add_endpoint_test_target(test_motion_worker THREADS
      SOURCES
        "${_NAV_ENDPOINT_TESTS_DIR}/test_motion_worker.cpp"
        "${_ENDPOINT_DIR}/nav/input/motion_worker.cpp"
        "${_ENDPOINT_DIR}/nav/input/obstacle.cpp"
      LIBS lingtu_nav_body)
    add_test(NAME test_motion_worker COMMAND test_motion_worker)

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_input_projector.cpp")
      lingtu_add_endpoint_test_target(test_input_projector THREADS
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_input_projector.cpp"
          "${_ENDPOINT_DIR}/nav/input/pose.cpp"
          "${_ENDPOINT_DIR}/nav/input/map.cpp"
          "${_ENDPOINT_DIR}/nav/input/local_map_worker.cpp"
          "${_ENDPOINT_DIR}/nav/input/motion_worker.cpp"
          "${_ENDPOINT_DIR}/nav/input/health.cpp"
          "${_ENDPOINT_DIR}/nav/dds/codec.cpp"
          "${_ENDPOINT_DIR}/nav/command/goal.cpp"
          "${_ENDPOINT_DIR}/nav/dds/frame.cpp"
          "${_ENDPOINT_DIR}/nav/input/frame.cpp"
          "${_ENDPOINT_DIR}/nav/input/planner.cpp"
          "${_ENDPOINT_DIR}/nav/input/gate.cpp"
          "${_ENDPOINT_DIR}/nav/input/obstacle.cpp"
          "${_ENDPOINT_DIR}/nav/safety/stop.cpp"
          "${_ENDPOINT_DIR}/nav/status/nav_status_writer.cpp"
          "${_ENDPOINT_DIR}/nav/status/status_snapshot_file_writer.cpp"
        LIBS lingtu_nav_core lingtu_nav_local_planner lingtu_dds_messages CycloneDDS::ddsc)
      add_test(NAME test_input_projector COMMAND test_input_projector)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_command_ack_journal.cpp")
      lingtu_add_endpoint_test_target(test_command_ack_journal
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_command_ack_journal.cpp"
          "${_ENDPOINT_DIR}/nav/command/ingress.cpp")
      add_test(NAME test_command_ack_journal COMMAND test_command_ack_journal)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_control_authority.cpp")
      lingtu_add_endpoint_test_target(test_control_authority
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_control_authority.cpp"
          "${_ENDPOINT_DIR}/nav/control/authority.cpp"
          "${_ENDPOINT_DIR}/nav/safety/stop.cpp")
      add_test(NAME test_control_authority COMMAND test_control_authority)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_status_debug_sampling.cpp")
      lingtu_add_endpoint_test_target(test_nav_status_debug_sampling
        SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/test_nav_status_debug_sampling.cpp")
      add_test(NAME test_nav_status_debug_sampling COMMAND test_nav_status_debug_sampling)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_status_snapshot_file_writer.cpp")
      lingtu_add_endpoint_test_target(test_status_snapshot_file_writer THREADS
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_status_snapshot_file_writer.cpp"
          "${_ENDPOINT_DIR}/nav/status/status_snapshot_file_writer.cpp")
      add_test(NAME test_status_snapshot_file_writer COMMAND test_status_snapshot_file_writer)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_dds_drain_policy.cpp")
      lingtu_add_endpoint_test_target(test_dds_drain_policy
        SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/test_dds_drain_policy.cpp")
      add_test(NAME test_dds_drain_policy COMMAND test_dds_drain_policy)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_active_octomap_gate.cpp")
      lingtu_add_endpoint_test_target(test_active_octomap_gate
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_active_octomap_gate.cpp"
          "${_ENDPOINT_DIR}/nav/input/active/octomap.cpp"
          "${_ENDPOINT_DIR}/nav/input/active/declared.cpp"
        INCLUDES "${_OCTOPLANNER3D_RUNTIME_DIR}"
        LIBS lingtu_maps octoplanner3d_runtime octoplanner3d_global_planner)
      add_test(NAME test_active_octomap_gate COMMAND test_active_octomap_gate)
    endif()

    if(TARGET lingtu_maps)
      lingtu_add_endpoint_test_target(test_live_obstacle_braking
        SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/test_live_obstacle_braking.cpp"
        LIBS lingtu_maps lingtu_nav_local_planner)
      add_test(NAME test_live_obstacle_braking COMMAND test_live_obstacle_braking)
    endif()

    if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_active_occupancy_gate.cpp")
      lingtu_add_endpoint_test_target(test_active_occupancy_gate
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_active_occupancy_gate.cpp"
          "${_ENDPOINT_DIR}/nav/input/active/occupancy.cpp"
          "${_ENDPOINT_DIR}/nav/input/active/declared.cpp"
        LIBS lingtu_maps)
      add_test(NAME test_active_occupancy_gate COMMAND test_active_occupancy_gate)
    endif()

    foreach(_header_only_test IN ITEMS
        test_pose_buffer
        test_grid_inflation
        test_point_cloud_layout)
      if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/${_header_only_test}.cpp")
        lingtu_add_endpoint_test_target(${_header_only_test}
          SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/${_header_only_test}.cpp")
        add_test(NAME ${_header_only_test} COMMAND ${_header_only_test})
      endif()
    endforeach()

    foreach(_frame_test IN ITEMS
        test_transform_buffer
        test_traversability_geometry)
      if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/${_frame_test}.cpp")
        lingtu_add_endpoint_test_target(${_frame_test}
          SOURCES
            "${_NAV_ENDPOINT_TESTS_DIR}/${_frame_test}.cpp"
            "${_ENDPOINT_DIR}/nav/dds/frame.cpp"
            "${_ENDPOINT_DIR}/nav/input/frame.cpp"
          INCLUDES "${_LINGTU_ROOT}/src/maps/include"
          LIBS lingtu_dds_messages)
        add_test(NAME ${_frame_test} COMMAND ${_frame_test})
      endif()
    endforeach()

    foreach(_map_header_test IN ITEMS
        test_observed_free_cache
        test_safety_grid_probe)
      if(EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/${_map_header_test}.cpp")
        lingtu_add_endpoint_test_target(${_map_header_test}
          SOURCES "${_NAV_ENDPOINT_TESTS_DIR}/${_map_header_test}.cpp"
          INCLUDES "${_LINGTU_ROOT}/src/maps/include")
        add_test(NAME ${_map_header_test} COMMAND ${_map_header_test})
      endif()
    endforeach()

    find_package(GTest CONFIG QUIET)
    if(TARGET GTest::gtest_main AND EXISTS "${_NAV_ENDPOINT_TESTS_DIR}/test_assisted_teleop.cpp")
      lingtu_add_endpoint_test_target(test_assisted_teleop
        SOURCES
          "${_NAV_ENDPOINT_TESTS_DIR}/test_assisted_teleop.cpp"
          "${_ENDPOINT_DIR}/nav/control/authority.cpp"
        INCLUDES "${LINGTU_NAV_INCLUDE_DIR}"
        LIBS lingtu_nav_navigation GTest::gtest_main)
      add_test(NAME test_assisted_teleop COMMAND test_assisted_teleop)
    endif()
  endif()
endif()
