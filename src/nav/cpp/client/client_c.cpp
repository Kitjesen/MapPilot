#include "client_c.h"

#include <algorithm>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "client.hpp"

namespace {

struct Handle {
  explicit Handle(int domain_id)
      : client(std::make_unique<lingtu::nav::commands::Client>(domain_id)) {}

  std::unique_ptr<lingtu::nav::commands::Client> client;
  std::mutex path_mutex;
  std::optional<lingtu::nav::commands::PathSnapshot> global_path_staging;
  std::optional<lingtu::nav::commands::PathSnapshot> local_path_staging;
  std::mutex plan_mutex;
  struct StagedPlan {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double acceptance_radius_m{0.0};
    lingtu::nav::commands::PlanResult result;
  };
  std::unordered_map<std::string, StagedPlan> plan_staging;
  std::mutex traversability_mutex;
  std::optional<lingtu::nav::commands::TraversabilityGridSnapshot> traversability_staging;
  std::mutex map_scene_mutex;
  std::optional<lingtu::nav::commands::MapSceneSnapshot> map_scene_staging;
  std::uint64_t map_scene_consumer_buffer_retries{0U};
};

// C ABI calls can execute concurrently on one handle. Keep the error paired
// with the calling thread so a successful command cannot erase another
// command's failure before ctypes reads it.
thread_local std::string thread_error;

Handle* asHandle(lingtu_nav_client_handle handle) {
  return static_cast<Handle*>(handle);
}

int fail(const char* message) {
  thread_error = message;
  return -1;
}

template <typename Operation>
int invoke(lingtu_nav_client_handle raw_handle, Operation&& operation) {
  Handle* handle = asHandle(raw_handle);
  if (handle == nullptr || handle->client == nullptr) {
    return fail("navigation client handle is null");
  }
  try {
    operation(*handle->client);
    thread_error.clear();
    return 0;
  } catch (const std::exception& exc) {
    return fail(exc.what());
  } catch (...) {
    return fail("unknown native navigation command failure");
  }
}

template <typename Operation>
int invokeRead(lingtu_nav_client_handle raw_handle, void* output, const char* label,
               Operation&& operation) {
  Handle* handle = asHandle(raw_handle);
  if (handle == nullptr || handle->client == nullptr || output == nullptr) {
    thread_error = std::string(label) + " received a null argument";
    return -1;
  }
  try {
    const int status = operation(*handle);
    if (status >= 0) {
      thread_error.clear();
    }
    return status;
  } catch (const std::exception& exc) {
    return fail(exc.what());
  } catch (...) {
    thread_error = std::string("unknown ") + label + " failure";
    return -1;
  }
}

template <std::size_t N>
void copyString(char (&target)[N], const std::string& source) {
  static_assert(N > 0U);
  const std::size_t count = std::min(source.size(), N - 1U);
  std::memcpy(target, source.data(), count);
  target[count] = '\0';
}

const char* orDefault(const char* value, const char* fallback = "") {
  return value == nullptr ? fallback : value;
}

void copySlamCommandResponse(
    lingtu_nav_slam_command_response* target,
    const lingtu::nav::commands::SlamCommandResponse& source) {
  std::memset(target, 0, sizeof(*target));
  target->success = source.success ? 1 : 0;
  target->map_loaded = source.map_loaded ? 1 : 0;
  copyString(target->request_id, source.request_id);
  copyString(target->action, source.action);
  copyString(target->engine, source.engine);
  copyString(target->state, source.state);
  copyString(target->message, source.message);
  target->quality = source.quality;
}

void copyNavigationReceipt(
    lingtu_nav_navigation_command_receipt* target,
    const lingtu::nav::commands::NavigationCommandReceipt& source) {
  std::memset(target, 0, sizeof(*target));
  copyString(target->task_id, source.task_id);
  copyString(target->request_id, source.request_id);
  target->accepted = source.accepted ? 1 : 0;
  target->kind = source.kind;
  copyString(target->reason, source.reason);
  target->endpoint_timestamp_s = source.endpoint_timestamp_s;
}

template <typename Method>
int invokeReasonReceipt(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    const char* default_reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt,
    Method method) {
  if (receipt == nullptr) {
    return fail("navigation command receipt output is null");
  }
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        (client.navigation().*method)(
            orDefault(reason, default_reason),
            timeout_ms,
            orDefault(request_id)));
  });
}

void copyPlanResult(
    lingtu_nav_plan_result* target,
    const lingtu::nav::commands::PlanResult& source) {
  std::memset(target, 0, sizeof(*target));
  target->timestamp_s = source.timestamp_s;
  copyString(target->frame_id, source.frame_id);
  copyString(target->request_id, source.request_id);
  target->feasible = source.feasible ? 1 : 0;
  target->start_valid = source.start_valid ? 1 : 0;
  copyString(target->reason, source.reason);
  target->elapsed_ms = source.elapsed_ms;
  copyString(target->planner, source.planner);
  target->start = {source.start.x, source.start.y, source.start.z};
  target->goal = {source.goal.x, source.goal.y, source.goal.z};
  target->point_count = static_cast<unsigned long long>(source.path.size());
}

void copySemanticViewResult(
    lingtu_nav_semantic_view_result* target,
    const lingtu::nav::commands::SemanticViewResult& source) {
  std::memset(target, 0, sizeof(*target));
  target->timestamp_s = source.timestamp_s;
  copyString(target->frame_id, source.frame_id);
  copyString(target->request_id, source.request_id);
  copyString(target->boot_id, source.boot_id);
  copyString(target->map_id, source.map_id);
  target->map_content_epoch = source.map_content_epoch;
  target->frame_epoch = source.frame_epoch;
  target->reference_z = source.reference_z;
  target->available = source.available ? 1 : 0;
  target->geometry_exhausted = source.geometry_exhausted ? 1 : 0;
  copyString(target->reason, source.reason);
  target->candidate_count = static_cast<std::uint32_t>(source.candidates.size());
  for (std::size_t index = 0U; index < source.candidates.size(); ++index) {
    const auto& candidate = source.candidates[index];
    target->candidates[index] = {
        candidate.position.x, candidate.position.y, candidate.position.z,
        candidate.yaw, candidate.score, candidate.route_cost_m,
        candidate.visible_cells};
  }
}

void copyOperatorMotionReceipt(
    lingtu_nav_operator_motion_receipt* target,
    const lingtu::nav::commands::OperatorMotionCommandReceipt& source) {
  std::memset(target, 0, sizeof(*target));
  target->accepted = source.accepted ? 1 : 0;
  target->action = source.action;
  copyString(target->request_id, source.request_id);
  copyString(target->source_id, source.source_id);
  target->source_epoch = source.source_epoch;
  target->source_sequence = source.source_sequence;
  target->accepted_sequence = source.accepted_sequence;
  target->final_output_sequence = source.final_output_sequence;
  target->endpoint_timestamp_s = source.endpoint_timestamp_s;
  copyString(target->reason, source.reason);
}

void copyGoalStatus(
    lingtu_nav_navigation_goal_status* target,
    const lingtu::nav::commands::NavigationGoalStatusSnapshot& source) {
  std::memset(target, 0, sizeof(*target));
  target->timestamp_s = source.timestamp_s;
  copyString(target->frame_id, source.frame_id);
  copyString(target->boot_id, source.boot_id);
  target->sequence = source.sequence;
  copyString(target->task_id, source.task_id);
  copyString(target->request_id, source.request_id);
  target->state = source.state;
  target->goal_epoch = source.goal_epoch;
  copyString(target->reason, source.reason);
}

void copyInspectionTaskEvent(
    lingtu_nav_inspection_task_event* target,
    const lingtu::nav::commands::InspectionTaskEventSnapshot& source) {
  std::memset(target, 0, sizeof(*target));
  target->timestamp_s = source.timestamp_s;
  copyString(target->frame_id, source.frame_id);
  copyString(target->boot_id, source.boot_id);
  target->event_sequence = source.event_sequence;
  target->kind = source.kind;
  copyString(target->task_id, source.task_id);
  copyString(target->request_id, source.request_id);
  target->state = source.state;
  copyString(target->map_id, source.map_id);
  target->map_content_epoch = source.map_content_epoch;
  copyString(target->route_id, source.route_id);
  target->route_revision = source.route_revision;
  target->point_index = source.point_index;
  target->point_count = source.point_count;
  target->loop_index = source.loop_index;
  target->retry_count = source.retry_count;
  copyString(target->action, source.action);
  copyString(target->action_request_id, source.action_request_id);
  copyString(target->evidence_id, source.evidence_id);
  copyString(target->reason, source.reason);
}

void copyExplorationReceipt(
    lingtu_nav_exploration_command_receipt* target,
    const lingtu::nav::commands::ExplorationCommandReceipt& source) {
  std::memset(target, 0, sizeof(*target));
  target->accepted = source.accepted ? 1 : 0;
  copyString(target->request_id, source.request_id);
  copyString(target->exploration_run_id, source.exploration_run_id);
  copyString(target->reason, source.reason);
  target->duplicate = source.duplicate ? 1 : 0;
}

void copyExplorationRunEvent(
    lingtu_nav_exploration_run_event* target,
    const lingtu::nav::commands::ExplorationRunEventSnapshot& source) {
  std::memset(target, 0, sizeof(*target));
  target->timestamp_s = source.timestamp_s;
  copyString(target->frame_id, source.frame_id);
  copyString(target->boot_id, source.boot_id);
  target->event_sequence = source.event_sequence;
  target->kind = source.kind;
  copyString(target->exploration_run_id, source.exploration_run_id);
  copyString(target->start_request_id, source.start_request_id);
  copyString(target->command_request_id, source.command_request_id);
  copyString(target->product_session_id, source.product_session_id);
  target->state = source.state;
  copyString(target->route, source.route);
  copyString(target->map_id, source.map_id);
  target->map_content_epoch = source.map_content_epoch;
  copyString(target->reason, source.reason);
  target->motion_stop_confirmed = source.motion_stop_confirmed ? 1 : 0;
  copyString(target->motion_stop_reason, source.motion_stop_reason);
}

enum class PathKind {
  Global,
  Local,
};

int takePath(
    lingtu_nav_client_handle raw_handle,
    lingtu_nav_path_header* header,
    lingtu_nav_path_point* points,
    unsigned long long point_capacity,
    PathKind kind) {
  if (point_capacity > 0U && points == nullptr) {
    return fail("navigation path take received a null point buffer");
  }
  return invokeRead(raw_handle, header, "navigation path take", [&](Handle& handle) {
    std::lock_guard<std::mutex> lock(handle.path_mutex);
    auto& staging = kind == PathKind::Global
        ? handle.global_path_staging
        : handle.local_path_staging;
    if (!staging.has_value()) {
      lingtu::nav::commands::PathSnapshot snapshot;
      const bool available = kind == PathKind::Global
          ? handle.client->takeGlobalPath(&snapshot)
          : handle.client->takeLocalPath(&snapshot);
      if (!available) {
        std::memset(header, 0, sizeof(*header));
        return 0;
      }
      staging = std::move(snapshot);
    }

    std::memset(header, 0, sizeof(*header));
    header->timestamp_s = staging->timestamp_s;
    copyString(header->frame_id, staging->frame_id);
    header->receive_sequence = staging->receive_sequence;
    header->point_count = static_cast<unsigned long long>(staging->points.size());
    if (header->point_count > point_capacity) {
      return 2;
    }
    for (std::size_t i = 0U; i < staging->points.size(); ++i) {
      points[i] = {staging->points[i].x, staging->points[i].y, staging->points[i].z};
    }
    staging.reset();
    return 1;
  });
}

void copyMapSceneGridHeader(
    lingtu_nav_map_scene_grid_header* target,
    const lingtu::nav::commands::MapSceneGridSnapshot& source) {
  std::memset(target, 0, sizeof(*target));
  target->width = source.width;
  target->height = source.height;
  target->resolution = source.resolution;
  target->origin_x = source.origin_x;
  target->origin_y = source.origin_y;
  target->origin_z = source.origin_z;
  target->origin_qx = source.origin_qx;
  target->origin_qy = source.origin_qy;
  target->origin_qz = source.origin_qz;
  target->origin_qw = source.origin_qw;
  target->cell_count = static_cast<unsigned long long>(source.cells.size());
}

void copyMapSceneHeader(
    lingtu_nav_map_scene_header* target,
    const lingtu::nav::commands::MapSceneSnapshot& source) {
  std::memset(target, 0, sizeof(*target));
  target->timestamp_s = source.timestamp_s;
  copyString(target->frame_id, source.frame_id);
  copyString(target->producer_boot_id, source.producer_boot_id);
  target->receive_sequence = source.receive_sequence;
  target->reset_epoch = source.reset_epoch;
  target->observation_sequence = source.observation_sequence;
  target->generation = source.generation;
  target->live = source.live ? 1 : 0;
  target->sensor_x = source.sensor_x;
  target->sensor_y = source.sensor_y;
  target->sensor_z = source.sensor_z;
  target->sensor_qx = source.sensor_qx;
  target->sensor_qy = source.sensor_qy;
  target->sensor_qz = source.sensor_qz;
  target->sensor_qw = source.sensor_qw;
  target->payload_bytes = static_cast<unsigned long long>(source.payload_bytes);
  target->live_point_count = static_cast<unsigned long long>(source.live_points.size());
  target->voxel_point_count = static_cast<unsigned long long>(source.voxel_points.size());
  target->accumulated_point_count =
      static_cast<unsigned long long>(source.accumulated_points.size());
  copyMapSceneGridHeader(&target->occupancy, source.occupancy);
  copyMapSceneGridHeader(&target->elevation, source.elevation);
  copyMapSceneGridHeader(&target->esdf, source.esdf);
  copyMapSceneGridHeader(&target->surface_projection, source.surface_projection);
  copyMapSceneGridHeader(&target->ground_height, source.ground_height);
  copyMapSceneGridHeader(&target->ground_roughness, source.ground_roughness);
  copyMapSceneGridHeader(&target->ground_support, source.ground_support);
}

bool mapSceneBuffersTooSmall(
    const lingtu_nav_map_scene_buffers* buffers,
    const lingtu::nav::commands::MapSceneSnapshot& source) {
  if (buffers == nullptr) {
    return !source.live_points.empty() || !source.voxel_points.empty() ||
        !source.accumulated_points.empty() || !source.occupancy.cells.empty() ||
        !source.elevation.cells.empty() || !source.esdf.cells.empty() ||
        !source.surface_projection.cells.empty() ||
        !source.ground_height.cells.empty() ||
        !source.ground_roughness.cells.empty() ||
        !source.ground_support.cells.empty();
  }
  return buffers->live_point_capacity < source.live_points.size() ||
      buffers->voxel_point_capacity < source.voxel_points.size() ||
      buffers->accumulated_point_capacity < source.accumulated_points.size() ||
      buffers->occupancy_cell_capacity < source.occupancy.cells.size() ||
      buffers->elevation_cell_capacity < source.elevation.cells.size() ||
      buffers->esdf_cell_capacity < source.esdf.cells.size() ||
      buffers->surface_projection_cell_capacity < source.surface_projection.cells.size() ||
      buffers->ground_height_cell_capacity < source.ground_height.cells.size() ||
      buffers->ground_roughness_cell_capacity < source.ground_roughness.cells.size() ||
      buffers->ground_support_cell_capacity < source.ground_support.cells.size();
}

bool mapSceneBufferPointersValid(
    const lingtu_nav_map_scene_buffers& buffers,
    const lingtu::nav::commands::MapSceneSnapshot& source) {
  return (source.live_points.empty() || buffers.live_points != nullptr) &&
      (source.voxel_points.empty() || buffers.voxel_points != nullptr) &&
      (source.accumulated_points.empty() || buffers.accumulated_points != nullptr) &&
      (source.occupancy.cells.empty() || buffers.occupancy_cells != nullptr) &&
      (source.elevation.cells.empty() || buffers.elevation_cells != nullptr) &&
      (source.esdf.cells.empty() || buffers.esdf_cells != nullptr) &&
      (source.surface_projection.cells.empty() ||
       buffers.surface_projection_cells != nullptr) &&
      (source.ground_height.cells.empty() || buffers.ground_height_cells != nullptr) &&
      (source.ground_roughness.cells.empty() ||
       buffers.ground_roughness_cells != nullptr) &&
      (source.ground_support.cells.empty() || buffers.ground_support_cells != nullptr);
}

void copyMapScenePoints(
    lingtu_nav_map_scene_point* target,
    const std::vector<lingtu::nav::commands::MapScenePoint>& source) {
  for (std::size_t index = 0U; index < source.size(); ++index) {
    target[index] = {
        source[index].x, source[index].y, source[index].z, source[index].intensity};
  }
}

void copyMapSceneCells(float* target, const std::vector<float>& source) {
  if (!source.empty()) {
    std::copy(source.begin(), source.end(), target);
  }
}

}  // namespace

extern "C" {

uint32_t lingtu_nav_client_abi_version(void) {
  return LINGTU_NAV_CLIENT_ABI_VERSION;
}

lingtu_nav_client_handle lingtu_nav_client_create(int domain_id) {
  try {
    thread_error.clear();
    return new Handle(domain_id);
  } catch (const std::exception& exc) {
    thread_error = exc.what();
    return nullptr;
  } catch (...) {
    thread_error = "unknown native navigation client creation failure";
    return nullptr;
  }
}

void lingtu_nav_client_destroy(lingtu_nav_client_handle handle) {
  delete asHandle(handle);
}

const char* lingtu_nav_client_last_error(lingtu_nav_client_handle handle) {
  (void)handle;
  return thread_error.c_str();
}

int lingtu_nav_client_start_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    double x,
    double y,
    double z,
    double yaw,
    const char* map_id,
    int64_t map_content_epoch,
    double max_speed_mps,
    double acceptance_radius_m,
    int continue_motion,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) {
    return fail("navigation start task receipt is null");
  }
  if (continue_motion != 0 && continue_motion != 1) {
    return fail("continue_motion must be 0 or 1");
  }
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().startTask(
            x, y, z, yaw, timeout_ms,
            orDefault(task_id),
            orDefault(request_id),
            max_speed_mps,
            acceptance_radius_m,
            orDefault(map_id),
            map_content_epoch,
            continue_motion != 0));
  });
}

int lingtu_nav_client_preview_plan(
    lingtu_nav_client_handle raw_handle,
    const char* request_id,
    double x,
    double y,
    double z,
    double acceptance_radius_m,
    int timeout_ms,
    lingtu_nav_plan_result* result,
    lingtu_nav_path_point* points,
    unsigned long long point_capacity) {
  if (request_id == nullptr || *request_id == '\0' ||
      (point_capacity > 0U && points == nullptr)) {
    return fail("plan preview received an invalid argument");
  }
  return invokeRead(raw_handle, result, "plan preview", [&](Handle& handle) {
    std::lock_guard<std::mutex> lock(handle.plan_mutex);
    const std::string key(request_id);
    auto staged = handle.plan_staging.find(key);
    if (staged == handle.plan_staging.end()) {
      auto plan = handle.client->navigation().preview(
          x, y, z, timeout_ms, key, acceptance_radius_m);
      staged = handle.plan_staging.emplace(
          key, Handle::StagedPlan{x, y, z, acceptance_radius_m, std::move(plan)})
                   .first;
    } else if (staged->second.x != x || staged->second.y != y ||
               staged->second.z != z ||
               staged->second.acceptance_radius_m != acceptance_radius_m) {
      thread_error = "plan preview retry does not match the staged request";
      return -1;
    }
    const auto& plan = staged->second.result;
    copyPlanResult(result, plan);
    if (plan.path.size() > point_capacity) {
      return 2;
    }
    for (std::size_t index = 0U; index < plan.path.size(); ++index) {
      points[index] = {plan.path[index].x, plan.path[index].y, plan.path[index].z};
    }
    handle.plan_staging.erase(staged);
    return 1;
  });
}

int lingtu_nav_client_query_semantic_views(
    lingtu_nav_client_handle handle,
    const char* boot_id,
    const char* map_id,
    int64_t map_content_epoch,
    const char* frame_id,
    unsigned long long frame_epoch,
    double reference_z,
    double camera_range_m,
    double camera_horizontal_fov_rad,
    const lingtu_nav_semantic_camera_view* views,
    uint32_t view_count,
    int timeout_ms,
    lingtu_nav_semantic_view_result* result) {
  if (result == nullptr) {
    return fail("semantic view result is null");
  }
  if (boot_id == nullptr || *boot_id == '\0' || map_id == nullptr ||
      *map_id == '\0' || frame_id == nullptr || *frame_id == '\0' ||
      view_count > LINGTU_NAV_SEMANTIC_VIEW_MAX_VIEWS ||
      (view_count > 0U && views == nullptr)) {
    return fail("semantic view query received an invalid argument");
  }
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    std::vector<lingtu::nav::commands::SemanticCameraView> query_views;
    query_views.reserve(view_count);
    for (std::uint32_t index = 0U; index < view_count; ++index) {
      const auto& view = views[index];
      query_views.push_back(
          {view.x, view.y, view.yaw, view.range_m, view.horizontal_fov_rad});
    }
    const auto response = client.querySemanticViews(
        boot_id, map_id, map_content_epoch, frame_id, frame_epoch, reference_z,
        camera_range_m, camera_horizontal_fov_rad, query_views, timeout_ms);
    if (response.candidates.size() > LINGTU_NAV_SEMANTIC_VIEW_MAX_CANDIDATES) {
      throw std::runtime_error("semantic view result exceeds fixed candidate capacity");
    }
    copySemanticViewResult(result, response);
  });
}

int lingtu_nav_client_cancel_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) return fail("navigation cancel task receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().cancelTask(
            orDefault(task_id), orDefault(reason, "cancel"), timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_pause_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) return fail("navigation pause task receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().pauseTask(
            orDefault(task_id), orDefault(reason, "operator_pause"), timeout_ms,
            orDefault(request_id)));
  });
}

int lingtu_nav_client_resume_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) return fail("navigation resume task receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().resumeTask(
            orDefault(task_id), orDefault(reason, "operator_resume"), timeout_ms,
            orDefault(request_id)));
  });
}

int lingtu_nav_client_select_planner(
    lingtu_nav_client_handle handle,
    const char* name,
    const char* request_id,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) return fail("local planner selection receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().selectPlanner(
            orDefault(name), timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_configure_mode(
    lingtu_nav_client_handle handle,
    int32_t control_mode,
    int32_t teleop_local_planner,
    const char* map_path,
    const char* map_id,
    int64_t map_content_epoch,
    const char* map_frame,
    const char* mode_name,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) return fail("configure mode receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().configureMode(
            control_mode,
            teleop_local_planner != 0,
            orDefault(map_path),
            orDefault(map_id),
            map_content_epoch,
            orDefault(map_frame, "map"),
            orDefault(mode_name),
            orDefault(reason, "mode_switch"),
            timeout_ms,
            orDefault(request_id)));
  });
}

int lingtu_nav_client_prewarm_map(
    lingtu_nav_client_handle handle,
    const char* map_path,
    const char* map_id,
    int64_t map_content_epoch,
    const char* map_frame,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) return fail("prewarm map receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().prewarmMap(
            orDefault(map_path),
            orDefault(map_id),
            map_content_epoch,
            orDefault(map_frame, "map"),
            orDefault(reason, "save_map_prewarm"),
            timeout_ms,
            orDefault(request_id)));
  });
}

int lingtu_nav_client_slam_command(
    lingtu_nav_client_handle handle,
    const char* action,
    const char* map_path,
    int32_t has_initial_pose,
    double x,
    double y,
    double z,
    double yaw,
    int timeout_ms,
    const char* request_id,
    lingtu_nav_slam_command_response* response) {
  if (response == nullptr) return fail("slam command response is null");
  if (action == nullptr || *action == '\0') return fail("slam command action is required");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copySlamCommandResponse(
        response,
        client.slamCommand(
            action,
            orDefault(map_path),
            has_initial_pose != 0,
            x, y, z, yaw,
            timeout_ms,
            orDefault(request_id)));
  });
}

int lingtu_nav_client_set_task_speed_limit(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    double max_speed_mps,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) return fail("navigation task speed limit receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().setTaskSpeedLimit(
            orDefault(task_id), max_speed_mps, timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_stop(
    lingtu_nav_client_handle handle, const char* request_id, const char* reason, int timeout_ms) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    client.navigation().stop(orDefault(reason, "stop"), timeout_ms, orDefault(request_id));
  });
}

int lingtu_nav_client_estop(
    lingtu_nav_client_handle handle, const char* request_id, const char* reason, int timeout_ms) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    client.navigation().estop(orDefault(reason, "estop"), timeout_ms, orDefault(request_id));
  });
}

int lingtu_nav_client_clear_estop(
    lingtu_nav_client_handle handle, const char* request_id, const char* reason, int timeout_ms) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    client.navigation().clearEstop(
        orDefault(reason, "clear_estop"), timeout_ms, orDefault(request_id));
  });
}

int lingtu_nav_client_resume_autonomy(
    lingtu_nav_client_handle handle, const char* request_id, const char* reason, int timeout_ms) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    client.navigation().resumeAutonomy(
        orDefault(reason, "resume_autonomy"), timeout_ms, orDefault(request_id));
  });
}

int lingtu_nav_client_resume_autonomy_with_receipt(
    lingtu_nav_client_handle handle, const char* request_id, const char* reason, int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  return invokeReasonReceipt(
      handle, request_id, reason, "resume_autonomy", timeout_ms, receipt,
      &lingtu::nav::commands::Client::NavigationCommands::resumeAutonomyWithReceipt);
}

int lingtu_nav_client_stand(
    lingtu_nav_client_handle handle, const char* request_id, const char* reason, int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  return invokeReasonReceipt(
      handle, request_id, reason, "stand", timeout_ms, receipt,
      &lingtu::nav::commands::Client::NavigationCommands::stand);
}

int lingtu_nav_client_sit(
    lingtu_nav_client_handle handle, const char* request_id, const char* reason, int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  return invokeReasonReceipt(
      handle, request_id, reason, "sit", timeout_ms, receipt,
      &lingtu::nav::commands::Client::NavigationCommands::sit);
}

int lingtu_nav_client_enable_motors(
    lingtu_nav_client_handle handle, const char* request_id, const char* reason, int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  return invokeReasonReceipt(
      handle, request_id, reason, "enable_motors", timeout_ms, receipt,
      &lingtu::nav::commands::Client::NavigationCommands::enableMotors);
}

int lingtu_nav_client_disable_motors(
    lingtu_nav_client_handle handle, const char* request_id, const char* reason, int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  return invokeReasonReceipt(
      handle, request_id, reason, "disable_motors", timeout_ms, receipt,
      &lingtu::nav::commands::Client::NavigationCommands::disableMotors);
}

int lingtu_nav_client_switch_profile(
    lingtu_nav_client_handle handle, const char* request_id, const char* name, const char* reason,
    int timeout_ms, lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) return fail("switch_profile receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().switchProfile(
            orDefault(name), orDefault(reason, "switch_profile"), timeout_ms,
            orDefault(request_id)));
  });
}

int lingtu_nav_client_external_control(
    lingtu_nav_client_handle handle, int32_t kind, const char* session_id,
    const char* request_id, const char* reason, int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt) {
  if (receipt == nullptr) return fail("external_control receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyNavigationReceipt(
        receipt,
        client.navigation().externalControl(
            kind, orDefault(session_id), orDefault(reason, "external_control"),
            timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_external_frame(
    lingtu_nav_client_handle handle, const char* session_id, uint64_t sequence,
    uint64_t input_window, const lingtu_nav_external_joint* joints, uint32_t count) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    if (!joints || count != 16) {
      throw std::invalid_argument("external frame requires 16 joints");
    }
    lingtu::message::ExternalFrame frame;
    frame.session_id = orDefault(session_id);
    frame.sequence = sequence;
    frame.input_window = input_window;
    for (std::size_t i = 0; i < frame.joints.size(); ++i) {
      frame.joints[i] = {joints[i].q, joints[i].dq, joints[i].kp, joints[i].kd, joints[i].tau};
    }
    if (!client.externalFrame(frame)) {
      throw std::runtime_error("external DDS publish failed");
    }
  });
}

int lingtu_nav_client_external_heartbeat(
    lingtu_nav_client_handle handle, const char* session_id) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    lingtu::message::ExternalFrame frame;
    frame.session_id = orDefault(session_id);
    if (!client.externalFrame(frame, true)) {
      throw std::runtime_error("external heartbeat publish failed");
    }
  });
}

int lingtu_nav_client_external_status(
    lingtu_nav_client_handle raw_handle, lingtu_nav_external_state* state) {
  return invokeRead(raw_handle, state, "external status read", [&](Handle& handle) {
    const auto snapshot = handle.client->externalStatus();
    if (!snapshot) return 0;
    std::memset(state, 0, sizeof(*state));
    copyString(state->session_id, snapshot->session_id);
    state->selected = snapshot->selected;
    state->active = snapshot->active;
    state->motors_enabled = snapshot->motors_enabled;
    state->fresh = snapshot->fresh;
    state->last_sequence = snapshot->last_sequence;
    state->joint_count = snapshot->joint_count;
    copyString(state->reason, snapshot->reason);
    state->input_window = snapshot->input_window;
    state->motor_disable_confirmed = snapshot->motor_disable_confirmed;
    return 1;
  });
}

int lingtu_nav_client_start_exploration(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt) {
  if (receipt == nullptr) return fail("start exploration receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyExplorationReceipt(
        receipt,
        client.exploration().start(
            orDefault(exploration_run_id), orDefault(product_session_id),
            orDefault(reason, "operator_start"), timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_pause_exploration(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt) {
  if (receipt == nullptr) return fail("pause exploration receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyExplorationReceipt(
        receipt,
        client.exploration().pause(
            orDefault(exploration_run_id), orDefault(product_session_id),
            orDefault(reason, "operator_pause"), timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_resume_exploration(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt) {
  if (receipt == nullptr) return fail("resume exploration receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyExplorationReceipt(
        receipt,
        client.exploration().resume(
            orDefault(exploration_run_id), orDefault(product_session_id),
            orDefault(reason, "operator_resume"), timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_stop_exploration(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt) {
  if (receipt == nullptr) return fail("stop exploration receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyExplorationReceipt(
        receipt,
        client.exploration().stop(
            orDefault(exploration_run_id), orDefault(product_session_id),
            orDefault(reason, "operator_stop"), timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_set_directed_exploration_target(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    double x,
    double y,
    double ttl_s,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt) {
  if (receipt == nullptr) return fail("set directed exploration target receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyExplorationReceipt(
        receipt,
        client.exploration().setDirectedTarget(
            x, y, ttl_s, orDefault(exploration_run_id), orDefault(product_session_id),
            orDefault(reason, "operator_directed_explore"), timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_clear_directed_exploration_target(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt) {
  if (receipt == nullptr) return fail("clear directed exploration target receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyExplorationReceipt(
        receipt,
        client.exploration().clearDirectedTarget(
            orDefault(exploration_run_id), orDefault(product_session_id),
            orDefault(reason, "operator_clear_directed_explore"), timeout_ms,
            orDefault(request_id)));
  });
}

int lingtu_nav_client_configure_exploration_route(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* route,
    const char* product_session_id,
    const char* map_id,
    int64_t map_content_epoch,
    const char* map_frame,
    const char* occupancy_path,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt) {
  if (receipt == nullptr) return fail("configure exploration route receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyExplorationReceipt(
        receipt,
        client.exploration().configureRoute(
            orDefault(route),
            orDefault(product_session_id),
            orDefault(map_id),
            map_content_epoch,
            orDefault(map_frame, "map"),
            orDefault(occupancy_path),
            orDefault(reason, "mode_switch"),
            timeout_ms,
            orDefault(request_id)));
  });
}

int lingtu_nav_client_start_inspection_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* route_id,
    unsigned long long route_revision,
    int timeout_ms) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    (void)client.inspection().startTask(
        orDefault(task_id), orDefault(route_id), route_revision, timeout_ms,
        orDefault(request_id));
  });
}

int lingtu_nav_client_pause_inspection_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    (void)client.inspection().pauseTask(
        orDefault(task_id), orDefault(reason, "operator_pause"), timeout_ms,
        orDefault(request_id));
  });
}

int lingtu_nav_client_resume_inspection_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    (void)client.inspection().resumeTask(
        orDefault(task_id), orDefault(reason, "operator_resume"), timeout_ms,
        orDefault(request_id));
  });
}

int lingtu_nav_client_cancel_inspection_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms) {
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    (void)client.inspection().cancelTask(
        orDefault(task_id), orDefault(reason, "operator_cancel"), timeout_ms,
        orDefault(request_id));
  });
}

int lingtu_nav_client_operator_motion_sample(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* source_id,
    unsigned long long source_epoch,
    unsigned long long sequence,
    int deadman,
    int manual_mode,
    double vx,
    double vy,
    double wz,
    unsigned int freshness_budget_ms,
    int timeout_ms) {
  if (deadman != 0 && deadman != 1) {
    return fail("operator motion deadman must be 0 or 1");
  }
  if (manual_mode != 0 && manual_mode != 1) {
    return fail("operator motion manual_mode must be 0 or 1");
  }
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    client.operatorMotion().sample(
        orDefault(source_id), source_epoch, sequence, vx, vy, wz,
        deadman != 0, freshness_budget_ms, timeout_ms, orDefault(request_id),
        manual_mode != 0);
  });
}

int lingtu_nav_client_operator_motion_claim(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* source_id,
    unsigned long long source_epoch,
    unsigned long long sequence,
    unsigned int lease_ttl_ms,
    int timeout_ms,
    lingtu_nav_operator_motion_receipt* receipt) {
  if (receipt == nullptr) return fail("operator motion claim receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyOperatorMotionReceipt(
        receipt,
        client.operatorMotion().claimWithReceipt(
            orDefault(source_id), source_epoch, sequence, lease_ttl_ms, timeout_ms,
            orDefault(request_id)));
  });
}

int lingtu_nav_client_operator_motion_hold(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* source_id,
    unsigned long long source_epoch,
    unsigned long long sequence,
    const char* reason,
    int timeout_ms,
    lingtu_nav_operator_motion_receipt* receipt) {
  if (receipt == nullptr) return fail("operator motion hold receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyOperatorMotionReceipt(
        receipt,
        client.operatorMotion().holdWithReceipt(
            orDefault(source_id), source_epoch, sequence,
            orDefault(reason, "operator_hold"), timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_operator_motion_release(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* source_id,
    unsigned long long source_epoch,
    unsigned long long sequence,
    const char* reason,
    int timeout_ms,
    lingtu_nav_operator_motion_receipt* receipt) {
  if (receipt == nullptr) return fail("operator motion release receipt is null");
  return invoke(handle, [&](lingtu::nav::commands::Client& client) {
    copyOperatorMotionReceipt(
        receipt,
        client.operatorMotion().releaseWithReceipt(
            orDefault(source_id), source_epoch, sequence,
            orDefault(reason, "operator_release"), timeout_ms, orDefault(request_id)));
  });
}

int lingtu_nav_client_read_operator_motion_status(
    lingtu_nav_client_handle raw_handle,
    uint32_t max_age_ms,
    lingtu_nav_operator_motion_status* state) {
  return invokeRead(raw_handle, state, "operator motion status read", [&](Handle& handle) {
    const auto snapshot = handle.client->latestOperatorMotionStatus(max_age_ms);
    if (!snapshot) {
      return 0;
    }
    std::memset(state, 0, sizeof(*state));
    state->timestamp_s = snapshot->timestamp_s;
    copyString(state->active_source_id, snapshot->active_source_id);
    state->active_source_epoch = snapshot->active_source_epoch;
    state->has_active_authority = snapshot->has_active_authority;
    state->holding = snapshot->holding;
    state->has_active_sample = snapshot->has_active_sample;
    state->last_sample_sequence = snapshot->last_sample_sequence;
    state->admitted_sequence = snapshot->admitted_sequence;
    state->final_output_sequence = snapshot->final_output_sequence;
    copyString(state->authority_reason, snapshot->authority_reason);
    copyString(state->input_gate_reason, snapshot->input_gate_reason);
    state->received_age_ms = snapshot->received_age_ms;
    state->fresh = snapshot->fresh;
    return 1;
  });
}

int lingtu_nav_client_read_navigation_state(
    lingtu_nav_client_handle raw_handle,
    lingtu_nav_navigation_state* state) {
  return invokeRead(raw_handle, state, "navigation state read", [&](Handle& handle) {
    const auto snapshot = handle.client->latestNavigationState();
    if (!snapshot.has_value()) {
      return 0;
    }
    std::memset(state, 0, sizeof(*state));
    state->timestamp_s = snapshot->timestamp_s;
    copyString(state->frame_id, snapshot->frame_id);
    copyString(state->boot_id, snapshot->boot_id);
    state->sequence = snapshot->sequence;
    state->control_mode = snapshot->control_mode;
    state->teleop_local_planner = snapshot->teleop_local_planner ? 1 : 0;
    state->lifecycle_state = snapshot->lifecycle_state;
    copyString(state->active_task_id, snapshot->active_task_id);
    copyString(state->active_request_id, snapshot->active_request_id);
    state->goal_epoch = snapshot->goal_epoch;
    copyString(state->map_id, snapshot->map_id);
    state->map_content_epoch = snapshot->map_content_epoch;
    state->planning_state = snapshot->planning_state;
    state->execution_state = snapshot->execution_state;
    state->recovery_state = snapshot->recovery_state;
    state->progress = snapshot->progress;
    copyString(state->authority, snapshot->authority);
    copyString(state->hold_reason, snapshot->hold_reason);
    copyString(state->failure_code, snapshot->failure_code);
    return 1;
  });
}

int lingtu_nav_client_take_navigation_goal_status(
    lingtu_nav_client_handle raw_handle,
    lingtu_nav_navigation_goal_status* status) {
  return invokeRead(raw_handle, status, "navigation goal status take", [&](Handle& handle) {
    lingtu::nav::commands::NavigationGoalStatusSnapshot snapshot;
    if (!handle.client->takeNavigationGoalStatus(&snapshot)) {
      return 0;
    }
    copyGoalStatus(status, snapshot);
    return 1;
  });
}

int lingtu_nav_client_take_inspection_task_event(
    lingtu_nav_client_handle raw_handle,
    lingtu_nav_inspection_task_event* event) {
  return invokeRead(raw_handle, event, "inspection task event take", [&](Handle& handle) {
    lingtu::nav::commands::InspectionTaskEventSnapshot snapshot;
    if (!handle.client->takeInspectionTaskEvent(&snapshot)) {
      return 0;
    }
    copyInspectionTaskEvent(event, snapshot);
    return 1;
  });
}

int lingtu_nav_client_take_exploration_run_event(
    lingtu_nav_client_handle raw_handle,
    lingtu_nav_exploration_run_event* event) {
  return invokeRead(raw_handle, event, "exploration run event take", [&](Handle& handle) {
    lingtu::nav::commands::ExplorationRunEventSnapshot snapshot;
    if (!handle.client->takeExplorationRunEvent(&snapshot)) {
      return 0;
    }
    copyExplorationRunEvent(event, snapshot);
    return 1;
  });
}

int lingtu_nav_client_get_navigation_goal_status(
    lingtu_nav_client_handle raw_handle,
    const char* request_id,
    lingtu_nav_navigation_goal_status* status) {
  if (request_id == nullptr || *request_id == '\0') {
    return fail("navigation goal status lookup received an empty request_id");
  }
  return invokeRead(raw_handle, status, "navigation goal status lookup", [&](Handle& handle) {
    const auto snapshot = handle.client->navigationGoalStatus(request_id);
    if (!snapshot.has_value()) {
      return 0;
    }
    copyGoalStatus(status, *snapshot);
    return 1;
  });
}

int lingtu_nav_client_get_navigation_task_status(
    lingtu_nav_client_handle raw_handle,
    const char* task_id,
    lingtu_nav_navigation_goal_status* status) {
  if (task_id == nullptr || *task_id == '\0') {
    return fail("navigation task status lookup received an empty task_id");
  }
  return invokeRead(raw_handle, status, "navigation task status lookup", [&](Handle& handle) {
    const auto snapshot = handle.client->navigationTaskStatus(task_id);
    if (!snapshot.has_value()) {
      return 0;
    }
    copyGoalStatus(status, *snapshot);
    return 1;
  });
}

int lingtu_nav_client_take_global_path(
    lingtu_nav_client_handle handle,
    lingtu_nav_path_header* header,
    lingtu_nav_path_point* points,
    unsigned long long point_capacity) {
  return takePath(handle, header, points, point_capacity, PathKind::Global);
}

int lingtu_nav_client_take_local_path(
    lingtu_nav_client_handle handle,
    lingtu_nav_path_header* header,
    lingtu_nav_path_point* points,
    unsigned long long point_capacity) {
  return takePath(handle, header, points, point_capacity, PathKind::Local);
}

int lingtu_nav_client_take_traversability_grid(
    lingtu_nav_client_handle raw_handle,
    lingtu_nav_traversability_grid_header* header,
    uint8_t* cells,
    unsigned long long cell_capacity) {
  if (cell_capacity > 0U && cells == nullptr) {
    return fail("traversability grid take received a null cell buffer");
  }
  return invokeRead(raw_handle, header, "traversability grid take", [&](Handle& handle) {
    std::lock_guard<std::mutex> lock(handle.traversability_mutex);
    if (!handle.traversability_staging.has_value()) {
      lingtu::nav::commands::TraversabilityGridSnapshot snapshot;
      if (!handle.client->takeTraversability(&snapshot)) {
        std::memset(header, 0, sizeof(*header));
        return 0;
      }
      handle.traversability_staging = std::move(snapshot);
    }
    const auto& source = *handle.traversability_staging;
    std::memset(header, 0, sizeof(*header));
    header->timestamp_s = source.timestamp_s;
    copyString(header->frame_id, source.frame_id);
    header->receive_sequence = source.receive_sequence;
    header->reset_epoch = source.reset_epoch;
    header->width = source.width;
    header->height = source.height;
    header->resolution = source.resolution;
    header->origin_x = source.origin_x;
    header->origin_y = source.origin_y;
    header->origin_z = source.origin_z;
    header->yaw = source.yaw;
    header->cell_count = static_cast<unsigned long long>(source.cells.size());
    if (header->cell_count > cell_capacity) {
      return 2;
    }
    if (!source.cells.empty()) {
      std::copy(source.cells.begin(), source.cells.end(), cells);
    }
    handle.traversability_staging.reset();
    return 1;
  });
}

int lingtu_nav_client_take_joint_state(
    lingtu_nav_client_handle handle, lingtu_nav_joint_state* state) {
  if (state == nullptr) {
    return fail("joint state output is null");
  }
  bool found = false;
  const int result = invoke(handle, [&](lingtu::nav::commands::Client& client) {
    lingtu::nav::commands::JointStateSnapshot snapshot;
    found = client.takeJointState(&snapshot);
    if (!found) return;
    std::memset(state, 0, sizeof(*state));
    state->timestamp_s = snapshot.timestamp_s;
    copyString(state->robot_model, snapshot.robot_model);
    state->joint_count = snapshot.joint_count;
    for (std::size_t i = 0; i < snapshot.joint_count; ++i) {
      copyString(state->names[i], snapshot.names[i]);
      state->position[i] = snapshot.position[i];
      state->velocity[i] = snapshot.velocity[i];
      state->effort[i] = snapshot.effort[i];
    }
  });
  return result < 0 ? result : (found ? 1 : 0);
}

int lingtu_nav_client_take_map_scene(
    lingtu_nav_client_handle raw_handle,
    lingtu_nav_map_scene_header* header,
    const lingtu_nav_map_scene_buffers* buffers) {
  return invokeRead(raw_handle, header, "map scene take", [&](Handle& handle) {
    std::lock_guard<std::mutex> lock(handle.map_scene_mutex);
    if (!handle.map_scene_staging.has_value()) {
      lingtu::nav::commands::MapSceneSnapshot snapshot;
      if (!handle.client->takeMapScene(&snapshot)) {
        std::memset(header, 0, sizeof(*header));
        return 0;
      }
      handle.map_scene_staging = std::move(snapshot);
    }
    const auto& scene = *handle.map_scene_staging;
    copyMapSceneHeader(header, scene);
    if (mapSceneBuffersTooSmall(buffers, scene)) {
      ++handle.map_scene_consumer_buffer_retries;
      return 2;
    }
    if (buffers == nullptr) {
      handle.map_scene_staging.reset();
      return 1;
    }
    if (!mapSceneBufferPointersValid(*buffers, scene)) {
      thread_error = "map scene buffers contain a null payload pointer";
      return -1;
    }
    copyMapScenePoints(buffers->live_points, scene.live_points);
    copyMapScenePoints(buffers->voxel_points, scene.voxel_points);
    copyMapScenePoints(buffers->accumulated_points, scene.accumulated_points);
    copyMapSceneCells(buffers->occupancy_cells, scene.occupancy.cells);
    copyMapSceneCells(buffers->elevation_cells, scene.elevation.cells);
    copyMapSceneCells(buffers->esdf_cells, scene.esdf.cells);
    copyMapSceneCells(buffers->surface_projection_cells, scene.surface_projection.cells);
    copyMapSceneCells(buffers->ground_height_cells, scene.ground_height.cells);
    copyMapSceneCells(buffers->ground_roughness_cells, scene.ground_roughness.cells);
    copyMapSceneCells(buffers->ground_support_cells, scene.ground_support.cells);
    handle.map_scene_staging.reset();
    return 1;
  });
}

int lingtu_nav_client_read_map_scene_health(
    lingtu_nav_client_handle raw_handle,
    lingtu_nav_map_scene_health* health) {
  return invokeRead(raw_handle, health, "map scene health read", [&](Handle& handle) {
    std::lock_guard<std::mutex> lock(handle.map_scene_mutex);
    const auto source = handle.client->mapSceneHealth();
    std::memset(health, 0, sizeof(*health));
    health->received_samples = source.received_samples;
    health->valid_samples = source.valid_samples;
    health->stale_samples = source.stale_samples;
    health->invalid_samples = source.invalid_samples;
    health->capacity_rejections = source.capacity_rejections;
    health->replaced_samples = source.replaced_samples;
    health->consumer_buffer_retries = handle.map_scene_consumer_buffer_retries;
    health->last_receive_sequence = source.last_receive_sequence;
    health->last_generation = source.last_generation;
    health->last_sample_timestamp_s = source.last_sample_timestamp_s;
    health->pending = source.pending || handle.map_scene_staging.has_value() ? 1 : 0;
    copyString(health->last_error, source.last_error);
    health->state_received_samples = source.state_received_samples;
    health->state_valid_samples = source.state_valid_samples;
    health->state_stale_samples = source.state_stale_samples;
    health->state_invalid_samples = source.state_invalid_samples;
    health->state_timestamp_s = source.state_timestamp_s;
    copyString(health->state_producer_boot_id, source.state_producer_boot_id);
    health->state_received = source.state_received ? 1 : 0;
    health->state_running = source.state_running ? 1 : 0;
    health->state_live = source.state_live ? 1 : 0;
    health->state_required_publications_ready =
        source.state_required_publications_ready ? 1 : 0;
    health->state_current_generation_published =
        source.state_current_generation_published ? 1 : 0;
    health->state_capacity_limited = source.state_capacity_limited ? 1 : 0;
    health->state_reset_epoch = source.state_reset_epoch;
    health->state_observation_sequence = source.state_observation_sequence;
    health->state_generation = source.state_generation;
    health->state_scene_published_generation = source.state_scene_published_generation;
    copyString(health->state_error, source.state_error);
    return 1;
  });
}

}  // extern "C"
