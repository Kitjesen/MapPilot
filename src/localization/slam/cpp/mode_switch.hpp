#pragma once

#include "manual_relocalization.hpp"
#include "slam.hpp"

#include <optional>
#include <string>

namespace lingtu::slam {

struct SlamModeRuntimeState {
  SlamMode runtime_mode = SlamMode::Mapping;
  bool resume_after_alignment = false;
  bool odometry_only = false;
};

struct SlamModeCommandResult {
  Status status;
  std::optional<ManualRelocalizationCompletion> cancelled_relocalization;
  bool reset_map_tracking = false;
};

inline bool isSlamModeCommand(const std::string& action) {
  return action == "pause_mapping" || action == "resume_mapping" ||
      action == "restore_mapping" || action == "start_mapping" ||
      action == "start_localization" || action == "start_odometry";
}

inline SlamModeCommandResult executeSlamModeCommand(
    ISlamBackend& backend,
    ManualRelocalization& manual_relocalization,
    SlamModeRuntimeState& state,
    const std::string& action,
    const std::string& path,
    bool pending_map_snapshot,
    bool has_track_map_path) {
  SlamModeCommandResult result;
  if (pending_map_snapshot || backend.saveMapAsyncInFlight()) {
    result.status = Status::Error("map_snapshot_in_progress");
    return result;
  }
  if (action == "pause_mapping" || action == "resume_mapping") {
    if (manual_relocalization.pending() || backend.relocalizeAsyncInFlight()) {
      result.status = Status::Error("async_relocalization_in_progress");
      return result;
    }
    result.status = backend.pauseMapping(action == "pause_mapping");
    if (result.status.ok && action == "resume_mapping") {
      state.odometry_only = false;
    }
    return result;
  }
  if ((action == "restore_mapping" || action == "start_localization") && path.empty()) {
    result.status = Status::Error("missing_map_path");
    return result;
  }
  if (manual_relocalization.pending() || backend.relocalizeAsyncInFlight()) {
    // Mode switches preempt in-flight relocalization so leaving localization
    // (including emergency stop_to_standby) cannot be blocked by background
    // track_against_map or a pending manual relocalization worker.
    result.cancelled_relocalization = manual_relocalization.cancel(backend);
  }
  if (action == "start_odometry") {
    if (state.odometry_only && state.runtime_mode == SlamMode::Mapping && !has_track_map_path) {
      result.status = Status::Ok("odometry_already_active");
    } else {
      result.status = backend.reset();
      if (result.status.ok) {
        result.status = backend.setMode(SlamMode::Mapping, "");
      }
      if (result.status.ok) {
        result.status = backend.pauseMapping(true);
      }
      if (result.status.ok) {
        state.runtime_mode = SlamMode::Mapping;
        state.resume_after_alignment = false;
        state.odometry_only = true;
      }
    }
  } else if (action == "restore_mapping") {
    result.status = backend.reset();
    if (result.status.ok) {
      result.status = backend.restoreMapping(path);
    }
    if (result.status.ok) {
      state.runtime_mode = SlamMode::Localization;
      state.resume_after_alignment = true;
      state.odometry_only = false;
    }
  } else if (action == "start_mapping") {
    result.status = backend.reset();
    if (result.status.ok) {
      result.status = backend.setMode(SlamMode::Mapping, "");
    }
    if (result.status.ok) {
      state.runtime_mode = SlamMode::Mapping;
      state.resume_after_alignment = false;
      state.odometry_only = false;
    }
  } else {
    result.status = backend.setMode(SlamMode::Localization, path);
    if (result.status.ok) {
      state.runtime_mode = SlamMode::Localization;
      state.resume_after_alignment = false;
      state.odometry_only = false;
    }
  }
  result.reset_map_tracking = result.status.ok;
  return result;
}

}  // namespace lingtu::slam
