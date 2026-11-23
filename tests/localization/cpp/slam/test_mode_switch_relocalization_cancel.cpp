#include "mode_switch.hpp"

#include <atomic>
#include <chrono>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace lingtu::slam;

namespace {

void require(bool condition, const char* message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

class ThreadedRelocalizeBackend final : public ISlamBackend {
 public:
  ~ThreadedRelocalizeBackend() override { cancelRelocalizeAsync(); }

  Status configure(const SlamConfig&) override { return Status::Ok(); }

  Status setMode(SlamMode mode, const std::string& map_path) override {
    events.push_back(std::string("set_mode:") + toString(mode) + ":" + map_path);
    current_mode = mode;
    last_map_path = map_path;
    return Status::Ok("mode_set");
  }

  Status pauseMapping(bool paused) override {
    events.push_back(paused ? "pause_mapping" : "resume_mapping");
    mapping_paused = paused;
    return Status::Ok(paused ? "mapping_paused" : "mapping_resumed");
  }

  Status restoreMapping(const std::string& map_path) override {
    events.push_back("restore_mapping:" + map_path);
    current_mode = SlamMode::Localization;
    last_map_path = map_path;
    return Status::Ok("mapping_restored_relocalization_required");
  }

  Status feedImu(const ImuSample&) override { return Status::Ok(); }
  Status feedLidar(const LidarFrame&) override { return Status::Ok(); }
  Status feedGnss(const GnssSample&) override { return Status::Ok(); }
  Status feedVisualOdom(const OdomSample&) override { return Status::Ok(); }
  Status setInitialPose(const Pose3d&) override { return Status::Ok(); }
  Status relocalize(const std::optional<Pose3d>&, RelocalizationSearch) override {
    return Status::Ok();
  }

  Status startRelocalizeAsync(const std::optional<Pose3d>&, RelocalizationSearch) override {
    if (in_flight) {
      return Status::Error("async_relocalization_in_progress");
    }
    cancel_flag.store(false, std::memory_order_release);
    worker_started.store(false, std::memory_order_release);
    worker_finished.store(false, std::memory_order_release);
    completed_result.reset();
    in_flight = true;

    const bool finish_immediately = finish_worker_immediately;
    worker = std::thread([this, finish_immediately]() {
      worker_started.store(true, std::memory_order_release);
      if (!finish_immediately) {
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!cancel_flag.load(std::memory_order_acquire) &&
               std::chrono::steady_clock::now() < deadline) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
      worker_finished.store(true, std::memory_order_release);
    });

    while (!worker_started.load(std::memory_order_acquire)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (finish_immediately) {
      while (!worker_finished.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      completed_result = Status::Ok("stale_relocalization_result");
    }
    return Status::Ok("async_relocalization_started");
  }

  std::optional<Status> pollRelocalizeAsync() override {
    if (!in_flight || !worker_finished.load(std::memory_order_acquire)) {
      return std::nullopt;
    }
    if (worker.joinable()) {
      worker.join();
    }
    in_flight = false;
    auto out = completed_result.value_or(Status::Ok("relocalized"));
    completed_result.reset();
    return out;
  }

  bool relocalizeAsyncInFlight() const override { return in_flight; }

  void cancelRelocalizeAsync() override {
    ++cancel_calls;
    events.push_back("cancel_relocalize_async");
    if (!in_flight) {
      return;
    }
    cancel_flag.store(true, std::memory_order_release);
    if (worker.joinable()) {
      worker.join();
    }
    require(worker_finished.load(std::memory_order_acquire), "worker_not_joined");
    in_flight = false;
    completed_result.reset();
  }

  bool saveMapAsyncInFlight() const override { return save_in_flight; }

  Status tick() override { return Status::Ok(); }
  Status saveMap(const std::string&) override { return Status::Ok(); }
  Status loadMap(const std::string&) override { return Status::Ok(); }
  SlamOutputs outputs() const override { return {}; }

  Status reset() override {
    require(!in_flight, "reset_called_while_relocalization_in_flight");
    events.push_back("reset");
    return Status::Ok("reset");
  }

  std::atomic<bool> cancel_flag{false};
  std::atomic<bool> worker_started{false};
  std::atomic<bool> worker_finished{false};
  std::thread worker;
  bool in_flight = false;
  bool finish_worker_immediately = false;
  bool save_in_flight = false;
  bool mapping_paused = false;
  int cancel_calls = 0;
  SlamMode current_mode = SlamMode::Localization;
  std::string last_map_path;
  std::optional<Status> completed_result;
  std::vector<std::string> events;
};

void testBackgroundRelocalizeCancelledByAllModeSwitches() {
  struct Case {
    std::string action;
    std::string map_path;
    SlamMode expected_mode;
    bool expected_resume_after_alignment;
    bool expected_odometry_only;
    bool finish_before_switch;
  };
  const std::vector<Case> cases{
      {"start_mapping", "", SlamMode::Mapping, false, false, false},
      {"start_odometry", "", SlamMode::Mapping, false, true, false},
      {"restore_mapping", "/tmp/map_restore/map.pcd", SlamMode::Localization, true, false, false},
      {"start_localization", "/tmp/map_next/map.pcd", SlamMode::Localization, false, false, false},
      // Also cover an unpolled worker that already finished before mode switch:
      // its stale result must be discarded instead of committed later.
      {"start_mapping", "", SlamMode::Mapping, false, false, true},
  };

  for (const auto& tc : cases) {
    ThreadedRelocalizeBackend backend;
    backend.finish_worker_immediately = tc.finish_before_switch;
    ManualRelocalization manual;
    SlamModeRuntimeState state{SlamMode::Localization, false, false};

    require(backend.startRelocalizeAsync(std::nullopt, RelocalizationSearch::Global).ok,
            "background_relocalize_start_failed");
    require(backend.relocalizeAsyncInFlight(), "background_relocalize_not_in_flight");

    const auto result = executeSlamModeCommand(
        backend, manual, state, tc.action, tc.map_path,
        /*pending_map_snapshot=*/false, /*has_track_map_path=*/true);

    require(result.status.ok, "mode_switch_failed_during_background_relocalization");
    require(result.status.message != "async_relocalization_in_progress",
            "mode_switch_returned_async_relocalization_in_progress");
    require(!result.cancelled_relocalization.has_value(),
            "background_relocalize_must_not_emit_manual_reply");
    require(result.reset_map_tracking, "mode_switch_did_not_reset_map_tracking");
    require(backend.cancel_calls == 1, "cancelRelocalizeAsync_not_called");
    require(!backend.relocalizeAsyncInFlight(), "relocalize_still_in_flight_after_switch");
    require(!backend.pollRelocalizeAsync().has_value(), "stale_relocalize_result_not_discarded");
    require(state.runtime_mode == tc.expected_mode, "unexpected_runtime_mode");
    require(state.resume_after_alignment == tc.expected_resume_after_alignment,
            "unexpected_resume_after_alignment");
    require(state.odometry_only == tc.expected_odometry_only, "unexpected_odometry_only");
    require(!backend.events.empty() && backend.events.front() == "cancel_relocalize_async",
            "cancel_must_run_before_mode_switch_calls");
  }
}

void testManualRelocalizeCancelledWithReplyOnModeSwitch() {
  ThreadedRelocalizeBackend backend;
  ManualRelocalization manual;
  SlamModeRuntimeState state{SlamMode::Localization, false, false};

  RelocalizationRequestIdentity req{"manual-req-42", "seeded_relocalize", "seeded_gicp"};
  Pose3d seed;
  seed.x = 1.5;
  require(manual.start(backend, req, seed, RelocalizationSearch::Automatic).ok,
          "manual_relocalize_start_failed");
  require(manual.pending() && backend.relocalizeAsyncInFlight(),
          "manual_relocalize_not_pending");

  const auto result = executeSlamModeCommand(
      backend, manual, state, "start_odometry", "",
      /*pending_map_snapshot=*/false, /*has_track_map_path=*/true);

  require(result.status.ok, "stop_to_standby_start_odometry_failed");
  require(result.reset_map_tracking, "start_odometry_must_reset_map_tracking");
  require(state.runtime_mode == SlamMode::Mapping && state.odometry_only,
          "start_odometry_state_mismatch");
  require(result.cancelled_relocalization.has_value(),
          "missing_cancelled_reply_for_pending_manual_relocalization");
  require(!result.cancelled_relocalization->status.ok,
          "cancelled_manual_reply_must_not_be_ok");
  require(result.cancelled_relocalization->status.message ==
              "relocalization_cancelled_by_mode_switch",
          "unexpected_cancelled_manual_message");
  require(result.cancelled_relocalization->request.request_id == "manual-req-42" &&
              result.cancelled_relocalization->request.action == "seeded_relocalize" &&
              result.cancelled_relocalization->request.engine == "seeded_gicp",
          "cancelled_manual_reply_lost_request_identity");
  require(!manual.pending(), "manual_relocalization_remained_pending");
  require(!backend.relocalizeAsyncInFlight(), "backend_worker_still_in_flight");
  require(!manual.poll(backend).has_value(), "cancelled_manual_delivered_twice");
}

void testSaveMapRejectionAndValidationIntact() {
  // SaveMap in flight (both pending_map_snapshot and backend->saveMapAsyncInFlight)
  // must reject mode switches WITHOUT cancelling relocalization or mutating state.
  for (bool use_backend_flag : {false, true}) {
    ThreadedRelocalizeBackend backend;
    backend.save_in_flight = use_backend_flag;
    ManualRelocalization manual;
    SlamModeRuntimeState state{SlamMode::Localization, false, false};

    RelocalizationRequestIdentity req{"manual-req-save", "global_relocalize", "bbs3d_gicp"};
    require(manual.start(backend, req, std::nullopt, RelocalizationSearch::Global).ok,
            "manual_start_failed");

    const auto result = executeSlamModeCommand(
        backend, manual, state, "start_mapping", "",
        /*pending_map_snapshot=*/!use_backend_flag, /*has_track_map_path=*/true);

    require(!result.status.ok && result.status.message == "map_snapshot_in_progress",
            "save_map_rejection_broken");
    require(!result.cancelled_relocalization.has_value(),
            "save_map_rejection_cancelled_manual_request");
    require(backend.cancel_calls == 0, "save_map_rejection_called_cancel");
    require(manual.pending() && backend.relocalizeAsyncInFlight(),
            "save_map_rejection_cleared_relocalization");
    require(backend.events.empty(), "save_map_rejection_mutated_backend");
    manual.cancel(backend);
  }

  // Missing map_path must reject BEFORE cancelling in-flight relocalization.
  {
    ThreadedRelocalizeBackend backend;
    ManualRelocalization manual;
    SlamModeRuntimeState state{SlamMode::Localization, false, false};
    require(backend.startRelocalizeAsync(std::nullopt, RelocalizationSearch::Global).ok,
            "bg_start_failed");
    const auto result = executeSlamModeCommand(
        backend, manual, state, "start_localization", "",
        /*pending_map_snapshot=*/false, /*has_track_map_path=*/true);
    require(!result.status.ok && result.status.message == "missing_map_path",
            "missing_map_path_not_rejected");
    require(backend.cancel_calls == 0 && backend.relocalizeAsyncInFlight(),
            "missing_map_path_cancelled_relocalization");
    backend.cancelRelocalizeAsync();
  }

  // Non-mode-switch pause/resume mapping still rejects while relocalization is in flight.
  {
    ThreadedRelocalizeBackend backend;
    ManualRelocalization manual;
    SlamModeRuntimeState state{SlamMode::Localization, false, false};
    require(backend.startRelocalizeAsync(std::nullopt, RelocalizationSearch::Global).ok,
            "bg_start_failed");
    const auto result = executeSlamModeCommand(
        backend, manual, state, "pause_mapping", "",
        /*pending_map_snapshot=*/false, /*has_track_map_path=*/true);
    require(!result.status.ok && result.status.message == "async_relocalization_in_progress",
            "pause_mapping_should_keep_async_relocalization_guard");
    require(backend.cancel_calls == 0 && backend.relocalizeAsyncInFlight(),
            "pause_mapping_cancelled_relocalization");
    backend.cancelRelocalizeAsync();
  }
}

}  // namespace

int main() {
  testBackgroundRelocalizeCancelledByAllModeSwitches();
  testManualRelocalizeCancelledWithReplyOnModeSwitch();
  testSaveMapRejectionAndValidationIntact();
  std::cout << "mode_switch_relocalization_cancel: PASS\n";
  return 0;
}
