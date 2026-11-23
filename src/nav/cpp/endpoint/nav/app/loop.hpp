#pragma once

#include <atomic>
#include <functional>
#include <string>

#include "app/goal/plan.hpp"
#include "app/time.hpp"
#include "input/gate.hpp"
#include "nav_kernel/types.hpp"
#include "status/nav_status_writer.hpp"
#include "status/navigation_state.hpp"

namespace lingtu::nav::navigation {
class Executor;
}
namespace lingtu::nav::inspection {
class Executor;
class Store;
class InspectionTaskEventOutbox;
}  // namespace lingtu::nav::inspection

namespace lingtu::nav::endpoint {

struct CliConfig;
struct CommandPayload;
struct CommandSafetyConfig;
class Dds;
struct DdsStatus;
class GeofenceManager;
struct EndpointState;
class InputProjector;
class GlobalPlanTask;
class GoalPlanController;
class GoalRuntime;
class MotionStop;
class InspectionRuntimeController;
class InspectionCommandCoordinator;
class TeleopTick;
class AutonomyTick;
class RollingSegmentLifecycle;
class RollingSegmentEffectCoordinator;
class NavStatusPublisher;
class ControlLoopHealth;
class OperatorMotionAuthority;
class CommandIngress;
class NavigationStateTracker;
class InspectionStatusFileWriter;
class SemanticViewQuery;

/// All external state the endpoint main-loop needs. Constructed once in
/// main() after the controllers are wired; the loop reads/writes through
/// these references and value members.
struct LoopContext {
  // Runtime mode switches update control_mode, map, and safety limits cleanly.
  CliConfig &cfg;
  CommandSafetyConfig &safety_config;
  bool operator_motion_interface_enabled;

  // -- Core objects ---------------------------------------------------------
  Dds &dds;
  DdsStatus &dds_status;
  EndpointState &state;
  lingtu::nav::navigation::Executor &executor;
  GeofenceManager &geofence;
  InspectionStatusFileWriter &inspection_status_writer;
  lingtu::nav::inspection::Store *inspection_checkpoint_store;
  lingtu::nav::inspection::InspectionTaskEventOutbox &inspection_task_event_outbox;

  // -- Controllers ----------------------------------------------------------
  InputProjector &inputs;
  GlobalPlanTask &plan_preview;
  GoalPlanController &goal_plan;
  GoalRuntime &goal_runtime;
  MotionStop &motion_stop;
  InspectionRuntimeController &inspection_runtime;
  InspectionCommandCoordinator &inspection_command_coordinator;
  TeleopTick &teleop_tick;
  AutonomyTick &autonomy_tick;
  RollingSegmentLifecycle &rolling_segment;
  RollingSegmentEffectCoordinator &rolling_segment_effect_coordinator;
  NavStatusPublisher &nav_status;
  ControlLoopHealth &control_loop_health;
  OperatorMotionAuthority &operator_motion_authority;
  CommandIngress &command_ingress;
  NavigationStateTracker &navigation_state;

  // -- Callbacks wired in the setup phase -----------------------------------
  std::function<GoalPlanMapIdentityResult()> current_map_identity;
  std::function<void()> sync_goal_plan_diagnostics;

  // -- Timing (current_timing is shared with setup-phase lambdas) -----------
  TimingDiagnostics *&current_timing;
  SemanticViewQuery *semantic_view_query{nullptr};
  std::function<void(const std::string &)> hold{};
  std::function<std::pair<bool, std::string>(const CommandPayload &)> configure_mode{};
  std::function<std::pair<bool, std::string>(const CommandPayload &)> prewarm_map{};
};

/// Run the main while(running) loop and the post-loop shutdown sequence.
/// Returns the process exit code (0 = clean, 1 = shutdown failure).
int runLoop(LoopContext &ctx, const std::atomic_bool &running);

}  // namespace lingtu::nav::endpoint
