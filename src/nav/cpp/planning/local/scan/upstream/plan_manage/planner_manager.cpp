// Ported from SCAN-Planner plan_manage/planner_manager.cpp at
// commit 348e8a590a50a5a6bbab8d8c6dcfd171f009be26.
// ROS setup, time, logging and visualization are replaced by C++ values.
// SPDX-License-Identifier: Apache-2.0

#include "planning/local/scan/upstream/plan_manage/planner_manager.h"
#include "planning/local/scan/upstream/plan_manage/seed.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <utility>

#include "lingtu_nav_core.h"

namespace nav_kernel::local::scan::upstream {
namespace {

static_assert(sizeof(Eigen::Vector3d) == 3 * sizeof(double),
              "Eigen::Vector3d must be tightly packed 3 doubles for Rust FFI");

Eigen::Vector3i searchPoolSize(double resolution) {
  std::int32_t out[3]{100, 100, 100};
  (void)lt_scan_plan_search_pool_size(resolution, out);
  return Eigen::Vector3i(out[0], out[1], out[2]);
}

LtScanBsplineView makeBsplineView(const UniformBspline &spline) noexcept {
  const Eigen::MatrixXd &ctrl = spline.controlPoints();
  const Eigen::VectorXd &knots = spline.knots();
  const std::int32_t cols = static_cast<std::int32_t>(ctrl.cols());
  const std::int32_t knotsLen = static_cast<std::int32_t>(knots.size());
  const std::int32_t degree = knotsLen - cols - 1;
  LtScanBsplineView view{};
  view.controls = ctrl.size() > 0 ? ctrl.data() : nullptr;
  view.rows = static_cast<std::int32_t>(ctrl.rows());
  view.cols = cols;
  view.degree = degree;
  view.last_knot = knotsLen - 1;
  view.knots = knots.size() > 0 ? knots.data() : nullptr;
  view.knots_len = knotsLen;
  view.interval = spline.getInterval();
  view.uniform_step = 0.0;
  view.uniform_knots = 0U;
  return view;
}

std::vector<Eigen::Vector3d> subdivideWaypoints(
    const std::vector<Eigen::Vector3d> &points, double distThresh) {
  if (points.empty()) return {};
  std::vector<Eigen::Vector3d> out(std::max<std::size_t>(points.size() * 2U + 16U, 64U));
  std::size_t count = 0U;
  int rc = lt_scan_plan_subdivide_waypoints(
      points[0].data(), points.size(), distThresh, out[0].data(), out.size(), &count);
  if (rc == -2 && count > 0U) {
    out.resize(count);
    rc = lt_scan_plan_subdivide_waypoints(
        points[0].data(), points.size(), distThresh, out[0].data(), out.size(), &count);
  }
  if (rc != 0) return points;
  out.resize(count);
  return out;
}

}  // namespace

SCANPlannerManager::SCANPlannerManager()
    : retime_workspace_(lt_scan_opt_workspace_create()) {}

SCANPlannerManager::~SCANPlannerManager() {
  lt_scan_opt_workspace_destroy(retime_workspace_);
  retime_workspace_ = nullptr;
}

SCANPlannerManager::SCANPlannerManager(SCANPlannerManager &&other) noexcept
    : pp_(std::move(other.pp_)),
      local_data_(std::move(other.local_data_)),
      global_data_(std::move(other.global_data_)),
      grid_map_(std::move(other.grid_map_)),
      bspline_optimizer_rebound_(std::move(other.bspline_optimizer_rebound_)),
      optimizer_params_(other.optimizer_params_),
      retime_workspace_(std::exchange(other.retime_workspace_, nullptr)),
      timeSource_(std::move(other.timeSource_)),
      continuous_failures_count_(other.continuous_failures_count_),
      rebound_debug_(std::move(other.rebound_debug_)),
      reference_waypoints_(std::move(other.reference_waypoints_)),
      reference_progress_(other.reference_progress_) {}

SCANPlannerManager &SCANPlannerManager::operator=(SCANPlannerManager &&other) noexcept {
  if (this != &other) {
    lt_scan_opt_workspace_destroy(retime_workspace_);
    pp_ = std::move(other.pp_);
    local_data_ = std::move(other.local_data_);
    global_data_ = std::move(other.global_data_);
    grid_map_ = std::move(other.grid_map_);
    bspline_optimizer_rebound_ = std::move(other.bspline_optimizer_rebound_);
    optimizer_params_ = other.optimizer_params_;
    retime_workspace_ = std::exchange(other.retime_workspace_, nullptr);
    timeSource_ = std::move(other.timeSource_);
    continuous_failures_count_ = other.continuous_failures_count_;
    rebound_debug_ = std::move(other.rebound_debug_);
    reference_waypoints_ = std::move(other.reference_waypoints_);
    reference_progress_ = other.reference_progress_;
  }
  return *this;
}

void SCANPlannerManager::setTimeSource(std::function<double()> timeSource) {
  timeSource_ = std::move(timeSource);
}

double SCANPlannerManager::currentTimeS(const double fallback) const {
  return timeSource_ ? timeSource_() : fallback;
}

void SCANPlannerManager::initPlanModules(
    const PlanParameters &planParams,
    const BsplineOptimizerParams &optimizerParams, GridMap::Ptr gridMap) {
  // Retain the search node pool while replacing per-plan optimizer state.
  auto search = bspline_optimizer_rebound_
      ? std::move(bspline_optimizer_rebound_->a_star_) : std::make_shared<AStar>();
  pp_ = planParams;
  optimizer_params_ = optimizerParams;
  local_data_ = {};
  global_data_ = {};
  grid_map_ = std::move(gridMap);
  timeSource_ = {};
  continuous_failures_count_ = 0;
  rebound_debug_ = {};
  reference_waypoints_.clear();
  reference_progress_ = 0.0;

  bspline_optimizer_rebound_ = std::make_unique<BsplineOptimizer>();
  bspline_optimizer_rebound_->setParam(optimizerParams);
  bspline_optimizer_rebound_->setEnvironment(grid_map_);
  bspline_optimizer_rebound_->a_star_ = std::move(search);
  bspline_optimizer_rebound_->a_star_->initGridMap(
      grid_map_, searchPoolSize(grid_map_ ? grid_map_->getResolution() : 0.0));
}

void SCANPlannerManager::updatePlanParameters(
    const PlanParameters &planParams,
    const BsplineOptimizerParams &optimizerParams) {
  pp_ = planParams;
  optimizer_params_ = optimizerParams;
  bspline_optimizer_rebound_->setParam(optimizerParams);
}

bool SCANPlannerManager::reboundReplan(
    Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
    Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
    Eigen::Vector3d local_target_vel, bool flag_polyInit,
    bool flag_randomPolyTraj, double nowS,
    std::optional<std::pair<double, double>> referenceInterval) {
  const std::uint64_t attemptId = rebound_debug_.attemptId + 1U;
  rebound_debug_ = {};
  rebound_debug_.attemptId = attemptId;
  rebound_debug_.attempted = true;
  rebound_debug_.stage = "initialization";
  rebound_debug_.startPosition = start_pt;
  rebound_debug_.startVelocity = start_vel;
  rebound_debug_.startAcceleration = start_acc;
  rebound_debug_.targetPosition = local_target_pt;
  rebound_debug_.targetVelocity = local_target_vel;
  rebound_debug_.polyInit = flag_polyInit;
  rebound_debug_.randomPolyInit = flag_randomPolyTraj;
  // Exact rest boundaries let time dilation preserve a collision-free curve.
  const bool preserveBoundary = pp_.motion_intent_ || pp_.preserve_boundary_ ||
      (local_target_pt - start_pt).norm() <= pp_.ctrl_pt_dist ||
      start_vel.norm() > pp_.max_vel_ ||
      (start_vel.squaredNorm() == 0.0 && start_acc.squaredNorm() == 0.0 &&
       local_target_vel.squaredNorm() == 0.0);
  if ((start_pt - local_target_pt).norm() < 1e-3) {
    rebound_debug_.reason = "target_too_close";
    ++continuous_failures_count_;
    return false;
  }

  double ts = (start_pt - local_target_pt).norm() > 0.1
                  ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.2
                  : pp_.ctrl_pt_dist / pp_.max_vel_ * 5.0;
  std::vector<Eigen::Vector3d> point_set;
  std::vector<Eigen::Vector3d> start_end_derivatives(4);
  static bool flag_first_call = true;
  static bool flag_force_polynomial = false;
  bool flag_regenerate = false;
  do {
    point_set.clear();
    flag_regenerate = false;

    if (flag_first_call || flag_polyInit || flag_force_polynomial) {
      flag_first_call = false;
      flag_force_polynomial = false;

      LtScanReboundPolySeedInput inp{};
      for (int i = 0; i < 3; ++i) {
        inp.start_pt[i] = start_pt(i);
        inp.start_vel[i] = start_vel(i);
        inp.start_acc[i] = start_acc(i);
        inp.target_pt[i] = local_target_pt(i);
        inp.target_vel[i] = local_target_vel(i);
      }
      inp.max_vel = pp_.max_vel_;
      inp.max_acc = pp_.max_acc_;
      inp.max_jerk = pp_.max_jerk_;
      inp.ctrl_pt_dist = pp_.ctrl_pt_dist;
      inp.initial_ts = ts;
      inp.rand_h = flag_randomPolyTraj
          ? static_cast<double>(std::rand()) / RAND_MAX : 0.5;
      inp.rand_v = flag_randomPolyTraj
          ? static_cast<double>(std::rand()) / RAND_MAX : 0.5;
      inp.continuous_failures_count = continuous_failures_count_;
      inp.preserve_boundary = preserveBoundary ? 1U : 0U;
      inp.random_poly_traj = flag_randomPolyTraj ? 1U : 0U;

      point_set.resize(256U);
      std::size_t count = 0U;
      int rc = lt_scan_plan_rebound_poly_seed(
          &inp, point_set[0].data(), point_set.size(), &count,
          start_end_derivatives[0].data(), &ts);
      if (rc == -2 && count > 0U) {
        point_set.resize(count);
        rc = lt_scan_plan_rebound_poly_seed(
            &inp, point_set[0].data(), point_set.size(), &count,
            start_end_derivatives[0].data(), &ts);
      }
      if (rc != 0) {
        ++continuous_failures_count_;
        return false;
      }
      point_set.resize(count);
    } else {
      LtScanReboundContSeedInput inp{};
      inp.pos_view = makeBsplineView(local_data_.position_traj_);
      inp.vel_view = makeBsplineView(local_data_.velocity_traj_);
      inp.acc_view = makeBsplineView(local_data_.acceleration_traj_);
      inp.t_cur = currentTimeS(nowS) - local_data_.start_time_;
      inp.duration = local_data_.duration_;
      inp.ts = ts;
      for (int i = 0; i < 3; ++i) {
        inp.target_pt[i] = local_target_pt(i);
        inp.target_vel[i] = local_target_vel(i);
      }
      inp.max_vel = pp_.max_vel_;
      inp.ctrl_pt_dist = pp_.ctrl_pt_dist;
      inp.planning_horizon = pp_.planning_horizon_;

      point_set.resize(256U);
      std::size_t count = 0U;
      std::uint8_t forcePoly = 0U;
      int rc = lt_scan_plan_rebound_cont_seed(
          &inp, point_set[0].data(), point_set.size(), &count,
          start_end_derivatives[0].data(), &forcePoly);
      if (rc == -2 && count > 0U) {
        point_set.resize(count);
        rc = lt_scan_plan_rebound_cont_seed(
            &inp, point_set[0].data(), point_set.size(), &count,
            start_end_derivatives[0].data(), &forcePoly);
      }
      if (rc == 1) {
        rebound_debug_.reason = "continuation_empty";
        ++continuous_failures_count_;
        return false;
      }
      if (rc != 0) {
        ++continuous_failures_count_;
        return false;
      }
      point_set.resize(count);
      if (forcePoly != 0U) {
        flag_force_polynomial = true;
        flag_regenerate = true;
      }
    }
  } while (flag_regenerate);

  if (preserveBoundary) {
    // Preserve the caller's physical boundary exactly. Evaluating the fitted
    // seed can leave a nonzero round-off acceleration and select the wrong
    // retiming model even though the measured boundary acceleration is zero.
    start_end_derivatives[0] = start_vel;
    start_end_derivatives[1] = local_target_vel;
    start_end_derivatives[2] = start_acc;
    start_end_derivatives[3].setZero();
  }
  double referenceProgress = reference_progress_;
  if (!referenceInterval || !seed::applyReferenceSeed(
          point_set, ts, global_data_, *referenceInterval, start_pt,
          start_end_derivatives[0], local_target_pt, pp_.ctrl_pt_dist,
          !pp_.motion_intent_ ? &reference_waypoints_ : nullptr,
          grid_map_.get(), flag_randomPolyTraj, referenceProgress))
    seed::applyLinearZReference(point_set, start_pt(2), local_target_pt(2));

  Eigen::MatrixXd ctrl_pts;
  UniformBspline::parameterizeToBspline(ts, point_set,
                                        start_end_derivatives, ctrl_pts);
  if (preserveBoundary)
    setSplineBoundary(ctrl_pts, ts, start_pt, local_target_pt,
                      start_end_derivatives);

  bspline_optimizer_rebound_->a_star_->initGridMap(
      grid_map_, searchPoolSize(grid_map_ ? grid_map_->getResolution() : 0.0));
  bspline_optimizer_rebound_->initControlPoints(ctrl_pts, true);

  const bool flag_step_1_success =
      bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
  static_cast<OptimizationDebug &>(rebound_debug_) =
      bspline_optimizer_rebound_->optimizationDebug();
  rebound_debug_.stage = "rebound_optimization";
  if (!flag_step_1_success) {
    rebound_debug_.candidateControlPoints = ctrl_pts;
    rebound_debug_.candidateIntervalS = ts;
    ++continuous_failures_count_;
    return false;
  }

  UniformBspline pos(ctrl_pts, 3, ts);
  if (flag_randomPolyTraj &&
      !bspline_optimizer_rebound_->checkTrajectoryCollisionFree(pos, true)) {
    static_cast<OptimizationDebug &>(rebound_debug_) =
        bspline_optimizer_rebound_->optimizationDebug();
    rebound_debug_.candidateControlPoints = ctrl_pts;
    rebound_debug_.candidateIntervalS = ts;
    rebound_debug_.stage = "rebound_optimization";
    rebound_debug_.reason = "random_tail_collision";
    ++continuous_failures_count_;
    return false;
  }
  if (!pp_.motion_intent_ && reference_waypoints_.size() >= 2U) {
    const LtScanBsplineView posView = makeBsplineView(pos);
    if (lt_scan_plan_check_deadend_retreat(
            &posView, start_pt.data(), local_target_pt.data(),
            reference_waypoints_[0].data(), reference_waypoints_.size()) == 1) {
      rebound_debug_.candidateControlPoints = ctrl_pts;
      rebound_debug_.candidateIntervalS = ts;
      rebound_debug_.stage = "detour_horizon";
      rebound_debug_.reason = "reference_deadend_retreat";
      ++continuous_failures_count_;
      return false;
    }
  }
  if (!retime(pos, start_pt, local_target_pt, start_end_derivatives, ts, preserveBoundary)) {
    ++continuous_failures_count_;
    return false;
  }

  if (pp_.motion_intent_heading_) {
    const LtScanBsplineView posView = makeBsplineView(pos);
    if (lt_scan_plan_check_motion_intent_reverses(
            &posView, start_pt.data(), *pp_.motion_intent_heading_,
            grid_map_->getResolution()) == 1) {
      rebound_debug_.stage = "motion_intent_direction";
      rebound_debug_.reason = "motion_intent_reverses";
      ++continuous_failures_count_;
      return false;
    }
  }

  reference_progress_ = referenceProgress;
  updateTrajInfo(pos, currentTimeS(nowS));
  continuous_failures_count_ = 0;
  rebound_debug_.success = true;
  rebound_debug_.stage = "complete";
  rebound_debug_.reason = "accepted";
  rebound_debug_.collisionValid = false;
  rebound_debug_.dynamicViolationValid = false;
  return true;
}

bool SCANPlannerManager::decelerate(const Eigen::Vector3d &position,
                                    const Eigen::Vector3d &velocity,
                                    const Eigen::Vector3d &acceleration,
                                    double cruiseTimeS, double nowS,
                                    double &transitionEndS) {
  if (!grid_map_) return false;
  LtScanDecelerateInput inp{};
  for (int i = 0; i < 3; ++i) {
    inp.position[i] = position(i);
    inp.velocity[i] = velocity(i);
    inp.acceleration[i] = acceleration(i);
  }
  inp.cruise_time_s = cruiseTimeS;
  inp.max_vel = pp_.max_vel_;
  inp.max_acc = pp_.max_acc_;
  inp.max_jerk = pp_.max_jerk_;
  inp.max_body_vx = pp_.max_body_vx_;
  inp.max_body_vy = pp_.max_body_vy_;
  inp.body_yaw = pp_.body_yaw_.value_or(0.0);
  inp.has_body_yaw = pp_.body_yaw_.has_value() ? 1U : 0U;
  inp.grid_handle = grid_map_->rustGridHandle();

  std::size_t cap = 64U;
  Eigen::MatrixXd buf(3, static_cast<Eigen::Index>(cap));
  LtScanDecelerateOutput out{};
  int rc = lt_scan_plan_decelerate(&inp, buf.data(), cap, &out);
  if (rc == -2 && out.cols > 0U) {
    cap = out.cols;
    buf.resize(3, static_cast<Eigen::Index>(cap));
    rc = lt_scan_plan_decelerate(&inp, buf.data(), cap, &out);
  }
  if (rc != 1) return false;

  const Eigen::MatrixXd controls = buf.leftCols(static_cast<Eigen::Index>(out.cols));
  transitionEndS = out.transition_end_s;
  updateTrajInfo(UniformBspline(controls, 3, out.interval), nowS);
  return true;
}

bool SCANPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos,
                                       double nowS) {
  Eigen::MatrixXd control_points(3, 6);
  for (int i = 0; i < 6; ++i) {
    control_points.col(i) = stop_pos;
  }
  updateTrajInfo(UniformBspline(control_points, 3, 1.0),
                 currentTimeS(nowS));
  return true;
}

bool SCANPlannerManager::planGlobalTrajWaypoints(
    const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
    const Eigen::Vector3d &start_acc,
    const std::vector<Eigen::Vector3d> &waypoints,
    const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
    double nowS) {
  if (waypoints.empty()) {
    return false;
  }

  std::vector<Eigen::Vector3d> points;
  points.reserve(waypoints.size() + 1U);
  points.push_back(start_pos);
  points.insert(points.end(), waypoints.begin(), waypoints.end());

  double total_len = 0.0;
  for (std::size_t i = 0; i + 1U < points.size(); ++i) {
    total_len += (points[i + 1U] - points[i]).norm();
  }

  const double dist_thresh = std::max(total_len / 8.0, 4.0);
  const std::vector<Eigen::Vector3d> inter_points = subdivideWaypoints(points, dist_thresh);

  const int pt_num = static_cast<int>(inter_points.size());
  Eigen::MatrixXd pos(3, pt_num);
  for (int i = 0; i < pt_num; ++i) {
    pos.col(i) = inter_points[static_cast<std::size_t>(i)];
  }

  const Eigen::VectorXd time = seed::referenceDurations(
      inter_points, start_vel, end_vel, pp_.max_vel_, pp_.max_acc_);

  PolynomialTraj gl_traj;
  if (pos.cols() >= 3) {
    gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel,
                                          start_acc, end_acc, time);
  } else if (pos.cols() == 2) {
    gl_traj = PolynomialTraj::one_segment_traj_gen(
        start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc,
        time(0));
  } else {
    return false;
  }

  global_data_.setGlobalTraj(gl_traj, currentTimeS(nowS));
  reference_waypoints_ = inter_points;
  reference_progress_ = 0.0;
  return true;
}

bool SCANPlannerManager::planGlobalTraj(
    const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
    const Eigen::Vector3d &start_acc, const Eigen::Vector3d &end_pos,
    const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
    double nowS) {
  const std::vector<Eigen::Vector3d> inter_points =
      subdivideWaypoints({start_pos, end_pos}, 4.0);

  const int pt_num = static_cast<int>(inter_points.size());
  Eigen::MatrixXd pos(3, pt_num);
  for (int i = 0; i < pt_num; ++i) {
    pos.col(i) = inter_points[static_cast<std::size_t>(i)];
  }

  Eigen::VectorXd time(pt_num - 1);
  for (int i = 0; i < pt_num - 1; ++i) {
    time(i) = (pos.col(i + 1) - pos.col(i)).norm() / pp_.max_vel_;
  }
  time(0) *= 2.0;
  time(time.rows() - 1) *= 2.0;

  PolynomialTraj gl_traj;
  if (pos.cols() >= 3) {
    gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel,
                                          start_acc, end_acc, time);
  } else if (pos.cols() == 2) {
    gl_traj = PolynomialTraj::one_segment_traj_gen(
        start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0));
  } else {
    return false;
  }

  global_data_.setGlobalTraj(gl_traj, currentTimeS(nowS));
  reference_waypoints_.clear();
  reference_progress_ = 0.0;
  return true;
}

void SCANPlannerManager::updateTrajInfo(
    const UniformBspline &position_traj, double nowS) {
  local_data_.start_time_ = nowS;
  local_data_.position_traj_ = position_traj;
  local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
  local_data_.acceleration_traj_ =
      local_data_.velocity_traj_.getDerivative();
  local_data_.start_pos_ =
      local_data_.position_traj_.evaluateDeBoorT(0.0);
  local_data_.duration_ = local_data_.position_traj_.getTimeSum();
  ++local_data_.traj_id_;
}

}  // namespace nav_kernel::local::scan::upstream
