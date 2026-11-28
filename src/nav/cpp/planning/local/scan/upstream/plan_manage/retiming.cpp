// Trajectory timing and feasibility extracted from LingTu's SCAN manager.
// Upstream base: SCAN-Planner 348e8a590a50a5a6bbab8d8c6dcfd171f009be26.
// Exact physical boundaries and constrained refinement are local adaptations.
// SPDX-License-Identifier: Apache-2.0

#include "planning/local/scan/upstream/plan_manage/planner_manager.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "lingtu_nav_core.h"

namespace nav_kernel::local::scan::upstream {
namespace {

static_assert(sizeof(Eigen::Vector3d) == 3 * sizeof(double),
              "Eigen::Vector3d must be tightly packed 3 doubles for Rust FFI");

LtScanBsplineView positionBsplineView(const UniformBspline &spline) noexcept {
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

void applyOptOutput(const LtScanOptSolveOutput &out, OptimizationDebug &debug) {
  debug = {};
  debug.reason = lt_scan_opt_reason_str(out.reason_code);
  debug.optimizerReturnCodeValid = out.optimizer_return_code_valid != 0U;
  debug.optimizerReturnCode = out.optimizer_return_code;
  debug.collisionValid = out.collision_valid != 0U;
  debug.collisionPosition = Eigen::Vector3d(
      out.collision_position[0], out.collision_position[1], out.collision_position[2]);
  debug.collisionTimeS = out.collision_time_s;
  debug.collisionState = out.collision_state;
}

}  // namespace

void SCANPlannerManager::setSplineBoundary(
    Eigen::MatrixXd &controls, const double interval,
    const Eigen::Vector3d &start, const Eigen::Vector3d &target,
    const std::vector<Eigen::Vector3d> &derivatives) {
  (void)lt_scan_bspline_set_boundary_3d(
      controls.data(), static_cast<std::size_t>(controls.cols()), interval,
      start.data(), target.data(), derivatives[0].data());
}

double SCANPlannerManager::dynamicTimeRatio(
    const UniformBspline &position, const PlanParameters &params) {
  const LtScanBsplineView view = positionBsplineView(position);
  return lt_scan_bspline_dynamic_time_ratio_3d(
      &view, params.max_vel_, params.max_acc_, params.max_body_vx_,
      params.max_body_vy_, params.body_yaw_.has_value() ? 1U : 0U,
      params.body_yaw_.value_or(0.0));
}

bool SCANPlannerManager::retime(
    UniformBspline &pos, const Eigen::Vector3d &start_pt,
    const Eigen::Vector3d &local_target_pt,
    std::vector<Eigen::Vector3d> &start_end_derivatives, double &ts,
    bool preserveBoundary) {
  const Eigen::MatrixXd &inCtrl = pos.controlPoints();
  const Eigen::VectorXd &inKnots = pos.knots();

  LtScanRetimeInput inp{};
  for (int i = 0; i < 3; ++i) {
    inp.start_pt[i] = start_pt(i);
    inp.target_pt[i] = local_target_pt(i);
  }
  for (int k = 0; k < 4; ++k) {
    inp.start_end_derivs[3 * k] = start_end_derivatives[k].x();
    inp.start_end_derivs[3 * k + 1] = start_end_derivatives[k].y();
    inp.start_end_derivs[3 * k + 2] = start_end_derivatives[k].z();
  }
  inp.max_vel = pp_.max_vel_;
  inp.max_acc = pp_.max_acc_;
  inp.vel_tolerance = pp_.vel_tolerance_;
  inp.acc_tolerance = pp_.acc_tolerance_;
  inp.feasibility_tolerance = pp_.feasibility_tolerance_;
  inp.max_body_vx = pp_.max_body_vx_;
  inp.max_body_vy = pp_.max_body_vy_;
  inp.body_yaw = pp_.body_yaw_.value_or(0.0);
  inp.has_body_yaw = pp_.body_yaw_.has_value() ? 1U : 0U;
  inp.preserve_boundary = preserveBoundary ? 1U : 0U;
  inp.opt_order = optimizer_params_.order;
  inp.opt_max_vel = optimizer_params_.max_vel;
  inp.opt_max_acc = optimizer_params_.max_acc;
  inp.opt_lambda1 = optimizer_params_.lambda_smooth;
  inp.opt_lambda3 = optimizer_params_.lambda_feasibility;
  inp.opt_lambda4 = optimizer_params_.lambda_fitness;
  inp.opt_heading_preview_time_s = std::max(0.0, optimizer_params_.heading_preview_time_s);
  inp.grid_handle = grid_map_ != nullptr ? grid_map_->rustGridHandle() : nullptr;

  std::size_t cap = std::max<std::size_t>(static_cast<std::size_t>(inCtrl.cols()) + 16U, 64U);
  Eigen::MatrixXd outCtrl(3, static_cast<Eigen::Index>(cap));
  LtScanRetimeOutput out{};
  int rc = lt_scan_plan_retime(
      retime_workspace_, &inp, inCtrl.data(), static_cast<std::size_t>(inCtrl.cols()),
      inKnots.data(), static_cast<std::size_t>(inKnots.size()), ts,
      outCtrl.data(), cap, &out);
  if (rc == -2 && out.out_cols > 0U) {
    cap = out.out_cols;
    outCtrl.resize(3, static_cast<Eigen::Index>(cap));
    rc = lt_scan_plan_retime(
        retime_workspace_, &inp, inCtrl.data(), static_cast<std::size_t>(inCtrl.cols()),
        inKnots.data(), static_cast<std::size_t>(inKnots.size()), ts,
        outCtrl.data(), cap, &out);
  }
  if (rc != 0) return false;

  Eigen::MatrixXd finalCtrl =
      outCtrl.leftCols(static_cast<Eigen::Index>(out.out_cols));
  ts = out.out_interval;

  if (out.has_opt_output != 0U) {
    applyOptOutput(out.opt_output, static_cast<OptimizationDebug &>(rebound_debug_));
  }
  if (out.stage_code != LT_SCAN_RETIME_STAGE_NONE) {
    rebound_debug_.stage = lt_scan_retime_stage_str(out.stage_code);
  }
  if (out.retime_reason_code != LT_SCAN_RETIME_REASON_NONE) {
    rebound_debug_.reason = lt_scan_retime_reason_str(out.retime_reason_code);
  }
  if (out.dynamic_violation.kind != 0) {
    rebound_debug_.dynamicViolationValid = true;
    rebound_debug_.dynamicQuantity =
        out.dynamic_violation.kind == 1 ? "speed" : "acceleration";
    rebound_debug_.dynamicValue = out.dynamic_violation.value;
    rebound_debug_.dynamicLimit = out.dynamic_violation.limit;
    rebound_debug_.dynamicTimeS = out.dynamic_violation.time_s;
  }
  if (out.has_candidate != 0U) {
    rebound_debug_.candidateControlPoints = finalCtrl;
    rebound_debug_.candidateIntervalS = out.candidate_interval_s;
  }
  if (out.success == 0U) {
    return false;
  }

  pos = UniformBspline(finalCtrl, 3, ts);
  pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
  return true;
}

bool SCANPlannerManager::refineTrajAlgo(
    UniformBspline &traj,
    std::vector<Eigen::Vector3d> &start_end_derivative, double ratio,
    double &ts, Eigen::MatrixXd &optimal_control_points) {
  Eigen::MatrixXd ctrl_pts;
  reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts);
  traj = UniformBspline(ctrl_pts, 3, ts);

  const double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
  bspline_optimizer_rebound_->ref_pts_.clear();
  for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step) {
    bspline_optimizer_rebound_->ref_pts_.push_back(traj.evaluateDeBoorT3d(t));
  }

  return bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(
      ctrl_pts, ts, optimal_control_points);
}

bool SCANPlannerManager::checkDynamicFeasibility(
    UniformBspline position_traj) {
  const double vel_limit = pp_.max_vel_ + pp_.vel_tolerance_;
  const double acc_limit = pp_.max_acc_ + pp_.acc_tolerance_;
  const LtScanBsplineView view = positionBsplineView(position_traj);
  LtScanDynamicViolation violation{};
  if (lt_scan_bspline_check_dynamic_feasibility_3d(&view, vel_limit, acc_limit,
                                                   &violation) != 0) {
    return true;
  }
  rebound_debug_.stage = "dynamic_feasibility";
  rebound_debug_.reason = violation.kind == 1 ? "speed_limit_exceeded"
                                              : "acceleration_limit_exceeded";
  rebound_debug_.dynamicViolationValid = true;
  rebound_debug_.dynamicQuantity =
      violation.kind == 1 ? "speed" : "acceleration";
  rebound_debug_.dynamicValue = violation.value;
  rebound_debug_.dynamicLimit = violation.limit;
  rebound_debug_.dynamicTimeS = violation.time_s;
  return false;
}

void SCANPlannerManager::reparamBspline(
    UniformBspline &bspline,
    std::vector<Eigen::Vector3d> &start_end_derivative, double ratio,
    Eigen::MatrixXd &ctrl_pts, double &dt) {
  const LtScanBsplineView view = positionBsplineView(bspline);
  std::size_t cap = std::max<std::size_t>(static_cast<std::size_t>(bspline.controlPoints().cols()) + 16U, 64U);
  Eigen::MatrixXd buf(3, static_cast<Eigen::Index>(cap));
  std::size_t outCols = 0U;
  int rc = lt_scan_plan_reparam_bspline_3d(
      &view, start_end_derivative[0].data(), ratio, buf.data(), cap, &outCols, &dt);
  if (rc == -2 && outCols > 0U) {
    buf.resize(3, static_cast<Eigen::Index>(outCols));
    rc = lt_scan_plan_reparam_bspline_3d(
        &view, start_end_derivative[0].data(), ratio, buf.data(), outCols, &outCols, &dt);
  }
  if (rc == 0 && outCols > 0U) {
    ctrl_pts = buf.leftCols(static_cast<Eigen::Index>(outCols));
  }
}

}  // namespace nav_kernel::local::scan::upstream
