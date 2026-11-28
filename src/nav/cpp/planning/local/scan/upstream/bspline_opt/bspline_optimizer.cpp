#include "planning/local/scan/upstream/bspline_opt/bspline_optimizer.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "lingtu_nav_core.h"

using std::vector;

namespace nav_kernel::local::scan::upstream {
namespace {

static_assert(sizeof(Eigen::Vector3d) == 3 * sizeof(double),
              "Eigen::Vector3d must be tightly packed 3 doubles for Rust FFI slice view");

void applySolveOutput(const LtScanOptSolveOutput &out, OptimizationDebug &debug) {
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

LtScanBsplineView makeBsplineView(const Eigen::MatrixXd &controls,
                                  const Eigen::VectorXd &knots,
                                  double interval) noexcept {
  const int cols = static_cast<int>(controls.cols());
  const int knotsLen = static_cast<int>(knots.size());
  const int degree = knotsLen - cols - 1;
  const int lastKnot = knotsLen - 1;
  bool uniform = false;
  double uniformStep = 0.0;
  if (knotsLen >= 2 && degree >= 0 && lastKnot >= 2 * degree) {
    const double step = knots(1) - knots(0);
    if (std::isfinite(step) && step > 0.0) {
      const double tol = 1e-12 * std::max(1.0, step);
      uniform = true;
      for (int i = 2; i < knotsLen; ++i) {
        if (std::abs((knots(i) - knots(i - 1)) - step) > tol) {
          uniform = false;
          break;
        }
      }
      if (uniform) uniformStep = step;
    }
  }
  LtScanBsplineView view{};
  view.controls = controls.size() > 0 ? controls.data() : nullptr;
  view.rows = static_cast<std::int32_t>(controls.rows());
  view.cols = static_cast<std::int32_t>(cols);
  view.degree = static_cast<std::int32_t>(degree);
  view.last_knot = static_cast<std::int32_t>(lastKnot);
  view.knots = knotsLen > 0 ? knots.data() : nullptr;
  view.knots_len = static_cast<std::int32_t>(knotsLen);
  view.interval = interval;
  view.uniform_step = uniformStep;
  view.uniform_knots = uniform ? 1U : 0U;
  return view;
}

std::int32_t astarBridge(void *ctx, double stepSize, const double startXyz[3],
                         const double endXyz[3], double *pathXyzOut,
                         std::size_t pathCap, std::size_t *pathLenOut) {
  auto *astar = static_cast<AStar *>(ctx);
  if (astar == nullptr || startXyz == nullptr || endXyz == nullptr || pathLenOut == nullptr) {
    return 1;
  }
  const Eigen::Vector3d start(startXyz[0], startXyz[1], startXyz[2]);
  const Eigen::Vector3d end(endXyz[0], endXyz[1], endXyz[2]);
  const AStarResult ret = astar->search(stepSize, start, end);
  if (ret == AStarResult::Success) {
    const auto path = astar->path();
    const std::size_t count = std::min(path.size(), pathCap);
    *pathLenOut = count;
    if (pathXyzOut != nullptr) {
      for (std::size_t i = 0; i < count; ++i) {
        pathXyzOut[3 * i] = path[i].x();
        pathXyzOut[3 * i + 1] = path[i].y();
        pathXyzOut[3 * i + 2] = path[i].z();
      }
    }
    return 0;
  }
  *pathLenOut = 0;
  return ret == AStarResult::SearchError ? 2 : 1;
}

void resolveAStarBackend(AStar *astar, LtScanAStarHandle *&handleOut,
                         LtScanAStarSearchCallback &cbOut, void *&ctxOut) noexcept {
  handleOut = nullptr;
  cbOut = nullptr;
  ctxOut = nullptr;
  if (astar == nullptr) return;
  if (astar->hasCustomTimeSource() || astar->rustHandle() == nullptr) {
    cbOut = &astarBridge;
    ctxOut = astar;
  } else {
    handleOut = astar->rustHandle();
  }
}

}  // namespace

BsplineOptimizer::BsplineOptimizer()
    : rust_workspace_(lt_scan_opt_workspace_create()) {}

BsplineOptimizer::~BsplineOptimizer() {
  lt_scan_opt_workspace_destroy(rust_workspace_);
  rust_workspace_ = nullptr;
}

void BsplineOptimizer::setParam(const BsplineOptimizerParams &params) {
  lambda1_ = params.lambda_smooth;
  lambda2_ = params.lambda_collision;
  lambda3_ = params.lambda_feasibility;
  lambda4_ = params.lambda_fitness;

  dist0_ = params.dist0;
  max_vel_ = params.max_vel;
  max_acc_ = params.max_acc;
  heading_preview_time_s_ = std::max(0.0, params.heading_preview_time_s);

  order_ = params.order;
}

void BsplineOptimizer::setEnvironment(const GridMap::Ptr &env) {
  this->grid_map_ = env;
}

void BsplineOptimizer::setControlPoints(const Eigen::MatrixXd &points) {
  cps_.points = points;
}

void BsplineOptimizer::setBsplineInterval(const double &ts) {
  bspline_interval_ = ts;
}

void BsplineOptimizer::syncReboundGuides() {
  const std::size_t n_cols = static_cast<std::size_t>(std::max(0, cps_.size));
  flat_pair_offsets_.resize(n_cols + 1U);
  std::size_t total_pairs = 0U;
  for (std::size_t i = 0U; i < n_cols && i < cps_.direction.size(); ++i) {
    total_pairs += cps_.direction[i].size();
  }
  flat_base_dirs_.clear();
  flat_base_dirs_.reserve(total_pairs * 6U);
  for (std::size_t i = 0U; i < n_cols; ++i) {
    flat_pair_offsets_[i] = static_cast<std::int32_t>(flat_base_dirs_.size() / 6U);
    if (i < cps_.direction.size() && i < cps_.base_point.size()) {
      const std::size_t pairs = std::min(cps_.direction[i].size(), cps_.base_point[i].size());
      for (std::size_t j = 0U; j < pairs; ++j) {
        const auto &bp = cps_.base_point[i][j];
        const auto &dir = cps_.direction[i][j];
        flat_base_dirs_.push_back(bp.x());
        flat_base_dirs_.push_back(bp.y());
        flat_base_dirs_.push_back(bp.z());
        flat_base_dirs_.push_back(dir.x());
        flat_base_dirs_.push_back(dir.y());
        flat_base_dirs_.push_back(dir.z());
      }
    }
  }
  flat_pair_offsets_[n_cols] = static_cast<std::int32_t>(flat_base_dirs_.size() / 6U);
}

std::vector<std::vector<Eigen::Vector3d>>
BsplineOptimizer::initControlPoints(Eigen::MatrixXd &init_points,
                                    bool flag_first_init /*= true*/) {
  const int cols = static_cast<int>(init_points.cols());
  const std::size_t nCols = static_cast<std::size_t>(std::max(0, cols));
  if (flag_first_init) {
    cps_.clearance = dist0_;
    cps_.size = cols;
    cps_.points = init_points;
    cps_.base_point.resize(nCols);
    cps_.direction.resize(nCols);
    cps_.flag_temp.assign(nCols, false);
    for (std::size_t i = 0U; i < nCols; ++i) {
      cps_.base_point[i].clear();
      cps_.direction[i].clear();
    }
    flat_pair_offsets_.assign(nCols + 1U, 0);
    flat_base_dirs_.clear();
  } else if (flat_pair_offsets_.size() != nCols + 1U) {
    syncReboundGuides();
  }

  const LtScanGridHandle *gridHandle =
      grid_map_ != nullptr ? grid_map_->rustGridHandle() : nullptr;
  if (rust_workspace_ == nullptr || gridHandle == nullptr || cols <= 0 ||
      init_points.rows() != 3) {
    syncReboundGuides();
    return {};
  }

  LtScanOptInitInput inp{};
  inp.init_points = init_points.data();
  inp.cps_points = (cps_.points.rows() == 3 && cps_.points.cols() == cols)
                       ? cps_.points.data()
                       : init_points.data();
  inp.cols = cols;
  inp.order = order_;
  inp.flag_first_init = flag_first_init ? 1U : 0U;
  if (!flag_first_init && flat_pair_offsets_.size() == nCols + 1U) {
    inp.existing_pair_offsets = flat_pair_offsets_.data();
    inp.existing_base_dirs = flat_base_dirs_.empty() ? nullptr : flat_base_dirs_.data();
    inp.existing_base_dirs_len = flat_base_dirs_.size();
  }
  inp.grid_handle = gridHandle;
  resolveAStarBackend(a_star_.get(), inp.astar_handle, inp.astar_cb, inp.astar_ctx);

  LtScanOptInitOutput out{};
  if (lt_scan_opt_init_control_points(rust_workspace_, &inp, &out) != 0) {
    syncReboundGuides();
    return {};
  }

  if (out.pair_offsets != nullptr) {
    flat_pair_offsets_.assign(out.pair_offsets, out.pair_offsets + nCols + 1U);
  } else {
    flat_pair_offsets_.assign(nCols + 1U, 0);
  }
  if (out.base_dirs != nullptr && out.base_dirs_len > 0U) {
    flat_base_dirs_.assign(out.base_dirs, out.base_dirs + out.base_dirs_len);
  } else {
    flat_base_dirs_.clear();
  }

  // Keep ControlPoints mirrors aligned with flat guide arrays without churn on free chords.
  cps_.base_point.resize(nCols);
  cps_.direction.resize(nCols);
  cps_.flag_temp.resize(nCols, false);
  for (std::size_t i = 0U; i < nCols; ++i) {
    if (out.flag_temp != nullptr) {
      cps_.flag_temp[i] = out.flag_temp[i] != 0U;
    }
    cps_.base_point[i].clear();
    cps_.direction[i].clear();
    const std::size_t pStart = static_cast<std::size_t>(std::max(0, flat_pair_offsets_[i]));
    const std::size_t pEnd = static_cast<std::size_t>(std::max(0, flat_pair_offsets_[i + 1U]));
    if (pEnd > pStart) {
      const std::size_t count = pEnd - pStart;
      cps_.base_point[i].reserve(count);
      cps_.direction[i].reserve(count);
      for (std::size_t p = pStart; p < pEnd; ++p) {
        const std::size_t off = 6U * p;
        if (off + 6U > flat_base_dirs_.size()) break;
        cps_.base_point[i].emplace_back(
            flat_base_dirs_[off], flat_base_dirs_[off + 1U], flat_base_dirs_[off + 2U]);
        cps_.direction[i].emplace_back(
            flat_base_dirs_[off + 3U], flat_base_dirs_[off + 4U], flat_base_dirs_[off + 5U]);
      }
    }
  }

  vector<vector<Eigen::Vector3d>> a_star_paths;
  if (out.path_count > 0U && out.path_offsets != nullptr && out.path_points_xyz != nullptr) {
    a_star_paths.resize(out.path_count);
    for (std::size_t i = 0U; i < out.path_count; ++i) {
      const std::size_t begin = out.path_offsets[i];
      const std::size_t end = out.path_offsets[i + 1U];
      if (end > begin) {
        const std::size_t len = end - begin;
        a_star_paths[i].resize(len);
        std::memcpy(a_star_paths[i][0].data(), out.path_points_xyz + 3U * begin,
                    len * sizeof(Eigen::Vector3d));
      }
    }
  }
  return a_star_paths;
}

bool BsplineOptimizer::BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts) {
  debug_ = {};
  setBsplineInterval(ts);

  const bool flag_success = rebound_optimize();
  optimal_points = cps_.points;
  return flag_success;
}

bool BsplineOptimizer::BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points,
                                                 const double ts, Eigen::MatrixXd &optimal_points) {
  debug_ = {};
  setControlPoints(init_points);
  setBsplineInterval(ts);

  const bool flag_success = refine_optimize();
  optimal_points = cps_.points;
  return flag_success;
}

bool BsplineOptimizer::refineConstrained(
    const Eigen::MatrixXd &init_points, double ts, Eigen::MatrixXd &optimal_points,
    double maxBodyVx, double maxBodyVy, std::optional<double> bodyYaw) {
  debug_ = {};
  setControlPoints(init_points);
  setBsplineInterval(ts);

  LtScanOptSolveConstrainedInput inp{};
  inp.refine.cols = static_cast<std::int32_t>(cps_.points.cols());
  inp.refine.order = order_;
  inp.refine.bspline_interval = bspline_interval_;
  inp.refine.max_vel = max_vel_;
  inp.refine.max_acc = max_acc_;
  inp.refine.lambda1 = lambda1_;
  inp.refine.lambda3 = lambda3_;
  inp.refine.lambda4 = lambda4_;
  inp.refine.heading_preview_time_s = heading_preview_time_s_;
  inp.refine.ref_pts =
      ref_pts_.empty() ? nullptr : reinterpret_cast<const double *>(ref_pts_.data());
  inp.refine.ref_pts_count = ref_pts_.size();
  inp.refine.grid_handle = grid_map_ != nullptr ? grid_map_->rustGridHandle() : nullptr;
  inp.refine.check_full_span = 0U;
  inp.use_body_limits = bodyYaw.has_value() ? 1U : 0U;
  inp.body_yaw = bodyYaw.value_or(0.0);
  inp.max_body_vx = maxBodyVx;
  inp.max_body_vy = maxBodyVy;

  LtScanOptSolveOutput out{};
  if (lt_scan_opt_solve_constrained(rust_workspace_, &inp, cps_.points.data(), &out) != 0) {
    debug_.reason = "optimizer_error";
    optimal_points = cps_.points;
    return false;
  }
  optimal_points = cps_.points;
  applySolveOutput(out, debug_);
  return out.success != 0U;
}

bool BsplineOptimizer::rebound_optimize() {
  if (grid_map_ == nullptr || grid_map_->rustGridHandle() == nullptr) {
    debug_.reason = "optimizer_error";
    return false;
  }
  if (flat_pair_offsets_.size() != static_cast<std::size_t>(cps_.size + 1)) {
    syncReboundGuides();
  }

  LtScanOptSolveReboundInput inp{};
  inp.cols = static_cast<std::int32_t>(cps_.size);
  inp.order = order_;
  inp.bspline_interval = bspline_interval_;
  inp.clearance = cps_.clearance;
  inp.max_vel = max_vel_;
  inp.max_acc = max_acc_;
  inp.lambda1 = lambda1_;
  inp.lambda2 = lambda2_;
  inp.lambda3 = lambda3_;
  inp.heading_preview_time_s = heading_preview_time_s_;
  inp.pair_offsets = flat_pair_offsets_.empty() ? nullptr : flat_pair_offsets_.data();
  inp.base_dirs = flat_base_dirs_.empty() ? nullptr : flat_base_dirs_.data();
  inp.base_dirs_len = flat_base_dirs_.size();
  inp.grid_handle = grid_map_->rustGridHandle();
  LtScanAStarHandle *astarHandle = nullptr;
  resolveAStarBackend(a_star_.get(), astarHandle, inp.astar_cb, inp.astar_ctx);

  LtScanOptSolveOutput out{};
  if (lt_scan_opt_solve_rebound_with_astar(
          rust_workspace_, &inp, astarHandle, cps_.points.data(), &out) != 0) {
    debug_.reason = "optimizer_error";
    return false;
  }
  applySolveOutput(out, debug_);
  return out.success != 0U;
}

bool BsplineOptimizer::checkTrajectoryCollisionFree(const UniformBspline &traj,
                                                    bool check_full_span) {
  const LtScanGridHandle *gridHandle =
      grid_map_ != nullptr ? grid_map_->rustGridHandle() : nullptr;
  if (gridHandle == nullptr) {
    debug_.reason = "collision_after_refine";
    debug_.collisionValid = true;
    debug_.collisionState = -1;
    return false;
  }
  const Eigen::MatrixXd &controls = traj.controlPoints();
  const Eigen::VectorXd knots = traj.getKnot();
  const LtScanBsplineView view = makeBsplineView(controls, knots, traj.getInterval());
  LtScanOptSolveOutput out{};
  const int rc = lt_scan_opt_check_trajectory_collision_free(
      &view, gridHandle, heading_preview_time_s_, check_full_span ? 1U : 0U,
      rust_workspace_, &out);
  if (rc < 0) {
    debug_.reason = "collision_after_refine";
    debug_.collisionValid = true;
    debug_.collisionState = -1;
    return false;
  }
  debug_.reason = lt_scan_opt_reason_str(out.reason_code);
  debug_.collisionValid = out.collision_valid != 0U;
  if (debug_.collisionValid) {
    debug_.collisionPosition = Eigen::Vector3d(
        out.collision_position[0], out.collision_position[1], out.collision_position[2]);
    debug_.collisionTimeS = out.collision_time_s;
    debug_.collisionState = out.collision_state;
  }
  return rc != 0;
}

bool BsplineOptimizer::refine_optimize() {
  LtScanOptSolveRefineInput inp{};
  inp.cols = static_cast<std::int32_t>(cps_.points.cols());
  inp.order = order_;
  inp.bspline_interval = bspline_interval_;
  inp.max_vel = max_vel_;
  inp.max_acc = max_acc_;
  inp.lambda1 = lambda1_;
  inp.lambda3 = lambda3_;
  inp.lambda4 = lambda4_;
  inp.heading_preview_time_s = heading_preview_time_s_;
  inp.ref_pts =
      ref_pts_.empty() ? nullptr : reinterpret_cast<const double *>(ref_pts_.data());
  inp.ref_pts_count = ref_pts_.size();
  inp.grid_handle = grid_map_ != nullptr ? grid_map_->rustGridHandle() : nullptr;
  inp.check_full_span = 0U;

  LtScanOptSolveOutput out{};
  if (lt_scan_opt_solve_refine(rust_workspace_, &inp, cps_.points.data(), &out) != 0) {
    debug_.reason = "optimizer_error";
    return false;
  }
  applySolveOutput(out, debug_);
  return out.success != 0U;
}

}  // namespace nav_kernel::local::scan::upstream
