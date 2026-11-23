#include "planning/local/scan/upstream/bspline_opt/bspline_optimizer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>

#include "planning/local/scan/upstream/bspline_opt/lbfgs.hpp"

using std::vector;

namespace nav_kernel::local::scan::upstream {
namespace {

int previewColStep(double previewTimeS, double intervalS, int colCount) {
  if (previewTimeS <= 0.0 || intervalS <= 1e-3) return 0;
  return std::clamp(static_cast<int>(std::round(previewTimeS / intervalS)), 1,
                    std::max(1, colCount - 1));
}

double previewColYaw(const Eigen::MatrixXd &points, int col, int lookaheadCols,
                     double yawTangent) {
  if (lookaheadCols <= 0) return yawTangent;
  const int previewIdx = std::min(static_cast<int>(points.cols()) - 1, col + lookaheadCols);
  const Eigen::Vector2d diff = (points.col(previewIdx) - points.col(col)).head<2>();
  return diff.squaredNorm() > 0.03 * 0.03 ? std::atan2(diff.y(), diff.x()) : yawTangent;
}

void resetGradScratch(Eigen::MatrixXd &mat, Eigen::Index cols) {
  if (mat.rows() != 3 || mat.cols() != cols) {
    mat.resize(3, cols);
  }
  mat.setZero();
}

}  // namespace

BsplineOptimizer::BsplineOptimizer()
    : lbfgs_workspace_(std::make_unique<lbfgs::lbfgs_workspace_t>()) {}

BsplineOptimizer::~BsplineOptimizer() = default;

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

double BsplineOptimizer::estimateSegmentYaw(const Eigen::Vector3d &from,
                                            const Eigen::Vector3d &to) const {
  Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
  return std::atan2(diff(1), diff(0));
}

double BsplineOptimizer::estimateControlPointYaw(const Eigen::MatrixXd &q, int id) const {
  if (q.cols() <= 1) return 0.0;
  const int previous = std::max(0, id - 1);
  const int next = std::min(static_cast<int>(q.cols()) - 1, id + 1);
  return estimateSegmentYaw(q.col(previous), q.col(next));
}

void BsplineOptimizer::setControlPoints(const Eigen::MatrixXd &points) {
  cps_.points = points;
}

void BsplineOptimizer::setBsplineInterval(const double &ts) {
  bspline_interval_ = ts;
}

/* This function is very similar to check_collision_and_rebound().
 * It was written separately, just because I did it once and it has been running stably since March
 * 2020. But I will merge then someday.*/
std::vector<std::vector<Eigen::Vector3d>>
BsplineOptimizer::initControlPoints(Eigen::MatrixXd &init_points,
                                    bool flag_first_init /*= true*/) {
  if (flag_first_init) {
    cps_.clearance = dist0_;
    cps_.resize(init_points.cols());
    cps_.points = init_points;
  }

  /*** Segment the initial trajectory according to obstacles ***/
  constexpr int ENOUGH_INTERVAL = 2;
  const double resolution = grid_map_->getResolution();
  int in_id = -1, out_id = -1;
  vector<std::pair<int, int>> segment_ids;
  int same_occ_state_times = ENOUGH_INTERVAL + 1;
  bool occ, last_occ = false;
  bool flag_got_start = false, flag_got_end = false, flag_got_end_maybe = false;
  int i_end = (int)init_points.cols() - order_ -
              ((int)init_points.cols() - 2 * order_) / 3;  // only check closed 2/3 points.
  for (int i = order_; i <= i_end; ++i) {
    // Sample each control-point chord at <= resolution/2; global endpoint chord
    // collapses on U-turns or closed loops and can skip interior obstacles.
    const double seg_len = (init_points.col(i) - init_points.col(i - 1)).norm();
    const int steps = std::max(1, static_cast<int>(std::ceil(2.0 * seg_len / resolution)));
    const double sample_yaw = estimateSegmentYaw(init_points.col(i - 1), init_points.col(i));
    for (int k = 0; k <= steps; ++k) {
      const double a = 1.0 - static_cast<double>(k) / static_cast<double>(steps);
      Eigen::Vector3d sample_pt = a * init_points.col(i - 1) + (1 - a) * init_points.col(i);
      occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw) != 0;
      // cout << setprecision(5);
      // cout << (a * init_points.col(i-1) + (1-a) * init_points.col(i)).transpose() << " occ1=" <<
      // occ << endl;

      if (occ && !last_occ) {
        if (same_occ_state_times > ENOUGH_INTERVAL || i == order_) {
          in_id = i - 1;
          flag_got_start = true;
        }
        same_occ_state_times = 0;
        flag_got_end_maybe = false;  // terminate in advance
      } else if (!occ && last_occ) {
        out_id = i;
        flag_got_end_maybe = true;
        same_occ_state_times = 0;
      } else {
        ++same_occ_state_times;
      }

      if (flag_got_end_maybe &&
          (same_occ_state_times > ENOUGH_INTERVAL || (i == (int)init_points.cols() - order_))) {
        flag_got_end_maybe = false;
        flag_got_end = true;
      }

      last_occ = occ;

      if (flag_got_start && flag_got_end) {
        flag_got_start = false;
        flag_got_end = false;
        if (in_id >= 0 && out_id >= in_id && out_id < init_points.cols())
          segment_ids.push_back(std::pair<int, int>(in_id, out_id));
        else
          (void)0;
      }
    }
  }

  /*** a star search ***/
  vector<vector<Eigen::Vector3d>> a_star_paths;
  for (size_t i = 0; i < segment_ids.size(); ++i) {
    // cout << "in=" << in.transpose() << " out=" << out.transpose() << endl;
    Eigen::Vector3d in(init_points.col(segment_ids[i].first)),
        out(init_points.col(segment_ids[i].second));
    AStarResult ret = a_star_->search(grid_map_->getResolution(), in, out);
    if (ret == AStarResult::Success) {
      vector<Eigen::Vector3d> path = a_star_->path();
      if (path.size() < 2) {
        return a_star_paths;
      }
      a_star_paths.push_back(path);
    } else {
      return a_star_paths;
    }
  }

  /*** calculate bounds ***/
  int id_low_bound, id_up_bound;
  vector<std::pair<int, int>> bounds(segment_ids.size());
  for (size_t i = 0; i < segment_ids.size(); i++) {
    if (i == 0)  // first segment
    {
      id_low_bound = order_;
      if (segment_ids.size() > 1) {
        id_up_bound = (int)(((segment_ids[0].second + segment_ids[1].first) - 1.0f) /
                            2);  // id_up_bound : -1.0f fix()
      } else {
        id_up_bound = init_points.cols() - order_ - 1;
      }
    } else if (i == segment_ids.size() - 1)  // last segment, i != 0 here
    {
      id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) /
                           2);  // id_low_bound : +1.0f ceil()
      id_up_bound = init_points.cols() - order_ - 1;
    } else {
      id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) /
                           2);  // id_low_bound : +1.0f ceil()
      id_up_bound = (int)(((segment_ids[i].second + segment_ids[i + 1].first) - 1.0f) /
                          2);  // id_up_bound : -1.0f fix()
    }

    bounds[i] = std::pair<int, int>(id_low_bound, id_up_bound);
  }

  // cout << "+++++++++" << endl;
  // for ( int j=0; j<bounds.size(); ++j )
  // {
  //   cout << bounds[j].first << "  " << bounds[j].second << endl;
  // }

  /*** Adjust segment length ***/
  vector<std::pair<int, int>> final_segment_ids(segment_ids.size());
  constexpr double MINIMUM_PERCENT =
      0.0;  // Each segment is guaranteed to have sufficient points to generate sufficient thrust
  int minimum_points = round(init_points.cols() * MINIMUM_PERCENT), num_points;
  for (size_t i = 0; i < segment_ids.size(); i++) {
    /*** Adjust segment length ***/
    num_points = segment_ids[i].second - segment_ids[i].first + 1;
    // cout << "i = " << i << " first = " << segment_ids[i].first << " second = " <<
    // segment_ids[i].second << endl;
    if (num_points < minimum_points) {
      double add_points_each_side = (int)(((minimum_points - num_points) + 1.0f) / 2);

      final_segment_ids[i].first = segment_ids[i].first - add_points_each_side >= bounds[i].first
                                       ? segment_ids[i].first - add_points_each_side
                                       : bounds[i].first;

      final_segment_ids[i].second = segment_ids[i].second + add_points_each_side <= bounds[i].second
                                        ? segment_ids[i].second + add_points_each_side
                                        : bounds[i].second;
    } else {
      final_segment_ids[i].first = segment_ids[i].first;
      final_segment_ids[i].second = segment_ids[i].second;
    }

    // cout << "final:" << "i = " << i << " first = " << final_segment_ids[i].first << " second = "
    // << final_segment_ids[i].second << endl;
  }

  /*** Assign data to each segment ***/
  for (size_t i = 0; i < segment_ids.size(); i++) {
    if (i >= a_star_paths.size() || a_star_paths[i].size() < 2) {
      continue;
    }

    // step 1
    for (int j = final_segment_ids[i].first; j <= final_segment_ids[i].second; ++j)
      cps_.flag_temp[j] = false;

    // step 2
    int got_intersection_id = -1;
    for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j) {
      bool intersection_found = false;
      Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)),
          intersection_point;
      int Astar_id = a_star_paths[i].size() / 2,
          last_Astar_id;  // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better,
                          // but it needs more computation
      double val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law),
             last_val = val;
      while (Astar_id >= 0 && Astar_id < (int)a_star_paths[i].size()) {
        last_Astar_id = Astar_id;

        if (val >= 0)
          --Astar_id;
        else
          ++Astar_id;

        if (Astar_id < 0 || Astar_id >= (int)a_star_paths[i].size())
          break;

        val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);

        if (val * last_val <= 0 &&
            (std::abs(val) > 0 || std::abs(last_val) > 0))  // val = last_val = 0.0 is not allowed
        {
          const double denom =
              ctrl_pts_law.dot(a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]);
          if (std::abs(denom) < 1e-8)
            break;

          intersection_point =
              a_star_paths[i][Astar_id] +
              ((a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]) *
               (ctrl_pts_law.dot(cps_.points.col(j) - a_star_paths[i][Astar_id]) / denom)  // = t
              );

          intersection_found = true;
          break;
        }
      }

      if (intersection_found) {
        double length = (intersection_point - cps_.points.col(j)).norm();
        if (length > 1e-5) {
          for (double a = length; a >= 0.0; a -= grid_map_->getResolution()) {
            Eigen::Vector3d sample_pt =
                (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j);
            occ = grid_map_->getInflateOccupancy(sample_pt,
                                                 estimateControlPointYaw(cps_.points, j));

            if (occ || a < grid_map_->getResolution()) {
              if (occ)
                a += grid_map_->getResolution();
              cps_.base_point[j].push_back((a / length) * intersection_point +
                                           (1 - a / length) * cps_.points.col(j));
              cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
              cps_.flag_temp[j] = true;
              got_intersection_id = j;
              break;
            }
          }
        }
      }
    }

    /* Corner case: the segment length is too short. Here the control points may outside the A*
     * path, leading to opposite gradient direction. So I have to take special care of it */
    if (segment_ids[i].second - segment_ids[i].first == 1) {
      Eigen::Vector3d ctrl_pts_law(cps_.points.col(segment_ids[i].second) -
                                   cps_.points.col(segment_ids[i].first)),
          intersection_point;
      Eigen::Vector3d middle_point =
          (cps_.points.col(segment_ids[i].second) + cps_.points.col(segment_ids[i].first)) / 2;
      int Astar_id = a_star_paths[i].size() / 2,
          last_Astar_id;  // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better,
                          // but it needs more computation
      double val = (a_star_paths[i][Astar_id] - middle_point).dot(ctrl_pts_law), last_val = val;
      while (Astar_id >= 0 && Astar_id < (int)a_star_paths[i].size()) {
        last_Astar_id = Astar_id;

        if (val >= 0)
          --Astar_id;
        else
          ++Astar_id;

        if (Astar_id < 0 || Astar_id >= (int)a_star_paths[i].size())
          break;

        val = (a_star_paths[i][Astar_id] - middle_point).dot(ctrl_pts_law);

        if (val * last_val <= 0 &&
            (std::abs(val) > 0 || std::abs(last_val) > 0))  // val = last_val = 0.0 is not allowed
        {
          const double denom =
              ctrl_pts_law.dot(a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]);
          if (std::abs(denom) < 1e-8)
            break;

          intersection_point =
              a_star_paths[i][Astar_id] +
              ((a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]) *
               (ctrl_pts_law.dot(middle_point - a_star_paths[i][Astar_id]) / denom)  // = t
              );

          if ((intersection_point - middle_point).norm() > 0.01)  // 1cm.
          {
            cps_.flag_temp[segment_ids[i].first] = true;
            cps_.base_point[segment_ids[i].first].push_back(cps_.points.col(segment_ids[i].first));
            cps_.direction[segment_ids[i].first].push_back(
                (intersection_point - middle_point).normalized());

            got_intersection_id = segment_ids[i].first;
          }
          break;
        }
      }
    }

    // step 3
    if (got_intersection_id >= 0) {
      for (int j = got_intersection_id + 1; j <= final_segment_ids[i].second; ++j)
        if (!cps_.flag_temp[j]) {
          cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
          cps_.direction[j].push_back(cps_.direction[j - 1].back());
        }

      for (int j = got_intersection_id - 1; j >= final_segment_ids[i].first; --j)
        if (!cps_.flag_temp[j]) {
          cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
          cps_.direction[j].push_back(cps_.direction[j + 1].back());
        }
    } else {
      // Just ignore, it does not matter ^_^.
    }
  }

  return a_star_paths;
}

int BsplineOptimizer::earlyExit(void *func_data, const double *x, const double *g, const double fx,
                                const double xnorm, const double gnorm, const double step, int n,
                                int k, int ls) {
  BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);
  // cout << "k=" << k << endl;
  // cout << "opt->flag_continue_to_optimize_=" << opt->flag_continue_to_optimize_ << endl;
  return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
}

double BsplineOptimizer::costFunctionRebound(void *func_data, const double *x, double *grad,
                                             const int n) {
  BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

  double cost;
  opt->combineCostRebound(x, grad, cost, n);

  opt->iter_num_ += 1;
  return cost;
}

double BsplineOptimizer::costFunctionRefine(void *func_data, const double *x, double *grad,
                                            const int n) {
  BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

  double cost;
  opt->combineCostRefine(x, grad, cost, n);

  opt->iter_num_ += 1;
  return cost;
}

void BsplineOptimizer::calcDistanceCostRebound(const Eigen::MatrixXd &q, double &cost,
                                               Eigen::MatrixXd &gradient, int iter_num,
                                               double smoothness_cost) {
  cost = 0.0;
  int end_idx = q.cols() - order_;
  double demarcation = cps_.clearance;
  double a = 3 * demarcation;
  double b = -3 * demarcation * demarcation;
  double c = demarcation * demarcation * demarcation;

  force_stop_type_ = DONT_STOP;
  if (!polishing_ && iter_num > 3 &&
      smoothness_cost / (cps_.size - 2 * order_) <
          0.1)  // 0.1 is an experimental value that indicates the trajectory is smooth enough.
  {
    check_collision_and_rebound();
  }

  /*** calculate distance cost and gradient ***/
  // Keep soft measured clearance at fixed lambda2_ weight across collision restarts
  // and only on enabled control points so A* homotopy escape is never destabilized.
  constexpr double kMeasuredClearanceWeight = 2.0;
  const double measuredScale = new_lambda2_ > 0.0 ? (lambda2_ / new_lambda2_) : 0.0;
  const bool useMeasuredClearance =
      measuredScale > 0.0 && cps_.clearance > 0.0 && grid_map_ != nullptr &&
      static_cast<int>(rebound_yaws_.size()) == cps_.size &&
      static_cast<int>(rebound_preview_yaws_.size()) == cps_.size &&
      static_cast<int>(rebound_measured_.size()) == cps_.size;
  for (auto i = order_; i < end_idx; ++i) {
    for (size_t j = 0; j < cps_.direction[i].size(); ++j) {
      double dist = (cps_.points.col(i) - cps_.base_point[i][j]).dot(cps_.direction[i][j]);
      double dist_err = cps_.clearance - dist;
      Eigen::Vector3d dist_grad = cps_.direction[i][j];

      if (dist_err < 0) {
        /* do nothing */
      } else if (dist_err < demarcation) {
        cost += dist_err * dist_err * dist_err;
        gradient.col(i) += -3.0 * dist_err * dist_err * dist_grad;
      } else {
        cost += a * dist_err * dist_err + b * dist_err + c;
        gradient.col(i) += -(2.0 * a * dist_err + b) * dist_grad;
      }
    }

    if (useMeasuredClearance && rebound_measured_[static_cast<std::size_t>(i)]) {
      const double yawTangent = rebound_yaws_[static_cast<std::size_t>(i)];
      const double yawPreview = rebound_preview_yaws_[static_cast<std::size_t>(i)];
      const double yawDiff = std::atan2(std::sin(yawPreview - yawTangent),
                                        std::cos(yawPreview - yawTangent));
      const int yawCount = std::abs(yawDiff) > 1e-4 ? 2 : 1;
      const double yaws[2]{yawTangent, yawPreview};
      const double yawWeight =
          kMeasuredClearanceWeight * measuredScale / static_cast<double>(yawCount);
      for (int yi = 0; yi < yawCount; ++yi) {
        std::array<GridMap::ClearanceSample, 4> hits{};
        const int hitCount = grid_map_->getMeasuredClearanceHits(
            cps_.points.col(i), yaws[yi], cps_.clearance, hits);
        for (int h = 0; h < hitCount; ++h) {
          const auto &hit = hits[static_cast<std::size_t>(h)];
          if (hit.distanceM >= cps_.clearance) continue;
          if (hit.distanceM >= 0.0) {
            const double err = cps_.clearance - hit.distanceM;
            cost += yawWeight * 0.5 * err * err;
            gradient(0, i) += yawWeight * (-err) * hit.normalX;
            gradient(1, i) += yawWeight * (-err) * hit.normalY;
          } else {
            // C1-continuous Huber linear cap inside inflatedBits keeps gradient bounded.
            cost += yawWeight * (0.5 * cps_.clearance * cps_.clearance +
                                 cps_.clearance * (-hit.distanceM));
            gradient(0, i) += yawWeight * (-cps_.clearance) * hit.normalX;
            gradient(1, i) += yawWeight * (-cps_.clearance) * hit.normalY;
          }
        }
      }
    }
  }
}

void BsplineOptimizer::calcFitnessCost(const Eigen::MatrixXd &q, double &cost,
                                       Eigen::MatrixXd &gradient) {
  cost = 0.0;

  int end_idx = q.cols() - order_;

  // def: f = |x*v|^2/a^2 + |x×v|^2/b^2
  double a2 = 25, b2 = 1;
  for (auto i = order_ - 1; i < end_idx + 1; ++i) {
    Eigen::Vector3d x = (q.col(i - 1) + 4 * q.col(i) + q.col(i + 1)) / 6.0 - ref_pts_[i - 1];
    Eigen::Vector3d v = (ref_pts_[i] - ref_pts_[i - 2]).normalized();

    double xdotv = x.dot(v);
    Eigen::Vector3d xcrossv = x.cross(v);

    double f = (xdotv * xdotv) / a2 + xcrossv.squaredNorm() / b2;
    cost += f;

    Eigen::Matrix3d m;
    m << 0, -v(2), v(1), v(2), 0, -v(0), -v(1), v(0), 0;
    Eigen::Vector3d df_dx = 2 * xdotv / a2 * v + 2 / b2 * m * xcrossv;

    gradient.col(i - 1) += df_dx / 6;
    gradient.col(i) += 4 * df_dx / 6;
    gradient.col(i + 1) += df_dx / 6;
  }
}

void BsplineOptimizer::calcSmoothnessCost(const Eigen::MatrixXd &q, double &cost,
                                          Eigen::MatrixXd &gradient,
                                          bool falg_use_jerk /* = true*/) {
  cost = 0.0;

  if (falg_use_jerk) {
    Eigen::Vector3d jerk, temp_j;

    for (int i = 0; i < q.cols() - 3; i++) {
      /* evaluate jerk */
      jerk = q.col(i + 3) - 3 * q.col(i + 2) + 3 * q.col(i + 1) - q.col(i);
      cost += jerk.squaredNorm();
      temp_j = 2.0 * jerk;
      /* jerk gradient */
      gradient.col(i + 0) += -temp_j;
      gradient.col(i + 1) += 3.0 * temp_j;
      gradient.col(i + 2) += -3.0 * temp_j;
      gradient.col(i + 3) += temp_j;
    }
  } else {
    Eigen::Vector3d acc, temp_acc;

    for (int i = 0; i < q.cols() - 2; i++) {
      /* evaluate acc */
      acc = q.col(i + 2) - 2 * q.col(i + 1) + q.col(i);
      cost += acc.squaredNorm();
      temp_acc = 2.0 * acc;
      /* acc gradient */
      gradient.col(i + 0) += temp_acc;
      gradient.col(i + 1) += -2.0 * temp_acc;
      gradient.col(i + 2) += temp_acc;
    }
  }
}

void BsplineOptimizer::calcFeasibilityCost(const Eigen::MatrixXd &q, double &cost,
                                           Eigen::MatrixXd &gradient) {
  // #define SECOND_DERIVATIVE_CONTINOUS

#ifdef SECOND_DERIVATIVE_CONTINOUS

  cost = 0.0;
  double demarcation = 1.0;  // 1m/s, 1m/s/s
  double ar = 3 * demarcation, br = -3 * pow(demarcation, 2), cr = pow(demarcation, 3);
  double al = ar, bl = -br, cl = cr;

  /* abbreviation */
  double ts, ts_inv2, ts_inv3;
  ts = bspline_interval_;
  ts_inv2 = 1 / ts / ts;
  ts_inv3 = 1 / ts / ts / ts;

  /* velocity feasibility */
  for (int i = 0; i < q.cols() - 1; i++) {
    Eigen::Vector3d vi = (q.col(i + 1) - q.col(i)) / ts;

    for (int j = 0; j < 3; j++) {
      if (vi(j) > max_vel_ + demarcation) {
        double diff = vi(j) - max_vel_;
        cost += (ar * diff * diff + br * diff + cr) *
                ts_inv3;  // multiply ts_inv3 to make vel and acc has similar magnitude

        double grad = (2.0 * ar * diff + br) / ts * ts_inv3;
        gradient(j, i + 0) += -grad;
        gradient(j, i + 1) += grad;
      } else if (vi(j) > max_vel_) {
        double diff = vi(j) - max_vel_;
        cost += pow(diff, 3) * ts_inv3;
        ;

        double grad = 3 * diff * diff / ts * ts_inv3;
        ;
        gradient(j, i + 0) += -grad;
        gradient(j, i + 1) += grad;
      } else if (vi(j) < -(max_vel_ + demarcation)) {
        double diff = vi(j) + max_vel_;
        cost += (al * diff * diff + bl * diff + cl) * ts_inv3;

        double grad = (2.0 * al * diff + bl) / ts * ts_inv3;
        gradient(j, i + 0) += -grad;
        gradient(j, i + 1) += grad;
      } else if (vi(j) < -max_vel_) {
        double diff = vi(j) + max_vel_;
        cost += -pow(diff, 3) * ts_inv3;

        double grad = -3 * diff * diff / ts * ts_inv3;
        gradient(j, i + 0) += -grad;
        gradient(j, i + 1) += grad;
      } else {
        /* nothing happened */
      }
    }
  }

  /* acceleration feasibility */
  for (int i = 0; i < q.cols() - 2; i++) {
    Eigen::Vector3d ai = (q.col(i + 2) - 2 * q.col(i + 1) + q.col(i)) * ts_inv2;

    for (int j = 0; j < 3; j++) {
      if (ai(j) > max_acc_ + demarcation) {
        double diff = ai(j) - max_acc_;
        cost += ar * diff * diff + br * diff + cr;

        double grad = (2.0 * ar * diff + br) * ts_inv2;
        gradient(j, i + 0) += grad;
        gradient(j, i + 1) += -2 * grad;
        gradient(j, i + 2) += grad;
      } else if (ai(j) > max_acc_) {
        double diff = ai(j) - max_acc_;
        cost += pow(diff, 3);

        double grad = 3 * diff * diff * ts_inv2;
        gradient(j, i + 0) += grad;
        gradient(j, i + 1) += -2 * grad;
        gradient(j, i + 2) += grad;
      } else if (ai(j) < -(max_acc_ + demarcation)) {
        double diff = ai(j) + max_acc_;
        cost += al * diff * diff + bl * diff + cl;

        double grad = (2.0 * al * diff + bl) * ts_inv2;
        gradient(j, i + 0) += grad;
        gradient(j, i + 1) += -2 * grad;
        gradient(j, i + 2) += grad;
      } else if (ai(j) < -max_acc_) {
        double diff = ai(j) + max_acc_;
        cost += -pow(diff, 3);

        double grad = -3 * diff * diff * ts_inv2;
        gradient(j, i + 0) += grad;
        gradient(j, i + 1) += -2 * grad;
        gradient(j, i + 2) += grad;
      } else {
        /* nothing happened */
      }
    }
  }

#else

  cost = 0.0;
  /* abbreviation */
  double ts, /*vm2, am2, */ ts_inv2;
  // vm2 = max_vel_ * max_vel_;
  // am2 = max_acc_ * max_acc_;

  ts = bspline_interval_;
  ts_inv2 = 1 / ts / ts;

  /* velocity feasibility */
  for (int i = 0; i < q.cols() - 1; i++) {
    Eigen::Vector3d vi = (q.col(i + 1) - q.col(i)) / ts;

    // cout << "temp_v * vi=" ;
    for (int j = 0; j < 3; j++) {
      if (vi(j) > max_vel_) {
        const double diff = vi(j) - max_vel_;
        cost += diff * diff * ts_inv2;

        gradient(j, i + 0) += -2 * diff / ts * ts_inv2;
        gradient(j, i + 1) += 2 * diff / ts * ts_inv2;
      } else if (vi(j) < -max_vel_) {
        const double diff = vi(j) + max_vel_;
        cost += diff * diff * ts_inv2;

        gradient(j, i + 0) += -2 * diff / ts * ts_inv2;
        gradient(j, i + 1) += 2 * diff / ts * ts_inv2;
      } else {
        /* code */
      }
    }
  }

  /* acceleration feasibility */
  for (int i = 0; i < q.cols() - 2; i++) {
    Eigen::Vector3d ai = (q.col(i + 2) - 2 * q.col(i + 1) + q.col(i)) * ts_inv2;

    // cout << "temp_a * ai=" ;
    for (int j = 0; j < 3; j++) {
      if (ai(j) > max_acc_) {
        const double diff = ai(j) - max_acc_;
        cost += diff * diff;

        gradient(j, i + 0) += 2 * diff * ts_inv2;
        gradient(j, i + 1) += -4 * diff * ts_inv2;
        gradient(j, i + 2) += 2 * diff * ts_inv2;
      } else if (ai(j) < -max_acc_) {
        const double diff = ai(j) + max_acc_;
        cost += diff * diff;

        gradient(j, i + 0) += 2 * diff * ts_inv2;
        gradient(j, i + 1) += -4 * diff * ts_inv2;
        gradient(j, i + 2) += 2 * diff * ts_inv2;
      } else {
        /* code */
      }
    }
    // cout << endl;
  }

#endif
}

bool BsplineOptimizer::check_collision_and_rebound(void) {
  int end_idx = cps_.size - order_;

  /*** Check and segment the initial trajectory according to obstacles ***/
  int in_id, out_id;
  vector<std::pair<int, int>> segment_ids;
  bool flag_new_obs_valid = false;
  Eigen::Vector3d first_occ_pos = Eigen::Vector3d::Zero();
  int first_occ_state = 0;
  int i_end = end_idx - (end_idx - order_) / 3;
  for (int i = order_ - 1; i <= i_end; ++i) {
    const int collision_state =
        grid_map_->getInflateOccupancy(cps_.points.col(i), estimateControlPointYaw(cps_.points, i));
    bool occ = collision_state != 0;

    /*** check if the new collision will be valid ***/
    if (occ) {
      for (size_t k = 0; k < cps_.direction[i].size(); ++k) {
        if ((cps_.points.col(i) - cps_.base_point[i][k]).dot(cps_.direction[i][k]) <
            1 * grid_map_->getResolution())  // current point is outside all the collision_points.
        {
          occ = false;  // Not really takes effect, just for better hunman understanding.
          break;
        }
      }
    }

    if (occ) {
      if (!flag_new_obs_valid) {
        first_occ_pos = cps_.points.col(i);
        first_occ_state = collision_state;
      }
      flag_new_obs_valid = true;

      int j;
      for (j = i - 1; j >= 0; --j) {
        occ = grid_map_->getInflateOccupancy(cps_.points.col(j),
                                             estimateControlPointYaw(cps_.points, j));
        if (!occ) {
          in_id = j;
          break;
        }
      }
      if (j < 0)  // fail to get the obs free point
      {
        in_id = 0;
      }

      for (j = i + 1; j < cps_.size; ++j) {
        occ = grid_map_->getInflateOccupancy(cps_.points.col(j),
                                             estimateControlPointYaw(cps_.points, j));

        if (!occ) {
          out_id = j;
          break;
        }
      }
      if (j >= cps_.size)  // fail to get the obs free point
      {
        debug_.reason = "collision_no_free_exit";
        debug_.collisionValid = true;
        debug_.collisionPosition = cps_.points.col(i);
        debug_.collisionTimeS = -1.0;
        debug_.collisionState = collision_state;
        force_stop_type_ = STOP_FOR_ERROR;
        return false;
      }

      i = j + 1;

      segment_ids.push_back(std::pair<int, int>(in_id, out_id));
    }
  }

  if (flag_new_obs_valid) {
    vector<vector<Eigen::Vector3d>> a_star_paths;
    for (size_t i = 0; i < segment_ids.size(); ++i) {
      /*** a star search ***/
      Eigen::Vector3d in(cps_.points.col(segment_ids[i].first)),
          out(cps_.points.col(segment_ids[i].second));
      AStarResult ret = a_star_->search(grid_map_->getResolution(), in, out);
      if (ret == AStarResult::Success) {
        vector<Eigen::Vector3d> path = a_star_->path();
        if (path.size() < 2) {
          segment_ids.erase(segment_ids.begin() + i);
          i--;
          continue;
        }
        a_star_paths.push_back(path);
      } else if (ret == AStarResult::SearchError && i + 1 < segment_ids.size()) {
        segment_ids[i].second = segment_ids[i + 1].second;
        segment_ids.erase(segment_ids.begin() + i + 1);
        --i;
      } else {
        segment_ids.erase(segment_ids.begin() + i);
        i--;
      }
    }

    /*** Assign parameters to each segment ***/
    bool added_guide = false;
    for (size_t i = 0; i < segment_ids.size(); ++i) {
      if (i >= a_star_paths.size() || a_star_paths[i].size() < 2) {
        continue;
      }

      // step 1
      for (int j = segment_ids[i].first; j <= segment_ids[i].second; ++j)
        cps_.flag_temp[j] = false;

      // step 2
      int got_intersection_id = -1;
      for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j) {
        bool intersection_found = false;
        Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)),
            intersection_point;
        int Astar_id = a_star_paths[i].size() / 2,
            last_Astar_id;  // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better,
                            // but it needs more computation
        double val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law),
               last_val = val;
        while (Astar_id >= 0 && Astar_id < (int)a_star_paths[i].size()) {
          last_Astar_id = Astar_id;

          if (val >= 0)
            --Astar_id;
          else
            ++Astar_id;

          if (Astar_id < 0 || Astar_id >= (int)a_star_paths[i].size())
            break;

          val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);

          if (val * last_val <= 0 &&
              (std::abs(val) > 0 || std::abs(last_val) > 0))  // val = last_val = 0.0 is not allowed
          {
            const double denom =
                ctrl_pts_law.dot(a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]);
            if (std::abs(denom) < 1e-8)
              break;

            intersection_point =
                a_star_paths[i][Astar_id] +
                ((a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]) *
                 (ctrl_pts_law.dot(cps_.points.col(j) - a_star_paths[i][Astar_id]) / denom)  // = t
                );

            intersection_found = true;
            break;
          }
        }

        if (intersection_found) {
          double length = (intersection_point - cps_.points.col(j)).norm();
          if (length > 1e-5) {
            for (double a = length; a >= 0.0; a -= grid_map_->getResolution()) {
              Eigen::Vector3d sample_pt =
                  (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j);
              bool occ = grid_map_->getInflateOccupancy(sample_pt,
                                                        estimateControlPointYaw(cps_.points, j));

              if (occ || a < grid_map_->getResolution()) {
                if (occ)
                  a += grid_map_->getResolution();
                cps_.base_point[j].push_back((a / length) * intersection_point +
                                             (1 - a / length) * cps_.points.col(j));
                cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
                cps_.flag_temp[j] = true;
                got_intersection_id = j;
                break;
              }
            }
          }
        }
      }

      // step 3
      if (got_intersection_id >= 0) {
        added_guide = true;
        for (int j = got_intersection_id + 1; j <= segment_ids[i].second; ++j)
          if (!cps_.flag_temp[j]) {
            cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
            cps_.direction[j].push_back(cps_.direction[j - 1].back());
          }

        for (int j = got_intersection_id - 1; j >= segment_ids[i].first; --j)
          if (!cps_.flag_temp[j]) {
            cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
            cps_.direction[j].push_back(cps_.direction[j + 1].back());
          }
      } else
        (void)0;
    }

    if (!added_guide) {
      bool has_any_guide = false;
      for (int idx = order_; idx < end_idx; ++idx) {
        if (!cps_.direction[idx].empty()) {
          has_any_guide = true;
          break;
        }
      }
      if (!has_any_guide) {
        debug_.reason = "a_star_search_failed";
        debug_.collisionValid = true;
        debug_.collisionPosition = first_occ_pos;
        debug_.collisionTimeS = -1.0;
        debug_.collisionState = first_occ_state;
        force_stop_type_ = STOP_FOR_ERROR;
        return false;
      }
    }

    force_stop_type_ = STOP_FOR_REBOUND;
    return true;
  }

  return false;
}

bool BsplineOptimizer::BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts) {
  debug_ = {};
  setBsplineInterval(ts);

  bool flag_success = rebound_optimize();

  optimal_points = cps_.points;

  return flag_success;
}

bool BsplineOptimizer::BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points,
                                                 const double ts, Eigen::MatrixXd &optimal_points) {
  debug_ = {};
  setControlPoints(init_points);
  setBsplineInterval(ts);

  bool flag_success = refine_optimize();

  optimal_points = cps_.points;

  return flag_success;
}

bool BsplineOptimizer::refineConstrained(
    const Eigen::MatrixXd &init_points, double ts, Eigen::MatrixXd &optimal_points,
    double maxBodyVx, double maxBodyVy, std::optional<double> bodyYaw) {
  debug_ = {};
  setControlPoints(init_points);
  setBsplineInterval(ts);
  iter_num_ = 0;
  const int count = static_cast<int>(cps_.points.cols());
  variable_num_ = 3 * (count - 2 * order_);
  std::vector<double> variables(static_cast<std::size_t>(variable_num_));
  memcpy(variables.data(), cps_.points.data() + 3 * order_,
         variables.size() * sizeof(double));

  struct Context {
    BsplineOptimizer *optimizer;
    double rho{1.0};
    bool useBodyLimits;
    Eigen::Matrix<double, 2, 3> bodyAxes;
    Eigen::Vector2d bodyLimits;
    std::vector<double> multipliers;
    std::vector<double> constraints;
  } context;
  context.optimizer = this;
  context.useBodyLimits = bodyYaw && maxBodyVx > 0.0 && maxBodyVy > 0.0;
  const double yaw = bodyYaw.value_or(0.0);
  const double cosine = std::cos(yaw), sine = std::sin(yaw);
  context.bodyAxes << cosine, sine, 0.0, -sine, cosine, 0.0;
  context.bodyLimits << maxBodyVx, maxBodyVy;
  const int velocityConstraints = context.useBodyLimits ? 3 : 1;
  context.multipliers.resize(count - 2 + velocityConstraints * (count - 3), 0.0);
  context.constraints = context.multipliers;

  auto evaluate = +[](void *data, const double *values, double *gradient, int size) {
    auto &context = *static_cast<Context *>(data);
    auto &optimizer = *context.optimizer;
    double cost;
    optimizer.combineCostRefine(values, gradient, cost, size);
    const auto &points = optimizer.cps_.points;
    const double h = optimizer.bspline_interval_;
    const double accelerationLimitSquared = optimizer.max_acc_ * optimizer.max_acc_;
    const double velocityLimitSquared = optimizer.max_vel_ * optimizer.max_vel_;
    resetGradScratch(optimizer.refine_additional_, points.cols());
    Eigen::MatrixXd &additional = optimizer.refine_additional_;
    std::size_t constraint = 0;
    auto penalty = [&](double value) {
      context.constraints[constraint] = value;
      const double multiplier = context.multipliers[constraint++];
      const double shifted = std::max(0.0, multiplier + context.rho * value);
      cost += (shifted * shifted - multiplier * multiplier) / (2.0 * context.rho);
      return shifted;
    };

    for (int i = 0; i + 2 < points.cols(); ++i) {
      const Eigen::Vector3d acceleration =
          (points.col(i) - 2.0 * points.col(i + 1) + points.col(i + 2)) / (h * h);
      const bool adjustable = i + 2 >= optimizer.order_ &&
                              i < points.cols() - optimizer.order_;
      // Only the remaining XY budget can move. Fixed endpoint and Z limits
      // must remain feasible when they already lie on the physical bound.
      const double margin = adjustable ? 1e-6 * std::max(
          0.0, 1.0 - acceleration.z() * acceleration.z() / accelerationLimitSquared) : 0.0;
      const double weight = penalty(
          acceleration.squaredNorm() / accelerationLimitSquared - 1.0 + margin);
      const Eigen::Vector3d derivative =
          2.0 * weight * acceleration / (accelerationLimitSquared * h * h);
      additional.col(i) += derivative;
      additional.col(i + 1) -= 2.0 * derivative;
      additional.col(i + 2) += derivative;
    }
    for (int i = 1; i + 2 < points.cols(); ++i) {
      const Eigen::Vector3d velocity = (points.col(i + 1) - points.col(i)) / h;
      const bool adjustable = i + 1 >= optimizer.order_ &&
                              i < points.cols() - optimizer.order_;
      const double margin = adjustable ? 1e-6 * std::max(
          0.0, 1.0 - velocity.z() * velocity.z() / velocityLimitSquared) : 0.0;
      const double weight = penalty(
          velocity.squaredNorm() / velocityLimitSquared - 1.0 + margin);
      Eigen::Vector3d derivative = 2.0 * weight * velocity / (velocityLimitSquared * h);
      if (context.useBodyLimits) {
        for (int axis = 0; axis < 2; ++axis) {
          const double bodyVelocity = context.bodyAxes.row(axis).dot(velocity);
          const double limitSquared = context.bodyLimits(axis) * context.bodyLimits(axis);
          const double axisMargin = adjustable ? 1e-6 : 0.0;
          const double axisWeight = penalty(bodyVelocity * bodyVelocity / limitSquared -
                                             1.0 + axisMargin);
          derivative += 2.0 * axisWeight * bodyVelocity / (limitSquared * h) *
                        context.bodyAxes.row(axis).transpose();
        }
      }
      additional.col(i) -= derivative;
      additional.col(i + 1) += derivative;
    }
    additional.row(2).setZero();
    for (int i = 0; i < size; ++i)
      gradient[i] += additional.data()[3 * optimizer.order_ + i];
    return cost;
  };

  lbfgs::lbfgs_parameter_t parameters;
  lbfgs::lbfgs_load_default_parameters(&parameters);
  parameters.mem_size = 16;
  parameters.max_iterations = 200;
  // Stop an inexact inner solve before line search polishes floating-point noise.
  parameters.past = 3;
  parameters.delta = 1e-8;
  double previousViolation = std::numeric_limits<double>::infinity();
  std::vector<double> gradient(variables.size());
  for (int outer = 0; outer < 16; ++outer) {
    parameters.g_epsilon = std::clamp(previousViolation * 0.01, 1e-8, 1e-4);
    double cost;
    const int result = lbfgs::lbfgs_optimize(
        variable_num_, variables.data(), &cost, evaluate, nullptr, nullptr, &context, &parameters,
        lbfgs_workspace_.get());
    // A failed line search leaves its last trial in cps_.points. Re-evaluate
    // the solver's accepted variables before exposing controls or constraints.
    evaluate(&context, variables.data(), gradient.data(), variable_num_);
    optimal_points = cps_.points;
    debug_.optimizerReturnCodeValid = true;
    debug_.optimizerReturnCode = result;
    if (result != lbfgs::LBFGS_CONVERGENCE && result != lbfgs::LBFGSERR_MAXIMUMITERATION &&
        result != lbfgs::LBFGS_ALREADY_MINIMIZED && result != lbfgs::LBFGS_STOP) {
      debug_.reason = "optimizer_error";
      return false;
    }

    const auto speedRatio = [&](const Eigen::Vector3d &velocity) {
      double ratio = velocity.norm() / max_vel_;
      if (context.useBodyLimits) {
        const Eigen::Vector2d bodyVelocity = context.bodyAxes * velocity;
        ratio = std::max({ratio, std::abs(bodyVelocity.x()) / maxBodyVx,
                          std::abs(bodyVelocity.y()) / maxBodyVy});
      }
      return ratio;
    };
    const UniformBspline position(cps_.points, 3, ts);
    const UniformBspline velocity = position.getDerivative();
    const auto &velocityControls = velocity.controlPoints();
    const auto acceleration = velocity.getDerivative();
    const auto &accelerationControls = acceleration.controlPoints();
    double physicalRatio = std::max({
        1.0, speedRatio(velocity.evaluateDeBoorT3d(0.0)),
        speedRatio(velocity.evaluateDeBoorT3d(position.getTimeSum())),
        std::sqrt(accelerationControls.colwise().norm().maxCoeff() / max_acc_)});
    for (int i = 1; i + 1 < velocityControls.cols(); ++i)
      physicalRatio = std::max(physicalRatio, speedRatio(velocityControls.col(i)));
    if (physicalRatio <= 1.0 + 1e-9)
      return checkTrajectoryCollisionFree(position);

    const double violation = std::max(
        0.0, *std::max_element(context.constraints.begin(), context.constraints.end()));
    for (std::size_t i = 0; i < context.constraints.size(); ++i)
      context.multipliers[i] = std::max(
          0.0, context.multipliers[i] + context.rho * context.constraints[i]);
    if (violation > previousViolation * 0.5)
      context.rho *= 10.0;
    previousViolation = violation;
  }
  debug_.reason = "dynamic_constraint";
  return false;
}

void BsplineOptimizer::captureReboundYaws(bool allowGuided) {
  rebound_yaws_.assign(static_cast<std::size_t>(cps_.size), 0.0);
  rebound_preview_yaws_.assign(static_cast<std::size_t>(cps_.size), 0.0);
  rebound_measured_.assign(static_cast<std::size_t>(cps_.size), false);
  const bool fixedHeading = grid_map_ != nullptr && grid_map_->hasFixedBodyHeading();
  const int lookaheadCols = fixedHeading ? 0
      : previewColStep(heading_preview_time_s_, bspline_interval_, cps_.size);
  for (int i = 0; i < cps_.size; ++i) {
    const double yawTangent = estimateControlPointYaw(cps_.points, i);
    rebound_yaws_[static_cast<std::size_t>(i)] = yawTangent;
    rebound_preview_yaws_[static_cast<std::size_t>(i)] =
        previewColYaw(cps_.points, i, lookaheadCols, yawTangent);
    rebound_measured_[static_cast<std::size_t>(i)] =
        cps_.direction[static_cast<std::size_t>(i)].empty() ||
        (allowGuided && grid_map_ != nullptr &&
         grid_map_->getInflateOccupancy(cps_.points.col(i), yawTangent) == 0);
  }
}

void BsplineOptimizer::polishClearance() {
  if (grid_map_ == nullptr || cps_.clearance <= 0.0 || lambda2_ <= 0.0 ||
      cps_.size <= 2 * order_) {
    return;
  }
  const bool fixedHeading = grid_map_->hasFixedBodyHeading();
  const int lookaheadCols = fixedHeading ? 0
      : previewColStep(heading_preview_time_s_, bspline_interval_, cps_.size);
  const auto angleDiff = [](double a, double b) {
    return std::atan2(std::sin(a - b), std::cos(a - b));
  };
  bool needsPolish = false;
  for (int i = order_; i < cps_.size - order_ && !needsPolish; ++i) {
    const double yawTangent = estimateControlPointYaw(cps_.points, i);
    if (grid_map_->getInflateOccupancy(cps_.points.col(i), yawTangent) != 0) {
      continue;
    }
    const double yawPreview = previewColYaw(cps_.points, i, lookaheadCols, yawTangent);
    const std::size_t idx = static_cast<std::size_t>(i);
    const bool stale =
        idx >= rebound_measured_.size() || !rebound_measured_[idx] ||
        idx >= rebound_yaws_.size() || std::abs(angleDiff(yawTangent, rebound_yaws_[idx])) > 0.15 ||
        idx >= rebound_preview_yaws_.size() ||
        std::abs(angleDiff(yawPreview, rebound_preview_yaws_[idx])) > 0.15;
    if (!stale) continue;
    const int yawCount = std::abs(angleDiff(yawPreview, yawTangent)) > 1e-4 ? 2 : 1;
    const double yaws[2]{yawTangent, yawPreview};
    for (int yi = 0; yi < yawCount && !needsPolish; ++yi) {
      std::array<GridMap::ClearanceSample, 4> hits{};
      const int hitCount = grid_map_->getMeasuredClearanceHits(
          cps_.points.col(i), yaws[yi], cps_.clearance, hits);
      for (int h = 0; h < hitCount; ++h) {
        if (hits[static_cast<std::size_t>(h)].distanceM < cps_.clearance) {
          needsPolish = true;
          break;
        }
      }
    }
  }
  if (!needsPolish) return;

  double dynScale = 1.0;
  if (max_vel_ > 1e-6 && max_acc_ > 1e-6 && bspline_interval_ > 1e-6) {
    for (int i = 0; i + 1 < cps_.size; ++i) {
      const double v =
          (cps_.points.col(i + 1) - cps_.points.col(i)).norm() / bspline_interval_;
      dynScale = std::max(dynScale, v / max_vel_);
    }
    for (int i = 0; i + 2 < cps_.size; ++i) {
      const double a =
          (cps_.points.col(i + 2) - 2.0 * cps_.points.col(i + 1) + cps_.points.col(i)).norm() /
          (bspline_interval_ * bspline_interval_);
      dynScale = std::max(dynScale, std::sqrt(a / max_acc_));
    }
  }
  const double savedInterval = bspline_interval_;
  // Match retimed interval (+15% headroom) so un-retimed feasibility tension
  // does not crush the soft clearance margin around long detours.
  bspline_interval_ = savedInterval * std::max(1.0, dynScale * 1.15);

  const int start_id = order_;
  const Eigen::MatrixXd safePoints = cps_.points;
  const OptimizationDebug safeDebug = debug_;
  captureReboundYaws(true);

  opt_vars_.resize(static_cast<std::size_t>(variable_num_));
  memcpy(opt_vars_.data(), cps_.points.data() + 3 * start_id,
         static_cast<std::size_t>(variable_num_) * sizeof(opt_vars_[0]));

  lbfgs::lbfgs_parameter_t lbfgs_params;
  lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
  lbfgs_params.mem_size = 16;
  lbfgs_params.max_iterations = 80;
  lbfgs_params.g_epsilon = 0.01;

  iter_num_ = 0;
  force_stop_type_ = DONT_STOP;
  polishing_ = true;
  double final_cost = 0.0;
  const int result = lbfgs::lbfgs_optimize(
      variable_num_, opt_vars_.data(), &final_cost,
      BsplineOptimizer::costFunctionRebound, NULL, BsplineOptimizer::earlyExit,
      this, &lbfgs_params, lbfgs_workspace_.get());
  polishing_ = false;
  bspline_interval_ = savedInterval;
  memcpy(cps_.points.data() + 3 * start_id, opt_vars_.data(),
         static_cast<std::size_t>(variable_num_) * sizeof(opt_vars_[0]));

  const bool okCode =
      result == lbfgs::LBFGS_CONVERGENCE || result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
      result == lbfgs::LBFGS_ALREADY_MINIMIZED || result == lbfgs::LBFGS_STOP;
  if (!okCode ||
      !checkTrajectoryCollisionFree(UniformBspline(cps_.points, 3, bspline_interval_))) {
    cps_.points = safePoints;
    debug_ = safeDebug;
  } else {
    debug_.optimizerReturnCodeValid = true;
    debug_.optimizerReturnCode = result;
    debug_.reason = "accepted";
    debug_.collisionValid = false;
  }
}

bool BsplineOptimizer::rebound_optimize() {
  iter_num_ = 0;
  int start_id = order_;
  int end_id = this->cps_.size - order_;
  variable_num_ = 3 * (end_id - start_id);
  double final_cost;

  int restart_nums = 0, rebound_times = 0;
  bool flag_force_return, flag_occ, success;
  new_lambda2_ = lambda2_;
  constexpr int MAX_RESART_NUMS_SET = 4;
  do {
    /* ---------- prepare ---------- */
    min_cost_ = std::numeric_limits<double>::max();
    iter_num_ = 0;
    flag_force_return = false;
    flag_occ = false;
    success = false;

    opt_vars_.resize(static_cast<std::size_t>(variable_num_));
    memcpy(opt_vars_.data(), cps_.points.data() + 3 * start_id,
           static_cast<std::size_t>(variable_num_) * sizeof(opt_vars_[0]));

    captureReboundYaws(false);

    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
    lbfgs_params.mem_size = 16;
    lbfgs_params.max_iterations = 200;
    lbfgs_params.g_epsilon = 0.01;

    /* ---------- optimize ---------- */
    debug_ = {};
    int result =
        lbfgs::lbfgs_optimize(variable_num_, opt_vars_.data(), &final_cost,
                              BsplineOptimizer::costFunctionRebound,
                              NULL, BsplineOptimizer::earlyExit, this, &lbfgs_params,
                              lbfgs_workspace_.get());
    debug_.optimizerReturnCodeValid = true;
    debug_.optimizerReturnCode = result;
    /* ---------- success temporary, check collision again ---------- */
    if (result == lbfgs::LBFGS_CONVERGENCE || result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
        result == lbfgs::LBFGS_ALREADY_MINIMIZED || result == lbfgs::LBFGS_STOP) {
      flag_force_return = false;
      memcpy(cps_.points.data() + 3 * start_id, opt_vars_.data(),
             static_cast<std::size_t>(variable_num_) * sizeof(opt_vars_[0]));

      UniformBspline traj = UniformBspline(cps_.points, 3, bspline_interval_);
      flag_occ = !checkTrajectoryCollisionFree(traj);
      if (!flag_occ) {
        polishClearance();
      } else if (restart_nums + 1 >= MAX_RESART_NUMS_SET &&
                 debug_.collisionTimeS > bspline_interval_) {
        polishClearance();
        flag_occ = debug_.collisionValid;
      }
      if (flag_occ)
        debug_.reason = debug_.collisionTimeS <= bspline_interval_
                            ? "collision_at_trajectory_start" : "collision_restart_limit";

      if (!flag_occ) {
        success = true;
        debug_.reason = "accepted";
        debug_.collisionValid = false;
      } else  // restart
      {
        restart_nums++;
        initControlPoints(cps_.points, false);
        new_lambda2_ *= 2;

      }
    } else if (result == lbfgs::LBFGSERR_CANCELED) {
      if (debug_.reason == "not_run") debug_.reason = "rebound_restart_limit";
      flag_force_return = true;
      rebound_times++;
    } else {
      debug_.reason = "optimizer_error";
    }

  } while ((flag_occ && restart_nums < MAX_RESART_NUMS_SET) ||
           (flag_force_return && force_stop_type_ == STOP_FOR_REBOUND && rebound_times <= 20));

  return success;
}

bool BsplineOptimizer::checkTrajectoryCollisionFree(const UniformBspline &traj,
                                                    bool check_full_span) {
  double tm, tmp;
  static_cast<void>(traj.getTimeSpan(tm, tmp));
  const auto velocity = traj.getDerivative();
  std::optional<double> heading;
  GridMap::ClearanceDeparture departure;
  departure.canStart = true;
  const Eigen::Vector3d previewDir =
      traj.headingDirection(0.0, velocity, heading_preview_time_s_);
  if (previewDir.head<2>().squaredNorm() > 0.0) {
    departure.previewYaw = std::atan2(previewDir.y(), previewDir.x());
  }
  const Eigen::Vector3d start_pos = traj.evaluateDeBoorT3d(tm);
  const double t_step = std::min(0.01, (tmp - tm) /
      ((traj.evaluateDeBoorT3d(tmp) - start_pos).norm() /
       grid_map_->getResolution()));
  const double check_end = check_full_span ? tmp : tmp * 2.0 / 3.0;
  Eigen::Vector3d pos = start_pos;
  Eigen::Vector3d vel = velocity.evaluateDeBoorT3d(tm);
  for (double t = tm; t < check_end || (departure.active && t < tmp); t += t_step) {
    const double next_t = std::min(t + t_step, tmp);
    const Eigen::Vector3d pos_next = traj.evaluateDeBoorT3d(next_t);
    const Eigen::Vector3d vel_next = velocity.evaluateDeBoorT3d(next_t);
    // Use the execution check's measured start yaw and quiet-motion heading.
    const int collision_state = grid_map_->getTrajectoryOccupancy(
        pos, vel, pos_next, vel_next,
        t - tm, next_t - tm, &heading, &departure);
    if (collision_state != 0) {
      debug_.reason = "collision_after_refine";
      debug_.collisionValid = true;
      debug_.collisionPosition = pos;
      debug_.collisionTimeS = t;
      debug_.collisionState = collision_state;
      return false;
    }
    pos = pos_next;
    vel = vel_next;
  }
  if (departure.active) {
    // A clearance-buffer departure must reach full inflated clearance.
    debug_.reason = "collision_after_refine";
    debug_.collisionValid = true;
    debug_.collisionPosition = start_pos;
    debug_.collisionTimeS = tm;
    debug_.collisionState = 1;
    return false;
  }
  debug_.reason = "accepted";
  debug_.collisionValid = false;
  return true;
}

bool BsplineOptimizer::refine_optimize() {
  iter_num_ = 0;
  const int start_id = order_;
  const int end_id = this->cps_.points.cols() - order_;
  variable_num_ = 3 * (end_id - start_id);

  opt_vars_.resize(static_cast<std::size_t>(variable_num_));
  double final_cost;

  memcpy(opt_vars_.data(), cps_.points.data() + 3 * start_id,
         static_cast<std::size_t>(variable_num_) * sizeof(opt_vars_[0]));

  lbfgs::lbfgs_parameter_t lbfgs_params;
  lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
  lbfgs_params.mem_size = 16;
  lbfgs_params.max_iterations = 200;
  lbfgs_params.g_epsilon = 0.001;

  const int result =
      lbfgs::lbfgs_optimize(variable_num_, opt_vars_.data(), &final_cost,
                            BsplineOptimizer::costFunctionRefine,
                            NULL, NULL, this, &lbfgs_params, lbfgs_workspace_.get());
  debug_.optimizerReturnCodeValid = true;
  debug_.optimizerReturnCode = result;
  // Line-search failures roll q back, while the last callback still holds
  // its rejected trial in cps_.points. Always expose the solver's result.
  memcpy(cps_.points.data() + 3 * start_id, opt_vars_.data(),
         static_cast<std::size_t>(variable_num_) * sizeof(opt_vars_[0]));
  if (result != lbfgs::LBFGS_CONVERGENCE && result != lbfgs::LBFGSERR_MAXIMUMITERATION &&
      result != lbfgs::LBFGS_ALREADY_MINIMIZED && result != lbfgs::LBFGS_STOP) {
    debug_.reason = "optimizer_error";
    return false;
  }

  return checkTrajectoryCollisionFree(UniformBspline(cps_.points, 3, bspline_interval_));
}

void BsplineOptimizer::combineCostRebound(const double *x, double *grad, double &f_combine,
                                          const int n) {
  memcpy(cps_.points.data() + 3 * order_, x, n * sizeof(x[0]));

  /* ---------- evaluate cost and gradient ---------- */
  double f_smoothness, f_distance, f_feasibility;

  resetGradScratch(g_smoothness_, cps_.size);
  resetGradScratch(g_distance_, cps_.size);
  resetGradScratch(g_feasibility_, cps_.size);

  calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness_);
  calcDistanceCostRebound(cps_.points, f_distance, g_distance_, iter_num_, f_smoothness);
  calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility_);

  f_combine = lambda1_ * f_smoothness + new_lambda2_ * f_distance + lambda3_ * f_feasibility;

  if (grad_3d_.rows() != 3 || grad_3d_.cols() != cps_.size) {
    grad_3d_.resize(3, cps_.size);
  }
  grad_3d_.noalias() =
      lambda1_ * g_smoothness_ + new_lambda2_ * g_distance_ + lambda3_ * g_feasibility_;
  grad_3d_.row(2).setZero();
  memcpy(grad, grad_3d_.data() + 3 * order_, n * sizeof(grad[0]));
}

void BsplineOptimizer::combineCostRefine(const double *x, double *grad, double &f_combine,
                                         const int n) {
  memcpy(cps_.points.data() + 3 * order_, x, n * sizeof(x[0]));

  /* ---------- evaluate cost and gradient ---------- */
  double f_smoothness, f_fitness, f_feasibility;

  const Eigen::Index cols = cps_.points.cols();
  resetGradScratch(g_smoothness_, cols);
  resetGradScratch(g_fitness_, cols);
  resetGradScratch(g_feasibility_, cols);

  calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness_);
  calcFitnessCost(cps_.points, f_fitness, g_fitness_);
  calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility_);

  /* ---------- convert to solver format...---------- */
  f_combine = lambda1_ * f_smoothness + lambda4_ * f_fitness + lambda3_ * f_feasibility;

  if (grad_3d_.rows() != 3 || grad_3d_.cols() != cols) {
    grad_3d_.resize(3, cols);
  }
  grad_3d_.noalias() =
      lambda1_ * g_smoothness_ + lambda4_ * g_fitness_ + lambda3_ * g_feasibility_;
  grad_3d_.row(2).setZero();
  memcpy(grad, grad_3d_.data() + 3 * order_, n * sizeof(grad[0]));
}

}  // namespace nav_kernel::local::scan::upstream
