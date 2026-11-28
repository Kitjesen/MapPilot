#ifndef _BSPLINE_OPTIMIZER_H_
#define _BSPLINE_OPTIMIZER_H_

#include <Eigen/Eigen>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "planning/local/scan/upstream/bspline_opt/uniform_bspline.h"
#include "planning/local/scan/upstream/path_searching/dyn_a_star.h"
#include "planning/local/scan/upstream/plan_env/grid_map.h"

extern "C" {
struct LtScanOptWorkspaceHandle;
}

// Gradient and elastic band optimization
//
// Input: occupancy queries and a sequence of control points
// Output: the optimized sequence of points
// The format of points: 3 x N matrix, each column is a point
namespace nav_kernel::local::scan::upstream {

struct BsplineOptimizerParams {
  double lambda_smooth{-1.0};
  double lambda_collision{-1.0};
  double lambda_feasibility{-1.0};
  double lambda_fitness{-1.0};
  double dist0{-1.0};
  double max_vel{-1.0};
  double max_acc{-1.0};
  double heading_preview_time_s{0.8};
  int order{3};
};

struct OptimizationDebug {
  std::string reason{"not_run"};
  bool optimizerReturnCodeValid{false};
  int optimizerReturnCode{0};
  bool collisionValid{false};
  // Rejected segment start, or the control point for an early solver abort.
  // GridMap returns occupancy only, not the obstacle voxel that was hit.
  Eigen::Vector3d collisionPosition{Eigen::Vector3d::Zero()};
  double collisionTimeS{-1.0};  // -1 means a control point without trajectory time.
  int collisionState{0};
};

class ControlPoints {
 public:
  double clearance{0.0};
  int size{0};
  Eigen::MatrixXd points;
  std::vector<std::vector<Eigen::Vector3d>> base_point;
  std::vector<std::vector<Eigen::Vector3d>> direction;
  std::vector<bool> flag_temp;

  void resize(const int size_set) {
    size = size_set;

    base_point.clear();
    direction.clear();
    flag_temp.clear();

    points.resize(3, size_set);
    base_point.resize(size);
    direction.resize(size);
    flag_temp.resize(size);
  }
};

class BsplineOptimizer {
 public:
  BsplineOptimizer();
  ~BsplineOptimizer();
  BsplineOptimizer(const BsplineOptimizer &) = delete;
  BsplineOptimizer &operator=(const BsplineOptimizer &) = delete;

  /* main API */
  void setEnvironment(const GridMap::Ptr &env);
  void setParam(const BsplineOptimizerParams &params);

  /* helper function */
  void setControlPoints(const Eigen::MatrixXd &points);
  void setBsplineInterval(const double &ts);

  std::shared_ptr<AStar> a_star_;
  std::vector<Eigen::Vector3d> ref_pts_;

  std::vector<std::vector<Eigen::Vector3d>> initControlPoints(Eigen::MatrixXd &init_points,
                                                              bool flag_first_init = true);
  bool BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points,
                                  double ts);  // must be called after initControlPoints()
  bool BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points, const double ts,
                                 Eigen::MatrixXd &optimal_points);
  // Preserve endpoint P/V/A and Z while enforcing physical motion limits.
  bool refineConstrained(const Eigen::MatrixXd &init_points, double ts,
                         Eigen::MatrixXd &optimal_points, double maxBodyVx,
                         double maxBodyVy, std::optional<double> bodyYaw);
  // Upstream refinement checks the closest two thirds; the FSM checks execution.
  bool checkTrajectoryCollisionFree(const UniformBspline &trajectory,
                                    bool check_full_span = false);

  inline int getOrder(void) { return order_; }

  // Result of the most recent optimization, with the latest collision check.
  const OptimizationDebug &optimizationDebug() const noexcept { return debug_; }

 private:
  OptimizationDebug debug_;
  GridMap::Ptr grid_map_;

  double bspline_interval_{0.0};
  int order_{3};
  double lambda1_{0.0};
  double lambda2_{0.0};
  double lambda3_{0.0};
  double lambda4_{0.0};
  double dist0_{0.0};
  double max_vel_{0.0};
  double max_acc_{0.0};
  double heading_preview_time_s_{0.8};

  ControlPoints cps_;
  std::vector<std::int32_t> flat_pair_offsets_;
  std::vector<double> flat_base_dirs_;
  LtScanOptWorkspaceHandle *rust_workspace_{nullptr};

  void syncReboundGuides();
  bool rebound_optimize();
  bool refine_optimize();

 public:
  typedef std::unique_ptr<BsplineOptimizer> Ptr;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace nav_kernel::local::scan::upstream
#endif
