#include "planning/local/scan/upstream/traj_utils/polynomial_traj.h"

#include <cstddef>
#include <utility>
#include <vector>

#include "lingtu_nav_core.h"

namespace nav_kernel::local::scan::upstream {

PolynomialTraj PolynomialTraj::minSnapTraj(const Eigen::MatrixXd &Pos, const Eigen::Vector3d &start_vel,
                                           const Eigen::Vector3d &end_vel, const Eigen::Vector3d &start_acc,
                                           const Eigen::Vector3d &end_acc, const Eigen::VectorXd &Time)
{
  const int seg_num = static_cast<int>(Time.size());
  if (seg_num <= 0 || Pos.rows() < 3 || Pos.cols() < seg_num + 1)
    return {};

  const std::size_t pos_count = static_cast<std::size_t>(seg_num + 1);
  std::vector<double> packed_pos;
  const double *pos_ptr = Pos.data();
  if (Pos.rows() != 3) {
    packed_pos.resize(pos_count * 3U);
    for (std::size_t i = 0; i < pos_count; ++i) {
      packed_pos[3U * i] = Pos(0, static_cast<Eigen::Index>(i));
      packed_pos[3U * i + 1U] = Pos(1, static_cast<Eigen::Index>(i));
      packed_pos[3U * i + 2U] = Pos(2, static_cast<Eigen::Index>(i));
    }
    pos_ptr = packed_pos.data();
  }

  std::vector<double> coeffs(static_cast<std::size_t>(seg_num) * 18U, 0.0);
  if (lt_scan_poly_min_snap(pos_ptr, pos_count, start_vel.data(), end_vel.data(),
                            start_acc.data(), end_acc.data(), Time.data(),
                            static_cast<std::size_t>(seg_num), coeffs.data(),
                            coeffs.size()) != 0) {
    return {};
  }

  PolynomialTraj poly_traj;
  poly_traj.times.reserve(static_cast<std::size_t>(seg_num));
  poly_traj.cxs.reserve(static_cast<std::size_t>(seg_num));
  poly_traj.cys.reserve(static_cast<std::size_t>(seg_num));
  poly_traj.czs.reserve(static_cast<std::size_t>(seg_num));

  for (int k = 0; k < seg_num; ++k) {
    const double *seg = coeffs.data() + static_cast<std::size_t>(k) * 18U;
    poly_traj.addSegment(vector<double>(seg, seg + 6),
                         vector<double>(seg + 6, seg + 12),
                         vector<double>(seg + 12, seg + 18), Time(k));
  }
  return poly_traj;
}

PolynomialTraj PolynomialTraj::one_segment_traj_gen(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                    const Eigen::Vector3d &end_pt, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
                                                    double t)
{
  double coeffs[18]{};
  (void)lt_scan_poly_one_segment(start_pt.data(), start_vel.data(), start_acc.data(),
                                 end_pt.data(), end_vel.data(), end_acc.data(), t, coeffs);
  PolynomialTraj poly_traj;
  poly_traj.addSegment(vector<double>(coeffs, coeffs + 6),
                       vector<double>(coeffs + 6, coeffs + 12),
                       vector<double>(coeffs + 12, coeffs + 18), t);
  return poly_traj;
}

}  // namespace nav_kernel::local::scan::upstream
