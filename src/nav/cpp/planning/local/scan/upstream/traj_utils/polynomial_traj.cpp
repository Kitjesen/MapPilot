#include "planning/local/scan/upstream/traj_utils/polynomial_traj.h"

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace nav_kernel::local::scan::upstream {
namespace {

struct KnotState {
  double l00{0.0};
  double l10{0.0};
  double l11{0.0};
  double w00{0.0};
  double w01{0.0};
  double w10{0.0};
  double w11{0.0};
  Eigen::Vector3d v{Eigen::Vector3d::Zero()};
  Eigen::Vector3d a{Eigen::Vector3d::Zero()};
};

// Closed-form descending-order quintic coefficients [c5..c0] matching
// p(0)=p0, p'(0)=v0, p''(0)=a0 and p(T)=p1, p'(T)=v1, p''(T)=a1.
void computeQuinticCoeffs(const Eigen::Vector3d &p0, const Eigen::Vector3d &v0,
                          const Eigen::Vector3d &a0, const Eigen::Vector3d &p1,
                          const Eigen::Vector3d &v1, const Eigen::Vector3d &a1,
                          double duration, std::vector<double> &cx,
                          std::vector<double> &cy, std::vector<double> &cz) {
  cx.resize(6);
  cy.resize(6);
  cz.resize(6);
  if (!(duration > 0.0) || !std::isfinite(duration)) {
    for (int axis = 0; axis < 3; ++axis) {
      auto &c = axis == 0 ? cx : (axis == 1 ? cy : cz);
      c[0] = 0.0;
      c[1] = 0.0;
      c[2] = 0.0;
      c[3] = 0.5 * a0(axis);
      c[4] = v0(axis);
      c[5] = p0(axis);
    }
    return;
  }

  const double t = duration;
  const double t2 = t * t;
  const double r = 1.0 / t;
  const double r2 = r * r;
  const double r3 = r2 * r;
  const double r4 = r2 * r2;
  const double r5 = r4 * r;

  const Eigen::Vector3d d0 = (p1 - p0) - v0 * t - (0.5 * t2) * a0;
  const Eigen::Vector3d d1 = ((v1 - v0) - a0 * t) * t;
  const Eigen::Vector3d d2 = (a1 - a0) * t2;

  const Eigen::Vector3d c3 = (10.0 * d0 - 4.0 * d1 + 0.5 * d2) * r3;
  const Eigen::Vector3d c4 = (-15.0 * d0 + 7.0 * d1 - d2) * r4;
  const Eigen::Vector3d c5 = (6.0 * d0 - 3.0 * d1 + 0.5 * d2) * r5;

  for (int axis = 0; axis < 3; ++axis) {
    auto &c = axis == 0 ? cx : (axis == 1 ? cy : cz);
    c[0] = c5(axis);
    c[1] = c4(axis);
    c[2] = c3(axis);
    c[3] = 0.5 * a0(axis);
    c[4] = v0(axis);
    c[5] = p0(axis);
  }
}

}  // namespace

PolynomialTraj PolynomialTraj::minSnapTraj(const Eigen::MatrixXd &Pos, const Eigen::Vector3d &start_vel,
                                           const Eigen::Vector3d &end_vel, const Eigen::Vector3d &start_acc,
                                           const Eigen::Vector3d &end_acc, const Eigen::VectorXd &Time)
{
  const int seg_num = static_cast<int>(Time.size());
  if (seg_num <= 0 || Pos.rows() < 3 || Pos.cols() < seg_num + 1)
    return {};
  if (seg_num == 1) {
    return one_segment_traj_gen(Pos.col(0).head<3>(), start_vel, start_acc,
                                Pos.col(1).head<3>(), end_vel, end_acc, Time(0));
  }
  for (int k = 0; k < seg_num; ++k) {
    if (!(Time(k) > 0.0) || !std::isfinite(Time(k)))
      return {};
  }

  // Exact O(N) 2x2 block-tridiagonal Cholesky solve for the interior (v, a)
  // unknowns of the minimum-jerk (quintic) objective:
  //   sum_k int_0^{T_k} (p_k'''(tau))^2 dtau.
  // Each segment k contributes closed-form Hessian blocks in 1/T_k, so the
  // reduced normal matrix Rpp is strictly SPD and block-tridiagonal with
  // 2x2 diagonal blocks D_m and upper off-diagonal blocks U_m = H_LR^(m+1).
  const int interior = seg_num - 1;
  std::vector<KnotState> knots(static_cast<std::size_t>(interior));

  double rL = 1.0 / Time(0);
  double rL2 = rL * rL;
  double rL3 = rL2 * rL;
  double rL4 = rL2 * rL2;
  Eigen::Vector3d dpL = Pos.col(1).head<3>() - Pos.col(0).head<3>();

  for (int m = 0; m < interior; ++m) {
    const double rR = 1.0 / Time(m + 1);
    const double rR2 = rR * rR;
    const double rR3 = rR2 * rR;
    const double rR4 = rR2 * rR2;
    const Eigen::Vector3d dpR = Pos.col(m + 2).head<3>() - Pos.col(m + 1).head<3>();

    double d00 = 192.0 * (rL3 + rR3);
    double d01 = 36.0 * (rR2 - rL2);
    double d11 = 9.0 * (rL + rR);

    Eigen::Vector3d bv = (360.0 * rL4) * dpL + (360.0 * rR4) * dpR;
    Eigen::Vector3d ba = (-60.0 * rL3) * dpL + (60.0 * rR3) * dpR;

    if (m == 0) {
      bv -= (168.0 * rL3) * start_vel;
      bv -= (24.0 * rL2) * start_acc;
      ba += (24.0 * rL2) * start_vel;
      ba += (3.0 * rL) * start_acc;
    }
    if (m == interior - 1) {
      bv -= (168.0 * rR3) * end_vel;
      bv += (24.0 * rR2) * end_acc;
      ba -= (24.0 * rR2) * end_vel;
      ba += (3.0 * rR) * end_acc;
    }

    if (m > 0) {
      const KnotState &prev = knots[static_cast<std::size_t>(m - 1)];
      d00 -= prev.w00 * prev.w00 + prev.w10 * prev.w10;
      d01 -= prev.w00 * prev.w01 + prev.w10 * prev.w11;
      d11 -= prev.w01 * prev.w01 + prev.w11 * prev.w11;
      bv -= prev.w00 * prev.v + prev.w10 * prev.a;
      ba -= prev.w01 * prev.v + prev.w11 * prev.a;
    }

    if (!(d00 > 0.0))
      return {};
    const double l00 = std::sqrt(d00);
    const double invL00 = 1.0 / l00;
    const double l10 = d01 * invL00;
    const double s11 = d11 - l10 * l10;
    if (!(s11 > 0.0))
      return {};
    const double l11 = std::sqrt(s11);
    const double invL11 = 1.0 / l11;

    KnotState &cur = knots[static_cast<std::size_t>(m)];
    cur.l00 = l00;
    cur.l10 = l10;
    cur.l11 = l11;
    cur.v = bv * invL00;
    cur.a = (ba - l10 * cur.v) * invL11;

    if (m + 1 < interior) {
      const double u00 = 168.0 * rR3;
      const double u01 = -24.0 * rR2;
      const double u10 = 24.0 * rR2;
      const double u11 = -3.0 * rR;
      cur.w00 = u00 * invL00;
      cur.w01 = u01 * invL00;
      cur.w10 = (u10 - l10 * cur.w00) * invL11;
      cur.w11 = (u11 - l10 * cur.w01) * invL11;
    }

    rL = rR;
    rL2 = rR2;
    rL3 = rR3;
    rL4 = rR4;
    dpL = dpR;
  }

  for (int m = interior - 1; m >= 0; --m) {
    KnotState &cur = knots[static_cast<std::size_t>(m)];
    if (m + 1 < interior) {
      const KnotState &next = knots[static_cast<std::size_t>(m + 1)];
      cur.v -= cur.w00 * next.v + cur.w01 * next.a;
      cur.a -= cur.w10 * next.v + cur.w11 * next.a;
    }
    cur.a /= cur.l11;
    cur.v = (cur.v - cur.l10 * cur.a) / cur.l00;
  }

  PolynomialTraj poly_traj;
  poly_traj.times.reserve(static_cast<std::size_t>(seg_num));
  poly_traj.cxs.reserve(static_cast<std::size_t>(seg_num));
  poly_traj.cys.reserve(static_cast<std::size_t>(seg_num));
  poly_traj.czs.reserve(static_cast<std::size_t>(seg_num));

  for (int k = 0; k < seg_num; ++k) {
    const Eigen::Vector3d p0 = Pos.col(k).head<3>();
    const Eigen::Vector3d p1 = Pos.col(k + 1).head<3>();
    const Eigen::Vector3d &v0 =
        k == 0 ? start_vel : knots[static_cast<std::size_t>(k - 1)].v;
    const Eigen::Vector3d &a0 =
        k == 0 ? start_acc : knots[static_cast<std::size_t>(k - 1)].a;
    const Eigen::Vector3d &v1 =
        k == seg_num - 1 ? end_vel : knots[static_cast<std::size_t>(k)].v;
    const Eigen::Vector3d &a1 =
        k == seg_num - 1 ? end_acc : knots[static_cast<std::size_t>(k)].a;
    vector<double> cx, cy, cz;
    computeQuinticCoeffs(p0, v0, a0, p1, v1, a1, Time(k), cx, cy, cz);
    poly_traj.addSegment(std::move(cx), std::move(cy), std::move(cz), Time(k));
  }

  return poly_traj;
}

PolynomialTraj PolynomialTraj::one_segment_traj_gen(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                    const Eigen::Vector3d &end_pt, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
                                                    double t)
{
  vector<double> cx, cy, cz;
  computeQuinticCoeffs(start_pt, start_vel, start_acc,
                       end_pt, end_vel, end_acc, t, cx, cy, cz);
  PolynomialTraj poly_traj;
  poly_traj.addSegment(std::move(cx), std::move(cy), std::move(cz), t);
  return poly_traj;
}


}  // namespace nav_kernel::local::scan::upstream
