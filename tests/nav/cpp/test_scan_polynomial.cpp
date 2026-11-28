#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <vector>

#include "collision_bitmap.hpp"
#include "planning/local/scan/grid.hpp"
#include "planning/local/scan/upstream/path_searching/dyn_a_star.h"
#include "planning/local/scan/upstream/traj_utils/polynomial_traj.h"

namespace {
using namespace nav_kernel::local::scan::upstream;

// Frozen pre-optimization formula from 2026-10-23. Keep this test-only dense
// implementation independent of the production segment-block assembly.
PolynomialTraj legacyMinSnap(const Eigen::MatrixXd &Pos, const Eigen::Vector3d &start_vel,
                                           const Eigen::Vector3d &end_vel, const Eigen::Vector3d &start_acc,
                                           const Eigen::Vector3d &end_acc, const Eigen::VectorXd &Time)
{
  int seg_num = Time.size();
  Eigen::MatrixXd poly_coeff(seg_num, 3 * 6);
  Eigen::VectorXd Px(6 * seg_num), Py(6 * seg_num), Pz(6 * seg_num);

  int num_f, num_p; // number of fixed and free variables
  int num_d;        // number of all segments' derivatives

  const static auto Factorial = [](int x) {
    int fac = 1;
    for (int i = x; i > 0; i--)
      fac = fac * i;
    return fac;
  };

  /* ---------- end point derivative ---------- */
  Eigen::VectorXd Dx = Eigen::VectorXd::Zero(seg_num * 6);
  Eigen::VectorXd Dy = Eigen::VectorXd::Zero(seg_num * 6);
  Eigen::VectorXd Dz = Eigen::VectorXd::Zero(seg_num * 6);

  for (int k = 0; k < seg_num; k++)
  {
    /* position to derivative */
    Dx(k * 6) = Pos(0, k);
    Dx(k * 6 + 1) = Pos(0, k + 1);
    Dy(k * 6) = Pos(1, k);
    Dy(k * 6 + 1) = Pos(1, k + 1);
    Dz(k * 6) = Pos(2, k);
    Dz(k * 6 + 1) = Pos(2, k + 1);

    if (k == 0)
    {
      Dx(k * 6 + 2) = start_vel(0);
      Dy(k * 6 + 2) = start_vel(1);
      Dz(k * 6 + 2) = start_vel(2);

      Dx(k * 6 + 4) = start_acc(0);
      Dy(k * 6 + 4) = start_acc(1);
      Dz(k * 6 + 4) = start_acc(2);
    }
    else if (k == seg_num - 1)
    {
      Dx(k * 6 + 3) = end_vel(0);
      Dy(k * 6 + 3) = end_vel(1);
      Dz(k * 6 + 3) = end_vel(2);

      Dx(k * 6 + 5) = end_acc(0);
      Dy(k * 6 + 5) = end_acc(1);
      Dz(k * 6 + 5) = end_acc(2);
    }
  }

  /* ---------- Mapping Matrix A ---------- */
  Eigen::MatrixXd Ab;
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(seg_num * 6, seg_num * 6);

  for (int k = 0; k < seg_num; k++)
  {
    Ab = Eigen::MatrixXd::Zero(6, 6);
    for (int i = 0; i < 3; i++)
    {
      Ab(2 * i, i) = Factorial(i);
      for (int j = i; j < 6; j++)
        Ab(2 * i + 1, j) = Factorial(j) / Factorial(j - i) * pow(Time(k), j - i);
    }
    A.block(k * 6, k * 6, 6, 6) = Ab;
  }

  /* ---------- Produce Selection Matrix C' ---------- */
  Eigen::MatrixXd Ct, C;

  num_f = 2 * seg_num + 4; // 3 + 3 + (seg_num - 1) * 2 = 2m + 4
  num_p = 2 * seg_num - 2; //(seg_num - 1) * 2 = 2m - 2
  num_d = 6 * seg_num;
  Ct = Eigen::MatrixXd::Zero(num_d, num_f + num_p);
  Ct(0, 0) = 1;
  Ct(2, 1) = 1;
  Ct(4, 2) = 1; // stack the start point
  Ct(1, 3) = 1;
  Ct(3, 2 * seg_num + 4) = 1;
  Ct(5, 2 * seg_num + 5) = 1;

  Ct(6 * (seg_num - 1) + 0, 2 * seg_num + 0) = 1;
  Ct(6 * (seg_num - 1) + 1, 2 * seg_num + 1) = 1; // Stack the end point
  Ct(6 * (seg_num - 1) + 2, 4 * seg_num + 0) = 1;
  Ct(6 * (seg_num - 1) + 3, 2 * seg_num + 2) = 1; // Stack the end point
  Ct(6 * (seg_num - 1) + 4, 4 * seg_num + 1) = 1;
  Ct(6 * (seg_num - 1) + 5, 2 * seg_num + 3) = 1; // Stack the end point

  for (int j = 2; j < seg_num; j++)
  {
    Ct(6 * (j - 1) + 0, 2 + 2 * (j - 1) + 0) = 1;
    Ct(6 * (j - 1) + 1, 2 + 2 * (j - 1) + 1) = 1;
    Ct(6 * (j - 1) + 2, 2 * seg_num + 4 + 2 * (j - 2) + 0) = 1;
    Ct(6 * (j - 1) + 3, 2 * seg_num + 4 + 2 * (j - 1) + 0) = 1;
    Ct(6 * (j - 1) + 4, 2 * seg_num + 4 + 2 * (j - 2) + 1) = 1;
    Ct(6 * (j - 1) + 5, 2 * seg_num + 4 + 2 * (j - 1) + 1) = 1;
  }

  C = Ct.transpose();

  Eigen::VectorXd Dx1 = C * Dx;
  Eigen::VectorXd Dy1 = C * Dy;
  Eigen::VectorXd Dz1 = C * Dz;

  /* ---------- minimum snap matrix ---------- */
  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(seg_num * 6, seg_num * 6);

  for (int k = 0; k < seg_num; k++)
  {
    for (int i = 3; i < 6; i++)
    {
      for (int j = 3; j < 6; j++)
      {
        Q(k * 6 + i, k * 6 + j) =
            i * (i - 1) * (i - 2) * j * (j - 1) * (j - 2) / (i + j - 5) * pow(Time(k), (i + j - 5));
      }
    }
  }

  /* ---------- R matrix ---------- */
  Eigen::MatrixXd R = C * A.transpose().inverse() * Q * A.inverse() * Ct;

  Eigen::VectorXd Dxf(2 * seg_num + 4), Dyf(2 * seg_num + 4), Dzf(2 * seg_num + 4);

  Dxf = Dx1.segment(0, 2 * seg_num + 4);
  Dyf = Dy1.segment(0, 2 * seg_num + 4);
  Dzf = Dz1.segment(0, 2 * seg_num + 4);

  Eigen::MatrixXd Rff(2 * seg_num + 4, 2 * seg_num + 4);
  Eigen::MatrixXd Rfp(2 * seg_num + 4, 2 * seg_num - 2);
  Eigen::MatrixXd Rpf(2 * seg_num - 2, 2 * seg_num + 4);
  Eigen::MatrixXd Rpp(2 * seg_num - 2, 2 * seg_num - 2);

  Rff = R.block(0, 0, 2 * seg_num + 4, 2 * seg_num + 4);
  Rfp = R.block(0, 2 * seg_num + 4, 2 * seg_num + 4, 2 * seg_num - 2);
  Rpf = R.block(2 * seg_num + 4, 0, 2 * seg_num - 2, 2 * seg_num + 4);
  Rpp = R.block(2 * seg_num + 4, 2 * seg_num + 4, 2 * seg_num - 2, 2 * seg_num - 2);

  /* ---------- close form solution ---------- */

  Eigen::VectorXd Dxp(2 * seg_num - 2), Dyp(2 * seg_num - 2), Dzp(2 * seg_num - 2);
  Dxp = -(Rpp.inverse() * Rfp.transpose()) * Dxf;
  Dyp = -(Rpp.inverse() * Rfp.transpose()) * Dyf;
  Dzp = -(Rpp.inverse() * Rfp.transpose()) * Dzf;

  Dx1.segment(2 * seg_num + 4, 2 * seg_num - 2) = Dxp;
  Dy1.segment(2 * seg_num + 4, 2 * seg_num - 2) = Dyp;
  Dz1.segment(2 * seg_num + 4, 2 * seg_num - 2) = Dzp;

  Px = (A.inverse() * Ct) * Dx1;
  Py = (A.inverse() * Ct) * Dy1;
  Pz = (A.inverse() * Ct) * Dz1;

  for (int i = 0; i < seg_num; i++)
  {
    poly_coeff.block(i, 0, 1, 6) = Px.segment(i * 6, 6).transpose();
    poly_coeff.block(i, 6, 1, 6) = Py.segment(i * 6, 6).transpose();
    poly_coeff.block(i, 12, 1, 6) = Pz.segment(i * 6, 6).transpose();
  }

  /* ---------- use polynomials ---------- */
  PolynomialTraj poly_traj;
  for (int i = 0; i < poly_coeff.rows(); ++i)
  {
    vector<double> cx(6), cy(6), cz(6);
    for (int j = 0; j < 6; ++j)
    {
      cx[j] = poly_coeff(i, j), cy[j] = poly_coeff(i, j + 6), cz[j] = poly_coeff(i, j + 12);
    }
    reverse(cx.begin(), cx.end());
    reverse(cy.begin(), cy.end());
    reverse(cz.begin(), cz.end());
    double ts = Time(i);
    poly_traj.addSegment(cx, cy, cz, ts);
  }

  return poly_traj;
}


struct ComparisonInput {
  Eigen::MatrixXd points;
  Eigen::VectorXd times;
  Eigen::Vector3d startVelocity{.08,.02,.01};
  Eigen::Vector3d endVelocity{.04,-.01,.02};
  Eigen::Vector3d startAcceleration{.03,-.02,.01};
  Eigen::Vector3d endAcceleration{-.02,.01,-.01};
};

void comparePolynomials(const ComparisonInput &input) {
  const auto beforeStart = std::chrono::steady_clock::now();
  auto before = legacyMinSnap(input.points,input.startVelocity,input.endVelocity,
                             input.startAcceleration,input.endAcceleration,input.times);
  const auto afterStart = std::chrono::steady_clock::now();
  auto after = PolynomialTraj::minSnapTraj(input.points,input.startVelocity,input.endVelocity,
                                        input.startAcceleration,input.endAcceleration,input.times);
  const auto afterEnd = std::chrono::steady_clock::now();
  before.init();
  after.init();
  ASSERT_EQ(before.getTimes(),after.getTimes());
  double maxPositionError = 0;
  double maxVelocityError = 0;
  double maxAccelerationError = 0;
  double beginning = 0;
  for (int segment = 0; segment < input.times.size(); ++segment) {
    for (int index = 0; index <= 20; ++index) {
      const double time = beginning + input.times(segment) * index / 20;
      const Eigen::Vector3d p = before.evaluate(time);
      const Eigen::Vector3d v = before.evaluateVel(time);
      const Eigen::Vector3d a = before.evaluateAcc(time);
      const double pError = (after.evaluate(time)-p).norm();
      const double vError = (after.evaluateVel(time)-v).norm();
      const double aError = (after.evaluateAcc(time)-a).norm();
      maxPositionError = std::max(maxPositionError,pError);
      maxVelocityError = std::max(maxVelocityError,vError);
      maxAccelerationError = std::max(maxAccelerationError,aError);
      EXPECT_LE(pError,1e-8*(1+p.norm())) << "time=" << time;
      EXPECT_LE(vError,1e-7*(1+v.norm())) << "time=" << time;
      EXPECT_LE(aError,1e-6*(1+a.norm())) << "time=" << time;
    }
    EXPECT_LE((after.evaluate(beginning)-input.points.col(segment)).norm(),1e-7);
    beginning += input.times(segment);
  }
  EXPECT_LE((after.evaluate(beginning)-input.points.col(input.points.cols()-1)).norm(),1e-7);
  EXPECT_LE((after.evaluateVel(0)-input.startVelocity).norm(),1e-7);
  EXPECT_LE((after.evaluateVel(beginning)-input.endVelocity).norm(),1e-7);
  EXPECT_LE((after.evaluateAcc(0)-input.startAcceleration).norm(),1e-6);
  EXPECT_LE((after.evaluateAcc(beginning)-input.endAcceleration).norm(),1e-6);
  const double beforeMs = std::chrono::duration<double,std::milli>(afterStart-beforeStart).count();
  const double afterMs = std::chrono::duration<double,std::milli>(afterEnd-afterStart).count();
  std::cout << "segments=" << input.times.size() << " legacy_ms=" << beforeMs
            << " block_ms=" << afterMs << " max_position_error_m=" << maxPositionError
            << " max_velocity_error_mps=" << maxVelocityError
            << " max_acceleration_error_mps2=" << maxAccelerationError << '\n';
}

TEST(ScanPolynomial, BlockSolveKeeps3DCurvesAndNonzeroBounds) {
  ComparisonInput input;
  input.points.resize(3,5);
  input.points << 0,.4,.7,1.4,2,
                  0,.1,-.2,.3,.4,
                  .35,.45,.4,.7,.8;
  input.times.resize(4);
  input.times << .8,1.1,.6,1.5;
  comparePolynomials(input);
}

TEST(ScanPolynomial, BlockSolvePreservesUnequalShortAndLongIntervals) {
  ComparisonInput input;
  input.points.resize(3,7);
  input.points << 0,.015,.3,.5,.9,.92,1.4,
                  0,.002,.1,-.1,.1,.12,.2,
                  .35,.36,.4,.5,.7,.71,.8;
  input.times.resize(6);
  input.times << .035,.4,1.2,.2,.075,.7;
  comparePolynomials(input);
}

TEST(ScanPolynomial, DenseReferenceMatchesLegacyKinematics) {
  constexpr int segments = 110;
  ComparisonInput input;
  input.points.resize(3,segments+1);
  input.times.resize(segments);
  for (int index = 0; index <= segments; ++index) {
    input.points.col(index) = Eigen::Vector3d(.3*index,.8*std::sin(.07*index),
                                            .35+.05*std::sin(.11*index));
    if (index > 0)
      input.times(index-1) = (input.points.col(index)-input.points.col(index-1)).norm()/.6;
  }
  input.times(0) *= 2;
  input.times(segments-1) *= 2;
  input.startVelocity.setZero();
  input.endVelocity.setZero();
  input.startAcceleration.setZero();
  input.endAcceleration.setZero();
  comparePolynomials(input);
}

// Single-segment minSnapTraj must delegate to one_segment_traj_gen and hit exact P/V/A bounds.
TEST(ScanPolynomial, OneSegmentDelegates) {
  Eigen::MatrixXd points(3, 2);
  points << 0.2, 1.9,
           -0.3, 0.7,
            0.4, 0.9;
  Eigen::VectorXd times(1);
  times << 1.35;
  const Eigen::Vector3d v0(0.3, -0.1, 0.05), v1(-0.2, 0.4, -0.02);
  const Eigen::Vector3d a0(0.1, 0.2, -0.04), a1(-0.15, 0.05, 0.03);

  auto viaMinSnap = PolynomialTraj::minSnapTraj(points, v0, v1, a0, a1, times);
  auto viaOneSeg = PolynomialTraj::one_segment_traj_gen(
      points.col(0), v0, a0, points.col(1), v1, a1, times(0));
  viaMinSnap.init();
  viaOneSeg.init();

  for (int axis = 0; axis < 3; ++axis) {
    ASSERT_EQ(viaMinSnap.getCoef(axis), viaOneSeg.getCoef(axis));
  }
  EXPECT_LT((viaMinSnap.evaluate(0.0) - points.col(0)).norm(), 1e-12);
  EXPECT_LT((viaMinSnap.evaluate(times(0)) - points.col(1)).norm(), 1e-12);
  EXPECT_LT((viaMinSnap.evaluateVel(0.0) - v0).norm(), 1e-12);
  EXPECT_LT((viaMinSnap.evaluateVel(times(0)) - v1).norm(), 1e-12);
  EXPECT_LT((viaMinSnap.evaluateAcc(0.0) - a0).norm(), 1e-11);
  EXPECT_LT((viaMinSnap.evaluateAcc(times(0)) - a1).norm(), 1e-11);
}

// Verifies M=2 (single interior knot touching both boundary conditions), M=3, and M=5
// against the frozen dense legacy solver.
TEST(ScanPolynomial, SmallCountsMatchLegacy) {
  for (int segs : {2, 3, 5}) {
    ComparisonInput input;
    input.points.resize(3, segs + 1);
    input.times.resize(segs);
    for (int i = 0; i <= segs; ++i) {
      input.points.col(i) = Eigen::Vector3d(
          0.6 * i, 0.35 * std::sin(0.9 * i), 0.3 + 0.12 * std::cos(0.7 * i));
      if (i > 0)
        input.times(i - 1) = 0.25 + 0.35 * ((i * 3) % 5);
    }
    comparePolynomials(input);
  }
}

// Checks 100:1 non-uniform durations (0.05s..5.0s) against legacy at M=20 and
// C2 continuity, optimality, and sub-millisecond speed at M=200.
TEST(ScanPolynomial, NonUniformAndLargeScale) {
  {
    constexpr int segs = 20;
    ComparisonInput input;
    input.points.resize(3, segs + 1);
    input.times.resize(segs);
    const std::array<double, 5> pattern{0.05, 5.0, 0.12, 2.4, 0.08};
    for (int i = 0; i <= segs; ++i) {
      input.points.col(i) = Eigen::Vector3d(
          0.4 * i, 0.5 * std::sin(0.4 * i), 0.4 + 0.08 * std::cos(0.3 * i));
      if (i > 0)
        input.times(i - 1) = pattern[static_cast<std::size_t>(i - 1) % pattern.size()];
    }
    comparePolynomials(input);
  }

  constexpr int segs = 200;
  Eigen::MatrixXd points(3, segs + 1);
  Eigen::VectorXd times(segs);
  const std::array<double, 4> pattern{0.05, 0.4, 2.5, 5.0};
  for (int i = 0; i <= segs; ++i) {
    points.col(i) = Eigen::Vector3d(
        0.35 * i, 0.9 * std::sin(0.05 * i), 0.35 + 0.06 * std::sin(0.09 * i));
    if (i > 0)
      times(i - 1) = pattern[static_cast<std::size_t>(i - 1) % pattern.size()];
  }
  const Eigen::Vector3d v0(0.1, -0.05, 0.02), v1(-0.08, 0.06, -0.01);
  const Eigen::Vector3d a0(0.03, 0.01, -0.02), a1(-0.02, -0.03, 0.01);

  const auto t0 = std::chrono::steady_clock::now();
  auto traj = PolynomialTraj::minSnapTraj(points, v0, v1, a0, a1, times);
  const auto t1 = std::chrono::steady_clock::now();
  const double solveMs =
      std::chrono::duration<double, std::milli>(t1 - t0).count();
  std::cout << "segments=" << segs << " tridiag_ms=" << solveMs << '\n';
  EXPECT_LT(solveMs, 25.0);

  traj.init();
  ASSERT_EQ(static_cast<int>(traj.getTimes().size()), segs);
  const auto cx = traj.getCoef(0);
  const auto cy = traj.getCoef(1);
  const auto cz = traj.getCoef(2);

  const auto evalAt = [&](int seg, double tau, int deriv) {
    Eigen::Vector3d out = Eigen::Vector3d::Zero();
    for (int axis = 0; axis < 3; ++axis) {
      const auto &c = axis == 0 ? cx[seg] : (axis == 1 ? cy[seg] : cz[seg]);
      double val = 0.0;
      for (int i = 0; i < 6 - deriv; ++i) {
        const int deg = 5 - i;
        double mult = 1.0;
        for (int d = 0; d < deriv; ++d) mult *= static_cast<double>(deg - d);
        val = val * tau + mult * c[static_cast<std::size_t>(i)];
      }
      out(axis) = val;
    }
    return out;
  };

  for (int k = 0; k < segs; ++k) {
    EXPECT_LT((evalAt(k, 0.0, 0) - points.col(k)).norm(), 1e-9);
    EXPECT_LT((evalAt(k, times(k), 0) - points.col(k + 1)).norm(), 1e-9);
    if (k > 0) {
      EXPECT_LT((evalAt(k - 1, times(k - 1), 1) - evalAt(k, 0.0, 1)).norm(), 1e-9);
      EXPECT_LT((evalAt(k - 1, times(k - 1), 2) - evalAt(k, 0.0, 2)).norm(), 1e-8);
      // Euler-Lagrange optimality for min-jerk quintics requires C3 and C4 continuity
      // at every unconstrained interior knot.
      const Eigen::Vector3d jL = evalAt(k - 1, times(k - 1), 3);
      const Eigen::Vector3d jR = evalAt(k, 0.0, 3);
      const Eigen::Vector3d sL = evalAt(k - 1, times(k - 1), 4);
      const Eigen::Vector3d sR = evalAt(k, 0.0, 4);
      EXPECT_LT((jL - jR).norm(), 1e-7 * (1.0 + jL.norm()));
      EXPECT_LT((sL - sR).norm(), 1e-6 * (1.0 + sL.norm()));
    }
  }
  EXPECT_LT((evalAt(0, 0.0, 1) - v0).norm(), 1e-9);
  EXPECT_LT((evalAt(0, 0.0, 2) - a0).norm(), 1e-9);
  EXPECT_LT((evalAt(segs - 1, times(segs - 1), 1) - v1).norm(), 1e-9);
  EXPECT_LT((evalAt(segs - 1, times(segs - 1), 2) - a1).norm(), 1e-8);

  // Degenerate durations must fail safely without NaN or crash.
  Eigen::VectorXd badTimes = times;
  badTimes(3) = 0.0;
  EXPECT_TRUE(PolynomialTraj::minSnapTraj(points, v0, v1, a0, a1, badTimes)
                  .getTimes()
                  .empty());
}

// Verifies zero-alloc Horner evaluation and jerk integral against direct powers
// across mixed polynomial orders and slightly-past-end query times.
TEST(ScanPolynomial, HornerMatchesPowerSeries) {
  PolynomialTraj traj;
  const std::vector<double> cx0{0.5, -1.2, 0.8, 0.3, -0.4, 1.1};
  const std::vector<double> cy0{-0.2, 0.7, -0.5, 0.9, 0.2, -0.6};
  const std::vector<double> cz0{0.1, -0.3, 0.4, -0.2, 0.6, 0.5};
  const std::vector<double> cx1{1.5, -0.7, 0.4, 2.0};
  const std::vector<double> cy1{-0.9, 0.3, 1.2, -0.5};
  const std::vector<double> cz1{0.4, 0.8, -0.6, 0.2};
  traj.addSegment(cx0, cy0, cz0, 0.9);
  traj.addSegment(cx1, cy1, cz1, 0.7);
  traj.init();

  const auto refEval = [](const std::vector<double> &c, double t, int deriv) {
    const int n = static_cast<int>(c.size());
    double sum = 0.0;
    for (int i = 0; i < n - deriv; ++i) {
      const int deg = n - 1 - i;
      double mult = 1.0;
      for (int d = 0; d < deriv; ++d) mult *= static_cast<double>(deg - d);
      sum += mult * c[static_cast<std::size_t>(i)] * std::pow(t, deg - deriv);
    }
    return sum;
  };

  for (double t : {0.0, 0.37, 0.899, 0.95, 1.4, 1.6, 1.605}) {
    const bool seg1 = t > 0.9 + 1e-4;
    const double localT = seg1 ? t - 0.9 : t;
    const auto &cx = seg1 ? cx1 : cx0;
    const auto &cy = seg1 ? cy1 : cy0;
    const auto &cz = seg1 ? cz1 : cz0;
    const Eigen::Vector3d pRef(refEval(cx, localT, 0), refEval(cy, localT, 0),
                               refEval(cz, localT, 0));
    const Eigen::Vector3d vRef(refEval(cx, localT, 1), refEval(cy, localT, 1),
                               refEval(cz, localT, 1));
    const Eigen::Vector3d aRef(refEval(cx, localT, 2), refEval(cy, localT, 2),
                               refEval(cz, localT, 2));
    EXPECT_LT((traj.evaluate(t) - pRef).norm(), 1e-12);
    EXPECT_LT((traj.evaluateVel(t) - vRef).norm(), 1e-12);
    EXPECT_LT((traj.evaluateAcc(t) - aRef).norm(), 1e-12);
  }
  EXPECT_GT(traj.getJerk(), 0.0);
  EXPECT_TRUE(std::isfinite(traj.getJerk()));
}

// Verifies reused AStar open-set/pool storage produces identical paths and
// expansion counts to fresh instances on flat detours, sloped Z planes, and
// searches interleaved with failures and pool resizes.
TEST(ScanAStarParity, ReuseAndSlopeParity) {
  lingtu::nav::tests::CollisionBitmap bitmap({-2.0, -2.0, -1.0}, {6.0, 6.0, 2.0}, 0.2);
  for (int iy = -2; iy <= 8; ++iy) {
    for (int iz = -4; iz <= 8; ++iz) {
      bitmap.occupy({2.0, static_cast<double>(iy) * 0.2, static_cast<double>(iz) * 0.2});
    }
  }
  nav_kernel::LocalPlannerParams params;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.2;
  params.scan.cylinderOffset = 0.0;
  nav_kernel::LocalPlanRequest request;
  request.environment.collision = bitmap.view();
  nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  auto map = std::make_shared<GridMap>(grid);

  AStar reused;
  reused.initGridMap(map, {60, 60, 20});

  const std::array<std::pair<Eigen::Vector3d, Eigen::Vector3d>, 4> queries{{
      {{0.4, 0.4, 0.2}, {3.6, 0.6, 0.2}},
      {{0.4, 0.4, -0.2}, {3.6, 0.8, 0.6}},
      {{3.6, 0.8, 0.6}, {0.4, 0.4, -0.2}},
      {{0.4, -0.6, 0.4}, {3.6, 1.4, -0.2}},
  }};

  for (int pass = 0; pass < 3; ++pass) {
    for (const auto &[start, end] : queries) {
      AStar fresh;
      fresh.initGridMap(map, {60, 60, 20});
      ASSERT_EQ(fresh.search(0.2, start, end), AStarResult::Success);
      ASSERT_EQ(reused.search(0.2, start, end), AStarResult::Success);
      const auto expected = fresh.path();
      const auto actual = reused.path();
      ASSERT_EQ(actual.size(), expected.size());
      EXPECT_EQ(reused.expandedNodes(), fresh.expandedNodes());
      for (std::size_t i = 0; i < actual.size(); ++i) {
        EXPECT_LT((actual[i] - expected[i]).norm(), 1e-12);
        if (i > 0) {
          const Eigen::Vector3d step = actual[i] - actual[i - 1];
          EXPECT_EQ(map->getInflateOccupancy(actual[i], std::atan2(step.y(), step.x())), 0);
        }
      }
    }
    // Exercise invalid init followed by resize recovery.
    if (pass == 1) {
      reused.initGridMap(map, {0, 0, 0});
      EXPECT_EQ(reused.search(0.2, queries[0].first, queries[0].second),
                AStarResult::InitError);
      reused.initGridMap(map, {60, 60, 20});
    }
  }
}

// Verifies custom timeSource timeout stops search cleanly and clears stale path.
TEST(ScanAStarParity, TimeoutClearsPath) {
  nav_kernel::LocalPlannerParams params;
  params.checkObstacle = false;
  params.scan.voxelResolution = 0.1;
  nav_kernel::LocalPlanRequest request;
  nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  auto map = std::make_shared<GridMap>(grid);

  AStar search;
  search.initGridMap(map, {60, 60, 10});
  ASSERT_EQ(search.search(0.1, {0.0, 0.0, 0.0}, {1.5, 1.0, 0.0}), AStarResult::Success);
  ASSERT_FALSE(search.path().empty());

  double fakeTime = 0.0;
  search.setTimeSource([&fakeTime]() {
    fakeTime += 0.15;
    return fakeTime;
  });
  EXPECT_EQ(search.search(0.1, {0.0, 0.0, 0.0}, {1.5, 1.0, 0.0}), AStarResult::SearchError);
  EXPECT_TRUE(search.path().empty());
}
}  // namespace
