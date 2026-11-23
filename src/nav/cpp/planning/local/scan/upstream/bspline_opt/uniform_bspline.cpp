#include "planning/local/scan/upstream/bspline_opt/uniform_bspline.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>

namespace nav_kernel::local::scan::upstream {

namespace {

constexpr double kQuietHeadingDistanceM = 0.03;
constexpr double kHeadingFallbackDistanceM = 0.01;

}  // namespace

Eigen::Vector3d UniformBspline::headingDirection(
    double time, const UniformBspline &velocity, double lookaheadS) const {
  if (lookaheadS <= 0.0) {
    const Eigen::Vector3d tangent = velocity.evaluateDeBoorT3d(time);
    return tangent.head<2>().norm() <= 0.03 ? Eigen::Vector3d::Zero().eval() : tangent;
  }
  Eigen::Vector3d direction = evaluateDeBoorT3d(std::min(getTimeSum(), time + lookaheadS)) -
                              evaluateDeBoorT3d(time);
  const double horizontalDistance = direction.head<2>().norm();
  if (horizontalDistance <= kQuietHeadingDistanceM &&
      std::abs(direction.z()) > kQuietHeadingDistanceM) {
    // A near-vertical preview has no reliable travel heading. Keep the
    // controller's measured yaw instead of turning toward spline noise.
    return Eigen::Vector3d::Zero();
  }
  if (horizontalDistance < kHeadingFallbackDistanceM)
    direction = velocity.evaluateDeBoorT3d(time);
  if (direction.head<2>().squaredNorm() <
      kHeadingFallbackDistanceM * kHeadingFallbackDistanceM)
    return Eigen::Vector3d::Zero();
  // Grid's quiet-heading threshold must not discard a valid controller preview.
  return direction / direction.head<2>().norm();
}

UniformBspline::UniformBspline(const Eigen::MatrixXd &points, int order,
                               double interval) {
  setUniformBspline(points, order, interval);
}

void UniformBspline::setUniformBspline(const Eigen::MatrixXd &points,
                                       int order, double interval) {
  controlPoints_ = points;
  degree_ = order;
  interval_ = interval;
  lastControl_ = static_cast<int>(points.cols()) - 1;
  lastKnot_ = lastControl_ + degree_ + 1;
  knots_ = Eigen::VectorXd::Zero(lastKnot_ + 1);
  for (int index = 0; index <= lastKnot_; ++index) {
    if (index <= degree_) {
      knots_(index) = static_cast<double>(-degree_ + index) * interval_;
    } else {
      knots_(index) = knots_(index - 1) + interval_;
    }
  }
  uniformStep_ = interval_;
  uniformKnots_ = std::isfinite(interval_) && interval_ > 0.0 && lastKnot_ >= 2 * degree_;
}

void UniformBspline::setKnot(const Eigen::VectorXd &knot) {
  knots_ = knot;
  uniformKnots_ = false;
  uniformStep_ = 0.0;
  if (knots_.size() >= 2 && lastKnot_ >= 2 * degree_ && knots_.size() > lastKnot_) {
    const double step = knots_(1) - knots_(0);
    if (std::isfinite(step) && step > 0.0) {
      const double tol = 1e-12 * std::max(1.0, step);
      bool uniform = true;
      for (Eigen::Index i = 2; i < knots_.size(); ++i) {
        if (std::abs((knots_(i) - knots_(i - 1)) - step) > tol) {
          uniform = false;
          break;
        }
      }
      if (uniform) {
        uniformStep_ = step;
        uniformKnots_ = true;
      }
    }
  }
}

Eigen::VectorXd UniformBspline::getKnot() const {
  return knots_;
}

bool UniformBspline::getTimeSpan(double &start, double &end) const {
  if (degree_ >= knots_.rows() || lastKnot_ - degree_ >= knots_.rows()) {
    return false;
  }
  start = knots_(degree_);
  end = knots_(lastKnot_ - degree_);
  return true;
}

Eigen::MatrixXd UniformBspline::getControlPoint() const {
  return controlPoints_;
}

int UniformBspline::findKnotSpan(double bounded) const noexcept {
  const int maxKnot = lastKnot_ - degree_ - 1;
  if (uniformKnots_) {
    int knot = static_cast<int>(std::floor((bounded - knots_(0)) / uniformStep_));
    knot = std::clamp(knot, degree_, maxKnot);
    while (knot > degree_ && !(knots_(knot) < bounded)) --knot;
    while (knot < maxKnot && knots_(knot + 1) < bounded) ++knot;
    return knot;
  }
  const double *begin = knots_.data() + degree_ + 1;
  const double *end = knots_.data() + (lastKnot_ - degree_);
  const double *found = std::lower_bound(begin, end, bounded);
  return static_cast<int>(found - knots_.data()) - 1;
}

Eigen::Vector3d UniformBspline::evaluateDeBoor3d(double u) const {
  if (controlPoints_.rows() != 3 || degree_ < 0 || degree_ > 3) {
    return evaluateDeBoor(u).head<3>();
  }
  const double bounded =
      std::min(std::max(knots_(degree_), u), knots_(lastKnot_ - degree_));
  const int knot = findKnotSpan(bounded);

  Eigen::Vector3d d[4];
  const int base = knot - degree_;
  for (int index = 0; index <= degree_; ++index) {
    d[index] = controlPoints_.col(base + index);
  }
  const auto blend = [](const Eigen::Vector3d &a, const Eigen::Vector3d &b,
                        double alpha) {
    // Preserve identical endpoints bit-for-bit so flat splines do not drift
    // 1 ULP across exact voxel boundaries.
    const double oneMinus = 1.0 - alpha;
    return Eigen::Vector3d(
        a.x() == b.x() ? a.x() : oneMinus * a.x() + alpha * b.x(),
        a.y() == b.y() ? a.y() : oneMinus * a.y() + alpha * b.y(),
        a.z() == b.z() ? a.z() : oneMinus * a.z() + alpha * b.z());
  };
  if (uniformKnots_) {
    const double invStep = 1.0 / uniformStep_;
    for (int level = 1; level <= degree_; ++level) {
      const double invSpan = invStep / static_cast<double>(degree_ + 1 - level);
      for (int index = degree_; index >= level; --index) {
        const double alpha = (bounded - knots_(index + base)) * invSpan;
        d[index] = blend(d[index - 1], d[index], alpha);
      }
    }
  } else {
    for (int level = 1; level <= degree_; ++level) {
      for (int index = degree_; index >= level; --index) {
        const double alpha =
            (bounded - knots_(index + base)) /
            (knots_(index + 1 + knot - level) - knots_(index + base));
        d[index] = blend(d[index - 1], d[index], alpha);
      }
    }
  }
  return d[degree_];
}

Eigen::Vector3d UniformBspline::evaluateDeBoorT3d(double time) const {
  return evaluateDeBoor3d(time + knots_(degree_));
}

Eigen::VectorXd UniformBspline::evaluateDeBoor(double u) const {
  if (controlPoints_.rows() == 3 && degree_ >= 0 && degree_ <= 3) {
    return evaluateDeBoor3d(u);
  }
  const double bounded =
      std::min(std::max(knots_(degree_), u), knots_(lastKnot_ - degree_));
  const int knot = findKnotSpan(bounded);

  const Eigen::Index rows = controlPoints_.rows();
  const int cols = degree_ + 1;
  const int base = knot - degree_;
  constexpr Eigen::Index kStackDoubles = 64;
  double stackBuf[kStackDoubles];
  std::vector<double> heapBuf;
  double *buf = stackBuf;
  if (rows * cols > kStackDoubles) {
    heapBuf.resize(static_cast<std::size_t>(rows * cols));
    buf = heapBuf.data();
  }
  Eigen::Map<Eigen::MatrixXd> values(buf, rows, cols);
  values = controlPoints_.middleCols(base, cols);
  for (int level = 1; level <= degree_; ++level) {
    for (int index = degree_; index >= level; --index) {
      const double alpha =
          (bounded - knots_(index + base)) /
          (knots_(index + 1 + knot - level) - knots_(index + base));
      const double oneMinus = 1.0 - alpha;
      for (Eigen::Index r = 0; r < rows; ++r) {
        const double a = values(r, index - 1);
        const double b = values(r, index);
        values(r, index) = (a == b) ? a : oneMinus * a + alpha * b;
      }
    }
  }
  return values.col(degree_);
}

Eigen::VectorXd UniformBspline::evaluateDeBoorT(double time) const {
  return evaluateDeBoor(time + knots_(degree_));
}

Eigen::MatrixXd UniformBspline::getDerivativeControlPoints() const {
  Eigen::MatrixXd controls(controlPoints_.rows(), controlPoints_.cols() - 1);
  for (int index = 0; index < controls.cols(); ++index) {
    controls.col(index) =
        degree_ * (controlPoints_.col(index + 1) - controlPoints_.col(index)) /
        (knots_(index + degree_ + 1) - knots_(index + 1));
  }
  return controls;
}

UniformBspline UniformBspline::getDerivative() const {
  UniformBspline derivative(getDerivativeControlPoints(), degree_ - 1,
                            interval_);
  derivative.setKnot(knots_.segment(1, knots_.rows() - 2));
  return derivative;
}

double UniformBspline::getInterval() const {
  return interval_;
}

void UniformBspline::setPhysicalLimits(double velocity, double acceleration,
                                       double tolerance) {
  velocityLimit_ = velocity;
  accelerationLimit_ = acceleration;
  feasibilityTolerance_ = tolerance;
}

bool UniformBspline::checkFeasibility(double &ratio, bool show) const {
  bool feasible = true;
  const Eigen::MatrixXd &points = controlPoints_;
  const int dimension = static_cast<int>(controlPoints_.rows());
  double maxVelocity = 0.0;
  const double velocityLimit =
      velocityLimit_ * (1.0 + feasibilityTolerance_) + 1e-4;
  for (int index = 0; index < points.cols() - 1; ++index) {
    const double invSpan =
        static_cast<double>(degree_) / (knots_(index + degree_ + 1) - knots_(index + 1));
    const double vx = (points(0, index + 1) - points(0, index)) * invSpan;
    const double vy = (points(1, index + 1) - points(1, index)) * invSpan;
    const double vz = (points(2, index + 1) - points(2, index)) * invSpan;
    if (std::abs(vx) > velocityLimit ||
        std::abs(vy) > velocityLimit ||
        std::abs(vz) > velocityLimit) {
      if (show) {
        std::cout << "[Check]: Infeasible vel " << index << " :"
                  << (points.col(index + 1) - points.col(index)).transpose() * invSpan << '\n';
      }
      feasible = false;
      for (int axis = 0; axis < dimension; ++axis) {
        const double v = (points(axis, index + 1) - points(axis, index)) * invSpan;
        maxVelocity = std::max(maxVelocity, std::abs(v));
      }
    }
  }

  double maxAcceleration = 0.0;
  const double accelerationLimit =
      accelerationLimit_ * (1.0 + feasibilityTolerance_) + 1e-4;
  for (int index = 0; index < points.cols() - 2; ++index) {
    const double inv1 = 1.0 / (knots_(index + degree_ + 2) - knots_(index + 2));
    const double inv0 = 1.0 / (knots_(index + degree_ + 1) - knots_(index + 1));
    const double scale =
        static_cast<double>(degree_ * (degree_ - 1)) /
        (knots_(index + degree_ + 1) - knots_(index + 2));
    const double ax =
        scale * ((points(0, index + 2) - points(0, index + 1)) * inv1 -
                 (points(0, index + 1) - points(0, index)) * inv0);
    const double ay =
        scale * ((points(1, index + 2) - points(1, index + 1)) * inv1 -
                 (points(1, index + 1) - points(1, index)) * inv0);
    const double az =
        scale * ((points(2, index + 2) - points(2, index + 1)) * inv1 -
                 (points(2, index + 1) - points(2, index)) * inv0);
    if (std::abs(ax) > accelerationLimit ||
        std::abs(ay) > accelerationLimit ||
        std::abs(az) > accelerationLimit) {
      if (show) {
        const Eigen::VectorXd acceleration =
            scale * ((points.col(index + 2) - points.col(index + 1)) * inv1 -
                     (points.col(index + 1) - points.col(index)) * inv0);
        std::cout << "[Check]: Infeasible acc " << index << " :" << acceleration.transpose() << '\n';
      }
      feasible = false;
      for (int axis = 0; axis < dimension; ++axis) {
        const double a =
            scale * ((points(axis, index + 2) - points(axis, index + 1)) * inv1 -
                     (points(axis, index + 1) - points(axis, index)) * inv0);
        maxAcceleration = std::max(maxAcceleration, std::abs(a));
      }
    }
  }

  ratio = std::max(maxVelocity / velocityLimit_,
                   std::sqrt(maxAcceleration / accelerationLimit_));
  return feasible;
}

void UniformBspline::lengthenTime(double ratio) {
  const int first = 5;
  const int last = static_cast<int>(knots_.rows()) - 1 - 5;
  const double delta = (ratio - 1.0) * (knots_(last) - knots_(first));
  const double increment = delta / static_cast<double>(last - first);
  for (int index = first + 1; index <= last; ++index) {
    knots_(index) += static_cast<double>(index - first) * increment;
  }
  for (int index = last + 1; index < knots_.rows(); ++index) {
    knots_(index) += delta;
  }
  uniformKnots_ = false;
}

void UniformBspline::parameterizeToBspline(
    double interval, const std::vector<Eigen::Vector3d> &points,
    const std::vector<Eigen::Vector3d> &startEndDerivative,
    Eigen::MatrixXd &controls) {
  if (!std::isfinite(interval) || interval <= 0.0 || points.size() <= 3U ||
      startEndDerivative.size() != 4U) {
    controls.resize(0, 0);
    return;
  }

  const int count = static_cast<int>(points.size());
  const int m = count + 2;

  // Constant axes with zero endpoint derivatives have exact unique solution
  // controls(d, *) == points[0](d); bypass QR roundoff that shifts flat paths
  // 1 ULP across exact voxel boundaries.
  const Eigen::Vector3d &firstPt = points[0];
  bool constantAxis[3] = {
      std::isfinite(firstPt.x()), std::isfinite(firstPt.y()),
      std::isfinite(firstPt.z())};
  for (int d = 0; d < 3; ++d) {
    if (!constantAxis[d]) continue;
    for (std::size_t i = 0; i < 4U; ++i) {
      if (startEndDerivative[i](d) != 0.0) {
        constantAxis[d] = false;
        break;
      }
    }
    if (!constantAxis[d]) continue;
    for (int i = 1; i < count; ++i) {
      if (points[static_cast<std::size_t>(i)](d) != firstPt(d)) {
        constantAxis[d] = false;
        break;
      }
    }
  }
  if (constantAxis[0] && constantAxis[1] && constantAxis[2]) {
    controls.resize(3, m);
    for (int d = 0; d < 3; ++d) {
      controls.row(d).setConstant(firstPt(d));
    }
    return;
  }

  constexpr int kStackLimit = 128;
  std::array<std::array<double, 3>, kStackLimit> rStack{};
  std::array<std::array<double, 3>, kStackLimit> yStack{};
  std::vector<std::array<double, 3>> rHeap;
  std::vector<std::array<double, 3>> yHeap;
  std::array<double, 3> *rMat = rStack.data();
  std::array<double, 3> *yMat = yStack.data();
  if (m > kStackLimit) {
    rHeap.assign(static_cast<std::size_t>(m), {0.0, 0.0, 0.0});
    yHeap.assign(static_cast<std::size_t>(m), {0.0, 0.0, 0.0});
    rMat = rHeap.data();
    yMat = yHeap.data();
  }

  // Every row has support in three consecutive columns {c, c+1, c+2}.
  // Processing rows in non-decreasing column start c keeps R strictly
  // upper-triangular with bandwidth 2 (three stored diagonals, zero fill-in).
  const auto applyRow = [&](int colStart, double w0, double w1, double w2,
                            const Eigen::Vector3d &rhsVec) {
    double w[3] = {w0, w1, w2};
    double rhs[3] = {rhsVec.x(), rhsVec.y(), rhsVec.z()};
    for (int k = 0; k < 3; ++k) {
      const double b = w[k];
      if (b == 0.0) continue;
      const int row = colStart + k;
      double *rRow = rMat[row].data();
      double *yRow = yMat[row].data();
      const double a = rRow[0];
      double c = 0.0;
      double s = 1.0;
      if (a == 0.0) {
        if (b < 0.0) s = -1.0;
      } else if (std::abs(b) > std::abs(a)) {
        const double t = a / b;
        const double u = std::copysign(std::sqrt(1.0 + t * t), b);
        s = 1.0 / u;
        c = s * t;
      } else {
        const double t = b / a;
        const double u = std::copysign(std::sqrt(1.0 + t * t), a);
        c = 1.0 / u;
        s = c * t;
      }
      rRow[0] = c * a + s * b;
      for (int j = 1; j < 3 - k; ++j) {
        const double rj = rRow[j];
        const double wj = w[k + j];
        rRow[j] = c * rj + s * wj;
        w[k + j] = -s * rj + c * wj;
      }
      for (int d = 0; d < 3; ++d) {
        const double yd = yRow[d];
        const double bd = rhs[d];
        yRow[d] = c * yd + s * bd;
        rhs[d] = -s * yd + c * bd;
      }
    }
  };

  constexpr double kOneSixth = 1.0 / 6.0;
  constexpr double kFourSixths = 4.0 / 6.0;
  const double invTwoH = 1.0 / (2.0 * interval);
  const double invH2 = 1.0 / (interval * interval);

  applyRow(0, kOneSixth, kFourSixths, kOneSixth, points[0]);
  applyRow(0, -invTwoH, 0.0, invTwoH, startEndDerivative[0]);
  applyRow(0, invH2, -2.0 * invH2, invH2, startEndDerivative[2]);
  for (int index = 1; index < count - 1; ++index) {
    applyRow(index, kOneSixth, kFourSixths, kOneSixth, points[static_cast<std::size_t>(index)]);
  }
  const int lastCol = count - 1;
  applyRow(lastCol, kOneSixth, kFourSixths, kOneSixth,
           points[static_cast<std::size_t>(lastCol)]);
  applyRow(lastCol, -invTwoH, 0.0, invTwoH, startEndDerivative[1]);
  applyRow(lastCol, invH2, -2.0 * invH2, invH2, startEndDerivative[3]);

  controls.resize(3, m);
  for (int d = 0; d < 3; ++d) {
    if (constantAxis[d]) {
      controls.row(d).setConstant(firstPt(d));
    }
  }
  for (int row = m - 1; row >= 0; --row) {
    const double *rRow = rMat[row].data();
    const double *yRow = yMat[row].data();
    const double invDiag = 1.0 / rRow[0];
    for (int d = 0; d < 3; ++d) {
      if (constantAxis[d]) continue;
      double value = yRow[d];
      if (row + 1 < m) value -= rRow[1] * controls(d, row + 1);
      if (row + 2 < m) value -= rRow[2] * controls(d, row + 2);
      controls(d, row) = value * invDiag;
    }
  }
}

double UniformBspline::getTimeSum() const {
  double start = 0.0;
  double end = 0.0;
  return getTimeSpan(start, end) ? end - start : -1.0;
}

double UniformBspline::getLength(double resolution) const {
  double length = 0.0;
  const double duration = getTimeSum();
  if (controlPoints_.rows() == 3 && degree_ >= 0 && degree_ <= 3) {
    Eigen::Vector3d previous = evaluateDeBoorT3d(0.0);
    for (double time = resolution; time < duration; time += resolution) {
      const Eigen::Vector3d next = evaluateDeBoorT3d(time);
      length += (next - previous).norm();
      previous = next;
    }
    length += (evaluateDeBoorT3d(duration) - previous).norm();
    return length;
  }
  Eigen::VectorXd previous = evaluateDeBoorT(0.0);
  for (double time = resolution; time < duration;
       time += resolution) {
    const Eigen::VectorXd next = evaluateDeBoorT(time);
    length += (next - previous).norm();
    previous = next;
  }
  length += (evaluateDeBoorT(duration) - previous).norm();
  return length;
}

double UniformBspline::getJerk() const {
  UniformBspline jerk = getDerivative().getDerivative().getDerivative();
  const Eigen::VectorXd &times = jerk.knots();
  const Eigen::MatrixXd &controls = jerk.controlPoints();
  double result = 0.0;
  for (int column = 0; column < controls.cols(); ++column) {
    for (int row = 0; row < controls.rows(); ++row) {
      result += (times(column + 1) - times(column)) * controls(row, column) *
                controls(row, column);
    }
  }
  return result;
}

void UniformBspline::getMeanAndMaxVel(double &meanVelocity,
                                      double &maxVelocity) const {
  const UniformBspline velocity = getDerivative();
  double start = 0.0;
  double end = 0.0;
  (void)velocity.getTimeSpan(start, end);
  maxVelocity = -1.0;
  meanVelocity = 0.0;
  int count = 0;
  const bool fast3d = velocity.controlPoints().rows() == 3 && velocity.degree_ >= 0 &&
                      velocity.degree_ <= 3;
  for (double time = start; time <= end; time += 0.01) {
    const double norm = fast3d ? velocity.evaluateDeBoor3d(time).norm()
                               : velocity.evaluateDeBoor(time).norm();
    meanVelocity += norm;
    ++count;
    maxVelocity = std::max(maxVelocity, norm);
  }
  meanVelocity /= static_cast<double>(count);
}

void UniformBspline::getMeanAndMaxAcc(double &meanAcceleration,
                                      double &maxAcceleration) const {
  const UniformBspline acceleration = getDerivative().getDerivative();
  double start = 0.0;
  double end = 0.0;
  (void)acceleration.getTimeSpan(start, end);
  maxAcceleration = -1.0;
  meanAcceleration = 0.0;
  int count = 0;
  const bool fast3d = acceleration.controlPoints().rows() == 3 && acceleration.degree_ >= 0 &&
                      acceleration.degree_ <= 3;
  for (double time = start; time <= end; time += 0.01) {
    const double norm = fast3d ? acceleration.evaluateDeBoor3d(time).norm()
                               : acceleration.evaluateDeBoor(time).norm();
    meanAcceleration += norm;
    ++count;
    maxAcceleration = std::max(maxAcceleration, norm);
  }
  meanAcceleration /= static_cast<double>(count);
}

}  // namespace nav_kernel::local::scan::upstream
