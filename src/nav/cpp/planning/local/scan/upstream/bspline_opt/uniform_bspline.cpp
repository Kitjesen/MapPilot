#include "planning/local/scan/upstream/bspline_opt/uniform_bspline.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>

#include "lingtu_nav_core.h"

namespace nav_kernel::local::scan::upstream {

namespace {

LtScanBsplineView makeView(const Eigen::MatrixXd &controls, int degree,
                           int lastKnot, const Eigen::VectorXd &knots,
                           double interval, double uniformStep,
                           bool uniformKnots) noexcept {
  LtScanBsplineView view{};
  view.controls = controls.size() > 0 ? controls.data() : nullptr;
  view.rows = static_cast<std::int32_t>(controls.rows());
  view.cols = static_cast<std::int32_t>(controls.cols());
  view.degree = static_cast<std::int32_t>(degree);
  view.last_knot = static_cast<std::int32_t>(lastKnot);
  view.knots = knots.size() > 0 ? knots.data() : nullptr;
  view.knots_len = static_cast<std::int32_t>(knots.size());
  view.interval = interval;
  view.uniform_step = uniformStep;
  view.uniform_knots = uniformKnots ? 1U : 0U;
  return view;
}

}  // namespace

Eigen::Vector3d UniformBspline::headingDirection(
    double time, const UniformBspline &velocity, double lookaheadS) const {
  const LtScanBsplineView posView =
      makeView(controlPoints_, degree_, lastKnot_, knots_, interval_,
               uniformStep_, uniformKnots_);
  const LtScanBsplineView velView = makeView(
      velocity.controlPoints_, velocity.degree_, velocity.lastKnot_,
      velocity.knots_, velocity.interval_, velocity.uniformStep_,
      velocity.uniformKnots_);
  Eigen::Vector3d out = Eigen::Vector3d::Zero();
  (void)lt_scan_bspline_heading_direction(&posView, &velView, time, lookaheadS,
                                          out.data());
  return out;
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
  uniformKnots_ =
      std::isfinite(interval_) && interval_ > 0.0 && lastKnot_ >= 2 * degree_;
}

void UniformBspline::setKnot(const Eigen::VectorXd &knot) {
  knots_ = knot;
  uniformKnots_ = false;
  uniformStep_ = 0.0;
  if (knots_.size() >= 2 && lastKnot_ >= 2 * degree_ &&
      knots_.size() > lastKnot_) {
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

Eigen::VectorXd UniformBspline::getKnot() const { return knots_; }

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
    int knot =
        static_cast<int>(std::floor((bounded - knots_(0)) / uniformStep_));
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
  const LtScanBsplineView view =
      makeView(controlPoints_, degree_, lastKnot_, knots_, interval_,
               uniformStep_, uniformKnots_);
  Eigen::Vector3d out = Eigen::Vector3d::Zero();
  if (lt_scan_bspline_eval_3d(&view, u, out.data()) == 0) {
    return out;
  }
  return evaluateDeBoor(u).head<3>();
}

Eigen::Vector3d UniformBspline::evaluateDeBoorT3d(double time) const {
  return evaluateDeBoor3d(time + knots_(degree_));
}

Eigen::VectorXd UniformBspline::evaluateDeBoor(double u) const {
  if (controlPoints_.rows() == 3 && degree_ >= 0 && degree_ <= 3) {
    return evaluateDeBoor3d(u);
  }
  Eigen::VectorXd out(controlPoints_.rows());
  const LtScanBsplineView view =
      makeView(controlPoints_, degree_, lastKnot_, knots_, interval_,
               uniformStep_, uniformKnots_);
  if (lt_scan_bspline_eval_nd(&view, u, out.data(),
                              static_cast<std::size_t>(out.size())) == 0) {
    return out;
  }

  const double bounded =
      std::min(std::max(knots_(degree_), u), knots_(lastKnot_ - degree_));
  const int knot = findKnotSpan(bounded);
  const Eigen::Index rows = controlPoints_.rows();
  const int cols = degree_ + 1;
  const int base = knot - degree_;
  Eigen::MatrixXd values = controlPoints_.middleCols(base, cols);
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
  const LtScanBsplineView view =
      makeView(controlPoints_, degree_, lastKnot_, knots_, interval_,
               uniformStep_, uniformKnots_);
  if (lt_scan_bspline_derivative_ctrl_pts(
          &view, controls.data(), static_cast<std::size_t>(controls.size())) ==
      0) {
    return controls;
  }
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

double UniformBspline::getInterval() const { return interval_; }

void UniformBspline::setPhysicalLimits(double velocity, double acceleration,
                                       double tolerance) {
  velocityLimit_ = velocity;
  accelerationLimit_ = acceleration;
  feasibilityTolerance_ = tolerance;
}

bool UniformBspline::checkFeasibility(double &ratio, bool show) const {
  if (!show) {
    const LtScanBsplineView view =
        makeView(controlPoints_, degree_, lastKnot_, knots_, interval_,
                 uniformStep_, uniformKnots_);
    return lt_scan_bspline_check_feasibility(&view, velocityLimit_,
                                             accelerationLimit_,
                                             feasibilityTolerance_, &ratio) != 0;
  }

  bool feasible = true;
  const Eigen::MatrixXd &points = controlPoints_;
  const int dimension = static_cast<int>(controlPoints_.rows());
  double maxVelocity = 0.0;
  const double velocityLimit =
      velocityLimit_ * (1.0 + feasibilityTolerance_) + 1e-4;
  for (int index = 0; index < points.cols() - 1; ++index) {
    const double invSpan = static_cast<double>(degree_) /
                           (knots_(index + degree_ + 1) - knots_(index + 1));
    const double vx = (points(0, index + 1) - points(0, index)) * invSpan;
    const double vy = (points(1, index + 1) - points(1, index)) * invSpan;
    const double vz = (points(2, index + 1) - points(2, index)) * invSpan;
    if (std::abs(vx) > velocityLimit || std::abs(vy) > velocityLimit ||
        std::abs(vz) > velocityLimit) {
      std::cout << "[Check]: Infeasible vel " << index << " :"
                << (points.col(index + 1) - points.col(index)).transpose() *
                       invSpan
                << '\n';
      feasible = false;
      for (int axis = 0; axis < dimension; ++axis) {
        const double v =
            (points(axis, index + 1) - points(axis, index)) * invSpan;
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
    const double scale = static_cast<double>(degree_ * (degree_ - 1)) /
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
    if (std::abs(ax) > accelerationLimit || std::abs(ay) > accelerationLimit ||
        std::abs(az) > accelerationLimit) {
      const Eigen::VectorXd acceleration =
          scale * ((points.col(index + 2) - points.col(index + 1)) * inv1 -
                   (points.col(index + 1) - points.col(index)) * inv0);
      std::cout << "[Check]: Infeasible acc " << index << " :"
                << acceleration.transpose() << '\n';
      feasible = false;
      for (int axis = 0; axis < dimension; ++axis) {
        const double a =
            scale *
            ((points(axis, index + 2) - points(axis, index + 1)) * inv1 -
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
  (void)lt_scan_bspline_lengthen_time(
      knots_.data(), static_cast<std::size_t>(knots_.rows()), ratio);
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

  static_assert(sizeof(Eigen::Vector3d) == 3 * sizeof(double));
  const Eigen::Index m = static_cast<Eigen::Index>(points.size()) + 2;
  controls.resize(3, m);
  if (lt_scan_bspline_parameterize_3d(
          interval, points[0].data(), points.size(),
          startEndDerivative[0].data(), controls.data(),
          static_cast<std::size_t>(controls.size())) != 0) {
    controls.resize(0, 0);
  }
}

double UniformBspline::getTimeSum() const {
  double start = 0.0;
  double end = 0.0;
  return getTimeSpan(start, end) ? end - start : -1.0;
}

double UniformBspline::getLength(double resolution) const {
  if (controlPoints_.rows() == 3 && degree_ >= 0 && degree_ <= 3) {
    const LtScanBsplineView view =
        makeView(controlPoints_, degree_, lastKnot_, knots_, interval_,
                 uniformStep_, uniformKnots_);
    return lt_scan_bspline_length_3d(&view, resolution);
  }
  double length = 0.0;
  const double duration = getTimeSum();
  Eigen::VectorXd previous = evaluateDeBoorT(0.0);
  for (double time = resolution; time < duration; time += resolution) {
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
  const bool fast3d = velocity.controlPoints().rows() == 3 &&
                      velocity.degree_ >= 0 && velocity.degree_ <= 3;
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
  const bool fast3d = acceleration.controlPoints().rows() == 3 &&
                      acceleration.degree_ >= 0 && acceleration.degree_ <= 3;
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
