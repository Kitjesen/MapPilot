// Seed construction extracted from LingTu's SCAN manager.
// Upstream base: SCAN-Planner 348e8a590a50a5a6bbab8d8c6dcfd171f009be26.
// Velocity ramps and 3-D reference seeding are local adaptations.
// SPDX-License-Identifier: Apache-2.0

#include "planning/local/scan/upstream/plan_manage/seed.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "lingtu_nav_core.h"

namespace nav_kernel::local::scan::upstream::seed {
namespace {

static_assert(sizeof(Eigen::Vector3d) == 3 * sizeof(double),
              "Eigen::Vector3d must be tightly packed 3 doubles for Rust FFI");

}  // namespace

Eigen::VectorXd referenceDurations(const std::vector<Eigen::Vector3d> &points,
    const Eigen::Vector3d &startVelocity, const Eigen::Vector3d &endVelocity,
    double maxVelocity, double maxAcceleration) {
  const std::size_t count = points.size();
  if (count < 2U) return Eigen::VectorXd();
  Eigen::VectorXd times(static_cast<Eigen::Index>(count - 1U));
  (void)lt_scan_seed_reference_durations(
      points[0].data(), count, startVelocity.data(), endVelocity.data(),
      maxVelocity, maxAcceleration, times.data(), count - 1U);
  return times;
}

bool boundedVelocitySeed(const PlanParameters &params,
                         const Eigen::Vector3d &start,
                         const Eigen::Vector3d &start_velocity,
                         const Eigen::Vector3d &start_acceleration,
                         const Eigen::Vector3d &target,
                         const Eigen::Vector3d &target_velocity,
                         PolynomialTraj &trajectory, double &duration,
                         double &interval) {
  LtScanBoundedSeedInput inp{};
  inp.max_vel = params.max_vel_;
  inp.max_acc = params.max_acc_;
  inp.max_jerk = params.max_jerk_;
  for (int i = 0; i < 3; ++i) {
    inp.start[i] = start(i);
    inp.start_vel[i] = start_velocity(i);
    inp.start_acc[i] = start_acceleration(i);
    inp.target[i] = target(i);
    inp.target_vel[i] = target_velocity(i);
  }
  inp.interval_in = interval;

  LtScanBoundedSeedOutput out{};
  if (lt_scan_seed_bounded_velocity(&inp, &out) != 1) {
    return false;
  }
  for (std::uint32_t s = 0; s < out.segment_count && s < 3U; ++s) {
    const double *c = out.segment_coeffs + static_cast<std::size_t>(s) * 18U;
    trajectory.addSegment(std::vector<double>(c, c + 6),
                          std::vector<double>(c + 6, c + 12),
                          std::vector<double>(c + 12, c + 18),
                          out.segment_times[s]);
  }
  trajectory.init();
  duration = out.duration;
  interval = out.interval;
  return true;
}

void applyLinearZReference(std::vector<Eigen::Vector3d> &points,
                           const double start_z, const double target_z) {
  if (points.empty()) return;
  (void)lt_scan_seed_apply_linear_z(points[0].data(), points.size(), start_z, target_z);
}

bool applyReferenceSeed(std::vector<Eigen::Vector3d> &points, double &interval,
                        GlobalTrajData &reference,
                        const std::pair<double, double> &window,
                        const Eigen::Vector3d &start,
                        const Eigen::Vector3d &startVelocity,
                        const Eigen::Vector3d &target,
                        const double spacing,
                        const std::vector<Eigen::Vector3d> *planarReference,
                        const GridMap *gridMap,
                        bool randomRetry,
                        double &referenceProgress) {
  if (window.second <= window.first || points.size() < 2U) return false;

  std::vector<Eigen::Vector3d> guideSamples;
  if (!(planarReference && planarReference->size() > 1U)) {
    const int samples = std::max(
        6, static_cast<int>(std::ceil((window.second - window.first) / 0.05)));
    guideSamples.reserve(static_cast<std::size_t>(samples + 1));
    for (int sample = 0; sample <= samples; ++sample) {
      guideSamples.push_back(reference.getPosition(
          window.first + (window.second - window.first) * sample / samples));
    }
  }

  LtScanRefSeedInput inp{};
  inp.seed_points_xyz = points[0].data();
  inp.seed_point_count = points.size();
  inp.planar_ref_xyz =
      (planarReference && !planarReference->empty()) ? planarReference->front().data() : nullptr;
  inp.planar_ref_count = planarReference ? planarReference->size() : 0U;
  inp.guide_samples_xyz = guideSamples.empty() ? nullptr : guideSamples[0].data();
  inp.guide_sample_count = guideSamples.size();
  for (int i = 0; i < 3; ++i) {
    inp.start[i] = start(i);
    inp.start_vel[i] = startVelocity(i);
    inp.target[i] = target(i);
  }
  inp.spacing = spacing;
  inp.grid_handle = gridMap != nullptr ? gridMap->rustGridHandle() : nullptr;
  inp.has_planar_ref = planarReference != nullptr ? 1U : 0U;
  inp.random_retry = randomRetry ? 1U : 0U;

  std::vector<Eigen::Vector3d> out(std::max<std::size_t>(points.size() * 2U + 32U, 256U));
  std::size_t outCount = 0U;
  int rc = lt_scan_seed_apply_reference(
      &inp, &interval, &referenceProgress, out[0].data(), out.size(), &outCount);
  if (rc == -2 && outCount > 0U) {
    out.resize(outCount);
    rc = lt_scan_seed_apply_reference(
        &inp, &interval, &referenceProgress, out[0].data(), out.size(), &outCount);
  }
  if (rc != 1) return false;
  out.resize(outCount);
  points = std::move(out);
  return true;
}

}  // namespace nav_kernel::local::scan::upstream::seed
