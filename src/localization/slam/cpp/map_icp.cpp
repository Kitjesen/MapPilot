#include "map_icp.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

#include "semantic_map_client.hpp"

namespace lingtu::slam {

MapIcp::MapIcp(const ICPConfig &config)
    : config_(config), icp_(std::make_unique<ICPLocalizer>(config_)) {}

bool MapIcp::commitStagedMap(std::unique_ptr<ICPLocalizer> staged) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (map_generation_ == std::numeric_limits<std::uint64_t>::max()) {
    last_error_ = "map_icp_generation_exhausted";
    return false;
  }
  icp_.swap(staged);
  map_loaded_ = true;
  ++map_generation_;
  last_error_.clear();
  return true;
}

bool MapIcp::cancelled() const noexcept {
  return cancel_ != nullptr && cancel_->load(std::memory_order_acquire);
}

bool MapIcp::setMap(const CloudType::Ptr &cloud) {
  auto staged = std::make_unique<ICPLocalizer>(config_);
  if (!staged->setMap(cloud)) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = "map_icp_pcd_load_failed";
    return false;
  }
  return commitStagedMap(std::move(staged));
}

bool MapIcp::setMap(
    std::size_t count, const std::function<PointType(std::size_t)> &point_at) {
  auto staged = std::make_unique<ICPLocalizer>(config_);
  if (!staged->setMap(count, point_at)) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = "map_icp_pcd_load_failed";
    return false;
  }
  return commitStagedMap(std::move(staged));
}

bool MapIcp::loadSemanticMap(
    const std::string &semantic_map_path,
    CloudType::Ptr *loaded_cloud) {
  SemanticMapClient client;
  SemanticMapSnapshot snapshot;
  std::string error;
  if (!client.load(semantic_map_path, &snapshot, &error)) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = error.empty() ? "semantic_map_load_failed" : error;
    return false;
  }
  CloudType::Ptr cloud(new CloudType);
  cloud->reserve(snapshot.points.size());
  for (const auto &source : snapshot.points) {
    if (!std::isfinite(source.x) || !std::isfinite(source.y) || !std::isfinite(source.z)) {
      continue;
    }
    PointType point;
    point.x = source.x;
    point.y = source.y;
    point.z = source.z;
    point.intensity = static_cast<float>(source.label);
    cloud->push_back(point);
  }
  cloud->width = static_cast<std::uint32_t>(cloud->size());
  cloud->height = 1U;
  cloud->is_dense = false;

  auto staged = std::make_unique<ICPLocalizer>(config_);
  if (!staged->setMap(cloud)) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = "semantic_map_icp_target_empty";
    return false;
  }
  if (!commitStagedMap(std::move(staged))) {
    return false;
  }
  if (loaded_cloud != nullptr) {
    *loaded_cloud = std::move(cloud);
  }
  return true;
}

std::uint64_t MapIcp::mapGeneration() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return map_generation_;
}

std::string MapIcp::lastError() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

void MapIcp::setCancelFlag(const std::atomic<bool> *cancel) noexcept {
  cancel_ = cancel;
}

MapIcpResult MapIcp::refine(const CloudType::Ptr &scan_body, const M4F &map_body_guess,
                            std::uint64_t expected_generation) {
  MapIcpResult result;
  std::lock_guard<std::mutex> lock(mutex_);
  result.map_generation = map_generation_;
  if (!map_loaded_) {
    result.message = "map_icp_map_not_loaded";
    return result;
  }
  if (expected_generation != map_generation_) {
    result.message = "map_icp_generation_mismatch";
    return result;
  }
  if (cancelled()) {
    result.message = "map_icp_cancelled";
    return result;
  }
  if (!scan_body || scan_body->empty()) {
    result.message = "map_icp_scan_empty";
    return result;
  }

  M4F refined = map_body_guess;
  icp_->setInput(scan_body);
  if (!icp_->align(refined)) {
    fillDiagnostics(result, *icp_);
    result.message = "map_icp_failed";
    return result;
  }

  result.success = true;
  result.message = "map_icp_refined";
  result.map_body = refined;
  fillDiagnostics(result, *icp_);
  return result;
}

MapIcpResult MapIcp::verifySeedLocked(const M4F &map_body_guess) {
  MapIcpResult result;
  result.map_generation = map_generation_;
  if (!map_body_guess.allFinite()) {
    result.message = "map_icp_scan_or_seed_invalid";
    return result;
  }
  const double correspondence_distance = std::max(
      0.15,
      2.0 * std::max(
          config_.refine_scan_resolution,
          config_.refine_map_resolution));
  constexpr double kMaxSeedRmseM = 0.12;
  const double max_seed_mse = std::min(
      kMaxSeedRmseM * kMaxSeedRmseM,
      config_.refine_score_thresh);
  const auto passes_quality = [&](const MapIcpDiagnostics &diag) {
    return diag.refine_converged &&
        diag.quality >= 0.0 &&
        diag.quality <= max_seed_mse &&
        diag.overlap_inlier_ratio >= 0.80;
  };
  // A passing initial score is not a verified pose. Compare nearby solutions
  // even for such hints, while keeping the supplied gravity/tilt fixed.
  constexpr double kMaxXYM = 0.75;
  constexpr double kMaxZM = 0.15;
  constexpr double kMaxYawRad = 0.2617993877991494;
  const std::array<Eigen::Vector3f, 7> offsets{{
      {0.F, 0.F, 0.F}, {.3F, 0.F, 0.F}, {-.3F, 0.F, 0.F},
      {0.F, .3F, 0.F}, {0.F, -.3F, 0.F},
      {0.F, 0.F, static_cast<float>(kMaxYawRad / 3.)},
      {0.F, 0.F, static_cast<float>(-kMaxYawRad / 3.)}}};

  const int input_points = icp_->getLastInputPoints();
  const double coarse_distance = std::max(0.6, correspondence_distance);

  struct OffsetOutcome {
    bool fine_ok = false;
    M4F refined = M4F::Identity();
    MapIcpDiagnostics diagnostics;
  };
  std::array<OffsetOutcome, 7> outcomes;

  auto eval_offset = [&](std::size_t idx) {
    if (cancelled()) {
      return;
    }
    const auto &offset = offsets[idx];
    M4F seed = map_body_guess;
    seed(0, 3) += offset.x();
    seed(1, 3) += offset.y();
    const float c = std::cos(offset.z());
    const float s = std::sin(offset.z());
    Eigen::Matrix3f yaw_offset;
    yaw_offset << c, -s, 0.F, s, c, 0.F, 0.F, 0.F, 1.F;
    seed.block<3, 3>(0, 0) = yaw_offset * map_body_guess.block<3, 3>(0, 0);

    // Coarse stage only seeds fine refinement; defer the 6x6 covariance solve to fine.
    const auto coarse = icp_->alignPlanarConst(
        seed, coarse_distance, 40, kMaxXYM, kMaxZM, kMaxYawRad, false);
    if (cancelled()) {
      return;
    }
    ICPLocalizer::PlanarAlignResult final_res = coarse;
    if (coarse.ok) {
      final_res = icp_->alignPlanarConst(
          coarse.transform, correspondence_distance, 20,
          kMaxXYM, kMaxZM, kMaxYawRad, true);
      outcomes[idx].fine_ok = final_res.ok;
    }
    outcomes[idx].refined = final_res.transform;
    auto &diag = outcomes[idx].diagnostics;
    diag.quality = final_res.fitness_score;
    diag.refine_backend = "bounded_seed_planar_icp";
    diag.refine_iterations = final_res.iterations;
    diag.refine_inliers = final_res.inliers;
    diag.input_points = input_points;
    diag.evaluated_points = final_res.evaluated_points;
    diag.support_ratio = input_points > 0
        ? static_cast<double>(diag.evaluated_points) / static_cast<double>(input_points)
        : -1.0;
    diag.overlap_inlier_ratio =
        diag.evaluated_points > 0 && diag.refine_inliers >= 0
        ? static_cast<double>(diag.refine_inliers) / static_cast<double>(diag.evaluated_points)
        : -1.0;
    diag.refine_converged = final_res.converged;
    diag.refine_pos_cov_trace = final_res.pos_cov_trace;
  };

  // All 7 offsets share immutable target/input snapshots and lock-free KD-tree queries.
  const std::size_t workers = std::min<std::size_t>(
      offsets.size(), static_cast<std::size_t>(std::max(1, config_.num_threads)));
  if (workers <= 1) {
    for (std::size_t i = 0; i < offsets.size(); ++i) {
      if (cancelled()) {
        result.success = false;
        result.message = "map_icp_cancelled";
        return result;
      }
      eval_offset(i);
    }
  } else {
    std::atomic<std::size_t> next{0};
    auto worker = [&]() {
      while (!cancelled()) {
        const std::size_t i = next.fetch_add(1, std::memory_order_relaxed);
        if (i >= offsets.size()) {
          break;
        }
        eval_offset(i);
      }
    };
    std::vector<std::thread> threads;
    threads.reserve(workers - 1);
    struct JoinGuard {
      std::vector<std::thread> &threads;
      ~JoinGuard() {
        for (std::thread &thread : threads) {
          if (thread.joinable()) {
            thread.join();
          }
        }
      }
    } guard{threads};
    for (std::size_t t = 1; t < workers; ++t) {
      threads.emplace_back(worker);
    }
    worker();
    for (std::thread &thread : threads) {
      if (thread.joinable()) {
        thread.join();
      }
    }
  }
  if (cancelled()) {
    result.success = false;
    result.message = "map_icp_cancelled";
    return result;
  }

  double best_error = std::numeric_limits<double>::infinity();
  MapIcpResult best_result = result;
  for (std::size_t i = 0; i < offsets.size(); ++i) {
    const auto &outcome = outcomes[i];
    result.diagnostics = outcome.diagnostics;
    if (!outcome.fine_ok || !passes_quality(outcome.diagnostics)) continue;
    const double overlap = outcome.diagnostics.overlap_inlier_ratio;
    const double error = overlap * outcome.diagnostics.quality +
        (1.0 - overlap) * correspondence_distance * correspondence_distance;
    if (error < best_error) {
      best_error = error;
      best_result = result;
      best_result.map_body = outcome.refined;
      best_result.success = true;
      best_result.message = "map_icp_seed_planar_refined";
    }
  }
  if (!best_result.success) {
    result.message = "map_icp_seed_quality_rejected";
    return result;
  }

  // A better match outside the hint's capture range invalidates the hint;
  // discarding it first would promote a worse, but in-range, false minimum.
  const Eigen::Vector3f translation =
      best_result.map_body.block<3, 1>(0, 3) - map_body_guess.block<3, 1>(0, 3);
  const Eigen::Matrix3f rotation = best_result.map_body.block<3, 3>(0, 0) *
      map_body_guess.block<3, 3>(0, 0).transpose();
  const double yaw = std::abs(std::atan2(rotation(1, 0), rotation(0, 0)));
  if (translation.head<2>().norm() > kMaxXYM ||
      std::abs(translation.z()) > kMaxZM || yaw > kMaxYawRad) {
    best_result.success = false;
    best_result.message = "map_icp_seed_outside_search";
  }
  return best_result;
}

MapIcpResult MapIcp::verifySeed(
    const CloudType::Ptr &scan_body,
    const M4F &map_body_guess,
    std::uint64_t expected_generation) {
  MapIcpResult result;
  std::lock_guard<std::mutex> lock(mutex_);
  result.map_generation = map_generation_;
  if (!map_loaded_) {
    result.message = "map_icp_map_not_loaded";
    return result;
  }
  if (expected_generation != map_generation_) {
    result.message = "map_icp_generation_mismatch";
    return result;
  }
  if (cancelled()) {
    result.message = "map_icp_cancelled";
    return result;
  }
  if (!scan_body || scan_body->empty() || !map_body_guess.allFinite()) {
    result.message = "map_icp_scan_or_seed_invalid";
    return result;
  }

  icp_->setInput(scan_body);
  return verifySeedLocked(map_body_guess);
}

std::vector<MapIcpResult> MapIcp::verifySeeds(
    const CloudType::Ptr &scan_body,
    const std::vector<M4F> &map_body_guesses,
    std::uint64_t expected_generation) {
  std::vector<MapIcpResult> results;
  std::lock_guard<std::mutex> lock(mutex_);
  if (map_body_guesses.empty()) {
    return results;
  }
  auto makeError = [&](const char *message) {
    MapIcpResult error;
    error.map_generation = map_generation_;
    error.message = message;
    results.push_back(std::move(error));
    return results;
  };
  if (!map_loaded_) {
    return makeError("map_icp_map_not_loaded");
  }
  if (expected_generation != map_generation_) {
    return makeError("map_icp_generation_mismatch");
  }
  if (cancelled()) {
    return makeError("map_icp_cancelled");
  }
  if (!scan_body || scan_body->empty()) {
    return makeError("map_icp_scan_or_seed_invalid");
  }

  // Convert and voxelize the scan once for all saved pose candidates.
  icp_->setInput(scan_body);
  results.reserve(map_body_guesses.size());
  for (const auto &guess : map_body_guesses) {
    if (cancelled()) {
      MapIcpResult error;
      error.map_generation = map_generation_;
      error.message = "map_icp_cancelled";
      results.push_back(std::move(error));
      break;
    }
    results.push_back(verifySeedLocked(guess));
  }
  return results;
}

void MapIcp::fillDiagnostics(MapIcpResult &result, const ICPLocalizer &icp) {
  result.diagnostics.quality = icp.getLastFitnessScore();
  result.diagnostics.refine_backend = icp.getBackendName();
  result.diagnostics.refine_iterations = icp.getLastIterations();
  result.diagnostics.refine_inliers = icp.getLastInliers();
  result.diagnostics.input_points = icp.getLastInputPoints();
  result.diagnostics.evaluated_points = icp.getLastEvaluatedPoints();
  result.diagnostics.support_ratio =
      result.diagnostics.input_points > 0
      ? static_cast<double>(result.diagnostics.evaluated_points) /
          static_cast<double>(result.diagnostics.input_points)
      : -1.0;
  result.diagnostics.overlap_inlier_ratio =
      result.diagnostics.evaluated_points > 0 &&
          result.diagnostics.refine_inliers >= 0
      ? static_cast<double>(result.diagnostics.refine_inliers) /
          static_cast<double>(result.diagnostics.evaluated_points)
      : -1.0;
  result.diagnostics.refine_converged = icp.getLastConverged();
  result.diagnostics.refine_pos_cov_trace = icp.getLastPosCovTrace();
}

}  // namespace lingtu::slam
