#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "collision/body.hpp"

extern "C" {
struct LtNavTerrainHandle;
}

namespace lingtu::nav::collision {

// Map-frame ground height near the requested layer; distinct from measured collision hits.

struct TerrainSurface {
  Vec3 normal{0.0, 0.0, 1.0};
  double offset_m{0.0};
  Aabb observed_bounds{};
  double rms_m{0.0};
  double max_positive_residual_m{0.0};

  [[nodiscard]] double heightAt(double x, double y) const;
};

// Immutable hit positions or conservative per-cell hit bounds, never cell centres.
// Surfaces describe local geometry; the caller owns robot slope/contact limits.
class Terrain {
 public:
  Terrain(std::vector<Vec3> points, double sample_resolution_m);
  // Each bound must enclose every retained hit in its occupancy cell.
  Terrain(std::vector<Aabb> hit_bounds, double sample_resolution_m);
  // Takes ownership of an already-built Rust NavTerrain handle without copying bounds.
  static std::shared_ptr<const Terrain> fromRustHandle(
      LtNavTerrainHandle *handle, double sample_resolution_m, bool bounded_hits = true);

  [[nodiscard]] double resolution() const noexcept { return resolution_m_; }
  [[nodiscard]] const LtNavTerrainHandle *rustHandle() const noexcept { return handle_.get(); }
  [[nodiscard]] bool boundedHits() const noexcept { return bounded_hits_; }
  [[nodiscard]] std::optional<TerrainSurface> surface(
      const Vec3 &expected, double height_tolerance_m, double radius_m) const;
  // Height estimate from measured hit-bound midpoints, not a claim that all
  // enclosed hits lie on this plane. Classification only, never contact exemption.
  [[nodiscard]] std::optional<TerrainSurface> classificationSurface(
      const Vec3 &expected, double height_tolerance_m, double radius_m) const;
  // A fitted surface can replace a cell's cube only when that cell contains
  // original hits and every one belongs to this same finite surface patch.
  [[nodiscard]] bool explains(const Aabb &occupied, const TerrainSurface &surface,
                              double *max_positive_residual_m = nullptr) const;
  // Missing hit bounds leave the original voxel collision unchanged.
  [[nodiscard]] bool hitBoundsClear(const PreparedPart &part, const Aabb &occupied) const;

 private:
  Terrain(LtNavTerrainHandle *handle, double sample_resolution_m, bool bounded_hits);

  double resolution_m_;
  bool bounded_hits_{false};
  std::shared_ptr<LtNavTerrainHandle> handle_;
};

// Exact source-primitive support against an upward unit plane. Padding matches
// Body: local box axes, cylinder radius/half-length, sphere/capsule radius.
[[nodiscard]] double primitivePlaneClearance(
    const Part &part, const Pose &pose, const TerrainSurface &surface, double margin = 0.0);

}  // namespace lingtu::nav::collision
