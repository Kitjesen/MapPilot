#include "collision/terrain.hpp"

#include <cmath>
#include <stdexcept>

#include "lingtu_nav_core.h"

namespace lingtu::nav::collision {
namespace {

static_assert(sizeof(Vec3) == sizeof(LtNavVec3));
static_assert(sizeof(Aabb) == sizeof(LtNavAabb));

// Rust validates the resolution and drops non-finite or negative hit bounds.
LtNavTerrainHandle *requireHandle(LtNavTerrainHandle *raw) {
  if (!raw) throw std::invalid_argument("terrain sample resolution must be positive");
  return raw;
}

inline LtNavVec3 toLt(const Vec3 &v) noexcept { return {v.x, v.y, v.z}; }
inline Vec3 fromLt(const LtNavVec3 &v) noexcept { return {v.x, v.y, v.z}; }
inline LtNavAabb toLt(const Aabb &b) noexcept { return {toLt(b.center), toLt(b.half_size)}; }
inline Aabb fromLt(const LtNavAabb &b) noexcept { return {fromLt(b.center), fromLt(b.half_size)}; }

inline LtNavTerrainSurface toLt(const TerrainSurface &s) noexcept {
  return {toLt(s.normal), s.offset_m, toLt(s.observed_bounds), s.rms_m,
          s.max_positive_residual_m};
}

inline TerrainSurface fromLt(const LtNavTerrainSurface &s) noexcept {
  return {fromLt(s.normal), s.offset_m, fromLt(s.observed_bounds), s.rms_m,
          s.max_positive_residual_m};
}

inline LtNavBodyPart toLt(const Part &part) noexcept {
  LtNavBodyPart out{};
  out.center = toLt(part.center);
  for (std::size_t i = 0; i < 9; ++i) out.rotation[i] = part.rotation[i];
  out.half_size = toLt(part.half_size);
  out.radius_m = part.radius_m;
  out.half_length_m = part.half_length_m;
  out.shape = static_cast<int32_t>(part.shape);
  out.support_contact = part.support_contact ? 1U : 0U;
  return out;
}

inline LtNavPreparedPart toLt(const PreparedPart &part) noexcept {
  LtNavPreparedPart out{};
  out.center = toLt(part.center);
  for (std::size_t i = 0; i < 3; ++i) {
    out.axes[i] = toLt(part.axes[i]);
    out.half_size[i] = part.half_size[i];
  }
  out.radius_m = part.radius_m;
  out.bounds = toLt(part.bounds);
  out.primitive_bounds = toLt(part.primitive_bounds);
  out.unpadded_bounds = toLt(part.unpadded_bounds);
  out.horizontal_margin_m = part.horizontal_margin_m;
  out.shape = static_cast<int32_t>(part.shape);
  out.support_contact = part.support_contact ? 1U : 0U;
  return out;
}

}  // namespace

double TerrainSurface::heightAt(double x, double y) const {
  const LtNavTerrainSurface lt_surf = toLt(*this);
  return lt_nav_terrain_surface_height_at(&lt_surf, x, y);
}

Terrain::Terrain(LtNavTerrainHandle *handle, double sample_resolution_m, bool bounded_hits)
    : resolution_m_(sample_resolution_m),
      bounded_hits_(bounded_hits),
      handle_(handle, lt_nav_terrain_destroy) {}

Terrain::Terrain(std::vector<Vec3> points, double sample_resolution_m)
    : Terrain(requireHandle(lt_nav_terrain_create_points(
                  reinterpret_cast<const LtNavVec3 *>(points.data()), points.size(),
                  sample_resolution_m)),
              sample_resolution_m, false) {}

Terrain::Terrain(std::vector<Aabb> hit_bounds, double sample_resolution_m)
    : Terrain(requireHandle(lt_nav_terrain_create_hit_bounds(
                  reinterpret_cast<const LtNavAabb *>(hit_bounds.data()), hit_bounds.size(),
                  sample_resolution_m)),
              sample_resolution_m, true) {}

std::shared_ptr<const Terrain> Terrain::fromRustHandle(
    LtNavTerrainHandle *handle, double sample_resolution_m, bool bounded_hits) {
  if (!handle) return {};
  if (!std::isfinite(sample_resolution_m) || sample_resolution_m <= 0.0) {
    lt_nav_terrain_destroy(handle);
    return {};
  }
  return std::shared_ptr<const Terrain>(new Terrain(handle, sample_resolution_m, bounded_hits));
}

bool Terrain::hitBoundsClear(const PreparedPart &part, const Aabb &occupied) const {
  if (!bounded_hits_) return false;
  const LtNavPreparedPart lt_part = toLt(part);
  const LtNavAabb lt_occ = toLt(occupied);
  return lt_nav_terrain_hit_bounds_clear(handle_.get(), &lt_part, &lt_occ) != 0;
}

std::optional<TerrainSurface> Terrain::surface(
    const Vec3 &expected, double height_tolerance_m, double radius_m) const {
  const LtNavVec3 lt_exp = toLt(expected);
  LtNavTerrainSurface out{};
  if (lt_nav_terrain_fit_surface(handle_.get(), &lt_exp, height_tolerance_m, radius_m, 0U, &out) ==
      1) {
    return fromLt(out);
  }
  return {};
}

std::optional<TerrainSurface> Terrain::classificationSurface(
    const Vec3 &expected, double height_tolerance_m, double radius_m) const {
  const LtNavVec3 lt_exp = toLt(expected);
  LtNavTerrainSurface out{};
  if (lt_nav_terrain_fit_surface(handle_.get(), &lt_exp, height_tolerance_m, radius_m, 1U, &out) ==
      1) {
    return fromLt(out);
  }
  return {};
}

bool Terrain::explains(const Aabb &occupied, const TerrainSurface &surface,
                       double *max_positive_residual_m) const {
  if (max_positive_residual_m) *max_positive_residual_m = 0.0;
  const LtNavAabb lt_occ = toLt(occupied);
  const LtNavTerrainSurface lt_surf = toLt(surface);
  return lt_nav_terrain_explains(handle_.get(), &lt_occ, &lt_surf, max_positive_residual_m) != 0;
}

double primitivePlaneClearance(const Part &part, const Pose &pose,
                               const TerrainSurface &surface, double margin) {
  const LtNavBodyPart lt_part = toLt(part);
  const LtNavPose lt_pose = {toLt(pose.position), pose.yaw};
  const LtNavTerrainSurface lt_surf = toLt(surface);
  return lt_nav_body_primitive_plane_clearance(&lt_part, &lt_pose, &lt_surf, margin);
}

}  // namespace lingtu::nav::collision
