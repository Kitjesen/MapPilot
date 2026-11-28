#include "collision/body.hpp"

#include <array>
#include <vector>

#include "lingtu_nav_core.h"

namespace lingtu::nav::collision {
namespace {

inline LtNavVec3 toLt(const Vec3 &v) noexcept { return {v.x, v.y, v.z}; }
inline Vec3 fromLt(const LtNavVec3 &v) noexcept { return {v.x, v.y, v.z}; }
inline LtNavPose toLt(const Pose &p) noexcept { return {toLt(p.position), p.yaw}; }
inline LtNavAabb toLt(const Aabb &b) noexcept { return {toLt(b.center), toLt(b.half_size)}; }
inline Aabb fromLt(const LtNavAabb &b) noexcept { return {fromLt(b.center), fromLt(b.half_size)}; }

inline int32_t toLtShape(Shape s) noexcept {
  switch (s) {
    case Shape::Box: return LT_NAV_SHAPE_BOX;
    case Shape::Sphere: return LT_NAV_SHAPE_SPHERE;
    case Shape::Cylinder: return LT_NAV_SHAPE_CYLINDER;
    case Shape::Capsule: return LT_NAV_SHAPE_CAPSULE;
  }
  return LT_NAV_SHAPE_BOX;
}

inline Shape fromLtShape(int32_t s) noexcept {
  switch (s) {
    case LT_NAV_SHAPE_SPHERE: return Shape::Sphere;
    case LT_NAV_SHAPE_CYLINDER: return Shape::Cylinder;
    case LT_NAV_SHAPE_CAPSULE: return Shape::Capsule;
    default: return Shape::Box;
  }
}

inline LtNavBodyPart toLt(const Part &part) noexcept {
  LtNavBodyPart out{};
  out.center = toLt(part.center);
  for (std::size_t i = 0; i < 9; ++i) out.rotation[i] = part.rotation[i];
  out.half_size = toLt(part.half_size);
  out.radius_m = part.radius_m;
  out.half_length_m = part.half_length_m;
  out.shape = toLtShape(part.shape);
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
  out.shape = toLtShape(part.shape);
  out.support_contact = part.support_contact ? 1U : 0U;
  return out;
}

inline PreparedPart fromLt(const LtNavPreparedPart &p) noexcept {
  PreparedPart out{};
  out.center = fromLt(p.center);
  for (std::size_t i = 0; i < 3; ++i) {
    out.axes[i] = fromLt(p.axes[i]);
    out.half_size[i] = p.half_size[i];
  }
  out.shape = fromLtShape(p.shape);
  out.radius_m = p.radius_m;
  out.support_contact = p.support_contact != 0U;
  out.bounds = fromLt(p.bounds);
  out.primitive_bounds = fromLt(p.primitive_bounds);
  out.unpadded_bounds = fromLt(p.unpadded_bounds);
  out.horizontal_margin_m = p.horizontal_margin_m;
  return out;
}

}  // namespace

PreparedPart preparePart(const Part &part, const Pose &pose, double margin,
                         double horizontal_margin) {
  const LtNavBodyPart lt_part = toLt(part);
  const LtNavPose lt_pose = toLt(pose);
  LtNavPreparedPart out{};
  (void)lt_nav_body_prepare_part(&lt_part, &lt_pose, margin, horizontal_margin, &out);
  return fromLt(out);
}

Aabb partBounds(const Part &part, const Pose &pose, double margin, double horizontal_margin) {
  const LtNavBodyPart lt_part = toLt(part);
  const LtNavPose lt_pose = toLt(pose);
  LtNavAabb out{};
  (void)lt_nav_body_part_bounds(&lt_part, &lt_pose, margin, horizontal_margin, &out);
  return fromLt(out);
}

Aabb primitiveBounds(const Part &part, const Pose &pose) {
  const LtNavBodyPart lt_part = toLt(part);
  const LtNavPose lt_pose = toLt(pose);
  LtNavAabb out{};
  (void)lt_nav_body_primitive_bounds(&lt_part, &lt_pose, &out);
  return fromLt(out);
}

double primitiveLowestZ(const Part &part, const Pose &pose) {
  const LtNavBodyPart lt_part = toLt(part);
  const LtNavPose lt_pose = toLt(pose);
  return lt_nav_body_primitive_lowest_z(&lt_part, &lt_pose);
}

bool allowsGroundContact(const PreparedPart &part, const Aabb &occupied) {
  const LtNavPreparedPart lt_part = toLt(part);
  const LtNavAabb lt_occ = toLt(occupied);
  return lt_nav_body_allows_ground_contact(&lt_part, &lt_occ) != 0;
}

Aabb bounds(const Body &body, const Pose &pose) {
  const LtNavPose lt_pose = toLt(pose);
  LtNavAabb out{};
  if (body.parts.size() <= 32U) {
    std::array<LtNavBodyPart, 32> stack_parts{};
    for (std::size_t i = 0; i < body.parts.size(); ++i) stack_parts[i] = toLt(body.parts[i]);
    (void)lt_nav_body_bounds(stack_parts.data(), body.parts.size(), body.margin_m,
                             body.horizontal_margin_m, &lt_pose, &out);
    return fromLt(out);
  }
  std::vector<LtNavBodyPart> parts;
  parts.reserve(body.parts.size());
  for (const auto &p : body.parts) parts.push_back(toLt(p));
  (void)lt_nav_body_bounds(parts.data(), parts.size(), body.margin_m, body.horizontal_margin_m,
                           &lt_pose, &out);
  return fromLt(out);
}

bool intersects(const Part &part, const Pose &pose, const Aabb &box, double margin,
                double horizontal_margin) {
  const LtNavBodyPart lt_part = toLt(part);
  const LtNavPose lt_pose = toLt(pose);
  const LtNavAabb lt_box = toLt(box);
  return lt_nav_body_intersects_part(&lt_part, &lt_pose, &lt_box, margin, horizontal_margin) != 0;
}

bool intersects(const PreparedPart &part, const Aabb &box) {
  const LtNavPreparedPart lt_part = toLt(part);
  const LtNavAabb lt_box = toLt(box);
  return lt_nav_body_intersects_prepared(&lt_part, &lt_box) != 0;
}

double shortestYawDelta(double from, double to) {
  return lt_nav_body_shortest_yaw_delta(from, to);
}

double sweepRadius(const Body &body) {
  if (body.parts.size() <= 32U) {
    std::array<LtNavBodyPart, 32> stack_parts{};
    for (std::size_t i = 0; i < body.parts.size(); ++i) stack_parts[i] = toLt(body.parts[i]);
    return lt_nav_body_sweep_radius(stack_parts.data(), body.parts.size(), body.margin_m,
                                    body.horizontal_margin_m);
  }
  std::vector<LtNavBodyPart> parts;
  parts.reserve(body.parts.size());
  for (const auto &p : body.parts) parts.push_back(toLt(p));
  return lt_nav_body_sweep_radius(parts.data(), parts.size(), body.margin_m,
                                  body.horizontal_margin_m);
}

double sweepBound(const Body &body, const Pose &from, const Pose &to) {
  return sweepBound(sweepRadius(body), from, to);
}

double sweepBound(double radius, const Pose &from, const Pose &to) {
  const LtNavPose lt_from = toLt(from);
  const LtNavPose lt_to = toLt(to);
  return lt_nav_body_sweep_bound(radius, &lt_from, &lt_to);
}

}  // namespace lingtu::nav::collision
