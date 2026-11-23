#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "localization/map_optimization/constraints.hpp"
#include "localization/map_optimization/loop_constraints.hpp"
#include "localization/map_optimization/pgo.hpp"
#include "localization/map_optimization/pose_math.hpp"

namespace map_optimization = lingtu::localization::map_optimization;
namespace detail = lingtu::localization::map_optimization::detail;

namespace {

void require(bool condition, const std::string &message) {
  if (!condition)
    throw std::runtime_error(message);
}

double dot4(const std::array<double, 4> &a, const std::array<double, 4> &b) {
  double out = 0.0;
  for (std::size_t i = 0; i < 4; ++i)
    out += a[i] * b[i];
  return out;
}

std::array<std::array<double, 6>, 6> unpack(const std::array<double, 21> &upper) {
  std::array<std::array<double, 6>, 6> matrix{};
  std::size_t k = 0;
  for (std::size_t r = 0; r < 6; ++r) {
    for (std::size_t c = r; c < 6; ++c)
      matrix[r][c] = matrix[c][r] = upper[k++];
  }
  return matrix;
}

double quadratic6(const std::array<double, 6> &x, const std::array<std::array<double, 6>, 6> &m) {
  double out = 0.0;
  for (std::size_t r = 0; r < 6; ++r)
    for (std::size_t c = 0; c < 6; ++c)
      out += x[r] * m[r][c] * x[c];
  return out;
}

map_optimization::Pose small_pose(const std::array<double, 6> &x) {
  map_optimization::Pose pose;
  const double angle = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
  if (angle > 0.0) {
    const double scale = std::sin(0.5 * angle) / angle;
    pose.qw = std::cos(0.5 * angle);
    pose.qx = scale * x[0];
    pose.qy = scale * x[1];
    pose.qz = scale * x[2];
  }
  pose.x = x[3];
  pose.y = x[4];
  pose.z = x[5];
  return pose;
}

void test_raw_jacobian() {
  const std::array<double, 3> point{1.2, -0.7, 0.4};
  const std::array<double, 3> normal{0.3, -0.4, 0.866025403784};
  const auto analytic = detail::point_to_plane_jacobian(point, normal);
  constexpr double h = 1.0e-7;
  for (std::size_t axis = 0; axis < 4; ++axis) {
    auto residual = [&](double step) {
      const double yaw = axis == 0 ? step : 0.0;
      const double x =
          std::cos(yaw) * point[0] - std::sin(yaw) * point[1] + (axis == 1 ? step : 0.0);
      const double y =
          std::sin(yaw) * point[0] + std::cos(yaw) * point[1] + (axis == 2 ? step : 0.0);
      const double z = point[2] + (axis == 3 ? step : 0.0);
      return normal[0] * x + normal[1] * y + normal[2] * z;
    };
    const double numeric = (residual(h) - residual(-h)) / (2.0 * h);
    require(std::abs(numeric - analytic[axis]) < 1.0e-8, "raw J4 finite difference mismatch");
  }
}

void test_body_conversion_and_information() {
  map_optimization::Pose q;
  q.x = 1.0;
  q.y = -0.4;
  q.z = 0.2;
  q = map_optimization::pose_with_rpy(q, 0.0, 0.0, 0.35);
  map_optimization::Pose a;
  a.x = 0.2;
  a.y = 0.1;
  a.z = -0.3;
  a = map_optimization::pose_with_rpy(a, 0.3, -0.25, 0.0);
  const auto c = detail::gravity_left_to_body_right_jacobian(q, a);

  detail::Matrix4 h4{};
  for (std::size_t i = 0; i < 4; ++i)
    h4[i][i] = 2.0 + i;
  const auto upper = detail::body_right_information_upper(h4, 2.0, q, a);
  require(map_optimization::valid_information_upper(upper), "converted information is not PSD");
  const auto omega = unpack(upper);
  const std::array<double, 6> xi{0.2, -0.1, 0.3, 0.4, -0.2, 0.1};
  std::array<double, 4> delta{};
  for (std::size_t r = 0; r < 4; ++r)
    for (std::size_t col = 0; col < 6; ++col)
      delta[r] += c[r][col] * xi[col];
  std::array<double, 4> hdelta{};
  for (std::size_t r = 0; r < 4; ++r)
    for (std::size_t col = 0; col < 4; ++col)
      hdelta[r] += h4[r][col] * delta[col];
  require(std::abs(quadratic6(xi, omega) - dot4(delta, hdelta) / 4.0) < 1.0e-10,
          "information cost changed across tangent frames");

  // The two gravity roll/pitch directions must remain exact null modes after
  // transport into the tilted body-right tangent.
  const map_optimization::Pose t_inv = map_optimization::inverse_pose(map_optimization::compose_pose(q, a));
  for (std::size_t gravity_axis = 0; gravity_axis < 2; ++gravity_axis) {
    std::array<double, 6> eta{};
    eta[gravity_axis] = 1.0;
    const auto r = map_optimization::rotate_vector(t_inv, eta[0], eta[1], eta[2]);
    std::array<double, 6> null{r[0], r[1], r[2], 0.0, 0.0, 0.0};
    const std::array<double, 3> t{t_inv.x, t_inv.y, t_inv.z};
    null[3] = t[1] * r[2] - t[2] * r[1];
    null[4] = t[2] * r[0] - t[0] * r[2];
    null[5] = t[0] * r[1] - t[1] * r[0];
    require(std::abs(quadratic6(null, omega)) < 1.0e-9, "gravity null direction was constrained");
  }

  // End-to-end finite difference of Q'=Q*A*Exp(xi)*A^-1 gives P*Ad_(Q*A).
  const map_optimization::Pose measurement = map_optimization::compose_pose(q, a);
  constexpr double eps = 1.0e-7;
  for (std::size_t axis = 0; axis < 6; ++axis) {
    std::array<double, 6> step{};
    step[axis] = eps;
    const map_optimization::Pose q_plus =
        map_optimization::compose_pose(map_optimization::compose_pose(measurement, small_pose(step)), map_optimization::inverse_pose(a));
    step[axis] = -eps;
    const map_optimization::Pose q_minus =
        map_optimization::compose_pose(map_optimization::compose_pose(measurement, small_pose(step)), map_optimization::inverse_pose(a));
    const map_optimization::Pose d_plus = map_optimization::compose_pose(q_plus, map_optimization::inverse_pose(q));
    const map_optimization::Pose d_minus = map_optimization::compose_pose(q_minus, map_optimization::inverse_pose(q));
    const auto rp = map_optimization::pose_rpy(d_plus);
    const auto rm = map_optimization::pose_rpy(d_minus);
    const std::array<double, 4> numeric{
        (rp[2] - rm[2]) / (2.0 * eps), (d_plus.x - d_minus.x) / (2.0 * eps),
        (d_plus.y - d_minus.y) / (2.0 * eps), (d_plus.z - d_minus.z) / (2.0 * eps)};
    for (std::size_t row = 0; row < 4; ++row)
      require(std::abs(numeric[row] - c[row][axis]) < 2.0e-6,
              "body-right conversion finite difference mismatch");
  }
}

void test_near_level_rank_four_information() {
  detail::Matrix4 h4{};
  for (std::size_t i = 0; i < 4; ++i) h4[i][i] = 1.0;
  for (double pitch : {1.0e-7, 1.0e-5, 0.03}) {
    map_optimization::Pose body;
    body.qw = std::cos(pitch / 2.0);
    body.qy = std::sin(pitch / 2.0);
    const auto information = detail::body_right_information_upper(h4, 0.01, map_optimization::Pose{}, body);
    require(map_optimization::valid_information_upper(information),
            "near-level rank-four graph information was rejected");
    auto indefinite = information;
    indefinite[20] = -1.0;
    require(!map_optimization::valid_information_upper(indefinite), "negative information accepted");
  }
}

void test_noise_fail_closed() {
  std::vector<detail::PlaneSample> exact(8);
  for (std::size_t i = 0; i < exact.size(); ++i) {
    exact[i].source = {static_cast<double>(i), 0.0, 0.0};
    exact[i].target = exact[i].source;
    exact[i].normal = {0.0, 0.0, 1.0};
  }
  const auto information = detail::refine_plane_information(exact, map_optimization::Pose{}, 3);
  require(!information.valid && information.sigma == 0.0,
          "zero-noise degenerate samples fabricated information");
  detail::Matrix4 identity{};
  for (std::size_t i = 0; i < 4; ++i)
    identity[i][i] = 1.0;
  require(!map_optimization::valid_information_upper(
              detail::body_right_information_upper(identity, 0.0, map_optimization::Pose{}, map_optimization::Pose{})),
          "zero sigma produced graph information");
}

void write_cloud(const std::filesystem::path &path) {
  std::ofstream out(path, std::ios::binary);
  out << "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
         "COUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n";
  const float point[4]{};
  out.write(reinterpret_cast<const char *>(point), sizeof(point));
}

std::array<double, 21> full_information(double weight) {
  std::array<double, 21> out{};
  for (std::size_t i : {0U, 6U, 11U, 15U, 18U, 20U})
    out[i] = weight;
  return out;
}

map_optimization::GeometricConstraint factor(std::size_t from, std::size_t to, double x,
                                const std::array<double, 21> &information) {
  map_optimization::GeometricConstraint out;
  out.from_index = from;
  out.to_index = to;
  out.pose_from_to.x = x;
  out.information_upper = information;
  return out;
}

void test_rank4_loop_reduces_drift() {
  const auto root = std::filesystem::temp_directory_path() / "lingtu-loop-information-test";
  std::error_code error;
  std::filesystem::remove_all(root, error);
  const auto source = root / "source";
  std::filesystem::create_directories(source / "patches");
  std::ofstream(source / "poses.txt") << "0.pcd 0 0 0 1 0 0 0\n"
                                         "1.pcd 1 0 0 1 0 0 0\n"
                                         "2.pcd 2.4 0 0 1 0 0 0\n";
  std::ofstream(source / "patch_bundle.manifest")
      << "LINGTU_PATCH_BUNDLE_V1\ncomplete 1\ndropped_count 0\nfirst_sequence 0\n"
         "last_sequence 2\npatch_count 3\n";
  for (const char *name : {"0.pcd", "1.pcd", "2.pcd"})
    write_cloud(source / "patches" / name);
  write_cloud(source / "map.pcd");
  detail::Matrix4 h4{};
  for (std::size_t i = 0; i < 4; ++i)
    h4[i][i] = 1000.0;
  const auto loop_information =
      detail::body_right_information_upper(h4, 1.0, map_optimization::Pose{}, map_optimization::Pose{});
  require(map_optimization::valid_information_upper(loop_information), "rank-4 loop information rejected");
  const std::vector<map_optimization::GeometricConstraint> odometry{factor(0, 1, 1.0, full_information(1000.0)),
                                                       factor(1, 2, 1.4, full_information(1000.0))};
  const auto odometry_result = map_optimization::pgo(map_optimization::files(source, root / "odom"), odometry);
  require(odometry_result.ok, "odometry-only PGO failed");
  const auto odometry_poses = map_optimization::read_poses(root / "odom" / "poses.txt");
  require(std::abs(odometry_poses.back().pose.x - 2.4) < 1.0e-3,
          "odometry-only baseline did not preserve its consistent drift");
  auto factors = odometry;
  factors.push_back(factor(0, 2, 2.0, loop_information));
  const auto result = map_optimization::pgo(map_optimization::files(source, root / "out"), factors);
  require(result.ok && result.changed,
          "rank-4 loop PGO failed: " + result.code + " / " + result.message);
  const auto poses = map_optimization::read_poses(root / "out" / "poses.txt");
  require(std::abs(poses.back().pose.x - 2.0) < std::abs(odometry_poses.back().pose.x - 2.0),
          "rank-4 loop did not improve the odometry-only drift");
  std::filesystem::remove_all(root, error);
}

void test_kdtree_exact_nn_and_ties() {
  // Deterministic cloud with exact distance ties, duplicate coordinates, and non-finite entries.
  std::vector<map_optimization::Point> cloud;
  cloud.reserve(320);
  // Symmetric cubic shell around origin -> 8-way and 6-way exact distance ties.
  for (float x : {-1.0F, 1.0F}) {
    for (float y : {-1.0F, 1.0F}) {
      for (float z : {-1.0F, 1.0F}) {
        cloud.push_back({x, y, z, 1.0F});
      }
    }
  }
  // Exact duplicates at later indices must lose tie-breaks to earlier indices.
  cloud.push_back({-1.0F, -1.0F, -1.0F, 2.0F});
  cloud.push_back({0.5F, 0.0F, 0.0F, 1.0F});
  cloud.push_back({-0.5F, 0.0F, 0.0F, 1.0F});
  cloud.push_back({0.0F, 0.5F, 0.0F, 1.0F});
  cloud.push_back({0.0F, -0.5F, 0.0F, 1.0F});
  cloud.push_back({std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F, 0.0F});
  std::uint32_t rng = 0x13579BDFU;
  auto next_coord = [&]() {
    rng = rng * 1664525U + 1013904223U;
    return -4.0F + 8.0F * (static_cast<float>(rng & 0xFFFFU) / 65535.0F);
  };
  for (int i = 0; i < 280; ++i) {
    float x = next_coord();
    float y = next_coord();
    float z = next_coord();
    // Keep random points clear of the deliberate origin and (-1,-1,-1) tie fixtures.
    if (x * x + y * y + z * z < 1.21F ||
        (x + 1.0F) * (x + 1.0F) + (y + 1.0F) * (y + 1.0F) + (z + 1.0F) * (z + 1.0F) < 0.04F) {
      x = x >= 0.0F ? x + 2.0F : x - 2.0F;
    }
    cloud.push_back({x, y, z, 1.0F});
  }

  detail::PointKdTree tree;
  tree.build(cloud);
  require(tree.size() == cloud.size() - 1, "KD-tree must skip non-finite points");

  // Strict max_distance_sq boundary: distance == 0.5 must be rejected.
  std::size_t idx = 0;
  double d2 = 0.0;
  const map_optimization::Point origin{0.0F, 0.0F, 0.0F, 0.0F};
  require(!tree.nearest_within_strict(origin, 0.25, &idx, &d2),
          "nearest_within_strict accepted a point at exact max_distance");
  // Slightly larger bound must pick index 9 (smallest index among the four at dist 0.5).
  require(tree.nearest_within_strict(origin, 0.250001, &idx, &d2) && idx == 9 &&
              std::abs(d2 - 0.25) < 1e-12,
          "nearest_within_strict did not break exact ties by smallest target_index");
  // Duplicate at (-1, -1, -1): index 0 must win over index 8.
  require(tree.nearest_within_strict({-1.0F, -1.0F, -1.0F, 0.0F}, 0.01, &idx, &d2) &&
              idx == 0 && d2 == 0.0,
          "nearest_within_strict did not break zero-distance duplicate ties by smallest index");

  // Compare KD-tree NN and radius search against brute-force scan over 120 queries.
  std::vector<map_optimization::Point> queries{origin, {-1.0F, -1.0F, -1.0F, 0.0F}};
  for (int q = 0; q < 120; ++q) {
    queries.push_back({next_coord(), next_coord(), next_coord(), 0.0F});
  }
  const double max_d2 = 1.2 * 1.2;
  const double rad_d2 = 0.65 * 0.65;
  std::vector<std::size_t> kd_radius;
  std::vector<std::size_t> bf_radius;
  for (const auto &query : queries) {
    bool bf_found = false;
    std::size_t bf_idx = 0;
    double bf_d2 = max_d2;
    bf_radius.clear();
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      const auto &p = cloud[i];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      const double dx = static_cast<double>(p.x) - query.x;
      const double dy = static_cast<double>(p.y) - query.y;
      const double dz = static_cast<double>(p.z) - query.z;
      const double dist2 = dx * dx + dy * dy + dz * dz;
      if (dist2 < bf_d2) {
        bf_d2 = dist2;
        bf_idx = i;
        bf_found = true;
      }
      if (dist2 <= rad_d2) {
        bf_radius.push_back(i);
      }
    }
    std::size_t kd_idx = 0;
    double kd_d2 = 0.0;
    const bool kd_found = tree.nearest_within_strict(query, max_d2, &kd_idx, &kd_d2);
    require(kd_found == bf_found, "KD-tree match presence differs from brute force");
    if (bf_found) {
      require(kd_idx == bf_idx && kd_d2 == bf_d2,
              "KD-tree nearest neighbor or tie-break differs from brute force");
    }
    tree.radius_search(query, rad_d2, kd_radius);
    std::sort(kd_radius.begin(), kd_radius.end());
    require(kd_radius == bf_radius, "KD-tree radius search differs from brute force");
  }
}

}  // namespace

int main() {
  try {
    test_raw_jacobian();
    test_body_conversion_and_information();
    test_noise_fail_closed();
    test_near_level_rank_four_information();
    test_rank4_loop_reduces_drift();
    test_kdtree_exact_nn_and_ties();
    std::cout << "loop_information_test: passed\n";
    return 0;
  } catch (const std::exception &exception) {
    std::cerr << "loop_information_test: " << exception.what() << '\n';
    return 1;
  }
}
