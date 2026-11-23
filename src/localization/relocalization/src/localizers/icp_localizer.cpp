#include "icp_localizer.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <iostream>
#include <limits>
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include <Eigen/Cholesky>
#include <pcl/common/common.h>
#include <pcl/common/centroid.h>
#include <pcl/common/point_tests.h>
#include <Eigen/Eigenvalues>

namespace {

constexpr std::size_t kMinGicpPoints = 20U;

CloudType::Ptr finiteCloud(const CloudType::Ptr &cloud)
{
    CloudType::Ptr finite(new CloudType);
    if (!cloud) {
        return finite;
    }
    finite->reserve(cloud->size());
    for (const PointType &point : cloud->points) {
        if (pcl::isFinite(point)) {
            finite->push_back(point);
        }
    }
    finite->width = static_cast<std::uint32_t>(finite->size());
    finite->height = 1U;
    finite->is_dense = true;
    return finite;
}

CloudType::Ptr mapTarget(std::size_t count,
                        const std::function<PointType(std::size_t)> &point_at,
                        double resolution)
{
    CloudType::Ptr target(new CloudType);
    if (resolution <= 0) {
        target->reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            const auto point = point_at(i);
            if (pcl::isFinite(point)) target->push_back(point);
        }
        target->width = static_cast<std::uint32_t>(target->size());
        target->height = 1U;
        target->is_dense = true;
        return target;
    }
    using Key = std::array<std::int64_t, 3>;
    struct Hash {
        std::size_t operator()(const Key &key) const {
            std::size_t value = 0;
            for (const auto axis : key)
                value ^= std::hash<std::int64_t>{}(axis) + 0x9e3779b9U +
                         (value << 6U) + (value >> 2U);
            return value;
        }
    };
    // VoxelGrid's linear int index overflows for large map extents and then
    // returns the complete input. Sparse XYZ keys retain the configured grid
    // and PCL centroid semantics without copying or indexing the empty volume.
    using Cells = std::unordered_map<Key, pcl::CentroidPoint<PointType>, Hash>;
    Cells cells;
    const float inverse_leaf = 1.0F / static_cast<float>(resolution);
    for (std::size_t i = 0; i < count; ++i) {
        const auto point = point_at(i);
        if (!pcl::isFinite(point)) continue;
        const Key key{static_cast<std::int64_t>(std::floor(point.x * inverse_leaf)),
                      static_cast<std::int64_t>(std::floor(point.y * inverse_leaf)),
                      static_cast<std::int64_t>(std::floor(point.z * inverse_leaf))};
        cells[key].add(point);
    }
    // Match VoxelGrid's Z/Y/X cell order without its bounded linear index.
    std::vector<const Cells::value_type *> ordered;
    ordered.reserve(cells.size());
    for (const auto &cell : cells) ordered.push_back(&cell);
    std::sort(ordered.begin(), ordered.end(), [](const auto *a, const auto *b) {
        for (int axis = 2; axis >= 0; --axis)
            if (a->first[axis] != b->first[axis]) return a->first[axis] < b->first[axis];
        return false;
    });
    target->reserve(ordered.size());
    for (const auto *cell : ordered) {
        PointType point;
        cell->second.get(point);
        target->push_back(point);
    }
    target->width = static_cast<std::uint32_t>(target->size());
    target->height = 1U;
    target->is_dense = true;
    return target;
}

Eigen::Matrix3d skew(const Eigen::Vector3d &point)
{
    Eigen::Matrix3d out;
    out << 0.0, -point.z(), point.y(),
           point.z(), 0.0, -point.x(),
           -point.y(), point.x(), 0.0;
    return out;
}

}  // namespace

#ifdef LINGTU_ENABLE_SMALL_GICP
namespace {

double positionCovarianceTrace(const Eigen::Matrix<double, 6, 6> &hessian)
{
    if (!hessian.allFinite()) {
        return -1.0;
    }
    const double det = hessian.determinant();
    if (!std::isfinite(det) || std::abs(det) < 1e-12) {
        return -1.0;
    }
    const Eigen::Matrix<double, 6, 6> cov = hessian.inverse();
    const double trace = cov.block<3, 3>(3, 3).trace();
    return std::isfinite(trace) ? trace : -1.0;
}

}  // namespace
#else
namespace {

struct PclRegistrationDiagnostics
{
    int inliers = -1;
    double position_covariance_trace = -1.0;
};

PclRegistrationDiagnostics computePclDiagnostics(
    const CloudType::ConstPtr &source,
    const CloudType::ConstPtr &target,
    const Eigen::Matrix4f &source_to_target,
    double max_correspondence_distance_m)
{
    PclRegistrationDiagnostics diagnostics;
    if (!source || !target || source->empty() || target->empty()) {
        return diagnostics;
    }

    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(target);
    const double max_distance_sq =
        max_correspondence_distance_m * max_correspondence_distance_m;
    Eigen::Matrix<double, 6, 6> hessian =
        Eigen::Matrix<double, 6, 6>::Zero();
    double squared_error = 0.0;
    int inliers = 0;
    std::vector<int> indices(1);
    std::vector<float> distances_sq(1);

    for (const PointType &source_point : source->points) {
        if (!pcl::isFinite(source_point)) {
            continue;
        }
        const Eigen::Vector4f homogeneous(
            source_point.x, source_point.y, source_point.z, 1.0F);
        const Eigen::Vector4f transformed = source_to_target * homogeneous;
        if (!transformed.allFinite()) {
            continue;
        }
        PointType query;
        query.x = transformed.x();
        query.y = transformed.y();
        query.z = transformed.z();
        if (tree.nearestKSearch(query, 1, indices, distances_sq) != 1 ||
            !std::isfinite(distances_sq[0]) ||
            static_cast<double>(distances_sq[0]) > max_distance_sq) {
            continue;
        }

        const Eigen::Vector3d point(
            static_cast<double>(query.x),
            static_cast<double>(query.y),
            static_cast<double>(query.z));
        Eigen::Matrix<double, 3, 6> jacobian;
        jacobian.block<3, 3>(0, 0) = -skew(point);
        jacobian.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
        hessian.noalias() += jacobian.transpose() * jacobian;
        squared_error += static_cast<double>(distances_sq[0]);
        ++inliers;
    }

    diagnostics.inliers = inliers;
    if (inliers < 6 || !hessian.allFinite()) {
        return diagnostics;
    }

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(hessian);
    if (solver.info() != Eigen::Success) {
        return diagnostics;
    }
    const auto eigenvalues = solver.eigenvalues();
    const double min_eigenvalue = eigenvalues.minCoeff();
    const double max_eigenvalue = eigenvalues.maxCoeff();
    if (!std::isfinite(min_eigenvalue) || !std::isfinite(max_eigenvalue) ||
        max_eigenvalue <= 0.0 || min_eigenvalue / max_eigenvalue < 1e-9) {
        return diagnostics;
    }

    const double degrees_of_freedom = std::max(1, 3 * inliers - 6);
    const double residual_variance =
        std::max(1e-6, squared_error / degrees_of_freedom);
    const Eigen::Matrix<double, 6, 6> inverse_hessian =
        solver.eigenvectors() *
        eigenvalues.cwiseInverse().asDiagonal() *
        solver.eigenvectors().transpose();
    const double trace =
        (residual_variance * inverse_hessian).block<3, 3>(3, 3).trace();
    if (std::isfinite(trace) && trace >= 0.0) {
        diagnostics.position_covariance_trace = trace;
    }
    return diagnostics;
}

}  // namespace
#endif

void ICPLocalizer::RefineKdTree::build(const CloudType &cloud)
{
    m_points.clear();
    m_nodes.clear();
    m_points.reserve(cloud.size());
    for (std::size_t i = 0; i < cloud.size(); ++i) {
        const PointType &point = cloud.points[i];
        if (pcl::isFinite(point)) {
            m_points.push_back(KdPoint{
                point.x, point.y, point.z, static_cast<std::uint32_t>(i)});
        }
    }
    if (m_points.empty()) {
        return;
    }
    m_nodes.reserve(std::max<std::size_t>(1U, (m_points.size() / 8U) + 1U));
    buildNode(0U, static_cast<std::uint32_t>(m_points.size()));
}

std::uint32_t ICPLocalizer::RefineKdTree::buildNode(
    std::uint32_t begin, std::uint32_t end)
{
    const std::uint32_t node_idx = static_cast<std::uint32_t>(m_nodes.size());
    m_nodes.emplace_back();
    constexpr std::uint32_t kLeafSize = 16U;
    if (end - begin <= kLeafSize) {
        m_nodes[node_idx] = Node{0.0F, begin, end, 3U};
        return node_idx;
    }
    float min_x = m_points[begin].x, max_x = min_x;
    float min_y = m_points[begin].y, max_y = min_y;
    float min_z = m_points[begin].z, max_z = min_z;
    for (std::uint32_t i = begin + 1U; i < end; ++i) {
        const KdPoint &p = m_points[i];
        if (p.x < min_x) min_x = p.x;
        else if (p.x > max_x) max_x = p.x;
        if (p.y < min_y) min_y = p.y;
        else if (p.y > max_y) max_y = p.y;
        if (p.z < min_z) min_z = p.z;
        else if (p.z > max_z) max_z = p.z;
    }
    const double span_x = static_cast<double>(max_x) - static_cast<double>(min_x);
    const double span_y = static_cast<double>(max_y) - static_cast<double>(min_y);
    const double span_z = static_cast<double>(max_z) - static_cast<double>(min_z);
    const std::uint8_t axis =
        (span_x >= span_y && span_x >= span_z) ? 0U : (span_y >= span_z ? 1U : 2U);
    const std::uint32_t mid = begin + (end - begin) / 2U;
    auto axis_val = [axis](const KdPoint &p) {
        return axis == 0U ? p.x : (axis == 1U ? p.y : p.z);
    };
    std::nth_element(
        m_points.begin() + static_cast<std::ptrdiff_t>(begin),
        m_points.begin() + static_cast<std::ptrdiff_t>(mid),
        m_points.begin() + static_cast<std::ptrdiff_t>(end),
        [&](const KdPoint &a, const KdPoint &b) {
            const float va = axis_val(a);
            const float vb = axis_val(b);
            if (va != vb) return va < vb;
            return a.index < b.index;
        });
    const float split_value = axis_val(m_points[mid]);
    const std::uint32_t left = buildNode(begin, mid);
    const std::uint32_t right = buildNode(mid, end);
    m_nodes[node_idx] = Node{split_value, left, right, axis};
    return node_idx;
}

bool ICPLocalizer::RefineKdTree::nearestWithin(
    float qx_f, float qy_f, float qz_f, double max_distance_sq,
    std::size_t *best_index, double *best_distance_sq) const
{
    if (m_nodes.empty() || !(max_distance_sq >= 0.0) ||
        !std::isfinite(qx_f) || !std::isfinite(qy_f) || !std::isfinite(qz_f)) {
        return false;
    }
    const double qx = static_cast<double>(qx_f);
    const double qy = static_cast<double>(qy_f);
    const double qz = static_cast<double>(qz_f);
    const double q[3] = {qx, qy, qz};

    double best_d2 = max_distance_sq;
    std::size_t best_idx = 0;
    bool found = false;

    struct Frame
    {
        std::uint32_t node;
        double min_d2;
    };
    Frame stack[64];
    int sp = 0;
    std::uint32_t curr = 0U;

    for (;;) {
        const Node &node = m_nodes[curr];
        if (node.axis == 3U) {
            for (std::uint32_t i = node.left_or_start; i < node.right_or_end; ++i) {
                const KdPoint &p = m_points[i];
                const double dx = static_cast<double>(p.x) - qx;
                const double dy = static_cast<double>(p.y) - qy;
                const double dz = static_cast<double>(p.z) - qz;
                const double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < best_d2 ||
                    (d2 == best_d2 &&
                     (!found || static_cast<std::size_t>(p.index) < best_idx))) {
                    best_d2 = d2;
                    best_idx = static_cast<std::size_t>(p.index);
                    found = true;
                }
            }
            bool has_next = false;
            while (sp > 0) {
                const Frame f = stack[--sp];
                if (f.min_d2 <= best_d2) {
                    curr = f.node;
                    has_next = true;
                    break;
                }
            }
            if (!has_next) {
                break;
            }
        } else {
            const double diff = q[node.axis] - static_cast<double>(node.split_value);
            const double plane_d2 = diff * diff;
            const std::uint32_t near_child =
                diff < 0.0 ? node.left_or_start : node.right_or_end;
            const std::uint32_t far_child =
                diff < 0.0 ? node.right_or_end : node.left_or_start;
            if (plane_d2 <= best_d2) {
                stack[sp++] = Frame{far_child, plane_d2};
            }
            curr = near_child;
        }
    }
    if (!found) {
        return false;
    }
    *best_index = best_idx;
    *best_distance_sq = best_d2;
    return true;
}

namespace {

struct CorrespondenceMatch
{
    std::size_t source_index = 0;
    std::size_t target_index = 0;
    Eigen::Vector3f query = Eigen::Vector3f::Zero();
};

struct CorrespondenceEval
{
    std::vector<CorrespondenceMatch> matches;
    int evaluated_points = 0;
    int inliers = -1;
    double squared_error = 0.0;
    double fitness = -1.0;
    bool converged = false;
};

struct FixedTransformDiagnostics
{
    double fitness = -1.0;
    int inliers = -1;
    int evaluated_points = 0;
    double position_covariance_trace = -1.0;
};

void evaluateCorrespondences(
    const CloudType &source,
    const CloudType &target,
    const ICPLocalizer::RefineKdTree &tree,
    const Eigen::Matrix4f &source_to_target,
    double max_correspondence_distance_m,
    const Eigen::Vector3f &target_min_bound,
    const Eigen::Vector3f &target_max_bound,
    CorrespondenceEval &out)
{
    out.matches.clear();
    out.evaluated_points = 0;
    out.inliers = -1;
    out.squared_error = 0.0;
    out.fitness = -1.0;
    out.converged = false;
    if (source.empty() || target.empty() || tree.empty() ||
        !source_to_target.allFinite() || !(max_correspondence_distance_m > 0.0) ||
        !target_min_bound.allFinite() || !target_max_bound.allFinite()) {
        return;
    }

    const double max_distance_sq =
        max_correspondence_distance_m * max_correspondence_distance_m;
    const Eigen::Vector3f support_margin =
        Eigen::Vector3f::Constant(static_cast<float>(max_correspondence_distance_m));
    const Eigen::Vector3f support_min = target_min_bound - support_margin;
    const Eigen::Vector3f support_max = target_max_bound + support_margin;
    const Eigen::Matrix3f rot = source_to_target.block<3, 3>(0, 0);
    const Eigen::Vector3f trans = source_to_target.block<3, 1>(0, 3);

    out.matches.reserve(source.size());
    double squared_error = 0.0;
    int evaluated_points = 0;
    int inliers = 0;

    for (std::size_t src_idx = 0; src_idx < source.size(); ++src_idx) {
        const PointType &source_point = source.points[src_idx];
        if (!pcl::isFinite(source_point)) {
            continue;
        }
        const Eigen::Vector3f transformed =
            rot * Eigen::Vector3f(source_point.x, source_point.y, source_point.z) + trans;
        if (!transformed.allFinite()) {
            continue;
        }
        if ((transformed.array() < support_min.array()).any() ||
            (transformed.array() > support_max.array()).any()) {
            continue;
        }
        ++evaluated_points;
        std::size_t target_idx = 0;
        double distance_sq = 0.0;
        if (!tree.nearestWithin(transformed.x(), transformed.y(), transformed.z(),
                                max_distance_sq, &target_idx, &distance_sq) ||
            !std::isfinite(distance_sq)) {
            continue;
        }
        out.matches.push_back(CorrespondenceMatch{src_idx, target_idx, transformed});
        squared_error += distance_sq;
        ++inliers;
    }

    out.evaluated_points = evaluated_points;
    out.inliers = inliers;
    out.squared_error = squared_error;
    if (inliers > 0) {
        out.fitness = squared_error / static_cast<double>(inliers);
    }
    out.converged =
        evaluated_points >= static_cast<int>(kMinGicpPoints) &&
        inliers >= static_cast<int>(kMinGicpPoints) &&
        std::isfinite(out.fitness) && out.fitness >= 0.0;
}

double computeFixedTransformCovariance(const CorrespondenceEval &eval)
{
    if (eval.inliers < 6) {
        return -1.0;
    }
    Eigen::Matrix<double, 6, 6> hessian =
        Eigen::Matrix<double, 6, 6>::Zero();
    for (const CorrespondenceMatch &m : eval.matches) {
        const Eigen::Vector3d point(
            static_cast<double>(m.query.x()),
            static_cast<double>(m.query.y()),
            static_cast<double>(m.query.z()));
        Eigen::Matrix<double, 3, 6> jacobian;
        jacobian.block<3, 3>(0, 0) = -skew(point);
        jacobian.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
        hessian.noalias() += jacobian.transpose() * jacobian;
    }
    if (!hessian.allFinite()) {
        return -1.0;
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(hessian);
    if (solver.info() != Eigen::Success) {
        return -1.0;
    }
    const auto eigenvalues = solver.eigenvalues();
    const double min_eigenvalue = eigenvalues.minCoeff();
    const double max_eigenvalue = eigenvalues.maxCoeff();
    if (!std::isfinite(min_eigenvalue) || !std::isfinite(max_eigenvalue) ||
        max_eigenvalue <= 0.0 || min_eigenvalue / max_eigenvalue < 1e-9) {
        return -1.0;
    }
    const double degrees_of_freedom = std::max(1, 3 * eval.inliers - 6);
    const double residual_variance =
        std::max(1e-6, eval.squared_error / degrees_of_freedom);
    const Eigen::Matrix<double, 6, 6> inverse_hessian =
        solver.eigenvectors() * eigenvalues.cwiseInverse().asDiagonal() *
        solver.eigenvectors().transpose();
    const double trace =
        (residual_variance * inverse_hessian).block<3, 3>(3, 3).trace();
    return (std::isfinite(trace) && trace >= 0.0) ? trace : -1.0;
}

FixedTransformDiagnostics evaluateFixedTransform(
    const CloudType::ConstPtr &source,
    const CloudType::ConstPtr &target,
    const ICPLocalizer::RefineKdTree &tree,
    const Eigen::Matrix4f &source_to_target,
    double max_correspondence_distance_m,
    const Eigen::Vector3f &target_min_bound,
    const Eigen::Vector3f &target_max_bound)
{
    FixedTransformDiagnostics diagnostics;
    if (!source || !target) {
        return diagnostics;
    }
    CorrespondenceEval eval;
    evaluateCorrespondences(
        *source, *target, tree, source_to_target, max_correspondence_distance_m,
        target_min_bound, target_max_bound, eval);
    diagnostics.evaluated_points = eval.evaluated_points;
    diagnostics.inliers = eval.inliers;
    diagnostics.fitness = eval.fitness;
    if (eval.inliers > 0) {
        diagnostics.position_covariance_trace = computeFixedTransformCovariance(eval);
    }
    return diagnostics;
}

}  // namespace

ICPLocalizer::ICPLocalizer(const ICPConfig &config) : m_config(config)
{
    m_refine_inp.reset(new CloudType);
    m_refine_tgt.reset(new CloudType);
    m_rough_inp.reset(new CloudType);
    m_rough_tgt.reset(new CloudType);

#ifdef LINGTU_ENABLE_SMALL_GICP
    m_rough_icp.setRegistrationType("GICP");
    m_refine_icp.setRegistrationType("GICP");
    m_rough_icp.setNumThreads(std::max(1, m_config.num_threads));
    m_refine_icp.setNumThreads(std::max(1, m_config.num_threads));
#endif
}
bool ICPLocalizer::loadMap(const std::string &path)
{
    if (!std::filesystem::exists(path))
    {
        std::cerr << "Map file not found: " << path << std::endl;
        return false;
    }
    pcl::PCDReader reader;
    CloudType::Ptr cloud(new CloudType);
    if (reader.read(path, *cloud) < 0) {
        return false;
    }
    return setMap(cloud);
}

bool ICPLocalizer::setMap(const CloudType::Ptr &cloud)
{
    if (!cloud) return false;
    return setMap(cloud->size(), [&cloud](std::size_t i) { return cloud->points[i]; });
}

bool ICPLocalizer::setMap(
    std::size_t count, const std::function<PointType(std::size_t)> &point_at)
{
    CloudType::Ptr refine_target = mapTarget(count, point_at, m_config.refine_map_resolution);
    CloudType::Ptr rough_target = mapTarget(count, point_at, m_config.rough_map_resolution);

    if (rough_target->size() < kMinGicpPoints ||
        refine_target->size() < kMinGicpPoints) {
        return false;
    }
    PointType min_point;
    PointType max_point;
    pcl::getMinMax3D(*refine_target, min_point, max_point);
    const Eigen::Vector3f refine_min_bound =
        Eigen::Vector3f(min_point.x, min_point.y, min_point.z);
    const Eigen::Vector3f refine_max_bound =
        Eigen::Vector3f(max_point.x, max_point.y, max_point.z);
    const bool refine_bounds_valid =
        refine_min_bound.allFinite() && refine_max_bound.allFinite() &&
        (refine_min_bound.array() <= refine_max_bound.array()).all();
    if (!refine_bounds_valid) {
        return false;
    }

    // RegistrationPCL caches search structures by shared_ptr identity. Publish
    // immutable snapshots so a changed map cannot reuse an index built for the
    // previous point count.
    m_refine_tgt = std::move(refine_target);
    m_rough_tgt = std::move(rough_target);
    m_refine_min_bound = refine_min_bound;
    m_refine_max_bound = refine_max_bound;
    m_refine_bounds_valid = true;

    // Build the target search structures once when the map changes. Rebuilding
    // them for every alignment adds avoidable O(N log N) work to the hot path.
    m_rough_icp.setMaximumIterations(m_config.rough_max_iteration);
    m_rough_icp.setInputTarget(m_rough_tgt);
    m_refine_icp.setMaximumIterations(m_config.refine_max_iteration);
    m_refine_icp.setInputTarget(m_refine_tgt);
    m_refine_tree.build(*m_refine_tgt);
    return true;
}
void ICPLocalizer::setInput(const CloudType::Ptr &cloud)
{
    const CloudType::Ptr finite = finiteCloud(cloud);
    CloudType::Ptr refine_input(new CloudType);
    CloudType::Ptr rough_input(new CloudType);
    if (m_config.refine_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.refine_scan_resolution, m_config.refine_scan_resolution, m_config.refine_scan_resolution);
        m_voxel_filter.setInputCloud(finite);
        m_voxel_filter.filter(*refine_input);
    }
    else
    {
        pcl::copyPointCloud(*finite, *refine_input);
    }

    if (m_config.rough_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.rough_scan_resolution, m_config.rough_scan_resolution, m_config.rough_scan_resolution);
        m_voxel_filter.setInputCloud(finite);
        m_voxel_filter.filter(*rough_input);
    }
    else
    {
        pcl::copyPointCloud(*finite, *rough_input);
    }

    // RegistrationPCL skips rebuilding source search structures when the
    // shared_ptr is unchanged. Replacing snapshots prevents stale indices when
    // filtering changes the point count between scans.
    m_refine_inp = std::move(refine_input);
    m_rough_inp = std::move(rough_input);
}

bool ICPLocalizer::align(M4F &guess)
{
    CloudType::Ptr rough_aligned_cloud(new CloudType);
    CloudType::Ptr refine_aligned_cloud(new CloudType);
    m_last_evaluated_points = 0;
    if (!guess.allFinite() ||
        !m_refine_bounds_valid ||
        m_refine_tgt->size() < kMinGicpPoints ||
        m_rough_tgt->size() < kMinGicpPoints ||
        m_refine_inp->size() < kMinGicpPoints ||
        m_rough_inp->size() < kMinGicpPoints) {
        m_last_fitness_score = -1.0;
        m_last_iterations = -1;
        m_last_inliers = -1;
        m_last_converged = false;
        m_last_pos_cov_trace = -1.0;
        return false;
    }
    try {
        // setInputTarget + setMaximumIterations were done in loadMap()
        // (KD-tree already cached).
        m_rough_icp.setInputSource(m_rough_inp);
        m_rough_icp.align(*rough_aligned_cloud, guess);
        const M4F rough_transform = m_rough_icp.getFinalTransformation();
        const double rough_fitness = m_rough_icp.getFitnessScore();
        // The coarse stage only seeds refinement; final convergence is checked below.
        if (!rough_transform.allFinite() ||
            !std::isfinite(rough_fitness) ||
            rough_fitness > m_config.rough_score_thresh) {
            m_last_fitness_score = m_rough_icp.getFitnessScore();
            m_last_iterations = -1;
            m_last_inliers = -1;
            m_last_converged = false;
            m_last_pos_cov_trace = -1.0;
            return false;
        }
        m_refine_icp.setInputSource(m_refine_inp);
        m_refine_icp.align(*refine_aligned_cloud, rough_transform);
        const double backend_fitness = m_refine_icp.getFitnessScore();
        m_last_fitness_score = backend_fitness;
        m_last_iterations = -1;
        m_last_inliers = -1;
        m_last_converged = m_refine_icp.hasConverged();
        m_last_pos_cov_trace = -1.0;
        const M4F refine_transform = m_refine_icp.getFinalTransformation();
        if (!m_last_converged || !refine_transform.allFinite() ||
            !std::isfinite(backend_fitness)) {
            return false;
        }
        const double correspondence_distance = std::max(
            0.15,
            3.0 * std::max(
                m_config.refine_scan_resolution,
                m_config.refine_map_resolution));
#ifdef LINGTU_ENABLE_SMALL_GICP
        const auto &detail = m_refine_icp.getRegistrationResult();
        m_last_iterations = static_cast<int>(detail.iterations);
        m_last_inliers = static_cast<int>(detail.num_inliers);
        m_last_converged = detail.converged;
        m_last_pos_cov_trace = positionCovarianceTrace(detail.H);
#else
        const PclRegistrationDiagnostics diagnostics = computePclDiagnostics(
            m_refine_inp,
            m_refine_tgt,
            refine_transform,
            correspondence_distance);
        m_last_inliers = diagnostics.inliers;
        m_last_pos_cov_trace = diagnostics.position_covariance_trace;
#endif
        const FixedTransformDiagnostics support_diagnostics =
            evaluateFixedTransform(
                m_refine_inp,
                m_refine_tgt,
                m_refine_tree,
                refine_transform,
                correspondence_distance,
                m_refine_min_bound,
                m_refine_max_bound);
        m_last_evaluated_points = support_diagnostics.evaluated_points;
        m_last_inliers = support_diagnostics.inliers;
        m_last_fitness_score = support_diagnostics.fitness;
        if (m_last_pos_cov_trace < 0.0) {
            m_last_pos_cov_trace =
                support_diagnostics.position_covariance_trace;
        }

        if (!m_last_converged ||
            m_last_evaluated_points < static_cast<int>(kMinGicpPoints) ||
            m_last_inliers < static_cast<int>(kMinGicpPoints) ||
            !std::isfinite(m_last_fitness_score) ||
            m_last_fitness_score < 0.0 ||
            m_last_fitness_score > m_config.refine_score_thresh) {
            return false;
        }
        guess = refine_transform;
        return true;
    } catch (const std::exception &e) {
        std::cerr << "[ICPLocalizer] align exception: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "[ICPLocalizer] align unknown exception" << std::endl;
    }
    m_last_fitness_score = -1.0;
    m_last_iterations = -1;
    m_last_inliers = -1;
    m_last_converged = false;
    m_last_pos_cov_trace = -1.0;
    m_last_evaluated_points = 0;
    return false;
}

bool ICPLocalizer::evaluate(
    const M4F &transform,
    double max_correspondence_distance_m)
{
    m_last_evaluated_points = 0;
    if (!m_refine_bounds_valid) {
        m_last_fitness_score = -1.0;
        m_last_iterations = 0;
        m_last_inliers = -1;
        m_last_pos_cov_trace = -1.0;
        m_last_converged = false;
        return false;
    }
    const FixedTransformDiagnostics diagnostics = evaluateFixedTransform(
        m_refine_inp,
        m_refine_tgt,
        m_refine_tree,
        transform,
        max_correspondence_distance_m,
        m_refine_min_bound,
        m_refine_max_bound);
    m_last_evaluated_points = diagnostics.evaluated_points;
    m_last_fitness_score = diagnostics.fitness;
    m_last_iterations = 0;
    m_last_inliers = diagnostics.inliers;
    m_last_pos_cov_trace = diagnostics.position_covariance_trace;
    m_last_converged =
        m_last_evaluated_points >= static_cast<int>(kMinGicpPoints) &&
        diagnostics.inliers >= static_cast<int>(kMinGicpPoints) &&
        std::isfinite(diagnostics.fitness) && diagnostics.fitness >= 0.0;
    return m_last_converged;
}

ICPLocalizer::PlanarAlignResult ICPLocalizer::alignPlanarConst(
    const M4F &guess,
    double max_correspondence_distance_m,
    int max_iterations,
    double max_xy_m,
    double max_z_m,
    double max_yaw_rad,
    bool compute_covariance) const
{
    PlanarAlignResult out;
    out.transform = guess;
    if (!guess.allFinite() || !(max_correspondence_distance_m > 0.0) ||
        max_iterations <= 0 || max_xy_m < 0.0 || max_z_m < 0.0 ||
        max_yaw_rad < 0.0 || !m_refine_bounds_valid ||
        !m_refine_inp || !m_refine_tgt ||
        m_refine_inp->size() < kMinGicpPoints ||
        m_refine_tgt->size() < kMinGicpPoints) {
        return out;
    }

    const CloudType &source = *m_refine_inp;
    const CloudType &target = *m_refine_tgt;
    CorrespondenceEval seed_eval;
    evaluateCorrespondences(
        source, target, m_refine_tree, guess, max_correspondence_distance_m,
        m_refine_min_bound, m_refine_max_bound, seed_eval);
    if (!seed_eval.converged) {
        out.evaluated_points = seed_eval.evaluated_points;
        out.inliers = seed_eval.inliers;
        out.fitness_score = seed_eval.fitness;
        out.iterations = 0;
        out.converged = false;
        if (compute_covariance && seed_eval.inliers > 0) {
            out.pos_cov_trace = computeFixedTransformCovariance(seed_eval);
        }
        return out;
    }

    const M4F seed = guess;
    M4F best = seed;
    int completed_iterations = 0;
    const double max_distance_sq =
        max_correspondence_distance_m * max_correspondence_distance_m;
    // Use the same capped residual as seed candidate selection. Inlier-only
    // MSE can rise when a better pose brings previously unmatched points into
    // correspondence; treating that as a regression traps the search early.
    const auto capped_error = [&](const CorrespondenceEval &eval) {
        const double overlap = static_cast<double>(eval.inliers) /
            static_cast<double>(eval.evaluated_points);
        return overlap * eval.fitness + (1.0 - overlap) * max_distance_sq;
    };

    // Carry forward correspondences across candidate evaluation and the next
    // Gauss-Newton step so each pose is queried against the KD-tree once.
    CorrespondenceEval current_eval = seed_eval;
    CorrespondenceEval candidate_eval;
    double best_error = capped_error(current_eval);
    const double huber_threshold =
        std::max(0.02, 0.5 * max_correspondence_distance_m);

    M4F current = seed;
    for (int iteration = 0; iteration < max_iterations; ++iteration) {
        Eigen::Matrix4d hessian = Eigen::Matrix4d::Zero();
        Eigen::Vector4d gradient = Eigen::Vector4d::Zero();
        double weighted_squared_error = 0.0;
        const int inliers = static_cast<int>(current_eval.matches.size());
        const Eigen::Matrix3f current_rot = current.block<3, 3>(0, 0);

        for (const CorrespondenceMatch &m : current_eval.matches) {
            const PointType &source_point = source.points[m.source_index];
            const PointType &match = target.points[m.target_index];
            const Eigen::Vector3d residual(
                static_cast<double>(match.x - m.query.x()),
                static_cast<double>(match.y - m.query.y()),
                static_cast<double>(match.z - m.query.z()));
            const double residual_norm = residual.norm();
            const double weight = residual_norm > huber_threshold
                ? huber_threshold / residual_norm
                : 1.0;
            const Eigen::Vector3f rotated =
                current_rot * Eigen::Vector3f(source_point.x, source_point.y, source_point.z);
            Eigen::Matrix<double, 3, 4> jacobian;
            jacobian << -static_cast<double>(rotated.y()), 1.0, 0.0, 0.0,
                         static_cast<double>(rotated.x()), 0.0, 1.0, 0.0,
                         0.0, 0.0, 0.0, 1.0;
            hessian.noalias() += weight * jacobian.transpose() * jacobian;
            gradient.noalias() += weight * jacobian.transpose() * residual;
            weighted_squared_error += weight * residual.squaredNorm();
        }

        if (inliers < static_cast<int>(kMinGicpPoints) ||
            !hessian.allFinite() || !gradient.allFinite()) {
            break;
        }
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(hessian);
        if (solver.info() != Eigen::Success) {
            break;
        }
        const auto eigenvalues = solver.eigenvalues();
        const double min_eigenvalue = eigenvalues.minCoeff();
        const double max_eigenvalue = eigenvalues.maxCoeff();
        if (!std::isfinite(min_eigenvalue) || !std::isfinite(max_eigenvalue) ||
            min_eigenvalue <= 0.0 || max_eigenvalue <= 0.0 ||
            min_eigenvalue / max_eigenvalue < 1e-9) {
            break;
        }
        const Eigen::Matrix3d translation_hessian =
            hessian.block<3, 3>(1, 1);
        const Eigen::LDLT<Eigen::Matrix3d> translation_ldlt(translation_hessian);
        if (translation_ldlt.info() != Eigen::Success) {
            break;
        }
        const Eigen::Vector3d yaw_translation = hessian.block<1, 3>(0, 1).transpose();
        const double yaw_information = hessian(0, 0) -
            yaw_translation.dot(translation_ldlt.solve(yaw_translation));
        const double residual_variance = weighted_squared_error /
            static_cast<double>(std::max(1, 3 * inliers - 4));
        const double yaw_variance = yaw_information > 0.0
            ? residual_variance / yaw_information
            : std::numeric_limits<double>::infinity();
        constexpr double kMaxYawStddevRad = 0.017453292519943295;
        if (!std::isfinite(yaw_variance) || yaw_variance < 0.0 ||
            std::sqrt(yaw_variance) > kMaxYawStddevRad) {
            break;
        }

        Eigen::Vector4d delta = solver.eigenvectors() *
            eigenvalues.cwiseInverse().asDiagonal() *
            solver.eigenvectors().transpose() * gradient;
        if (!delta.allFinite()) {
            break;
        }
        delta[0] = std::clamp(delta[0], -0.5 * max_yaw_rad, 0.5 * max_yaw_rad);
        Eigen::Vector2d translation_xy = delta.segment<2>(1);
        const double per_iteration_xy = 0.5 * max_xy_m;
        if (translation_xy.norm() > per_iteration_xy && translation_xy.norm() > 0.0) {
            translation_xy *= per_iteration_xy / translation_xy.norm();
            delta.segment<2>(1) = translation_xy;
        }
        delta[3] = std::clamp(delta[3], -0.5 * max_z_m, 0.5 * max_z_m);

        const float c = static_cast<float>(std::cos(delta[0]));
        const float s = static_cast<float>(std::sin(delta[0]));
        Eigen::Matrix3f yaw_increment = Eigen::Matrix3f::Identity();
        yaw_increment(0, 0) = c;
        yaw_increment(0, 1) = -s;
        yaw_increment(1, 0) = s;
        yaw_increment(1, 1) = c;
        M4F candidate = current;
        candidate.block<3, 3>(0, 0) =
            yaw_increment * current.block<3, 3>(0, 0);
        candidate(0, 3) += static_cast<float>(delta[1]);
        candidate(1, 3) += static_cast<float>(delta[2]);
        candidate(2, 3) += static_cast<float>(delta[3]);
        const Eigen::Vector3d total_translation =
            (candidate.block<3, 1>(0, 3) - seed.block<3, 1>(0, 3)).cast<double>();
        const Eigen::Matrix3f correction_rotation =
            candidate.block<3, 3>(0, 0) * seed.block<3, 3>(0, 0).transpose();
        const double correction_yaw = std::abs(std::atan2(
            static_cast<double>(correction_rotation(1, 0)),
            static_cast<double>(correction_rotation(0, 0))));
        if (!candidate.allFinite() || total_translation.head<2>().norm() > max_xy_m ||
            std::abs(total_translation.z()) > max_z_m || correction_yaw > max_yaw_rad) {
            break;
        }
        evaluateCorrespondences(
            source, target, m_refine_tree, candidate, max_correspondence_distance_m,
            m_refine_min_bound, m_refine_max_bound, candidate_eval);
        if (!candidate_eval.converged) {
            break;
        }
        ++completed_iterations;
        const double candidate_error = capped_error(candidate_eval);
        if (candidate_error <= best_error) {
            best = candidate;
            best_error = candidate_error;
            current = candidate;
            std::swap(current_eval, candidate_eval);
        } else {
            break;
        }
        if (std::abs(delta[0]) < 1e-5 && delta.tail<3>().norm() < 1e-4) {
            break;
        }
    }

    bool snapped_to_seed = false;
    const Eigen::Vector3d best_translation =
        (best.block<3, 1>(0, 3) - seed.block<3, 1>(0, 3)).cast<double>();
    const Eigen::Matrix3f best_rotation =
        best.block<3, 3>(0, 0) * seed.block<3, 3>(0, 0).transpose();
    const double best_yaw = std::abs(std::atan2(
        static_cast<double>(best_rotation(1, 0)),
        static_cast<double>(best_rotation(0, 0))));
    if (best_translation.head<2>().norm() < 0.002 &&
        std::abs(best_translation.z()) < 0.002 &&
        best_yaw < 0.00034906585039886593) {
        best = seed;
        snapped_to_seed = true;
    }

    const CorrespondenceEval &final_eval = snapped_to_seed ? seed_eval : current_eval;
    out.ok = final_eval.converged;
    out.transform = best;
    out.evaluated_points = final_eval.evaluated_points;
    out.inliers = final_eval.inliers;
    out.fitness_score = final_eval.fitness;
    out.iterations = completed_iterations;
    out.converged = final_eval.converged;
    out.pos_cov_trace = compute_covariance
        ? computeFixedTransformCovariance(final_eval)
        : -1.0;
    return out;
}

bool ICPLocalizer::alignPlanar(
    M4F &guess,
    double max_correspondence_distance_m,
    int max_iterations,
    double max_xy_m,
    double max_z_m,
    double max_yaw_rad)
{
    if (!guess.allFinite() || !(max_correspondence_distance_m > 0.0) ||
        max_iterations <= 0 || max_xy_m < 0.0 || max_z_m < 0.0 ||
        max_yaw_rad < 0.0 ||
        m_refine_inp->size() < kMinGicpPoints ||
        m_refine_tgt->size() < kMinGicpPoints) {
        return false;
    }
    const PlanarAlignResult res = alignPlanarConst(
        guess, max_correspondence_distance_m, max_iterations,
        max_xy_m, max_z_m, max_yaw_rad, true);
    m_last_evaluated_points = res.evaluated_points;
    m_last_fitness_score = res.fitness_score;
    m_last_iterations = res.iterations;
    m_last_inliers = res.inliers;
    m_last_pos_cov_trace = res.pos_cov_trace;
    m_last_converged = res.converged;
    if (!res.ok) {
        return false;
    }
    guess = res.transform;
    return true;
}
