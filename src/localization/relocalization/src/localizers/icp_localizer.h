#pragma once
#include "commons.h"
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>

#ifdef LINGTU_ENABLE_SMALL_GICP
#include <small_gicp/pcl/pcl_registration.hpp>
template <typename SourceT, typename TargetT>
using LingTuIcpBackend = small_gicp::RegistrationPCL<SourceT, TargetT>;
#else
#include <pcl/registration/gicp.h>
template <typename SourceT, typename TargetT>
using LingTuIcpBackend = pcl::GeneralizedIterativeClosestPoint<SourceT, TargetT>;
#endif

struct ICPConfig
{
    double refine_scan_resolution = 0.1;
    double refine_map_resolution = 0.1;
    double refine_score_thresh = 0.1;
    int refine_max_iteration = 10;

    double rough_scan_resolution = 0.25;
    double rough_map_resolution = 0.25;
    double rough_score_thresh = 0.2;
    int rough_max_iteration = 5;

    // Worker count for parallel ICP backends such as small_gicp. Input and map
    // clouds are published as immutable snapshots so backend search caches
    // always match the point count seen by these workers.
    int num_threads = 4;
};

class ICPLocalizer
{
public:
    ICPLocalizer(const ICPConfig &config);

    bool loadMap(const std::string &path);
    bool setMap(const CloudType::Ptr &cloud);
    // Read immutable compact storage without materializing a second full cloud.
    bool setMap(std::size_t count, const std::function<PointType(std::size_t)> &point_at);

    void setInput(const CloudType::Ptr &cloud);

    bool align(M4F &guess);
    // Locally refine x/y/z/yaw while preserving the seed's roll/pitch.
    // Corrections are applied in the target frame, so a gravity-aligned
    // map->odom transform cannot acquire 6-DoF tilt from scan matching.
    bool alignPlanar(M4F &guess, double max_correspondence_distance_m,
                     int max_iterations = 5,
                     double max_xy_m = 0.05,
                     double max_z_m = 0.03,
                     double max_yaw_rad = 0.008726646259971648);
    struct PlanarAlignResult
    {
        bool ok = false;
        M4F transform = M4F::Identity();
        double fitness_score = -1.0;
        int iterations = 0;
        int inliers = -1;
        int evaluated_points = 0;
        double pos_cov_trace = -1.0;
        bool converged = false;
    };
    // Thread-safe stateless planar refinement against the immutable map/input
    // snapshots; callers may evaluate independent seeds concurrently.
    PlanarAlignResult alignPlanarConst(
        const M4F &guess,
        double max_correspondence_distance_m,
        int max_iterations = 5,
        double max_xy_m = 0.05,
        double max_z_m = 0.03,
        double max_yaw_rad = 0.008726646259971648,
        bool compute_covariance = true) const;
    // Score a fixed source-to-target transform without allowing 6-DoF GICP
    // to move it. This is used to preserve a high-quality gravity-aligned
    // seed when unconstrained GICP would otherwise fall into a tilted local
    // minimum.
    bool evaluate(const M4F &transform, double max_correspondence_distance_m);
    ICPConfig &config() { return m_config; }
    CloudType::Ptr roughMap() { return m_rough_tgt; }
    CloudType::Ptr refineMap() { return m_refine_tgt; }

    /// Last ICP fitness score (lower = better alignment, 0 = perfect)
    double getLastFitnessScore() const { return m_last_fitness_score; }

    /// R4: three-axis health diagnostics from small_gicp. Together with
    /// fitness these give the multi-frame health gate (P3) the iter +
    /// covariance signals it was missing under PCL ICP. All values come
    /// from the *refine* stage's RegistrationResult — rough is a coarse
    /// pre-step whose iteration count is uninformative.
    int    getLastIterations()  const { return m_last_iterations; }
    bool   getLastConverged()   const { return m_last_converged; }
    int    getLastInliers()     const { return m_last_inliers; }
    const std::string &getBackendName() const { return m_backend_name; }

    /// Trace of the position covariance estimated from the registration
    /// Hessian. Larger = more uncertain
    /// translation. Returns -1 when no align() has succeeded yet.
    double getLastPosCovTrace() const { return m_last_pos_cov_trace; }
    int getLastInputPoints() const {
        return m_refine_inp ? static_cast<int>(m_refine_inp->size()) : 0;
    }
    int getLastEvaluatedPoints() const { return m_last_evaluated_points; }

    // Flat immutable 3D KD-tree for lock-free concurrent bounded-radius NN queries.
    class RefineKdTree
    {
    public:
        void build(const CloudType &cloud);
        bool empty() const { return m_nodes.empty(); }
        bool nearestWithin(float qx, float qy, float qz, double max_distance_sq,
                           std::size_t *best_index, double *best_distance_sq) const;

    private:
        struct KdPoint
        {
            float x = 0.0F;
            float y = 0.0F;
            float z = 0.0F;
            std::uint32_t index = 0;
        };
        struct Node
        {
            float split_value = 0.0F;
            std::uint32_t left_or_start = 0;
            std::uint32_t right_or_end = 0;
            std::uint8_t axis = 3;  // 0:x, 1:y, 2:z, 3:leaf
        };
        std::uint32_t buildNode(std::uint32_t begin, std::uint32_t end);
        std::vector<KdPoint> m_points;
        std::vector<Node> m_nodes;
    };

private:
    ICPConfig m_config;
    pcl::VoxelGrid<PointType> m_voxel_filter;
    RefineKdTree m_refine_tree;
    LingTuIcpBackend<PointType, PointType> m_refine_icp;
    LingTuIcpBackend<PointType, PointType> m_rough_icp;
    CloudType::Ptr m_refine_inp;
    CloudType::Ptr m_rough_inp;
    CloudType::Ptr m_refine_tgt;
    CloudType::Ptr m_rough_tgt;
    Eigen::Vector3f m_refine_min_bound{Eigen::Vector3f::Zero()};
    Eigen::Vector3f m_refine_max_bound{Eigen::Vector3f::Zero()};
    bool m_refine_bounds_valid{false};
    std::string m_pcd_path;
    std::string m_backend_name{
#ifdef LINGTU_ENABLE_SMALL_GICP
        "small_gicp"
#else
        "pcl_gicp"
#endif
    };
    double m_last_fitness_score{-1.0};   // -1 = not yet computed
    int    m_last_iterations{-1};
    int    m_last_inliers{-1};
    bool   m_last_converged{false};
    double m_last_pos_cov_trace{-1.0};   // -1 = not yet computed
    int    m_last_evaluated_points{0};
};
