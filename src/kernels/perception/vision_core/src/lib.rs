//! LingTu perception, tracking, BPU post-processing, and frontier compute kernels.

#![forbid(unsafe_code)]

pub mod bpu_postprocess;
pub mod byte_tracker;
#[cfg(feature = "extension-module")]
pub mod follow_py;
pub mod frontiers;
pub mod geometry;
pub mod goals;
pub mod image_ops;
pub mod projection;
pub mod scene_graph;
pub mod splat_io;
pub mod structural_mesh;
pub mod tracking;

#[cfg(feature = "extension-module")]
mod py_array;

/// Return the semantic version of `lingtu_vision_core`.
pub fn version() -> &'static str {
    env!("CARGO_PKG_VERSION")
}

#[cfg(feature = "extension-module")]
#[pyo3::pyfunction]
fn vision_core_version() -> &'static str {
    version()
}

#[cfg(feature = "extension-module")]
#[pyo3::pymodule]
fn lingtu_vision_core(m: &pyo3::Bound<'_, pyo3::types::PyModule>) -> pyo3::PyResult<()> {
    use pyo3::prelude::*;

    m.add_function(wrap_pyfunction!(vision_core_version, m)?)?;
    m.add_function(wrap_pyfunction!(geometry::pinhole_ray, m)?)?;
    m.add_function(wrap_pyfunction!(geometry::voxel_first_indices, m)?)?;
    m.add_function(wrap_pyfunction!(geometry::voxel_downsample_points, m)?)?;
    m.add_function(wrap_pyfunction!(geometry::match_box_3d, m)?)?;
    m.add_function(wrap_pyfunction!(geometry::match_box_objects, m)?)?;
    m.add_function(wrap_pyfunction!(projection::mask_to_pointcloud, m)?)?;
    m.add_function(wrap_pyfunction!(projection::bbox_depth_stats, m)?)?;
    m.add_function(wrap_pyfunction!(projection::bbox_depth_project, m)?)?;
    m.add_function(wrap_pyfunction!(projection::person_depth_sample, m)?)?;
    m.add_function(wrap_pyfunction!(byte_tracker::associate_boxes, m)?)?;
    m.add_function(wrap_pyfunction!(byte_tracker::byte_tracker_step, m)?)?;
    m.add_function(wrap_pyfunction!(bpu_postprocess::nms_by_class, m)?)?;
    m.add_function(wrap_pyfunction!(bpu_postprocess::decode_yoloe_detections, m)?)?;
    m.add_function(wrap_pyfunction!(bpu_postprocess::decode_dfl_heads, m)?)?;
    m.add_function(wrap_pyfunction!(bpu_postprocess::decode_proto_masks, m)?)?;
    m.add_function(wrap_pyfunction!(image_ops::laplacian_variance, m)?)?;
    m.add_function(wrap_pyfunction!(image_ops::letterbox_resize, m)?)?;
    m.add_function(wrap_pyfunction!(image_ops::letterbox_nv12, m)?)?;
    m.add_function(wrap_pyfunction!(image_ops::letterbox_bgr_to_nv12, m)?)?;
    m.add_function(wrap_pyfunction!(image_ops::letterbox_bgr_to_nchw_f32, m)?)?;
    m.add_function(wrap_pyfunction!(frontiers::extract_frontier_clusters, m)?)?;
    m.add_function(wrap_pyfunction!(frontiers::tsp_sort_order, m)?)?;
    m.add_function(wrap_pyfunction!(frontiers::score_frontiers_numeric, m)?)?;
    m.add_function(wrap_pyfunction!(goals::select_next_target_index, m)?)?;
    m.add_function(wrap_pyfunction!(tracking::geometric_similarity, m)?)?;
    m.add_function(wrap_pyfunction!(tracking::match_detections_3d, m)?)?;
    m.add_function(wrap_pyfunction!(scene_graph::dbscan_regions_3d, m)?)?;
    m.add_function(wrap_pyfunction!(scene_graph::compute_spatial_relations_3d, m)?)?;
    m.add_function(wrap_pyfunction!(scene_graph::compute_spatial_relations_objects, m)?)?;
    m.add_class::<scene_graph::PySpatialRelation>()?;
    m.add_function(wrap_pyfunction!(structural_mesh::build_structural_glb, m)?)?;
    m.add_function(wrap_pyfunction!(structural_mesh::build_structural_glb_from_pcd, m)?)?;
    m.add_function(wrap_pyfunction!(splat_io::ply_to_splat, m)?)?;
    m.add_function(wrap_pyfunction!(follow_py::wrap_angle, m)?)?;
    m.add_class::<follow_py::PyFollowGoalPolicy>()?;
    m.add_class::<follow_py::PyLostTargetSearch>()?;
    m.add_class::<follow_py::PyPersonTrackCounter>()?;
    m.add_class::<follow_py::PyOcSortByteTracker>()?;
    m.add_class::<follow_py::PyTriLockFollowEngine>()?;
    m.add_function(wrap_pyfunction!(follow_py::parse_person_review, m)?)?;
    m.add_function(wrap_pyfunction!(follow_py::candidate_depth_stats, m)?)?;
    m.add_function(wrap_pyfunction!(follow_py::encode_bgr_jpeg, m)?)?;
    m.add_function(wrap_pyfunction!(follow_py::decode_yolo_person, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn version_is_non_empty() {
        assert!(!version().is_empty());
    }
}
