//! LingTu perception, tracking, BPU post-processing, and frontier compute kernels.

#![forbid(unsafe_code)]

pub mod belief;
pub mod bpu_postprocess;
pub mod byte_tracker;
pub mod color_projector;
pub mod frontiers;
pub mod goals;
pub mod projection;
pub mod scene_graph;
pub mod semantic_labeler;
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
    m.add_function(wrap_pyfunction!(projection::mask_to_pointcloud, m)?)?;
    m.add_function(wrap_pyfunction!(projection::person_depth_sample, m)?)?;
    m.add_function(wrap_pyfunction!(color_projector::project_rgbd_frame, m)?)?;
    m.add_function(wrap_pyfunction!(color_projector::unpack_colored_cloud, m)?)?;
    m.add_function(wrap_pyfunction!(byte_tracker::associate_boxes, m)?)?;
    m.add_function(wrap_pyfunction!(bpu_postprocess::nms_by_class, m)?)?;
    m.add_function(wrap_pyfunction!(bpu_postprocess::decode_yoloe_detections, m)?)?;
    m.add_function(wrap_pyfunction!(bpu_postprocess::decode_dfl_heads, m)?)?;
    m.add_function(wrap_pyfunction!(bpu_postprocess::decode_proto_masks, m)?)?;
    m.add_function(wrap_pyfunction!(frontiers::extract_frontier_clusters, m)?)?;
    m.add_function(wrap_pyfunction!(frontiers::tsp_sort_order, m)?)?;
    m.add_function(wrap_pyfunction!(frontiers::score_frontiers_numeric, m)?)?;
    m.add_function(wrap_pyfunction!(goals::select_next_target_index, m)?)?;
    m.add_function(wrap_pyfunction!(belief::propagate_beliefs_step, m)?)?;
    m.add_function(wrap_pyfunction!(tracking::geometric_similarity, m)?)?;
    m.add_function(wrap_pyfunction!(tracking::match_detections_3d, m)?)?;
    m.add_function(wrap_pyfunction!(scene_graph::dbscan_regions_3d, m)?)?;
    m.add_function(wrap_pyfunction!(scene_graph::compute_spatial_relations_3d, m)?)?;
    m.add_function(wrap_pyfunction!(structural_mesh::build_structural_glb, m)?)?;
    m.add_function(wrap_pyfunction!(structural_mesh::build_structural_glb_from_pcd, m)?)?;
    m.add_function(wrap_pyfunction!(splat_io::ply_to_splat, m)?)?;
    m.add_function(wrap_pyfunction!(semantic_labeler::label_cloud_nearest, m)?)?;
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
