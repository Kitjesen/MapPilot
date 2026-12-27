//! LingTu perception, tracking, BPU post-processing, and frontier compute kernels.

#![forbid(unsafe_code)]

pub mod appearance;
pub mod bpu_postprocess;
pub mod byte_tracker;
pub mod depth_grounding;
pub mod depth_noise;
#[cfg(feature = "extension-module")]
pub mod follow_py;
pub mod frontiers;
pub mod geometry;
pub mod goals;
pub mod image_ops;
pub mod online_grid;
pub mod patch_match;
pub mod projection;
pub mod rollout_4state;
pub mod scene_graph;
pub mod semantic_mem;
pub mod splat_io;
pub mod structural_mesh;
pub mod topdown_render;
pub mod tracking;
pub mod vector_search;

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
    m.add_function(wrap_pyfunction!(image_ops::extract_hue_proposals, m)?)?;
    m.add_function(wrap_pyfunction!(image_ops::merge_proposals, m)?)?;
    m.add_function(wrap_pyfunction!(image_ops::count_hues, m)?)?;
    m.add_function(wrap_pyfunction!(frontiers::extract_frontier_clusters, m)?)?;
    m.add_function(wrap_pyfunction!(frontiers::tsp_sort_order, m)?)?;
    m.add_function(wrap_pyfunction!(frontiers::score_frontiers_numeric, m)?)?;
    m.add_function(wrap_pyfunction!(goals::select_next_target_index, m)?)?;
    m.add_function(wrap_pyfunction!(tracking::geometric_similarity, m)?)?;
    m.add_function(wrap_pyfunction!(tracking::match_detections_3d, m)?)?;
    m.add_function(wrap_pyfunction!(scene_graph::dbscan_regions_3d, m)?)?;
    m.add_function(wrap_pyfunction!(scene_graph::compute_spatial_relations_3d, m)?)?;
    m.add_function(wrap_pyfunction!(scene_graph::compute_spatial_relations_objects, m)?)?;
    m.add_function(wrap_pyfunction!(scene_graph::extract_frame_relations_3d, m)?)?;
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
    m.add_function(wrap_pyfunction!(follow_py::preprocess_dino_crop, m)?)?;
    m.add_function(wrap_pyfunction!(depth_noise::apply_depth_degradation, m)?)?;
    m.add_function(wrap_pyfunction!(online_grid::online_grid_integrate, m)?)?;
    m.add_function(wrap_pyfunction!(online_grid::online_grid_update_semantic, m)?)?;
    m.add_function(wrap_pyfunction!(online_grid::online_grid_extract_frontiers, m)?)?;
    m.add_function(wrap_pyfunction!(online_grid::online_grid_plan_path, m)?)?;
    m.add_function(wrap_pyfunction!(online_grid::online_grid_render_map_bgr, m)?)?;
    m.add_function(wrap_pyfunction!(depth_grounding::depth_patch_p25, m)?)?;
    m.add_function(wrap_pyfunction!(depth_grounding::measure_surfaces, m)?)?;
    m.add_function(wrap_pyfunction!(depth_grounding::project_patch_world_points, m)?)?;
    m.add_function(wrap_pyfunction!(depth_grounding::project_visual_point_coords, m)?)?;
    m.add_function(wrap_pyfunction!(depth_grounding::project_bbox_target_coords, m)?)?;
    m.add_function(wrap_pyfunction!(depth_grounding::project_view_candidates, m)?)?;
    m.add_function(wrap_pyfunction!(depth_grounding::sample_surface_patches, m)?)?;
    m.add_function(wrap_pyfunction!(rollout_4state::sweep_rollouts_4state, m)?)?;
    m.add_function(wrap_pyfunction!(topdown_render::render_topdown_minimap, m)?)?;
    m.add_function(wrap_pyfunction!(topdown_render::render_semantic_topdown_map, m)?)?;
    m.add_function(wrap_pyfunction!(topdown_render::annotate_som_bgr, m)?)?;
    m.add_function(wrap_pyfunction!(topdown_render::render_frontier_collage, m)?)?;
    m.add_class::<semantic_mem::SceneMemoryCore>()?;
    m.add_function(wrap_pyfunction!(semantic_mem::match_landmark_2d, m)?)?;
    m.add_function(wrap_pyfunction!(semantic_mem::cluster_room_nodes, m)?)?;
    m.add_function(wrap_pyfunction!(semantic_mem::nearest_visited_node, m)?)?;
    m.add_function(wrap_pyfunction!(semantic_mem::visited_node_metrics, m)?)?;
    m.add_function(wrap_pyfunction!(vector_search::cosine_top_k, m)?)?;
    m.add_function(wrap_pyfunction!(vector_search::vector_query_top_k, m)?)?;
    m.add_function(wrap_pyfunction!(patch_match::patch_mnn_similarity, m)?)?;
    m.add_function(wrap_pyfunction!(patch_match::patch_mnn_batch, m)?)?;
    m.add_function(wrap_pyfunction!(patch_match::score_nbv_ring, m)?)?;
    m.add_function(wrap_pyfunction!(patch_match::score_frontiers_memory, m)?)?;
    m.add_function(wrap_pyfunction!(appearance::extract_crop_appearance, m)?)?;
    m.add_function(wrap_pyfunction!(appearance::extract_crop_appearances_batch, m)?)?;
    m.add_function(wrap_pyfunction!(appearance::extract_crop_features, m)?)?;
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
