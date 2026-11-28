use std::slice;

use crate::{
    assembly, ffi_guard, set_last_error, unpack_cloud_slices, LtMapOptAssemblyConfig,
    LtMapOptAssemblyStats, LtMapOptEdge, LtMapOptPoint, LtMapOptPose, LT_MAP_OPT_ERR_CAPACITY,
    LT_MAP_OPT_ERR_INVALID_ARG, LT_MAP_OPT_ERR_NULL_PTR, LT_MAP_OPT_OK,
};

// ============================================================================
// 4. Point-Cloud Transform, Map Assembly & Constraint Merging
// ============================================================================

#[no_mangle]
/// # Safety
/// Transforms `point_count` points by `pose` into caller-owned `points_out` (capacity `out_cap`).
pub unsafe extern "C" fn lt_map_opt_transform_cloud(
    points_in: *const LtMapOptPoint,
    point_count: usize,
    pose: *const LtMapOptPose,
    points_out: *mut LtMapOptPoint,
    out_cap: usize,
) -> i32 {
    ffi_guard(|| {
        let Some(p) = pose.as_ref() else {
            set_last_error("null pose");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if (point_count > 0 && points_in.is_null()) || (out_cap > 0 && points_out.is_null()) {
            set_last_error("null buffer pointer in lt_map_opt_transform_cloud");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let src = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points_in, point_count)
        };
        let dst = if out_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(points_out, out_cap)
        };
        match assembly::transform_cloud_into(src, *p, dst) {
            Ok(_) => LT_MAP_OPT_OK,
            Err(msg) => {
                set_last_error(msg);
                LT_MAP_OPT_ERR_CAPACITY
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// Assembles pose-corrected submaps with voxel deduplication and dynamic/outlier pruning.
pub unsafe extern "C" fn lt_map_opt_assemble_submaps(
    all_points: *const LtMapOptPoint,
    total_points: usize,
    cloud_offsets: *const usize,
    poses: *const LtMapOptPose,
    submap_count: usize,
    config: *const LtMapOptAssemblyConfig,
    points_out: *mut LtMapOptPoint,
    out_cap: usize,
    stats_out: *mut LtMapOptAssemblyStats,
) -> i32 {
    ffi_guard(|| {
        if stats_out.is_null() {
            set_last_error("null stats_out");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        if (submap_count > 0 && poses.is_null()) || (out_cap > 0 && points_out.is_null()) {
            set_last_error("null pointer in lt_map_opt_assemble_submaps");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let cfg = config.as_ref().copied().unwrap_or_default();
        let clouds = match unpack_cloud_slices(all_points, total_points, cloud_offsets, submap_count)
        {
            Ok(v) => v,
            Err(msg) => {
                set_last_error(msg);
                return LT_MAP_OPT_ERR_INVALID_ARG;
            }
        };
        let pose_slice = if submap_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(poses, submap_count)
        };
        match assembly::assemble_submap_clouds(&clouds, pose_slice, &cfg) {
            Ok((assembled, stats)) => {
                *stats_out = stats;
                if assembled.len() > out_cap {
                    set_last_error("points_out capacity insufficient");
                    return LT_MAP_OPT_ERR_CAPACITY;
                }
                if !assembled.is_empty() {
                    slice::from_raw_parts_mut(points_out, assembled.len())
                        .copy_from_slice(&assembled);
                }
                LT_MAP_OPT_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_MAP_OPT_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// Merges sequential edges followed by loop edges stable-sorted by `(from_index, to_index)`.
pub unsafe extern "C" fn lt_map_opt_merge_constraints(
    sequential: *const LtMapOptEdge,
    sequential_count: usize,
    loops: *const LtMapOptEdge,
    loop_count: usize,
    merged_out: *mut LtMapOptEdge,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if out_count.is_null() {
            set_last_error("null out_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        *out_count = 0;
        let Some(total) = sequential_count.checked_add(loop_count) else {
            set_last_error("constraint count overflow");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        };
        if (sequential_count > 0 && sequential.is_null())
            || (loop_count > 0 && loops.is_null())
            || (out_cap > 0 && merged_out.is_null())
        {
            set_last_error("null pointer in lt_map_opt_merge_constraints");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        *out_count = total;
        if total > out_cap {
            set_last_error("merged_out capacity insufficient");
            return LT_MAP_OPT_ERR_CAPACITY;
        }
        let seq_slice = if sequential_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(sequential, sequential_count)
        };
        let loop_slice = if loop_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(loops, loop_count)
        };
        let merged = assembly::merge_pose_graph_constraints(seq_slice, loop_slice);
        if !merged.is_empty() {
            slice::from_raw_parts_mut(merged_out, merged.len()).copy_from_slice(&merged);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// Selects disconnected predecessor indices within `[to_index - max_gap ..= to_index - 2]`.
pub unsafe extern "C" fn lt_map_opt_select_sequential_bridges(
    pose_count: usize,
    edge_pairs: *const usize,
    edge_count: usize,
    to_index: usize,
    adjacent_ok: u8,
    max_gap_limit: usize,
    bridges_out: *mut usize,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if out_count.is_null() {
            set_last_error("null out_count");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        *out_count = 0;
        if (edge_count > 0 && edge_pairs.is_null()) || (out_cap > 0 && bridges_out.is_null()) {
            set_last_error("null pointer in lt_map_opt_select_sequential_bridges");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let Some(pair_len) = edge_count.checked_mul(2) else {
            set_last_error("edge_count * 2 overflow");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        };
        let raw_pairs = if pair_len == 0 {
            &[]
        } else {
            slice::from_raw_parts(edge_pairs, pair_len)
        };
        let mut pairs = Vec::with_capacity(edge_count);
        for chunk in raw_pairs.chunks_exact(2) {
            pairs.push((chunk[0], chunk[1]));
        }
        match assembly::select_sequential_bridges(
            pose_count,
            &pairs,
            to_index,
            adjacent_ok != 0,
            max_gap_limit,
        ) {
            Ok(bridges) => {
                *out_count = bridges.len();
                if bridges.len() > out_cap {
                    set_last_error("bridges_out capacity insufficient");
                    return LT_MAP_OPT_ERR_CAPACITY;
                }
                if !bridges.is_empty() {
                    slice::from_raw_parts_mut(bridges_out, bridges.len()).copy_from_slice(&bridges);
                }
                LT_MAP_OPT_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_MAP_OPT_ERR_INVALID_ARG
            }
        }
    })
}

