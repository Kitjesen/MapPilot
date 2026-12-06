use std::collections::HashMap;

use crate::se3::{pose_xy_distance, wrap_angle, LtMapOptPoint, LtMapOptPose, TWO_PI};

use super::spatial::{voxel_key, VoxelKey};
use super::types::LtMapOptLoopOptions;

// ============================================================================
// Descriptors & Spatial Candidate Selection
// ============================================================================

#[derive(Clone, Default)]
pub(super) struct Descriptor {
    pub(super) angular_bins: usize,
    pub(super) features_per_angle: usize,
    pub(super) values: Vec<f64>,
}

#[derive(Clone, Copy)]
pub(super) struct YawHypothesis {
    pub(super) score: f64,
    pub(super) yaw_rad: f64,
    pub(super) shift: usize,
}

#[derive(Clone)]
pub(super) struct Candidate {
    pub(super) from_index: usize,
    pub(super) to_index: usize,
    pub(super) descriptor_score: f64,
    pub(super) descriptor_margin: f64,
    pub(super) descriptor_yaw_margin: f64,
    pub(super) yaw_hypotheses: Vec<YawHypothesis>,
}

pub struct SpatialQuery {
    pub to_index: usize,
    pub from_indices: Vec<usize>,
}

pub(super) fn submaps_overlap(first: usize, second: usize, options: &LtMapOptLoopOptions) -> bool {
    first.abs_diff(second) <= 2 * options.submap_half_window
}

pub(super) fn make_descriptor(cloud: &[LtMapOptPoint], options: &LtMapOptLoopOptions) -> Descriptor {
    let angular_bins = options.angular_bins.max(4);
    let radial_bins = options.radial_bins.max(2);
    let height_bins = options.height_bins.max(2);
    let features_per_angle = radial_bins + height_bins;
    let mut values = vec![0.0_f64; angular_bins * features_per_angle];

    let radius_limit = options.descriptor_max_radius_m.max(0.1);
    let height_span = (options.descriptor_max_z_m - options.descriptor_min_z_m).max(0.1);

    for &p in cloud {
        if !p.is_finite() {
            continue;
        }
        let px = p.x as f64;
        let py = p.y as f64;
        let pz = p.z as f64;
        let radius = px.hypot(py);
        if radius > radius_limit || pz < options.descriptor_min_z_m || pz > options.descriptor_max_z_m
        {
            continue;
        }
        let mut angle = py.atan2(px);
        if angle < 0.0 {
            angle += TWO_PI;
        }
        let angular = ((angle / TWO_PI * (angular_bins as f64)) as usize).min(angular_bins - 1);
        let radial = ((radius / radius_limit * (radial_bins as f64)) as usize).min(radial_bins - 1);
        let height = (((pz - options.descriptor_min_z_m) / height_span * (height_bins as f64))
            as usize)
            .min(height_bins - 1);
        let base = angular * features_per_angle;
        values[base + radial] += 1.0;
        values[base + radial_bins + height] += 1.0;
    }

    let norm = values.iter().map(|&v| v * v).sum::<f64>().sqrt();
    if norm > f64::EPSILON {
        for v in &mut values {
            *v /= norm;
        }
    }
    Descriptor {
        angular_bins,
        features_per_angle,
        values,
    }
}

pub(super) fn shifted_similarity(target: &Descriptor, source: &Descriptor, shift: usize) -> f64 {
    if target.angular_bins != source.angular_bins
        || target.features_per_angle != source.features_per_angle
        || target.values.len() != source.values.len()
    {
        return 0.0;
    }
    let bins = target.angular_bins;
    let fpa = target.features_per_angle;
    let shift_mod = shift % bins;
    let mut score = 0.0;
    for t_ang in 0..bins {
        let s_ang = (t_ang + bins - shift_mod) % bins;
        let t_base = t_ang * fpa;
        let s_base = s_ang * fpa;
        for f in 0..fpa {
            score += target.values[t_base + f] * source.values[s_base + f];
        }
    }
    score
}

pub(super) fn descriptor_yaw_hypotheses(
    target: &Descriptor,
    source: &Descriptor,
    requested: usize,
) -> (Vec<YawHypothesis>, f64) {
    let bins = target.angular_bins;
    if bins == 0 {
        return (Vec::new(), 0.0);
    }
    let mut scores = Vec::with_capacity(bins);
    for shift in 0..bins {
        scores.push(YawHypothesis {
            score: shifted_similarity(target, source, shift),
            yaw_rad: wrap_angle(TWO_PI * (shift as f64) / (bins as f64)),
            shift,
        });
    }
    scores.sort_by(|lhs, rhs| {
        if lhs.score != rhs.score {
            rhs.score.total_cmp(&lhs.score)
        } else {
            lhs.shift.cmp(&rhs.shift)
        }
    });

    let mut second = 0.0;
    for s in &scores[1..] {
        let d = ((s.shift + bins - scores[0].shift) % bins)
            .min((scores[0].shift + bins - s.shift) % bins);
        if d > 1 {
            second = s.score;
            break;
        }
    }
    let margin = scores[0].score - second;

    let limit = requested.max(1);
    let mut selected: Vec<YawHypothesis> = Vec::with_capacity(limit);
    for hyp in &scores {
        let separated = selected.iter().all(|ex| {
            let d = ((hyp.shift + bins - ex.shift) % bins)
                .min((ex.shift + bins - hyp.shift) % bins);
            d > 1
        });
        if separated {
            selected.push(*hyp);
            if selected.len() >= limit {
                break;
            }
        }
    }
    (selected, margin)
}

pub(super) fn cumulative_path(poses: &[LtMapOptPose]) -> Vec<f64> {
    let mut out = vec![0.0_f64; poses.len()];
    for i in 1..poses.len() {
        out[i] = out[i - 1] + pose_xy_distance(poses[i - 1], poses[i]);
    }
    out
}

pub fn collect_spatial_queries(
    poses: &[LtMapOptPose],
    options: &LtMapOptLoopOptions,
) -> Vec<SpatialQuery> {
    let mut queries = Vec::new();
    if poses.len() <= options.min_index_separation {
        return queries;
    }
    let path = cumulative_path(poses);
    let cell_size = options.candidate_xy_radius_m.max(0.1);
    let mut spatial: HashMap<VoxelKey, Vec<usize>> = HashMap::new();
    let mut next_history = 0usize;

    for (to_index, &current_pose) in poses.iter().enumerate() {
        while next_history + options.min_index_separation <= to_index {
            let p = poses[next_history];
            let key = voxel_key(p.x, p.y, 0.0, cell_size);
            spatial.entry(key).or_default().push(next_history);
            next_history += 1;
        }
        if spatial.is_empty() {
            continue;
        }
        let center = voxel_key(current_pose.x, current_pose.y, 0.0, cell_size);
        let mut history_buckets: Vec<&Vec<usize>> = Vec::with_capacity(9);
        for dx in -1..=1 {
            for dy in -1..=1 {
                let key = VoxelKey {
                    x: center.x + dx,
                    y: center.y + dy,
                    z: 0,
                };
                if let Some(bucket) = spatial.get(&key) {
                    if !bucket.is_empty() {
                        history_buckets.push(bucket);
                    }
                }
            }
        }
        let mut from_indices = Vec::new();
        let mut remaining_budget = options.max_spatial_candidates_per_anchor;
        for (bucket_idx, bucket) in history_buckets.iter().enumerate() {
            if remaining_budget == 0 {
                break;
            }
            let buckets_left = history_buckets.len() - bucket_idx;
            let bucket_budget = bucket
                .len()
                .min((remaining_budget + buckets_left - 1) / buckets_left);
            for sample in 0..bucket_budget {
                let sampled_offset = if bucket_budget == bucket.len() {
                    sample
                } else {
                    ((2 * sample + 1) * bucket.len()) / (2 * bucket_budget)
                };
                let from_index = bucket[sampled_offset.min(bucket.len() - 1)];
                if submaps_overlap(from_index, to_index, options)
                    || path[to_index] - path[from_index] < options.min_path_separation_m
                    || pose_xy_distance(poses[from_index], current_pose)
                        > options.candidate_xy_radius_m
                    || (poses[from_index].z - current_pose.z).abs() > options.candidate_max_abs_z_m
                {
                    continue;
                }
                from_indices.push(from_index);
            }
            remaining_budget -= bucket_budget;
        }
        if !from_indices.is_empty() {
            queries.push(SpatialQuery {
                to_index,
                from_indices,
            });
        }
    }
    queries
}

pub fn collect_needed_indices(
    queries: &[SpatialQuery],
    keyframe_count: usize,
    submap_half_window: usize,
) -> (Vec<usize>, Vec<usize>) {
    let mut anchor_mask = vec![0u8; keyframe_count];
    for q in queries {
        anchor_mask[q.to_index] = 1;
        for &from_index in &q.from_indices {
            anchor_mask[from_index] = 1;
        }
    }
    let needed_anchors: Vec<usize> = (0..keyframe_count).filter(|&i| anchor_mask[i] != 0).collect();
    let mut patch_mask = vec![0u8; keyframe_count];
    for &anchor in &needed_anchors {
        let begin = anchor.saturating_sub(submap_half_window);
        let end = (anchor + submap_half_window).min(keyframe_count - 1);
        for item in &mut patch_mask[begin..=end] {
            *item = 1;
        }
    }
    let needed_patches: Vec<usize> = (0..keyframe_count).filter(|&p| patch_mask[p] != 0).collect();
    (needed_anchors, needed_patches)
}

/// Deterministic work-stealing parallel helper over a mutable output slice using `std::thread::scope`.
pub(super) fn parallel_fill<T: Send, F: Fn(usize) -> T + Sync>(count: usize, f: F) -> Vec<T> {
    if count == 0 {
        return Vec::new();
    }
    let hw = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .clamp(1, 8);
    let workers = hw.min(count);
    if workers <= 1 {
        return (0..count).map(f).collect();
    }

    let mut slots: Vec<Option<T>> = (0..count).map(|_| None).collect();
    let chunk_size = (count + workers - 1) / workers;
    let f_ref = &f;
    std::thread::scope(|scope| {
        for (chunk_idx, chunk) in slots.chunks_mut(chunk_size).enumerate() {
            let base = chunk_idx * chunk_size;
            scope.spawn(move || {
                for (offset, slot) in chunk.iter_mut().enumerate() {
                    *slot = Some(f_ref(base + offset));
                }
            });
        }
    });
    slots.into_iter().map(|s| s.expect("slot filled")).collect()
}

pub(super) fn score_spatial_queries(
    queries: &[SpatialQuery],
    options: &LtMapOptLoopOptions,
    descriptors: &[Descriptor],
) -> Vec<Candidate> {
    let place_exclusion = (2 * options.submap_half_window).max(options.consensus_anchor_tolerance);
    let per_query = parallel_fill(queries.len(), |query_index| {
        let query = &queries[query_index];
        let mut current: Vec<Candidate> = Vec::with_capacity(query.from_indices.len());
        for &from_index in &query.from_indices {
            let (hypotheses, yaw_margin) = descriptor_yaw_hypotheses(
                &descriptors[from_index],
                &descriptors[query.to_index],
                options.yaw_hypotheses,
            );
            if hypotheses.is_empty()
                || hypotheses[0].score < options.descriptor_min_similarity
                || yaw_margin < options.descriptor_min_yaw_margin
            {
                continue;
            }
            current.push(Candidate {
                from_index,
                to_index: query.to_index,
                descriptor_score: hypotheses[0].score,
                descriptor_margin: 0.0,
                descriptor_yaw_margin: yaw_margin,
                yaw_hypotheses: hypotheses,
            });
        }
        if current.is_empty() {
            return Vec::new();
        }
        current.sort_by(|lhs, rhs| {
            if lhs.descriptor_score != rhs.descriptor_score {
                rhs.descriptor_score.total_cmp(&lhs.descriptor_score)
            } else {
                lhs.from_index.cmp(&rhs.from_index)
            }
        });
        let best_from = current[0].from_index;
        let mut second_place = 0.0;
        let mut has_second = false;
        for c in &current[1..] {
            if c.from_index.abs_diff(best_from) > place_exclusion {
                second_place = c.descriptor_score;
                has_second = true;
                break;
            }
        }
        let place_margin = current[0].descriptor_score - if has_second { second_place } else { 0.0 };
        if place_margin < options.descriptor_min_margin {
            return Vec::new();
        }
        let mut selected = Vec::new();
        for mut cand in current {
            if cand.from_index.abs_diff(best_from) > place_exclusion {
                continue;
            }
            cand.descriptor_margin = place_margin;
            selected.push(cand);
            if selected.len() >= options.max_candidates_per_anchor {
                break;
            }
        }
        selected
    });

    let mut candidates: Vec<Candidate> = per_query.into_iter().flatten().collect();
    candidates.sort_by(|lhs, rhs| {
        if lhs.descriptor_score != rhs.descriptor_score {
            rhs.descriptor_score.total_cmp(&lhs.descriptor_score)
        } else if lhs.descriptor_margin != rhs.descriptor_margin {
            rhs.descriptor_margin.total_cmp(&lhs.descriptor_margin)
        } else if lhs.to_index != rhs.to_index {
            lhs.to_index.cmp(&rhs.to_index)
        } else {
            lhs.from_index.cmp(&rhs.from_index)
        }
    });
    if candidates.len() > options.max_total_candidates {
        candidates.truncate(options.max_total_candidates);
    }
    candidates.sort_by(|lhs, rhs| {
        if lhs.to_index != rhs.to_index {
            lhs.to_index.cmp(&rhs.to_index)
        } else {
            lhs.from_index.cmp(&rhs.from_index)
        }
    });
    candidates
}
