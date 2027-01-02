#![forbid(unsafe_code)]

//! Multi-frame vertical glass/mirror reflection ghost removal.
//!
//! Stage 1 discovers reflective vertical planes across keyframes using narrow
//! Fresnel specular peaks (or high-intensity mirror returns) paired with
//! behind-plane returns in the same `+/-2 deg` azimuth halo, followed by
//! deterministic Fresnel-gated 2D Radon proposal, halo-backed coplanar TLS
//! refinement, 3D verticality checking, segment splitting, merging, and local
//! wall-normal alignment validation.
//!
//! Stage 2 identifies kept behind-plane voxels whose rays cross a confirmed
//! plane, checks whether each voxel is also directly observed without crossing
//! that plane, and checks mirror-symmetric support on the sensor side. Only
//! connected components with high mirror symmetry and low direct visibility are
//! removed, preserving real rooms behind transparent glass (`label 6`) and the
//! glass/mirror planes themselves (`label 2/3`).

use std::cmp::Reverse;
use std::collections::{BinaryHeap, VecDeque};

use lingtu_map_io::common::{
    fast_floor_i64, fast_map_with_capacity, fast_set_with_capacity, FastHashMap, FastHashSet,
    LtMapPointXyz,
};
use lingtu_map_io::glass_barriers::{GlassBarrierKind, GlassBarrierRecord};
use crate::dufo::{LtMapDufoPointXyzi, LtMapDufoPose, PoseTransform};

const VOXEL_M: f64 = 0.15;
const MAX_CELL: i32 = 1_000_000;
const CELL_BIAS: i64 = 1 << 20;

const AZ_BINS: usize = 180;
const MAX_PEAK_BINS: usize = 4; // 8 deg at 2 deg/bin (narrow Fresnel spike, not diffuse wall)
const Z_BELOW_M: f64 = 0.15;
// Stay strictly below typical 2.4-2.8 m ceilings so ceiling tiles/lights never seed vertical planes.
const Z_ABOVE_M: f64 = 1.65;
const SPEC_MIN_R_M: f64 = 0.40;
const SPEC_MAX_R_M: f64 = 8.00;
const HALO_MAX_R_M: f64 = 20.0;
const BEHIND_GAP_M: f64 = 0.40;
const ABS_INTENSITY: f32 = 155.0;
const MIN_PROM_INT: f32 = 140.0;
const PROM_ADD: f32 = 85.0;
const PROM_MUL_INT: f32 = 2.2;
const MIN_FRAME_PTS: usize = 10;

const PLANE_INLIER_M: f64 = 0.08;
const SEED_INLIER_M: f64 = 0.04;
const SEED_SEG_GAP_M: f64 = 0.65;
// Fresnel specular reflection on vertical glass/mirrors occurs near normal incidence;
// requiring |dot(ray_xy, plane_normal)| >= cos(25 deg) rejects oblique clutter/skewed chords at birth.
const FRESNEL_INCIDENCE_COS: f64 = 0.906_307_787_036_649_9; // cos(25 deg)
const REFINE_INLIER_M: f64 = 0.05;
const REFINE_EXTEND_M: f64 = 0.90;
const REFINE_MAX_DRIFT_COS: f64 = 0.994_521_895_368_273_3; // cos(6 deg)
const MAX_NORMAL_Z: f64 = 0.15;
const MAX_PLANES: usize = 24;
const SEED_MIN_PTS: usize = 12;
const PLANE_MIN_PTS: usize = 20;
const PLANE_MIN_FRAMES: usize = 2;
const PLANE_MIN_LEN_M: f64 = 0.50;
const PLANE_MIN_ZSPAN_M: f64 = 0.10;
const SEG_GAP_M: f64 = 1.00;
const MERGE_COS: f64 = 0.996_194_698_091_745_5; // cos(5 deg)
const MERGE_OFF_M: f64 = 0.10;
const MERGE_SPAN_M: f64 = 0.20;

const RAY_T_MIN: f64 = 0.15;
const RAY_T_MAX: f64 = 0.96;
const HIT_PAD_M: f64 = 0.10;
const MIN_BEHIND_M: f64 = 0.25;
// Keeps sensor-side mirror lookup strictly off the glass/mirror plane itself.
const MIRROR_CLEAR_M: f64 = 0.14;
const CC_MIN_MATCH: usize = 8;
const CC_MIN_MATCH_RATIO: f64 = 0.45;
const CC_MAX_DIRECT_RATIO: f64 = 0.12;
const PLANE_PROTECT_M: f64 = 0.18;
const PLANE_PROTECT_PAD_M: f64 = 0.15;
const SAT_LOW_INTENSITY: f32 = 80.0;
const SPEC_DS_TRIGGER: usize = 6_000;
const SPEC_DS_VOXEL_M: f64 = 0.12;
const MAX_PLANE_ZSPAN_M: f64 = 3.5;
const MAX_SENSOR_SIDE_DIST_M: f64 = 12.0;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct VerticalGlassStats {
    pub evaluated: bool,
    pub skip_reason: String,
    pub frames: usize,
    pub planes_found: usize,
    pub candidates: u64,
    pub removed: u64,
    pub restored: u64,
    pub barrier_added: u64,
}

/// Confirmed vertical glass segment supplied by an online detector (e.g. RGB-D
/// `GlassBarrierTracker`) for cross-modal fusion into offline `SaveMap`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalGlassPlane {
    pub p0: [f64; 2],
    pub p1: [f64; 2],
    pub z_min: f64,
    pub z_max: f64,
    pub is_door: bool,
}

#[derive(Clone, Copy)]
struct SpecPt {
    x: f64,
    y: f64,
    z: f64,
    rx: f64,
    ry: f64,
    frame: usize,
}

#[derive(Clone, Copy, Debug)]
struct GlassPlane {
    nx: f64,
    ny: f64,
    d: f64,
    s_min: f64,
    s_max: f64,
    z_min: f64,
    z_max: f64,
    support: usize,
    from_lidar: bool,
    external_confirmed: bool,
    from_door_hint: bool,
}

impl GlassPlane {
    #[inline]
    fn sd(&self, x: f64, y: f64) -> f64 {
        self.nx * x + self.ny * y - self.d
    }

    #[inline]
    fn lat(&self, x: f64, y: f64) -> f64 {
        -self.ny * x + self.nx * y
    }

    #[inline]
    fn canon(mut self) -> Self {
        if self.nx < 0.0 || (self.nx == 0.0 && self.ny < 0.0) {
            self.nx = -self.nx;
            self.ny = -self.ny;
            self.d = -self.d;
            let (old_min, old_max) = (self.s_min, self.s_max);
            self.s_min = -old_max;
            self.s_max = -old_min;
        }
        self
    }

    /// Returns `Some((sensor_pos_side, s_hit))` if ray `o -> p` crosses this finite
    /// vertical plane strictly between `o` and `p` with `d_behind >= MIN_BEHIND_M`.
    #[inline]
    fn ray_crosses(&self, o: [f64; 3], p: [f64; 3]) -> Option<(bool, f64)> {
        let sd_o = self.sd(o[0], o[1]);
        let sd_p = self.sd(p[0], p[1]);
        if sd_o * sd_p >= 0.0 || sd_p.abs() < MIN_BEHIND_M || sd_p.abs() > MAX_SENSOR_SIDE_DIST_M {
            return None;
        }
        let t = sd_o / (sd_o - sd_p);
        if !(t > RAY_T_MIN && t < RAY_T_MAX) {
            return None;
        }
        let hx = o[0] + t * (p[0] - o[0]);
        let hy = o[1] + t * (p[1] - o[1]);
        let hz = o[2] + t * (p[2] - o[2]);
        let sh = self.lat(hx, hy);
        if sh >= self.s_min - HIT_PAD_M
            && sh <= self.s_max + HIT_PAD_M
            && hz >= self.z_min - HIT_PAD_M
            && hz <= self.z_max + HIT_PAD_M
        {
            Some((sd_o > 0.0, sh))
        } else {
            None
        }
    }
}

struct FrameScan {
    halo_max: [f32; AZ_BINS],
    z_lo: f64,
    specs: Vec<SpecPt>,
}

struct CandVox {
    sum: [f64; 3],
    count: u32,
    side_mask: u8,
    direct: bool,
    pts: Vec<usize>,
}

#[inline(always)]
fn fast_round_i64(x: f64) -> i64 {
    (if x >= 0.0 { x + 0.5 } else { x - 0.5 }) as i64
}

#[inline(always)]
fn quant_cell(v: f64, step: f64) -> Option<i32> {
    if !v.is_finite() {
        return None;
    }
    let q = v / step;
    if q.abs() > MAX_CELL as f64 {
        return None;
    }
    Some(fast_floor_i64(q) as i32)
}

#[inline(always)]
fn cell(v: f64) -> Option<i32> {
    quant_cell(v, VOXEL_M)
}

#[inline(always)]
fn pack_voxel(ix: i32, iy: i32, iz: i32) -> u64 {
    (((ix as i64 + CELL_BIAS) as u64) << 42)
        | (((iy as i64 + CELL_BIAS) as u64) << 21)
        | ((iz as i64 + CELL_BIAS) as u64)
}

#[inline(always)]
fn unpack_voxel(vk: u64) -> (i32, i32, i32) {
    const MASK21: u64 = (1 << 21) - 1;
    let ix = ((vk >> 42) & MASK21) as i64 - CELL_BIAS;
    let iy = ((vk >> 21) & MASK21) as i64 - CELL_BIAS;
    let iz = (vk & MASK21) as i64 - CELL_BIAS;
    (ix as i32, iy as i32, iz as i32)
}

#[inline(always)]
fn vox_key(p: [f64; 3]) -> Option<u64> {
    Some(pack_voxel(cell(p[0])?, cell(p[1])?, cell(p[2])?))
}

#[inline(always)]
fn finite_pt(p: &LtMapDufoPointXyzi) -> bool {
    p.x.is_finite() & p.y.is_finite() & p.z.is_finite()
}

#[inline(always)]
fn az_bin(dx: f64, dy: f64) -> usize {
    const SCALE: f64 = AZ_BINS as f64 / (2.0 * std::f64::consts::PI);
    let idx = fast_floor_i64((dy.atan2(dx) + std::f64::consts::PI) * SCALE) as isize;
    idx.clamp(0, (AZ_BINS - 1) as isize) as usize
}

fn resolve_threads(requested: usize, frames: usize) -> usize {
    let base = if requested > 0 {
        requested.clamp(1, 32)
    } else {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4)
            .clamp(2, 12)
    };
    base.min(frames.max(1))
}

fn partition_frames(frame_spans: &[(usize, usize)], parts: usize) -> Vec<(usize, usize)> {
    let n = frame_spans.len();
    if n == 0 {
        return Vec::new();
    }
    let parts = parts.clamp(1, n);
    let total_pts = frame_spans.last().map(|s| s.1).unwrap_or(0);
    if parts == 1 || total_pts == 0 {
        return vec![(0, n)];
    }
    let mut ranges = Vec::with_capacity(parts);
    let mut start = 0usize;
    for k in 1..parts {
        let target_pts = (total_pts * k) / parts;
        let mut end = start + 1;
        while end < n - (parts - k) && frame_spans[end - 1].1 < target_pts {
            end += 1;
        }
        ranges.push((start, end));
        start = end;
    }
    ranges.push((start, n));
    ranges
}

/// Marks mirror-symmetric virtual ghost points behind multi-frame vertical
/// reflective planes. `mask` uses `0 = kept`, `1 = removed`; already-removed
/// points are ignored so `stats.removed` counts net additional removals.
pub fn mark_vertical_glass_threads(
    poses: &[LtMapDufoPose],
    sensor_origin: [f32; 3],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    num_threads: usize,
) -> VerticalGlassStats {
    mark_vertical_glass_with_barrier(
        poses,
        sensor_origin,
        frame_spans,
        source,
        mask,
        num_threads,
        false,
    )
    .0
}

/// Discovers multi-frame vertical glass/mirror planes, restores glass-surface points
/// erroneously erased by DUFO oblique raycasting, removes behind-plane mirror ghosts,
/// and optionally synthesizes a dense obstacle barrier across confirmed transparent planes.
pub fn mark_vertical_glass_with_barrier(
    poses: &[LtMapDufoPose],
    sensor_origin: [f32; 3],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    num_threads: usize,
    fill_barrier: bool,
) -> (VerticalGlassStats, Vec<LtMapPointXyz>) {
    mark_vertical_glass_with_external(
        poses,
        sensor_origin,
        frame_spans,
        source,
        mask,
        num_threads,
        true,
        fill_barrier,
        &[],
    )
}

fn external_to_glass_plane(ext: &ExternalGlassPlane) -> Option<GlassPlane> {
    if !ext.p0[0].is_finite()
        || !ext.p0[1].is_finite()
        || !ext.p1[0].is_finite()
        || !ext.p1[1].is_finite()
        || !ext.z_min.is_finite()
        || !ext.z_max.is_finite()
    {
        return None;
    }
    let dx = ext.p1[0] - ext.p0[0];
    let dy = ext.p1[1] - ext.p0[1];
    let len = dx.hypot(dy);
    let z_span = ext.z_max - ext.z_min;
    if !(PLANE_MIN_LEN_M..=20.0).contains(&len)
        || !(PLANE_MIN_ZSPAN_M..=MAX_PLANE_ZSPAN_M).contains(&z_span)
    {
        return None;
    }
    let tx = dx / len;
    let ty = dy / len;
    let nx = ty;
    let ny = -tx;
    let d = nx * ext.p0[0] + ny * ext.p0[1];
    let s0 = -ny * ext.p0[0] + nx * ext.p0[1];
    let s1 = -ny * ext.p1[0] + nx * ext.p1[1];
    Some(
        GlassPlane {
            nx,
            ny,
            d,
            s_min: s0.min(s1),
            s_max: s0.max(s1),
            z_min: ext.z_min,
            z_max: ext.z_max,
            support: PLANE_MIN_PTS,
            from_lidar: false,
            external_confirmed: true,
            from_door_hint: ext.is_door,
        }
        .canon(),
    )
}

/// Discovers multi-frame vertical glass/mirror planes and/or fuses externally confirmed
/// online RGB-D glass planes, restores glass-surface points, removes behind-plane mirror
/// ghosts, and optionally synthesizes a dense obstacle curtain across confirmed planes.
#[allow(clippy::too_many_arguments)]
pub fn mark_vertical_glass_with_external(
    poses: &[LtMapDufoPose],
    sensor_origin: [f32; 3],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    num_threads: usize,
    discover_lidar_planes: bool,
    fill_barrier: bool,
    external_planes: &[ExternalGlassPlane],
) -> (VerticalGlassStats, Vec<LtMapPointXyz>) {
    let (stats, barrier_pts, _) = mark_vertical_glass_full(
        poses,
        sensor_origin,
        frame_spans,
        source,
        mask,
        num_threads,
        discover_lidar_planes,
        fill_barrier,
        external_planes,
    );
    (stats, barrier_pts)
}

/// Full offline vertical glass pipeline returning `(stats, optional_barrier_pts, semantic_records)`.
/// Semantic records classify planes crossed by the mapping trajectory as `GlassBarrierKind::Door`
/// and uncrossed planes as `GlassBarrierKind::Wall` for persistence into `glass.json`.
#[allow(clippy::too_many_arguments)]
pub fn mark_vertical_glass_full(
    poses: &[LtMapDufoPose],
    sensor_origin: [f32; 3],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    num_threads: usize,
    discover_lidar_planes: bool,
    fill_barrier: bool,
    external_planes: &[ExternalGlassPlane],
) -> (VerticalGlassStats, Vec<LtMapPointXyz>, Vec<GlassBarrierRecord>) {
    let mut stats = VerticalGlassStats {
        frames: poses.len(),
        ..VerticalGlassStats::default()
    };
    let mut barrier_pts = Vec::new();
    let mut records = Vec::new();
    if poses.len() != frame_spans.len() || source.len() != mask.len() {
        stats.skip_reason = "map_patch_mismatch".into();
        return (stats, barrier_pts, records);
    }
    let mut expected = 0usize;
    for &(start, end) in frame_spans {
        if start != expected || end < start || end > source.len() {
            stats.skip_reason = "map_patch_mismatch".into();
            return (stats, barrier_pts, records);
        }
        expected = end;
    }
    if expected != source.len() {
        stats.skip_reason = "map_patch_mismatch".into();
        return (stats, barrier_pts, records);
    }
    if !sensor_origin.iter().all(|v| v.is_finite()) {
        stats.skip_reason = "invalid_sensor_origin".into();
        return (stats, barrier_pts, records);
    }
    if poses.is_empty() || (poses.len() < PLANE_MIN_FRAMES && external_planes.is_empty()) {
        stats.skip_reason = "insufficient_frames".into();
        return (stats, barrier_pts, records);
    }

    let sensors: Vec<Option<[f64; 3]>> = poses
        .iter()
        .map(|pose| {
            let norm2 = pose.qw * pose.qw
                + pose.qx * pose.qx
                + pose.qy * pose.qy
                + pose.qz * pose.qz;
            if !pose.tx.is_finite()
                || !pose.ty.is_finite()
                || !pose.tz.is_finite()
                || !norm2.is_finite()
                || norm2 < 1e-12
            {
                return None;
            }
            let s = PoseTransform::from_pose(pose).apply_xyz(
                sensor_origin[0],
                sensor_origin[1],
                sensor_origin[2],
            );
            let sd = [s[0] as f64, s[1] as f64, s[2] as f64];
            sd.iter().all(|v| v.is_finite()).then_some(sd)
        })
        .collect();

    let workers = resolve_threads(num_threads, poses.len());
    let chunks = partition_frames(frame_spans, workers);

    let mut planes: Vec<GlassPlane> = Vec::new();
    if discover_lidar_planes && poses.len() >= PLANE_MIN_FRAMES {
        // Stage 1A: collect per-frame halo ranges, local floor-relative z_lo, and Fresnel
        // candidates (including specular peaks temporarily masked by DUFO oblique ray-through).
        let (frame_halos, frame_z_los, spec_pts) =
            scan_spec_frames(&sensors, frame_spans, source, mask, &chunks);
        if spec_pts.len() >= SEED_MIN_PTS {
            // Stage 1B: voxel-downsample dense candidate sets before Fresnel-gated 2D Radon proposal.
            let ds_specs = downsample_specs(&spec_pts);
            let seed_planes = discover_planes(&ds_specs);
            if !seed_planes.is_empty() {
                // Stage 1C: refine planes with halo-backed coplanar torso points, check 3D
                // verticality, split distant facade segments, and merge duplicates.
                planes = refine_and_merge(
                    &seed_planes,
                    &sensors,
                    &frame_halos,
                    &frame_z_los,
                    frame_spans,
                    source,
                    mask,
                    &chunks,
                );
            }
        }
    }

    let mut added_external = false;
    for ext in external_planes {
        if let Some(gp) = external_to_glass_plane(ext) {
            planes.push(gp);
            added_external = true;
        }
    }
    if added_external && planes.len() > 1 {
        planes = merge_planes(planes);
    }

    stats.planes_found = planes.len();
    if planes.is_empty() {
        stats.evaluated = true;
        return (stats, barrier_pts, records);
    }

    // Restore scanned points lying directly on a confirmed glass/mirror plane
    // that DUFO erroneously removed due to oblique rays piercing the transparent pane.
    let restored: u64 = if chunks.len() > 1 && source.len() >= 32_768 {
        let planes_ref = planes.as_slice();
        let chunk_sz = source.len().div_ceil(chunks.len());
        std::thread::scope(|scope| {
            let handles: Vec<_> = mask
                .chunks_mut(chunk_sz)
                .enumerate()
                .map(|(ci, m_chunk)| {
                    let s0 = ci * chunk_sz;
                    let p_chunk = &source[s0..s0 + m_chunk.len()];
                    scope.spawn(move || {
                        let mut cnt = 0u64;
                        for (m, p) in m_chunk.iter_mut().zip(p_chunk.iter()) {
                            if *m == 1 && finite_pt(p) {
                                let pt = [p.x as f64, p.y as f64, p.z as f64];
                                if on_glass_surface(pt, planes_ref) {
                                    *m = 0;
                                    cnt += 1;
                                }
                            }
                        }
                        cnt
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).sum()
        })
    } else {
        let mut cnt = 0u64;
        for (idx, p) in source.iter().enumerate() {
            if mask[idx] == 1 && finite_pt(p) {
                let pt = [p.x as f64, p.y as f64, p.z as f64];
                if on_glass_surface(pt, &planes) {
                    mask[idx] = 0;
                    cnt += 1;
                }
            }
        }
        cnt
    };
    stats.restored = restored;

    let mask_ref: &[u8] = mask;
    // Build 0.15 m voxel occupancy map of currently kept points.
    let kept_voxels = build_kept_voxels(source, mask_ref, frame_spans, &chunks);

    // Stage 2A: collect behind-plane ray-crossing candidate voxels and per-plane crossing meta.
    let (mut cand_maps, cross_meta) =
        collect_cands(&planes, &sensors, frame_spans, source, mask_ref, &chunks);
    let mut unique_cands: FastHashSet<usize> = fast_set_with_capacity(256);
    let mut bbox_min = [f64::INFINITY; 3];
    let mut bbox_max = [f64::NEG_INFINITY; 3];
    let mut any_cand = false;
    for cmap in &cand_maps {
        for cv in cmap.values() {
            any_cand = true;
            let inv = 1.0 / cv.count as f64;
            for k in 0..3 {
                let c = cv.sum[k] * inv;
                bbox_min[k] = bbox_min[k].min(c);
                bbox_max[k] = bbox_max[k].max(c);
            }
            for &idx in &cv.pts {
                unique_cands.insert(idx);
            }
        }
    }
    stats.candidates = unique_cands.len() as u64;
    if any_cand {
        for k in 0..3 {
            bbox_min[k] -= VOXEL_M;
            bbox_max[k] += VOXEL_M;
        }

        // Stage 2B: mark candidate voxels directly observed without crossing P.
        mark_direct_views(
            &planes,
            &sensors,
            frame_spans,
            source,
            mask_ref,
            &chunks,
            bbox_min,
            bbox_max,
            &mut cand_maps,
        );

        // Stage 2C: mirror-symmetry matching and 0.15 m 6-connected components.
        let mut removed = 0u64;
        for (plane, cmap) in planes.iter().zip(cand_maps.iter()) {
            if cmap.is_empty() {
                continue;
            }
            let to_remove = classify_plane_ghosts(plane, &planes, cmap, &kept_voxels);
            for idx in to_remove {
                if mask[idx] == 0 {
                    mask[idx] = 1;
                    removed += 1;
                }
            }
        }
        stats.removed = removed;
    }

    records = build_glass_barrier_records(&planes, &cross_meta, &sensors);

    // Optional Stage 2D: synthesize a 0.08 m obstacle curtain on confirmed glass
    // columns (also handles sky-facing external RGB-D glass planes with zero behind-hits).
    if fill_barrier && (any_cand || planes.iter().any(|p| p.external_confirmed)) {
        barrier_pts = synthesize_glass_barriers(
            &planes,
            &cross_meta,
            &sensors,
            source,
            mask,
            &kept_voxels,
        );
        stats.barrier_added = barrier_pts.len() as u64;
    }

    stats.evaluated = true;
    (stats, barrier_pts, records)
}

fn scan_spec_frames(
    sensors: &[Option<[f64; 3]>],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    chunks: &[(usize, usize)],
) -> (Vec<[f32; AZ_BINS]>, Vec<f64>, Vec<SpecPt>) {
    let run_chunk = |f0: usize, f1: usize| {
        let mut halos = Vec::with_capacity(f1 - f0);
        let mut z_los = Vec::with_capacity(f1 - f0);
        let mut specs = Vec::new();
        let mut intensities = Vec::with_capacity(512);
        let mut bin_pts: Vec<(usize, f32, f32, SpecPt)> = Vec::with_capacity(512);
        let mut floor_zs: Vec<f64> = Vec::with_capacity(256);
        for f in f0..f1 {
            let scan = scan_one_frame(
                f,
                sensors[f],
                frame_spans[f],
                source,
                mask,
                &mut intensities,
                &mut bin_pts,
                &mut floor_zs,
            );
            halos.push(scan.halo_max);
            z_los.push(scan.z_lo);
            specs.extend(scan.specs);
        }
        (halos, z_los, specs)
    };

    let parts: Vec<_> = if chunks.len() <= 1 {
        vec![run_chunk(0, frame_spans.len())]
    } else {
        std::thread::scope(|scope| {
            let handles: Vec<_> = chunks
                .iter()
                .map(|&(f0, f1)| scope.spawn(move || run_chunk(f0, f1)))
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        })
    };

    let mut all_halos = Vec::with_capacity(frame_spans.len());
    let mut all_z_los = Vec::with_capacity(frame_spans.len());
    let mut all_specs = Vec::new();
    for (h, z, s) in parts {
        all_halos.extend(h);
        all_z_los.extend(z);
        all_specs.extend(s);
    }
    (all_halos, all_z_los, all_specs)
}

/// Estimates per-frame floor-relative lower Z bound so taller mounts (e.g. 1.5 m carts)
/// retain lower-half glass/mirror Fresnel peaks while staying 0.18 m above the local floor.
fn estimate_frame_z_lo(
    o: [f64; 3],
    span: (usize, usize),
    source: &[LtMapDufoPointXyzi],
    floor_zs: &mut Vec<f64>,
) -> f64 {
    const FLOOR_R_MAX2: f64 = 16.0; // 4.0 m
    const MIN_FLOOR_PTS: usize = 24;
    const FLOOR_CLEAR_M: f64 = 0.18;
    const MAX_BELOW_SENSOR_M: f64 = 1.60;

    let default_lo = o[2] - Z_BELOW_M;
    floor_zs.clear();
    let spec_min2 = SPEC_MIN_R_M * SPEC_MIN_R_M;
    for idx in span.0..span.1 {
        let p = &source[idx];
        if !finite_pt(p) {
            continue;
        }
        let pz = p.z as f64;
        if pz >= o[2] - 0.25 || pz <= o[2] - 2.20 {
            continue;
        }
        let dx = p.x as f64 - o[0];
        let dy = p.y as f64 - o[1];
        let r2 = dx * dx + dy * dy;
        if r2 >= spec_min2 && r2 <= FLOOR_R_MAX2 {
            floor_zs.push(pz);
        }
    }
    if floor_zs.len() < MIN_FLOOR_PTS {
        return default_lo;
    }
    let k = (floor_zs.len() / 20).min(floor_zs.len() - 1);
    floor_zs.select_nth_unstable_by(k, f64::total_cmp);
    (floor_zs[k] + FLOOR_CLEAR_M).clamp(o[2] - MAX_BELOW_SENSOR_M, default_lo)
}

#[allow(clippy::too_many_arguments)]
fn scan_one_frame(
    frame: usize,
    sensor_opt: Option<[f64; 3]>,
    span: (usize, usize),
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    intensities: &mut Vec<f32>,
    bin_pts: &mut Vec<(usize, f32, f32, SpecPt)>,
    floor_zs: &mut Vec<f64>,
) -> FrameScan {
    let mut max_r = [0.0_f32; AZ_BINS];
    let mut halo_max = [0.0_f32; AZ_BINS];
    let Some(o) = sensor_opt else {
        return FrameScan {
            halo_max,
            z_lo: 0.0,
            specs: Vec::new(),
        };
    };

    let z_lo = estimate_frame_z_lo(o, span, source, floor_zs);
    let z_hi = o[2] + Z_ABOVE_M;
    let spec_min2 = SPEC_MIN_R_M * SPEC_MIN_R_M;
    let spec_max2 = SPEC_MAX_R_M * SPEC_MAX_R_M;
    let halo_max2 = HALO_MAX_R_M * HALO_MAX_R_M;

    intensities.clear();
    bin_pts.clear();
    let mut bin_min_i = [f32::INFINITY; AZ_BINS];

    for idx in span.0..span.1 {
        let p = &source[idx];
        if !finite_pt(p) || !p.intensity.is_finite() {
            continue;
        }
        // Allow specular Fresnel returns temporarily masked by DUFO oblique ray-through
        // to still seed glass plane discovery so they can be restored once confirmed.
        if mask[idx] != 0 && p.intensity < MIN_PROM_INT {
            continue;
        }
        let pz = p.z as f64;
        if !(pz > z_lo && pz < z_hi) {
            continue;
        }
        let dx = p.x as f64 - o[0];
        let dy = p.y as f64 - o[1];
        let r2 = dx * dx + dy * dy;
        if r2 < spec_min2 || r2 > halo_max2 {
            continue;
        }
        let r = r2.sqrt() as f32;
        let b = az_bin(dx, dy);
        if r > max_r[b] {
            max_r[b] = r;
        }
        if p.intensity < bin_min_i[b] {
            bin_min_i[b] = p.intensity;
        }
        if r2 <= spec_max2 {
            intensities.push(p.intensity);
            let inv_r = 1.0 / (r as f64).max(1e-6);
            bin_pts.push((
                b,
                r,
                p.intensity,
                SpecPt {
                    x: p.x as f64,
                    y: p.y as f64,
                    z: pz,
                    rx: dx * inv_r,
                    ry: dy * inv_r,
                    frame,
                },
            ));
        }
    }

    for b in 0..AZ_BINS {
        let prev = max_r[(b + AZ_BINS - 1) % AZ_BINS];
        let next = max_r[(b + 1) % AZ_BINS];
        halo_max[b] = prev.max(max_r[b]).max(next);
    }

    if intensities.len() < MIN_FRAME_PTS {
        return FrameScan {
            halo_max,
            z_lo,
            specs: Vec::new(),
        };
    }
    let mid = intensities.len() / 2;
    intensities.select_nth_unstable_by(mid, f32::total_cmp);
    let median = intensities[mid];
    let prom_thr = (median + PROM_ADD).max(MIN_PROM_INT);
    let mul_thr = median * PROM_MUL_INT;

    // Gate prominence narrow-run check on behind-plane penetration so opaque diffuse walls
    // adjacent to glass never widen `prom_active` past MAX_PEAK_BINS and suppress real glass.
    let mut bin_halo_max_i = [0.0_f32; AZ_BINS];
    for &(b, r, inten, _) in bin_pts.iter() {
        if halo_max[b] >= r + BEHIND_GAP_M as f32 && inten > bin_halo_max_i[b] {
            bin_halo_max_i[b] = inten;
        }
    }
    let mut prom_active = [false; AZ_BINS];
    for b in 0..AZ_BINS {
        let peak = bin_halo_max_i[b];
        prom_active[b] = peak >= prom_thr && peak >= mul_thr;
    }
    let prom_narrow = mark_narrow_runs(&prom_active, MAX_PEAK_BINS);

    let mut specs = Vec::new();
    // On saturated sensors (e.g. Hesai QT64 where normal walls sit at median=255),
    // accept abs_hit only when flanked within +/-2 bins by low-intensity glass/transmission.
    let saturated = median >= 130.0;
    let mut sat_flanked = [false; AZ_BINS];
    if saturated {
        for b in 0..AZ_BINS {
            for off in -2_isize..=2 {
                let nb = ((b as isize + off).rem_euclid(AZ_BINS as isize)) as usize;
                if bin_min_i[nb] < SAT_LOW_INTENSITY {
                    sat_flanked[b] = true;
                    break;
                }
            }
        }
    }
    for &(b, r, inten, sp) in bin_pts.iter() {
        let abs_hit = inten >= ABS_INTENSITY && (!saturated || sat_flanked[b]);
        let prom_hit = prom_narrow[b] && inten >= prom_thr && inten >= mul_thr;
        if (abs_hit || prom_hit) && halo_max[b] >= r + BEHIND_GAP_M as f32 {
            specs.push(sp);
        }
    }
    FrameScan { halo_max, z_lo, specs }
}

/// Marks active bins belonging to circularly contiguous runs of length `<= max_len`.
fn mark_narrow_runs(active: &[bool; AZ_BINS], max_len: usize) -> [bool; AZ_BINS] {
    let mut keep = [false; AZ_BINS];
    let Some(start) = active.iter().position(|&v| !v) else {
        return keep;
    };
    let mut offset = 0usize;
    while offset < AZ_BINS {
        let b = (start + offset) % AZ_BINS;
        if !active[b] {
            offset += 1;
            continue;
        }
        let mut run = 0usize;
        while offset + run < AZ_BINS && active[(start + offset + run) % AZ_BINS] {
            run += 1;
        }
        if run <= max_len {
            for k in 0..run {
                keep[(start + offset + k) % AZ_BINS] = true;
            }
        }
        offset += run;
    }
    keep
}

/// Returns the indices belonging to the largest contiguous run along lateral coordinate `s`
/// (gap <= `max_gap`) for Fresnel-consistent points within `inlier_m` of `(nx, ny, d)`.
fn best_contiguous_inliers(
    remaining: &[usize],
    specs: &[SpecPt],
    nx: f64,
    ny: f64,
    d: f64,
    inlier_m: f64,
    max_gap: f64,
    scratch: &mut Vec<(f64, usize)>,
) -> (usize, usize) {
    scratch.clear();
    for &idx in remaining {
        let p = &specs[idx];
        if (nx * p.x + ny * p.y - d).abs() <= inlier_m
            && (p.rx * nx + p.ry * ny).abs() >= FRESNEL_INCIDENCE_COS
        {
            scratch.push((-ny * p.x + nx * p.y, idx));
        }
    }
    if scratch.is_empty() {
        return (0, 0);
    }
    scratch.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let mut best_start = 0usize;
    let mut best_end = 1usize;
    let mut start = 0usize;
    while start < scratch.len() {
        let mut end = start + 1;
        while end < scratch.len() && scratch[end].0 - scratch[end - 1].0 <= max_gap {
            end += 1;
        }
        if end - start > best_end - best_start {
            best_start = start;
            best_end = end;
        }
        start = end;
    }
    (best_start, best_end)
}

fn discover_planes(specs: &[SpecPt]) -> Vec<GlassPlane> {
    // Deterministic Fresnel-gated 2D Radon proposal with an indexed `(theta_bin, d_bin)`
    // inverted table: each point votes once into 2-deg normal bins within +/-25 deg of
    // its sensor ray, and candidate evaluation inspects only the 3 adjacent d-buckets.
    const THETA_BINS: usize = 90;
    const HALF_FAN: isize = 13; // +/-26 deg at 2 deg/bin; exact cosine checked per bin
    const FLAT_MAX_D_SPAN: usize = 8192;

    let mut trig = [(0.0_f64, 0.0_f64); THETA_BINS];
    for (b, slot) in trig.iter_mut().enumerate() {
        let theta = (b as f64) * (std::f64::consts::PI / THETA_BINS as f64);
        let (s, c) = theta.sin_cos();
        *slot = (c, s);
    }

    let n = specs.len();
    let inv_seed = 1.0 / SEED_INLIER_M;

    #[inline(always)]
    fn visit_bins(
        p: &SpecPt,
        trig: &[(f64, f64); THETA_BINS],
        inv_seed: f64,
        mut f: impl FnMut(usize, i32),
    ) {
        let mut phi = p.ry.atan2(p.rx);
        if phi < 0.0 {
            phi += std::f64::consts::PI;
        }
        let b0 = fast_round_i64(phi * (THETA_BINS as f64 / std::f64::consts::PI)) as isize;
        for off in -HALF_FAN..=HALF_FAN {
            let b = (b0 + off).rem_euclid(THETA_BINS as isize) as usize;
            let (nx, ny) = trig[b];
            if (p.rx * nx + p.ry * ny).abs() < FRESNEL_INCIDENCE_COS {
                continue;
            }
            let db = fast_round_i64((nx * p.x + ny * p.y) * inv_seed) as i32;
            f(b, db);
        }
    }

    // Fast centered flat-CSR + lazy max-heap path: shifts each theta bin by its centroid
    // projection `d_base[b]` so `d_span` depends only on local scene radius (not world origin),
    // and uses a monotonic lazy `BinaryHeap` instead of re-sorting 30k+ bins per peel iteration.
    if n == 0 {
        return Vec::new();
    }
    let inv_n = 1.0 / n as f64;
    let (mut mx, mut my) = (0.0_f64, 0.0_f64);
    for p in specs {
        mx += p.x;
        my += p.y;
    }
    mx *= inv_n;
    my *= inv_n;
    let mut max_rel_d = 0.0_f64;
    for p in specs {
        let bound = (p.x - mx).abs() + (p.y - my).abs();
        if bound > max_rel_d {
            max_rel_d = bound;
        }
    }
    let max_rel_db = (max_rel_d * inv_seed).ceil() as i64 + 3;
    let d_span_i64 = max_rel_db * 2 + 3; // +1 sentinel pad at both ends for db-1..=db+1
    if max_rel_db < (i32::MAX as i64 / 4) && (d_span_i64 as usize) <= FLAT_MAX_D_SPAN {
        let mut d_base = [0i32; THETA_BINS];
        for b in 0..THETA_BINS {
            let (nx, ny) = trig[b];
            d_base[b] = fast_round_i64((nx * mx + ny * my) * inv_seed) as i32;
        }
        let rel_min = -(max_rel_db as i32) - 1;
        let d_span = d_span_i64 as usize;
        let total_bins = THETA_BINS * d_span;
        let mut counts = vec![0u32; total_bins];
        let mut votes = vec![0u32; total_bins];
        let mut entries: Vec<(u32, u32)> = Vec::with_capacity(n.saturating_mul(25));

        for (idx, p) in specs.iter().enumerate() {
            let pid = idx as u32;
            visit_bins(p, &trig, inv_seed, |b, db| {
                let di = (db - d_base[b] - rel_min) as usize;
                let flat = b * d_span + di;
                counts[flat] += 1;
                votes[flat - 1] += 1;
                votes[flat] += 1;
                votes[flat + 1] += 1;
                entries.push((flat as u32, pid));
            });
        }

        let mut offsets = vec![0usize; total_bins + 1];
        let mut acc = 0usize;
        for (i, &c) in counts.iter().enumerate() {
            offsets[i] = acc;
            acc += c as usize;
        }
        offsets[total_bins] = acc;

        let mut write_pos = offsets[..total_bins].to_vec();
        let mut bucket_pts = vec![0usize; acc];
        for (flat, pid) in entries {
            let f = flat as usize;
            let pos = write_pos[f];
            bucket_pts[pos] = pid as usize;
            write_pos[f] = pos + 1;
        }

        // Exact lazy max-heap keyed by `(votes DESC, b ASC, db ASC)` matching sort tie-break.
        type HeapItem = (u32, Reverse<usize>, Reverse<i32>, usize);
        let mut heap: BinaryHeap<HeapItem> = BinaryHeap::with_capacity(n.saturating_mul(4));
        for b in 0..THETA_BINS {
            let row = b * d_span;
            let db_off = d_base[b] + rel_min;
            for di in 1..d_span - 1 {
                let flat = row + di;
                let v = votes[flat];
                if (v as usize) >= SEED_MIN_PTS {
                    heap.push((v, Reverse(b), Reverse(db_off + di as i32), flat));
                }
            }
        }

        let mut alive = vec![true; n];
        let mut alive_left = n;
        let mut planes = Vec::new();
        let mut scratch: Vec<(f64, usize)> = Vec::with_capacity(256);
        let mut cand_pts: Vec<usize> = Vec::with_capacity(256);
        let mut alive_idx: Vec<usize> = Vec::with_capacity(n);
        let mut popped_live: Vec<HeapItem> = Vec::with_capacity(256);

        while alive_left >= SEED_MIN_PTS && planes.len() < MAX_PLANES {
            let mut best_model: Option<(f64, f64, f64, usize)> = None;
            let mut best_count = 0usize;
            popped_live.clear();

            while let Some((stale_v, rev_b, rev_db, flat)) = heap.pop() {
                let cur_v = votes[flat];
                if (cur_v as usize) < SEED_MIN_PTS {
                    continue;
                }
                if cur_v < stale_v {
                    heap.push((cur_v, rev_b, rev_db, flat));
                    continue;
                }
                popped_live.push((cur_v, rev_b, rev_db, flat));
                if (cur_v as usize) <= best_count {
                    break;
                }
                cand_pts.clear();
                let s_lo = offsets[flat - 1];
                let s_hi = offsets[flat + 2];
                for &idx in &bucket_pts[s_lo..s_hi] {
                    if alive[idx] {
                        cand_pts.push(idx);
                    }
                }
                if cand_pts.len() <= best_count {
                    continue;
                }
                let b = rev_b.0;
                let db = rev_db.0;
                let (nx, ny) = trig[b];
                let d = db as f64 * SEED_INLIER_M;
                let (s0, s1) = best_contiguous_inliers(
                    &cand_pts,
                    specs,
                    nx,
                    ny,
                    d,
                    SEED_INLIER_M,
                    SEED_SEG_GAP_M,
                    &mut scratch,
                );
                let count = s1 - s0;
                if count > best_count {
                    best_count = count;
                    best_model = Some((nx, ny, d, flat));
                }
            }
            for item in popped_live.drain(..) {
                if (votes[item.3] as usize) >= SEED_MIN_PTS {
                    heap.push(item);
                }
            }

            let Some((mut nx, mut ny, mut d, best_flat)) = best_model else {
                break;
            };
            if best_count < SEED_MIN_PTS {
                break;
            }

            cand_pts.clear();
            for &idx in &bucket_pts[offsets[best_flat - 1]..offsets[best_flat + 2]] {
                if alive[idx] {
                    cand_pts.push(idx);
                }
            }
            let (s0, s1) = best_contiguous_inliers(
                &cand_pts,
                specs,
                nx,
                ny,
                d,
                SEED_INLIER_M,
                SEED_SEG_GAP_M,
                &mut scratch,
            );
            let mut inliers: Vec<usize> = scratch[s0..s1].iter().map(|&(_, idx)| idx).collect();
            alive_idx.clear();
            for (i, &ok) in alive.iter().enumerate() {
                if ok {
                    alive_idx.push(i);
                }
            }
            for _ in 0..3 {
                let Some((rn_x, rn_y, rd)) = fit_line_tls(&inliers, specs) else {
                    break;
                };
                let (rs0, rs1) = best_contiguous_inliers(
                    &alive_idx,
                    specs,
                    rn_x,
                    rn_y,
                    rd,
                    SEED_INLIER_M,
                    SEED_SEG_GAP_M,
                    &mut scratch,
                );
                if rs1 - rs0 < SEED_MIN_PTS {
                    break;
                }
                nx = rn_x;
                ny = rn_y;
                d = rd;
                inliers.clear();
                inliers.extend(scratch[rs0..rs1].iter().map(|&(_, idx)| idx));
            }

            for &idx in &inliers {
                if alive[idx] {
                    alive[idx] = false;
                    alive_left -= 1;
                    visit_bins(&specs[idx], &trig, inv_seed, |b, db| {
                        let flat = b * d_span + (db - d_base[b] - rel_min) as usize;
                        votes[flat - 1] = votes[flat - 1].saturating_sub(1);
                        votes[flat] = votes[flat].saturating_sub(1);
                        votes[flat + 1] = votes[flat + 1].saturating_sub(1);
                    });
                }
            }

            let raw = GlassPlane {
                nx,
                ny,
                d,
                s_min: 0.0,
                s_max: 0.0,
                z_min: 0.0,
                z_max: 0.0,
                support: inliers.len(),
                from_lidar: true,
                external_confirmed: false,
                from_door_hint: false,
            }
            .canon();
            for seg in split_segments(&inliers, specs, &raw, SEED_MIN_PTS) {
                planes.push(seg);
                if planes.len() >= MAX_PLANES {
                    break;
                }
            }
        }
        return planes;
    }

    // Sparse HashMap fallback for extreme >160 m world coordinates.
    let mut buckets: FastHashMap<(usize, i32), Vec<usize>> =
        fast_map_with_capacity((n * 4).clamp(256, 1 << 18));
    let mut votes: FastHashMap<(usize, i32), u32> =
        fast_map_with_capacity((n * 6).clamp(256, 1 << 18));

    for (idx, p) in specs.iter().enumerate() {
        visit_bins(p, &trig, inv_seed, |b, db| {
            buckets.entry((b, db)).or_default().push(idx);
            for dd in -1..=1 {
                *votes.entry((b, db + dd)).or_insert(0) += 1;
            }
        });
    }

    let mut alive = vec![true; n];
    let mut alive_left = n;
    let mut planes = Vec::new();
    let mut scratch: Vec<(f64, usize)> = Vec::with_capacity(256);
    let mut cand_pts: Vec<usize> = Vec::with_capacity(256);
    let mut alive_idx: Vec<usize> = Vec::with_capacity(n);

    while alive_left >= SEED_MIN_PTS && planes.len() < MAX_PLANES {
        let mut cands: Vec<((usize, i32), u32)> = votes
            .iter()
            .filter_map(|(&k, &v)| ((v as usize) >= SEED_MIN_PTS).then_some((k, v)))
            .collect();
        if cands.is_empty() {
            break;
        }
        cands.sort_unstable_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));

        let mut best_model: Option<(f64, f64, f64, usize, i32)> = None;
        let mut best_count = 0usize;
        for ((b, db), v) in cands {
            if (v as usize) <= best_count {
                break;
            }
            cand_pts.clear();
            for dd in -1..=1 {
                if let Some(list) = buckets.get(&(b, db + dd)) {
                    for &idx in list {
                        if alive[idx] {
                            cand_pts.push(idx);
                        }
                    }
                }
            }
            if cand_pts.len() <= best_count {
                continue;
            }
            let (nx, ny) = trig[b];
            let d = db as f64 * SEED_INLIER_M;
            let (s0, s1) = best_contiguous_inliers(
                &cand_pts,
                specs,
                nx,
                ny,
                d,
                SEED_INLIER_M,
                SEED_SEG_GAP_M,
                &mut scratch,
            );
            let count = s1 - s0;
            if count > best_count {
                best_count = count;
                best_model = Some((nx, ny, d, b, db));
            }
        }

        let Some((mut nx, mut ny, mut d, best_b, best_db)) = best_model else {
            break;
        };
        if best_count < SEED_MIN_PTS {
            break;
        }

        cand_pts.clear();
        for dd in -1..=1 {
            if let Some(list) = buckets.get(&(best_b, best_db + dd)) {
                for &idx in list {
                    if alive[idx] {
                        cand_pts.push(idx);
                    }
                }
            }
        }
        let (s0, s1) = best_contiguous_inliers(
            &cand_pts,
            specs,
            nx,
            ny,
            d,
            SEED_INLIER_M,
            SEED_SEG_GAP_M,
            &mut scratch,
        );
        let mut inliers: Vec<usize> = scratch[s0..s1].iter().map(|&(_, idx)| idx).collect();
        alive_idx.clear();
        for (i, &ok) in alive.iter().enumerate() {
            if ok {
                alive_idx.push(i);
            }
        }
        for _ in 0..3 {
            let Some((rn_x, rn_y, rd)) = fit_line_tls(&inliers, specs) else {
                break;
            };
            let (rs0, rs1) = best_contiguous_inliers(
                &alive_idx,
                specs,
                rn_x,
                rn_y,
                rd,
                SEED_INLIER_M,
                SEED_SEG_GAP_M,
                &mut scratch,
            );
            if rs1 - rs0 < SEED_MIN_PTS {
                break;
            }
            nx = rn_x;
            ny = rn_y;
            d = rd;
            inliers.clear();
            inliers.extend(scratch[rs0..rs1].iter().map(|&(_, idx)| idx));
        }

        for &idx in &inliers {
            if alive[idx] {
                alive[idx] = false;
                alive_left -= 1;
                visit_bins(&specs[idx], &trig, inv_seed, |b, db| {
                    for dd in -1..=1 {
                        if let Some(cnt) = votes.get_mut(&(b, db + dd)) {
                            *cnt = cnt.saturating_sub(1);
                        }
                    }
                });
            }
        }

        let raw = GlassPlane {
            nx,
            ny,
            d,
            s_min: 0.0,
            s_max: 0.0,
            z_min: 0.0,
            z_max: 0.0,
            support: inliers.len(),
            from_lidar: true,
            external_confirmed: false,
            from_door_hint: false,
        }
        .canon();
        for seg in split_segments(&inliers, specs, &raw, SEED_MIN_PTS) {
            planes.push(seg);
            if planes.len() >= MAX_PLANES {
                break;
            }
        }
    }
    planes
}

fn fit_line_tls(indices: &[usize], pts: &[SpecPt]) -> Option<(f64, f64, f64)> {
    if indices.len() < 2 {
        return None;
    }
    let inv = 1.0 / indices.len() as f64;
    let (mut mx, mut my) = (0.0, 0.0);
    for &idx in indices {
        mx += pts[idx].x;
        my += pts[idx].y;
    }
    mx *= inv;
    my *= inv;
    let (mut cxx, mut cxy, mut cyy) = (0.0, 0.0, 0.0);
    for &idx in indices {
        let dx = pts[idx].x - mx;
        let dy = pts[idx].y - my;
        cxx += dx * dx;
        cxy += dx * dy;
        cyy += dy * dy;
    }
    let (nx, ny) = min_eigvec_2d(cxx, cxy, cyy)?;
    Some((nx, ny, nx * mx + ny * my))
}

fn min_eigvec_2d(cxx: f64, cxy: f64, cyy: f64) -> Option<(f64, f64)> {
    let diff = cxx - cyy;
    let disc = (diff * diff + 4.0 * cxy * cxy).sqrt();
    if disc < 1e-12 {
        return None;
    }
    let lam = 0.5 * (cxx + cyy - disc);
    let (vx, vy) = if cxy.abs() > 1e-12 {
        let a = (lam - cyy, cxy);
        let b = (cxy, lam - cxx);
        if a.0 * a.0 + a.1 * a.1 >= b.0 * b.0 + b.1 * b.1 {
            a
        } else {
            b
        }
    } else if cxx <= cyy {
        (1.0, 0.0)
    } else {
        (0.0, 1.0)
    };
    let norm = vx.hypot(vy);
    if !norm.is_finite() || norm < 1e-12 {
        return None;
    }
    Some((vx / norm, vy / norm))
}

fn split_segments(
    indices: &[usize],
    pts: &[SpecPt],
    plane: &GlassPlane,
    min_pts: usize,
) -> Vec<GlassPlane> {
    if indices.len() < min_pts {
        return Vec::new();
    }
    let mut ordered: Vec<(f64, usize)> = indices
        .iter()
        .map(|&idx| (plane.lat(pts[idx].x, pts[idx].y), idx))
        .collect();
    ordered.sort_by(|a, b| a.0.total_cmp(&b.0));

    let mut out = Vec::new();
    let mut start = 0usize;
    while start < ordered.len() {
        let mut end = start + 1;
        while end < ordered.len() && ordered[end].0 - ordered[end - 1].0 <= SEG_GAP_M {
            end += 1;
        }
        let seg = &ordered[start..end];
        if seg.len() >= min_pts {
            let s_min = seg[0].0;
            let s_max = seg[seg.len() - 1].0;
            let mut z_min = f64::INFINITY;
            let mut z_max = f64::NEG_INFINITY;
            let mut frames = fast_set_with_capacity::<usize>(8);
            for &(_, idx) in seg {
                let p = &pts[idx];
                z_min = z_min.min(p.z);
                z_max = z_max.max(p.z);
                frames.insert(p.frame);
            }
            if frames.len() >= PLANE_MIN_FRAMES
                && s_max - s_min >= PLANE_MIN_LEN_M
                && z_max - z_min >= PLANE_MIN_ZSPAN_M
                && z_max - z_min <= MAX_PLANE_ZSPAN_M
            {
                out.push(
                    GlassPlane {
                        nx: plane.nx,
                        ny: plane.ny,
                        d: plane.d,
                        s_min,
                        s_max,
                        z_min,
                        z_max,
                        support: seg.len(),
                        from_lidar: plane.from_lidar,
                        external_confirmed: plane.external_confirmed,
                        from_door_hint: plane.from_door_hint,
                    }
                    .canon(),
                );
            }
        }
        start = end;
    }
    out
}

/// Returns true iff the 3D TLS normal of `pts` satisfies `|nz| < MAX_NORMAL_Z`.
fn is_vertical_3d(pts: &[SpecPt]) -> bool {
    if pts.len() < 3 {
        return false;
    }
    let inv = 1.0 / pts.len() as f64;
    let (mut mx, mut my, mut mz) = (0.0, 0.0, 0.0);
    for p in pts {
        mx += p.x;
        my += p.y;
        mz += p.z;
    }
    mx *= inv;
    my *= inv;
    mz *= inv;
    let mut a = [[0.0_f64; 3]; 3];
    for p in pts {
        let d = [p.x - mx, p.y - my, p.z - mz];
        for r in 0..3 {
            for c in 0..3 {
                a[r][c] += d[r] * d[c];
            }
        }
    }
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..20 {
        let (mut p, mut q, mut best) = (0usize, 1usize, a[0][1].abs());
        if a[0][2].abs() > best {
            p = 0;
            q = 2;
            best = a[0][2].abs();
        }
        if a[1][2].abs() > best {
            p = 1;
            q = 2;
            best = a[1][2].abs();
        }
        if best < 1e-12 {
            break;
        }
        let theta = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
        let (s, c) = theta.sin_cos();
        let app = a[p][p];
        let aqq = a[q][q];
        let apq = a[p][q];
        a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
        a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        for r in 0..3 {
            if r != p && r != q {
                let arp = a[r][p];
                let arq = a[r][q];
                a[r][p] = c * arp - s * arq;
                a[p][r] = a[r][p];
                a[r][q] = s * arp + c * arq;
                a[q][r] = a[r][q];
            }
        }
        for r in 0..3 {
            let vrp = v[r][p];
            let vrq = v[r][q];
            v[r][p] = c * vrp - s * vrq;
            v[r][q] = s * vrp + c * vrq;
        }
    }
    let mut min_k = 0usize;
    if a[1][1] < a[min_k][min_k] {
        min_k = 1;
    }
    if a[2][2] < a[min_k][min_k] {
        min_k = 2;
    }
    v[2][min_k].abs() < MAX_NORMAL_Z
}

#[allow(clippy::too_many_arguments)]
fn refine_and_merge(
    seeds: &[GlassPlane],
    sensors: &[Option<[f64; 3]>],
    halos: &[[f32; AZ_BINS]],
    frame_z_los: &[f64],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    chunks: &[(usize, usize)],
) -> Vec<GlassPlane> {
    let run_chunk = |f0: usize, f1: usize| {
        let mut per_plane: Vec<Vec<SpecPt>> = (0..seeds.len()).map(|_| Vec::new()).collect();
        let spec_min2 = SPEC_MIN_R_M * SPEC_MIN_R_M;
        let spec_max2 = SPEC_MAX_R_M * SPEC_MAX_R_M;
        for f in f0..f1 {
            let Some(o) = sensors[f] else {
                continue;
            };
            let z_lo = frame_z_los[f];
            let z_hi = o[2] + Z_ABOVE_M;
            let span = frame_spans[f];
            let halo = &halos[f];
            for idx in span.0..span.1 {
                let p = &source[idx];
                if !finite_pt(p) {
                    continue;
                }
                if mask[idx] != 0 && (!p.intensity.is_finite() || p.intensity < MIN_PROM_INT) {
                    continue;
                }
                let (px, py, pz) = (p.x as f64, p.y as f64, p.z as f64);
                if !(pz > z_lo && pz < z_hi) {
                    continue;
                }
                let dx = px - o[0];
                let dy = py - o[1];
                let r2 = dx * dx + dy * dy;
                if r2 < spec_min2 || r2 > spec_max2 {
                    continue;
                }
                // Filter against seed planes FIRST (2 multiplies + 1 add) before computing
                // expensive `sqrt()` + `atan2()` halo lookup on the ~1% surviving points.
                let mut halo_ok: Option<bool> = None;
                for (k, pl) in seeds.iter().enumerate() {
                    if pl.sd(px, py).abs() <= REFINE_INLIER_M {
                        let s = pl.lat(px, py);
                        if s >= pl.s_min - REFINE_EXTEND_M && s <= pl.s_max + REFINE_EXTEND_M {
                            let ok = *halo_ok.get_or_insert_with(|| {
                                let r = r2.sqrt() as f32;
                                let b = az_bin(dx, dy);
                                halo[b] >= r + BEHIND_GAP_M as f32
                            });
                            if !ok {
                                break;
                            }
                            per_plane[k].push(SpecPt {
                                x: px,
                                y: py,
                                z: pz,
                                rx: 0.0,
                                ry: 0.0,
                                frame: f,
                            });
                        }
                    }
                }
            }
        }
        per_plane
    };

    let parts: Vec<_> = if chunks.len() <= 1 {
        vec![run_chunk(0, frame_spans.len())]
    } else {
        std::thread::scope(|scope| {
            let handles: Vec<_> = chunks
                .iter()
                .map(|&(f0, f1)| scope.spawn(move || run_chunk(f0, f1)))
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        })
    };

    let mut pooled: Vec<Vec<SpecPt>> = (0..seeds.len()).map(|_| Vec::new()).collect();
    for part in parts {
        for (k, list) in part.into_iter().enumerate() {
            pooled[k].extend(list);
        }
    }

    let mut confirmed = Vec::new();
    for (seed, pts) in seeds.iter().zip(pooled.iter()) {
        if pts.len() < PLANE_MIN_PTS {
            continue;
        }
        let (mut nx, mut ny, mut d) = (seed.nx, seed.ny, seed.d);
        let mut inliers: Vec<usize> = Vec::with_capacity(pts.len());
        for _ in 0..3 {
            inliers.clear();
            for (i, p) in pts.iter().enumerate() {
                if (nx * p.x + ny * p.y - d).abs() <= REFINE_INLIER_M {
                    inliers.push(i);
                }
            }
            if inliers.len() < PLANE_MIN_PTS {
                break;
            }
            if let Some((rn_x, rn_y, rd)) = fit_line_tls(&inliers, pts) {
                // Keep refined normal anchored within 6 deg of the Fresnel specular seed
                // so adjacent furniture/whiteboards cannot skew the glass plane angle.
                if (rn_x * seed.nx + rn_y * seed.ny).abs() < REFINE_MAX_DRIFT_COS {
                    break;
                }
                nx = rn_x;
                ny = rn_y;
                d = rd;
            } else {
                break;
            }
        }
        if inliers.len() < PLANE_MIN_PTS {
            continue;
        }
        let refined = GlassPlane {
            nx,
            ny,
            d,
            s_min: 0.0,
            s_max: 0.0,
            z_min: 0.0,
            z_max: 0.0,
            support: inliers.len(),
            from_lidar: true,
            external_confirmed: false,
            from_door_hint: false,
        }
        .canon();
        for seg in split_segments(&inliers, pts, &refined, PLANE_MIN_PTS) {
            let seg_pts: Vec<SpecPt> = inliers
                .iter()
                .map(|&i| pts[i])
                .filter(|p| {
                    let s = seg.lat(p.x, p.y);
                    s >= seg.s_min - 1e-6 && s <= seg.s_max + 1e-6
                })
                .collect();
            if is_vertical_3d(&seg_pts) {
                confirmed.push(seg);
            }
        }
    }
    filter_aligned_planes(merge_planes(confirmed), source, mask, chunks.len())
}

/// Validates each candidate plane once at the end of Stage 1 by checking that its
/// local 0.60 m wall-band surface windows (within +/-0.16 m, wide enough to reveal
/// skewed bridge chords) align within 8 deg of `(pl.nx, pl.ny)`.
fn filter_aligned_planes(
    planes: Vec<GlassPlane>,
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    workers: usize,
) -> Vec<GlassPlane> {
    const WIN_LEN_M: f64 = 0.60;
    const INV_WIN_LEN: f64 = 1.0 / WIN_LEN_M;
    const WIN_SD_M: f64 = 0.16;
    const WIN_ALIGN_COS: f64 = 0.990_268_068_741_570_4; // cos(8 deg)

    if planes.is_empty() {
        return planes;
    }

    #[derive(Clone, Copy, Default)]
    struct WinCov {
        sx: f64,
        sy: f64,
        sxx: f64,
        sxy: f64,
        syy: f64,
        cnt: u32,
    }

    let win_lens: Vec<usize> = planes
        .iter()
        .map(|pl| (((pl.s_max - pl.s_min) * INV_WIN_LEN).ceil() as usize).clamp(1, 100))
        .collect();

    let accum_range = |start: usize, end: usize| -> Vec<Vec<WinCov>> {
        let mut wins_all: Vec<Vec<WinCov>> =
            win_lens.iter().map(|&n| vec![WinCov::default(); n]).collect();
        for idx in start..end {
            let p = &source[idx];
            if !finite_pt(p) {
                continue;
            }
            if mask[idx] != 0 && (!p.intensity.is_finite() || p.intensity < MIN_PROM_INT) {
                continue;
            }
            let (px, py, pz) = (p.x as f64, p.y as f64, p.z as f64);
            for (pl, wins) in planes.iter().zip(wins_all.iter_mut()) {
                if pz < pl.z_min - 0.15 || pz > pl.z_max + 0.15 {
                    continue;
                }
                if pl.sd(px, py).abs() > WIN_SD_M {
                    continue;
                }
                let s = pl.lat(px, py);
                if s < pl.s_min - 0.08 || s > pl.s_max + 0.08 {
                    continue;
                }
                let wf = fast_floor_i64((s - pl.s_min) * INV_WIN_LEN);
                let w = wf.clamp(0, (wins.len() - 1) as i64) as usize;
                let wc = &mut wins[w];
                wc.sx += px;
                wc.sy += py;
                wc.sxx += px * px;
                wc.sxy += px * py;
                wc.syy += py * py;
                wc.cnt = wc.cnt.saturating_add(1);
            }
        }
        wins_all
    };

    let all_wins: Vec<Vec<WinCov>> = if workers > 1 && source.len() >= 32_768 {
        let chunk = source.len().div_ceil(workers);
        let parts: Vec<Vec<Vec<WinCov>>> = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..source.len())
                .step_by(chunk)
                .map(|start| {
                    let end = (start + chunk).min(source.len());
                    scope.spawn(move || accum_range(start, end))
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        let mut merged: Vec<Vec<WinCov>> =
            win_lens.iter().map(|&n| vec![WinCov::default(); n]).collect();
        for part in parts {
            for (dst_p, src_p) in merged.iter_mut().zip(part.into_iter()) {
                for (d, s) in dst_p.iter_mut().zip(src_p.into_iter()) {
                    d.sx += s.sx;
                    d.sy += s.sy;
                    d.sxx += s.sxx;
                    d.sxy += s.sxy;
                    d.syy += s.syy;
                    d.cnt = d.cnt.saturating_add(s.cnt);
                }
            }
        }
        merged
    } else {
        accum_range(0, source.len())
    };

    planes
        .into_iter()
        .zip(all_wins)
        .filter_map(|(pl, wins)| {
            let mut pop = 0usize;
            let mut aligned = 0usize;
            for wc in &wins {
                if wc.cnt < 8 {
                    continue;
                }
                pop += 1;
                let inv = 1.0 / wc.cnt as f64;
                let mx = wc.sx * inv;
                let my = wc.sy * inv;
                let cxx = (wc.sxx - wc.cnt as f64 * mx * mx).max(0.0);
                let cxy = wc.sxy - wc.cnt as f64 * mx * my;
                let cyy = (wc.syy - wc.cnt as f64 * my * my).max(0.0);
                let diff = cxx - cyy;
                let disc = (diff * diff + 4.0 * cxy * cxy).sqrt();
                let lam_min = 0.5 * (cxx + cyy - disc).max(0.0);
                let lam_max = 0.5 * (cxx + cyy + disc);
                if lam_max >= 9.0 * lam_min.max(1e-6) {
                    if let Some((lnx, lny)) = min_eigvec_2d(cxx, cxy, cyy) {
                        if (lnx * pl.nx + lny * pl.ny).abs() >= WIN_ALIGN_COS {
                            aligned += 1;
                        }
                    }
                }
            }
            (pop > 0 && aligned > 0 && aligned * 5 >= pop * 2).then_some(pl)
        })
        .collect()
}

fn plane_endpoints(pl: &GlassPlane) -> ([f64; 2], [f64; 2]) {
    let tx = -pl.ny;
    let ty = pl.nx;
    let bx = pl.d * pl.nx;
    let by = pl.d * pl.ny;
    (
        [bx + pl.s_min * tx, by + pl.s_min * ty],
        [bx + pl.s_max * tx, by + pl.s_max * ty],
    )
}

fn intervals_overlap(a0: f64, a1: f64, b0: f64, b1: f64, pad: f64) -> bool {
    a1 + pad >= b0 && b1 + pad >= a0
}

fn merge_planes(mut planes: Vec<GlassPlane>) -> Vec<GlassPlane> {
    let mut changed = true;
    while changed {
        changed = false;
        let mut i = 0usize;
        while i < planes.len() {
            let mut j = i + 1;
            while j < planes.len() {
                let a = planes[i];
                let mut b = planes[j];
                let dot = a.nx * b.nx + a.ny * b.ny;
                if dot.abs() >= MERGE_COS {
                    if dot < 0.0 {
                        b.nx = -b.nx;
                        b.ny = -b.ny;
                        b.d = -b.d;
                        let (lo, hi) = (b.s_min, b.s_max);
                        b.s_min = -hi;
                        b.s_max = -lo;
                    }
                    let (a0, a1) = plane_endpoints(&a);
                    let (b0, b1) = plane_endpoints(&b);
                    let ma = [0.5 * (a0[0] + a1[0]), 0.5 * (a0[1] + a1[1])];
                    let mb = [0.5 * (b0[0] + b1[0]), 0.5 * (b0[1] + b1[1])];
                    let off_ok = a.sd(mb[0], mb[1]).abs() < MERGE_OFF_M
                        && b.sd(ma[0], ma[1]).abs() < MERGE_OFF_M;
                    let bs0 = a.lat(b0[0], b0[1]);
                    let bs1 = a.lat(b1[0], b1[1]);
                    let s_ok = intervals_overlap(
                        a.s_min,
                        a.s_max,
                        bs0.min(bs1),
                        bs0.max(bs1),
                        MERGE_SPAN_M,
                    );
                    let z_ok =
                        intervals_overlap(a.z_min, a.z_max, b.z_min, b.z_max, MERGE_SPAN_M);
                    if off_ok && s_ok && z_ok {
                        let wa = a.support as f64;
                        let wb = b.support as f64;
                        let nx_raw = wa * a.nx + wb * b.nx;
                        let ny_raw = wa * a.ny + wb * b.ny;
                        let norm = nx_raw.hypot(ny_raw);
                        if norm > 1e-12 {
                            let nx = nx_raw / norm;
                            let ny = ny_raw / norm;
                            let d = (wa * a.d + wb * b.d) / (wa + wb);
                            let mut merged = GlassPlane {
                                nx,
                                ny,
                                d,
                                s_min: 0.0,
                                s_max: 0.0,
                                z_min: a.z_min.min(b.z_min),
                                z_max: a.z_max.max(b.z_max),
                                support: a.support + b.support,
                                from_lidar: a.from_lidar || b.from_lidar,
                                external_confirmed: a.external_confirmed || b.external_confirmed,
                                from_door_hint: a.from_door_hint || b.from_door_hint,
                            };
                            let mut s_lo = f64::INFINITY;
                            let mut s_hi = f64::NEG_INFINITY;
                            for ep in [a0, a1, b0, b1] {
                                let s = merged.lat(ep[0], ep[1]);
                                s_lo = s_lo.min(s);
                                s_hi = s_hi.max(s);
                            }
                            merged.s_min = s_lo;
                            merged.s_max = s_hi;
                            planes[i] = merged.canon();
                            planes.swap_remove(j);
                            changed = true;
                            continue;
                        }
                    }
                }
                j += 1;
            }
            i += 1;
        }
    }
    planes.sort_by(|a, b| {
        b.support
            .cmp(&a.support)
            .then_with(|| a.d.total_cmp(&b.d))
            .then_with(|| a.s_min.total_cmp(&b.s_min))
    });
    planes
}

fn build_kept_voxels(
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    frame_spans: &[(usize, usize)],
    chunks: &[(usize, usize)],
) -> FastHashSet<u64> {
    let scan_range = |pt0: usize, pt1: usize| {
        let mut local = fast_set_with_capacity::<u64>(((pt1 - pt0) / 4).clamp(64, 1 << 18));
        for idx in pt0..pt1 {
            if mask[idx] != 0 {
                continue;
            }
            let p = &source[idx];
            if !finite_pt(p) {
                continue;
            }
            if let Some(vk) = vox_key([p.x as f64, p.y as f64, p.z as f64]) {
                local.insert(vk);
            }
        }
        local
    };
    if chunks.len() <= 1 {
        return scan_range(0, source.len());
    }
    let parts: Vec<_> = std::thread::scope(|scope| {
        let handles: Vec<_> = chunks
            .iter()
            .map(|&(f0, f1)| {
                let pt0 = frame_spans[f0].0;
                let pt1 = frame_spans[f1 - 1].1;
                scope.spawn(move || scan_range(pt0, pt1))
            })
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let total: usize = parts.iter().map(FastHashSet::len).sum();
    let mut merged = fast_set_with_capacity::<u64>(total.min(1 << 21));
    for set in parts {
        merged.extend(set);
    }
    merged
}

const BARRIER_STEP_M: f64 = 0.08;

struct PlaneCrossMeta {
    sensor_zs: Vec<f64>,
    hit_cols: FastHashSet<i32>,
}

fn collect_cands(
    planes: &[GlassPlane],
    sensors: &[Option<[f64; 3]>],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    chunks: &[(usize, usize)],
) -> (Vec<FastHashMap<u64, CandVox>>, Vec<PlaneCrossMeta>) {
    let run_chunk = |f0: usize, f1: usize| {
        let mut hits: Vec<Vec<(u64, u8, [f64; 3], usize)>> =
            (0..planes.len()).map(|_| Vec::new()).collect();
        let mut cross_zs: Vec<Vec<f64>> = (0..planes.len()).map(|_| Vec::new()).collect();
        let mut hit_cols: Vec<FastHashSet<i32>> = (0..planes.len())
            .map(|_| fast_set_with_capacity(32))
            .collect();
        let mut frame_hit = vec![false; planes.len()];
        for f in f0..f1 {
            let Some(o) = sensors[f] else {
                continue;
            };
            frame_hit.fill(false);
            let span = frame_spans[f];
            for idx in span.0..span.1 {
                if mask[idx] != 0 {
                    continue;
                }
                let q = &source[idx];
                if !finite_pt(q) {
                    continue;
                }
                let p = [q.x as f64, q.y as f64, q.z as f64];
                let mut vk_opt = None;
                for (k, pl) in planes.iter().enumerate() {
                    if let Some((pos_side, sh)) = pl.ray_crosses(o, p) {
                        let vk = match vk_opt {
                            Some(v) => v,
                            None => match vox_key(p) {
                                Some(v) => {
                                    vk_opt = Some(v);
                                    v
                                }
                                None => break,
                            },
                        };
                        let side_bit = if pos_side { 2u8 } else { 1u8 };
                        hits[k].push((vk, side_bit, p, idx));
                        hit_cols[k].insert((sh / BARRIER_STEP_M).round() as i32);
                        frame_hit[k] = true;
                    }
                }
            }
            for (k, &crossed) in frame_hit.iter().enumerate() {
                if crossed {
                    cross_zs[k].push(o[2]);
                }
            }
        }
        (hits, cross_zs, hit_cols)
    };

    let parts: Vec<_> = if chunks.len() <= 1 {
        vec![run_chunk(0, frame_spans.len())]
    } else {
        std::thread::scope(|scope| {
            let handles: Vec<_> = chunks
                .iter()
                .map(|&(f0, f1)| scope.spawn(move || run_chunk(f0, f1)))
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        })
    };

    let mut maps: Vec<FastHashMap<u64, CandVox>> = (0..planes.len())
        .map(|_| fast_map_with_capacity(64))
        .collect();
    let mut metas: Vec<PlaneCrossMeta> = (0..planes.len())
        .map(|_| PlaneCrossMeta {
            sensor_zs: Vec::new(),
            hit_cols: fast_set_with_capacity(32),
        })
        .collect();
    for (part_hits, part_zs, part_cols) in parts {
        for (k, list) in part_hits.into_iter().enumerate() {
            let cmap = &mut maps[k];
            for (vk, side_bit, p, idx) in list {
                let entry = cmap.entry(vk).or_insert_with(|| CandVox {
                    sum: [0.0; 3],
                    count: 0,
                    side_mask: 0,
                    direct: false,
                    pts: Vec::new(),
                });
                entry.sum[0] += p[0];
                entry.sum[1] += p[1];
                entry.sum[2] += p[2];
                entry.count += 1;
                entry.side_mask |= side_bit;
                // Seen through the plane from both sides => real space.
                if entry.side_mask == 3 {
                    entry.direct = true;
                }
                entry.pts.push(idx);
            }
        }
        for (k, zs) in part_zs.into_iter().enumerate() {
            metas[k].sensor_zs.extend(zs);
        }
        for (k, cols) in part_cols.into_iter().enumerate() {
            metas[k].hit_cols.extend(cols);
        }
    }
    (maps, metas)
}

#[allow(clippy::too_many_arguments)]
fn mark_direct_views(
    planes: &[GlassPlane],
    sensors: &[Option<[f64; 3]>],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    chunks: &[(usize, usize)],
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    cand_maps: &mut [FastHashMap<u64, CandVox>],
) {
    let cand_ref: &[FastHashMap<u64, CandVox>] = cand_maps;
    let run_chunk = |f0: usize, f1: usize| {
        let mut seen: Vec<FastHashSet<u64>> = (0..planes.len())
            .map(|_| fast_set_with_capacity(32))
            .collect();
        for f in f0..f1 {
            let Some(o) = sensors[f] else {
                continue;
            };
            let span = frame_spans[f];
            for idx in span.0..span.1 {
                if mask[idx] != 0 {
                    continue;
                }
                let q = &source[idx];
                if !finite_pt(q) {
                    continue;
                }
                let p = [q.x as f64, q.y as f64, q.z as f64];
                if p[0] < bbox_min[0]
                    || p[0] > bbox_max[0]
                    || p[1] < bbox_min[1]
                    || p[1] > bbox_max[1]
                    || p[2] < bbox_min[2]
                    || p[2] > bbox_max[2]
                {
                    continue;
                }
                let Some(vk) = vox_key(p) else {
                    continue;
                };
                for (k, pl) in planes.iter().enumerate() {
                    if let Some(cv) = cand_ref[k].get(&vk) {
                        if !cv.direct && pl.ray_crosses(o, p).is_none() {
                            seen[k].insert(vk);
                        }
                    }
                }
            }
        }
        seen
    };

    let parts: Vec<_> = if chunks.len() <= 1 {
        vec![run_chunk(0, frame_spans.len())]
    } else {
        std::thread::scope(|scope| {
            let handles: Vec<_> = chunks
                .iter()
                .map(|&(f0, f1)| scope.spawn(move || run_chunk(f0, f1)))
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        })
    };

    for part in parts {
        for (k, set) in part.into_iter().enumerate() {
            let cmap = &mut cand_maps[k];
            for vk in set {
                if let Some(cv) = cmap.get_mut(&vk) {
                    cv.direct = true;
                }
            }
        }
    }
}

fn has_mirror_match(
    plane: &GlassPlane,
    cv: &CandVox,
    kept_voxels: &FastHashSet<u64>,
) -> bool {
    if cv.side_mask == 0 || cv.side_mask == 3 {
        return false;
    }
    let sd_sign = if cv.side_mask == 2 { 1.0 } else { -1.0 };
    let inv = 1.0 / cv.count as f64;
    let p = [cv.sum[0] * inv, cv.sum[1] * inv, cv.sum[2] * inv];
    let sd = plane.sd(p[0], p[1]);
    let mp = [
        p[0] - 2.0 * sd * plane.nx,
        p[1] - 2.0 * sd * plane.ny,
        p[2],
    ];
    let (Some(mx), Some(my), Some(mz)) = (cell(mp[0]), cell(mp[1]), cell(mp[2])) else {
        return false;
    };
    if kept_voxels.contains(&pack_voxel(mx, my, mz)) {
        return plane.sd(mp[0], mp[1]) * sd_sign > MIRROR_CLEAR_M;
    }
    for dx in -1..=1 {
        let nx = mx + dx;
        if nx.abs() > MAX_CELL {
            continue;
        }
        let cx = (nx as f64 + 0.5) * VOXEL_M;
        for dy in -1..=1 {
            let ny = my + dy;
            if ny.abs() > MAX_CELL {
                continue;
            }
            let cy = (ny as f64 + 0.5) * VOXEL_M;
            if plane.sd(cx, cy) * sd_sign <= MIRROR_CLEAR_M {
                continue;
            }
            for dz in -1..=1 {
                let nz = mz + dz;
                if nz.abs() > MAX_CELL {
                    continue;
                }
                if kept_voxels.contains(&pack_voxel(nx, ny, nz)) {
                    return true;
                }
            }
        }
    }
    false
}

fn downsample_specs(specs: &[SpecPt]) -> Vec<SpecPt> {
    if specs.len() <= SPEC_DS_TRIGGER {
        return specs.to_vec();
    }
    let mut seen: FastHashMap<(u64, usize), ([f64; 3], [f64; 2], u32, usize)> =
        fast_map_with_capacity(specs.len().min(32_768));
    for p in specs {
        let (Some(ix), Some(iy), Some(iz)) = (
            quant_cell(p.x, SPEC_DS_VOXEL_M),
            quant_cell(p.y, SPEC_DS_VOXEL_M),
            quant_cell(p.z, SPEC_DS_VOXEL_M),
        ) else {
            continue;
        };
        let key = (pack_voxel(ix, iy, iz), p.frame / 5);
        let entry = seen.entry(key).or_insert(([0.0; 3], [0.0; 2], 0, p.frame));
        entry.0[0] += p.x;
        entry.0[1] += p.y;
        entry.0[2] += p.z;
        entry.1[0] += p.rx;
        entry.1[1] += p.ry;
        entry.2 += 1;
    }
    let mut out = Vec::with_capacity(seen.len());
    for (sum, rsum, cnt, frame) in seen.into_values() {
        let inv = 1.0 / cnt as f64;
        let rnorm = rsum[0].hypot(rsum[1]).max(1e-9);
        out.push(SpecPt {
            x: sum[0] * inv,
            y: sum[1] * inv,
            z: sum[2] * inv,
            rx: rsum[0] / rnorm,
            ry: rsum[1] / rnorm,
            frame,
        });
    }
    // Sort deterministically so RANSAC seed draws do not depend on HashMap iteration order.
    out.sort_by(|a, b| {
        a.frame
            .cmp(&b.frame)
            .then_with(|| a.x.total_cmp(&b.x))
            .then_with(|| a.y.total_cmp(&b.y))
            .then_with(|| a.z.total_cmp(&b.z))
    });
    out
}

fn on_any_plane(p: [f64; 3], planes: &[GlassPlane]) -> bool {
    for pl in planes {
        if pl.sd(p[0], p[1]).abs() <= PLANE_PROTECT_M {
            let s = pl.lat(p[0], p[1]);
            if s >= pl.s_min - PLANE_PROTECT_PAD_M
                && s <= pl.s_max + PLANE_PROTECT_PAD_M
                && p[2] >= pl.z_min - PLANE_PROTECT_PAD_M
                && p[2] <= pl.z_max + PLANE_PROTECT_PAD_M
            {
                return true;
            }
        }
    }
    false
}

/// Tight surface tolerance used when restoring DUFO-masked points directly on a glass plane.
fn on_glass_surface(p: [f64; 3], planes: &[GlassPlane]) -> bool {
    for pl in planes {
        if pl.sd(p[0], p[1]).abs() <= PLANE_INLIER_M {
            let s = pl.lat(p[0], p[1]);
            if s >= pl.s_min - 0.05
                && s <= pl.s_max + 0.05
                && p[2] >= pl.z_min - 0.15
                && p[2] <= pl.z_max + 0.15
            {
                return true;
            }
        }
    }
    false
}

fn build_glass_barrier_records(
    planes: &[GlassPlane],
    cross_meta: &[PlaneCrossMeta],
    sensors: &[Option<[f64; 3]>],
) -> Vec<GlassBarrierRecord> {
    const MAX_TRAJ_STEP_XY_M: f64 = 2.50;
    const DOOR_HALF_WIDTH_M: f64 = 0.65;
    const MIN_WALL_SLIVER_M: f64 = 0.35;
    const SINGLE_DOOR_MAX_SPAN_M: f64 = 1.80;
    let mut out = Vec::with_capacity(planes.len());
    let mut next_id = 0usize;
    for (pl, meta) in planes.iter().zip(cross_meta.iter()) {
        let missing_ray = meta.hit_cols.is_empty() || meta.sensor_zs.is_empty();
        if (missing_ray && !pl.external_confirmed) || pl.s_max <= pl.s_min {
            continue;
        }
        let (z_lo, z_hi) = if !meta.sensor_zs.is_empty() {
            let mut zs = meta.sensor_zs.clone();
            zs.sort_by(|a, b| a.total_cmp(b));
            let local_sz = zs[zs.len() / 2];
            (
                pl.z_min.min(local_sz - 0.35).max(local_sz - 0.55),
                pl.z_max.max(local_sz + 0.65).min(local_sz + Z_ABOVE_M),
            )
        } else {
            (pl.z_min, pl.z_max)
        };
        if z_hi <= z_lo {
            continue;
        }
        // Collect lateral doorway intervals where the mapping trajectory crossed this plane.
        let mut door_spans: Vec<(f64, f64)> = Vec::new();
        let mut prev_o: Option<[f64; 3]> = None;
        for &o_opt in sensors {
            let Some(o) = o_opt else {
                prev_o = None;
                continue;
            };
            if let Some(o0) = prev_o {
                let dxy = (o[0] - o0[0]).hypot(o[1] - o0[1]);
                let z_overlap = o0[2].min(o[2]) <= z_hi + 0.45 && o0[2].max(o[2]) >= z_lo - 0.45;
                if dxy <= MAX_TRAJ_STEP_XY_M && z_overlap {
                    let sd0 = pl.sd(o0[0], o0[1]);
                    let sd1 = pl.sd(o[0], o[1]);
                    if sd0 * sd1 <= 0.0 && (sd0 - sd1).abs() > 1e-9 {
                        let t = sd0 / (sd0 - sd1);
                        let cx = o0[0] + t * (o[0] - o0[0]);
                        let cy = o0[1] + t * (o[1] - o0[1]);
                        let s_hit = pl.lat(cx, cy);
                        if s_hit >= pl.s_min - 0.35 && s_hit <= pl.s_max + 0.35 {
                            let lo = (s_hit - DOOR_HALF_WIDTH_M).max(pl.s_min);
                            let hi = (s_hit + DOOR_HALF_WIDTH_M).min(pl.s_max);
                            if hi > lo + 0.20 {
                                door_spans.push((lo, hi));
                            }
                        }
                    }
                }
            }
            prev_o = Some(o);
        }
        let tx = -pl.ny;
        let ty = pl.nx;
        let source = match (pl.from_lidar, pl.external_confirmed) {
            (true, true) => "fused",
            (true, false) => "lidar",
            (false, true) => "rgbd",
            (false, false) => "manual",
        };
        let mut push_seg = |s0: f64, s1: f64, kind: GlassBarrierKind| {
            if s1 - s0 < 0.25 {
                return;
            }
            out.push(GlassBarrierRecord {
                id: format!("glass_{next_id}"),
                kind,
                p0: [pl.d * pl.nx + s0 * tx, pl.d * pl.ny + s0 * ty],
                p1: [pl.d * pl.nx + s1 * tx, pl.d * pl.ny + s1 * ty],
                z_min: z_lo,
                z_max: z_hi,
                source: source.to_owned(),
            });
            next_id += 1;
        };
        if door_spans.is_empty() {
            // Vision-tagged closed glass doors (e.g. Trans10K glass_door) persist as openable
            // doors even when the robot could not traverse them during mapping.
            let kind = if pl.from_door_hint && (pl.s_max - pl.s_min) <= 2.40 {
                GlassBarrierKind::Door
            } else {
                GlassBarrierKind::Wall
            };
            push_seg(pl.s_min, pl.s_max, kind);
            continue;
        }
        if pl.s_max - pl.s_min <= SINGLE_DOOR_MAX_SPAN_M {
            push_seg(pl.s_min, pl.s_max, GlassBarrierKind::Door);
            continue;
        }
        door_spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut merged: Vec<(f64, f64)> = Vec::new();
        for (lo, hi) in door_spans {
            if let Some(last) = merged.last_mut() {
                if lo <= last.1 + MIN_WALL_SLIVER_M {
                    last.1 = last.1.max(hi);
                    continue;
                }
            }
            merged.push((lo, hi));
        }
        let mut cur = pl.s_min;
        for (idx_d, &(mut d0, mut d1)) in merged.iter().enumerate() {
            if d0 - cur < MIN_WALL_SLIVER_M {
                d0 = cur;
            } else {
                push_seg(cur, d0, GlassBarrierKind::Wall);
            }
            if idx_d + 1 == merged.len() && pl.s_max - d1 < MIN_WALL_SLIVER_M {
                d1 = pl.s_max;
            }
            push_seg(d0, d1, GlassBarrierKind::Door);
            cur = d1;
        }
        if pl.s_max - cur >= MIN_WALL_SLIVER_M {
            push_seg(cur, pl.s_max, GlassBarrierKind::Wall);
        }
    }
    out
}

fn synthesize_glass_barriers(
    planes: &[GlassPlane],
    cross_meta: &[PlaneCrossMeta],
    sensors: &[Option<[f64; 3]>],
    source: &[LtMapDufoPointXyzi],
    mask: &[u8],
    kept_voxels: &FastHashSet<u64>,
) -> Vec<LtMapPointXyz> {
    const SUPPORT_RADIUS_COLS: usize = 2; // +/-0.16 m along s
    const RAY_RADIUS_COLS: i32 = 5; // +/-0.40 m along s
    const POSE_OVERLAP_SD_M: f64 = 0.25;
    const POSE_CLEAR_S_M: f64 = 0.45;
    const CROSS_CLEAR_S_M: f64 = 0.65;
    const MAX_TRAJ_STEP_XY_M: f64 = 2.50;

    // Stage 1 already guarantees every plane is a real, Fresnel-verified, aligned vertical
    // glass/mirror surface; Stage 2 only enforces local floor Z, robot trajectory clearance,
    // and column-level support + ray-through so open doorways stay open.
    struct PlaneSpec {
        active: bool,
        n_s: usize,
        z_lo: f64,
        z_hi: f64,
        support_cols: Vec<bool>,
        traj_blocked: Vec<bool>,
    }

    let mut specs: Vec<PlaneSpec> = Vec::with_capacity(planes.len());
    for (pl, meta) in planes.iter().zip(cross_meta.iter()) {
        let missing_ray = meta.hit_cols.is_empty() || meta.sensor_zs.is_empty();
        if (missing_ray && !pl.external_confirmed) || pl.s_max <= pl.s_min {
            specs.push(PlaneSpec {
                active: false,
                n_s: 0,
                z_lo: 0.0,
                z_hi: 0.0,
                support_cols: Vec::new(),
                traj_blocked: Vec::new(),
            });
            continue;
        }
        let (z_lo, z_hi) = if !meta.sensor_zs.is_empty() {
            let mut zs = meta.sensor_zs.clone();
            zs.sort_by(|a, b| a.total_cmp(b));
            let local_sz = zs[zs.len() / 2];
            (
                pl.z_min.min(local_sz - 0.35).max(local_sz - 0.55),
                pl.z_max.max(local_sz + 0.65).min(local_sz + Z_ABOVE_M),
            )
        } else {
            (pl.z_min, pl.z_max)
        };
        if z_hi <= z_lo {
            specs.push(PlaneSpec {
                active: false,
                n_s: 0,
                z_lo,
                z_hi,
                support_cols: Vec::new(),
                traj_blocked: Vec::new(),
            });
            continue;
        }
        let n_s = (((pl.s_max - pl.s_min) / BARRIER_STEP_M).ceil() as usize).min(500);
        let mut traj_blocked = vec![false; n_s + 1];
        let mark_s_range = |blocked: &mut [bool], s_center: f64, half_w: f64| {
            let lo = ((s_center - half_w - pl.s_min) / BARRIER_STEP_M).floor() as isize;
            let hi = ((s_center + half_w - pl.s_min) / BARRIER_STEP_M).ceil() as isize;
            let c0 = lo.max(0) as usize;
            let c1 = hi.min(n_s as isize) as usize;
            if c0 <= c1 && hi >= 0 && lo <= n_s as isize {
                for b in &mut blocked[c0..=c1] {
                    *b = true;
                }
            }
        };

        let mut prev_o: Option<[f64; 3]> = None;
        for &o_opt in sensors {
            let Some(o) = o_opt else {
                prev_o = None;
                continue;
            };
            if o[2] >= z_lo - 0.45 && o[2] <= z_hi + 0.45 && pl.sd(o[0], o[1]).abs() <= POSE_OVERLAP_SD_M {
                mark_s_range(&mut traj_blocked, pl.lat(o[0], o[1]), POSE_CLEAR_S_M);
            }
            if let Some(o0) = prev_o {
                let dxy = (o[0] - o0[0]).hypot(o[1] - o0[1]);
                let z_overlap = o0[2].min(o[2]) <= z_hi + 0.45 && o0[2].max(o[2]) >= z_lo - 0.45;
                if dxy <= MAX_TRAJ_STEP_XY_M && z_overlap {
                    let sd0 = pl.sd(o0[0], o0[1]);
                    let sd1 = pl.sd(o[0], o[1]);
                    if sd0 * sd1 <= 0.0 && (sd0 - sd1).abs() > 1e-9 {
                        let t = sd0 / (sd0 - sd1);
                        let cx = o0[0] + t * (o[0] - o0[0]);
                        let cy = o0[1] + t * (o[1] - o0[1]);
                        mark_s_range(&mut traj_blocked, pl.lat(cx, cy), CROSS_CLEAR_S_M);
                    }
                }
            }
            prev_o = Some(o);
        }

        specs.push(PlaneSpec {
            active: true,
            n_s,
            z_lo,
            z_hi,
            support_cols: vec![pl.external_confirmed; n_s + 1],
            traj_blocked,
        });
    }

    if !specs.iter().any(|s| s.active) {
        return Vec::new();
    }

    // Mark lateral columns that carry real on-plane support (frosted header, kickplate,
    // frame, or Fresnel peak) so open doorway gaps bridged by SEG_GAP_M remain open.
    for (idx, p) in source.iter().enumerate() {
        if mask[idx] != 0 || !finite_pt(p) {
            continue;
        }
        let (px, py, pz) = (p.x as f64, p.y as f64, p.z as f64);
        for (pl, sp) in planes.iter().zip(specs.iter_mut()) {
            if !sp.active || pz < sp.z_lo || pz > sp.z_hi {
                continue;
            }
            if pl.sd(px, py).abs() > PLANE_INLIER_M {
                continue;
            }
            let s = pl.lat(px, py);
            if s < pl.s_min - BARRIER_STEP_M || s > pl.s_max + BARRIER_STEP_M {
                continue;
            }
            let col = ((s - pl.s_min) / BARRIER_STEP_M).round().clamp(0.0, sp.n_s as f64) as usize;
            let c0 = col.saturating_sub(SUPPORT_RADIUS_COLS);
            let c1 = (col + SUPPORT_RADIUS_COLS).min(sp.n_s);
            for b in &mut sp.support_cols[c0..=c1] {
                *b = true;
            }
        }
    }

    let mut out = Vec::new();
    for ((pl, meta), sp) in planes.iter().zip(cross_meta.iter()).zip(specs.iter()) {
        if !sp.active {
            continue;
        }
        let tx = -pl.ny;
        let ty = pl.nx;
        let n_z = (((sp.z_hi - sp.z_lo) / BARRIER_STEP_M).ceil() as usize).min(60);
        for is in 0..=sp.n_s {
            if sp.traj_blocked[is] || !sp.support_cols[is] {
                continue;
            }
            let s = (pl.s_min + is as f64 * BARRIER_STEP_M).min(pl.s_max);
            let q_col = (s / BARRIER_STEP_M).round() as i32;
            let has_ray = pl.external_confirmed
                || (-RAY_RADIUS_COLS..=RAY_RADIUS_COLS)
                    .any(|off| meta.hit_cols.contains(&(q_col + off)));
            if !has_ray {
                continue;
            }
            let wx = pl.d * pl.nx + s * tx;
            let wy = pl.d * pl.ny + s * ty;
            for iz in 0..=n_z {
                let wz = (sp.z_lo + iz as f64 * BARRIER_STEP_M).min(sp.z_hi);
                if let Some(vk) = vox_key([wx, wy, wz]) {
                    if kept_voxels.contains(&vk) {
                        continue;
                    }
                }
                out.push(LtMapPointXyz {
                    x: wx as f32,
                    y: wy as f32,
                    z: wz as f32,
                });
            }
        }
    }
    out
}

fn classify_plane_ghosts(
    plane: &GlassPlane,
    all_planes: &[GlassPlane],
    cand_map: &FastHashMap<u64, CandVox>,
    kept_voxels: &FastHashSet<u64>,
) -> Vec<usize> {
    // 0.15 m 6-connected BFS prevents mirror ghosts from bridging across doorway/floor
    // gaps into directly-observed real rooms (unlike 0.30 m 26-connected cells).
    let mut visited = fast_set_with_capacity::<u64>(cand_map.len());
    let mut queue = VecDeque::new();
    let mut comp_matched: Vec<u64> = Vec::new();
    let mut remove_pts = Vec::new();
    const DIRS: [(i32, i32, i32); 6] = [
        (1, 0, 0),
        (-1, 0, 0),
        (0, 1, 0),
        (0, -1, 0),
        (0, 0, 1),
        (0, 0, -1),
    ];

    for &seed in cand_map.keys() {
        if !visited.insert(seed) {
            continue;
        }
        queue.clear();
        comp_matched.clear();
        queue.push_back(seed);
        let mut tot = 0usize;
        let mut matched = 0usize;
        let mut direct = 0usize;
        while let Some(cur) = queue.pop_front() {
            if let Some(cv) = cand_map.get(&cur) {
                tot += 1;
                if cv.direct {
                    direct += 1;
                } else {
                    let inv = 1.0 / cv.count as f64;
                    let p = [cv.sum[0] * inv, cv.sum[1] * inv, cv.sum[2] * inv];
                    if !on_any_plane(p, all_planes) && has_mirror_match(plane, cv, kept_voxels) {
                        matched += 1;
                        comp_matched.push(cur);
                    }
                }
            }
            let (gx, gy, gz) = unpack_voxel(cur);
            for (ox, oy, oz) in DIRS {
                let (nx, ny, nz) = (gx + ox, gy + oy, gz + oz);
                if nx.abs() > MAX_CELL || ny.abs() > MAX_CELL || nz.abs() > MAX_CELL {
                    continue;
                }
                let nb = pack_voxel(nx, ny, nz);
                if cand_map.contains_key(&nb) && visited.insert(nb) {
                    queue.push_back(nb);
                }
            }
        }
        if tot == 0 {
            continue;
        }
        let match_ratio = matched as f64 / tot as f64;
        let direct_ratio = direct as f64 / tot as f64;
        if matched >= CC_MIN_MATCH
            && match_ratio >= CC_MIN_MATCH_RATIO
            && direct_ratio <= CC_MAX_DIRECT_RATIO
        {
            for vk in &comp_matched {
                if let Some(cv) = cand_map.get(vk) {
                    remove_pts.extend_from_slice(&cv.pts);
                }
            }
        }
    }
    remove_pts
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f64, y: f64, z: f64, intensity: f32) -> LtMapDufoPointXyzi {
        LtMapDufoPointXyzi {
            x: x as f32,
            y: y as f32,
            z: z as f32,
            intensity,
        }
    }

    fn pose_at(tx: f64, ty: f64, tz: f64) -> LtMapDufoPose {
        LtMapDufoPose {
            tx,
            ty,
            tz,
            ..LtMapDufoPose::default()
        }
    }

    fn push_wall_x(out: &mut Vec<LtMapDufoPointXyzi>, x: f64, y0: f64, y1: f64, z0: f64, z1: f64, step: f64, inten: f32) {
        let ny = ((y1 - y0) / step).round() as usize;
        let nz = ((z1 - z0) / step).round() as usize;
        for iy in 0..=ny {
            let y = y0 + iy as f64 * step;
            for iz in 0..=nz {
                let z = z0 + iz as f64 * step;
                out.push(pt(x, y, z, inten));
            }
        }
    }

    fn push_wall_y(out: &mut Vec<LtMapDufoPointXyzi>, y: f64, x0: f64, x1: f64, z0: f64, z1: f64, step: f64, inten: f32) {
        let nx = ((x1 - x0) / step).round() as usize;
        let nz = ((z1 - z0) / step).round() as usize;
        for ix in 0..=nx {
            let x = x0 + ix as f64 * step;
            for iz in 0..=nz {
                let z = z0 + iz as f64 * step;
                out.push(pt(x, y, z, inten));
            }
        }
    }

    fn push_room_a(out: &mut Vec<LtMapDufoPointXyzi>, inten: f32) {
        push_wall_x(out, 0.0, -2.0, 2.0, 0.2, 2.0, 0.14, inten);
        push_wall_y(out, -2.0, 0.0, 2.6, 0.2, 2.0, 0.14, inten);
        push_wall_y(out, 2.0, 0.0, 2.6, 0.2, 2.0, 0.14, inten);
        push_wall_x(out, 1.4, -0.8, -0.1, 0.2, 1.0, 0.14, inten);
    }

    fn build_bundle(
        origins: &[[f64; 3]],
        mut gen_frame: impl FnMut(usize, [f64; 3], &mut Vec<LtMapDufoPointXyzi>, &mut Vec<u8>),
    ) -> (Vec<LtMapDufoPose>, Vec<(usize, usize)>, Vec<LtMapDufoPointXyzi>, Vec<u8>) {
        let mut poses = Vec::with_capacity(origins.len());
        let mut spans = Vec::with_capacity(origins.len());
        let mut source = Vec::new();
        let mut tags = Vec::new();
        for (i, &o) in origins.iter().enumerate() {
            poses.push(pose_at(o[0], o[1], o[2]));
            let start = source.len();
            gen_frame(i, o, &mut source, &mut tags);
            spans.push((start, source.len()));
        }
        (poses, spans, source, tags)
    }

    // Test A: mirror at x=3.0 reflects Room A into virtual Room A' behind it.
    #[test]
    fn removes_mirror_ghost_room() {
        let origins = [[0.8, -0.2, 0.5], [1.0, 0.0, 0.5], [1.1, 0.2, 0.5], [0.9, 0.1, 0.5]];
        let mirror_x = 3.0;
        let (poses, spans, source, tags) = build_bundle(&origins, |_i, _o, pts, tg| {
            let n0 = pts.len();
            push_room_a(pts, 45.0);
            tg.resize(tg.len() + (pts.len() - n0), 1);

            let n1 = pts.len();
            push_wall_x(pts, mirror_x, -1.9, 1.9, 0.1, 2.2, 0.15, 255.0);
            tg.resize(tg.len() + (pts.len() - n1), 3);

            let n2 = pts.len();
            let mut ghost = Vec::new();
            push_room_a(&mut ghost, 40.0);
            for g in ghost {
                pts.push(pt(2.0 * mirror_x - g.x as f64, g.y as f64, g.z as f64, g.intensity));
            }
            tg.resize(tg.len() + (pts.len() - n2), 5);
        });

        let mut mask = vec![0u8; source.len()];
        let stats = mark_vertical_glass_threads(&poses, [0.0; 3], &spans, &source, &mut mask, 2);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert_eq!(stats.planes_found, 1);

        let (mut ghost_tot, mut ghost_rem) = (0usize, 0usize);
        let (mut real_tot, mut real_rem) = (0usize, 0usize);
        for (&t, &m) in tags.iter().zip(mask.iter()) {
            if t == 5 {
                ghost_tot += 1;
                ghost_rem += usize::from(m == 1);
            } else {
                real_tot += 1;
                real_rem += usize::from(m == 1);
            }
        }
        assert!(ghost_tot > 100);
        let recall = ghost_rem as f64 / ghost_tot as f64;
        assert!(recall >= 0.90, "recall={recall:.3} ({ghost_rem}/{ghost_tot})");
        assert_eq!(real_rem, 0, "deleted {real_rem}/{real_tot} real points");
        assert_eq!(stats.removed, ghost_rem as u64);
    }

    // Test B: transparent glass at x=3.0 (Fresnel peak) separates different real Room B.
    #[test]
    fn preserves_real_room_behind_glass() {
        let origins = [[0.8, -0.3, 0.5], [1.0, 0.0, 0.5], [1.1, 0.3, 0.5], [0.9, 0.1, 0.5]];
        let glass_x = 3.0;
        let (poses, spans, source, tags) = build_bundle(&origins, |_i, o, pts, tg| {
            let n0 = pts.len();
            push_room_a(pts, 45.0);
            tg.resize(tg.len() + (pts.len() - n0), 1);

            let n1 = pts.len();
            let mut glass = Vec::new();
            push_wall_x(&mut glass, glass_x, -1.9, 1.9, 0.1, 2.2, 0.14, 25.0);
            for g in &mut glass {
                let az = ((g.y as f64 - o[1]).atan2(g.x as f64 - o[0])).abs();
                if az < 4.5_f64.to_radians() {
                    g.intensity = 142.0;
                }
            }
            pts.extend(glass);
            tg.resize(tg.len() + (pts.len() - n1), 2);

            // Real Room B: different back wall, wider side walls, different desk.
            let n2 = pts.len();
            push_wall_x(pts, 7.6, -2.8, 2.8, 0.2, 2.2, 0.16, 42.0);
            push_wall_y(pts, -2.8, 3.6, 7.6, 0.2, 2.2, 0.16, 42.0);
            push_wall_y(pts, 2.8, 3.6, 7.6, 0.2, 2.2, 0.16, 42.0);
            push_wall_x(pts, 4.9, 0.6, 1.5, 0.2, 1.0, 0.14, 55.0);
            tg.resize(tg.len() + (pts.len() - n2), 6);
        });

        let mut mask = vec![0u8; source.len()];
        let stats = mark_vertical_glass_threads(&poses, [0.0; 3], &spans, &source, &mut mask, 2);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert_eq!(stats.planes_found, 1);
        assert!(stats.candidates > 0);
        assert_eq!(stats.removed, 0);
        assert!(mask.iter().all(|&m| m == 0));
        assert!(tags.contains(&6));
    }

    // Test B2: even symmetric geometry behind glass is kept when directly viewed.
    #[test]
    fn preserves_direct_viewed_space() {
        let origins = [
            [0.8, -0.2, 0.5],
            [1.0, 0.0, 0.5],
            [1.1, 0.2, 0.5],
            [4.5, 0.0, 0.5], // directly inside Room B
        ];
        let glass_x = 3.0;
        let (poses, spans, source, _tags) = build_bundle(&origins, |i, _o, pts, tg| {
            let n0 = pts.len();
            push_room_a(pts, 45.0);
            tg.resize(tg.len() + (pts.len() - n0), 1);
            if i < 3 {
                push_wall_x(pts, glass_x, -1.9, 1.9, 0.1, 2.2, 0.15, 255.0);
                tg.resize(pts.len(), 2);
            }
            let mut room_b = Vec::new();
            push_room_a(&mut room_b, 40.0);
            for g in room_b {
                pts.push(pt(2.0 * glass_x - g.x as f64, g.y as f64, g.z as f64, g.intensity));
                tg.push(6);
            }
        });

        let mut mask = vec![0u8; source.len()];
        let stats = mark_vertical_glass_threads(&poses, [0.0; 3], &spans, &source, &mut mask, 2);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert_eq!(stats.planes_found, 1);
        assert!(stats.candidates > 0);
        assert_eq!(stats.removed, 0);
    }

    // Test C: normal closed room (plus a high-intensity opaque wall) removes nothing.
    #[test]
    fn normal_room_removes_nothing() {
        let origins = [[1.0, -0.2, 0.5], [1.2, 0.0, 0.5], [1.4, 0.2, 0.5], [1.1, 0.1, 0.5]];
        let (poses, spans, source, _tags) = build_bundle(&origins, |_i, _o, pts, tg| {
            push_room_a(pts, 50.0);
            push_wall_x(pts, 3.0, -2.0, 2.0, 0.2, 2.0, 0.14, 210.0);
            tg.resize(pts.len(), 1);
        });

        let mut mask = vec![0u8; source.len()];
        let stats = mark_vertical_glass_threads(&poses, [0.0; 3], &spans, &source, &mut mask, 2);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert_eq!(stats.planes_found, 0);
        assert_eq!(stats.candidates, 0);
        assert_eq!(stats.removed, 0);
        assert!(mask.iter().all(|&m| m == 0));
    }

    // Test D: DUFO-erased glass surface points are restored and transparent body gap gets barrier.
    #[test]
    fn restores_dufo_erased_glass_and_fills_barrier() {
        let origins = [[0.8, -0.3, 0.5], [1.0, 0.0, 0.5], [1.1, 0.3, 0.5], [0.9, 0.1, 0.5]];
        let glass_x = 3.0;
        let (poses, spans, source, tags) = build_bundle(&origins, |_i, o, pts, tg| {
            let n0 = pts.len();
            push_room_a(pts, 45.0);
            tg.resize(tg.len() + (pts.len() - n0), 1);

            // Transparent glass: upper frosted band (z=1.0..2.0) + Fresnel specular peak (z=0.5),
            // leaving body band z=0.15..0.95 mostly empty except the specular peak.
            let n1 = pts.len();
            push_wall_x(pts, glass_x, -1.5, 1.5, 1.0, 2.0, 0.14, 30.0);
            for iy in -10..=10 {
                let y = iy as f64 * 0.14;
                if ((y - o[1]).atan2(glass_x - o[0])).abs() < 8.0_f64.to_radians() {
                    pts.push(pt(glass_x, y, 0.5, 220.0));
                    pts.push(pt(glass_x, y, 1.2, 180.0));
                }
            }
            tg.resize(tg.len() + (pts.len() - n1), 2);

            // Real room behind glass (rays pierce through transparent body band).
            let n2 = pts.len();
            push_wall_x(pts, 6.5, -2.0, 2.0, 0.2, 2.0, 0.16, 40.0);
            tg.resize(tg.len() + (pts.len() - n2), 6);
        });

        // Simulate DUFO erroneously erasing specular glass points due to oblique ray-through.
        let mut mask = vec![0u8; source.len()];
        let mut dufo_erased_glass = 0u64;
        for (i, (&t, p)) in tags.iter().zip(source.iter()).enumerate() {
            if t == 2 && p.intensity >= 180.0 {
                mask[i] = 1;
                dufo_erased_glass += 1;
            }
        }
        assert!(dufo_erased_glass >= 8);

        let (stats, barrier) = mark_vertical_glass_with_barrier(
            &poses,
            [0.0; 3],
            &spans,
            &source,
            &mut mask,
            2,
            true,
        );
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert_eq!(stats.planes_found, 1);
        assert_eq!(stats.restored, dufo_erased_glass, "all DUFO-erased glass points must be restored");
        assert!(stats.barrier_added > 0 && !barrier.is_empty(), "body-height glass gap must get barrier");
        assert!(barrier.iter().all(|p| (p.x as f64 - glass_x).abs() < 0.02));
        // Real room behind glass survives intact.
        assert!(tags.iter().zip(mask.iter()).all(|(&t, &m)| t != 6 || m == 0));
    }

    // Test E: barrier synthesis never blocks a robot-traversed doorway or stretches across floors.
    #[test]
    fn traversed_doorway_and_multifloor_z_safe() {
        // Floor 2 glass wall at x=3.0 (z=4.0..5.6) with a doorway at y=0.0 that robot walks through,
        // plus lower-floor poses at z=0.5 that must NOT drag Floor 2 barrier down to z=0.15.
        let origins = [
            [0.8, -1.2, 4.5],
            [1.0, -0.5, 4.5],
            [2.4, 0.0, 4.5],
            [3.6, 0.0, 4.5], // crosses x=3.0 at y=0.0
            [1.0, 1.0, 4.5],
            // Lower floor poses on Floor 1
            [0.5, 0.0, 0.5],
            [0.8, 0.0, 0.5],
            [1.1, 0.0, 0.5],
            [1.4, 0.0, 0.5],
            [1.7, 0.0, 0.5],
            [2.0, 0.0, 0.5],
        ];
        let glass_x = 3.0;
        let (poses, spans, source, _tags) = build_bundle(&origins, |i, o, pts, tg| {
            if i < 5 {
                push_wall_x(pts, 0.0, -6.0, 6.0, 4.2, 5.8, 0.18, 45.0);
                // Frosted glass wings bracketing a 0.9m doorway (y in [-0.45, 0.45]) so
                // refine_and_merge merges them across SEG_GAP_M=1.0m, testing doorway carve-out.
                push_wall_x(pts, glass_x, -1.8, -0.45, 5.0, 5.8, 0.14, 30.0);
                push_wall_x(pts, glass_x, 0.45, 1.8, 5.0, 5.8, 0.14, 30.0);
                for y in [-1.5, -1.2, -0.9, -0.6, 0.6, 0.9, 1.2, 1.5] {
                    pts.push(pt(glass_x, y, 4.5, 210.0));
                    pts.push(pt(glass_x, y, 5.1, 190.0));
                }
                // Wide room behind glass on Floor 2 so rays from every pose see behind-plane hits.
                push_wall_x(pts, 5.5, -6.0, 6.0, 4.2, 5.8, 0.18, 40.0);
            } else {
                // Floor 1 normal room (no glass)
                push_wall_x(pts, 0.0, -2.0, 2.0, 0.2, 1.8, 0.16, 45.0);
                push_wall_x(pts, 5.0, -2.0, 2.0, 0.2, 1.8, 0.16, 45.0);
            }
            let _ = o;
            tg.resize(pts.len(), 1);
        });

        let mut mask = vec![0u8; source.len()];
        let (stats, barrier) = mark_vertical_glass_with_barrier(
            &poses,
            [0.0; 3],
            &spans,
            &source,
            &mut mask,
            2,
            true,
        );
        assert!(stats.evaluated);
        assert!(!barrier.is_empty(), "side glass wings must still receive barrier");
        // Doorway crossing at y=0.0 (+/-0.65m) must have ZERO barrier points.
        assert!(
            barrier.iter().all(|p| p.y.abs() >= 0.55),
            "robot-traversed doorway must not be blocked"
        );
        // Multi-floor guard: all Floor 2 barrier points must stay on Floor 2 (z >= 3.9),
        // never dragged down toward Floor 1's global median sensor Z (0.5).
        assert!(
            barrier.iter().all(|p| p.z >= 3.9),
            "multi-floor barrier must use local floor sensor_z, got min_z={}",
            barrier.iter().map(|p| p.z).fold(f32::INFINITY, f32::min)
        );
    }

    // Test F: Stage 1 rejects oblique specular clutter (>45 deg incidence) at birth so
    // non-glass furniture/angled chords never become confirmed planes or trigger restore.
    #[test]
    fn rejects_oblique_specular_chord() {
        // Sensor moves along y=-2.5..-2.0 looking toward x=2.0..4.0 along a 45-deg line
        // whose normal is (~0.707, -0.707) while rays strike at ~55-70 deg incidence.
        let origins = [[0.0, -2.5, 0.5], [0.0, -2.3, 0.5], [0.0, -2.1, 0.5], [0.0, -1.9, 0.5]];
        let (poses, spans, source, _tags) = build_bundle(&origins, |_i, _o, pts, tg| {
            push_wall_x(pts, -2.0, -3.5, 3.5, 0.2, 1.8, 0.20, 45.0);
            // Oblique chord along x = 2.0 + t, y = -2.0 + 0.15*t (nearly parallel to rays!).
            for it in 0..=15 {
                let t = it as f64 * 0.14;
                let x = 2.0 + t;
                let y = -2.0 + 0.15 * t;
                pts.push(pt(x, y, 0.45, 220.0));
                pts.push(pt(x, y, 0.75, 220.0));
            }
            // Background wall behind the oblique chord so halo_max > r + BEHIND_GAP_M.
            push_wall_x(pts, 7.0, -4.0, 4.0, 0.2, 1.8, 0.20, 40.0);
            tg.resize(pts.len(), 1);
        });
        let mut mask = vec![0u8; source.len()];
        let (stats, barrier) = mark_vertical_glass_with_barrier(
            &poses,
            [0.0; 3],
            &spans,
            &source,
            &mut mask,
            2,
            true,
        );
        assert!(stats.evaluated);
        assert_eq!(stats.planes_found, 0, "oblique chord must be rejected in Stage 1");
        assert_eq!(stats.restored, 0);
        assert!(barrier.is_empty());
    }

    // Test G: deterministic Fresnel Radon discovers a small 14-pt real glass pane even
    // inside heavy specular clutter (where fixed-iteration global 2-pt RANSAC misses).
    #[test]
    fn finds_small_glass_in_clutter() {
        let mut specs = Vec::new();
        // 500 scattered clutter points across a 20m x 20m building.
        for k in 0..500usize {
            let ang = (k as f64) * 2.399_963;
            let r = 1.5 + (k as f64) * 0.025;
            specs.push(SpecPt {
                x: r * ang.cos(),
                y: r * ang.sin(),
                z: 0.4 + ((k % 7) as f64) * 0.1,
                rx: ang.cos(),
                ry: ang.sin(),
                frame: k % 20,
            });
        }
        // One small 14-pt real glass pane at x = 3.0, y in [-0.7, 0.6], normal (1, 0).
        for k in 0..14usize {
            let y = -0.7 + (k as f64) * 0.10;
            specs.push(SpecPt {
                x: 3.0,
                y,
                z: 0.35 + (k % 3) as f64 * 0.12,
                rx: 0.998,
                ry: 0.06,
                frame: 100 + k,
            });
        }
        let planes = discover_planes(&specs);
        assert!(
            planes.iter().any(|pl| pl.nx > 0.99 && (pl.d - 3.0).abs() < 0.06),
            "deterministic Radon must find 14-pt glass inside 500 clutter points, got {planes:?}"
        );
    }

    // Test H: tall-mounted LiDAR (o.z=1.5m above z=0 floor) uses floor-relative z_lo to
    // detect a lower-half vertical glass wall (z=0.35..1.10m) while ignoring floor points.
    #[test]
    fn floor_relative_z_for_tall_mount() {
        let origins = [[0.8, -0.3, 1.5], [1.0, 0.0, 1.5], [1.1, 0.3, 1.5], [0.9, 0.1, 1.5]];
        let glass_x = 3.0;
        let (poses, spans, source, _tags) = build_bundle(&origins, |_i, o, pts, tg| {
            // Flat floor at z=0.0 around sensor (r <= 4m) so floor-relative z_lo activates.
            for ix in -8..=12 {
                for iy in -8..=8 {
                    pts.push(pt(0.5 + ix as f64 * 0.25, iy as f64 * 0.25, 0.0, 45.0));
                }
            }
            // Lower-half glass wall strictly below o.z - 0.15 (= 1.35m): z in [0.35, 1.10].
            push_wall_x(pts, glass_x, -1.4, 1.4, 0.35, 1.10, 0.14, 30.0);
            for iy in -8..=8 {
                let y = iy as f64 * 0.14;
                if ((y - o[1]).atan2(glass_x - o[0])).abs() < 8.0_f64.to_radians() {
                    pts.push(pt(glass_x, y, 0.50, 220.0));
                    pts.push(pt(glass_x, y, 0.90, 200.0));
                }
            }
            // Room behind glass for halo_max > r + BEHIND_GAP_M.
            push_wall_x(pts, 6.0, -2.5, 2.5, 0.30, 1.50, 0.18, 40.0);
            tg.resize(pts.len(), 1);
        });
        let mut mask = vec![0u8; source.len()];
        let (stats, barrier) = mark_vertical_glass_with_barrier(
            &poses,
            [0.0; 3],
            &spans,
            &source,
            &mut mask,
            2,
            true,
        );
        assert!(stats.evaluated);
        assert_eq!(stats.planes_found, 1, "lower-half glass below 1.5m mount must be detected");
        assert!(!barrier.is_empty());
        assert!(barrier.iter().all(|p| (p.x as f64 - glass_x).abs() < 0.03));
    }

    // Test I: an opaque bright diffuse wall (int=145, no behind-plane penetration) spanning
    // wide azimuth right next to a glass pane must not widen `prom_active` past MAX_PEAK_BINS
    // and suppress the glass Fresnel prominence peak (int=148, below ABS_INTENSITY=155).
    #[test]
    fn opaque_bright_wall_keeps_adjacent_glass_peak() {
        let origins = [[0.0, -0.3, 0.5], [0.0, 0.0, 0.5], [0.0, 0.3, 0.5], [0.0, 0.1, 0.5]];
        let glass_x = 3.0;
        let (poses, spans, source, _tags) = build_bundle(&origins, |_i, o, pts, tg| {
            // Dim background walls so frame median intensity stays ~30 (prom_thr = 140).
            push_wall_x(pts, -4.0, -5.0, 5.0, 0.2, 1.5, 0.14, 30.0);
            // Opaque bright white wall (int=145) spanning y in [0.5, 4.5] with NOTHING behind it.
            push_wall_x(pts, glass_x, 0.5, 4.5, 0.2, 1.5, 0.15, 145.0);
            // Adjacent glass pane at y in [-1.4, 0.5]: faint diffuse + prominence peak in
            // [MIN_PROM_INT=140, ABS_INTENSITY=155) so detection relies on `prom_narrow`.
            push_wall_x(pts, glass_x, -1.4, 0.5, 0.2, 1.5, 0.14, 30.0);
            for iy in -10..=3 {
                let y = iy as f64 * 0.10;
                if ((y - o[1]).atan2(glass_x - o[0])).abs() < 3.5_f64.to_radians() {
                    pts.push(pt(glass_x, y, 0.45, 148.0));
                    pts.push(pt(glass_x, y, 0.70, 148.0));
                    pts.push(pt(glass_x, y, 0.95, 148.0));
                }
            }
            // Real room visible only behind the glass pane (y in [-2.0, 0.5]), not behind wall.
            push_wall_x(pts, 6.0, -2.0, 0.5, 0.2, 1.5, 0.18, 35.0);
            tg.resize(pts.len(), 1);
        });
        let mut mask = vec![0u8; source.len()];
        let (stats, barrier) = mark_vertical_glass_with_barrier(
            &poses,
            [0.0; 3],
            &spans,
            &source,
            &mut mask,
            2,
            true,
        );
        assert!(stats.evaluated);
        assert_eq!(
            stats.planes_found, 1,
            "adjacent opaque bright wall must not suppress glass prominence peak"
        );
        assert!(!barrier.is_empty());
    }

    // Test J: external RGB-D confirmed glass plane fuses into SaveMap even with zero
    // LiDAR Fresnel peaks (e.g. oblique frameless glass), cleans mirror ghosts behind it,
    // synthesizes its 0.08 m barrier curtain, and still carves out robot-traversed doorways.
    #[test]
    fn external_rgbd_plane_fuses_and_respects_trajectory() {
        // Robot walks along x = 0.0..1.0 near y = -0.8..0.8, and crosses x = 3.0 at y = 1.6.
        let origins = [
            [0.5, -0.5, 0.5],
            [0.5, 0.0, 0.5],
            [0.5, 0.5, 0.5],
            [2.2, 1.6, 0.5],
            [3.8, 1.6, 0.5],
        ];
        let glass_x = 3.0;
        let (poses, spans, source, _tags) = build_bundle(&origins, |_i, o, pts, tg| {
            // Pure diffuse low-intensity scene (ZERO Fresnel peaks >= 140).
            push_wall_x(pts, 1.0, -1.0, 1.0, 0.2, 1.2, 0.16, 40.0);
            // Mirror ghost of the x = 1.0 wall only appears when viewed from sensor side (x < 3.0).
            if o[0] < glass_x {
                push_wall_x(pts, 5.0, -1.0, 1.0, 0.2, 1.2, 0.16, 40.0);
            }
            tg.resize(pts.len(), 1);
        });
        let ext = [ExternalGlassPlane {
            p0: [glass_x, -1.2],
            p1: [glass_x, 2.2],
            z_min: 0.15,
            z_max: 1.40,
            is_door: false,
        }];
        let mut mask = vec![0u8; source.len()];
        let (stats, barrier, records) = mark_vertical_glass_full(
            &poses,
            [0.0; 3],
            &spans,
            &source,
            &mut mask,
            2,
            false,
            true,
            &ext,
        );
        assert!(stats.evaluated);
        assert_eq!(stats.planes_found, 1);
        // Wide glass partition (3.4 m) crossed at y=1.6 splits into fixed Wall + openable Door.
        assert_eq!(records.len(), 2);
        assert!(
            records.iter().any(|r| r.kind == GlassBarrierKind::Wall && r.source == "rgbd"),
            "uncrossed side of wide partition must remain a fixed wall"
        );
        assert!(
            records.iter().any(|r| r.kind == GlassBarrierKind::Door && r.source == "rgbd"),
            "trajectory-crossed doorway must classify as an openable door"
        );
        assert!(stats.removed > 0, "mirror ghosts behind external RGB-D plane must be pruned");
        assert!(!barrier.is_empty(), "external RGB-D plane must synthesize barrier curtain");
        assert!(
            barrier.iter().all(|p| (p.x as f64 - glass_x).abs() < 0.03),
            "barrier points must lie on the external plane"
        );
        assert!(
            barrier.iter().all(|p| (p.y as f64 - 1.6).abs() > 0.55),
            "trajectory crossing doorway at y=1.6 must remain open"
        );

        // Also verify sky-facing external glass (0 behind-plane LiDAR hits) still persists barrier.
        let sky_origins = [[0.0, 0.0, 0.5], [0.0, 0.3, 0.5]];
        let (sky_poses, sky_spans, sky_src, _) = build_bundle(&sky_origins, |_i, _o, pts, tg| {
            push_wall_x(pts, -2.0, -1.5, 1.5, 0.2, 1.2, 0.20, 40.0);
            tg.resize(pts.len(), 1);
        });
        let mut sky_mask = vec![0u8; sky_src.len()];
        let (sky_stats, sky_bar, sky_recs) = mark_vertical_glass_full(
            &sky_poses,
            [0.0; 3],
            &sky_spans,
            &sky_src,
            &mut sky_mask,
            1,
            false,
            true,
            &[ExternalGlassPlane {
                p0: [3.0, -1.0],
                p1: [3.0, 1.0],
                z_min: 0.20,
                z_max: 1.50,
                is_door: false,
            }],
        );
        assert!(sky_stats.evaluated);
        assert_eq!(sky_stats.planes_found, 1);
        assert_eq!(sky_recs.len(), 1);
        assert_eq!(sky_recs[0].kind, GlassBarrierKind::Wall, "uncrossed glass must classify as wall");
        assert!(!sky_bar.is_empty(), "sky-facing RGB-D glass must still synthesize barrier");

        // Vision-tagged closed glass door (uncrossed during mapping) must persist as Door.
        let mut door_mask = vec![0u8; sky_src.len()];
        let (_, _, door_recs) = mark_vertical_glass_full(
            &sky_poses,
            [0.0; 3],
            &sky_spans,
            &sky_src,
            &mut door_mask,
            1,
            false,
            false,
            &[ExternalGlassPlane {
                p0: [3.0, -0.6],
                p1: [3.0, 0.6],
                z_min: 0.15,
                z_max: 1.60,
                is_door: true,
            }],
        );
        assert_eq!(door_recs.len(), 1);
        assert_eq!(door_recs[0].kind, GlassBarrierKind::Door, "closed vision-tagged glass door must persist as door");
    }
}
