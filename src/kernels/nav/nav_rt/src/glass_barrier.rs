//! Online 3D glass barrier tracker (GlassGuard + GlassRecon + 3DRef Fresnel).
//!
//! Combines physically grounded glass signals into a non-destructive 3D obstacle
//! point overlay (applied after `LocalSurfaceClassifier` so oblique penetrating
//! LiDAR rays never erase confirmed glass):
//! 1. Camera 2D glass observations (`rt/perception/glass_observation`):
//!    - Optional GlassRecon `plane_3d` (handles frameless wide walls outside FOV)
//!      verified against behind-plane LiDAR penetration (zero-model `rgbd_hole`
//!      requires in-range stereo discrepancy or solid sill to reject deep hallways).
//!    - GlassGuard depth-hole-free vertical pillar/frame/mullion clustering from
//!      `mask_rle` contour or `bbox`, with horizontal track/header fallback.
//!    - Multi-view 2D reprojection off-mask verification (prunes phantom planes
//!      as the robot moves) and seed-floor / trail conflict eviction.
//! 2. Pure-Rust RGB-D depth-hole + LiDAR penetration cross-validation (open-floor
//!    pass-through veto, stairwell drop check, and in-range IR-vs-905nm proof).
//! 3. Livox-calibrated Fresnel specular hotspot (`>= spec_intensity_min`, default
//!    155.0 above the 150 Lambertian diffuse ceiling) with same-Z penetration
//!    proof, multi-frame collinear plane merging, and Tibebu (2021) corroboration.

use std::collections::VecDeque;
use std::f64::consts::PI;

use serde_json::Value;

use crate::depth_supplement::{transform_from_xyz_rpy, DepthFrame, DepthIntrinsics};
use crate::traversability::RigidTransform;

pub const DEFAULT_SPEC_INTENSITY_MIN: f32 = 155.0;

const N_BINS: usize = 180;
const BIN_RAD: f64 = 2.0 * PI / N_BINS as f64;
const MAX_SEGMENTS: usize = 16;
const MAX_SPEC_ANCHORS: usize = 48;
const MAX_OVERLAY_POINTS: usize = 2048;
const MAX_FLOOR_PTS: usize = 1024;
const MAX_SUBGROUND_PTS: usize = 256;
const MAX_TRAIL_PTS: usize = 256;

const CONFIRM_HITS: u8 = 2;
const MIN_CONFIRM_DT_S: f64 = 0.08;
const CAMERA_TTL_S: f64 = 25.0;
const DOOR_OPEN_TTL_S: f64 = 30.0;
const DEPTH_TTL_S: f64 = 15.0;
const SPECULAR_TTL_S: f64 = 15.0;
const PENDING_TTL_S: f64 = 2.0;
const TRAIL_TTL_S: f64 = 15.0;
const GEOM_UPDATE_EPS_M: f64 = 0.04;

const SAME_Z_PAD_M: f32 = 0.17;
const RGBD_RELIABLE_MAX_M: f64 = 3.80;
const SCAN_LOOKTHROUGH_MAX_M: f64 = 12.0;
const PILLAR_MAX_RANGE_M: f32 = 5.5;

const TIBEBU_WIN: usize = 11;
const TIBEBU_STDV_MIN: f64 = 0.45;
const TIBEBU_JUMP_MIN: f64 = 0.40;
const MAX_PLANE_EXT_M: f64 = 1.40;
const MIN_VALID_DEPTH_PCT: usize = 12;

const SRC_SPEC: u8 = 1;
const SRC_CAM: u8 = 2;
const SRC_DEPTH: u8 = 4;

const OCC_COLS: usize = 16;
const OCC_ROWS: usize = 12;

const FLOOR_GRID_DIM: usize = 64;
const FLOOR_CELL_M: f64 = 0.20;
const FLOOR_EVIDENCE_TTL_S: f64 = 15.0;

const MV_MIN_MOVE_M: f64 = 0.20;
const MV_MIN_YAW_RAD: f64 = 0.14;
const MV_GOOD_RATIO: f64 = 0.35;
const MV_BAD_RATIO: f64 = 0.65;
const SPILL_BASE_N: u8 = 2;
const SPILL_TUG_START: f32 = 0.10;
const SPILL_PERSIST: u8 = 2;
const EVICT_SUPPRESS_TTL_S: f64 = 30.0;
const EVICT_SUPPRESS_LAT_M: f64 = 0.40;
const EVICT_SUPPRESS_NDOT: f64 = 0.85;

#[derive(Clone, Copy, Debug)]
struct EvictSuppress {
    p0: [f64; 2],
    p1: [f64; 2],
    normal: [f64; 2],
    until_s: f64,
}

#[derive(Clone, Debug)]
struct GlassSegment {
    p0: [f64; 2],
    p1: [f64; 2],
    ground_z: f64,
    z_min: f64,
    z_max: f64,
    hits: u8,
    last_confirm_s: f64,
    expires_s: f64,
    source_mask: u8,
    last_mv_cam_xy: [f64; 2],
    last_mv_yaw: f64,
    mv_has_pose: bool,
    mv_good_views: u8,
    mv_bad_views: u8,
    mv_consec_bad: u8,
    mv_base_samples: [f32; 2],
    mv_base_len: u8,
    mv_base_spill: f32,
    mv_last_eff: f32,
    mv_tug: u8,
    map_door: bool,
    door_hint: bool,
    open_until_s: f64,
    last_door_check_s: f64,
}

impl GlassSegment {
    fn confirmed(&self) -> bool {
        self.hits >= CONFIRM_HITS
    }

    fn is_open_at(&self, mono_s: f64) -> bool {
        self.map_door && mono_s <= self.open_until_s
    }

    fn confirmed_blocking(&self, mono_s: f64) -> bool {
        self.hits >= CONFIRM_HITS && !self.is_open_at(mono_s)
    }

    fn is_camera_sourced(&self) -> bool {
        (self.source_mask & SRC_CAM) != 0
    }

    fn walked_through(&self, robot_xy: [f64; 2]) -> bool {
        let (dx, dy) = (self.p1[0] - self.p0[0], self.p1[1] - self.p0[1]);
        let len2 = dx * dx + dy * dy;
        if len2 < 1e-6 {
            return dist2(self.p0, robot_xy) <= 0.28 * 0.28;
        }
        let t = ((robot_xy[0] - self.p0[0]) * dx + (robot_xy[1] - self.p0[1]) * dy) / len2;
        if !(0.10..=0.90).contains(&t) {
            return false;
        }
        let px = self.p0[0] + t * dx;
        let py = self.p0[1] + t * dy;
        let clear_r = if len2 <= 0.60 * 0.60 { 0.28 } else { 0.22 };
        dist2([px, py], robot_xy) <= clear_r * clear_r
    }
}

#[derive(Clone, Copy)]
struct SpecAnchor {
    x: f64,
    y: f64,
    sensor_x: f64,
    sensor_y: f64,
    ground_z: f64,
    last_s: f64,
    hits: u8,
}

#[derive(Clone, Copy, Default)]
struct AzBin {
    all_cnt: u16,
    min_r: f64,
    max_r: f64,
    spec_cnt: u16,
    spec_sum_x: f64,
    spec_sum_y: f64,
    spec_min_r: f64,
    spec_min_z: f32,
    spec_max_z: f32,
    behind_cnt: u16,
    same_z_max_r: f64,
}

#[derive(Clone, Copy)]
struct TorsoPt {
    z: f32,
    r: f32,
    bin: u8,
}

#[derive(Clone, Copy)]
struct ProjPt {
    u: f32,
    v: f32,
    cz: f32,
    wx: f32,
    wy: f32,
    wz: f32,
}

#[derive(Clone, Copy)]
struct PillarCluster {
    xy: [f64; 2],
    z_min: f64,
    z_max: f64,
    u_mean: f64,
    range_m: f64,
    is_outer: bool,
}

#[derive(Clone, Copy)]
struct PlaneCand {
    p0: [f64; 2],
    p1: [f64; 2],
    z_min: f64,
    z_max: f64,
}

struct CameraObs {
    bbox: [f64; 4],
    mask: Option<RleMask>,
    plane_3d: Option<Value>,
    is_door: bool,
}

#[derive(Clone, Copy, Default)]
struct FloorCell {
    ix: i32,
    iy: i32,
    ground_z: f64,
    last_s: f64,
    traversed: bool,
}

/// Synchronous, zero-thread online glass barrier tracker.
pub struct GlassBarrierTracker {
    body_from_cam: RigidTransform,
    spec_intensity_min: f32,
    segments: Vec<GlassSegment>,
    spec_anchors: Vec<SpecAnchor>,
    cached_scan: Vec<[f32; 3]>,
    cached_floor: Vec<[f32; 3]>,
    cached_subground: Vec<[f32; 3]>,
    torso_pts: Vec<TorsoPt>,
    proj_buf: Vec<ProjPt>,
    min_lidar_z: [f32; OCC_COLS * OCC_ROWS],
    trail: VecDeque<([f64; 3], f64)>,
    floor_grid: Box<[FloorCell; FLOOR_GRID_DIM * FLOOR_GRID_DIM]>,
    cached_ground_z: f64,
    cached_scan_s: f64,
    last_mono_s: f64,
    overlay_pts: Vec<[f64; 3]>,
    overlay_dirty: bool,
    evict_suppress: Vec<EvictSuppress>,
    rev: u64,
}

impl GlassBarrierTracker {
    pub fn new(camera_to_body: [f64; 6], spec_intensity_min: f32) -> Self {
        Self {
            body_from_cam: transform_from_xyz_rpy(camera_to_body),
            spec_intensity_min,
            segments: Vec::new(),
            spec_anchors: Vec::new(),
            cached_scan: Vec::new(),
            cached_floor: Vec::new(),
            cached_subground: Vec::new(),
            torso_pts: Vec::new(),
            proj_buf: Vec::new(),
            min_lidar_z: [f32::INFINITY; OCC_COLS * OCC_ROWS],
            trail: VecDeque::new(),
            floor_grid: vec![FloorCell::default(); FLOOR_GRID_DIM * FLOOR_GRID_DIM]
                .into_boxed_slice()
                .try_into()
                .ok()
                .expect("floor grid len"),
            cached_ground_z: 0.0,
            cached_scan_s: f64::NEG_INFINITY,
            last_mono_s: 0.0,
            overlay_pts: Vec::new(),
            overlay_dirty: false,
            evict_suppress: Vec::new(),
            rev: 0,
        }
    }

    pub fn clear(&mut self) {
        let had_dynamic = self.segments.iter().any(|s| !s.map_door);
        let mut had_open_door = false;
        self.segments.retain_mut(|s| {
            if s.map_door {
                if s.open_until_s.is_finite() {
                    had_open_door = true;
                }
                s.open_until_s = f64::NEG_INFINITY;
                s.mv_consec_bad = 0;
                s.mv_bad_views = 0;
                s.mv_good_views = 0;
                s.mv_has_pose = false;
                true
            } else {
                false
            }
        });
        if had_dynamic || had_open_door || !self.overlay_pts.is_empty() {
            self.rev = self.rev.wrapping_add(1);
        }
        self.spec_anchors.clear();
        self.cached_scan.clear();
        self.cached_floor.clear();
        self.cached_subground.clear();
        self.torso_pts.clear();
        self.proj_buf.clear();
        self.min_lidar_z.fill(f32::INFINITY);
        self.trail.clear();
        self.floor_grid.fill(FloorCell::default());
        self.cached_scan_s = f64::NEG_INFINITY;
        self.overlay_pts.clear();
        self.overlay_dirty = !self.segments.is_empty();
        self.evict_suppress.clear();
    }

    /// Replace map-seeded openable glass doors loaded from `glass.json` (`kind == "door"`).
    /// Doors default to CLOSED (safe) and dynamically open/close via live camera checks.
    pub fn set_map_doors(&mut self, doors: &[([f64; 2], [f64; 2], f64, f64)]) {
        self.segments.retain(|s| !s.map_door);
        for &(p0, p1, z_min, z_max) in doors {
            let len = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
            if !len.is_finite() || len < 0.25 || !z_min.is_finite() || !z_max.is_finite() || z_max <= z_min {
                continue;
            }
            self.segments.push(GlassSegment {
                p0,
                p1,
                ground_z: (z_min - 0.18).max(z_min - 0.25),
                z_min,
                z_max,
                hits: CONFIRM_HITS,
                last_confirm_s: 0.0,
                expires_s: f64::INFINITY,
                source_mask: SRC_CAM,
                last_mv_cam_xy: [0.0; 2],
                last_mv_yaw: 0.0,
                mv_has_pose: false,
                mv_good_views: 0,
                mv_bad_views: 0,
                mv_consec_bad: 0,
                mv_base_samples: [0.0; 2],
                mv_base_len: 0,
                mv_base_spill: 0.0,
                mv_last_eff: 0.0,
                mv_tug: 0,
                map_door: true,
                door_hint: true,
                open_until_s: f64::NEG_INFINITY,
                last_door_check_s: f64::NEG_INFINITY,
            });
        }
        self.overlay_dirty = true;
        self.rev = self.rev.wrapping_add(1);
    }

    pub fn revision(&self) -> u64 {
        self.rev
    }

    pub fn confirmed_count(&self) -> usize {
        self.segments
            .iter()
            .filter(|s| s.confirmed_blocking(self.last_mono_s))
            .count()
    }

    /// Return confirmed barrier counts grouped by modality `(specular, camera, depth)`.
    pub fn confirmed_source_counts(&self) -> (usize, usize, usize) {
        let mut spec = 0usize;
        let mut cam = 0usize;
        let mut depth = 0usize;
        for s in &self.segments {
            if !s.confirmed_blocking(self.last_mono_s) {
                continue;
            }
            if (s.source_mask & SRC_SPEC) != 0 {
                spec += 1;
            }
            if (s.source_mask & SRC_CAM) != 0 {
                cam += 1;
            }
            if (s.source_mask & SRC_DEPTH) != 0 {
                depth += 1;
            }
        }
        (spec, cam, depth)
    }

    pub fn confirmed_segment_spans(&self) -> Vec<([f64; 2], [f64; 2], f64)> {
        self.segments
            .iter()
            .filter(|s| s.confirmed_blocking(self.last_mono_s))
            .map(|s| (s.p0, s.p1, s.ground_z))
            .collect()
    }

    /// Return confirmed spans whose bottom edge actually blocks robot body height
    /// (excludes elevated transoms above `ground_z + body_height_m`).
    pub fn confirmed_blocking_spans(&self, body_height_m: f64) -> Vec<([f64; 2], [f64; 2], f64)> {
        let h = body_height_m.max(0.55);
        self.segments
            .iter()
            .filter(|s| s.confirmed_blocking(self.last_mono_s) && s.z_min < s.ground_z + h)
            .map(|s| (s.p0, s.p1, s.ground_z))
            .collect()
    }

    /// Return newly perceived vertical glass plane bounds `(p0, p1, z_min, z_max, is_door)` in
    /// world `map` frame for persistence into offline `SaveMap` (excludes loaded map doors).
    pub fn confirmed_plane_specs(&self) -> Vec<([f64; 2], [f64; 2], f64, f64, bool)> {
        self.segments
            .iter()
            .filter(|s| s.confirmed() && !s.map_door)
            .map(|s| (s.p0, s.p1, s.z_min, s.z_max, s.door_hint))
            .collect()
    }

    /// Return `(total_map_doors, open_map_doors)` for `glass.json` openable doors.
    pub fn map_door_stats(&self) -> (usize, usize) {
        let mut total = 0usize;
        let mut open = 0usize;
        for s in &self.segments {
            if s.map_door {
                total += 1;
                if s.is_open_at(self.last_mono_s) {
                    open += 1;
                }
            }
        }
        (total, open)
    }

    /// Distance in meters from `robot_xy` to the nearest `glass.json` openable door, if any.
    pub fn nearest_map_door_dist(&self, robot_xy: [f64; 2]) -> Option<f64> {
        let mut best_d2 = f64::INFINITY;
        for s in &self.segments {
            if !s.map_door {
                continue;
            }
            let d2 = dist2_pt_seg(robot_xy, s.p0, s.p1);
            if d2 < best_d2 {
                best_d2 = d2;
            }
        }
        best_d2.is_finite().then(|| best_d2.sqrt())
    }

    /// Return true when `(x, y, z)` lies within `margin_m` of a confirmed glass
    /// segment on the same floor band.
    pub fn overlaps_confirmed_xy(&self, x: f64, y: f64, z: f64, margin_m: f64) -> bool {
        let m2 = margin_m * margin_m;
        for seg in &self.segments {
            if !seg.confirmed_blocking(self.last_mono_s) || (z - seg.ground_z).abs() > 0.35 {
                continue;
            }
            if dist2_pt_seg([x, y], seg.p0, seg.p1) <= m2 {
                return true;
            }
        }
        false
    }

    /// Return true when `(x, y, z)` lies within `margin_m` of ANY active glass
    /// segment (pending 1-hit or confirmed) on the same floor band, preventing
    /// frame-1 penetrating LiDAR rays from clearing sparse static frame voxels.
    pub fn overlaps_active_xy(&self, x: f64, y: f64, z: f64, margin_m: f64) -> bool {
        let m2 = margin_m * margin_m;
        for seg in &self.segments {
            if seg.is_open_at(self.last_mono_s) || (z - seg.ground_z).abs() > 0.35 {
                continue;
            }
            if dist2_pt_seg([x, y], seg.p0, seg.p1) <= m2 {
                return true;
            }
        }
        false
    }

    /// Cache frame/pillar LiDAR points, floor evidence, and sub-ground drops;
    /// extract Fresnel specular hotspots strictly above `spec_intensity_min`
    /// with same-Z penetration proof; and merge collinear confirmed anchors.
    pub fn ingest_lidar_scan(
        &mut self,
        sensor_origin: [f64; 3],
        ground_z: f64,
        xyzh: &[f32],
        intensities: &[f32],
        mono_s: f64,
    ) {
        let n_pts = xyzh.len() / 4;
        self.cached_scan.clear();
        self.cached_floor.clear();
        self.cached_subground.clear();
        self.torso_pts.clear();
        self.cached_ground_z = ground_z;
        self.cached_scan_s = mono_s;

        // Widen cached_scan to capture floor tracks/sills and door headers for
        // GlassGuard pillars, while keeping torso_pts unchanged for specular logic.
        let scan_z_lo = (ground_z + 0.12) as f32;
        let scan_z_hi = (ground_z + 2.10) as f32;
        let spec_z_lo = (ground_z + 0.18) as f32;
        let spec_z_hi = (ground_z + 1.60) as f32;
        let floor_lo = (ground_z - 0.12) as f32;
        let floor_hi = (ground_z + 0.12) as f32;
        let sub_hi = (ground_z - 0.16) as f32;
        let floor_stride = (n_pts / MAX_FLOOR_PTS).max(1);
        let sub_stride = (n_pts / MAX_SUBGROUND_PTS).max(1);
        let run_spec = self.spec_intensity_min > 0.0 && intensities.len() == n_pts;
        let mut bins = [AzBin {
            min_r: f64::INFINITY,
            spec_min_r: f64::INFINITY,
            spec_min_z: f32::INFINITY,
            spec_max_z: f32::NEG_INFINITY,
            ..AzBin::default()
        }; N_BINS];

        for i in 0..n_pts {
            let wx = xyzh[i * 4];
            let wy = xyzh[i * 4 + 1];
            let wz = xyzh[i * 4 + 2];
            let dx = wx as f64 - sensor_origin[0];
            let dy = wy as f64 - sensor_origin[1];
            let r2 = dx * dx + dy * dy;

            if i % sub_stride == 0
                && wz <= sub_hi
                && r2 <= 4.5 * 4.5
                && self.cached_subground.len() < MAX_SUBGROUND_PTS
            {
                self.cached_subground.push([wx, wy, wz]);
            }
            if i % floor_stride == 0
                && wz >= floor_lo
                && wz <= floor_hi
                && (0.35 * 0.35..=4.5 * 4.5).contains(&r2)
                && self.cached_floor.len() < MAX_FLOOR_PTS
            {
                self.cached_floor.push([wx, wy, wz]);
            }
            if wz < scan_z_lo || wz > scan_z_hi {
                continue;
            }
            if !(0.30 * 0.30..=SCAN_LOOKTHROUGH_MAX_M * SCAN_LOOKTHROUGH_MAX_M).contains(&r2) {
                continue;
            }
            self.cached_scan.push([wx, wy, wz]);

            if run_spec && r2 <= 5.5 * 5.5 && wz >= spec_z_lo && wz <= spec_z_hi {
                let r = r2.sqrt();
                let mut ang = dy.atan2(dx);
                if ang < 0.0 {
                    ang += 2.0 * PI;
                }
                let bi = ((ang * (N_BINS as f64 / (2.0 * PI))) as usize).min(N_BINS - 1);
                let inten = if intensities[i].is_finite() {
                    intensities[i]
                } else {
                    0.0
                };
                let b = &mut bins[bi];
                b.all_cnt = b.all_cnt.saturating_add(1);
                if r < b.min_r {
                    b.min_r = r;
                }
                if r > b.max_r {
                    b.max_r = r;
                }
                if r <= 4.20 && inten >= self.spec_intensity_min {
                    b.spec_cnt = b.spec_cnt.saturating_add(1);
                    b.spec_sum_x += wx as f64;
                    b.spec_sum_y += wy as f64;
                    if r < b.spec_min_r {
                        b.spec_min_r = r;
                    }
                    if wz < b.spec_min_z {
                        b.spec_min_z = wz;
                    }
                    if wz > b.spec_max_z {
                        b.spec_max_z = wz;
                    }
                }
                self.torso_pts.push(TorsoPt {
                    z: wz,
                    r: r as f32,
                    bin: bi as u8,
                });
            }
        }

        if !run_spec {
            return;
        }

        // Project tilted background rays back onto the hotspot range so rays
        // passing above a bright low desk do not fake glass transmission.
        let oz = sensor_origin[2] as f32;
        for p in &self.torso_pts {
            let bi = p.bin as usize;
            let b = &mut bins[bi];
            if b.spec_cnt > 0 && (p.r as f64) >= b.spec_min_r + 0.40 {
                let z_at_plane = oz + (p.z - oz) * (b.spec_min_r as f32 / p.r.max(1e-3));
                if z_at_plane >= b.spec_min_z - SAME_Z_PAD_M
                    && z_at_plane <= b.spec_max_z + SAME_Z_PAD_M
                {
                    b.behind_cnt = b.behind_cnt.saturating_add(1);
                    if (p.r as f64) > b.same_z_max_r {
                        b.same_z_max_r = p.r as f64;
                    }
                }
            }
        }

        let tibebu = compute_tibebu_flags(&bins);
        self.spec_anchors
            .retain(|a| mono_s <= a.last_s + SPECULAR_TTL_S);
        self.extract_inplace_specular(&bins, sensor_origin, ground_z, xyzh, mono_s);
        self.merge_specular_planes(&bins, &tibebu, sensor_origin, ground_z, xyzh, mono_s);
        self.prune_floor_conflicts(mono_s);
    }

    /// Ingest a `glass_observation_v1` JSON payload from `rt/perception/glass_observation`.
    /// Runs GlassGuard multi-view off-mask verification and seed-floor evidence updates
    /// even when `instances` is empty, then verifies `plane_3d` or extracts vertical
    /// pillar/mullion planes from 2D glass masks without requiring D435i depth holes.
    pub fn ingest_camera_observation_json(
        &mut self,
        payload: &[u8],
        fallback_intr: Option<DepthIntrinsics>,
        map_body: RigidTransform,
        mono_s: f64,
    ) -> usize {
        let Ok(root) = serde_json::from_slice::<Value>(payload) else {
            return 0;
        };
        let Some(instances) = root.get("instances").and_then(Value::as_array) else {
            return 0;
        };
        let img_w = root.get("image_w").and_then(Value::as_f64).unwrap_or(0.0);
        let img_h = root.get("image_h").and_then(Value::as_f64).unwrap_or(0.0);
        let Some(intr) = parse_intrinsics(root.get("intrinsics"), fallback_intr, img_w, img_h)
        else {
            return 0;
        };

        let map_from_cam = map_body.compose(&self.body_from_cam);
        let cam_from_map = map_from_cam.inverse();
        let cam_xy = [map_from_cam.tx, map_from_cam.ty];
        let cam_z = map_from_cam.tz;
        let fwd = map_from_cam.rotate([0.0, 0.0, 1.0]);
        let cam_yaw = fwd[1].atan2(fwd[0]);

        let scan_fresh = !self.cached_scan.is_empty() && (mono_s - self.cached_scan_s).abs() <= 1.0;

        self.proj_buf.clear();
        self.min_lidar_z.fill(f32::INFINITY);
        let iw = intr.width.max(1) as f32;
        let ih = intr.height.max(1) as f32;
        if scan_fresh {
            self.proj_buf.reserve(self.cached_scan.len().min(2048));
            for &[wx, wy, wz] in &self.cached_scan {
                let cp = cam_from_map.transform_point([wx as f64, wy as f64, wz as f64]);
                if cp[2] < 0.30 || cp[2] > SCAN_LOOKTHROUGH_MAX_M {
                    continue;
                }
                let u = (intr.fx * (cp[0] / cp[2]) + intr.cx) as f32;
                let v = (intr.fy * (cp[1] / cp[2]) + intr.cy) as f32;
                if u >= -40.0 && u <= iw + 40.0 && v >= 0.0 && v <= ih {
                    self.proj_buf.push(ProjPt {
                        u,
                        v,
                        cz: cp[2] as f32,
                        wx,
                        wy,
                        wz,
                    });
                    if u >= 0.0 && u < iw && v >= 0.0 && v < ih {
                        let oc = ((u / iw) * OCC_COLS as f32) as usize;
                        let or = ((v / ih) * OCC_ROWS as f32) as usize;
                        let idx = or.min(OCC_ROWS - 1) * OCC_COLS + oc.min(OCC_COLS - 1);
                        if (cp[2] as f32) < self.min_lidar_z[idx] {
                            self.min_lidar_z[idx] = cp[2] as f32;
                        }
                    }
                }
            }
        }

        let mut parsed_obs: Vec<CameraObs> = Vec::with_capacity(instances.len().min(16));
        for inst in instances.iter().take(16) {
            let conf = inst.get("confidence").and_then(Value::as_f64).unwrap_or(0.0);
            if !conf.is_finite() || conf < 0.45 {
                continue;
            }
            let bbox = inst
                .get("bbox")
                .and_then(Value::as_array)
                .filter(|b| b.len() == 4)
                .and_then(|b| {
                    Some([
                        b[0].as_f64()?,
                        b[1].as_f64()?,
                        b[2].as_f64()?,
                        b[3].as_f64()?,
                    ])
                })
                .unwrap_or([0.0, 0.0, 0.0, 0.0]);
            let mask = decode_mask_rle(inst);
            let plane_3d = inst.get("plane_3d").cloned();
            let is_door = inst
                .get("label")
                .and_then(Value::as_str)
                .map(|s| s.trim().to_ascii_lowercase().replace([' ', '-'], "_"))
                .is_some_and(|s| matches!(s.as_str(), "glass_door" | "sliding_glass_door" | "door"));
            parsed_obs.push(CameraObs {
                bbox,
                mask,
                plane_3d,
                is_door,
            });
        }

        // GlassGuard multi-view reprojection off-mask verification runs even when
        // `parsed_obs` is empty (explicit no-glass view).
        let cam_pos = [cam_xy[0], cam_xy[1], cam_z];
        self.verify_segments_multiview(&parsed_obs, &cam_from_map, cam_pos, cam_yaw, &intr, mono_s);
        self.prune_floor_conflicts(mono_s);

        if parsed_obs.is_empty() || !scan_fresh {
            return 0;
        }

        let mut matched = 0usize;
        for obs in &parsed_obs {
            if let Some(ref plane_obj) = obs.plane_3d {
                if let Some(cand) = self.verify_plane_3d(plane_obj, &cam_from_map, cam_xy, &intr) {
                    if !self.is_suppressed_by_evict(cand.p0, cand.p1, mono_s)
                        && !self.contradicts_trail(cand.p0, cand.p1, self.cached_ground_z, mono_s)
                        && !self.unmasked_floor_beyond(
                            cand.p0,
                            cand.p1,
                            &parsed_obs,
                            &cam_from_map,
                            cam_xy,
                            cam_z,
                            &intr,
                        )
                        && !self.floor_grid_conflicts(cand.p0, cand.p1, self.cached_ground_z, mono_s)
                    {
                        self.record_segment_ex(
                            cand.p0,
                            cand.p1,
                            self.cached_ground_z,
                            cand.z_min,
                            cand.z_max,
                            mono_s,
                            SRC_CAM,
                            Some((cam_xy, cam_yaw)),
                            obs.is_door,
                        );
                        matched += 1;
                        continue;
                    }
                }
            }

            if self.proj_buf.len() < 9 {
                continue;
            }
            let [u0, v0, u1, v1] = obs.bbox;
            let (bw, bh) = (u1 - u0, v1 - v0);
            if bw < 24.0 || bh < 24.0 {
                continue;
            }

            if let Some(cand) = self.extract_pillar_plane(obs, &map_from_cam, cam_xy, &intr) {
                if !self.is_suppressed_by_evict(cand.p0, cand.p1, mono_s)
                    && !self.contradicts_trail(cand.p0, cand.p1, self.cached_ground_z, mono_s)
                    && !self.unmasked_floor_beyond(
                        cand.p0,
                        cand.p1,
                        &parsed_obs,
                        &cam_from_map,
                        cam_xy,
                        cam_z,
                        &intr,
                    )
                    && !self.floor_grid_conflicts(cand.p0, cand.p1, self.cached_ground_z, mono_s)
                {
                    self.record_segment_ex(
                        cand.p0,
                        cand.p1,
                        self.cached_ground_z,
                        cand.z_min,
                        cand.z_max,
                        mono_s,
                        SRC_CAM,
                        Some((cam_xy, cam_yaw)),
                        obs.is_door,
                    );
                    matched += 1;
                }
            }
        }
        matched
    }

    /// Cross-validate enclosed RGB-D `depth == 0` holes against LiDAR behind-plane
    /// penetration, rejecting deep open hallways via open-floor pass-through veto and
    /// requiring in-range IR-vs-905nm discrepancy or a solid sill below the hole.
    pub fn ingest_depth_frame(
        &mut self,
        frame: &DepthFrame,
        intr_in: &DepthIntrinsics,
        map_body: &RigidTransform,
        mono_s: f64,
    ) -> usize {
        if self.cached_scan.is_empty()
            || (mono_s - self.cached_scan_s).abs() > 1.0
            || !intr_in.is_valid()
        {
            return 0;
        }
        let mut intr = *intr_in;
        if intr.width != frame.width || intr.height != frame.height {
            let sx = frame.width as f64 / intr.width.max(1) as f64;
            let sy = frame.height as f64 / intr.height.max(1) as f64;
            intr.fx *= sx;
            intr.cx *= sx;
            intr.fy *= sy;
            intr.cy *= sy;
            intr.width = frame.width;
            intr.height = frame.height;
        }
        let is_u16 = frame.encoding == "16UC1" || frame.encoding == "mono16";
        let is_f32 = frame.encoding == "32FC1";
        if !is_u16 && !is_f32 {
            return 0;
        }
        let scale = if is_u16 {
            if intr.depth_scale > 0.0 && intr.depth_scale.is_finite() {
                intr.depth_scale
            } else {
                0.001
            }
        } else {
            1.0
        };
        let stride = 4usize;
        let w = frame.width as usize;
        let h = frame.height as usize;
        let w4 = w / stride;
        let h4 = h / stride;
        if w4 < 16 || h4 < 12 {
            return 0;
        }

        let read_d = |u4: usize, v4: usize| -> f64 {
            if u4 >= w4 || v4 >= h4 {
                return 0.0;
            }
            let u = u4 * stride;
            let v = v4 * stride;
            let row_off = v * frame.step;
            if is_u16 {
                let off = row_off + u * 2;
                if off + 2 > frame.data.len() {
                    return 0.0;
                }
                let raw = u16::from_le_bytes([frame.data[off], frame.data[off + 1]]);
                if raw == 0 {
                    0.0
                } else {
                    raw as f64 * scale
                }
            } else {
                let off = row_off + u * 4;
                if off + 4 > frame.data.len() {
                    return 0.0;
                }
                let val = f32::from_le_bytes([
                    frame.data[off],
                    frame.data[off + 1],
                    frame.data[off + 2],
                    frame.data[off + 3],
                ]) as f64;
                if val.is_finite() && val > 0.0 {
                    val
                } else {
                    0.0
                }
            }
        };

        let v_lo = (0.05 * h4 as f64).floor() as usize;
        let v_hi = (0.85 * h4 as f64).ceil().min(h4 as f64) as usize;
        let band_h = v_hi.saturating_sub(v_lo);
        if band_h < 8 {
            return 0;
        }
        // Skip direct-sunlight IR washout frames where overall valid depth collapses.
        let mut valid_px = 0usize;
        for v4 in 0..h4 {
            for u4 in 0..w4 {
                if read_d(u4, v4) > 0.0 {
                    valid_px += 1;
                }
            }
        }
        if valid_px * 100 < (w4 * h4) * MIN_VALID_DEPTH_PCT {
            return 0;
        }
        let min_run_w4 = (18usize + stride - 1) / stride;

        struct RowRun {
            u0: usize,
            u1: usize,
            dl: f64,
            dr: f64,
            v: usize,
        }
        let mut runs: Vec<RowRun> = Vec::new();
        for v4 in v_lo..v_hi {
            let mut u = 1usize;
            while u < w4.saturating_sub(1) {
                if read_d(u, v4) > 0.0 {
                    u += 1;
                    continue;
                }
                let s = u;
                while u < w4 && read_d(u, v4) == 0.0 {
                    u += 1;
                }
                let e = u - 1;
                if e - s + 1 < min_run_w4 {
                    continue;
                }
                let mut dl = 0.0;
                for k in 1..=5 {
                    if s < k {
                        break;
                    }
                    let d = read_d(s - k, v4);
                    if (0.45..=3.80).contains(&d) {
                        dl = d;
                        break;
                    }
                }
                let mut dr = 0.0;
                for k in 1..=5 {
                    if e + k >= w4 {
                        break;
                    }
                    let d = read_d(e + k, v4);
                    if (0.45..=3.80).contains(&d) {
                        dr = d;
                        break;
                    }
                }
                if dl > 0.0 && dr > 0.0 && (dl - dr).abs() <= 0.65 {
                    runs.push(RowRun { u0: s, u1: e, dl, dr, v: v4 });
                }
            }
        }
        if runs.len() < 8 {
            return 0;
        }

        let mut groups: Vec<Vec<&RowRun>> = Vec::new();
        for r in &runs {
            let mut placed = false;
            for g in &mut groups {
                let last = g[g.len() - 1];
                let overlap = r.u1.min(last.u1) as isize - r.u0.max(last.u0) as isize;
                let width_min = (r.u1 - r.u0 + 1).min(last.u1 - last.u0 + 1) as isize;
                if r.v <= last.v + 2
                    && overlap >= (width_min / 2).max(1)
                    && (r.dl - last.dl).abs() <= 0.65
                {
                    g.push(r);
                    placed = true;
                    break;
                }
            }
            if !placed {
                groups.push(vec![r]);
            }
        }

        let map_from_cam = map_body.compose(&self.body_from_cam);
        let cam_from_map = map_from_cam.inverse();
        let cam_xy = [map_from_cam.tx, map_from_cam.ty];
        let min_rows = ((band_h as f64 * 0.25).ceil() as usize).max(8);
        let mut matched = 0usize;

        for g in groups {
            if g.len() < min_rows {
                continue;
            }
            let mut u0s: Vec<usize> = g.iter().map(|r| r.u0).collect();
            let mut u1s: Vec<usize> = g.iter().map(|r| r.u1).collect();
            let mut dls: Vec<f64> = g.iter().map(|r| r.dl).collect();
            let mut drs: Vec<f64> = g.iter().map(|r| r.dr).collect();
            u0s.sort_unstable();
            u1s.sort_unstable();
            dls.sort_by(f64::total_cmp);
            drs.sort_by(f64::total_cmp);
            let mid = g.len() / 2;
            let (hu0, hu1) = (u0s[mid], u1s[mid]);
            let (dl, dr) = (dls[mid], drs[mid]);
            let d_plane = 0.5 * (dl + dr);
            let hv0 = g.first().map(|r| r.v).unwrap_or(0);
            let hv1 = g.last().map(|r| r.v).unwrap_or(0);
            if hu1 <= hu0 + 1 || hv1 <= hv0 + 1 {
                continue;
            }

            let mut total = 0usize;
            let mut zeros = 0usize;
            for v4 in hv0..=hv1 {
                for u4 in hu0..=hu1 {
                    total += 1;
                    if read_d(u4, v4) == 0.0 {
                        zeros += 1;
                    }
                }
            }
            if total == 0 || (zeros as f64 / total as f64) < 0.65 {
                continue;
            }

            // Open-floor pass-through veto: reject doorways where valid floor continues past the plane.
            let mut bot_vals: Vec<f64> = Vec::new();
            let mut bot_far = 0usize;
            for v4 in (hv1 + 1)..h4 {
                for u4 in hu0..=hu1 {
                    let d = read_d(u4, v4);
                    if d > 0.0 {
                        bot_vals.push(d);
                        if d > d_plane + 0.35 {
                            bot_far += 1;
                        }
                    }
                }
            }
            if bot_vals.len() >= 6 {
                let far_frac = bot_far as f64 / bot_vals.len() as f64;
                bot_vals.sort_by(f64::total_cmp);
                let bot_med = bot_vals[bot_vals.len() / 2];
                if far_frac >= 0.25 || bot_med > d_plane + 0.35 {
                    continue;
                }
            }

            let sill_end = (hv1 + 5).min(h4);
            let mut sill_tot = 0usize;
            let mut sill_vals: Vec<f64> = Vec::new();
            for v4 in (hv1 + 1)..sill_end {
                for u4 in hu0..=hu1 {
                    sill_tot += 1;
                    let d = read_d(u4, v4);
                    if d > 0.0 {
                        sill_vals.push(d);
                    }
                }
            }
            let has_solid_sill = if sill_tot > 0 && (sill_vals.len() as f64 / sill_tot as f64) >= 0.40 {
                sill_vals.sort_by(f64::total_cmp);
                (sill_vals[sill_vals.len() / 2] - d_plane).abs() <= 0.45
            } else {
                false
            };

            let vm = (0.5 * (hv0 + hv1) as f64) * stride as f64;
            let ul = hu0 as f64 * stride as f64;
            let ur = hu1 as f64 * stride as f64;
            let pl_w = map_from_cam.transform_point([
                (ul - intr.cx) * dl / intr.fx,
                (vm - intr.cy) * dl / intr.fy,
                dl,
            ]);
            let pr_w = map_from_cam.transform_point([
                (ur - intr.cx) * dr / intr.fx,
                (vm - intr.cy) * dr / intr.fy,
                dr,
            ]);
            let p0 = [pl_w[0], pl_w[1]];
            let p1 = [pr_w[0], pr_w[1]];
            let span = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
            if !(0.35..=4.20).contains(&span) {
                continue;
            }

            let (mut nx, mut ny) = (-(p1[1] - p0[1]) / span, (p1[0] - p0[0]) / span);
            let pmid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];
            if (pmid[0] - cam_xy[0]) * nx + (pmid[1] - cam_xy[1]) * ny < 0.0 {
                nx = -nx;
                ny = -ny;
            }
            let (tx, ty) = ((p1[0] - p0[0]) / span, (p1[1] - p0[1]) / span);

            // When floor glare or sunlight washes out depth below the opening,
            // veto unconditionally if LiDAR sees walkable floor beyond the plane.
            if bot_vals.len() < 6 && !has_solid_sill {
                let mut glare_floor_beyond = 0usize;
                for &[fx, fy, fz] in &self.cached_floor {
                    let s = (fx as f64 - p0[0]) * tx + (fy as f64 - p0[1]) * ty;
                    let sd = (fx as f64 - pmid[0]) * nx + (fy as f64 - pmid[1]) * ny;
                    if s < 0.15 * span || s > 0.85 * span || sd <= 0.35 {
                        continue;
                    }
                    let cp = cam_from_map.transform_point([fx as f64, fy as f64, fz as f64]);
                    if cp[2] <= 0.30 {
                        continue;
                    }
                    let pu = ((intr.fx * (cp[0] / cp[2]) + intr.cx) / stride as f64).round() as isize;
                    let pv = ((intr.fy * (cp[1] / cp[2]) + intr.cy) / stride as f64).round() as isize;
                    if pu >= hu0 as isize
                        && pu <= hu1 as isize
                        && pv >= 0
                        && (pv as usize) < h4
                    {
                        glare_floor_beyond += 1;
                        if glare_floor_beyond >= 4 {
                            break;
                        }
                    }
                }
                if glare_floor_beyond >= 4 {
                    continue;
                }
            }

            // Descending stairwell mouths expose treads below current floor Z behind the opening.
            let mut below_ground = 0usize;
            for &[wx, wy, _wz] in &self.cached_subground {
                let s = (wx as f64 - p0[0]) * tx + (wy as f64 - p0[1]) * ty;
                let sd = (wx as f64 - pmid[0]) * nx + (wy as f64 - pmid[1]) * ny;
                if s >= 0.15 * span && s <= 0.85 * span && sd >= 0.20 {
                    below_ground += 1;
                }
            }
            if below_ground >= 3 {
                continue;
            }

            let mut edge_l = 0usize;
            let mut edge_r = 0usize;
            let mut behind = 0usize;
            let mut behind_in_rgbd = 0usize;
            let mut on_plane = 0usize;
            for &[wx, wy, wz] in &self.cached_scan {
                let p = [wx as f64, wy as f64];
                if dist2(p, p0) <= 0.30 * 0.30 {
                    edge_l += 1;
                }
                if dist2(p, p1) <= 0.30 * 0.30 {
                    edge_r += 1;
                }
                let s = (p[0] - p0[0]) * tx + (p[1] - p0[1]) * ty;
                if s >= 0.15 * span && s <= 0.85 * span {
                    let sd = (p[0] - pmid[0]) * nx + (p[1] - pmid[1]) * ny;
                    if sd >= 0.35 {
                        behind += 1;
                        let cp = cam_from_map.transform_point([p[0], p[1], wz as f64]);
                        if cp[2] >= 0.30 && cp[2] <= RGBD_RELIABLE_MAX_M {
                            let pu = ((intr.fx * (cp[0] / cp[2]) + intr.cx) / stride as f64)
                                .round() as isize;
                            let pv = ((intr.fy * (cp[1] / cp[2]) + intr.cy) / stride as f64)
                                .round() as isize;
                            if pu >= 0
                                && pv >= 0
                                && (pu as usize) < w4
                                && (pv as usize) < h4
                                && read_d(pu as usize, pv as usize) == 0.0
                            {
                                behind_in_rgbd += 1;
                            }
                        }
                    } else if sd.abs() < 0.16 {
                        on_plane += 1;
                    }
                }
            }
            if edge_l < 2 || edge_r < 2 || on_plane > 1 {
                continue;
            }
            if !(behind_in_rgbd >= 3 || (behind >= 3 && has_solid_sill)) {
                continue;
            }
            if self.is_suppressed_by_evict(p0, p1, mono_s)
                || self.contradicts_trail(p0, p1, self.cached_ground_z, mono_s)
                || self.floor_grid_conflicts(p0, p1, self.cached_ground_z, mono_s)
            {
                continue;
            }
            self.record_segment_ex(
                p0,
                p1,
                self.cached_ground_z,
                self.cached_ground_z + 0.18,
                self.cached_ground_z + 1.18,
                mono_s,
                SRC_DEPTH,
                None,
                false,
            );
            matched += 1;
        }
        matched
    }

    /// Record traversed robot footprint, expire old segments, and immediately clear
    /// any segment contradicted by the robot's path or floor-evidence map.
    pub fn prune_and_walk_clear(&mut self, robot_xy: [f64; 2], mono_s: f64) {
        let before_confirmed = self.confirmed_count();
        self.last_mono_s = mono_s;
        while let Some(&(_, ts)) = self.trail.front() {
            if (mono_s - ts) > TRAIL_TTL_S {
                self.trail.pop_front();
            } else {
                break;
            }
        }
        let should_push = self
            .trail
            .back()
            .is_none_or(|(p, _)| dist2([p[0], p[1]], robot_xy) >= 0.20 * 0.20);
        if should_push {
            if self.trail.len() >= MAX_TRAIL_PTS {
                self.trail.pop_front();
            }
            self.trail
                .push_back(([robot_xy[0], robot_xy[1], self.cached_ground_z], mono_s));
        }
        self.mark_floor_traversed(robot_xy, mono_s);

        let mut evicted_cam: Vec<([f64; 2], [f64; 2])> = Vec::new();
        self.segments.retain_mut(|s| {
            let walked = s.walked_through(robot_xy);
            if s.map_door {
                if walked {
                    s.open_until_s = mono_s + DOOR_OPEN_TTL_S;
                    s.mv_consec_bad = 0;
                } else if s.open_until_s.is_finite() && mono_s > s.open_until_s {
                    s.open_until_s = f64::NEG_INFINITY;
                }
                return true;
            }
            if walked && s.is_camera_sourced() {
                evicted_cam.push((s.p0, s.p1));
            }
            mono_s <= s.expires_s && !walked
        });
        for (p0, p1) in evicted_cam {
            self.push_evict_suppress(p0, p1, mono_s);
        }
        self.evict_suppress.retain(|e| mono_s <= e.until_s);
        self.spec_anchors
            .retain(|a| mono_s <= a.last_s + SPECULAR_TTL_S);
        self.prune_floor_conflicts(mono_s);
        if self.confirmed_count() != before_confirmed {
            self.overlay_dirty = true;
            self.rev = self.rev.wrapping_add(1);
        }
    }

    /// Return confirmed 3D glass barrier points distributed proportionally across
    /// all confirmed segments so wide frameless glass walls stay covered end-to-end.
    pub fn overlay_points(&mut self, res_m: f64) -> &[[f64; 3]] {
        if !self.overlay_dirty {
            return &self.overlay_pts;
        }
        self.overlay_pts.clear();
        self.overlay_dirty = false;
        let confirmed: Vec<&GlassSegment> = self
            .segments
            .iter()
            .filter(|s| s.confirmed_blocking(self.last_mono_s))
            .collect();
        if confirmed.is_empty() {
            return &self.overlay_pts;
        }
        let step_z = res_m.clamp(0.16, 0.22);
        let z_levels = ((1.0 / step_z).ceil() as usize + 1).max(2);
        let total_len: f64 = confirmed
            .iter()
            .map(|s| (s.p1[0] - s.p0[0]).hypot(s.p1[1] - s.p0[1]))
            .sum();
        let max_cols = (MAX_OVERLAY_POINTS / z_levels).max(confirmed.len() * 2);
        let base_step_xy = res_m.clamp(0.06, 0.14);
        let need_cols = (total_len / base_step_xy).ceil() as usize + confirmed.len();
        let step_xy = if need_cols > max_cols {
            (total_len / max_cols.saturating_sub(confirmed.len()).max(1) as f64)
                .clamp(base_step_xy, 0.24)
        } else {
            base_step_xy
        };
        for seg in confirmed {
            let (dx, dy) = (seg.p1[0] - seg.p0[0], seg.p1[1] - seg.p0[1]);
            let len = dx.hypot(dy);
            let n_xy = ((len / step_xy).ceil() as usize).max(1);
            let z0 = seg.z_min.max(seg.ground_z + 0.18);
            let z1 = seg.z_max.max(z0 + 0.40).min(seg.ground_z + 2.20);
            for ix in 0..=n_xy {
                let t = (ix as f64) / (n_xy as f64);
                let x = seg.p0[0] + t * dx;
                let y = seg.p0[1] + t * dy;
                for iz in 0..z_levels {
                    if self.overlay_pts.len() >= MAX_OVERLAY_POINTS {
                        return &self.overlay_pts;
                    }
                    let z = (z0 + (iz as f64) * step_z).min(z1);
                    self.overlay_pts.push([x, y, z]);
                }
            }
        }
        &self.overlay_pts
    }

    /// Emit `grid_m`-deduped `[x, y, z_lo, z_hi]` obstacle columns from confirmed segments.
    /// `z_lo = ground_z + 0.22` keeps columns clear of the static floor voxel band in
    /// `mls_core::collect_live_cells` (res = 0.20 m).
    pub fn confirmed_columns(&self, grid_m: f64) -> Vec<[f64; 4]> {
        self.confirmed_columns_for_height(grid_m, 1.60)
    }

    /// Emit confirmed obstacle columns capped to `body_height_m` for floor-to-ceiling
    /// glass so overhead door headers/lintels above body height do not trigger
    /// `in_static_map` suppression inside `mls_core::collect_live_cells`, while
    /// preserving elevated transom clearance (`z_lo >= ground_z + body_height_m`).
    pub fn confirmed_columns_for_height(&self, grid_m: f64, body_height_m: f64) -> Vec<[f64; 4]> {
        let cell = grid_m.max(0.10);
        let h_cap = body_height_m.clamp(0.55, 1.60);
        let mut seen = Vec::<(i32, i32)>::new();
        let mut cols = Vec::new();
        for seg in &self.segments {
            if !seg.confirmed_blocking(self.last_mono_s) {
                continue;
            }
            let (dx, dy) = (seg.p1[0] - seg.p0[0], seg.p1[1] - seg.p0[1]);
            let len = dx.hypot(dy);
            let n = ((len / (0.5 * cell)).ceil() as usize).max(1);
            let z_lo = seg.z_min.max(seg.ground_z + 0.22);
            let body_top = seg.ground_z + h_cap;
            let z_hi = if z_lo >= body_top {
                seg.z_max.max(z_lo + 0.30).min(seg.ground_z + 2.20)
            } else {
                seg.z_max.min(body_top).max(z_lo + 0.25).min(seg.ground_z + 1.60)
            };
            for i in 0..=n {
                let t = (i as f64) / (n as f64);
                let x = seg.p0[0] + t * dx;
                let y = seg.p0[1] + t * dy;
                let key = ((x / cell).floor() as i32, (y / cell).floor() as i32);
                if !seen.contains(&key) {
                    seen.push(key);
                    cols.push([x, y, z_lo, z_hi]);
                }
            }
        }
        cols
    }

    fn verify_plane_3d(
        &self,
        plane_obj: &Value,
        cam_from_map: &RigidTransform,
        cam_xy: [f64; 2],
        intr: &DepthIntrinsics,
    ) -> Option<PlaneCand> {
        let p0 = parse_xy(plane_obj.get("p0")?)?;
        let p1 = parse_xy(plane_obj.get("p1")?)?;
        let span = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
        if !(0.35..=6.50).contains(&span) {
            return None;
        }
        let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];
        let mid_r = (mid[0] - cam_xy[0]).hypot(mid[1] - cam_xy[1]);
        if !(0.30..=5.20).contains(&mid_r) {
            return None;
        }
        let z_min = plane_obj
            .get("z_min")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite())
            .unwrap_or(self.cached_ground_z + 0.18)
            .clamp(self.cached_ground_z + 0.18, self.cached_ground_z + 1.85);
        let z_max = plane_obj
            .get("z_max")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite())
            .unwrap_or(self.cached_ground_z + 1.18)
            .clamp(z_min + 0.30, self.cached_ground_z + 2.20);
        let hole_ratio = plane_obj
            .get("hole_ratio")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let pass_ratio = plane_obj
            .get("pass_through_ratio")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let source = plane_obj
            .get("source")
            .and_then(Value::as_str)
            .unwrap_or("");
        let has_sill = plane_obj
            .get("has_solid_sill")
            .and_then(Value::as_bool)
            .unwrap_or(false);

        let (mut nx, mut ny) = (-(p1[1] - p0[1]) / span, (p1[0] - p0[0]) / span);
        if (mid[0] - cam_xy[0]) * nx + (mid[1] - cam_xy[1]) * ny < 0.0 {
            nx = -nx;
            ny = -ny;
        }
        let (tx, ty) = ((p1[0] - p0[0]) / span, (p1[1] - p0[1]) / span);
        let interior_pad = (0.12 * span).min(0.18);
        let mut behind = 0usize;
        let mut behind_in_rgbd = 0usize;
        let mut on_plane = 0usize;
        for pt in &self.proj_buf {
            let s = (pt.wx as f64 - p0[0]) * tx + (pt.wy as f64 - p0[1]) * ty;
            if s < -0.05 || s > span + 0.05 {
                continue;
            }
            let sd = (pt.wx as f64 - mid[0]) * nx + (pt.wy as f64 - mid[1]) * ny;
            if sd >= 0.30 {
                behind += 1;
                if (pt.cz as f64) <= RGBD_RELIABLE_MAX_M {
                    behind_in_rgbd += 1;
                }
            } else if sd.abs() < 0.16 && s >= interior_pad && s <= span - interior_pad {
                on_plane += 1;
            }
        }
        // Fallback to unclipped cached_scan when pitched-down camera FOV cuts off
        // behind-glass LiDAR returns above v < 0.
        if behind < 3 {
            behind = 0;
            behind_in_rgbd = 0;
            on_plane = 0;
            for &[wx, wy, wz] in &self.cached_scan {
                let cp = cam_from_map.transform_point([wx as f64, wy as f64, wz as f64]);
                if cp[2] < 0.30 || cp[2] > SCAN_LOOKTHROUGH_MAX_M {
                    continue;
                }
                let u = intr.fx * (cp[0] / cp[2]) + intr.cx;
                if u < -40.0 || u > intr.width as f64 + 40.0 {
                    continue;
                }
                let s = (wx as f64 - p0[0]) * tx + (wy as f64 - p0[1]) * ty;
                if s < -0.05 || s > span + 0.05 {
                    continue;
                }
                let sd = (wx as f64 - mid[0]) * nx + (wy as f64 - mid[1]) * ny;
                if sd >= 0.30 {
                    behind += 1;
                    if cp[2] <= RGBD_RELIABLE_MAX_M {
                        behind_in_rgbd += 1;
                    }
                } else if sd.abs() < 0.16 && s >= interior_pad && s <= span - interior_pad {
                    on_plane += 1;
                }
            }
        }

        let handle_ok = on_plane <= 1 || (behind >= 4 && behind >= 2 * on_plane);
        let ok = if source == "rgbd_hole" {
            handle_ok && (behind_in_rgbd >= 3 || (behind >= 3 && has_sill))
        } else {
            (behind >= 3 && behind > on_plane)
                || ((hole_ratio >= 0.50 || pass_ratio >= 0.50) && behind >= 2 && handle_ok)
        };
        ok.then_some(PlaneCand {
            p0,
            p1,
            z_min,
            z_max,
        })
    }

    // GlassGuard Stage 2: depth-hole-free vertical pillar/mullion hypothesis
    // generation from a 2D glass mask + LiDAR returns.
    fn extract_pillar_plane(
        &self,
        obs: &CameraObs,
        map_from_cam: &RigidTransform,
        cam_xy: [f64; 2],
        intr: &DepthIntrinsics,
    ) -> Option<PlaneCand> {
        let [u0, v0, u1, v1] = obs.bbox;
        let (bw, bh) = (u1 - u0, v1 - v0);
        let mut left_raw: Vec<ProjPt> = Vec::new();
        let mut right_raw: Vec<ProjPt> = Vec::new();
        let mut inner_pts: Vec<ProjPt> = Vec::new();

        if let Some(ref m) = obs.mask {
            let sx = m.w as f64 / intr.width.max(1) as f64;
            let sy = m.h as f64 / intr.height.max(1) as f64;
            let band_u = (0.08 * bw * sx).clamp(3.0, 10.0) as isize;
            for &pt in &self.proj_buf {
                if (pt.v as f64) < v0 - 6.0 || (pt.v as f64) > v1 + 6.0 {
                    continue;
                }
                let mx = (pt.u as f64 * sx).floor() as isize;
                let my = (pt.v as f64 * sy).floor() as isize;
                if my < 0 || my >= m.h as isize {
                    continue;
                }
                let (lo, hi) = m.row_bounds[my as usize];
                if hi < lo as isize {
                    continue;
                }
                let left_unclipped = lo > 1;
                let right_unclipped = hi < (m.w as isize - 2);
                if left_unclipped && (mx - lo as isize).abs() <= band_u {
                    left_raw.push(pt);
                } else if right_unclipped && (mx - hi).abs() <= band_u {
                    right_raw.push(pt);
                } else if mx >= 0 && mx < m.w as isize {
                    let (vt, vb) = m.col_bounds[mx as usize];
                    if m.get(mx as usize, my as usize)
                        && mx >= lo as isize + 2
                        && mx <= hi - 2
                        && my >= vt as isize + 2
                        && my <= vb - 2
                    {
                        inner_pts.push(pt);
                    }
                }
            }
        } else {
            let margin_u = (0.08 * bw).clamp(12.0, 36.0);
            for &pt in &self.proj_buf {
                let u = pt.u as f64;
                let v = pt.v as f64;
                if v < v0 || v > v1 {
                    continue;
                }
                if (u - u0).abs() <= margin_u {
                    left_raw.push(pt);
                } else if (u - u1).abs() <= margin_u {
                    right_raw.push(pt);
                } else if u >= u0 + 0.22 * bw
                    && u <= u1 - 0.22 * bw
                    && v >= v0 + 0.15 * bh
                    && v <= v1 - 0.15 * bh
                {
                    inner_pts.push(pt);
                }
            }
        }

        let mut pillars: Vec<PillarCluster> = Vec::with_capacity(6);
        pillars.extend(cluster_depth_pillars(&left_raw, cam_xy, 0.20, true, 1));
        pillars.extend(cluster_depth_pillars(&right_raw, cam_xy, 0.20, true, 1));
        if pillars.len() < 2 {
            pillars.extend(extract_interior_mullions(&inner_pts, u0, u1, cam_xy));
        }
        if pillars.len() < 2 || inner_pts.len() < 3 {
            return None;
        }
        let cam_from_map = map_from_cam.inverse();
        let v_mid = 0.5 * (v0 + v1);
        let dir_l = map_from_cam.rotate([(u0 - intr.cx) / intr.fx, (v_mid - intr.cy) / intr.fy, 1.0]);
        let dir_r = map_from_cam.rotate([(u1 - intr.cx) / intr.fx, (v_mid - intr.cy) / intr.fy, 1.0]);
        let unclipped_v = v0 > 4.0 && v1 < intr.height as f64 - 5.0;
        let stride_in = (inner_pts.len() / 256).max(1);

        let mut best: Option<(f64, PlaneCand)> = None;
        for i in 0..pillars.len() {
            for j in (i + 1)..pillars.len() {
                let (pi, pj) = if pillars[i].u_mean <= pillars[j].u_mean {
                    (pillars[i], pillars[j])
                } else {
                    (pillars[j], pillars[i])
                };
                if pj.u_mean - pi.u_mean < 0.25 * bw || (pi.range_m - pj.range_m).abs() > 1.50 {
                    continue;
                }
                let base_dx = pj.xy[0] - pi.xy[0];
                let base_dy = pj.xy[1] - pi.xy[1];
                let base_len = base_dx.hypot(base_dy);
                if base_len < 0.20 {
                    continue;
                }
                let (tx, ty) = (base_dx / base_len, base_dy / base_len);
                let mut nx = -ty;
                let mut ny = tx;
                let mid0 = [0.5 * (pi.xy[0] + pj.xy[0]), 0.5 * (pi.xy[1] + pj.xy[1])];
                if (mid0[0] - cam_xy[0]) * nx + (mid0[1] - cam_xy[1]) * ny < 0.0 {
                    nx = -nx;
                    ny = -ny;
                }

                // Extend interior mullions toward mask left/right edges (capped at 1.20 m).
                let (mut p0, mut p1) = (pi.xy, pj.xy);
                if !pi.is_outer {
                    if let Some(ext) = intersect_ray_line(cam_xy, [dir_l[0], dir_l[1]], pi.xy, [nx, ny]) {
                        let s = (ext[0] - pi.xy[0]) * tx + (ext[1] - pi.xy[1]) * ty;
                        if (-1.20..0.0).contains(&s) {
                            p0 = ext;
                        }
                    }
                }
                if !pj.is_outer {
                    if let Some(ext) = intersect_ray_line(cam_xy, [dir_r[0], dir_r[1]], pj.xy, [nx, ny]) {
                        let s = (ext[0] - pj.xy[0]) * tx + (ext[1] - pj.xy[1]) * ty;
                        if (0.0..=1.20).contains(&s) {
                            p1 = ext;
                        }
                    }
                }

                let span = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
                if !(0.35..=4.50).contains(&span) {
                    continue;
                }
                // Reject bbox-only hallucinated boxes anchored onto receding corridor side walls (G9).
                if obs.mask.is_none()
                    && self.is_receding_wall_pair(p0, p1, [tx, ty], [nx, ny])
                {
                    continue;
                }
                let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];
                let (vx, vy) = (mid[0] - cam_xy[0], mid[1] - cam_xy[1]);
                let vn = vx.hypot(vy).max(1e-6);
                let incidence = ((vx * nx + vy * ny) / vn).abs();
                if incidence < 0.31 {
                    continue;
                }

                let (mut n_behind, mut n_on, mut n_front, mut n_int) = (0usize, 0usize, 0usize, 0usize);
                for idx in (0..inner_pts.len()).step_by(stride_in) {
                    let pt = inner_pts[idx];
                    let s = (pt.wx as f64 - p0[0]) * tx + (pt.wy as f64 - p0[1]) * ty;
                    if s < 0.10 * span || s > 0.90 * span {
                        continue;
                    }
                    n_int += 1;
                    let sd = (pt.wx as f64 - mid[0]) * nx + (pt.wy as f64 - mid[1]) * ny;
                    if sd >= 0.30 {
                        n_behind += 1;
                    } else if sd.abs() < 0.16 {
                        n_on += 1;
                    } else if sd <= -0.25 {
                        n_front += 1;
                    }
                }
                if n_behind < 3 || n_behind <= n_on || n_front > (n_behind / 3).max(2) {
                    continue;
                }

                // Depth-free projective consistency: clamp probe height into the
                // camera's visible vertical FOV so pitched-down cameras (e.g. -20 deg)
                // do not project z_mid above v < 0.
                let z_raw_lo = pi.z_min.max(pj.z_min).max(self.cached_ground_z + 0.18);
                let z_raw_hi = pi
                    .z_max
                    .min(pj.z_max)
                    .min(self.cached_ground_z + 1.30)
                    .max(z_raw_lo + 0.12);
                let z_mid = if let Some((vz_lo, vz_hi)) = visible_z_bounds_on_vertical(
                    mid,
                    z_raw_lo,
                    z_raw_hi,
                    &cam_from_map,
                    intr,
                    8.0,
                ) {
                    0.5 * (vz_lo + vz_hi)
                } else {
                    (0.5 * (z_raw_lo + z_raw_hi))
                        .clamp(self.cached_ground_z + 0.25, self.cached_ground_z + 1.10)
                };
                let mut in_mask = 0usize;
                for k in 0..7 {
                    let t = 0.10 + 0.80 * (k as f64 / 6.0);
                    let cp = cam_from_map.transform_point([
                        p0[0] + t * (p1[0] - p0[0]),
                        p0[1] + t * (p1[1] - p0[1]),
                        z_mid,
                    ]);
                    if cp[2] <= 0.20 {
                        continue;
                    }
                    let u = intr.fx * (cp[0] / cp[2]) + intr.cx;
                    let v = intr.fy * (cp[1] / cp[2]) + intr.cy;
                    if obs_covers_uv(obs, u, v, intr, 8.0) {
                        in_mask += 1;
                    }
                }
                let f_in_mask = in_mask as f64 / 7.0;
                if f_in_mask < 0.65 {
                    continue;
                }

                // Check foreshortening ratio on vertically unclipped masks to reject
                // near-left + far-background-right pairings.
                let mut e_persp = 0.0;
                if unclipped_v {
                    if let Some(ref m) = obs.mask {
                        let sx = m.w as f64 / intr.width.max(1) as f64;
                        let cl = (pi.u_mean * sx).round().clamp(0.0, (m.w - 1) as f64) as usize;
                        let cr = (pj.u_mean * sx).round().clamp(0.0, (m.w - 1) as f64) as usize;
                        let (lt, lb) = m.col_bounds[cl];
                        let (rt, rb) = m.col_bounds[cr];
                        if lb > lt as isize + 4 && rb > rt as isize + 4 {
                            let hl = (lb - lt as isize) as f64;
                            let hr = (rb - rt as isize) as f64;
                            let cp0 = cam_from_map.transform_point([p0[0], p0[1], z_mid]);
                            let cp1 = cam_from_map.transform_point([p1[0], p1[1], z_mid]);
                            if cp0[2] > 0.30 && cp1[2] > 0.30 {
                                e_persp = ((hr / hl) / (cp0[2] / cp1[2])).ln().abs();
                                if e_persp > 0.45 {
                                    continue;
                                }
                            }
                        }
                    }
                }

                let score = 2.0 * (n_behind as f64 / (n_behind + n_on + 1) as f64)
                    + 1.5 * f_in_mask
                    + if pi.is_outer && pj.is_outer { 0.8 } else { 0.0 }
                    - 2.0 * (n_front as f64 / (n_int + 1) as f64)
                    - e_persp.min(1.0);
                let mut z_min = pi
                    .z_min
                    .min(pj.z_min)
                    .clamp(self.cached_ground_z + 0.18, self.cached_ground_z + 0.90);
                let z_max = pi
                    .z_max
                    .max(pj.z_max)
                    .clamp(z_min + 0.35, self.cached_ground_z + 1.60);
                // Preserve elevated transom clearance when the glass mask's bottom edge
                // sits visibly above robot torso height on full-height door jambs.
                if v1 < intr.height as f64 - 12.0 {
                    if let Some(z_bot) = vertical_z_at_image_v(mid, v1, &cam_from_map, intr) {
                        if z_bot > z_min + 0.20 {
                            z_min = z_bot.min(z_max - 0.20);
                        }
                    }
                }
                let cand = PlaneCand {
                    p0,
                    p1,
                    z_min,
                    z_max,
                };
                if best.as_ref().is_none_or(|(bs, _)| score > *bs) {
                    best = Some((score, cand));
                }
            }
        }
        best.map(|(_, c)| c)
    }

    // GlassGuard Stage 3: project camera-sourced segments into new viewpoints after
    // >= 0.20 m translation or >= 8 deg yaw change, with plane-vs-plane occlusion
    // (SPILL_PLANE_OCC), per-plane spill baseline calibration (SPILL_BASE_N=2),
    // hard-threshold fast eviction, and post-eviction suppression.
    fn verify_segments_multiview(
        &mut self,
        parsed_obs: &[CameraObs],
        cam_from_map: &RigidTransform,
        cam_pos: [f64; 3],
        cam_yaw: f64,
        intr: &DepthIntrinsics,
        mono_s: f64,
    ) {
        self.last_mono_s = mono_s;
        let cam_xy = [cam_pos[0], cam_pos[1]];
        let iw = intr.width as f64;
        let ih = intr.height as f64;
        let mut changed = false;
        let mut keep = vec![true; self.segments.len()];
        let mut evicted_spans: Vec<([f64; 2], [f64; 2])> = Vec::new();
        let occluders: Vec<(usize, [f64; 2], [f64; 2], f64, f64)> = self
            .segments
            .iter()
            .enumerate()
            .filter(|(_, s)| s.confirmed_blocking(mono_s))
            .map(|(i, s)| (i, s.p0, s.p1, s.z_min, s.z_max))
            .collect();

        for (idx, seg) in self.segments.iter_mut().enumerate() {
            // Never let camera detector FN erase LiDAR-only specular segments.
            if !seg.is_camera_sourced() {
                continue;
            }
            if seg.map_door {
                if mono_s - seg.last_door_check_s < 0.20 {
                    continue;
                }
            } else if seg.mv_has_pose {
                let dp = (cam_xy[0] - seg.last_mv_cam_xy[0]).hypot(cam_xy[1] - seg.last_mv_cam_xy[1]);
                let dyaw = wrap_pi(cam_yaw - seg.last_mv_yaw).abs();
                if dp < MV_MIN_MOVE_M && dyaw < MV_MIN_YAW_RAD {
                    continue;
                }
            }

            let span = (seg.p1[0] - seg.p0[0]).hypot(seg.p1[1] - seg.p0[1]).max(1e-6);
            let (nx, ny) = (-(seg.p1[1] - seg.p0[1]) / span, (seg.p1[0] - seg.p0[0]) / span);
            let mid = [0.5 * (seg.p0[0] + seg.p1[0]), 0.5 * (seg.p0[1] + seg.p1[1])];
            let (vx, vy) = (mid[0] - cam_xy[0], mid[1] - cam_xy[1]);
            let vn = vx.hypot(vy).max(1e-6);
            if seg.map_door && vn > 5.0 {
                continue;
            }
            if ((vx * nx + vy * ny) / vn).abs() < 0.26 {
                continue;
            }

            let z_base_lo = seg.z_min.max(seg.ground_z + 0.18);
            let z_base_hi = seg.z_max.min(seg.ground_z + 1.30).max(z_base_lo + 0.20);
            let Some((z_lo, z_hi)) =
                visible_z_bounds_on_vertical(mid, z_base_lo, z_base_hi, cam_from_map, intr, 16.0)
            else {
                continue;
            };
            let dz = (z_hi - z_lo).max(0.08);
            let mut n_vis = 0usize;
            let mut n_off = 0usize;
            for &t in &[0.10_f64, 0.30, 0.50, 0.70, 0.90] {
                let wx = seg.p0[0] + t * (seg.p1[0] - seg.p0[0]);
                let wy = seg.p0[1] + t * (seg.p1[1] - seg.p0[1]);
                for &zf in &[0.20_f64, 0.50, 0.80] {
                    let wz = z_lo + zf * dz;
                    let cp = cam_from_map.transform_point([wx, wy, wz]);
                    if !(0.45..=4.50).contains(&cp[2]) {
                        continue;
                    }
                    let u = intr.fx * (cp[0] / cp[2]) + intr.cx;
                    let v = intr.fy * (cp[1] / cp[2]) + intr.cy;
                    if u < 16.0 || u > iw - 16.0 || v < 16.0 || v > ih - 16.0 {
                        continue;
                    }
                    let oc = ((u / iw) * OCC_COLS as f64) as usize;
                    let or = ((v / ih) * OCC_ROWS as f64) as usize;
                    let cell_z = self.min_lidar_z[or.min(OCC_ROWS - 1) * OCC_COLS + oc.min(OCC_COLS - 1)];
                    if cell_z < (cp[2] as f32) - 0.30 {
                        continue;
                    }
                    if ray_occluded_by_plane(&occluders, idx, cam_pos, [wx, wy, wz]) {
                        continue;
                    }
                    n_vis += 1;
                    let on_any = parsed_obs
                        .iter()
                        .any(|obs| obs_covers_uv(obs, u, v, intr, 8.0));
                    if !on_any {
                        n_off += 1;
                    }
                }
            }
            if n_vis < 6 {
                continue;
            }
            seg.last_mv_cam_xy = cam_xy;
            seg.last_mv_yaw = cam_yaw;
            seg.mv_has_pose = true;
            let off_ratio = n_off as f64 / n_vis as f64;
            if seg.map_door {
                seg.last_door_check_s = mono_s;
                if off_ratio >= MV_BAD_RATIO {
                    seg.mv_consec_bad = seg.mv_consec_bad.saturating_add(1);
                    if seg.mv_consec_bad >= 2 {
                        let was_open = seg.is_open_at(mono_s);
                        seg.open_until_s = mono_s + DOOR_OPEN_TTL_S;
                        if !was_open {
                            changed = true;
                        }
                    }
                } else if off_ratio <= MV_GOOD_RATIO {
                    seg.mv_consec_bad = 0;
                    if seg.is_open_at(mono_s) {
                        seg.open_until_s = f64::NEG_INFINITY;
                        changed = true;
                    }
                }
                continue;
            }
            if off_ratio >= MV_BAD_RATIO {
                seg.mv_bad_views = seg.mv_bad_views.saturating_add(1);
                seg.mv_consec_bad = seg.mv_consec_bad.saturating_add(1);
                if !seg.confirmed() {
                    if seg.mv_consec_bad >= 1 {
                        keep[idx] = false;
                        evicted_spans.push((seg.p0, seg.p1));
                    }
                } else if seg.mv_consec_bad >= 2
                    || (seg.mv_bad_views >= 3 && seg.mv_bad_views > seg.mv_good_views)
                {
                    keep[idx] = false;
                    evicted_spans.push((seg.p0, seg.p1));
                    changed = true;
                }
            } else if seg.mv_base_len < SPILL_BASE_N {
                seg.mv_base_samples[seg.mv_base_len as usize] = off_ratio as f32;
                seg.mv_base_len += 1;
                seg.mv_base_spill = if seg.mv_base_len == 1 {
                    seg.mv_base_samples[0]
                } else {
                    0.5 * (seg.mv_base_samples[0] + seg.mv_base_samples[1])
                };
                if off_ratio <= MV_GOOD_RATIO {
                    seg.mv_good_views = seg.mv_good_views.saturating_add(1);
                    seg.mv_consec_bad = 0;
                    seg.mv_bad_views = seg.mv_bad_views.saturating_sub(1);
                    if !seg.confirmed() {
                        seg.hits = seg.hits.max(CONFIRM_HITS);
                        changed = true;
                    }
                    seg.expires_s = seg.expires_s.max(mono_s + CAMERA_TTL_S);
                }
            } else {
                let eff = ((off_ratio as f32) - seg.mv_base_spill).max(0.0);
                if off_ratio <= MV_GOOD_RATIO {
                    seg.mv_good_views = seg.mv_good_views.saturating_add(1);
                    seg.mv_consec_bad = 0;
                    seg.mv_bad_views = seg.mv_bad_views.saturating_sub(1);
                    if !seg.confirmed() {
                        seg.hits = seg.hits.max(CONFIRM_HITS);
                        changed = true;
                    }
                    seg.expires_s = seg.expires_s.max(mono_s + CAMERA_TTL_S);
                }
                if eff > SPILL_TUG_START && eff > seg.mv_last_eff + 0.01 {
                    seg.mv_tug = seg.mv_tug.saturating_add(1);
                } else if eff < seg.mv_last_eff - 0.01 {
                    seg.mv_tug = seg.mv_tug.saturating_sub(1);
                }
                seg.mv_last_eff = eff;
                if seg.mv_tug >= SPILL_PERSIST {
                    keep[idx] = false;
                    evicted_spans.push((seg.p0, seg.p1));
                    if seg.confirmed() {
                        changed = true;
                    }
                }
            }
        }

        if keep.iter().any(|&k| !k) {
            let mut i = 0usize;
            self.segments.retain(|_| {
                let k = keep[i];
                i += 1;
                k
            });
            for (p0, p1) in evicted_spans {
                self.push_evict_suppress(p0, p1, mono_s);
            }
        }
        if changed {
            self.overlay_dirty = true;
            self.rev = self.rev.wrapping_add(1);
        }
    }

    fn push_evict_suppress(&mut self, p0: [f64; 2], p1: [f64; 2], mono_s: f64) {
        self.evict_suppress.retain(|e| mono_s <= e.until_s);
        let span = (p1[0] - p0[0]).hypot(p1[1] - p0[1]).max(1e-6);
        let normal = [-(p1[1] - p0[1]) / span, (p1[0] - p0[0]) / span];
        if self.evict_suppress.len() >= 32 {
            self.evict_suppress.remove(0);
        }
        self.evict_suppress.push(EvictSuppress {
            p0,
            p1,
            normal,
            until_s: mono_s + EVICT_SUPPRESS_TTL_S,
        });
    }

    fn is_suppressed_by_evict(&self, p0: [f64; 2], p1: [f64; 2], mono_s: f64) -> bool {
        let span = (p1[0] - p0[0]).hypot(p1[1] - p0[1]).max(1e-6);
        let normal = [-(p1[1] - p0[1]) / span, (p1[0] - p0[0]) / span];
        let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];
        self.evict_suppress.iter().any(|e| {
            mono_s <= e.until_s
                && (normal[0] * e.normal[0] + normal[1] * e.normal[1]).abs() >= EVICT_SUPPRESS_NDOT
                && dist2_pt_seg(mid, e.p0, e.p1) <= EVICT_SUPPRESS_LAT_M * EVICT_SUPPRESS_LAT_M
        })
    }

    fn is_receding_wall_pair(
        &self,
        p0: [f64; 2],
        p1: [f64; 2],
        t: [f64; 2],
        n: [f64; 2],
    ) -> bool {
        let count_ahead = |anchor: [f64; 2]| -> usize {
            let mut hits = 0usize;
            for &[wx, wy, _wz] in &self.cached_scan {
                let dx = wx as f64 - anchor[0];
                let dy = wy as f64 - anchor[1];
                let dt = (dx * t[0] + dy * t[1]).abs();
                let dn = dx * n[0] + dy * n[1];
                if dt <= 0.15 && (-0.85..=-0.15).contains(&dn) {
                    hits += 1;
                    if hits >= 3 {
                        return hits;
                    }
                }
            }
            hits
        };
        count_ahead(p0) >= 3 && count_ahead(p1) >= 3
    }

    // Reject false planes floating over open floor where non-masked floor returns
    // beyond the plane pass above base-sill height `0.16 m`.
    fn unmasked_floor_beyond(
        &self,
        p0: [f64; 2],
        p1: [f64; 2],
        parsed_obs: &[CameraObs],
        cam_from_map: &RigidTransform,
        cam_xy: [f64; 2],
        cam_z: f64,
        intr: &DepthIntrinsics,
    ) -> bool {
        let span = (p1[0] - p0[0]).hypot(p1[1] - p0[1]).max(1e-6);
        let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];
        let (tx, ty) = ((p1[0] - p0[0]) / span, (p1[1] - p0[1]) / span);
        let (mut nx, mut ny) = (-ty, tx);
        if (mid[0] - cam_xy[0]) * nx + (mid[1] - cam_xy[1]) * ny < 0.0 {
            nx = -nx;
            ny = -ny;
        }
        let plane_dist = (mid[0] - cam_xy[0]) * nx + (mid[1] - cam_xy[1]) * ny;
        if plane_dist <= 0.30 {
            return false;
        }
        let cam_h = (cam_z - self.cached_ground_z).max(0.20);
        let z_clear_thresh = self.cached_ground_z + (0.22_f64).min(0.45 * cam_h);
        let iw = intr.width as f64;
        let ih = intr.height as f64;
        let mut bad = 0usize;
        for &[fx, fy, fz] in &self.cached_floor {
            let s = (fx as f64 - p0[0]) * tx + (fy as f64 - p0[1]) * ty;
            if s < 0.15 * span || s > 0.85 * span {
                continue;
            }
            let sd = (fx as f64 - mid[0]) * nx + (fy as f64 - mid[1]) * ny;
            if sd < 0.25 {
                continue;
            }
            let ray_dn = (fx as f64 - cam_xy[0]) * nx + (fy as f64 - cam_xy[1]) * ny;
            if ray_dn <= plane_dist + 0.10 {
                continue;
            }
            let t_plane = plane_dist / ray_dn;
            let z_at_plane = cam_z + t_plane * (fz as f64 - cam_z);
            if z_at_plane < z_clear_thresh {
                continue;
            }
            let cp = cam_from_map.transform_point([fx as f64, fy as f64, fz as f64]);
            if cp[2] <= 0.30 {
                continue;
            }
            let u = intr.fx * (cp[0] / cp[2]) + intr.cx;
            let v = intr.fy * (cp[1] / cp[2]) + intr.cy;
            if u < 16.0 || u > iw - 16.0 || v < 16.0 || v > ih - 16.0 {
                continue;
            }
            let on_any = parsed_obs
                .iter()
                .any(|obs| obs_covers_uv(obs, u, v, intr, 4.0));
            if !on_any {
                bad += 1;
                if bad >= 4 {
                    return true;
                }
            }
        }
        false
    }

    fn mark_floor_traversed(&mut self, robot_xy: [f64; 2], mono_s: f64) {
        // Stamp only the robot's current 0.20 m floor cell (up to 0.28 m diagonal reach);
        // a 3x3 stamp reaches 0.566 m diagonally and falsely evicts real oblique glass walls
        // during legal wall-parallel gliding, while walked_through/contradicts_trail already
        // handle exact Euclidean walkthrough clearing.
        let cell = floor_cell_mut_in(
            &mut self.floor_grid,
            robot_xy[0],
            robot_xy[1],
            self.cached_ground_z,
            mono_s,
        );
        cell.traversed = true;
        cell.ground_z = self.cached_ground_z;
        cell.last_s = mono_s;
    }

    fn floor_cell_get(&self, x: f64, y: f64, ground_z: f64, mono_s: f64) -> Option<&FloorCell> {
        let ix = (x / FLOOR_CELL_M).floor() as i32;
        let iy = (y / FLOOR_CELL_M).floor() as i32;
        let slot = (iy.rem_euclid(FLOOR_GRID_DIM as i32) as usize) * FLOOR_GRID_DIM
            + (ix.rem_euclid(FLOOR_GRID_DIM as i32) as usize);
        let cell = &self.floor_grid[slot];
        (cell.ix == ix
            && cell.iy == iy
            && (mono_s - cell.last_s) <= FLOOR_EVIDENCE_TTL_S
            && (cell.ground_z - ground_z).abs() <= 0.45)
            .then_some(cell)
    }

    fn contradicts_trail(&self, p0: [f64; 2], p1: [f64; 2], ground_z: f64, mono_s: f64) -> bool {
        if self.trail.is_empty() {
            return false;
        }
        let q0 = [p0[0] + 0.08 * (p1[0] - p0[0]), p0[1] + 0.08 * (p1[1] - p0[1])];
        let q1 = [p0[0] + 0.92 * (p1[0] - p0[0]), p0[1] + 0.92 * (p1[1] - p0[1])];
        let len2 = dist2(p0, p1);
        let clear_r2 = if len2 <= 0.60 * 0.60 {
            0.28 * 0.28
        } else {
            0.22 * 0.22
        };
        let mut prev: Option<[f64; 3]> = None;
        for &(cur, ts) in &self.trail {
            if (mono_s - ts) > TRAIL_TTL_S {
                prev = None;
                continue;
            }
            if (cur[2] - ground_z).abs() <= 0.35 {
                if dist2_pt_seg([cur[0], cur[1]], q0, q1) <= clear_r2 {
                    return true;
                }
                if let Some(a) = prev {
                    if dist2([a[0], a[1]], [cur[0], cur[1]]) <= 1.5 * 1.5
                        && segments_intersect([a[0], a[1]], [cur[0], cur[1]], q0, q1)
                    {
                        return true;
                    }
                }
            }
            prev = Some(cur);
        }
        false
    }

    // Evict segments whose footprint the robot physically traversed on the same floor.
    fn floor_grid_conflicts(&self, p0: [f64; 2], p1: [f64; 2], ground_z: f64, mono_s: f64) -> bool {
        for k in 0..7 {
            let t = 0.15 + 0.70 * (k as f64 / 6.0);
            let x = p0[0] + t * (p1[0] - p0[0]);
            let y = p0[1] + t * (p1[1] - p0[1]);
            if self
                .floor_cell_get(x, y, ground_z, mono_s)
                .is_some_and(|c| c.traversed)
            {
                return true;
            }
        }
        false
    }

    fn prune_floor_conflicts(&mut self, mono_s: f64) {
        let before = self.confirmed_count();
        let mut keep = vec![true; self.segments.len()];
        for (idx, seg) in self.segments.iter().enumerate() {
            if seg.map_door {
                continue;
            }
            if self.contradicts_trail(seg.p0, seg.p1, seg.ground_z, mono_s)
                || self.floor_grid_conflicts(seg.p0, seg.p1, seg.ground_z, mono_s)
            {
                keep[idx] = false;
            }
        }
        if keep.iter().any(|&k| !k) {
            let mut i = 0usize;
            self.segments.retain(|_| {
                let k = keep[i];
                i += 1;
                k
            });
        }
        if self.confirmed_count() != before {
            self.overlay_dirty = true;
            self.rev = self.rev.wrapping_add(1);
        }
    }

    // Reject specular-only phantom walls when LiDAR sees continuous walkable floor
    // at ground_z +/- 0.15 m across [plane_r - 0.10, plane_r + 0.50] with no
    // continuous vertical glass-pane band on the plane.
    fn specular_walkable_floor_veto(
        &self,
        p0: [f64; 2],
        p1: [f64; 2],
        sensor_origin: [f64; 3],
        ground_z: f64,
        xyzh: &[f32],
        interior_only: bool,
    ) -> bool {
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let span = dx.hypot(dy);
        if span < 0.10 {
            return false;
        }
        let (tx, ty) = (dx / span, dy / span);
        let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];
        let (mut nx, mut ny) = (-ty, tx);
        let mut plane_d = (mid[0] - sensor_origin[0]) * nx + (mid[1] - sensor_origin[1]) * ny;
        if plane_d < 0.0 {
            nx = -nx;
            ny = -ny;
            plane_d = -plane_d;
        }
        if plane_d < 0.25 {
            return false;
        }

        let s_lo = if interior_only { 0.10 * span } else { -0.02 };
        let s_hi = if interior_only { 0.90 * span } else { span + 0.02 };
        let s_mid = 0.5 * (s_lo + s_hi);
        let floor_lo = ground_z - 0.15;
        let floor_hi = ground_z + 0.15;
        let pane_lo = ground_z + 0.18;
        let pane_hi = ground_z + 1.60;

        let mut floor_bands = [0u16; 3];
        let mut pane_cnt = 0u16;
        let mut pane_halves = [0u16; 2];
        let mut pane_z_min = f64::INFINITY;
        let mut pane_z_max = f64::NEG_INFINITY;

        for pt in xyzh.chunks_exact(4) {
            let wz = pt[2] as f64;
            let is_floor = wz >= floor_lo && wz <= floor_hi;
            let is_pane_z = wz >= pane_lo && wz <= pane_hi;
            if !is_floor && !is_pane_z {
                continue;
            }
            let rdx = pt[0] as f64 - sensor_origin[0];
            let rdy = pt[1] as f64 - sensor_origin[1];
            let r_pt = rdx.hypot(rdy);
            if r_pt < 0.25 {
                continue;
            }
            let cos_inc = (rdx * nx + rdy * ny) / r_pt;
            if cos_inc <= 0.20 {
                continue;
            }
            let plane_r = plane_d / cos_inc;
            let dr = r_pt - plane_r;
            if is_floor && (-0.10..=0.50).contains(&dr) {
                let scale = plane_r / r_pt;
                let ix = sensor_origin[0] + rdx * scale;
                let iy = sensor_origin[1] + rdy * scale;
                let s = (ix - p0[0]) * tx + (iy - p0[1]) * ty;
                if s >= s_lo && s <= s_hi {
                    let b = if dr < 0.10 { 0 } else if dr < 0.30 { 1 } else { 2 };
                    floor_bands[b] = floor_bands[b].saturating_add(1);
                }
            }
            if is_pane_z && dr.abs() <= 0.15 {
                let scale = plane_r / r_pt;
                let ix = sensor_origin[0] + rdx * scale;
                let iy = sensor_origin[1] + rdy * scale;
                let s = (ix - p0[0]) * tx + (iy - p0[1]) * ty;
                if s >= s_lo && s <= s_hi {
                    pane_cnt = pane_cnt.saturating_add(1);
                    let half = usize::from(s >= s_mid);
                    pane_halves[half] = pane_halves[half].saturating_add(1);
                    pane_z_min = pane_z_min.min(wz);
                    pane_z_max = pane_z_max.max(wz);
                }
            }
        }

        let continuous_floor = floor_bands[0] >= 2 && floor_bands[1] >= 2 && floor_bands[2] >= 2;
        if !continuous_floor {
            return false;
        }
        let has_vertical_pane = if interior_only {
            pane_halves[0] >= 2
                && pane_halves[1] >= 2
                && (pane_z_max - pane_z_min) >= 0.25
                && pane_z_min <= ground_z + 0.70
        } else {
            pane_cnt >= 4
                && (pane_z_max - pane_z_min) >= 0.22
                && pane_z_min <= ground_z + 0.70
        };
        !has_vertical_pane
    }

    fn extract_inplace_specular(
        &mut self,
        bins: &[AzBin; N_BINS],
        sensor_origin: [f64; 3],
        ground_z: f64,
        xyzh: &[f32],
        mono_s: f64,
    ) {
        let mut visited = [false; N_BINS];
        for start in 0..N_BINS {
            if visited[start] || bins[start].spec_cnt == 0 {
                continue;
            }
            let mut s = start;
            let mut guard = 0usize;
            while bins[(s + N_BINS - 1) % N_BINS].spec_cnt > 0 && guard < N_BINS {
                s = (s + N_BINS - 1) % N_BINS;
                guard += 1;
            }
            if guard >= N_BINS {
                return;
            }
            let mut width = 0usize;
            let mut total_cnt = 0u32;
            let mut sum_x = 0.0;
            let mut sum_y = 0.0;
            let mut min_r = f64::INFINITY;
            let mut cur = s;
            while bins[cur].spec_cnt > 0 && width < N_BINS {
                visited[cur] = true;
                let b = bins[cur];
                total_cnt += b.spec_cnt as u32;
                sum_x += b.spec_sum_x;
                sum_y += b.spec_sum_y;
                min_r = min_r.min(b.spec_min_r);
                cur = (cur + 1) % N_BINS;
                width += 1;
            }
            // Real Fresnel glass hotspots span >= 4 deg (width >= 2 bins) and transmit
            // through >= 2 interior bins; single-bin spikes or grazing corners match
            // narrow metal latches, poles, and cabinet trims (G8/G12).
            if width < 2 || width > 5 || total_cnt < 4 || !min_r.is_finite() {
                continue;
            }
            let mut behind_inside = 0usize;
            let mut peak_bin = s;
            let mut peak_cnt = 0u16;
            for k in 0..width {
                let bi = (s + k) % N_BINS;
                let b = &bins[bi];
                if b.spec_cnt > peak_cnt {
                    peak_cnt = b.spec_cnt;
                    peak_bin = bi;
                }
                if b.behind_cnt >= 2 {
                    behind_inside += 1;
                }
            }
            let center_bin = (s + width / 2) % N_BINS;
            let center_ok =
                bins[peak_bin].behind_cnt >= 1 || bins[center_bin].behind_cnt >= 1;
            if behind_inside < 2 || !center_ok {
                continue;
            }
            let cx = sum_x / (total_cnt as f64);
            let cy = sum_y / (total_cnt as f64);
            let (rx, ry) = (cx - sensor_origin[0], cy - sensor_origin[1]);
            let rn = rx.hypot(ry).max(1e-6);
            let (tx, ty) = (-ry / rn, rx / rn);
            let half = (0.5 * (width as f64) * BIN_RAD * rn).clamp(0.12, 0.25);
            let p0 = [cx - tx * half, cy - ty * half];
            let p1 = [cx + tx * half, cy + ty * half];
            if self.specular_walkable_floor_veto(p0, p1, sensor_origin, ground_z, xyzh, false) {
                continue;
            }
            self.record_segment_ex(
                p0,
                p1,
                ground_z,
                ground_z + 0.18,
                ground_z + 1.18,
                mono_s,
                SRC_SPEC,
                None,
                false,
            );
            self.record_spec_anchor(cx, cy, sensor_origin[0], sensor_origin[1], ground_z, mono_s);
        }
    }

    fn record_spec_anchor(
        &mut self,
        x: f64,
        y: f64,
        sensor_x: f64,
        sensor_y: f64,
        ground_z: f64,
        mono_s: f64,
    ) {
        for a in &mut self.spec_anchors {
            if dist2([a.x, a.y], [x, y]) <= 0.16 * 0.16 && (a.ground_z - ground_z).abs() <= 0.25 {
                if mono_s - a.last_s >= MIN_CONFIRM_DT_S {
                    a.hits = a.hits.saturating_add(1);
                    a.last_s = mono_s;
                }
                a.x = 0.5 * (a.x + x);
                a.y = 0.5 * (a.y + y);
                a.sensor_x = 0.5 * (a.sensor_x + sensor_x);
                a.sensor_y = 0.5 * (a.sensor_y + sensor_y);
                a.ground_z = ground_z;
                return;
            }
        }
        if self.spec_anchors.len() >= MAX_SPEC_ANCHORS {
            if let Some((idx, _)) = self
                .spec_anchors
                .iter()
                .enumerate()
                .min_by(|a, b| a.1.last_s.total_cmp(&b.1.last_s))
            {
                self.spec_anchors.swap_remove(idx);
            }
        }
        self.spec_anchors.push(SpecAnchor {
            x,
            y,
            sensor_x,
            sensor_y,
            ground_z,
            last_s: mono_s,
            hits: 1,
        });
    }

    fn merge_specular_planes(
        &mut self,
        bins: &[AzBin; N_BINS],
        tibebu: &[bool; N_BINS],
        sensor_origin: [f64; 3],
        ground_z: f64,
        xyzh: &[f32],
        mono_s: f64,
    ) {
        let confirmed: Vec<SpecAnchor> = self
            .spec_anchors
            .iter()
            .copied()
            .filter(|a| a.hits >= CONFIRM_HITS && (a.ground_z - ground_z).abs() <= 0.25)
            .collect();
        if confirmed.len() < 2 {
            return;
        }
        let mut used = vec![false; confirmed.len()];
        for i in 0..confirmed.len() {
            if used[i] {
                continue;
            }
            for j in (i + 1)..confirmed.len() {
                if used[j] {
                    continue;
                }
                let d_ij = (confirmed[j].x - confirmed[i].x).hypot(confirmed[j].y - confirmed[i].y);
                if !(0.25..=3.80).contains(&d_ij) {
                    continue;
                }
                let mut cluster = vec![i, j];
                let (ux, uy) = (
                    (confirmed[j].x - confirmed[i].x) / d_ij,
                    (confirmed[j].y - confirmed[i].y) / d_ij,
                );
                let (nx0, ny0) = (-uy, ux);
                for k in 0..confirmed.len() {
                    if k == i || k == j || used[k] {
                        continue;
                    }
                    let dx = confirmed[k].x - confirmed[i].x;
                    let dy = confirmed[k].y - confirmed[i].y;
                    if (dx * nx0 + dy * ny0).abs() <= 0.10 {
                        cluster.push(k);
                    }
                }
                let pts: Vec<[f64; 2]> = cluster
                    .iter()
                    .map(|&idx| [confirmed[idx].x, confirmed[idx].y])
                    .collect();
                let Some((mx, my, tx, ty, nx, ny)) = pca_line_2d(&pts) else {
                    continue;
                };
                if pts
                    .iter()
                    .any(|p| ((p[0] - mx) * nx + (p[1] - my) * ny).abs() > 0.10)
                {
                    continue;
                }
                let mut s_min = f64::INFINITY;
                let mut s_max = f64::NEG_INFINITY;
                for p in &pts {
                    let s = (p[0] - mx) * tx + (p[1] - my) * ty;
                    s_min = s_min.min(s);
                    s_max = s_max.max(s);
                }
                let span = s_max - s_min;
                if !(0.25..=4.50).contains(&span) {
                    continue;
                }
                let mut behind_ok = 0usize;
                let mut on_plane_solid = 0usize;
                let mut tibebu_hits = 0usize;
                for s_step in 1..12 {
                    let t = s_step as f64 / 12.0;
                    let s = s_min + t * span;
                    let wx = mx + s * tx;
                    let wy = my + s * ty;
                    let dx = wx - sensor_origin[0];
                    let dy = wy - sensor_origin[1];
                    let plane_r = dx.hypot(dy);
                    if !(0.30..=5.0).contains(&plane_r) {
                        continue;
                    }
                    let mut ang = dy.atan2(dx);
                    if ang < 0.0 {
                        ang += 2.0 * PI;
                    }
                    let bi = ((ang * (N_BINS as f64 / (2.0 * PI))) as usize).min(N_BINS - 1);
                    let b = &bins[bi];
                    if b.all_cnt == 0 {
                        continue;
                    }
                    if b.max_r >= plane_r + 0.35 {
                        behind_ok += 1;
                    } else if (b.min_r - plane_r).abs() < 0.15 {
                        on_plane_solid += 1;
                    }
                    if tibebu[bi] {
                        tibebu_hits += 1;
                    }
                }
                if (behind_ok + tibebu_hits) < 2 || on_plane_solid > behind_ok + 1 {
                    continue;
                }

                // Stationary anchor pairs stay strictly bounded to [s_min, s_max] (no open-air
                // extrapolation and subject to walkable-floor veto against bollard pairs).
                // Sliding Fresnel tracks observed from translated sensor poses along the plane
                // tangent extend along verified transparent/Tibebu rays up to MAX_PLANE_EXT_M.
                let mut sensor_t_min = f64::INFINITY;
                let mut sensor_t_max = f64::NEG_INFINITY;
                for &idx in &cluster {
                    let st = (confirmed[idx].sensor_x - mx) * tx
                        + (confirmed[idx].sensor_y - my) * ty;
                    sensor_t_min = sensor_t_min.min(st);
                    sensor_t_max = sensor_t_max.max(st);
                }
                let sliding_fresnel = (sensor_t_max - sensor_t_min) >= 0.15;
                let mut final_min = s_min;
                let mut final_max = s_max;
                if sliding_fresnel {
                    let ext_step = 0.15_f64;
                    let max_steps = (MAX_PLANE_EXT_M / ext_step).round() as usize;
                    for dir in [-1.0_f64, 1.0_f64] {
                        let mut s_cur = if dir < 0.0 { s_min } else { s_max };
                        let mut gap_miss = 0usize;
                        for _ in 0..max_steps {
                            let s_next = s_cur + dir * ext_step;
                            if (final_max - final_min) + ext_step > 4.50 {
                                break;
                            }
                            let wx = mx + s_next * tx;
                            let wy = my + s_next * ty;
                            let dx = wx - sensor_origin[0];
                            let dy = wy - sensor_origin[1];
                            let plane_r = dx.hypot(dy);
                            if !(0.30..=4.80).contains(&plane_r) {
                                break;
                            }
                            let mut ang = dy.atan2(dx);
                            if ang < 0.0 {
                                ang += 2.0 * PI;
                            }
                            let bi = ((ang * (N_BINS as f64 / (2.0 * PI))) as usize).min(N_BINS - 1);
                            let b = &bins[bi];
                            let solid_on_plane =
                                b.all_cnt > 0 && b.min_r <= plane_r + 0.18 && b.max_r < plane_r + 0.35;
                            let transparent_hit =
                                b.max_r >= plane_r + 0.35 && b.min_r > plane_r + 0.18;
                            if solid_on_plane {
                                break;
                            }
                            if transparent_hit || tibebu[bi] {
                                s_cur = s_next;
                                gap_miss = 0;
                                if dir < 0.0 {
                                    final_min = s_next;
                                } else {
                                    final_max = s_next;
                                }
                            } else {
                                gap_miss += 1;
                                if gap_miss >= 2 {
                                    break;
                                }
                                s_cur = s_next;
                            }
                        }
                    }
                }
                let p0 = [mx + final_min * tx, my + final_min * ty];
                let p1 = [mx + final_max * tx, my + final_max * ty];
                if !sliding_fresnel
                    && self.specular_walkable_floor_veto(p0, p1, sensor_origin, ground_z, xyzh, true)
                {
                    continue;
                }
                let tmp = GlassSegment {
                    p0,
                    p1,
                    ground_z,
                    z_min: ground_z + 0.18,
                    z_max: ground_z + 1.18,
                    hits: CONFIRM_HITS,
                    last_confirm_s: mono_s,
                    expires_s: mono_s + SPECULAR_TTL_S,
                    source_mask: SRC_SPEC,
                    last_mv_cam_xy: [0.0; 2],
                    last_mv_yaw: 0.0,
                    mv_has_pose: false,
                    mv_good_views: 0,
                    mv_bad_views: 0,
                    mv_consec_bad: 0,
                    mv_base_samples: [0.0; 2],
                    mv_base_len: 0,
                    mv_base_spill: 0.0,
                    mv_last_eff: 0.0,
                    mv_tug: 0,
                    map_door: false,
                    door_hint: false,
                    open_until_s: f64::NEG_INFINITY,
                    last_door_check_s: f64::NEG_INFINITY,
                };
                if !tmp.walked_through([sensor_origin[0], sensor_origin[1]])
                    && !self.contradicts_trail(p0, p1, ground_z, mono_s)
                {
                    self.record_confirmed_plane(p0, p1, ground_z, mono_s);
                    for &idx in &cluster {
                        used[idx] = true;
                    }
                    break;
                }
            }
        }
    }

    fn record_confirmed_plane(&mut self, p0: [f64; 2], p1: [f64; 2], ground_z: f64, mono_s: f64) {
        let mut geom_changed = false;
        for seg in &mut self.segments {
            if let Some((np0, np1)) = collinear_merge(seg, p0, p1, ground_z) {
                if seg.map_door {
                    if seg.is_open_at(mono_s) {
                        seg.open_until_s = f64::NEG_INFINITY;
                        seg.mv_consec_bad = 0;
                        self.overlay_dirty = true;
                        self.rev = self.rev.wrapping_add(1);
                    }
                    return;
                }
                let was_confirmed = seg.confirmed();
                let shift = seg_shift(seg.p0, seg.p1, seg.ground_z, np0, np1, ground_z);
                seg.p0 = np0;
                seg.p1 = np1;
                seg.ground_z = ground_z;
                seg.hits = seg.hits.max(CONFIRM_HITS);
                seg.last_confirm_s = mono_s;
                seg.expires_s = seg.expires_s.max(mono_s + SPECULAR_TTL_S);
                seg.source_mask |= SRC_SPEC;
                if !was_confirmed || shift > GEOM_UPDATE_EPS_M {
                    geom_changed = true;
                }
                if geom_changed {
                    self.overlay_dirty = true;
                    self.rev = self.rev.wrapping_add(1);
                }
                return;
            }
        }
        if self.segments.len() >= MAX_SEGMENTS {
            if let Some((idx, _)) = self
                .segments
                .iter()
                .enumerate()
                .min_by(|a, b| a.1.expires_s.total_cmp(&b.1.expires_s))
            {
                self.segments.swap_remove(idx);
            }
        }
        self.segments.push(GlassSegment {
            p0,
            p1,
            ground_z,
            z_min: ground_z + 0.18,
            z_max: ground_z + 1.18,
            hits: CONFIRM_HITS,
            last_confirm_s: mono_s,
            expires_s: mono_s + SPECULAR_TTL_S,
            source_mask: SRC_SPEC,
            last_mv_cam_xy: [0.0; 2],
            last_mv_yaw: 0.0,
            mv_has_pose: false,
            mv_good_views: 0,
            mv_bad_views: 0,
            mv_consec_bad: 0,
            mv_base_samples: [0.0; 2],
            mv_base_len: 0,
            mv_base_spill: 0.0,
            mv_last_eff: 0.0,
            mv_tug: 0,
            map_door: false,
            door_hint: false,
            open_until_s: f64::NEG_INFINITY,
            last_door_check_s: f64::NEG_INFINITY,
        });
        self.overlay_dirty = true;
        self.rev = self.rev.wrapping_add(1);
    }

    #[allow(clippy::too_many_arguments)]
    fn record_segment_ex(
        &mut self,
        p0: [f64; 2],
        p1: [f64; 2],
        ground_z: f64,
        z_min: f64,
        z_max: f64,
        mono_s: f64,
        src: u8,
        mv_pose: Option<([f64; 2], f64)>,
        door_hint: bool,
    ) {
        let ttl = if (src & SRC_CAM) != 0 {
            CAMERA_TTL_S
        } else if (src & SRC_DEPTH) != 0 {
            DEPTH_TTL_S
        } else {
            SPECULAR_TTL_S
        };
        let tol = if (src & (SRC_CAM | SRC_DEPTH)) != 0 {
            0.40
        } else {
            0.30
        };
        for seg in &mut self.segments {
            let d_same = dist2(seg.p0, p0).max(dist2(seg.p1, p1));
            let d_flip = dist2(seg.p0, p1).max(dist2(seg.p1, p0));
            let direct_match = d_same.min(d_flip) <= tol * tol
                && (seg.ground_z - ground_z).abs() <= 0.25;
            let merged = if direct_match {
                let (a, b) = if d_flip < d_same { (p1, p0) } else { (p0, p1) };
                Some((
                    [0.5 * (seg.p0[0] + a[0]), 0.5 * (seg.p0[1] + a[1])],
                    [0.5 * (seg.p1[0] + b[0]), 0.5 * (seg.p1[1] + b[1])],
                ))
            } else {
                collinear_merge(seg, p0, p1, ground_z)
            };
            if let Some((np0, np1)) = merged {
                if seg.map_door {
                    if seg.is_open_at(mono_s) {
                        seg.open_until_s = f64::NEG_INFINITY;
                        seg.mv_consec_bad = 0;
                        self.overlay_dirty = true;
                        self.rev = self.rev.wrapping_add(1);
                    }
                    return;
                }
                let was_confirmed = seg.confirmed();
                let old_p0 = seg.p0;
                let old_p1 = seg.p1;
                let old_gz = seg.ground_z;
                seg.source_mask |= src;
                seg.door_hint |= door_hint;
                seg.z_min = seg.z_min.min(z_min);
                seg.z_max = seg.z_max.max(z_max);
                if mono_s - seg.last_confirm_s >= MIN_CONFIRM_DT_S {
                    seg.hits = seg.hits.saturating_add(1);
                    seg.last_confirm_s = mono_s;
                }
                if let Some((xy, yaw)) = mv_pose {
                    seg.last_mv_cam_xy = xy;
                    seg.last_mv_yaw = yaw;
                    seg.mv_has_pose = true;
                }
                if seg.confirmed() {
                    seg.p0 = np0;
                    seg.p1 = np1;
                    seg.ground_z = ground_z;
                    seg.expires_s = seg.expires_s.max(mono_s + ttl);
                    // Gate revision bumps on real state/geometry change so stationary
                    // refreshes never defeat `TeleopAvoidPlanner`'s dead-end latch.
                    if !was_confirmed
                        || seg_shift(old_p0, old_p1, old_gz, np0, np1, ground_z) > GEOM_UPDATE_EPS_M
                    {
                        self.overlay_dirty = true;
                        self.rev = self.rev.wrapping_add(1);
                    }
                } else {
                    seg.expires_s = seg.expires_s.max(mono_s + PENDING_TTL_S);
                }
                return;
            }
        }
        if self.segments.len() >= MAX_SEGMENTS {
            if let Some((idx, _)) = self
                .segments
                .iter()
                .enumerate()
                .min_by(|a, b| a.1.expires_s.total_cmp(&b.1.expires_s))
            {
                self.segments.swap_remove(idx);
            }
        }
        let (last_mv_cam_xy, last_mv_yaw, mv_has_pose) = match mv_pose {
            Some((xy, yaw)) => (xy, yaw, true),
            None => ([0.0; 2], 0.0, false),
        };
        self.segments.push(GlassSegment {
            p0,
            p1,
            ground_z,
            z_min,
            z_max,
            hits: 1,
            last_confirm_s: mono_s,
            expires_s: mono_s + PENDING_TTL_S,
            source_mask: src,
            last_mv_cam_xy,
            last_mv_yaw,
            mv_has_pose,
            mv_good_views: 0,
            mv_bad_views: 0,
            mv_consec_bad: 0,
            mv_base_samples: [0.0; 2],
            mv_base_len: 0,
            mv_base_spill: 0.0,
            mv_last_eff: 0.0,
            mv_tug: 0,
            map_door: false,
            door_hint,
            open_until_s: f64::NEG_INFINITY,
            last_door_check_s: f64::NEG_INFINITY,
        });
    }
}

struct RleMask {
    w: usize,
    h: usize,
    data: Vec<u8>,
    row_bounds: Vec<(usize, isize)>,
    col_bounds: Vec<(usize, isize)>,
}

impl RleMask {
    #[inline]
    fn get(&self, x: usize, y: usize) -> bool {
        self.data[y * self.w + x] != 0
    }
}

fn decode_mask_rle(inst: &Value) -> Option<RleMask> {
    let w = inst.get("mask_w")?.as_u64()? as usize;
    let h = inst.get("mask_h")?.as_u64()? as usize;
    if w < 3 || h < 3 || w > 320 || h > 240 {
        return None;
    }
    let arr = inst.get("mask_rle")?.as_array()?;
    let total = w * h;
    let mut data = vec![0u8; total];
    let mut idx = 0usize;
    let mut val = 0u8;
    for run in arr {
        let len = run.as_u64()? as usize;
        let end = (idx + len).min(total);
        if val != 0 {
            data[idx..end].fill(1);
        }
        idx = end;
        val ^= 1;
        if idx >= total {
            break;
        }
    }
    let mut row_bounds = vec![(0usize, -1isize); h];
    let mut col_bounds = vec![(0usize, -1isize); w];
    for y in 0..h {
        let row = &data[y * w..(y + 1) * w];
        for (x, &px) in row.iter().enumerate() {
            if px != 0 {
                if row_bounds[y].1 < 0 {
                    row_bounds[y].0 = x;
                }
                row_bounds[y].1 = x as isize;
                if col_bounds[x].1 < 0 {
                    col_bounds[x].0 = y;
                }
                col_bounds[x].1 = y as isize;
            }
        }
    }
    Some(RleMask {
        w,
        h,
        data,
        row_bounds,
        col_bounds,
    })
}

fn floor_cell_mut_in(
    grid: &mut [FloorCell; FLOOR_GRID_DIM * FLOOR_GRID_DIM],
    x: f64,
    y: f64,
    ground_z: f64,
    mono_s: f64,
) -> &mut FloorCell {
    let ix = (x / FLOOR_CELL_M).floor() as i32;
    let iy = (y / FLOOR_CELL_M).floor() as i32;
    let slot = (iy.rem_euclid(FLOOR_GRID_DIM as i32) as usize) * FLOOR_GRID_DIM
        + (ix.rem_euclid(FLOOR_GRID_DIM as i32) as usize);
    let cell = &mut grid[slot];
    if cell.ix != ix
        || cell.iy != iy
        || (mono_s - cell.last_s) > FLOOR_EVIDENCE_TTL_S
        || (cell.ground_z - ground_z).abs() > 0.45
    {
        *cell = FloorCell {
            ix,
            iy,
            ground_z,
            last_s: mono_s,
            ..FloorCell::default()
        };
    }
    cell
}

fn vertical_z_at_image_v(
    xy: [f64; 2],
    v_px: f64,
    cam_from_map: &RigidTransform,
    intr: &DepthIntrinsics,
) -> Option<f64> {
    let p0 = cam_from_map.transform_point([xy[0], xy[1], 0.0]);
    let d = cam_from_map.rotate([0.0, 0.0, 1.0]);
    let vn = (v_px - intr.cy) / intr.fy.max(1.0);
    let a = d[1] - vn * d[2];
    let b = p0[1] - vn * p0[2];
    if a.abs() < 1e-6 {
        return None;
    }
    let z = -b / a;
    let cz = p0[2] + d[2] * z;
    (z.is_finite() && cz > 0.30).then_some(z)
}

fn visible_z_bounds_on_vertical(
    xy: [f64; 2],
    z_lo: f64,
    z_hi: f64,
    cam_from_map: &RigidTransform,
    intr: &DepthIntrinsics,
    v_margin: f64,
) -> Option<(f64, f64)> {
    let p0 = cam_from_map.transform_point([xy[0], xy[1], 0.0]);
    let d = cam_from_map.rotate([0.0, 0.0, 1.0]);
    let mut lo = z_lo;
    let mut hi = z_hi;
    let ih = intr.height as f64;
    let v_min_n = (v_margin - intr.cy) / intr.fy.max(1.0);
    let v_max_n = (ih - v_margin - intr.cy) / intr.fy.max(1.0);
    // Enforce: cz >= 0.30, cy - v_min_n * cz >= 0, cy - v_max_n * cz <= 0.
    let ineqs = [
        (d[2], p0[2] - 0.30),
        (d[1] - v_min_n * d[2], p0[1] - v_min_n * p0[2]),
        (-(d[1] - v_max_n * d[2]), -(p0[1] - v_max_n * p0[2])),
    ];
    for (a, b) in ineqs {
        if a.abs() < 1e-9 {
            if b < 0.0 {
                return None;
            }
        } else if a > 0.0 {
            lo = lo.max(-b / a);
        } else {
            hi = hi.min(-b / a);
        }
    }
    (hi - lo >= 0.08).then_some((lo, hi))
}

fn obs_covers_uv(obs: &CameraObs, u: f64, v: f64, intr: &DepthIntrinsics, pad_px: f64) -> bool {
    if let Some(ref m) = obs.mask {
        let sx = m.w as f64 / intr.width.max(1) as f64;
        let sy = m.h as f64 / intr.height.max(1) as f64;
        let cx = (u * sx).floor() as isize;
        let cy = (v * sy).floor() as isize;
        let r = (pad_px * sx.max(sy) * 0.25).ceil().clamp(1.0, 2.0) as isize;
        for dy in -r..=r {
            let y = cy + dy;
            if y < 0 || y >= m.h as isize {
                continue;
            }
            for dx in -r..=r {
                let x = cx + dx;
                if x >= 0 && x < m.w as isize && m.get(x as usize, y as usize) {
                    return true;
                }
            }
        }
        false
    } else {
        let [u0, v0, u1, v1] = obs.bbox;
        u >= u0 - pad_px && u <= u1 + pad_px && v >= v0 - pad_px && v <= v1 + pad_px
    }
}

fn cluster_depth_pillars(
    pts: &[ProjPt],
    cam_xy: [f64; 2],
    min_dz: f64,
    is_outer: bool,
    max_keep: usize,
) -> Vec<PillarCluster> {
    if pts.len() < 3 {
        return Vec::new();
    }
    let mut keyed: Vec<(f64, ProjPt)> = pts
        .iter()
        .filter(|p| p.cz <= PILLAR_MAX_RANGE_M)
        .map(|&p| ((p.wx as f64 - cam_xy[0]).hypot(p.wy as f64 - cam_xy[1]), p))
        .collect();
    if keyed.len() < 3 {
        return Vec::new();
    }
    keyed.sort_by(|a, b| a.0.total_cmp(&b.0));

    let mut clusters: Vec<PillarCluster> = Vec::new();
    let mut start = 0usize;
    while start < keyed.len() && clusters.len() < max_keep {
        let mut end = start + 1;
        while end < keyed.len() && keyed[end].0 - keyed[end - 1].0 <= 0.35 {
            end += 1;
        }
        let slice = &keyed[start..end];
        if slice.len() >= 3 && slice[slice.len() - 1].0 - slice[0].0 <= 0.45 {
            let mut z_min = f64::INFINITY;
            let mut z_max = f64::NEG_INFINITY;
            let mut u_sum = 0.0;
            let mut r_sum = 0.0;
            let mut xys: Vec<[f64; 2]> = Vec::with_capacity(slice.len());
            for &(r, p) in slice {
                z_min = z_min.min(p.wz as f64);
                z_max = z_max.max(p.wz as f64);
                u_sum += p.u as f64;
                r_sum += r;
                xys.push([p.wx as f64, p.wy as f64]);
            }
            if z_max - z_min >= min_dz {
                clusters.push(PillarCluster {
                    xy: median_xy(&xys),
                    z_min,
                    z_max,
                    u_mean: u_sum / slice.len() as f64,
                    range_m: r_sum / slice.len() as f64,
                    is_outer,
                });
            }
        }
        start = end;
    }
    clusters
}

fn extract_interior_mullions(
    inner: &[ProjPt],
    u0: f64,
    u1: f64,
    cam_xy: [f64; 2],
) -> Vec<PillarCluster> {
    const N_UBINS: usize = 16;
    let bw = (u1 - u0).max(1.0);
    let mut bins: Vec<Vec<ProjPt>> = vec![Vec::new(); N_UBINS];
    for &p in inner {
        let k = (((p.u as f64 - u0) / bw) * N_UBINS as f64)
            .floor()
            .clamp(0.0, (N_UBINS - 1) as f64) as usize;
        bins[k].push(p);
    }
    let mut med_r = [f64::INFINITY; N_UBINS];
    for k in 0..N_UBINS {
        if !bins[k].is_empty() {
            let mut rs: Vec<f64> = bins[k]
                .iter()
                .map(|p| (p.wx as f64 - cam_xy[0]).hypot(p.wy as f64 - cam_xy[1]))
                .collect();
            rs.sort_by(f64::total_cmp);
            med_r[k] = rs[rs.len() / 2];
        }
    }
    let mut out = Vec::new();
    for k in 1..(N_UBINS - 1) {
        if out.len() >= 4 {
            break;
        }
        let adj = med_r[k - 1].min(med_r[k + 1]);
        if !adj.is_finite() {
            continue;
        }
        for c in cluster_depth_pillars(&bins[k], cam_xy, 0.35, false, 1) {
            if c.range_m + 0.35 <= adj {
                out.push(c);
            }
        }
    }
    out
}

fn intersect_ray_line(
    origin: [f64; 2],
    dir: [f64; 2],
    pt: [f64; 2],
    normal: [f64; 2],
) -> Option<[f64; 2]> {
    let dn = dir[0] * normal[0] + dir[1] * normal[1];
    let dlen = dir[0].hypot(dir[1]).max(1e-6);
    if (dn / dlen).abs() < 0.20 {
        return None;
    }
    let num = (pt[0] - origin[0]) * normal[0] + (pt[1] - origin[1]) * normal[1];
    let t = num / dn;
    if !(0.35..=5.20).contains(&t) {
        return None;
    }
    Some([origin[0] + t * dir[0], origin[1] + t * dir[1]])
}

// Merge collinear overlapping/adjacent segments across modalities (normal <= 15 deg,
// perp <= 0.18 m, |d_ground_z| <= 0.25 m, gap <= 0.35 m, merged span <= 6.50 m).
fn collinear_merge(
    seg: &GlassSegment,
    p0: [f64; 2],
    p1: [f64; 2],
    ground_z: f64,
) -> Option<([f64; 2], [f64; 2])> {
    if (seg.ground_z - ground_z).abs() > 0.25 {
        return None;
    }
    let (dx1, dy1) = (seg.p1[0] - seg.p0[0], seg.p1[1] - seg.p0[1]);
    let (dx2, dy2) = (p1[0] - p0[0], p1[1] - p0[1]);
    let l1 = dx1.hypot(dy1);
    let l2 = dx2.hypot(dy2);
    if l1 < 1e-4 || l2 < 1e-4 {
        return None;
    }
    let (tx, ty) = (dx1 / l1, dy1 / l1);
    let (t2x, t2y) = (dx2 / l2, dy2 / l2);
    if (tx * t2x + ty * t2y).abs() < 0.9659 {
        return None; // > 15 deg
    }
    let (nx, ny) = (-ty, tx);
    let d0 = ((p0[0] - seg.p0[0]) * nx + (p0[1] - seg.p0[1]) * ny).abs();
    let d1 = ((p1[0] - seg.p0[0]) * nx + (p1[1] - seg.p0[1]) * ny).abs();
    if d0.max(d1) > 0.18 {
        return None;
    }
    let s0 = (p0[0] - seg.p0[0]) * tx + (p0[1] - seg.p0[1]) * ty;
    let s1 = (p1[0] - seg.p0[0]) * tx + (p1[1] - seg.p0[1]) * ty;
    let (a, b) = (s0.min(s1), s0.max(s1));
    let gap = (a - l1).max(-b);
    if gap > 0.35 {
        return None;
    }
    let lo = 0.0_f64.min(a);
    let hi = l1.max(b);
    if hi - lo > 6.50 {
        return None;
    }
    Some((
        [seg.p0[0] + lo * tx, seg.p0[1] + lo * ty],
        [seg.p0[0] + hi * tx, seg.p0[1] + hi * ty],
    ))
}

fn seg_shift(
    p0: [f64; 2],
    p1: [f64; 2],
    gz: f64,
    np0: [f64; 2],
    np1: [f64; 2],
    ngz: f64,
) -> f64 {
    let same = dist2(p0, np0).max(dist2(p1, np1)).sqrt();
    let flip = dist2(p0, np1).max(dist2(p1, np0)).sqrt();
    same.min(flip).max((gz - ngz).abs())
}

fn segments_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let o1 = cross2(a, b, c);
    let o2 = cross2(a, b, d);
    let o3 = cross2(c, d, a);
    let o4 = cross2(c, d, b);
    (o1 * o2 < 0.0) && (o3 * o4 < 0.0)
}

#[inline]
fn cross2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

#[inline]
fn dist2_pt_seg(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    if len2 < 1e-8 {
        return dist2(p, a);
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0);
    dist2(p, [a[0] + t * dx, a[1] + t * dy])
}

#[inline]
fn wrap_pi(a: f64) -> f64 {
    let mut x = (a + PI).rem_euclid(2.0 * PI) - PI;
    if x < -PI {
        x += 2.0 * PI;
    }
    x
}

// Tibebu (Sensors 2021) rolling N=11 azimuthal range-variance discontinuity detector.
fn compute_tibebu_flags(bins: &[AzBin; N_BINS]) -> [bool; N_BINS] {
    let mut flags = [false; N_BINS];
    let half = TIBEBU_WIN / 2;
    for i in 0..N_BINS {
        if bins[i].all_cnt == 0 || !bins[i].min_r.is_finite() {
            continue;
        }
        let prev = (i + N_BINS - 1) % N_BINS;
        if bins[prev].all_cnt == 0 || !bins[prev].min_r.is_finite() {
            continue;
        }
        if (bins[i].min_r - bins[prev].min_r).abs() < TIBEBU_JUMP_MIN {
            continue;
        }
        let mut sum = 0.0;
        let mut sum2 = 0.0;
        let mut cnt = 0usize;
        for off in -(half as isize)..=(half as isize) {
            let bi = ((i as isize + off).rem_euclid(N_BINS as isize)) as usize;
            if bins[bi].all_cnt > 0 && bins[bi].min_r.is_finite() {
                let r = bins[bi].min_r;
                sum += r;
                sum2 += r * r;
                cnt += 1;
            }
        }
        if cnt >= 4 {
            let mean = sum / cnt as f64;
            let var = (sum2 / cnt as f64 - mean * mean).max(0.0);
            if var.sqrt() > TIBEBU_STDV_MIN {
                flags[i] = true;
            }
        }
    }
    flags
}

fn pca_line_2d(pts: &[[f64; 2]]) -> Option<(f64, f64, f64, f64, f64, f64)> {
    if pts.len() < 2 {
        return None;
    }
    let n = pts.len() as f64;
    let mx = pts.iter().map(|p| p[0]).sum::<f64>() / n;
    let my = pts.iter().map(|p| p[1]).sum::<f64>() / n;
    let (mut cxx, mut cxy, mut cyy) = (0.0, 0.0, 0.0);
    for p in pts {
        let (dx, dy) = (p[0] - mx, p[1] - my);
        cxx += dx * dx;
        cxy += dx * dy;
        cyy += dy * dy;
    }
    if cxx + cyy < 1e-6 {
        return None;
    }
    let theta = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
    let (ty, tx) = theta.sin_cos();
    Some((mx, my, tx, ty, -ty, tx))
}

fn parse_xy(v: &Value) -> Option<[f64; 2]> {
    let arr = v.as_array()?;
    if arr.len() < 2 {
        return None;
    }
    let x = arr[0].as_f64()?;
    let y = arr[1].as_f64()?;
    (x.is_finite() && y.is_finite()).then_some([x, y])
}

#[inline]
fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (a[0] - b[0], a[1] - b[1]);
    dx * dx + dy * dy
}

fn median_xy(pts: &[[f64; 2]]) -> [f64; 2] {
    let mid = pts.len() / 2;
    let mut xs: Vec<f64> = pts.iter().map(|p| p[0]).collect();
    let mut ys: Vec<f64> = pts.iter().map(|p| p[1]).collect();
    xs.sort_by(f64::total_cmp);
    ys.sort_by(f64::total_cmp);
    [xs[mid], ys[mid]]
}

fn parse_intrinsics(
    wire: Option<&Value>,
    fallback: Option<DepthIntrinsics>,
    img_w: f64,
    img_h: f64,
) -> Option<DepthIntrinsics> {
    let mut intr = if let Some(obj) = wire {
        let fx = obj.get("fx").and_then(Value::as_f64)?;
        let fy = obj.get("fy").and_then(Value::as_f64)?;
        let cx = obj.get("cx").and_then(Value::as_f64)?;
        let cy = obj.get("cy").and_then(Value::as_f64)?;
        let w = obj.get("width").and_then(Value::as_u64).unwrap_or(img_w as u64) as u32;
        let h = obj.get("height").and_then(Value::as_u64).unwrap_or(img_h as u64) as u32;
        DepthIntrinsics {
            width: w,
            height: h,
            fx,
            fy,
            cx,
            cy,
            depth_scale: 0.001,
        }
    } else {
        fallback?
    };
    if !intr.is_valid() {
        return None;
    }
    if img_w >= 3.0
        && img_h >= 3.0
        && ((intr.width as f64 - img_w).abs() > 1.0 || (intr.height as f64 - img_h).abs() > 1.0)
    {
        let sx = img_w / (intr.width as f64);
        let sy = img_h / (intr.height as f64);
        intr.fx *= sx;
        intr.cx *= sx;
        intr.fy *= sy;
        intr.cy *= sy;
        intr.width = img_w.round() as u32;
        intr.height = img_h.round() as u32;
    }
    Some(intr)
}

fn ray_occluded_by_plane(
    occluders: &[(usize, [f64; 2], [f64; 2], f64, f64)],
    skip_idx: usize,
    cam_pos: [f64; 3],
    target: [f64; 3],
) -> bool {
    let rdx = target[0] - cam_pos[0];
    let rdy = target[1] - cam_pos[1];
    let ray_len = rdx.hypot(rdy);
    if ray_len < 0.20 {
        return false;
    }
    for &(j, a, b, z_min, z_max) in occluders {
        if j == skip_idx {
            continue;
        }
        let sdx = b[0] - a[0];
        let sdy = b[1] - a[1];
        let denom = rdx * sdy - rdy * sdx;
        if denom.abs() < 1e-9 {
            continue;
        }
        let qpx = a[0] - cam_pos[0];
        let qpy = a[1] - cam_pos[1];
        let t_ray = (qpx * sdy - qpy * sdx) / denom;
        let u_seg = (qpx * rdy - qpy * rdx) / denom;
        if !(0.05..0.99).contains(&t_ray) || !(0.0..=1.0).contains(&u_seg) {
            continue;
        }
        if ray_len * (1.0 - t_ray) <= 0.15 {
            continue;
        }
        let z_hit = cam_pos[2] + t_ray * (target[2] - cam_pos[2]);
        if z_hit >= z_min - 0.05 && z_hit <= z_max + 0.05 {
            return true;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn cam_cfg() -> [f64; 6] {
        [0.20, 0.0, 0.10, -FRAC_PI_2, 0.0, -FRAC_PI_2]
    }

    fn identity_pose() -> RigidTransform {
        pose_at(0.0, 0.0)
    }

    fn pose_at(tx: f64, ty: f64) -> RigidTransform {
        RigidTransform {
            tx,
            ty,
            tz: 0.40,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 1.0,
        }
    }

    fn make_glass_json(u0: f64, v0: f64, u1: f64, v1: f64) -> Vec<u8> {
        format!(
            r#"{{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0}},"instances":[{{"id":1,"label":"glass_wall","confidence":0.85,"bbox":[{u0},{v0},{u1},{v1}]}}]}}"#
        )
        .into_bytes()
    }

    fn make_empty_json() -> Vec<u8> {
        br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[]}"#.to_vec()
    }

    #[test]
    fn camera_jamb_confirms_glass_rejects_wall_and_clears_on_walkthrough() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        for iz in 0..6 {
            let z = 0.30 + iz as f32 * 0.15;
            xyzh.extend_from_slice(&[2.20, 0.60, z, z]);
            xyzh.extend_from_slice(&[2.20, -0.60, z, z]);
            xyzh.extend_from_slice(&[4.20, 0.0, z, z]);
            xyzh.extend_from_slice(&[4.20, 0.20, z, z]);
            xyzh.extend_from_slice(&[4.20, -0.20, z, z]);
        }
        let payload = make_glass_json(170.0, 80.0, 470.0, 400.0);
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(tracker.ingest_camera_observation_json(&payload, None, identity_pose(), 1.0), 1);
        assert_eq!(tracker.confirmed_count(), 0);
        assert_eq!(tracker.ingest_camera_observation_json(&payload, None, identity_pose(), 1.2), 1);
        assert_eq!(tracker.confirmed_count(), 1);
        let pts = tracker.overlay_points(0.08);
        assert!(!pts.is_empty());
        assert!(pts.iter().all(|p| (p[0] - 2.20).abs() < 0.05 && p[1].abs() <= 0.65));

        tracker.prune_and_walk_clear([2.20, 0.0], 1.5);
        assert_eq!(tracker.confirmed_count(), 0);
        assert!(tracker.overlay_points(0.08).is_empty());

        let mut wall_xyzh = Vec::new();
        for iz in 0..6 {
            let z = 0.30 + iz as f32 * 0.15;
            for iy in -6..=6 {
                wall_xyzh.extend_from_slice(&[2.20, iy as f32 * 0.10, z, z]);
            }
        }
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &wall_xyzh, &[], 2.0);
        assert_eq!(tracker.ingest_camera_observation_json(&payload, None, identity_pose(), 2.0), 0);
        assert_eq!(tracker.confirmed_count(), 0);
    }

    #[test]
    fn specular_inplace_requires_transmission_and_never_extrapolates() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), DEFAULT_SPEC_INTENSITY_MIN);
        let mut xyzh = Vec::new();
        let mut inten = Vec::new();
        for iz in 0..4 {
            let z = 0.40 + iz as f32 * 0.12;
            for &y in &[-0.06_f32, 0.0, 0.06] {
                xyzh.extend_from_slice(&[2.0, y, z, z]);
                inten.push(210.0);
                xyzh.extend_from_slice(&[4.0, y, z, z]);
                inten.push(40.0);
            }
        }
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.0);
        assert_eq!(tracker.confirmed_count(), 0);
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.2);
        assert_eq!(tracker.confirmed_count(), 1);
        let pts = tracker.overlay_points(0.08);
        assert!(!pts.is_empty());
        assert!(pts.iter().all(|p| p[1].abs() <= 0.26 && (p[0] - 2.0).abs() < 0.05));

        let mut pole = GlassBarrierTracker::new(cam_cfg(), DEFAULT_SPEC_INTENSITY_MIN);
        let mut p_xyzh = Vec::new();
        let mut p_int = Vec::new();
        for iz in 0..4 {
            let z = 0.40 + iz as f32 * 0.12;
            for &y in &[-0.06_f32, 0.0, 0.06] {
                p_xyzh.extend_from_slice(&[2.0, y, z, z]);
                p_int.push(240.0);
            }
            p_xyzh.extend_from_slice(&[4.0, 0.20, z, z]);
            p_int.push(40.0);
            p_xyzh.extend_from_slice(&[4.0, -0.20, z, z]);
            p_int.push(40.0);
        }
        pole.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &p_xyzh, &p_int, 1.0);
        pole.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &p_xyzh, &p_int, 1.2);
        assert_eq!(pole.confirmed_count(), 0);
    }

    #[test]
    fn configured_threshold_and_collinear_merge() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 130.0);
        let mut xyzh = Vec::new();
        let mut inten = Vec::new();
        for a in -40..=40_i32 {
            let ang = (a as f64 * 2.0).to_radians();
            if ang.abs() > 0.12 {
                xyzh.extend_from_slice(&[(3.5 * ang.cos()) as f32, (3.5 * ang.sin()) as f32, 0.50, 0.50]);
                inten.push(45.0);
            }
        }
        for &yc in &[0.0_f32, 0.8] {
            for &dy in &[-0.04_f32, 0.04] {
                let y = yc + dy;
                for iz in 0..4 {
                    let z = 0.40 + iz as f32 * 0.10;
                    xyzh.extend_from_slice(&[2.0, y, z, z]);
                    inten.push(135.0);
                    xyzh.extend_from_slice(&[4.0, 2.0 * y, z, z]);
                    inten.push(40.0);
                }
            }
        }
        for &y in &[0.2_f32, 0.4, 0.6] {
            xyzh.extend_from_slice(&[4.0, 2.0 * y, 0.50, 0.50]);
            inten.push(40.0);
        }
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.0);
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.2);
        let conf = tracker.confirmed_count();
        let pts = tracker.overlay_points(0.08);
        assert!(
            conf >= 1 && pts.iter().any(|p| (p[1] - 0.4).abs() < 0.10 && (p[0] - 2.0).abs() < 0.08),
            "conf={conf} pts={:?}",
            &pts[..pts.len().min(8)]
        );
    }

    #[test]
    fn bright_desk_under_far_wall_rejected() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), DEFAULT_SPEC_INTENSITY_MIN);
        let mut xyzh = Vec::new();
        let mut inten = Vec::new();
        for &y in &[-0.06_f32, 0.0, 0.06] {
            for &z in &[0.40_f32, 0.47, 0.55] {
                xyzh.extend_from_slice(&[2.0, y, z, z]);
                inten.push(185.0);
            }
            for &z in &[1.20_f32, 1.35, 1.50] {
                xyzh.extend_from_slice(&[5.0, 2.5 * y, z, z]);
                inten.push(40.0);
            }
        }
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.0);
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.2);
        assert_eq!(tracker.confirmed_count(), 0);
    }

    #[test]
    fn plane_3d_and_rle_mask_confirm_frameless_glass() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        for iy in -10..=10 {
            xyzh.extend_from_slice(&[4.0, iy as f32 * 0.20, 0.60, 0.60]);
        }
        let js = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_wall","confidence":0.9,"bbox":[0,60,639,440],"plane_3d":{"p0":[2.2,-3.0],"p1":[2.2,3.0],"z_min":0.15,"z_max":1.6,"hole_ratio":0.75,"source":"glass_recon"}}]}"#;
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, identity_pose(), 1.0), 1);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, identity_pose(), 1.2), 1);
        assert_eq!(tracker.confirmed_count(), 1);
        assert!(!tracker.overlay_points(0.10).is_empty());

        let v: Value = serde_json::from_str(r#"{"mask_w":4,"mask_h":3,"mask_rle":[1,2,2,2,5]}"#).unwrap();
        let m = decode_mask_rle(&v).unwrap();
        assert_eq!(m.row_bounds[0], (1, 2));
        assert_eq!(m.row_bounds[1], (1, 2));
        assert_eq!(m.row_bounds[2], (0, -1));
        assert_eq!(m.col_bounds[0], (0, -1));
        assert_eq!(m.col_bounds[1], (0, 1));
    }

    #[test]
    fn depth_hole_confirms_glass_and_rejects_open_doorway() {
        let intr = DepthIntrinsics {
            width: 160,
            height: 120,
            fx: 125.0,
            fy: 125.0,
            cx: 80.0,
            cy: 60.0,
            depth_scale: 0.001,
        };
        let mut data = vec![0u8; 160 * 120 * 2];
        for v in 0..120 {
            for u in 0..160 {
                let z_mm: u16 = if u < 50 || u > 110 || v < 15 || v > 105 {
                    2000
                } else {
                    0
                };
                let off = (v * 160 + u) * 2;
                data[off..off + 2].copy_from_slice(&z_mm.to_le_bytes());
            }
        }
        let frame = DepthFrame {
            stamp_s: 1.0,
            width: 160,
            height: 120,
            step: 320,
            encoding: "16UC1".to_owned(),
            data,
            source: "test",
            inline_intrinsics: Some(intr),
        };
        let mut xyzh = Vec::new();
        for iz in 0..4 {
            let z = 0.35 + iz as f32 * 0.12;
            xyzh.extend_from_slice(&[2.2, 0.48, z, z]);
            xyzh.extend_from_slice(&[2.2, -0.48, z, z]);
            xyzh.extend_from_slice(&[3.4, 0.0, z, z]);
        }
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(tracker.ingest_depth_frame(&frame, &intr, &identity_pose(), 1.0), 1);
        assert_eq!(tracker.ingest_depth_frame(&frame, &intr, &identity_pose(), 1.2), 1);
        assert_eq!(tracker.confirmed_count(), 1);

        let mut hallway = frame.clone();
        for v in 15..120 {
            for u in 50..=110 {
                let z_mm: u16 = if v > 105 { 3400 } else { 0 };
                let off = (v * 160 + u) * 2;
                hallway.data[off..off + 2].copy_from_slice(&z_mm.to_le_bytes());
            }
        }
        let mut t2 = GlassBarrierTracker::new(cam_cfg(), 0.0);
        t2.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(t2.ingest_depth_frame(&hallway, &intr, &identity_pose(), 1.0), 0);
        assert_eq!(t2.confirmed_count(), 0);
    }

    #[test]
    fn multiview_offmask_prunes_phantom() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        for iy in -5..=5 {
            xyzh.extend_from_slice(&[4.2, iy as f32 * 0.20, 0.60, 0.60]);
        }
        let js = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_wall","confidence":0.9,"bbox":[120,80,520,400],"plane_3d":{"p0":[2.2,-0.8],"p1":[2.2,0.8],"z_min":0.18,"z_max":1.2,"pass_through_ratio":1.0,"source":"glass_recon"}}]}"#;
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 1.0), 1);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 1.2), 1);
        assert_eq!(tracker.confirmed_count(), 1);

        let empty = make_empty_json();
        tracker.ingest_lidar_scan([0.5, 0.0, 0.45], 0.0, &xyzh, &[], 1.5);
        tracker.ingest_camera_observation_json(&empty, None, pose_at(0.30, 0.0), 1.5);
        assert_eq!(tracker.confirmed_count(), 1);
        tracker.ingest_lidar_scan([0.8, 0.0, 0.45], 0.0, &xyzh, &[], 1.8);
        tracker.ingest_camera_observation_json(&empty, None, pose_at(0.60, 0.0), 1.8);
        assert_eq!(tracker.confirmed_count(), 0);
    }

    #[test]
    fn pillar_clusters_ignore_leaked_wall() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        for iz in 0..6 {
            let z = 0.30 + iz as f32 * 0.16;
            // True near jambs at x = 2.2 m.
            xyzh.extend_from_slice(&[2.20, 0.60, z, z]);
            xyzh.extend_from_slice(&[2.20, -0.60, z, z]);
            // Leaked background wall points appearing along the same edge rays at x = 4.4 m.
            xyzh.extend_from_slice(&[4.40, 1.26, z, z]);
            xyzh.extend_from_slice(&[4.40, -1.26, z, z]);
            // Behind-glass interior points at x = 4.4 m.
            xyzh.extend_from_slice(&[4.40, 0.0, z, z]);
            xyzh.extend_from_slice(&[4.40, 0.20, z, z]);
            xyzh.extend_from_slice(&[4.40, -0.20, z, z]);
        }
        let payload = make_glass_json(165.0, 80.0, 475.0, 400.0);
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(tracker.ingest_camera_observation_json(&payload, None, identity_pose(), 1.0), 1);
        assert_eq!(tracker.ingest_camera_observation_json(&payload, None, identity_pose(), 1.2), 1);
        assert_eq!(tracker.confirmed_count(), 1);
        let spans = tracker.confirmed_segment_spans();
        assert!((spans[0].0[0] - 2.20).abs() < 0.12 && (spans[0].1[0] - 2.20).abs() < 0.12);
    }

    #[test]
    fn floor_conflict_evicts_false_plane() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        for iy in -5..=5 {
            xyzh.extend_from_slice(&[4.2, iy as f32 * 0.20, 0.60, 0.60]);
        }
        let js = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_wall","confidence":0.9,"bbox":[120,80,520,400],"plane_3d":{"p0":[2.2,-0.8],"p1":[2.2,0.8],"z_min":0.18,"z_max":1.2,"hole_ratio":0.75,"source":"glass_recon"}}]}"#;
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 1.0), 1);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 1.2), 1);
        assert_eq!(tracker.confirmed_count(), 1);
        // Robot walks around/past the plane across its base footprint via trail segment.
        tracker.prune_and_walk_clear([1.80, 0.0], 1.5);
        tracker.prune_and_walk_clear([2.60, 0.0], 1.8);
        assert_eq!(tracker.confirmed_count(), 0);
    }

    #[test]
    fn confirmed_columns_clear_floor_band() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        for iy in -5..=5 {
            xyzh.extend_from_slice(&[4.0, iy as f32 * 0.20, 0.60, 0.60]);
        }
        let js = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_wall","confidence":0.9,"bbox":[120,80,520,400],"plane_3d":{"p0":[2.2,-0.8],"p1":[2.2,0.8],"z_min":0.18,"z_max":1.2,"hole_ratio":0.75,"source":"glass_recon"}}]}"#;
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.12, &xyzh, &[], 1.0);
        tracker.ingest_camera_observation_json(js, None, identity_pose(), 1.0);
        tracker.ingest_camera_observation_json(js, None, identity_pose(), 1.2);
        let cols = tracker.confirmed_columns(0.20);
        assert!(!cols.is_empty());
        assert!(cols.iter().all(|c| c[2] >= 0.12 + 0.22 - 1e-9));
        assert!(tracker.overlaps_confirmed_xy(2.2, 0.0, 0.12, 0.30));
        assert!(!tracker.overlaps_confirmed_xy(3.0, 0.0, 0.12, 0.30));
    }

    #[test]
    fn stationary_refresh_keeps_rev_stable() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        for iy in -5..=5 {
            xyzh.extend_from_slice(&[4.0, iy as f32 * 0.20, 0.60, 0.60]);
        }
        let js = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_wall","confidence":0.9,"bbox":[120,80,520,400],"plane_3d":{"p0":[2.2,-0.8],"p1":[2.2,0.8],"z_min":0.18,"z_max":1.2,"hole_ratio":0.75,"source":"glass_recon"}}]}"#;
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        tracker.ingest_camera_observation_json(js, None, identity_pose(), 1.0);
        tracker.ingest_camera_observation_json(js, None, identity_pose(), 1.2);
        let rev1 = tracker.revision();
        tracker.ingest_camera_observation_json(js, None, identity_pose(), 1.4);
        assert_eq!(tracker.revision(), rev1);
    }

    #[test]
    fn plane_occlusion_spares_rear_glass() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        for iy in -5..=5 {
            xyzh.extend_from_slice(&[5.0, iy as f32 * 0.25, 0.60, 0.60]);
        }
        let rear = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_wall","confidence":0.9,"bbox":[120,80,520,400],"plane_3d":{"p0":[3.2,-0.8],"p1":[3.2,0.8],"z_min":0.18,"z_max":1.2,"hole_ratio":0.75,"source":"glass_recon"}}]}"#;
        let front = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_wall","confidence":0.9,"bbox":[80,60,560,420],"plane_3d":{"p0":[1.8,-1.0],"p1":[1.8,1.0],"z_min":0.10,"z_max":1.3,"hole_ratio":0.75,"source":"glass_recon"}}]}"#;
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        tracker.ingest_camera_observation_json(rear, None, pose_at(0.0, 0.0), 1.0);
        tracker.ingest_camera_observation_json(rear, None, pose_at(0.0, 0.0), 1.2);
        tracker.ingest_camera_observation_json(front, None, pose_at(0.0, 0.0), 1.4);
        tracker.ingest_camera_observation_json(front, None, pose_at(0.0, 0.0), 1.6);
        assert_eq!(tracker.confirmed_count(), 2);

        // Two moved views with empty observations: front pane occludes rear pane,
        // so rear pane is spared while front pane is evicted.
        let empty = make_empty_json();
        tracker.ingest_lidar_scan([0.45, 0.0, 0.45], 0.0, &xyzh, &[], 2.0);
        tracker.ingest_camera_observation_json(&empty, None, pose_at(0.25, 0.0), 2.0);
        tracker.ingest_lidar_scan([0.70, 0.0, 0.45], 0.0, &xyzh, &[], 2.3);
        tracker.ingest_camera_observation_json(&empty, None, pose_at(0.50, 0.0), 2.3);
        let spans = tracker.confirmed_segment_spans();
        assert_eq!(spans.len(), 1);
        assert!((0.5 * (spans[0].0[0] + spans[0].1[0]) - 3.2).abs() < 0.15);
    }

    #[test]
    fn evict_suppress_blocks_reinsert() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        for iy in -5..=5 {
            xyzh.extend_from_slice(&[4.2, iy as f32 * 0.20, 0.60, 0.60]);
        }
        let js = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_wall","confidence":0.9,"bbox":[120,80,520,400],"plane_3d":{"p0":[2.2,-0.8],"p1":[2.2,0.8],"z_min":0.18,"z_max":1.2,"hole_ratio":0.75,"source":"glass_recon"}}]}"#;
        let empty = make_empty_json();
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 1.0);
        tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 1.2);
        assert_eq!(tracker.confirmed_count(), 1);
        tracker.ingest_camera_observation_json(&empty, None, pose_at(0.30, 0.0), 1.5);
        tracker.ingest_camera_observation_json(&empty, None, pose_at(0.60, 0.0), 1.8);
        assert_eq!(tracker.confirmed_count(), 0);
        // Suppressed for 30 s after eviction.
        assert_eq!(tracker.ingest_camera_observation_json(js, None, pose_at(0.60, 0.0), 5.0), 0);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, pose_at(0.60, 0.0), 5.2), 0);
        assert_eq!(tracker.confirmed_count(), 0);
        // Re-allowed after TTL expires (with a fresh scan).
        tracker.ingest_lidar_scan([0.8, 0.0, 0.45], 0.0, &xyzh, &[], 33.0);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, pose_at(0.60, 0.0), 33.0), 1);
    }

    #[test]
    fn verify_plane_3d_long_range_and_jambs() {
        let mut tracker = GlassBarrierTracker::new([0.2, 0.0, 0.1, -FRAC_PI_2, 0.0, -FRAC_PI_2], 155.0);
        let mut xyzh = Vec::new();
        // Background wall at 8.5 m (> 5.5 m old cap) + solid left/right door jambs at x=2.2, y=±0.8.
        for iy in -4..=4 {
            xyzh.extend_from_slice(&[8.5, iy as f32 * 0.20, 0.70, 0.70]);
        }
        for iz in 0..4 {
            let z = 0.30 + iz as f32 * 0.25;
            xyzh.extend_from_slice(&[2.2, -0.80, z, z]);
            xyzh.extend_from_slice(&[2.2, 0.80, z, z]);
        }
        let js = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_door","confidence":0.9,"bbox":[120,80,520,400],"plane_3d":{"p0":[2.2,-0.8],"p1":[2.2,0.8],"z_min":0.18,"z_max":1.4,"hole_ratio":0.8,"has_solid_sill":true,"source":"rgbd_hole"}}]}"#;
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 1.0), 1);
        assert_eq!(tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 1.2), 1);
        assert_eq!(tracker.confirmed_count(), 1);
    }

    #[test]
    fn pitched_thunder_v4_multiview_evicts_phantom() {
        // DOSO Thunder V4 nominal camera: z_cam=0.504 m, -20 deg downward pitch (roll=-1.9199 rad).
        let mut tracker = GlassBarrierTracker::new(
            [0.423, 0.0, 0.114, -1.919862, 0.0, -FRAC_PI_2],
            155.0,
        );
        let mut xyzh = Vec::new();
        for iy in -5..=5 {
            xyzh.extend_from_slice(&[4.2, iy as f32 * 0.20, 0.35, 0.35]);
        }
        let js = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":615.0,"fy":615.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_wall","confidence":0.9,"bbox":[100,20,540,420],"plane_3d":{"p0":[2.2,-0.8],"p1":[2.2,0.8],"z_min":0.18,"z_max":1.20,"hole_ratio":0.75,"source":"glass_recon"}}]}"#;
        let empty = make_empty_json();
        let p = |x: f64| RigidTransform { tx: x, ty: 0.0, tz: 0.39, qx: 0.0, qy: 0.0, qz: 0.0, qw: 1.0, stamp_s: 1.0 };
        tracker.ingest_lidar_scan([0.4, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        tracker.ingest_camera_observation_json(js, None, p(0.0), 1.0);
        tracker.ingest_camera_observation_json(js, None, p(0.0), 1.2);
        assert_eq!(tracker.confirmed_count(), 1);
        // Two moved empty views must evict phantom even at -20 deg camera pitch.
        tracker.ingest_camera_observation_json(&empty, None, p(0.25), 1.5);
        tracker.ingest_camera_observation_json(&empty, None, p(0.50), 1.8);
        assert_eq!(tracker.confirmed_count(), 0);
    }

    #[test]
    fn reclosed_door_after_trail_ttl_and_specular_preserves_cam_ttl() {
        let mut tracker = GlassBarrierTracker::new([0.2, 0.0, 0.1, -FRAC_PI_2, 0.0, -FRAC_PI_2], 155.0);
        // Robot walks through x=2.2 at t=1.0..2.0.
        tracker.prune_and_walk_clear([1.8, 0.0], 1.0);
        tracker.prune_and_walk_clear([2.2, 0.0], 1.5);
        tracker.prune_and_walk_clear([2.6, 0.0], 2.0);
        let mut xyzh = Vec::new();
        for iy in -5..=5 {
            xyzh.extend_from_slice(&[4.2, iy as f32 * 0.20, 0.60, 0.60]);
        }
        let js = br#"{"schema":"glass_observation_v1","stamp_s":20.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_door","confidence":0.9,"bbox":[120,80,520,400],"plane_3d":{"p0":[2.2,-0.8],"p1":[2.2,0.8],"z_min":0.18,"z_max":1.20,"hole_ratio":0.8,"source":"glass_recon"}}]}"#;
        // At t=20.0 (> TRAIL_TTL_S=15s), hydraulic closer has shut the door -> must confirm!
        tracker.prune_and_walk_clear([0.0, 0.0], 20.0);
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 20.0);
        tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 20.0);
        tracker.ingest_camera_observation_json(js, None, pose_at(0.0, 0.0), 20.2);
        assert_eq!(tracker.confirmed_count(), 1);
        assert_eq!(tracker.confirmed_source_counts(), (0, 1, 0));

        // Specular merge at t=21.0 must NOT truncate 25 s camera TTL down to 15 s.
        tracker.record_confirmed_plane([2.2, -0.7], [2.2, 0.7], 0.0, 21.0);
        tracker.prune_and_walk_clear([0.0, 0.0], 40.0);
        assert_eq!(tracker.confirmed_count(), 1);
        assert_eq!(tracker.confirmed_source_counts(), (1, 1, 0));
        // Expires cleanly once 25 s camera TTL elapses without re-detection.
        tracker.prune_and_walk_clear([0.0, 0.0], 46.0);
        assert_eq!(tracker.confirmed_count(), 0);
    }

    // Specular merge must stay within confirmed anchors and never extrapolate 1.4 m into open air.
    #[test]
    fn specular_no_extrapolation() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 130.0);
        let mut xyzh = Vec::new();
        let mut inten = Vec::new();
        // Distant background across wide azimuth so open-air rays pass behind.
        for a in -45..=45_i32 {
            let ang = (a as f64 * 2.0).to_radians();
            xyzh.extend_from_slice(&[(4.5 * ang.cos()) as f32, (4.5 * ang.sin()) as f32, 0.50, 0.50]);
            inten.push(40.0);
        }
        // Two specular anchors at y = 0.0 and y = 0.6 only.
        for &yc in &[0.0_f32, 0.60] {
            for &dy in &[-0.04_f32, 0.04] {
                let y = yc + dy;
                for iz in 0..4 {
                    let z = 0.40 + iz as f32 * 0.10;
                    xyzh.extend_from_slice(&[2.0, y, z, z]);
                    inten.push(180.0);
                    xyzh.extend_from_slice(&[4.0, 2.0 * y, z, z]);
                    inten.push(40.0);
                }
            }
        }
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.0);
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.2);
        let spans = tracker.confirmed_segment_spans();
        assert!(!spans.is_empty());
        for (p0, p1, _) in spans {
            let y_lo = p0[1].min(p1[1]);
            let y_hi = p0[1].max(p1[1]);
            assert!(
                y_lo >= -0.30 && y_hi <= 0.90,
                "unexpected open-air extrapolation: y=[{y_lo:.2}, {y_hi:.2}]"
            );
        }
    }

    // Stainless handrails and outdoor bollards over continuous walkable ground are vetoed.
    #[test]
    fn specular_floor_veto() {
        // Case 1: elevated horizontal stainless handrail (z = 0.90..0.96) over walkable floor.
        let mut rail = GlassBarrierTracker::new(cam_cfg(), DEFAULT_SPEC_INTENSITY_MIN);
        let mut xyzh = Vec::new();
        let mut inten = Vec::new();
        for ix in 0..16 {
            let x = 1.75 + ix as f32 * 0.06;
            for iy in -6..=6 {
                let y = iy as f32 * 0.08;
                xyzh.extend_from_slice(&[x, y, 0.0, 0.0]);
                inten.push(35.0);
            }
        }
        for &y in &[-0.06_f32, 0.0, 0.06] {
            for &z in &[0.90_f32, 0.93, 0.96] {
                xyzh.extend_from_slice(&[2.0, y, z, z]);
                inten.push(210.0);
                xyzh.extend_from_slice(&[4.0, 2.0 * y, 1.35, 1.35]);
                inten.push(40.0);
            }
        }
        rail.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.0);
        rail.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.2);
        assert_eq!(rail.confirmed_count(), 0);

        // Case 2: two bollards/glints separated by open walkable ground must not bridge into a wall.
        let mut bollards = GlassBarrierTracker::new(cam_cfg(), DEFAULT_SPEC_INTENSITY_MIN);
        let mut b_xyzh = Vec::new();
        let mut b_int = Vec::new();
        for ix in 0..16 {
            let x = 1.75 + ix as f32 * 0.06;
            for iy in -2..=12 {
                let y = iy as f32 * 0.08;
                b_xyzh.extend_from_slice(&[x, y, 0.0, 0.0]);
                b_int.push(35.0);
            }
        }
        for &yc in &[0.0_f32, 0.80] {
            for &dy in &[-0.04_f32, 0.04] {
                let y = yc + dy;
                for iz in 0..4 {
                    let z = 0.35 + iz as f32 * 0.12;
                    b_xyzh.extend_from_slice(&[2.0, y, z, z]);
                    b_int.push(205.0);
                    b_xyzh.extend_from_slice(&[4.0, 2.0 * y, z, z]);
                    b_int.push(40.0);
                }
            }
        }
        for &y in &[0.2_f32, 0.4, 0.6] {
            b_xyzh.extend_from_slice(&[4.0, 2.0 * y, 0.50, 0.50]);
            b_int.push(40.0);
        }
        bollards.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &b_xyzh, &b_int, 1.0);
        bollards.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &b_xyzh, &b_int, 1.2);
        let spans = bollards.confirmed_segment_spans();
        assert!(
            spans.iter().all(|(p0, p1, _)| (p1[0] - p0[0]).hypot(p1[1] - p0[1]) < 0.55),
            "bollards bridged across walkable floor: {spans:?}"
        );
    }

    // Direct-sunlight depth washout (<12% valid) and bottom-28% washed-out floor beyond
    // an open doorway must both veto depth-hole false glass barriers.
    #[test]
    fn sunlit_depth_veto() {
        let intr = DepthIntrinsics {
            width: 160,
            height: 120,
            fx: 125.0,
            fy: 125.0,
            cx: 80.0,
            cy: 60.0,
            depth_scale: 0.001,
        };
        let mut xyzh = Vec::new();
        for iz in 0..4 {
            let z = 0.35 + iz as f32 * 0.12;
            xyzh.extend_from_slice(&[2.2, 0.48, z, z]);
            xyzh.extend_from_slice(&[2.2, -0.48, z, z]);
            xyzh.extend_from_slice(&[3.4, 0.0, z, z]);
        }
        // LiDAR sees walkable ground beyond x = 2.2.
        for ix in 0..5 {
            let x = 2.65 + ix as f32 * 0.15;
            for iy in -2..=2 {
                xyzh.extend_from_slice(&[x, iy as f32 * 0.12, 0.0, 0.0]);
            }
        }

        // Case 1: bottom 28% washed out (depth == 0 to bottom of frame, hv1 >= 0.72 * h4).
        let mut data = vec![0u8; 160 * 120 * 2];
        for v in 0..120 {
            for u in 0..160 {
                let z_mm: u16 = if u < 50 || u > 110 || v < 15 { 2000 } else { 0 };
                let off = (v * 160 + u) * 2;
                data[off..off + 2].copy_from_slice(&z_mm.to_le_bytes());
            }
        }
        let frame = DepthFrame {
            stamp_s: 1.0,
            width: 160,
            height: 120,
            step: 320,
            encoding: "16UC1".to_owned(),
            data,
            source: "test",
            inline_intrinsics: Some(intr),
        };
        let mut t1 = GlassBarrierTracker::new(cam_cfg(), 0.0);
        t1.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(t1.ingest_depth_frame(&frame, &intr, &identity_pose(), 1.0), 0);
        assert_eq!(t1.confirmed_count(), 0);

        // Case 2: direct-sunlight washout (< 12% valid depth pixels across whole frame)
        // skips ingestion even without floor points.
        let mut wash_data = vec![0u8; 160 * 120 * 2];
        for v in 15..105 {
            for u in [46usize, 47, 48, 49, 111, 112, 113, 114] {
                let off = (v * 160 + u) * 2;
                wash_data[off..off + 2].copy_from_slice(&2000u16.to_le_bytes());
            }
        }
        let wash_frame = DepthFrame {
            data: wash_data,
            ..frame
        };
        let mut no_floor_xyzh = Vec::new();
        for iz in 0..4 {
            let z = 0.35 + iz as f32 * 0.12;
            no_floor_xyzh.extend_from_slice(&[2.2, 0.48, z, z]);
            no_floor_xyzh.extend_from_slice(&[2.2, -0.48, z, z]);
            no_floor_xyzh.extend_from_slice(&[3.4, 0.0, z, z]);
        }
        let mut t2 = GlassBarrierTracker::new(cam_cfg(), 0.0);
        t2.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &no_floor_xyzh, &[], 1.0);
        assert_eq!(t2.ingest_depth_frame(&wash_frame, &intr, &identity_pose(), 1.0), 0);
        assert_eq!(t2.confirmed_count(), 0);
    }

    #[test]
    fn elevated_transom_preserves_doorway_clearance_in_columns() {
        let mut tracker = GlassBarrierTracker::new([0.2, 0.0, 0.1, -FRAC_PI_2, 0.0, -FRAC_PI_2], 155.0);
        tracker.record_segment_ex([2.2, -0.6], [2.2, 0.6], 0.0, 1.35, 1.85, 1.0, SRC_CAM, None, false);
        tracker.record_segment_ex([2.2, 0.6], [2.2, -0.6], 0.0, 1.35, 1.85, 1.2, SRC_CAM, None, false);
        let spans = tracker.confirmed_segment_spans();
        assert_eq!(spans.len(), 1);
        let span_len = (spans[0].1[0] - spans[0].0[0]).hypot(spans[0].1[1] - spans[0].0[1]);
        assert!(span_len > 1.1, "reversed endpoint merge collapsed span to {span_len}");
        let cols = tracker.confirmed_columns(0.20);
        assert!(!cols.is_empty());
        assert!(cols.iter().all(|c| c[2] >= 1.30));
        // Elevated transom must not appear in body-height blocking spans.
        assert!(tracker.confirmed_blocking_spans(0.85).is_empty());
    }

    #[test]
    fn active_overlap_and_body_height_columns() {
        let mut tracker = GlassBarrierTracker::new([0.2, 0.0, 0.1, -FRAC_PI_2, 0.0, -FRAC_PI_2], 155.0);
        // Frame 1 pending segment: not confirmed yet, but must already guard ClearObserved.
        tracker.record_segment_ex([2.2, -0.6], [2.2, 0.6], 0.0, 0.18, 1.50, 1.0, SRC_CAM, None, false);
        assert_eq!(tracker.confirmed_count(), 0);
        assert!(!tracker.overlaps_confirmed_xy(2.2, 0.0, 0.0, 0.30));
        assert!(tracker.overlaps_active_xy(2.2, 0.0, 0.0, 0.30));

        // Frame 2 confirms; body-capped columns stay under 1.2 m door headers.
        tracker.record_segment_ex([2.2, -0.6], [2.2, 0.6], 0.0, 0.18, 1.50, 1.2, SRC_CAM, None, true);
        assert_eq!(tracker.confirmed_blocking_spans(0.80).len(), 1);
        let specs = tracker.confirmed_plane_specs();
        assert_eq!(specs.len(), 1);
        assert!(specs[0].4, "glass_door hint must propagate to confirmed_plane_specs");
        let cols = tracker.confirmed_columns_for_height(0.20, 0.80);
        assert!(!cols.is_empty());
        assert!(cols.iter().all(|c| c[2] >= 0.21 && c[3] <= 0.81));
    }

    #[test]
    fn map_glass_door_opens_when_clear_and_recloses() {
        let mut tracker = GlassBarrierTracker::new([0.2, 0.0, 0.35, -FRAC_PI_2, 0.0, -FRAC_PI_2], 155.0);
        tracker.set_map_doors(&[([2.2, -0.6], [2.2, 0.6], 0.18, 1.50)]);
        // Default state: CLOSED (safe blocking).
        assert_eq!(tracker.confirmed_count(), 1);
        assert!(!tracker.overlay_points(0.10).is_empty());
        assert!(
            tracker.confirmed_plane_specs().is_empty(),
            "map doors must not re-export as new planes"
        );

        let empty_obs = br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[]}"#;
        let pose = identity_pose();
        // Two stationary clear frames (>= 0.20s apart) flip the door to OPEN without deleting it.
        tracker.ingest_camera_observation_json(empty_obs, None, pose, 1.0);
        assert_eq!(tracker.confirmed_count(), 1, "1 clear frame must not open yet");
        assert_eq!(tracker.map_door_stats(), (1, 0));
        tracker.ingest_camera_observation_json(empty_obs, None, pose, 1.3);
        assert_eq!(tracker.confirmed_count(), 0, "2 clear frames must open glass door");
        assert_eq!(tracker.map_door_stats(), (1, 1));
        assert!((tracker.nearest_map_door_dist([0.2, 0.0]).unwrap() - 2.0).abs() < 1e-6);
        assert!(tracker.overlay_points(0.10).is_empty());

        // Seeing a glass mask across the door immediately re-closes it.
        let closed_obs = br#"{"schema":"glass_observation_v1","stamp_s":2.0,"image_w":640,"image_h":480,"intrinsics":{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0},"instances":[{"id":1,"label":"glass_door","confidence":0.9,"bbox":[80,10,560,470]}]}"#;
        tracker.ingest_camera_observation_json(closed_obs, None, pose, 2.0);
        assert_eq!(tracker.confirmed_count(), 1, "glass mask must re-close door");
        assert!(!tracker.overlay_points(0.10).is_empty());

        // Walking through opens it temporarily; leaving past DOOR_OPEN_TTL_S resets to CLOSED.
        tracker.prune_and_walk_clear([2.2, 0.0], 3.0);
        assert_eq!(tracker.confirmed_count(), 0);
        tracker.prune_and_walk_clear([0.0, 0.0], 35.0);
        assert_eq!(tracker.confirmed_count(), 1, "expired open door must revert to CLOSED");

        // Door hint propagates on newly perceived glass_door planes.
        tracker.record_segment_ex([4.0, -0.6], [4.0, 0.6], 0.0, 0.18, 1.50, 40.0, SRC_CAM, None, true);
        tracker.record_segment_ex([4.0, -0.6], [4.0, 0.6], 0.0, 0.18, 1.50, 40.2, SRC_CAM, None, true);
        let specs = tracker.confirmed_plane_specs();
        assert_eq!(specs.len(), 1);
        assert!(specs[0].4, "glass_door hint must propagate to confirmed_plane_specs");
    }
}
