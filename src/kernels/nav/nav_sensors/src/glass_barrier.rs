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

use crate::depth_supplement::{
    depth_encoding_bpp, transform_from_xyz_rpy, DepthFrame, DepthIntrinsics,
};
use crate::transform::RigidTransform;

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

#[derive(Clone, Debug, Default)]
struct MultiviewState {
    pose: Option<([f64; 2], f64)>,
    good_views: u8,
    bad_views: u8,
    consec_bad: u8,
    base_len: u8,
    base_spill: f32,
    last_eff: f32,
    tug: u8,
}

#[derive(Clone, Copy)]
struct SegmentInput {
    p0: [f64; 2],
    p1: [f64; 2],
    ground_z: f64,
    z_min: f64,
    z_max: f64,
    mono_s: f64,
    src: u8,
    mv_pose: Option<([f64; 2], f64)>,
    door_hint: bool,
    confirmed_immediately: bool,
}

impl SegmentInput {
    fn band(p0: [f64; 2], p1: [f64; 2], ground_z: f64, mono_s: f64, src: u8) -> Self {
        Self {
            p0,
            p1,
            ground_z,
            z_min: ground_z + 0.18,
            z_max: ground_z + 1.18,
            mono_s,
            src,
            mv_pose: None,
            door_hint: false,
            confirmed_immediately: false,
        }
    }
}

#[derive(Clone, Copy)]
struct PlaneFrame2D {
    p0: [f64; 2],
    p1: [f64; 2],
    mid: [f64; 2],
    t: [f64; 2],
    n: [f64; 2],
    span: f64,
}

impl PlaneFrame2D {
    fn from_span(p0: [f64; 2], p1: [f64; 2]) -> Option<Self> {
        let (dx, dy) = (p1[0] - p0[0], p1[1] - p0[1]);
        let span = dx.hypot(dy);
        if !(span >= 1e-6) {
            return None;
        }
        let t = [dx / span, dy / span];
        Some(Self {
            p0,
            p1,
            mid: [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])],
            t,
            n: [-t[1], t[0]],
            span,
        })
    }

    fn oriented_away(p0: [f64; 2], p1: [f64; 2], observer: [f64; 2]) -> Option<Self> {
        let mut f = Self::from_span(p0, p1)?;
        if (f.mid[0] - observer[0]) * f.n[0] + (f.mid[1] - observer[1]) * f.n[1] < 0.0 {
            f.n = [-f.n[0], -f.n[1]];
        }
        Some(f)
    }

    #[inline]
    fn along(&self, p: [f64; 2]) -> f64 {
        (p[0] - self.p0[0]) * self.t[0] + (p[1] - self.p0[1]) * self.t[1]
    }

    #[inline]
    fn signed_dist(&self, p: [f64; 2]) -> f64 {
        (p[0] - self.mid[0]) * self.n[0] + (p[1] - self.mid[1]) * self.n[1]
    }

    #[inline]
    fn plane_dist(&self, observer: [f64; 2]) -> f64 {
        -self.signed_dist(observer)
    }

    #[inline]
    fn incidence(&self, observer: [f64; 2]) -> f64 {
        let (vx, vy) = (self.mid[0] - observer[0], self.mid[1] - observer[1]);
        ((vx * self.n[0] + vy * self.n[1]) / vx.hypot(vy).max(1e-6)).abs()
    }
}

#[derive(Clone, Copy)]
struct CamView {
    map_from_cam: RigidTransform,
    map_from_cam_r: [[f64; 3]; 3],
    cam_from_map: RigidTransform,
    cam_from_map_r: [[f64; 3]; 3],
    intr: DepthIntrinsics,
    yaw: f64,
}

impl CamView {
    fn new(map_body: &RigidTransform, body_from_cam: &RigidTransform, intr: DepthIntrinsics) -> Self {
        let map_from_cam = map_body.compose(body_from_cam);
        let map_from_cam_r = map_from_cam.rot_matrix();
        let cam_from_map = map_from_cam.inverse();
        let cam_from_map_r = cam_from_map.rot_matrix();
        let fwd = [map_from_cam_r[0][2], map_from_cam_r[1][2], map_from_cam_r[2][2]];
        Self {
            map_from_cam,
            map_from_cam_r,
            cam_from_map,
            cam_from_map_r,
            intr,
            yaw: fwd[1].atan2(fwd[0]),
        }
    }

    #[inline]
    fn pos(&self) -> [f64; 3] { [self.map_from_cam.tx, self.map_from_cam.ty, self.map_from_cam.tz] }
    #[inline]
    fn xy(&self) -> [f64; 2] { [self.map_from_cam.tx, self.map_from_cam.ty] }
    #[inline]
    fn iw(&self) -> f64 { self.intr.width.max(1) as f64 }
    #[inline]
    fn ih(&self) -> f64 { self.intr.height.max(1) as f64 }

    #[inline(always)]
    fn transform_to_cam(&self, p: [f64; 3]) -> [f64; 3] {
        let r = &self.cam_from_map_r;
        [
            self.cam_from_map.tx + r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2],
            self.cam_from_map.ty + r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2],
            self.cam_from_map.tz + r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2],
        ]
    }

    #[inline(always)]
    fn project_world(&self, p: [f64; 3]) -> Option<(f64, f64, f64)> {
        let cp = self.transform_to_cam(p);
        if cp[2] > 1e-6 {
            let inv_z = 1.0 / cp[2];
            Some((
                self.intr.fx * (cp[0] * inv_z) + self.intr.cx,
                self.intr.fy * (cp[1] * inv_z) + self.intr.cy,
                cp[2],
            ))
        } else {
            None
        }
    }

    #[inline]
    fn unproject_world(&self, u: f64, v: f64, depth: f64) -> [f64; 3] {
        let px = (u - self.intr.cx) * depth / self.intr.fx;
        let py = (v - self.intr.cy) * depth / self.intr.fy;
        let r = &self.map_from_cam_r;
        [
            self.map_from_cam.tx + r[0][0] * px + r[0][1] * py + r[0][2] * depth,
            self.map_from_cam.ty + r[1][0] * px + r[1][1] * py + r[1][2] * depth,
            self.map_from_cam.tz + r[2][0] * px + r[2][1] * py + r[2][2] * depth,
        ]
    }

    #[inline]
    fn occ_cell(&self, u: f64, v: f64) -> usize {
        let oc = ((u / self.iw()) * OCC_COLS as f64) as usize;
        let or = ((v / self.ih()) * OCC_ROWS as f64) as usize;
        or.min(OCC_ROWS - 1) * OCC_COLS + oc.min(OCC_COLS - 1)
    }

    fn vertical_line(&self, xy: [f64; 2]) -> ([f64; 3], [f64; 3]) {
        let r = &self.cam_from_map_r;
        (
            self.transform_to_cam([xy[0], xy[1], 0.0]),
            [r[0][2], r[1][2], r[2][2]],
        )
    }

    fn vertical_z_at_v(&self, xy: [f64; 2], v_px: f64) -> Option<f64> {
        let (p0, d) = self.vertical_line(xy);
        let vn = (v_px - self.intr.cy) / self.intr.fy.max(1.0);
        let a = d[1] - vn * d[2];
        if a.abs() < 1e-6 {
            return None;
        }
        let z = -(p0[1] - vn * p0[2]) / a;
        (z.is_finite() && p0[2] + d[2] * z > 0.30).then_some(z)
    }

    fn visible_z_bounds(&self, xy: [f64; 2], z_lo: f64, z_hi: f64, v_margin: f64) -> Option<(f64, f64)> {
        let (p0, d) = self.vertical_line(xy);
        let (mut lo, mut hi) = (z_lo, z_hi);
        let fy = self.intr.fy.max(1.0);
        let (v_min_n, v_max_n) = (
            (v_margin - self.intr.cy) / fy,
            (self.intr.height as f64 - v_margin - self.intr.cy) / fy,
        );
        // Enforce: cz >= 0.30, cy - v_min_n * cz >= 0, cy - v_max_n * cz <= 0.
        for (a, b) in [
            (d[2], p0[2] - 0.30),
            (d[1] - v_min_n * d[2], p0[1] - v_min_n * p0[2]),
            (-(d[1] - v_max_n * d[2]), -(p0[1] - v_max_n * p0[2])),
        ] {
            if a.abs() < 1e-9 {
                if b < 0.0 { return None; }
            } else if a > 0.0 {
                lo = lo.max(-b / a);
            } else {
                hi = hi.min(-b / a);
            }
        }
        (hi - lo >= 0.08).then_some((lo, hi))
    }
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
    mv: MultiviewState,
    map_door: bool,
    door_hint: bool,
    open_until_s: f64,
    last_door_check_s: f64,
}

impl GlassSegment {
    fn new(inp: &SegmentInput, hits: u8, expires_s: f64, map_door: bool) -> Self {
        Self {
            p0: inp.p0,
            p1: inp.p1,
            ground_z: inp.ground_z,
            z_min: inp.z_min,
            z_max: inp.z_max,
            hits,
            last_confirm_s: inp.mono_s,
            expires_s,
            source_mask: inp.src,
            mv: MultiviewState { pose: inp.mv_pose, ..MultiviewState::default() },
            map_door,
            door_hint: inp.door_hint,
            open_until_s: f64::NEG_INFINITY,
            last_door_check_s: f64::NEG_INFINITY,
        }
    }

    fn confirmed(&self) -> bool { self.hits >= CONFIRM_HITS }
    fn is_open_at(&self, mono_s: f64) -> bool { self.map_door && mono_s <= self.open_until_s }
    fn confirmed_blocking(&self, mono_s: f64) -> bool { self.hits >= CONFIRM_HITS && !self.is_open_at(mono_s) }
    fn is_camera_sourced(&self) -> bool { (self.source_mask & SRC_CAM) != 0 }
    fn len(&self) -> f64 { (self.p1[0] - self.p0[0]).hypot(self.p1[1] - self.p0[1]) }
    fn point_at(&self, t: f64) -> [f64; 2] {
        [self.p0[0] + t * (self.p1[0] - self.p0[0]), self.p0[1] + t * (self.p1[1] - self.p0[1])]
    }

    fn span_walked_through(p0: [f64; 2], p1: [f64; 2], robot_xy: [f64; 2]) -> bool {
        let (dx, dy) = (p1[0] - p0[0], p1[1] - p0[1]);
        let len2 = dx * dx + dy * dy;
        if len2 < 1e-6 {
            return dist2(p0, robot_xy) <= 0.28 * 0.28;
        }
        let t = ((robot_xy[0] - p0[0]) * dx + (robot_xy[1] - p0[1]) * dy) / len2;
        if !(0.10..=0.90).contains(&t) {
            return false;
        }
        let clear_r = if len2 <= 0.60 * 0.60 { 0.28 } else { 0.22 };
        dist2([p0[0] + t * dx, p0[1] + t * dy], robot_xy) <= clear_r * clear_r
    }

    fn walked_through(&self, robot_xy: [f64; 2]) -> bool {
        Self::span_walked_through(self.p0, self.p1, robot_xy)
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
                had_open_door |= s.open_until_s.is_finite();
                s.open_until_s = f64::NEG_INFINITY;
                s.mv = MultiviewState::default();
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
        self.cached_scan_s = f64::NEG_INFINITY;
        self.overlay_pts.clear();
        self.overlay_dirty = !self.segments.is_empty();
        self.evict_suppress.clear();
    }

    #[inline]
    fn mark_dirty(&mut self) {
        self.overlay_dirty = true;
        self.rev = self.rev.wrapping_add(1);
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
            let inp = SegmentInput {
                z_min,
                z_max,
                door_hint: true,
                ..SegmentInput::band(p0, p1, z_min - 0.18, 0.0, SRC_CAM)
            };
            self.segments
                .push(GlassSegment::new(&inp, CONFIRM_HITS, f64::INFINITY, true));
        }
        self.mark_dirty();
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
        self.segments
            .iter()
            .filter(|s| s.confirmed_blocking(self.last_mono_s))
            .fold((0, 0, 0), |acc, s| {
                (
                    acc.0 + usize::from((s.source_mask & SRC_SPEC) != 0),
                    acc.1 + usize::from((s.source_mask & SRC_CAM) != 0),
                    acc.2 + usize::from((s.source_mask & SRC_DEPTH) != 0),
                )
            })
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
        self.segments.iter().filter(|s| s.map_door).fold((0, 0), |(tot, open), s| {
            (tot + 1, open + usize::from(s.is_open_at(self.last_mono_s)))
        })
    }

    /// Distance in meters from `robot_xy` to the nearest `glass.json` openable door, if any.
    pub fn nearest_map_door_dist(&self, robot_xy: [f64; 2]) -> Option<f64> {
        self.segments
            .iter()
            .filter(|s| s.map_door)
            .map(|s| dist2_pt_seg(robot_xy, s.p0, s.p1))
            .reduce(f64::min)
            .filter(|d2| d2.is_finite())
            .map(f64::sqrt)
    }

    /// Return true when `(x, y, z)` lies within `margin_m` of ANY active glass
    /// segment (pending 1-hit or confirmed) on the same floor band, preventing
    /// frame-1 penetrating LiDAR rays from clearing sparse static frame voxels.
    pub fn overlaps_active_xy(&self, x: f64, y: f64, z: f64, margin_m: f64) -> bool {
        let m2 = margin_m * margin_m;
        self.segments.iter().any(|s| {
            !s.is_open_at(self.last_mono_s)
                && (z - s.ground_z).abs() <= 0.35
                && dist2_pt_seg([x, y], s.p0, s.p1) <= m2
        })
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
        let (scan_z_lo, scan_z_hi) = ((ground_z + 0.12) as f32, (ground_z + 2.10) as f32);
        let (spec_z_lo, spec_z_hi) = ((ground_z + 0.18) as f32, (ground_z + 1.60) as f32);
        let (floor_lo, floor_hi) = ((ground_z - 0.12) as f32, (ground_z + 0.12) as f32);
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

        for (i, pt) in xyzh.chunks_exact(4).enumerate() {
            let (wx, wy, wz) = (pt[0], pt[1], pt[2]);
            let (dx, dy) = (wx as f64 - sensor_origin[0], wy as f64 - sensor_origin[1]);
            let r2 = dx * dx + dy * dy;

            if i % sub_stride == 0
                && wz <= sub_hi
                && r2 <= 4.5 * 4.5
                && self.cached_subground.len() < MAX_SUBGROUND_PTS
            {
                self.cached_subground.push([wx, wy, wz]);
            }
            if i % floor_stride == 0
                && (floor_lo..=floor_hi).contains(&wz)
                && (0.35 * 0.35..=4.5 * 4.5).contains(&r2)
                && self.cached_floor.len() < MAX_FLOOR_PTS
            {
                self.cached_floor.push([wx, wy, wz]);
            }
            if !(scan_z_lo..=scan_z_hi).contains(&wz)
                || !(0.30 * 0.30..=SCAN_LOOKTHROUGH_MAX_M * SCAN_LOOKTHROUGH_MAX_M).contains(&r2)
            {
                continue;
            }
            self.cached_scan.push([wx, wy, wz]);

            if run_spec && r2 <= 5.5 * 5.5 && (spec_z_lo..=spec_z_hi).contains(&wz) {
                let r = r2.sqrt();
                let bi = az_bin(dx, dy);
                let inten = if intensities[i].is_finite() { intensities[i] } else { 0.0 };
                let b = &mut bins[bi];
                b.all_cnt = b.all_cnt.saturating_add(1);
                b.min_r = b.min_r.min(r);
                b.max_r = b.max_r.max(r);
                if r <= 4.20 && inten >= self.spec_intensity_min {
                    b.spec_cnt = b.spec_cnt.saturating_add(1);
                    b.spec_sum_x += wx as f64;
                    b.spec_sum_y += wy as f64;
                    b.spec_min_r = b.spec_min_r.min(r);
                    b.spec_min_z = b.spec_min_z.min(wz);
                    b.spec_max_z = b.spec_max_z.max(wz);
                }
                self.torso_pts.push(TorsoPt { z: wz, r: r as f32, bin: bi as u8 });
            }
        }

        if !run_spec {
            return;
        }

        // Project tilted background rays back onto the hotspot range so rays
        // passing above a bright low desk do not fake glass transmission.
        let oz = sensor_origin[2] as f32;
        for p in &self.torso_pts {
            let b = &mut bins[p.bin as usize];
            if b.spec_cnt > 0 && (p.r as f64) >= b.spec_min_r + 0.40 {
                let z_at_plane = oz + (p.z - oz) * (b.spec_min_r as f32 / p.r.max(1e-3));
                if z_at_plane >= b.spec_min_z - SAME_Z_PAD_M
                    && z_at_plane <= b.spec_max_z + SAME_Z_PAD_M
                {
                    b.behind_cnt = b.behind_cnt.saturating_add(1);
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
        let img_w = json_f64(&root, "image_w").unwrap_or(0.0);
        let img_h = json_f64(&root, "image_h").unwrap_or(0.0);
        let Some(intr) = parse_intrinsics(root.get("intrinsics"), fallback_intr, img_w, img_h)
        else {
            return 0;
        };

        let cam = CamView::new(&map_body, &self.body_from_cam, intr);
        let scan_fresh = !self.cached_scan.is_empty() && (mono_s - self.cached_scan_s).abs() <= 1.0;

        self.proj_buf.clear();
        self.min_lidar_z.fill(f32::INFINITY);
        let (iw, ih) = (cam.iw(), cam.ih());
        if scan_fresh {
            self.proj_buf.reserve(self.cached_scan.len().min(2048));
            for &[wx, wy, wz] in &self.cached_scan {
                let Some((u, v, cz)) = cam.project_world([wx as f64, wy as f64, wz as f64]) else {
                    continue;
                };
                if !(0.30..=SCAN_LOOKTHROUGH_MAX_M).contains(&cz) {
                    continue;
                }
                if u >= -40.0 && u <= iw + 40.0 && v >= 0.0 && v <= ih {
                    self.proj_buf.push(ProjPt { u: u as f32, v: v as f32, cz: cz as f32, wx, wy, wz });
                    if u >= 0.0 && u < iw && v >= 0.0 && v < ih {
                        let idx = cam.occ_cell(u, v);
                        self.min_lidar_z[idx] = self.min_lidar_z[idx].min(cz as f32);
                    }
                }
            }
        }

        let mut parsed_obs: Vec<CameraObs> = Vec::with_capacity(instances.len().min(16));
        for inst in instances.iter().take(16) {
            if json_f64(inst, "confidence").is_none_or(|c| c < 0.45) {
                continue;
            }
            let bbox = inst
                .get("bbox")
                .and_then(Value::as_array)
                .filter(|b| b.len() == 4)
                .and_then(|b| Some([b[0].as_f64()?, b[1].as_f64()?, b[2].as_f64()?, b[3].as_f64()?]))
                .unwrap_or([0.0; 4]);
            let is_door = inst
                .get("label")
                .and_then(Value::as_str)
                .map(|s| s.trim().to_ascii_lowercase().replace([' ', '-'], "_"))
                .is_some_and(|s| matches!(s.as_str(), "glass_door" | "sliding_glass_door" | "door"));
            parsed_obs.push(CameraObs {
                bbox,
                mask: decode_mask_rle(inst),
                plane_3d: inst.get("plane_3d").cloned(),
                is_door,
            });
        }

        // GlassGuard multi-view reprojection off-mask verification runs even when
        // `parsed_obs` is empty (explicit no-glass view).
        self.verify_segments_multiview(&parsed_obs, &cam, mono_s);
        self.prune_floor_conflicts(mono_s);

        if parsed_obs.is_empty() || !scan_fresh {
            return 0;
        }

        let mut matched = 0usize;
        for obs in &parsed_obs {
            if let Some(cand) = obs.plane_3d.as_ref().and_then(|p| self.verify_plane_3d(p, &cam)) {
                if self.try_accept_camera_cand(cand, &parsed_obs, &cam, obs.is_door, mono_s) {
                    matched += 1;
                    continue;
                }
            }
            let [u0, v0, u1, v1] = obs.bbox;
            if self.proj_buf.len() < 9 || (u1 - u0) < 24.0 || (v1 - v0) < 24.0 {
                continue;
            }
            if let Some(cand) = self.extract_pillar_plane(obs, &cam) {
                if self.try_accept_camera_cand(cand, &parsed_obs, &cam, obs.is_door, mono_s) {
                    matched += 1;
                }
            }
        }
        matched
    }

    fn try_accept_camera_cand(
        &mut self,
        cand: PlaneCand,
        parsed_obs: &[CameraObs],
        cam: &CamView,
        is_door: bool,
        mono_s: f64,
    ) -> bool {
        if self.is_suppressed_by_evict(cand.p0, cand.p1, mono_s)
            || self.contradicts_trail(cand.p0, cand.p1, self.cached_ground_z, mono_s)
            || self.unmasked_floor_beyond(cand.p0, cand.p1, parsed_obs, cam)
        {
            return false;
        }
        self.record_segment_ex(SegmentInput {
            z_min: cand.z_min,
            z_max: cand.z_max,
            mv_pose: Some((cam.xy(), cam.yaw)),
            door_hint: is_door,
            ..SegmentInput::band(cand.p0, cand.p1, self.cached_ground_z, mono_s, SRC_CAM)
        });
        true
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
        let intr = intr_in.scaled_to(frame.width, frame.height);
        let Some(bpp) = depth_encoding_bpp(&frame.encoding) else {
            return 0;
        };
        let scale = if bpp == 2 {
            if intr.depth_scale.is_finite() && intr.depth_scale > 0.0 { intr.depth_scale } else { 0.001 }
        } else {
            1.0
        };
        let stride = 4usize;
        let (w4, h4) = (frame.width as usize / stride, frame.height as usize / stride);
        if w4 < 16 || h4 < 12 {
            return 0;
        }
        let data = frame.data.as_slice();
        let step = frame.step;
        let is_u16 = bpp == 2;
        let fw = frame.width as usize;
        let fh = frame.height as usize;
        let read_d = |u4: usize, v4: usize| -> f64 {
            let u = u4 * stride;
            let v = v4 * stride;
            if u >= fw || v >= fh {
                return 0.0;
            }
            let off = v * step + u * bpp;
            if off + bpp > data.len() {
                return 0.0;
            }
            if is_u16 {
                let raw = u16::from_le_bytes([data[off], data[off + 1]]);
                if raw == 0 { 0.0 } else { raw as f64 * scale }
            } else {
                let val = f32::from_le_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]]) as f64;
                if val.is_finite() && val > 0.0 { val } else { 0.0 }
            }
        };

        let v_lo = (0.05 * h4 as f64).floor() as usize;
        let v_hi = (0.85 * h4 as f64).ceil().min(h4 as f64) as usize;
        let band_h = v_hi.saturating_sub(v_lo);
        if band_h < 8 {
            return 0;
        }
        // Skip direct-sunlight IR washout frames where overall valid depth collapses.
        let valid_px = (0..h4)
            .flat_map(|v4| (0..w4).map(move |u4| (u4, v4)))
            .filter(|&(u4, v4)| read_d(u4, v4) > 0.0)
            .count();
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
            let find_border = |start: usize, step: isize| -> f64 {
                (1..=5isize)
                    .map(|k| start as isize + step * k)
                    .take_while(|&ui| ui >= 0 && ui < w4 as isize)
                    .map(|ui| read_d(ui as usize, v4))
                    .find(|d| (0.45..=3.80).contains(d))
                    .unwrap_or(0.0)
            };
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
                let (dl, dr) = (find_border(s, -1), find_border(e, 1));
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
            if let Some(g) = groups.iter_mut().find(|g| {
                let last = g[g.len() - 1];
                let overlap = r.u1.min(last.u1) as isize - r.u0.max(last.u0) as isize;
                let width_min = (r.u1 - r.u0 + 1).min(last.u1 - last.u0 + 1) as isize;
                r.v <= last.v + 2 && overlap >= (width_min / 2).max(1) && (r.dl - last.dl).abs() <= 0.65
            }) {
                g.push(r);
            } else {
                groups.push(vec![r]);
            }
        }

        let cam = CamView::new(map_body, &self.body_from_cam, intr);
        let proj_px4 = |p: [f64; 3], max_z: f64| -> Option<(usize, usize)> {
            let (u, v, cz) = cam.project_world(p)?;
            if !(0.30..=max_z).contains(&cz) {
                return None;
            }
            let (pu, pv) = ((u / stride as f64).round() as isize, (v / stride as f64).round() as isize);
            (pu >= 0 && pv >= 0 && (pu as usize) < w4 && (pv as usize) < h4)
                .then_some((pu as usize, pv as usize))
        };
        let min_rows = ((band_h as f64 * 0.25).ceil() as usize).max(8);
        let mut matched = 0usize;

        for g in groups {
            if g.len() < min_rows {
                continue;
            }
            let hu0 = median_usize(g.iter().map(|r| r.u0).collect());
            let hu1 = median_usize(g.iter().map(|r| r.u1).collect());
            let dl = median_f64(g.iter().map(|r| r.dl).collect());
            let dr = median_f64(g.iter().map(|r| r.dr).collect());
            let d_plane = 0.5 * (dl + dr);
            let hv0 = g.first().map(|r| r.v).unwrap_or(0);
            let hv1 = g.last().map(|r| r.v).unwrap_or(0);
            if hu1 <= hu0 + 1 || hv1 <= hv0 + 1 {
                continue;
            }

            let total = (hv1 - hv0 + 1) * (hu1 - hu0 + 1);
            let zeros = (hv0..=hv1)
                .flat_map(|v4| (hu0..=hu1).map(move |u4| (u4, v4)))
                .filter(|&(u4, v4)| read_d(u4, v4) == 0.0)
                .count();
            if total == 0 || (zeros as f64 / total as f64) < 0.65 {
                continue;
            }

            // Open-floor pass-through veto and sill check in one fused scan below the hole.
            let sill_end = (hv1 + 5).min(h4);
            let sill_tot = sill_end.saturating_sub(hv1 + 1) * (hu1 - hu0 + 1);
            let mut bot_vals = Vec::new();
            let mut bot_far = 0usize;
            let mut sill_vals = Vec::new();
            for v4 in (hv1 + 1)..h4 {
                let in_sill = v4 < sill_end;
                for u4 in hu0..=hu1 {
                    let d = read_d(u4, v4);
                    if d > 0.0 {
                        bot_vals.push(d);
                        if d > d_plane + 0.35 {
                            bot_far += 1;
                        }
                        if in_sill {
                            sill_vals.push(d);
                        }
                    }
                }
            }
            let bot_n = bot_vals.len();
            if bot_n >= 6
                && (bot_far as f64 / bot_n as f64 >= 0.25 || median_f64(bot_vals) > d_plane + 0.35)
            {
                continue;
            }
            let has_solid_sill = sill_tot > 0
                && (sill_vals.len() as f64 / sill_tot as f64) >= 0.40
                && (median_f64(sill_vals) - d_plane).abs() <= 0.45;

            let vm = 0.5 * (hv0 + hv1) as f64 * stride as f64;
            let pl_w = cam.unproject_world(hu0 as f64 * stride as f64, vm, dl);
            let pr_w = cam.unproject_world(hu1 as f64 * stride as f64, vm, dr);
            let (p0, p1) = ([pl_w[0], pl_w[1]], [pr_w[0], pr_w[1]]);
            let Some(pf) = PlaneFrame2D::oriented_away(p0, p1, cam.xy()) else {
                continue;
            };
            if !(0.35..=4.20).contains(&pf.span) {
                continue;
            }

            // When floor glare or sunlight washes out depth below the opening,
            // veto unconditionally if LiDAR sees walkable floor beyond the plane.
            if bot_n < 6
                && !has_solid_sill
                && self
                    .cached_floor
                    .iter()
                    .filter(|&&[fx, fy, fz]| {
                        let p = [fx as f64, fy as f64];
                        let s = pf.along(p);
                        s >= 0.15 * pf.span
                            && s <= 0.85 * pf.span
                            && pf.signed_dist(p) > 0.35
                            && proj_px4([p[0], p[1], fz as f64], f64::INFINITY)
                                .is_some_and(|(pu, _)| (hu0..=hu1).contains(&pu))
                    })
                    .take(4)
                    .count()
                    >= 4
            {
                continue;
            }

            // Descending stairwell mouths expose treads below current floor Z behind the opening.
            if self
                .cached_subground
                .iter()
                .filter(|&&[wx, wy, _]| {
                    let p = [wx as f64, wy as f64];
                    let s = pf.along(p);
                    s >= 0.15 * pf.span && s <= 0.85 * pf.span && pf.signed_dist(p) >= 0.20
                })
                .take(3)
                .count()
                >= 3
            {
                continue;
            }

            let (mut edge_l, mut edge_r, mut behind, mut behind_in_rgbd, mut on_plane) = (0, 0, 0, 0, 0);
            for &[wx, wy, wz] in &self.cached_scan {
                let p = [wx as f64, wy as f64];
                edge_l += usize::from(dist2(p, p0) <= 0.30 * 0.30);
                edge_r += usize::from(dist2(p, p1) <= 0.30 * 0.30);
                let s = pf.along(p);
                if s >= 0.15 * pf.span && s <= 0.85 * pf.span {
                    let sd = pf.signed_dist(p);
                    if sd >= 0.35 {
                        behind += 1;
                        behind_in_rgbd += usize::from(
                            proj_px4([p[0], p[1], wz as f64], RGBD_RELIABLE_MAX_M)
                                .is_some_and(|(pu, pv)| read_d(pu, pv) == 0.0),
                        );
                    } else if sd.abs() < 0.16 {
                        on_plane += 1;
                    }
                }
            }
            if edge_l < 2
                || edge_r < 2
                || on_plane > 1
                || !(behind_in_rgbd >= 3 || (behind >= 3 && has_solid_sill))
                || self.is_suppressed_by_evict(p0, p1, mono_s)
                || self.contradicts_trail(p0, p1, self.cached_ground_z, mono_s)
            {
                continue;
            }
            self.record_segment_ex(SegmentInput::band(
                p0,
                p1,
                self.cached_ground_z,
                mono_s,
                SRC_DEPTH,
            ));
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

        let mut evicted_cam: Vec<([f64; 2], [f64; 2])> = Vec::new();
        self.segments.retain_mut(|s| {
            let walked = s.walked_through(robot_xy);
            if s.map_door {
                if walked {
                    s.open_until_s = mono_s + DOOR_OPEN_TTL_S;
                    s.mv.consec_bad = 0;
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
            self.mark_dirty();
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
        let now = self.last_mono_s;
        let (n_conf, total_len) = self
            .segments
            .iter()
            .filter(|s| s.confirmed_blocking(now))
            .fold((0usize, 0.0), |(n, l), s| (n + 1, l + s.len()));
        if n_conf == 0 {
            return &self.overlay_pts;
        }
        let step_z = res_m.clamp(0.16, 0.22);
        let z_levels = ((1.0 / step_z).ceil() as usize + 1).max(2);
        let max_cols = (MAX_OVERLAY_POINTS / z_levels).max(n_conf * 2);
        let base_step_xy = res_m.clamp(0.06, 0.14);
        let step_xy = if (total_len / base_step_xy).ceil() as usize + n_conf > max_cols {
            (total_len / max_cols.saturating_sub(n_conf).max(1) as f64).clamp(base_step_xy, 0.24)
        } else {
            base_step_xy
        };
        for seg in self.segments.iter().filter(|s| s.confirmed_blocking(now)) {
            let n_xy = ((seg.len() / step_xy).ceil() as usize).max(1);
            let z0 = seg.z_min.max(seg.ground_z + 0.18);
            let z1 = seg.z_max.max(z0 + 0.40).min(seg.ground_z + 2.20);
            for ix in 0..=n_xy {
                let [x, y] = seg.point_at(ix as f64 / n_xy as f64);
                for iz in 0..z_levels {
                    if self.overlay_pts.len() >= MAX_OVERLAY_POINTS {
                        return &self.overlay_pts;
                    }
                    self.overlay_pts.push([x, y, (z0 + iz as f64 * step_z).min(z1)]);
                }
            }
        }
        &self.overlay_pts
    }

    /// Emit `grid_m`-deduped `[x, y, z_lo, z_hi]` obstacle columns from confirmed segments.
    /// `z_lo = ground_z + 0.22` keeps columns clear of the static floor voxel band in
    /// `toponav::collect_live_cells` (res = 0.20 m).
    pub fn confirmed_columns(&self, grid_m: f64) -> Vec<[f64; 4]> {
        self.confirmed_columns_for_height(grid_m, 1.60)
    }

    /// Emit confirmed obstacle columns capped to `body_height_m` for floor-to-ceiling
    /// glass so overhead door headers/lintels above body height do not trigger
    /// `in_static_map` suppression inside `toponav::collect_live_cells`, while
    /// preserving elevated transom clearance (`z_lo >= ground_z + body_height_m`).
    pub fn confirmed_columns_for_height(&self, grid_m: f64, body_height_m: f64) -> Vec<[f64; 4]> {
        let (cell, h_cap) = (grid_m.max(0.10), body_height_m.clamp(0.55, 1.60));
        let (mut seen, mut cols) = (Vec::<(i32, i32)>::new(), Vec::new());
        for seg in self.segments.iter().filter(|s| s.confirmed_blocking(self.last_mono_s)) {
            let n = ((seg.len() / (0.5 * cell)).ceil() as usize).max(1);
            let z_lo = seg.z_min.max(seg.ground_z + 0.22);
            let body_top = seg.ground_z + h_cap;
            let z_hi = if z_lo >= body_top {
                seg.z_max.max(z_lo + 0.30).min(seg.ground_z + 2.20)
            } else {
                seg.z_max.min(body_top).max(z_lo + 0.25).min(seg.ground_z + 1.60)
            };
            for i in 0..=n {
                let [x, y] = seg.point_at(i as f64 / n as f64);
                let key = ((x / cell).floor() as i32, (y / cell).floor() as i32);
                if !seen.contains(&key) {
                    seen.push(key);
                    cols.push([x, y, z_lo, z_hi]);
                }
            }
        }
        cols
    }

    fn verify_plane_3d(&self, plane_obj: &Value, cam: &CamView) -> Option<PlaneCand> {
        let p0 = parse_xy(plane_obj.get("p0")?)?;
        let p1 = parse_xy(plane_obj.get("p1")?)?;
        let pf = PlaneFrame2D::oriented_away(p0, p1, cam.xy())?;
        if !(0.35..=6.50).contains(&pf.span) {
            return None;
        }
        let mid_r = (pf.mid[0] - cam.xy()[0]).hypot(pf.mid[1] - cam.xy()[1]);
        if !(0.30..=5.20).contains(&mid_r) {
            return None;
        }
        let gz = self.cached_ground_z;
        let z_min = json_f64(plane_obj, "z_min")
            .unwrap_or(gz + 0.18)
            .clamp(gz + 0.18, gz + 1.85);
        let z_max = json_f64(plane_obj, "z_max")
            .unwrap_or(gz + 1.18)
            .clamp(z_min + 0.30, gz + 2.20);
        let hole_ratio = json_f64(plane_obj, "hole_ratio").unwrap_or(0.0);
        let pass_ratio = json_f64(plane_obj, "pass_through_ratio").unwrap_or(0.0);
        let source = plane_obj.get("source").and_then(Value::as_str).unwrap_or("");
        let has_sill = plane_obj
            .get("has_solid_sill")
            .and_then(Value::as_bool)
            .unwrap_or(false);

        let interior_pad = (0.12 * pf.span).min(0.18);
        let tally = |pts: &mut dyn Iterator<Item = (f64, f64, f64)>| {
            let (mut behind, mut behind_in_rgbd, mut on_plane) = (0usize, 0usize, 0usize);
            for (wx, wy, cz) in pts {
                let s = pf.along([wx, wy]);
                if s < -0.05 || s > pf.span + 0.05 {
                    continue;
                }
                let sd = pf.signed_dist([wx, wy]);
                if sd >= 0.30 {
                    behind += 1;
                    behind_in_rgbd += usize::from(cz <= RGBD_RELIABLE_MAX_M);
                } else if sd.abs() < 0.16 && s >= interior_pad && s <= pf.span - interior_pad {
                    on_plane += 1;
                }
            }
            (behind, behind_in_rgbd, on_plane)
        };
        let (mut behind, mut behind_in_rgbd, mut on_plane) = tally(
            &mut self
                .proj_buf
                .iter()
                .map(|pt| (pt.wx as f64, pt.wy as f64, pt.cz as f64)),
        );
        // Fallback to unclipped cached_scan when pitched-down camera FOV cuts off
        // behind-glass LiDAR returns above v < 0.
        if behind < 3 {
            let iw = cam.iw();
            (behind, behind_in_rgbd, on_plane) = tally(&mut self.cached_scan.iter().filter_map(
                |&[wx, wy, wz]| {
                    let (u, _, cz) = cam.project_world([wx as f64, wy as f64, wz as f64])?;
                    ((0.30..=SCAN_LOOKTHROUGH_MAX_M).contains(&cz) && u >= -40.0 && u <= iw + 40.0)
                        .then_some((wx as f64, wy as f64, cz))
                },
            ));
        }

        let handle_ok = on_plane <= 1 || (behind >= 4 && behind >= 2 * on_plane);
        let ok = if source == "rgbd_hole" {
            handle_ok && (behind_in_rgbd >= 3 || (behind >= 3 && has_sill))
        } else {
            (behind >= 3 && behind > on_plane)
                || ((hole_ratio >= 0.50 || pass_ratio >= 0.50) && behind >= 2 && handle_ok)
        };
        ok.then_some(PlaneCand { p0, p1, z_min, z_max })
    }

    // GlassGuard Stage 2: depth-hole-free vertical pillar/mullion hypothesis
    // generation from a 2D glass mask + LiDAR returns.
    fn extract_pillar_plane(&self, obs: &CameraObs, cam: &CamView) -> Option<PlaneCand> {
        let [u0, v0, u1, v1] = obs.bbox;
        let (bw, bh) = (u1 - u0, v1 - v0);
        let intr = &cam.intr;
        let cam_xy = cam.xy();
        let (mut left_raw, mut right_raw, mut inner_pts) = (Vec::new(), Vec::new(), Vec::new());

        if let Some(ref m) = obs.mask {
            let (sx, sy) = (m.w as f64 / cam.iw(), m.h as f64 / cam.ih());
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
                if lo > 1 && (mx - lo as isize).abs() <= band_u {
                    left_raw.push(pt);
                } else if hi < (m.w as isize - 2) && (mx - hi).abs() <= band_u {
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
                let (u, v) = (pt.u as f64, pt.v as f64);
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
        for raw in [&left_raw, &right_raw] {
            pillars.extend(cluster_depth_pillars(raw, cam_xy, 0.20, true, 1));
        }
        if pillars.len() < 2 {
            pillars.extend(extract_interior_mullions(&inner_pts, u0, u1, cam_xy));
        }
        if pillars.len() < 2 || inner_pts.len() < 3 {
            return None;
        }
        let v_mid = 0.5 * (v0 + v1);
        let ray_dir = |u: f64| {
            let d = cam.map_from_cam.rotate([(u - intr.cx) / intr.fx, (v_mid - intr.cy) / intr.fy, 1.0]);
            [d[0], d[1]]
        };
        let (dir_l, dir_r) = (ray_dir(u0), ray_dir(u1));
        let unclipped_v = v0 > 4.0 && v1 < intr.height as f64 - 5.0;
        let stride_in = (inner_pts.len() / 256).max(1);
        let gz = self.cached_ground_z;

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
                let Some(base_pf) = PlaneFrame2D::oriented_away(pi.xy, pj.xy, cam_xy) else {
                    continue;
                };
                if base_pf.span < 0.20 {
                    continue;
                }

                // Extend interior mullions toward mask left/right edges (capped at 1.20 m).
                let extend_end = |p: PillarCluster, dir: [f64; 2], s_rng: std::ops::RangeInclusive<f64>| {
                    if !p.is_outer {
                        if let Some(ext) = intersect_ray_line(cam_xy, dir, p.xy, base_pf.n) {
                            let s = (ext[0] - p.xy[0]) * base_pf.t[0] + (ext[1] - p.xy[1]) * base_pf.t[1];
                            if s_rng.contains(&s) {
                                return ext;
                            }
                        }
                    }
                    p.xy
                };
                let p0 = extend_end(pi, dir_l, -1.20..=0.0);
                let p1 = extend_end(pj, dir_r, 0.0..=1.20);
                let Some(pf) = PlaneFrame2D::oriented_away(p0, p1, cam_xy) else {
                    continue;
                };
                if !(0.35..=4.50).contains(&pf.span)
                    || (obs.mask.is_none() && self.is_receding_wall_pair(&pf))
                    || pf.incidence(cam_xy) < 0.31
                {
                    continue;
                }

                let (mut n_behind, mut n_on, mut n_front, mut n_int) = (0usize, 0usize, 0usize, 0usize);
                for idx in (0..inner_pts.len()).step_by(stride_in) {
                    let pt = inner_pts[idx];
                    let p = [pt.wx as f64, pt.wy as f64];
                    let s = pf.along(p);
                    if s < 0.10 * pf.span || s > 0.90 * pf.span {
                        continue;
                    }
                    n_int += 1;
                    let sd = pf.signed_dist(p);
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
                let z_raw_lo = pi.z_min.max(pj.z_min).max(gz + 0.18);
                let z_raw_hi = pi.z_max.min(pj.z_max).min(gz + 1.30).max(z_raw_lo + 0.12);
                let z_mid = cam
                    .visible_z_bounds(pf.mid, z_raw_lo, z_raw_hi, 8.0)
                    .map(|(lo, hi)| 0.5 * (lo + hi))
                    .unwrap_or_else(|| (0.5 * (z_raw_lo + z_raw_hi)).clamp(gz + 0.25, gz + 1.10));
                let in_mask = (0..7)
                    .filter(|&k| {
                        let t = 0.10 + 0.80 * (k as f64 / 6.0);
                        cam.project_world([
                            p0[0] + t * (p1[0] - p0[0]),
                            p0[1] + t * (p1[1] - p0[1]),
                            z_mid,
                        ])
                        .is_some_and(|(u, v, cz)| cz > 0.20 && obs_covers_uv(obs, u, v, intr, 8.0))
                    })
                    .count();
                let f_in_mask = in_mask as f64 / 7.0;
                if f_in_mask < 0.65 {
                    continue;
                }

                // Check foreshortening ratio on vertically unclipped masks to reject
                // near-left + far-background-right pairings.
                let mut e_persp = 0.0;
                if unclipped_v {
                    if let Some(ref m) = obs.mask {
                        let sx = m.w as f64 / cam.iw();
                        let cl = (pi.u_mean * sx).round().clamp(0.0, (m.w - 1) as f64) as usize;
                        let cr = (pj.u_mean * sx).round().clamp(0.0, (m.w - 1) as f64) as usize;
                        let ((lt, lb), (rt, rb)) = (m.col_bounds[cl], m.col_bounds[cr]);
                        if lb > lt as isize + 4 && rb > rt as isize + 4 {
                            let (hl, hr) = ((lb - lt as isize) as f64, (rb - rt as isize) as f64);
                            let cp0 = cam.cam_from_map.transform_point([p0[0], p0[1], z_mid]);
                            let cp1 = cam.cam_from_map.transform_point([p1[0], p1[1], z_mid]);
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
                let mut z_min = pi.z_min.min(pj.z_min).clamp(gz + 0.18, gz + 0.90);
                let z_max = pi.z_max.max(pj.z_max).clamp(z_min + 0.35, gz + 1.60);
                // Preserve elevated transom clearance when the glass mask's bottom edge
                // sits visibly above robot torso height on full-height door jambs.
                if v1 < intr.height as f64 - 12.0 {
                    if let Some(z_bot) = cam.vertical_z_at_v(pf.mid, v1) {
                        if z_bot > z_min + 0.20 {
                            z_min = z_bot.min(z_max - 0.20);
                        }
                    }
                }
                if best.as_ref().is_none_or(|(bs, _)| score > *bs) {
                    best = Some((score, PlaneCand { p0, p1, z_min, z_max }));
                }
            }
        }
        best.map(|(_, c)| c)
    }

    // GlassGuard Stage 3: project camera-sourced segments into new viewpoints after
    // >= 0.20 m translation or >= 8 deg yaw change, with plane-vs-plane occlusion
    // (SPILL_PLANE_OCC), per-plane spill baseline calibration (SPILL_BASE_N=2),
    // hard-threshold fast eviction, and post-eviction suppression.
    fn verify_segments_multiview(&mut self, parsed_obs: &[CameraObs], cam: &CamView, mono_s: f64) {
        self.last_mono_s = mono_s;
        let (cam_pos, cam_xy, cam_yaw) = (cam.pos(), cam.xy(), cam.yaw);
        let (iw, ih) = (cam.intr.width as f64, cam.intr.height as f64);
        let mut changed = false;
        let mut evicted_spans: Vec<([f64; 2], [f64; 2])> = Vec::new();
        let occluders: Vec<(usize, [f64; 2], [f64; 2], f64, f64)> = self
            .segments
            .iter()
            .enumerate()
            .filter(|(_, s)| s.confirmed_blocking(mono_s))
            .map(|(i, s)| (i, s.p0, s.p1, s.z_min, s.z_max))
            .collect();

        let min_lidar_z = &self.min_lidar_z;
        let mut next_idx = 0usize;
        self.segments.retain_mut(|seg| {
            let idx = next_idx;
            next_idx += 1;
            // Never let camera detector FN erase LiDAR-only specular segments.
            if !seg.is_camera_sourced() {
                return true;
            }
            if seg.map_door {
                if mono_s - seg.last_door_check_s < 0.20 {
                    return true;
                }
            } else if let Some((last_xy, last_yaw)) = seg.mv.pose {
                if (cam_xy[0] - last_xy[0]).hypot(cam_xy[1] - last_xy[1]) < MV_MIN_MOVE_M
                    && wrap_pi(cam_yaw - last_yaw).abs() < MV_MIN_YAW_RAD
                {
                    return true;
                }
            }

            let Some(pf) = PlaneFrame2D::from_span(seg.p0, seg.p1) else {
                return true;
            };
            if (seg.map_door && (pf.mid[0] - cam_xy[0]).hypot(pf.mid[1] - cam_xy[1]) > 5.0)
                || pf.incidence(cam_xy) < 0.26
            {
                return true;
            }

            let z_base_lo = seg.z_min.max(seg.ground_z + 0.18);
            let z_base_hi = seg.z_max.min(seg.ground_z + 1.30).max(z_base_lo + 0.20);
            let Some((z_lo, z_hi)) = cam.visible_z_bounds(pf.mid, z_base_lo, z_base_hi, 16.0) else {
                return true;
            };
            let dz = (z_hi - z_lo).max(0.08);
            let (mut n_vis, mut n_off) = (0usize, 0usize);
            for &t in &[0.10_f64, 0.30, 0.50, 0.70, 0.90] {
                let [wx, wy] = seg.point_at(t);
                for &zf in &[0.20_f64, 0.50, 0.80] {
                    let wz = z_lo + zf * dz;
                    let Some((u, v, cz)) = cam.project_world([wx, wy, wz]) else {
                        continue;
                    };
                    if !(0.45..=4.50).contains(&cz)
                        || u < 16.0
                        || u > iw - 16.0
                        || v < 16.0
                        || v > ih - 16.0
                        || min_lidar_z[cam.occ_cell(u, v)] < (cz as f32) - 0.30
                        || ray_occluded_by_plane(&occluders, idx, cam_pos, [wx, wy, wz])
                    {
                        continue;
                    }
                    n_vis += 1;
                    n_off += usize::from(
                        !parsed_obs.iter().any(|obs| obs_covers_uv(obs, u, v, &cam.intr, 8.0)),
                    );
                }
            }
            if n_vis < 6 {
                return true;
            }
            seg.mv.pose = Some((cam_xy, cam_yaw));
            let off_ratio = n_off as f64 / n_vis as f64;
            if seg.map_door {
                seg.last_door_check_s = mono_s;
                if off_ratio >= MV_BAD_RATIO {
                    seg.mv.consec_bad = seg.mv.consec_bad.saturating_add(1);
                    if seg.mv.consec_bad >= 2 {
                        changed |= !seg.is_open_at(mono_s);
                        seg.open_until_s = mono_s + DOOR_OPEN_TTL_S;
                    }
                } else if off_ratio <= MV_GOOD_RATIO {
                    seg.mv.consec_bad = 0;
                    if seg.is_open_at(mono_s) {
                        seg.open_until_s = f64::NEG_INFINITY;
                        changed = true;
                    }
                }
                return true;
            }
            if off_ratio >= MV_BAD_RATIO {
                seg.mv.bad_views = seg.mv.bad_views.saturating_add(1);
                seg.mv.consec_bad = seg.mv.consec_bad.saturating_add(1);
                if !seg.confirmed()
                    || seg.mv.consec_bad >= 2
                    || (seg.mv.bad_views >= 3 && seg.mv.bad_views > seg.mv.good_views)
                {
                    evicted_spans.push((seg.p0, seg.p1));
                    changed |= seg.confirmed();
                    return false;
                }
                return true;
            }
            if off_ratio <= MV_GOOD_RATIO {
                seg.mv.good_views = seg.mv.good_views.saturating_add(1);
                seg.mv.consec_bad = 0;
                seg.mv.bad_views = seg.mv.bad_views.saturating_sub(1);
                if !seg.confirmed() {
                    seg.hits = seg.hits.max(CONFIRM_HITS);
                    changed = true;
                }
                seg.expires_s = seg.expires_s.max(mono_s + CAMERA_TTL_S);
            }
            if seg.mv.base_len < SPILL_BASE_N {
                let r = off_ratio as f32;
                seg.mv.base_spill =
                    if seg.mv.base_len == 0 { r } else { 0.5 * (seg.mv.base_spill + r) };
                seg.mv.base_len += 1;
            } else {
                let eff = ((off_ratio as f32) - seg.mv.base_spill).max(0.0);
                if eff > SPILL_TUG_START && eff > seg.mv.last_eff + 0.01 {
                    seg.mv.tug = seg.mv.tug.saturating_add(1);
                } else if eff < seg.mv.last_eff - 0.01 {
                    seg.mv.tug = seg.mv.tug.saturating_sub(1);
                }
                seg.mv.last_eff = eff;
                if seg.mv.tug >= SPILL_PERSIST {
                    evicted_spans.push((seg.p0, seg.p1));
                    changed |= seg.confirmed();
                    return false;
                }
            }
            true
        });

        for (p0, p1) in evicted_spans {
            self.push_evict_suppress(p0, p1, mono_s);
        }
        if changed {
            self.mark_dirty();
        }
    }

    fn push_evict_suppress(&mut self, p0: [f64; 2], p1: [f64; 2], mono_s: f64) {
        self.evict_suppress.retain(|e| mono_s <= e.until_s);
        let Some(pf) = PlaneFrame2D::from_span(p0, p1) else {
            return;
        };
        if self.evict_suppress.len() >= 32 {
            self.evict_suppress.remove(0);
        }
        self.evict_suppress.push(EvictSuppress {
            p0,
            p1,
            normal: pf.n,
            until_s: mono_s + EVICT_SUPPRESS_TTL_S,
        });
    }

    fn is_suppressed_by_evict(&self, p0: [f64; 2], p1: [f64; 2], mono_s: f64) -> bool {
        let Some(pf) = PlaneFrame2D::from_span(p0, p1) else {
            return false;
        };
        self.evict_suppress.iter().any(|e| {
            mono_s <= e.until_s
                && (pf.n[0] * e.normal[0] + pf.n[1] * e.normal[1]).abs() >= EVICT_SUPPRESS_NDOT
                && dist2_pt_seg(pf.mid, e.p0, e.p1) <= EVICT_SUPPRESS_LAT_M * EVICT_SUPPRESS_LAT_M
        })
    }

    fn is_receding_wall_pair(&self, pf: &PlaneFrame2D) -> bool {
        let count_ahead = |anchor: [f64; 2]| {
            self.cached_scan
                .iter()
                .filter(|&&[wx, wy, _]| {
                    let (dx, dy) = (wx as f64 - anchor[0], wy as f64 - anchor[1]);
                    (dx * pf.t[0] + dy * pf.t[1]).abs() <= 0.15
                        && (-0.85..=-0.15).contains(&(dx * pf.n[0] + dy * pf.n[1]))
                })
                .take(3)
                .count()
        };
        count_ahead(pf.p0) >= 3 && count_ahead(pf.p1) >= 3
    }

    // Reject false planes floating over open floor where non-masked floor returns
    // beyond the plane pass above base-sill height `0.16 m`.
    fn unmasked_floor_beyond(
        &self,
        p0: [f64; 2],
        p1: [f64; 2],
        parsed_obs: &[CameraObs],
        cam: &CamView,
    ) -> bool {
        let Some(pf) = PlaneFrame2D::oriented_away(p0, p1, cam.xy()) else {
            return false;
        };
        let plane_dist = pf.plane_dist(cam.xy());
        if plane_dist <= 0.30 {
            return false;
        }
        let cam_z = cam.map_from_cam.tz;
        let z_clear_thresh = self.cached_ground_z + 0.22_f64.min(0.45 * (cam_z - self.cached_ground_z).max(0.20));
        let (iw, ih) = (cam.intr.width as f64, cam.intr.height as f64);
        self.cached_floor
            .iter()
            .filter(|&&[fx, fy, fz]| {
                let p = [fx as f64, fy as f64];
                let (s, sd) = (pf.along(p), pf.signed_dist(p));
                let ray_dn = sd + plane_dist;
                if s < 0.15 * pf.span
                    || s > 0.85 * pf.span
                    || sd < 0.25
                    || ray_dn <= plane_dist + 0.10
                    || cam_z + (plane_dist / ray_dn) * (fz as f64 - cam_z) < z_clear_thresh
                {
                    return false;
                }
                cam.project_world([p[0], p[1], fz as f64]).is_some_and(|(u, v, cz)| {
                    cz > 0.30
                        && u >= 16.0
                        && u <= iw - 16.0
                        && v >= 16.0
                        && v <= ih - 16.0
                        && !parsed_obs.iter().any(|obs| obs_covers_uv(obs, u, v, &cam.intr, 4.0))
                })
            })
            .take(4)
            .count()
            >= 4
    }

    fn contradicts_trail(&self, p0: [f64; 2], p1: [f64; 2], ground_z: f64, mono_s: f64) -> bool {
        trail_contradicts(&self.trail, p0, p1, ground_z, mono_s)
    }

    fn prune_floor_conflicts(&mut self, mono_s: f64) {
        let before = self.confirmed_count();
        let trail = &self.trail;
        self.segments
            .retain(|s| s.map_door || !trail_contradicts(trail, s.p0, s.p1, s.ground_z, mono_s));
        if self.confirmed_count() != before {
            self.mark_dirty();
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
        let Some(pf) = PlaneFrame2D::oriented_away(p0, p1, [sensor_origin[0], sensor_origin[1]]) else {
            return false;
        };
        let plane_d = pf.plane_dist([sensor_origin[0], sensor_origin[1]]);
        if pf.span < 0.10 || plane_d < 0.25 {
            return false;
        }
        let s_lo = if interior_only { 0.10 * pf.span } else { -0.02 };
        let s_hi = if interior_only { 0.90 * pf.span } else { pf.span + 0.02 };
        let s_mid = 0.5 * (s_lo + s_hi);
        let (floor_lo, floor_hi) = (ground_z - 0.15, ground_z + 0.15);
        let (pane_lo, pane_hi) = (ground_z + 0.18, ground_z + 1.60);

        let mut floor_bands = [0u16; 3];
        let mut pane_cnt = 0u16;
        let mut pane_halves = [0u16; 2];
        let (mut pane_z_min, mut pane_z_max) = (f64::INFINITY, f64::NEG_INFINITY);

        for pt in xyzh.chunks_exact(4) {
            let wz = pt[2] as f64;
            let is_floor = (floor_lo..=floor_hi).contains(&wz);
            let is_pane_z = (pane_lo..=pane_hi).contains(&wz);
            if !is_floor && !is_pane_z {
                continue;
            }
            let (rdx, rdy) = (pt[0] as f64 - sensor_origin[0], pt[1] as f64 - sensor_origin[1]);
            let r_pt = rdx.hypot(rdy);
            if r_pt < 0.25 {
                continue;
            }
            let cos_inc = (rdx * pf.n[0] + rdy * pf.n[1]) / r_pt;
            if cos_inc <= 0.20 {
                continue;
            }
            let plane_r = plane_d / cos_inc;
            let dr = r_pt - plane_r;
            let floor_hit = is_floor && (-0.10..=0.50).contains(&dr);
            let pane_hit = is_pane_z && dr.abs() <= 0.15;
            if !floor_hit && !pane_hit {
                continue;
            }
            let scale = plane_r / r_pt;
            let s = pf.along([sensor_origin[0] + rdx * scale, sensor_origin[1] + rdy * scale]);
            if !(s_lo..=s_hi).contains(&s) {
                continue;
            }
            if floor_hit {
                let b = if dr < 0.10 { 0 } else if dr < 0.30 { 1 } else { 2 };
                floor_bands[b] = floor_bands[b].saturating_add(1);
            }
            if pane_hit {
                pane_cnt = pane_cnt.saturating_add(1);
                let half = usize::from(s >= s_mid);
                pane_halves[half] = pane_halves[half].saturating_add(1);
                pane_z_min = pane_z_min.min(wz);
                pane_z_max = pane_z_max.max(wz);
            }
        }

        if floor_bands.iter().any(|&c| c < 2) {
            return false;
        }
        let has_vertical_pane = if interior_only {
            pane_halves[0] >= 2
                && pane_halves[1] >= 2
                && (pane_z_max - pane_z_min) >= 0.25
                && pane_z_min <= ground_z + 0.70
        } else {
            pane_cnt >= 4 && (pane_z_max - pane_z_min) >= 0.22 && pane_z_min <= ground_z + 0.70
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
            let (mut width, mut total_cnt) = (0usize, 0u32);
            let (mut sum_x, mut sum_y, mut min_r) = (0.0, 0.0, f64::INFINITY);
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
            if !(2..=5).contains(&width) || total_cnt < 4 || !min_r.is_finite() {
                continue;
            }
            let (mut behind_inside, mut peak_bin, mut peak_cnt) = (0usize, s, 0u16);
            for k in 0..width {
                let bi = (s + k) % N_BINS;
                let b = &bins[bi];
                if b.spec_cnt > peak_cnt {
                    peak_cnt = b.spec_cnt;
                    peak_bin = bi;
                }
                behind_inside += usize::from(b.behind_cnt >= 2);
            }
            let center_bin = (s + width / 2) % N_BINS;
            if behind_inside < 2
                || (bins[peak_bin].behind_cnt < 1 && bins[center_bin].behind_cnt < 1)
            {
                continue;
            }
            let (cx, cy) = (sum_x / total_cnt as f64, sum_y / total_cnt as f64);
            let (rx, ry) = (cx - sensor_origin[0], cy - sensor_origin[1]);
            let rn = rx.hypot(ry).max(1e-6);
            let (tx, ty) = (-ry / rn, rx / rn);
            let half = (0.5 * width as f64 * BIN_RAD * rn).clamp(0.12, 0.25);
            let (p0, p1) = ([cx - tx * half, cy - ty * half], [cx + tx * half, cy + ty * half]);
            if self.specular_walkable_floor_veto(p0, p1, sensor_origin, ground_z, xyzh, false) {
                continue;
            }
            self.record_segment_ex(SegmentInput::band(p0, p1, ground_z, mono_s, SRC_SPEC));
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
        evict_min(&mut self.spec_anchors, MAX_SPEC_ANCHORS, |a| a.last_s);
        self.spec_anchors.push(SpecAnchor { x, y, sensor_x, sensor_y, ground_z, last_s: mono_s, hits: 1 });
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
                let Some(pair_pf) = PlaneFrame2D::from_span(
                    [confirmed[i].x, confirmed[i].y],
                    [confirmed[j].x, confirmed[j].y],
                ) else {
                    continue;
                };
                if !(0.25..=3.80).contains(&pair_pf.span) {
                    continue;
                }
                let mut cluster = vec![i, j];
                cluster.extend((0..confirmed.len()).filter(|&k| {
                    k != i
                        && k != j
                        && !used[k]
                        && pair_pf.signed_dist([confirmed[k].x, confirmed[k].y]).abs() <= 0.10
                }));
                let pts: Vec<[f64; 2]> = cluster.iter().map(|&idx| [confirmed[idx].x, confirmed[idx].y]).collect();
                let Some((mx, my, tx, ty, nx, ny)) = pca_line_2d(&pts) else {
                    continue;
                };
                if pts.iter().any(|p| ((p[0] - mx) * nx + (p[1] - my) * ny).abs() > 0.10) {
                    continue;
                }
                let (s_min, s_max) = pts
                    .iter()
                    .map(|p| (p[0] - mx) * tx + (p[1] - my) * ty)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), s| (lo.min(s), hi.max(s)));
                let span = s_max - s_min;
                if !(0.25..=4.50).contains(&span) {
                    continue;
                }
                let bin_at_s = |s: f64, max_r: f64| -> Option<(usize, f64)> {
                    let (dx, dy) = (mx + s * tx - sensor_origin[0], my + s * ty - sensor_origin[1]);
                    let plane_r = dx.hypot(dy);
                    (0.30..=max_r).contains(&plane_r).then(|| (az_bin(dx, dy), plane_r))
                };
                let (mut behind_ok, mut on_plane_solid, mut tibebu_hits) = (0usize, 0usize, 0usize);
                for s_step in 1..12 {
                    let Some((bi, plane_r)) = bin_at_s(s_min + (s_step as f64 / 12.0) * span, 5.0) else {
                        continue;
                    };
                    let b = &bins[bi];
                    if b.all_cnt == 0 {
                        continue;
                    }
                    if b.max_r >= plane_r + 0.35 {
                        behind_ok += 1;
                    } else if (b.min_r - plane_r).abs() < 0.15 {
                        on_plane_solid += 1;
                    }
                    tibebu_hits += usize::from(tibebu[bi]);
                }
                if (behind_ok + tibebu_hits) < 2 || on_plane_solid > behind_ok + 1 {
                    continue;
                }

                // Stationary anchor pairs stay strictly bounded to [s_min, s_max];
                // sliding Fresnel tracks extend along verified transparent/Tibebu rays.
                let (st_min, st_max) = cluster
                    .iter()
                    .map(|&idx| (confirmed[idx].sensor_x - mx) * tx + (confirmed[idx].sensor_y - my) * ty)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), s| (lo.min(s), hi.max(s)));
                let sliding_fresnel = (st_max - st_min) >= 0.15;
                let (mut final_min, mut final_max) = (s_min, s_max);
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
                            let Some((bi, plane_r)) = bin_at_s(s_next, 4.80) else {
                                break;
                            };
                            let b = &bins[bi];
                            if b.all_cnt > 0 && b.min_r <= plane_r + 0.18 && b.max_r < plane_r + 0.35 {
                                break;
                            }
                            let transparent_hit = b.max_r >= plane_r + 0.35 && b.min_r > plane_r + 0.18;
                            if transparent_hit || tibebu[bi] {
                                s_cur = s_next;
                                gap_miss = 0;
                                if dir < 0.0 { final_min = s_next; } else { final_max = s_next; }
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
                if !GlassSegment::span_walked_through(p0, p1, [sensor_origin[0], sensor_origin[1]])
                    && !self.contradicts_trail(p0, p1, ground_z, mono_s)
                {
                    self.record_segment_ex(SegmentInput {
                        confirmed_immediately: true,
                        ..SegmentInput::band(p0, p1, ground_z, mono_s, SRC_SPEC)
                    });
                    for &idx in &cluster {
                        used[idx] = true;
                    }
                    break;
                }
            }
        }
    }

    fn record_segment_ex(&mut self, inp: SegmentInput) {
        let ttl = if (inp.src & SRC_CAM) != 0 {
            CAMERA_TTL_S
        } else if (inp.src & SRC_DEPTH) != 0 {
            DEPTH_TTL_S
        } else {
            SPECULAR_TTL_S
        };
        let tol = if (inp.src & (SRC_CAM | SRC_DEPTH)) != 0 { 0.40 } else { 0.30 };
        for seg in &mut self.segments {
            let d_same = dist2(seg.p0, inp.p0).max(dist2(seg.p1, inp.p1));
            let d_flip = dist2(seg.p0, inp.p1).max(dist2(seg.p1, inp.p0));
            let direct_match = !inp.confirmed_immediately
                && d_same.min(d_flip) <= tol * tol
                && (seg.ground_z - inp.ground_z).abs() <= 0.25;
            let merged = if direct_match {
                let (a, b) = if d_flip < d_same { (inp.p1, inp.p0) } else { (inp.p0, inp.p1) };
                Some((
                    [0.5 * (seg.p0[0] + a[0]), 0.5 * (seg.p0[1] + a[1])],
                    [0.5 * (seg.p1[0] + b[0]), 0.5 * (seg.p1[1] + b[1])],
                ))
            } else {
                collinear_merge(seg, inp.p0, inp.p1, inp.ground_z)
            };
            if let Some((np0, np1)) = merged {
                if seg.map_door {
                    if seg.is_open_at(inp.mono_s) {
                        seg.open_until_s = f64::NEG_INFINITY;
                        seg.mv.consec_bad = 0;
                        self.mark_dirty();
                    }
                    return;
                }
                let was_confirmed = seg.confirmed();
                let (old_p0, old_p1, old_gz) = (seg.p0, seg.p1, seg.ground_z);
                seg.source_mask |= inp.src;
                seg.door_hint |= inp.door_hint;
                if inp.confirmed_immediately {
                    seg.hits = seg.hits.max(CONFIRM_HITS);
                    seg.last_confirm_s = inp.mono_s;
                } else {
                    seg.z_min = seg.z_min.min(inp.z_min);
                    seg.z_max = seg.z_max.max(inp.z_max);
                    if inp.mono_s - seg.last_confirm_s >= MIN_CONFIRM_DT_S {
                        seg.hits = seg.hits.saturating_add(1);
                        seg.last_confirm_s = inp.mono_s;
                    }
                }
                if inp.mv_pose.is_some() {
                    seg.mv.pose = inp.mv_pose;
                }
                if seg.confirmed() {
                    seg.p0 = np0;
                    seg.p1 = np1;
                    seg.ground_z = inp.ground_z;
                    seg.expires_s = seg.expires_s.max(inp.mono_s + ttl);
                    // Gate revision bumps on real state/geometry change so stationary
                    // refreshes never defeat `TeleopAvoidPlanner`'s dead-end latch.
                    if !was_confirmed
                        || seg_shift(old_p0, old_p1, old_gz, np0, np1, inp.ground_z) > GEOM_UPDATE_EPS_M
                    {
                        self.mark_dirty();
                    }
                } else {
                    seg.expires_s = seg.expires_s.max(inp.mono_s + PENDING_TTL_S);
                }
                return;
            }
        }
        evict_min(&mut self.segments, MAX_SEGMENTS, |s| s.expires_s);
        let hits = if inp.confirmed_immediately { CONFIRM_HITS } else { 1 };
        let expires_s = inp.mono_s + if inp.confirmed_immediately { ttl } else { PENDING_TTL_S };
        self.segments.push(GlassSegment::new(&inp, hits, expires_s, false));
        if inp.confirmed_immediately {
            self.mark_dirty();
        }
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
    let (w, h) = (inst.get("mask_w")?.as_u64()? as usize, inst.get("mask_h")?.as_u64()? as usize);
    if w < 3 || h < 3 || w > 320 || h > 240 {
        return None;
    }
    let total = w * h;
    let mut data = vec![0u8; total];
    let (mut idx, mut val) = (0usize, 0u8);
    for run in inst.get("mask_rle")?.as_array()? {
        let end = (idx + run.as_u64()? as usize).min(total);
        if val != 0 {
            data[idx..end].fill(1);
        }
        idx = end;
        val ^= 1;
        if idx >= total {
            break;
        }
    }
    let (mut row_bounds, mut col_bounds) = (vec![(0usize, -1isize); h], vec![(0usize, -1isize); w]);
    for (y, row) in data.chunks_exact(w).enumerate() {
        for (x, _) in row.iter().enumerate().filter(|&(_, &px)| px != 0) {
            if row_bounds[y].1 < 0 { row_bounds[y].0 = x; }
            row_bounds[y].1 = x as isize;
            if col_bounds[x].1 < 0 { col_bounds[x].0 = y; }
            col_bounds[x].1 = y as isize;
        }
    }
    Some(RleMask { w, h, data, row_bounds, col_bounds })
}

fn obs_covers_uv(obs: &CameraObs, u: f64, v: f64, intr: &DepthIntrinsics, pad_px: f64) -> bool {
    if let Some(ref m) = obs.mask {
        let (sx, sy) = (m.w as f64 / intr.width.max(1) as f64, m.h as f64 / intr.height.max(1) as f64);
        let (cx, cy) = ((u * sx).floor() as isize, (v * sy).floor() as isize);
        let r = (pad_px * sx.max(sy) * 0.25).ceil().clamp(1.0, 2.0) as isize;
        (-r..=r).any(|dy| {
            let y = cy + dy;
            (0..m.h as isize).contains(&y)
                && (-r..=r).any(|dx| {
                    let x = cx + dx;
                    (0..m.w as isize).contains(&x) && m.get(x as usize, y as usize)
                })
        })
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

    let (mut clusters, mut start) = (Vec::new(), 0usize);
    while start < keyed.len() && clusters.len() < max_keep {
        let mut end = start + 1;
        while end < keyed.len() && keyed[end].0 - keyed[end - 1].0 <= 0.35 {
            end += 1;
        }
        let slice = &keyed[start..end];
        if slice.len() >= 3 && slice[slice.len() - 1].0 - slice[0].0 <= 0.45 {
            let (mut z_min, mut z_max, mut u_sum, mut r_sum) = (f64::INFINITY, f64::NEG_INFINITY, 0.0, 0.0);
            for &(r, p) in slice {
                z_min = z_min.min(p.wz as f64);
                z_max = z_max.max(p.wz as f64);
                u_sum += p.u as f64;
                r_sum += r;
            }
            if z_max - z_min >= min_dz {
                clusters.push(PillarCluster {
                    xy: [
                        median_f64(slice.iter().map(|p| p.1.wx as f64).collect()),
                        median_f64(slice.iter().map(|p| p.1.wy as f64).collect()),
                    ],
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

fn extract_interior_mullions(inner: &[ProjPt], u0: f64, u1: f64, cam_xy: [f64; 2]) -> Vec<PillarCluster> {
    const N_UBINS: usize = 16;
    let bw = (u1 - u0).max(1.0);
    let mut bins: Vec<Vec<ProjPt>> = vec![Vec::new(); N_UBINS];
    for &p in inner {
        let k = (((p.u as f64 - u0) / bw) * N_UBINS as f64).floor().clamp(0.0, (N_UBINS - 1) as f64) as usize;
        bins[k].push(p);
    }
    let mut med_r = [f64::INFINITY; N_UBINS];
    for (k, bin) in bins.iter().enumerate() {
        if !bin.is_empty() {
            med_r[k] = median_f64(bin.iter().map(|p| (p.wx as f64 - cam_xy[0]).hypot(p.wy as f64 - cam_xy[1])).collect());
        }
    }
    let mut out = Vec::new();
    for k in 1..(N_UBINS - 1) {
        if out.len() >= 4 {
            break;
        }
        let adj = med_r[k - 1].min(med_r[k + 1]);
        if adj.is_finite() {
            out.extend(cluster_depth_pillars(&bins[k], cam_xy, 0.35, false, 1).into_iter().filter(|c| c.range_m + 0.35 <= adj));
        }
    }
    out
}

fn intersect_ray_line(origin: [f64; 2], dir: [f64; 2], pt: [f64; 2], normal: [f64; 2]) -> Option<[f64; 2]> {
    let dn = dir[0] * normal[0] + dir[1] * normal[1];
    if (dn / dir[0].hypot(dir[1]).max(1e-6)).abs() < 0.20 {
        return None;
    }
    let t = ((pt[0] - origin[0]) * normal[0] + (pt[1] - origin[1]) * normal[1]) / dn;
    (0.35..=5.20).contains(&t).then_some([origin[0] + t * dir[0], origin[1] + t * dir[1]])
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
    let f1 = PlaneFrame2D::from_span(seg.p0, seg.p1)?;
    let f2 = PlaneFrame2D::from_span(p0, p1)?;
    if f1.span < 1e-4 || f2.span < 1e-4 || (f1.t[0] * f2.t[0] + f1.t[1] * f2.t[1]).abs() < 0.9659 {
        return None; // > 15 deg
    }
    if f1.signed_dist(p0).abs().max(f1.signed_dist(p1).abs()) > 0.18 {
        return None;
    }
    let (s0, s1) = (f1.along(p0), f1.along(p1));
    let (a, b) = (s0.min(s1), s0.max(s1));
    if (a - f1.span).max(-b) > 0.35 {
        return None;
    }
    let (lo, hi) = (0.0_f64.min(a), f1.span.max(b));
    (hi - lo <= 6.50).then_some((
        [seg.p0[0] + lo * f1.t[0], seg.p0[1] + lo * f1.t[1]],
        [seg.p0[0] + hi * f1.t[0], seg.p0[1] + hi * f1.t[1]],
    ))
}

fn trail_contradicts(
    trail: &VecDeque<([f64; 3], f64)>,
    p0: [f64; 2],
    p1: [f64; 2],
    ground_z: f64,
    mono_s: f64,
) -> bool {
    if trail.is_empty() {
        return false;
    }
    let q0 = [p0[0] + 0.08 * (p1[0] - p0[0]), p0[1] + 0.08 * (p1[1] - p0[1])];
    let q1 = [p0[0] + 0.92 * (p1[0] - p0[0]), p0[1] + 0.92 * (p1[1] - p0[1])];
    let clear_r2 = if dist2(p0, p1) <= 0.60 * 0.60 { 0.28 * 0.28 } else { 0.22 * 0.22 };
    let mut prev: Option<[f64; 3]> = None;
    for &(cur, ts) in trail {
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

fn evict_min<T>(v: &mut Vec<T>, cap: usize, key: impl Fn(&T) -> f64) {
    if v.len() >= cap {
        if let Some((idx, _)) = v.iter().enumerate().min_by(|a, b| key(a.1).total_cmp(&key(b.1))) {
            v.swap_remove(idx);
        }
    }
}

#[inline(always)]
fn az_bin(dx: f64, dy: f64) -> usize {
    let mut ang = dy.atan2(dx);
    if ang < 0.0 {
        ang += 2.0 * PI;
    }
    ((ang * (N_BINS as f64 / (2.0 * PI))) as usize).min(N_BINS - 1)
}

#[inline]
fn json_f64(v: &Value, key: &str) -> Option<f64> {
    v.get(key).and_then(Value::as_f64).filter(|x| x.is_finite())
}

fn median_f64(mut v: Vec<f64>) -> f64 {
    let mid = v.len() / 2;
    *v.select_nth_unstable_by(mid, f64::total_cmp).1
}

fn median_usize(mut v: Vec<usize>) -> usize {
    let mid = v.len() / 2;
    *v.select_nth_unstable(mid).1
}

fn seg_shift(p0: [f64; 2], p1: [f64; 2], gz: f64, np0: [f64; 2], np1: [f64; 2], ngz: f64) -> f64 {
    let same = dist2(p0, np0).max(dist2(p1, np1)).sqrt();
    let flip = dist2(p0, np1).max(dist2(p1, np0)).sqrt();
    same.min(flip).max((gz - ngz).abs())
}

fn segments_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    (cross2(a, b, c) * cross2(a, b, d) < 0.0) && (cross2(c, d, a) * cross2(c, d, b) < 0.0)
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
    (a + PI).rem_euclid(2.0 * PI) - PI
}

// Tibebu (Sensors 2021) rolling N=11 azimuthal range-variance discontinuity detector.
fn compute_tibebu_flags(bins: &[AzBin; N_BINS]) -> [bool; N_BINS] {
    let mut flags = [false; N_BINS];
    let half = (TIBEBU_WIN / 2) as isize;
    let valid_r = |bi: usize| (bins[bi].all_cnt > 0 && bins[bi].min_r.is_finite()).then_some(bins[bi].min_r);
    for i in 0..N_BINS {
        let (Some(ri), Some(rp)) = (valid_r(i), valid_r((i + N_BINS - 1) % N_BINS)) else {
            continue;
        };
        if (ri - rp).abs() < TIBEBU_JUMP_MIN {
            continue;
        }
        let (mut sum, mut sum2, mut cnt) = (0.0, 0.0, 0usize);
        for off in -half..=half {
            if let Some(r) = valid_r((i as isize + off).rem_euclid(N_BINS as isize) as usize) {
                sum += r;
                sum2 += r * r;
                cnt += 1;
            }
        }
        if cnt >= 4 {
            let mean = sum / cnt as f64;
            flags[i] = (sum2 / cnt as f64 - mean * mean).max(0.0).sqrt() > TIBEBU_STDV_MIN;
        }
    }
    flags
}

fn pca_line_2d(pts: &[[f64; 2]]) -> Option<(f64, f64, f64, f64, f64, f64)> {
    if pts.len() < 2 {
        return None;
    }
    let n = pts.len() as f64;
    let (mx, my) = (pts.iter().map(|p| p[0]).sum::<f64>() / n, pts.iter().map(|p| p[1]).sum::<f64>() / n);
    let (cxx, cxy, cyy) = pts.iter().fold((0.0, 0.0, 0.0), |(xx, xy, yy), p| {
        let (dx, dy) = (p[0] - mx, p[1] - my);
        (xx + dx * dx, xy + dx * dy, yy + dy * dy)
    });
    if cxx + cyy < 1e-6 {
        return None;
    }
    let (ty, tx) = (0.5 * (2.0 * cxy).atan2(cxx - cyy)).sin_cos();
    Some((mx, my, tx, ty, -ty, tx))
}

fn parse_xy(v: &Value) -> Option<[f64; 2]> {
    let arr = v.as_array()?;
    let (x, y) = (arr.first()?.as_f64()?, arr.get(1)?.as_f64()?);
    (x.is_finite() && y.is_finite()).then_some([x, y])
}

#[inline]
fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (a[0] - b[0], a[1] - b[1]);
    dx * dx + dy * dy
}

fn parse_intrinsics(
    wire: Option<&Value>,
    fallback: Option<DepthIntrinsics>,
    img_w: f64,
    img_h: f64,
) -> Option<DepthIntrinsics> {
    let mut intr = if let Some(obj) = wire {
        DepthIntrinsics {
            width: obj.get("width").and_then(Value::as_u64).unwrap_or(img_w as u64) as u32,
            height: obj.get("height").and_then(Value::as_u64).unwrap_or(img_h as u64) as u32,
            fx: json_f64(obj, "fx")?,
            fy: json_f64(obj, "fy")?,
            cx: json_f64(obj, "cx")?,
            cy: json_f64(obj, "cy")?,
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
        intr = intr.scaled_to(img_w.round() as u32, img_h.round() as u32);
    }
    Some(intr)
}

fn ray_occluded_by_plane(
    occluders: &[(usize, [f64; 2], [f64; 2], f64, f64)],
    skip_idx: usize,
    cam_pos: [f64; 3],
    target: [f64; 3],
) -> bool {
    let (rdx, rdy) = (target[0] - cam_pos[0], target[1] - cam_pos[1]);
    let ray_len = rdx.hypot(rdy);
    if ray_len < 0.20 {
        return false;
    }
    occluders.iter().any(|&(j, a, b, z_min, z_max)| {
        if j == skip_idx {
            return false;
        }
        let (sdx, sdy) = (b[0] - a[0], b[1] - a[1]);
        let denom = rdx * sdy - rdy * sdx;
        if denom.abs() < 1e-9 {
            return false;
        }
        let (qpx, qpy) = (a[0] - cam_pos[0], a[1] - cam_pos[1]);
        let (t_ray, u_seg) = ((qpx * sdy - qpy * sdx) / denom, (qpx * rdy - qpy * rdx) / denom);
        if !(0.05..0.99).contains(&t_ray) || !(0.0..=1.0).contains(&u_seg) || ray_len * (1.0 - t_ray) <= 0.15 {
            return false;
        }
        let z_hit = cam_pos[2] + t_ray * (target[2] - cam_pos[2]);
        z_hit >= z_min - 0.05 && z_hit <= z_max + 0.05
    })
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
        assert!(tracker.overlaps_active_xy(2.2, 0.0, 0.12, 0.30));
        assert!(!tracker.overlaps_active_xy(3.0, 0.0, 0.12, 0.30));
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
        tracker.record_segment_ex(SegmentInput {
            confirmed_immediately: true,
            ..SegmentInput::band([2.2, -0.7], [2.2, 0.7], 0.0, 21.0, SRC_SPEC)
        });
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
        tracker.record_segment_ex(SegmentInput {
            z_min: 1.35, z_max: 1.85, ..SegmentInput::band([2.2, -0.6], [2.2, 0.6], 0.0, 1.0, SRC_CAM)
        });
        tracker.record_segment_ex(SegmentInput {
            z_min: 1.35, z_max: 1.85, ..SegmentInput::band([2.2, 0.6], [2.2, -0.6], 0.0, 1.2, SRC_CAM)
        });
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
        tracker.record_segment_ex(SegmentInput {
            z_max: 1.50, ..SegmentInput::band([2.2, -0.6], [2.2, 0.6], 0.0, 1.0, SRC_CAM)
        });
        assert_eq!(tracker.confirmed_count(), 0);
        assert!(tracker.overlaps_active_xy(2.2, 0.0, 0.0, 0.30));

        // Frame 2 confirms; body-capped columns stay under 1.2 m door headers.
        tracker.record_segment_ex(SegmentInput {
            z_max: 1.50, door_hint: true, ..SegmentInput::band([2.2, -0.6], [2.2, 0.6], 0.0, 1.2, SRC_CAM)
        });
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
        tracker.record_segment_ex(SegmentInput {
            z_max: 1.50, door_hint: true, ..SegmentInput::band([4.0, -0.6], [4.0, 0.6], 0.0, 40.0, SRC_CAM)
        });
        tracker.record_segment_ex(SegmentInput {
            z_max: 1.50, door_hint: true, ..SegmentInput::band([4.0, -0.6], [4.0, 0.6], 0.0, 40.2, SRC_CAM)
        });
        let specs = tracker.confirmed_plane_specs();
        assert_eq!(specs.len(), 1);
        assert!(specs[0].4, "glass_door hint must propagate to confirmed_plane_specs");
    }
}
