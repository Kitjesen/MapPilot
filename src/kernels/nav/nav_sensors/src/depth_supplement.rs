//! Near-field 3D depth-camera blind-spot filter and temporal voxel confirmation.
//!
//! Covers LiDAR near-field blind zones exclusively for `navd` local 3D collision
//! avoidance (`ObstacleScene3D` / `SCAN` / final safety). Depth points never enter
//! `slamd`, `mapd`, `MotionLayer`, or LiDAR ray-clearing.

use std::collections::HashMap;
use std::f64::consts::FRAC_PI_2;
use std::hash::{BuildHasherDefault, Hasher};

use lingtu_zenoh_bus::generated::messages as msg;

use crate::transform::RigidTransform;

const MAX_DEPTH_VOXELS: usize = 4096;
const DEPTH_KEY_BIAS: i64 = 1 << 20;
const DEPTH_KEY_MASK: i64 = (1i64 << 21) - 1;
const DEPTH_COORD_LIMIT: f64 = (DEPTH_KEY_BIAS - 1) as f64;

#[inline(always)]
fn mix_u64(x: u64) -> u64 {
    let mut h = x ^ (x >> 32);
    h = h.wrapping_mul(0x517c_c1b7_2722_0a95);
    h ^ (h >> 29)
}

#[derive(Default)]
struct FastKeyHasher(u64);

impl Hasher for FastKeyHasher {
    #[inline(always)]
    fn finish(&self) -> u64 {
        self.0
    }

    #[inline(always)]
    fn write(&mut self, bytes: &[u8]) {
        let mut h = self.0;
        for &b in bytes {
            h = (h.rotate_left(5) ^ (b as u64)).wrapping_mul(0x517c_c1b7_2722_0a95);
        }
        self.0 = h ^ (h >> 29);
    }

    #[inline(always)]
    fn write_i64(&mut self, i: i64) {
        self.0 = mix_u64(i as u64);
    }

    #[inline(always)]
    fn write_u64(&mut self, i: u64) {
        self.0 = mix_u64(i);
    }
}

type FastI64Map<V> = HashMap<i64, V, BuildHasherDefault<FastKeyHasher>>;
type FastU64Map<V> = HashMap<u64, V, BuildHasherDefault<FastKeyHasher>>;

#[inline(always)]
fn fast_floor_i32(x: f64) -> i32 {
    let i = x as i32;
    i - i32::from(x < (i as f64))
}

#[inline(always)]
fn fast_floor_i32_bounded(x: f64) -> i32 {
    // SAFETY: caller verified `x.abs() < DEPTH_COORD_LIMIT` (finite and well inside `i32`).
    let i = unsafe { x.to_int_unchecked::<i32>() };
    i - i32::from(x < (i as f64))
}

#[inline(always)]
fn pack_voxel_key(ix: i32, iy: i32, iz: i32) -> i64 {
    (((ix as i64) + DEPTH_KEY_BIAS) << 42)
        | (((iy as i64) + DEPTH_KEY_BIAS) << 21)
        | ((iz as i64) + DEPTH_KEY_BIAS)
}

#[inline(always)]
fn unpack_voxel_key(k: i64) -> (i32, i32, i32) {
    let ix = ((k >> 42) - DEPTH_KEY_BIAS) as i32;
    let iy = (((k >> 21) & DEPTH_KEY_MASK) - DEPTH_KEY_BIAS) as i32;
    let iz = ((k & DEPTH_KEY_MASK) - DEPTH_KEY_BIAS) as i32;
    (ix, iy, iz)
}

#[derive(Clone, Copy)]
struct CountSlot {
    key: u32,
    gen: u16,
    count: u16,
}

/// Generation-stamped 8B-slot flat open-addressed frame voxel counter (`O(1)` per-frame clear).
/// Stores 30-bit relative voxel keys `(dx, dy, dz) in [0..1024)^3` anchored to the camera origin,
/// keeping 8192 slots inside 64 KiB (2x cache density vs 16B i64 slots).
struct FlatFrameCounts {
    slots: Vec<CountSlot>,
    touched: Vec<u32>,
    overflow: Vec<i64>,
    gen: u16,
    mask: usize,
    shift: u32,
}

impl FlatFrameCounts {
    fn with_capacity(cap_pow2: usize) -> Self {
        let cap = cap_pow2.next_power_of_two().max(1024);
        Self {
            slots: vec![CountSlot { key: 0, gen: 0, count: 0 }; cap],
            touched: Vec::with_capacity(cap / 2),
            overflow: Vec::new(),
            gen: 1,
            mask: cap - 1,
            shift: 32 - cap.trailing_zeros(),
        }
    }

    #[inline]
    fn clear(&mut self) {
        self.touched.clear();
        self.overflow.clear();
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            for s in &mut self.slots {
                s.gen = 0;
            }
            self.gen = 1;
        }
    }

    #[cold]
    #[inline(never)]
    fn grow(&mut self) {
        let new_cap = (self.slots.len() * 2).max(1024);
        let new_mask = new_cap - 1;
        let new_shift = 32 - new_cap.trailing_zeros();
        let g = self.gen;
        let mut new_slots = vec![CountSlot { key: 0, gen: 0, count: 0 }; new_cap];
        let mut new_touched = Vec::with_capacity(self.touched.len().max(256));
        for &old_idx in &self.touched {
            let old = self.slots[old_idx as usize];
            let mut idx = (old.key.wrapping_mul(0x9e37_79b1) >> new_shift) as usize;
            while new_slots[idx].gen == g {
                idx = (idx + 1) & new_mask;
            }
            new_slots[idx] = old;
            new_touched.push(idx as u32);
        }
        self.slots = new_slots;
        self.touched = new_touched;
        self.mask = new_mask;
        self.shift = new_shift;
    }

    #[inline(always)]
    fn inc_rel(&mut self, key: u32) {
        let g = self.gen;
        let idx = (key.wrapping_mul(0x9e37_79b1) >> self.shift) as usize;
        // SAFETY: `cap` is a power of two and `shift = 32 - log2(cap)`, so `idx < slots.len()`.
        let s = unsafe { self.slots.get_unchecked_mut(idx) };
        if s.gen == g && s.key == key {
            s.count = s.count.saturating_add(1);
            return;
        }
        self.inc_rel_slow(key, idx);
    }

    #[inline(never)]
    fn inc_rel_slow(&mut self, key: u32, mut idx: usize) {
        let mut g = self.gen;
        let mut mask = self.mask;
        loop {
            // SAFETY: `idx <= mask < self.slots.len()`.
            let s = unsafe { self.slots.get_unchecked_mut(idx) };
            if s.gen != g {
                if (self.touched.len() + 1) * 2 > self.slots.len() {
                    self.grow();
                    g = self.gen;
                    mask = self.mask;
                    idx = (key.wrapping_mul(0x9e37_79b1) >> self.shift) as usize;
                    continue;
                }
                let s = unsafe { self.slots.get_unchecked_mut(idx) };
                s.gen = g;
                s.key = key;
                s.count = 1;
                self.touched.push(idx as u32);
                return;
            }
            if s.key == key {
                s.count = s.count.saturating_add(1);
                return;
            }
            idx = (idx + 1) & mask;
        }
    }

    #[inline(always)]
    fn inc_xyz(&mut self, ix: i32, iy: i32, iz: i32, ox0: i32, oy0: i32, oz0: i32) {
        let ux = ix.wrapping_sub(ox0) as u32;
        let uy = iy.wrapping_sub(oy0) as u32;
        let uz = iz.wrapping_sub(oz0) as u32;
        if (ux | uy | uz) < 1024 {
            self.inc_rel((ux << 20) | (uy << 10) | uz);
        } else {
            self.overflow.push(pack_voxel_key(ix, iy, iz));
        }
    }
}

#[derive(Clone, Debug)]
pub struct DepthConfig {
    pub enabled: bool,
    /// Intrinsic ZYX `[x, y, z, roll, pitch, yaw]` mapping optical frame to body frame.
    pub camera_to_body: [f64; 6],
    pub extrinsic_set: bool,
    pub depth_scale: f64,
    pub min_range_m: f64,
    pub max_range_m: f64,
    pub max_hz: f64,
    pub pixel_stride: usize,
    pub min_frame_hits: u16,
    pub confirm_frames: u8,
    pub ttl_s: f64,
    pub shm_name: Option<String>,
    pub self_filter_half_length_m: f64,
    pub self_filter_half_width_m: f64,
}

impl Default for DepthConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            camera_to_body: [0.0, 0.0, 0.0, -FRAC_PI_2, 0.0, -FRAC_PI_2],
            extrinsic_set: false,
            depth_scale: 0.001,
            min_range_m: 0.30,
            max_range_m: 2.50,
            max_hz: 10.0,
            pixel_stride: 4,
            min_frame_hits: 2,
            confirm_frames: 2,
            ttl_s: 0.50,
            shm_name: None,
            self_filter_half_length_m: 0.28,
            self_filter_half_width_m: 0.20,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DepthIntrinsics {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale: f64,
}

impl DepthIntrinsics {
    pub fn from_camera_info(info: &msg::CameraInfo) -> Option<Self> {
        let intr = Self {
            width: info.width,
            height: info.height,
            fx: info.k[0],
            fy: info.k[4],
            cx: info.k[2],
            cy: info.k[5],
            depth_scale: if info.depth_scale.is_finite() && info.depth_scale > 0.0 {
                info.depth_scale
            } else {
                0.0
            },
        };
        intr.is_valid().then_some(intr)
    }

    pub fn is_valid(&self) -> bool {
        self.width >= 3
            && self.height >= 3
            && self.fx.is_finite()
            && self.fy.is_finite()
            && self.cx.is_finite()
            && self.cy.is_finite()
            && self.fx > 1.0
            && self.fy > 1.0
    }

    pub(crate) fn scaled_to(&self, w: u32, h: u32) -> Self {
        if (self.width == w && self.height == h) || w == 0 || h == 0 {
            return *self;
        }
        let sx = w as f64 / self.width.max(1) as f64;
        let sy = h as f64 / self.height.max(1) as f64;
        Self {
            width: w,
            height: h,
            fx: self.fx * sx,
            fy: self.fy * sy,
            cx: self.cx * sx,
            cy: self.cy * sy,
            depth_scale: self.depth_scale,
        }
    }
}

pub(crate) fn depth_encoding_bpp(enc: &str) -> Option<usize> {
    match enc {
        "16UC1" | "mono16" => Some(2),
        "32FC1" => Some(4),
        _ => None,
    }
}

#[derive(Clone, Debug)]
pub struct DepthFrame {
    pub stamp_s: f64,
    pub width: u32,
    pub height: u32,
    pub step: usize,
    pub encoding: String,
    pub data: Vec<u8>,
    pub source: &'static str,
    pub inline_intrinsics: Option<DepthIntrinsics>,
}

impl DepthFrame {
    pub fn from_image(img: &msg::Image) -> Option<Self> {
        if img.width < 3 || img.height < 3 || img.step == 0 || img.data.is_empty() {
            return None;
        }
        let stamp_s = (img.header.stamp.sec as f64) + (img.header.stamp.nanosec as f64) * 1e-9;
        Some(Self {
            stamp_s,
            width: img.width,
            height: img.height,
            step: img.step as usize,
            encoding: img.encoding.clone(),
            data: img.data.clone(),
            source: "zenoh",
            inline_intrinsics: None,
        })
    }
}

#[derive(Clone, Debug, Default)]
pub struct DepthStats {
    pub enabled: bool,
    pub source: &'static str,
    pub frames_rx: u64,
    pub frames_applied: u64,
    pub active_voxels: usize,
    pub confirmed_voxels: usize,
    pub last_mono_s: Option<f64>,
}

#[derive(Clone, Copy, Debug)]
struct VoxelState {
    streak: u8,
    last_seen_mono_s: f64,
    confirmed: bool,
}

#[derive(Clone, Copy)]
enum DepthEncoding {
    U16Le { scale: f64, min_raw: u16, max_raw: u16 },
    F32Le,
}

impl DepthEncoding {
    #[inline(always)]
    fn read_valid(
        self,
        data: &[u8],
        row: usize,
        row_up: usize,
        row_dn: usize,
        u: usize,
        min_r: f64,
        max_r: f64,
    ) -> Option<f64> {
        match self {
            Self::U16Le { scale, min_raw, max_raw } => {
                let off = u * 2;
                let raw = read_u16_le(data, row + off);
                if raw < min_raw || raw > max_raw {
                    return None;
                }
                let l = read_u16_le(data, row + off - 2);
                let r = read_u16_le(data, row + off + 2);
                let up = read_u16_le(data, row_up + off);
                let dn = read_u16_le(data, row_dn + off);
                if l == 0 || r == 0 || up == 0 || dn == 0 {
                    return None;
                }
                let d = (raw as f64) * scale;
                if d < min_r || d > max_r {
                    return None;
                }
                let max_diff = raw
                    .abs_diff(l)
                    .max(raw.abs_diff(r))
                    .max(raw.abs_diff(up))
                    .max(raw.abs_diff(dn));
                ((max_diff as f64) * scale <= 0.08_f64.max(0.06 * d)).then_some(d)
            }
            Self::F32Le => {
                let off = u * 4;
                let d = read_f32_le(data, row + off);
                if !d.is_finite() || d < min_r || d > max_r {
                    return None;
                }
                let lim = 0.08_f64.max(0.06 * d);
                let ok = |v: f64| v > 0.0 && (v - d).abs() <= lim;
                (ok(read_f32_le(data, row + off - 4))
                    && ok(read_f32_le(data, row + off + 4))
                    && ok(read_f32_le(data, row_up + off))
                    && ok(read_f32_le(data, row_dn + off)))
                    .then_some(d)
            }
        }
    }
}

/// Build a body-from-camera `RigidTransform` using intrinsic ZYX `Rz(yaw) * Ry(pitch) * Rx(roll)`.
pub fn transform_from_xyz_rpy(pose: [f64; 6]) -> RigidTransform {
    let [tx, ty, tz, roll, pitch, yaw] = pose;
    let (sr, cr) = (0.5 * roll).sin_cos();
    let (sp, cp) = (0.5 * pitch).sin_cos();
    let (sy, cy) = (0.5 * yaw).sin_cos();
    let qx = sr * cp * cy - cr * sp * sy;
    let qy = cr * sp * cy + sr * cp * sy;
    let qz = cr * cp * sy - sr * sp * cy;
    let qw = cr * cp * cy + sr * sp * sy;
    let norm = (qx * qx + qy * qy + qz * qz + qw * qw).sqrt().max(1e-12);
    RigidTransform {
        tx,
        ty,
        tz,
        qx: qx / norm,
        qy: qy / norm,
        qz: qz / norm,
        qw: qw / norm,
        stamp_s: 0.0,
    }
}

fn chassis_self_filtered(p_body: [f64; 3], half_length_m: f64, half_width_m: f64) -> bool {
    p_body[0].abs() <= half_length_m
        && p_body[1].abs() <= half_width_m
        && p_body[2] >= -0.40
        && p_body[2] <= 0.12
}

#[inline(always)]
fn read_u16_le(data: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([data[off], data[off + 1]])
}

#[inline(always)]
fn read_f32_le(data: &[u8], off: usize) -> f64 {
    f32::from_le_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]]) as f64
}

pub struct DepthSupplementFilter {
    cfg: DepthConfig,
    cam_to_body_r: [[f64; 3]; 3],
    cam_to_body_t: [f64; 3],
    self_filter_d_max: f64,
    voxel_size_m: f64,
    voxels: FastI64Map<VoxelState>,
    confirmed_points: Vec<[f64; 3]>,
    next_points_scratch: Vec<[f64; 3]>,
    keys_scratch: Vec<i64>,
    frame_counts: FlatFrameCounts,
    stats: DepthStats,
    last_source_stamp_s: Option<f64>,
}

impl DepthSupplementFilter {
    pub fn new(mut cfg: DepthConfig, voxel_size_m: f64) -> Self {
        let clamp_pos = |v: f64, lo: f64, hi: f64, def: f64| {
            if v.is_finite() && v > 0.0 { v.clamp(lo, hi) } else { def }
        };
        cfg.min_range_m = cfg.min_range_m.clamp(0.10, 2.0);
        cfg.max_range_m = cfg.max_range_m.clamp(cfg.min_range_m + 0.10, 5.0);
        cfg.max_hz = cfg.max_hz.clamp(1.0, 30.0);
        cfg.pixel_stride = cfg.pixel_stride.clamp(1, 16);
        cfg.min_frame_hits = cfg.min_frame_hits.max(1);
        cfg.confirm_frames = cfg.confirm_frames.clamp(1, 5);
        cfg.ttl_s = cfg.ttl_s.clamp(0.10, 2.0);
        cfg.self_filter_half_length_m = clamp_pos(cfg.self_filter_half_length_m, 0.10, 1.00, 0.28);
        cfg.self_filter_half_width_m = clamp_pos(cfg.self_filter_half_width_m, 0.10, 0.80, 0.20);
        let enabled = cfg.enabled;
        let cam_to_body = transform_from_xyz_rpy(cfg.camera_to_body);
        let t_cb = [cam_to_body.tx, cam_to_body.ty, cam_to_body.tz];
        // Upper bound on optical depth `d` for any point inside the chassis box:
        // `||p_body|| >= d - ||t_cb||`, so `d > ||t_cb|| + ||box_corner||` cannot self-hit.
        let t_norm = (t_cb[0] * t_cb[0] + t_cb[1] * t_cb[1] + t_cb[2] * t_cb[2]).sqrt();
        let box_rad = (cfg.self_filter_half_length_m * cfg.self_filter_half_length_m
            + cfg.self_filter_half_width_m * cfg.self_filter_half_width_m
            + 0.40 * 0.40)
            .sqrt();
        let self_filter_d_max = t_norm + box_rad + 1e-6;
        let res = if voxel_size_m.is_finite() { voxel_size_m.clamp(0.04, 0.20) } else { 0.05 };
        Self {
            cfg,
            cam_to_body_r: cam_to_body.rot_matrix(),
            cam_to_body_t: t_cb,
            self_filter_d_max,
            voxel_size_m: res,
            voxels: FastI64Map::with_capacity_and_hasher(512, Default::default()),
            confirmed_points: Vec::new(),
            next_points_scratch: Vec::new(),
            keys_scratch: Vec::new(),
            frame_counts: FlatFrameCounts::with_capacity(8192),
            stats: DepthStats {
                enabled,
                source: "none",
                ..DepthStats::default()
            },
            last_source_stamp_s: None,
        }
    }

    pub fn confirmed_points(&self) -> &[[f64; 3]] {
        &self.confirmed_points
    }

    pub fn stats(&self) -> &DepthStats {
        &self.stats
    }

    pub fn ingest_frame(
        &mut self,
        frame: &DepthFrame,
        intr: &DepthIntrinsics,
        map_body: &RigidTransform,
        _support_height_m: f64,
        mono_s: f64,
    ) -> bool {
        if !self.cfg.enabled {
            return false;
        }
        self.stats.frames_rx += 1;
        if !frame.source.is_empty() {
            self.stats.source = frame.source;
        }
        if !intr.is_valid() || !mono_s.is_finite() {
            return false;
        }
        if frame.stamp_s.is_finite() && frame.stamp_s > 0.0 {
            if let Some(prev_src) = self.last_source_stamp_s {
                if (frame.stamp_s - prev_src).abs() <= 1e-9 {
                    return false;
                }
            }
        }

        let eff_scale = if intr.depth_scale.is_finite() && intr.depth_scale > 0.0 {
            intr.depth_scale
        } else {
            self.cfg.depth_scale
        };
        let (min_r, max_r) = (self.cfg.min_range_m, self.cfg.max_range_m);
        let Some(bpp) = depth_encoding_bpp(&frame.encoding) else {
            return false;
        };
        let enc = if bpp == 2 {
            if !eff_scale.is_finite() || eff_scale <= 0.0 {
                return false;
            }
            let mut min_raw = (min_r / eff_scale).floor().clamp(1.0, u16::MAX as f64) as u16;
            while min_raw < u16::MAX && (min_raw as f64) * eff_scale < min_r {
                min_raw += 1;
            }
            let mut max_raw = (max_r / eff_scale).ceil().clamp(0.0, u16::MAX as f64) as u16;
            while max_raw > 0 && (max_raw as f64) * eff_scale > max_r {
                max_raw -= 1;
            }
            DepthEncoding::U16Le {
                scale: eff_scale,
                min_raw,
                max_raw,
            }
        } else {
            DepthEncoding::F32Le
        };

        let (w, h) = (frame.width as usize, frame.height as usize);
        if w < 3
            || h < 3
            || w.checked_mul(bpp).is_none_or(|min_row| frame.step < min_row)
            || frame.step.checked_mul(h).is_none_or(|min_b| frame.data.len() < min_b)
        {
            return false;
        }

        let intr = intr.scaled_to(frame.width, frame.height);
        let (inv_fx, inv_fy, cx, cy) = (1.0 / intr.fx, 1.0 / intr.fy, intr.cx, intr.cy);
        let stride = self.cfg.pixel_stride;
        let inv_res = 1.0 / self.voxel_size_m;

        let r_cb = self.cam_to_body_r;
        let t_cb = self.cam_to_body_t;
        let self_hl = self.cfg.self_filter_half_length_m;
        let self_hw = self.cfg.self_filter_half_width_m;
        let self_d_max = self.self_filter_d_max;
        let r_mb = map_body.rot_matrix();
        let t_mb = [map_body.tx, map_body.ty, map_body.tz];

        // Pre-compose camera->map affine transform scaled by `inv_res` so pixels beyond
        // `self_d_max` unproject directly into voxel coordinates in 6 FMA ops.
        let mut r_mc = [[0.0f64; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                r_mc[i][j] = (r_mb[i][0] * r_cb[0][j]
                    + r_mb[i][1] * r_cb[1][j]
                    + r_mb[i][2] * r_cb[2][j])
                    * inv_res;
            }
        }
        let t_ms = [
            (t_mb[0] + r_mb[0][0] * t_cb[0] + r_mb[0][1] * t_cb[1] + r_mb[0][2] * t_cb[2]) * inv_res,
            (t_mb[1] + r_mb[1][0] * t_cb[0] + r_mb[1][1] * t_cb[1] + r_mb[1][2] * t_cb[2]) * inv_res,
            (t_mb[2] + r_mb[2][0] * t_cb[0] + r_mb[2][1] * t_cb[1] + r_mb[2][2] * t_cb[2]) * inv_res,
        ];
        let mx_u = [r_mc[0][0] * inv_fx, r_mc[1][0] * inv_fx, r_mc[2][0] * inv_fx];
        let bx_u = [r_cb[0][0] * inv_fx, r_cb[1][0] * inv_fx, r_cb[2][0] * inv_fx];

        let counts = &mut self.frame_counts;
        counts.clear();
        let data = frame.data.as_slice();
        let step = frame.step;
        let row_bytes = w * bpp;

        // Check once per frame whether every pixel inside `max_r` is guaranteed inside
        // `DEPTH_COORD_LIMIT` and within the +-511 voxel local cube around camera origin.
        let ox0 = fast_floor_i32(t_ms[0].clamp(-DEPTH_COORD_LIMIT, DEPTH_COORD_LIMIT)) - 512;
        let oy0 = fast_floor_i32(t_ms[1].clamp(-DEPTH_COORD_LIMIT, DEPTH_COORD_LIMIT)) - 512;
        let oz0 = fast_floor_i32(t_ms[2].clamp(-DEPTH_COORD_LIMIT, DEPTH_COORD_LIMIT)) - 512;
        let max_xn = cx.max((w as f64) - cx) * inv_fx;
        let max_yn = cy.max((h as f64) - cy) * inv_fy;
        let mut all_in_limit = true;
        let mut all_in_local = true;
        for k in 0..3 {
            let span = max_r
                * (r_mc[k][0].abs() * max_xn
                    + r_mc[k][1].abs() * max_yn
                    + r_mc[k][2].abs());
            if !(t_ms[k].abs() + span < DEPTH_COORD_LIMIT) {
                all_in_limit = false;
            }
            if !(span < 500.0) {
                all_in_local = false;
            }
        }
        let fast_local = all_in_limit && all_in_local;

        match enc {
            DepthEncoding::U16Le { scale, min_raw, max_raw } => {
                if min_raw <= max_raw && (min_raw as f64) * scale >= min_r {
                    let raw_span = max_raw - min_raw;
                    let safe_jump_raw =
                        ((0.08 / scale).floor() - 1.0).clamp(0.0, u16::MAX as f64) as u16;
                    let self_d_max_raw =
                        (self_d_max / scale).ceil().clamp(0.0, u16::MAX as f64) as u16;
                    for v in (1..h - 1).step_by(stride) {
                        let yn = (v as f64 - cy) * inv_fy;
                        let m_row = [
                            r_mc[0][1] * yn + r_mc[0][2] - cx * mx_u[0],
                            r_mc[1][1] * yn + r_mc[1][2] - cx * mx_u[1],
                            r_mc[2][1] * yn + r_mc[2][2] - cx * mx_u[2],
                        ];
                        let b_row = [
                            r_cb[0][1] * yn + r_cb[0][2] - cx * bx_u[0],
                            r_cb[1][1] * yn + r_cb[1][2] - cx * bx_u[1],
                            r_cb[2][1] * yn + r_cb[2][2] - cx * bx_u[2],
                        ];
                        let row = v * step;
                        let cur_s = &data[row..row + row_bytes];
                        let up_s = &data[row - step..row - step + row_bytes];
                        let dn_s = &data[row + step..row + step + row_bytes];
                        let cur_p = cur_s.as_ptr();
                        let up_p = up_s.as_ptr();
                        let dn_p = dn_s.as_ptr();

                        if stride == 1 {
                            // SAFETY: `w >= 3` and `cur_s.len() == w * 2`, so bytes `0..4` are in bounds.
                            let mut l = unsafe { u16::from_le_bytes([*cur_p, *cur_p.add(1)]) };
                            let mut raw = unsafe { u16::from_le_bytes([*cur_p.add(2), *cur_p.add(3)]) };
                            let mut u = 1usize;
                            while u < w - 1 {
                                let off = u * 2;
                                // SAFETY: `1 <= u < w - 1` so `off + 3 < row_bytes`.
                                let r = unsafe { u16::from_le_bytes([*cur_p.add(off + 2), *cur_p.add(off + 3)]) };
                                if raw.wrapping_sub(min_raw) <= raw_span && l != 0 && r != 0 {
                                    let (up, dn) = unsafe {
                                        (
                                            u16::from_le_bytes([*up_p.add(off), *up_p.add(off + 1)]),
                                            u16::from_le_bytes([*dn_p.add(off), *dn_p.add(off + 1)]),
                                        )
                                    };
                                    if up != 0 && dn != 0 {
                                        let max_diff = raw
                                            .abs_diff(l)
                                            .max(raw.abs_diff(r))
                                            .max(raw.abs_diff(up))
                                            .max(raw.abs_diff(dn));
                                        let lo_lim = safe_jump_raw.max(((raw as u32 * 3932) >> 16) as u16);
                                        let d = (raw as f64) * scale;
                                        if max_diff <= lo_lim
                                            || (max_diff as f64) * scale <= 0.08_f64.max(0.06 * d)
                                        {
                                            let uf = u as f64;
                                            let self_hit = raw <= self_d_max_raw && d <= self_d_max && {
                                                let pb = [
                                                    t_cb[0] + d * (bx_u[0] * uf + b_row[0]),
                                                    t_cb[1] + d * (bx_u[1] * uf + b_row[1]),
                                                    t_cb[2] + d * (bx_u[2] * uf + b_row[2]),
                                                ];
                                                chassis_self_filtered(pb, self_hl, self_hw)
                                            };
                                            if !self_hit {
                                                let pm0 = t_ms[0] + d * (mx_u[0] * uf + m_row[0]);
                                                let pm1 = t_ms[1] + d * (mx_u[1] * uf + m_row[1]);
                                                let pm2 = t_ms[2] + d * (mx_u[2] * uf + m_row[2]);
                                                if fast_local {
                                                    let ux = (fast_floor_i32_bounded(pm0) - ox0) as u32;
                                                    let uy = (fast_floor_i32_bounded(pm1) - oy0) as u32;
                                                    let uz = (fast_floor_i32_bounded(pm2) - oz0) as u32;
                                                    counts.inc_rel((ux << 20) | (uy << 10) | uz);
                                                } else if pm0.abs() < DEPTH_COORD_LIMIT
                                                    && pm1.abs() < DEPTH_COORD_LIMIT
                                                    && pm2.abs() < DEPTH_COORD_LIMIT
                                                {
                                                    counts.inc_xyz(
                                                        fast_floor_i32_bounded(pm0),
                                                        fast_floor_i32_bounded(pm1),
                                                        fast_floor_i32_bounded(pm2),
                                                        ox0,
                                                        oy0,
                                                        oz0,
                                                    );
                                                }
                                            }
                                        }
                                    }
                                }
                                l = raw;
                                raw = r;
                                u += 1;
                            }
                        } else {
                            let mut u = 1usize;
                            while u < w - 1 {
                                let off = u * 2;
                                // SAFETY: `1 <= u < w - 1` so `off - 2 >= 0` and `off + 3 < row_bytes`.
                                let cp = unsafe { cur_p.add(off) };
                                let raw = unsafe { u16::from_le_bytes([*cp, *cp.add(1)]) };
                                if raw.wrapping_sub(min_raw) <= raw_span {
                                    let (l, r) = unsafe {
                                        (
                                            u16::from_le_bytes([*cp.sub(2), *cp.sub(1)]),
                                            u16::from_le_bytes([*cp.add(2), *cp.add(3)]),
                                        )
                                    };
                                    if l != 0 && r != 0 {
                                        let (up, dn) = unsafe {
                                            (
                                                u16::from_le_bytes([*up_p.add(off), *up_p.add(off + 1)]),
                                                u16::from_le_bytes([*dn_p.add(off), *dn_p.add(off + 1)]),
                                            )
                                        };
                                        if up != 0 && dn != 0 {
                                            let max_diff = raw
                                                .abs_diff(l)
                                                .max(raw.abs_diff(r))
                                                .max(raw.abs_diff(up))
                                                .max(raw.abs_diff(dn));
                                            let lo_lim = safe_jump_raw.max(((raw as u32 * 3932) >> 16) as u16);
                                            let d = (raw as f64) * scale;
                                            if max_diff <= lo_lim
                                                || (max_diff as f64) * scale <= 0.08_f64.max(0.06 * d)
                                            {
                                                let uf = u as f64;
                                                let self_hit = raw <= self_d_max_raw && d <= self_d_max && {
                                                    let pb = [
                                                        t_cb[0] + d * (bx_u[0] * uf + b_row[0]),
                                                        t_cb[1] + d * (bx_u[1] * uf + b_row[1]),
                                                        t_cb[2] + d * (bx_u[2] * uf + b_row[2]),
                                                    ];
                                                    chassis_self_filtered(pb, self_hl, self_hw)
                                                };
                                                if !self_hit {
                                                    let pm0 = t_ms[0] + d * (mx_u[0] * uf + m_row[0]);
                                                    let pm1 = t_ms[1] + d * (mx_u[1] * uf + m_row[1]);
                                                    let pm2 = t_ms[2] + d * (mx_u[2] * uf + m_row[2]);
                                                    if fast_local {
                                                        let ux = (fast_floor_i32_bounded(pm0) - ox0) as u32;
                                                        let uy = (fast_floor_i32_bounded(pm1) - oy0) as u32;
                                                        let uz = (fast_floor_i32_bounded(pm2) - oz0) as u32;
                                                        counts.inc_rel((ux << 20) | (uy << 10) | uz);
                                                    } else if pm0.abs() < DEPTH_COORD_LIMIT
                                                        && pm1.abs() < DEPTH_COORD_LIMIT
                                                        && pm2.abs() < DEPTH_COORD_LIMIT
                                                    {
                                                        counts.inc_xyz(
                                                            fast_floor_i32_bounded(pm0),
                                                            fast_floor_i32_bounded(pm1),
                                                            fast_floor_i32_bounded(pm2),
                                                            ox0,
                                                            oy0,
                                                            oz0,
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                                u += stride;
                            }
                        }
                    }
                }
            }
            DepthEncoding::F32Le => {
                for v in (1..h - 1).step_by(stride) {
                    let yn = (v as f64 - cy) * inv_fy;
                    let m_row = [
                        r_mc[0][1] * yn + r_mc[0][2] - cx * mx_u[0],
                        r_mc[1][1] * yn + r_mc[1][2] - cx * mx_u[1],
                        r_mc[2][1] * yn + r_mc[2][2] - cx * mx_u[2],
                    ];
                    let b_row = [
                        r_cb[0][1] * yn + r_cb[0][2] - cx * bx_u[0],
                        r_cb[1][1] * yn + r_cb[1][2] - cx * bx_u[1],
                        r_cb[2][1] * yn + r_cb[2][2] - cx * bx_u[2],
                    ];
                    let row = v * step;
                    let row_up = row - step;
                    let row_dn = row + step;
                    for u in (1..w - 1).step_by(stride) {
                        let Some(d) = enc.read_valid(data, row, row_up, row_dn, u, min_r, max_r)
                        else {
                            continue;
                        };
                        let uf = u as f64;
                        if d <= self_d_max {
                            let pb = [
                                t_cb[0] + d * (bx_u[0] * uf + b_row[0]),
                                t_cb[1] + d * (bx_u[1] * uf + b_row[1]),
                                t_cb[2] + d * (bx_u[2] * uf + b_row[2]),
                            ];
                            if chassis_self_filtered(pb, self_hl, self_hw) {
                                continue;
                            }
                        }
                        let pm0 = t_ms[0] + d * (mx_u[0] * uf + m_row[0]);
                        let pm1 = t_ms[1] + d * (mx_u[1] * uf + m_row[1]);
                        let pm2 = t_ms[2] + d * (mx_u[2] * uf + m_row[2]);
                        if !(all_in_limit
                            || (pm0.abs() < DEPTH_COORD_LIMIT
                                && pm1.abs() < DEPTH_COORD_LIMIT
                                && pm2.abs() < DEPTH_COORD_LIMIT))
                        {
                            continue;
                        }
                        counts.inc_xyz(
                            fast_floor_i32_bounded(pm0),
                            fast_floor_i32_bounded(pm1),
                            fast_floor_i32_bounded(pm2),
                            ox0,
                            oy0,
                            oz0,
                        );
                    }
                }
            }
        }

        let ttl_s = self.cfg.ttl_s;
        let confirm = self.cfg.confirm_frames;
        let min_hits = self.cfg.min_frame_hits;
        let mut confirmed_changed = false;

        for &slot_idx in &self.frame_counts.touched {
            let slot = self.frame_counts.slots[slot_idx as usize];
            if slot.count < min_hits {
                continue;
            }
            let ix = ox0 + ((slot.key >> 20) as i32);
            let iy = oy0 + (((slot.key >> 10) & 0x3ff) as i32);
            let iz = oz0 + ((slot.key & 0x3ff) as i32);
            let key = pack_voxel_key(ix, iy, iz);
            let entry = self.voxels.entry(key).or_insert(VoxelState {
                streak: 0,
                last_seen_mono_s: mono_s,
                confirmed: false,
            });
            let was_confirmed = entry.confirmed;
            // Reset expired entries before advancing streak so TTL semantics match a pre-pass retain.
            if mono_s < entry.last_seen_mono_s || (mono_s - entry.last_seen_mono_s) > ttl_s {
                entry.streak = 0;
                entry.confirmed = false;
            }
            entry.streak = entry.streak.saturating_add(1).min(confirm);
            entry.last_seen_mono_s = mono_s;
            entry.confirmed = entry.streak >= confirm;
            confirmed_changed |= entry.confirmed != was_confirmed;
        }
        if !self.frame_counts.overflow.is_empty() {
            let mut ov = FastI64Map::<u16>::default();
            for &k in &self.frame_counts.overflow {
                let c = ov.entry(k).or_insert(0);
                *c = c.saturating_add(1);
            }
            for (key, cnt) in ov {
                if cnt < min_hits {
                    continue;
                }
                let entry = self.voxels.entry(key).or_insert(VoxelState {
                    streak: 0,
                    last_seen_mono_s: mono_s,
                    confirmed: false,
                });
                let was_confirmed = entry.confirmed;
                if mono_s < entry.last_seen_mono_s || (mono_s - entry.last_seen_mono_s) > ttl_s {
                    entry.streak = 0;
                    entry.confirmed = false;
                }
                entry.streak = entry.streak.saturating_add(1).min(confirm);
                entry.last_seen_mono_s = mono_s;
                entry.confirmed = entry.streak >= confirm;
                confirmed_changed |= entry.confirmed != was_confirmed;
            }
        }
        // Single fused pass drops both TTL-expired voxels and unconfirmed misses from this frame.
        self.voxels.retain(|_, v| {
            let keep = mono_s >= v.last_seen_mono_s
                && (mono_s - v.last_seen_mono_s) <= ttl_s
                && (v.confirmed || v.last_seen_mono_s >= mono_s);
            if !keep && v.confirmed {
                confirmed_changed = true;
            }
            keep
        });

        if self.voxels.len() > MAX_DEPTH_VOXELS {
            let mut by_age: Vec<(i64, f64)> = self
                .voxels
                .iter()
                .map(|(&k, v)| (k, v.last_seen_mono_s))
                .collect();
            by_age.sort_by(|a, b| a.1.total_cmp(&b.1));
            let drop_n = self.voxels.len() - MAX_DEPTH_VOXELS;
            for (k, _) in by_age.into_iter().take(drop_n) {
                if let Some(removed) = self.voxels.remove(&k) {
                    confirmed_changed |= removed.confirmed;
                }
            }
        }

        if frame.stamp_s.is_finite() && frame.stamp_s > 0.0 {
            self.last_source_stamp_s = Some(frame.stamp_s);
        }
        self.stats.frames_applied += 1;
        self.stats.last_mono_s = Some(mono_s);
        if !confirmed_changed {
            self.stats.active_voxels = self.voxels.len();
            return false;
        }
        self.rebuild_confirmed()
    }

    pub fn prune(&mut self, mono_s: f64) -> bool {
        if self.voxels.is_empty() || !mono_s.is_finite() {
            return false;
        }
        let ttl_s = self.cfg.ttl_s;
        let prev_len = self.voxels.len();
        self.voxels
            .retain(|_, v| mono_s >= v.last_seen_mono_s && (mono_s - v.last_seen_mono_s) <= ttl_s);
        if self.voxels.len() == prev_len {
            return false;
        }
        self.rebuild_confirmed()
    }

    pub fn clear(&mut self) {
        self.voxels.clear();
        self.confirmed_points.clear();
        self.frame_counts.clear();
        self.last_source_stamp_s = None;
        self.stats.active_voxels = 0;
        self.stats.confirmed_voxels = 0;
        self.stats.last_mono_s = None;
    }

    pub fn live_obstacle_columns(
        &self,
        ground_z: f64,
        body_height_m: f64,
        col_res_m: f64,
    ) -> Vec<[f64; 4]> {
        self.live_obstacle_columns_filtered(ground_z, body_height_m, col_res_m, |_| true)
    }

    pub fn live_obstacle_columns_filtered(
        &self,
        ground_z: f64,
        body_height_m: f64,
        col_res_m: f64,
        mut keep_point: impl FnMut([f64; 3]) -> bool,
    ) -> Vec<[f64; 4]> {
        if self.confirmed_points.is_empty()
            || !ground_z.is_finite()
            || !body_height_m.is_finite()
            || body_height_m <= 0.0
            || !col_res_m.is_finite()
            || col_res_m <= 0.0
        {
            return Vec::new();
        }
        let z_lo = ground_z + 0.22;
        let z_hi = ground_z + body_height_m;
        if z_lo > z_hi {
            return Vec::new();
        }
        let mut cols: FastU64Map<(u32, f64, f64)> =
            FastU64Map::with_capacity_and_hasher(64, Default::default());
        let inv_col = 1.0 / col_res_m;
        for &p in &self.confirmed_points {
            if p[2] < z_lo || p[2] > z_hi || !keep_point(p) {
                continue;
            }
            let gx = fast_floor_i32(p[0] * inv_col);
            let gy = fast_floor_i32(p[1] * inv_col);
            let k = ((gx as u32 as u64) << 32) | (gy as u32 as u64);
            cols.entry(k)
                .and_modify(|e| {
                    e.0 += 1;
                    e.1 = e.1.min(p[2]);
                    e.2 = e.2.max(p[2]);
                })
                .or_insert((1, p[2], p[2]));
        }
        cols.into_iter()
            .filter_map(|(k, (cnt, min_z, max_z))| {
                let gx = (k >> 32) as u32 as i32;
                let gy = (k as u32) as i32;
                (cnt >= 2).then_some([
                    ((gx as f64) + 0.5) * col_res_m,
                    ((gy as f64) + 0.5) * col_res_m,
                    min_z,
                    max_z,
                ])
            })
            .collect()
    }

    fn rebuild_confirmed(&mut self) -> bool {
        self.keys_scratch.clear();
        self.keys_scratch.extend(
            self.voxels
                .iter()
                .filter_map(|(&k, v)| v.confirmed.then_some(k)),
        );
        self.keys_scratch.sort_unstable();
        let res = self.voxel_size_m;
        self.next_points_scratch.clear();
        self.next_points_scratch.reserve(self.keys_scratch.len());
        for &k in &self.keys_scratch {
            let (ix, iy, iz) = unpack_voxel_key(k);
            self.next_points_scratch.push([
                (ix as f64 + 0.5) * res,
                (iy as f64 + 0.5) * res,
                (iz as f64 + 0.5) * res,
            ]);
        }
        let changed = self.next_points_scratch != self.confirmed_points;
        std::mem::swap(&mut self.confirmed_points, &mut self.next_points_scratch);
        self.stats.active_voxels = self.voxels.len();
        self.stats.confirmed_voxels = self.confirmed_points.len();
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_intr(w: u32, h: u32, fx: f64, fy: f64) -> DepthIntrinsics {
        DepthIntrinsics {
            width: w,
            height: h,
            fx,
            fy,
            cx: (w as f64) * 0.5,
            cy: (h as f64) * 0.5,
            depth_scale: 0.001,
        }
    }

    fn make_u16_frame(w: u32, h: u32, depths_m: &[f64], stamp_s: f64) -> DepthFrame {
        let mut data = Vec::with_capacity((w * h * 2) as usize);
        for &d in depths_m {
            let raw = if d.is_finite() && d > 0.0 {
                (d * 1000.0).round().clamp(0.0, u16::MAX as f64) as u16
            } else {
                0u16
            };
            data.extend_from_slice(&raw.to_le_bytes());
        }
        DepthFrame {
            stamp_s,
            width: w,
            height: h,
            step: (w * 2) as usize,
            encoding: "16UC1".to_owned(),
            data,
            source: "unit_test",
            inline_intrinsics: None,
        }
    }

    // Isolated depth outliers and steep silhouettes fail the 4-neighbor jump check and never confirm.
    #[test]
    fn depth_drops_flying_pixels() {
        let cfg = DepthConfig {
            enabled: true,
            camera_to_body: [0.42, 0.0, 0.11, -FRAC_PI_2, 0.0, -FRAC_PI_2],
            extrinsic_set: true,
            pixel_stride: 1,
            min_frame_hits: 1,
            confirm_frames: 2,
            max_hz: 30.0,
            ..DepthConfig::default()
        };
        let mut filter = DepthSupplementFilter::new(cfg, 0.05);
        let intr = make_intr(24, 24, 60.0, 60.0);
        let pose = RigidTransform {
            tx: 0.0,
            ty: 0.0,
            tz: 0.45,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 0.0,
        };

        let mut depths = vec![0.0; 24 * 24];
        // Isolated pixel amidst zeros + single close pixel surrounded by far background.
        depths[12 * 24 + 12] = 0.85;
        for dv in -1isize..=1 {
            for du in -1isize..=1 {
                depths[((6 + dv) as usize) * 24 + ((6 + du) as usize)] = 2.20;
            }
        }
        depths[6 * 24 + 6] = 0.70;
        let frame = make_u16_frame(24, 24, &depths, 100.0);

        for i in 0..3 {
            let changed = filter.ingest_frame(&frame, &intr, &pose, 0.45, 10.0 + i as f64 * 0.1);
            assert!(!changed);
        }
        assert!(filter.confirmed_points().is_empty());
        assert_eq!(filter.stats().confirmed_voxels, 0);
        assert_eq!(filter.stats().frames_rx, 3);
    }

    // Thunder v4 optical-to-body extrinsics project a low near-field box in the LiDAR blind cone
    // to expected world coordinates and estimate flat-ground pitch/delta-z telemetry.
    #[test]
    fn depth_thunder_blind_cone() {
        let pose6 = [0.423359, -0.000496, 0.113707, -1.919862, 0.0, -FRAC_PI_2];
        let cam_to_body = transform_from_xyz_rpy(pose6);
        let cfg = DepthConfig {
            enabled: true,
            camera_to_body: pose6,
            extrinsic_set: true,
            pixel_stride: 2,
            min_frame_hits: 1,
            confirm_frames: 2,
            max_hz: 30.0,
            ..DepthConfig::default()
        };
        let mut filter = DepthSupplementFilter::new(cfg, 0.05);
        let w = 160u32;
        let h = 120u32;
        let intr = make_intr(w, h, 120.0, 120.0);
        let support_h = 0.35;
        let map_body = RigidTransform {
            tx: 1.0,
            ty: 0.0,
            tz: support_h,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 0.0,
        };

        // Ray-cast a flat floor (z_body = -support_h) plus a low obstacle face at x_body = 0.78 m.
        let orig = [cam_to_body.tx, cam_to_body.ty, cam_to_body.tz];
        let r_origin = RigidTransform { tx: 0.0, ty: 0.0, tz: 0.0, ..cam_to_body };
        let mut depths = vec![0.0; (w * h) as usize];
        for v in 0..h as usize {
            for u in 0..w as usize {
                let dir_opt = [
                    (u as f64 - intr.cx) / intr.fx,
                    (v as f64 - intr.cy) / intr.fy,
                    1.0,
                ];
                let dir_b = r_origin.transform_point(dir_opt);
                let mut best_d = f64::INFINITY;
                if dir_b[2] < -1e-4 {
                    let t = (-support_h - orig[2]) / dir_b[2];
                    if t >= 0.35 && t <= 2.40 {
                        let xb = orig[0] + t * dir_b[0];
                        let yb = orig[1] + t * dir_b[1];
                        if (0.65..=1.95).contains(&xb) && yb.abs() <= 0.38 {
                            best_d = best_d.min(t);
                        }
                    }
                }
                if dir_b[0] > 1e-4 {
                    let t = (0.78 - orig[0]) / dir_b[0];
                    if t >= 0.30 && t <= 2.00 {
                        let yb = orig[1] + t * dir_b[1];
                        let zb = orig[2] + t * dir_b[2];
                        if yb.abs() <= 0.16 && (-0.20..=0.05).contains(&zb) {
                            best_d = best_d.min(t);
                        }
                    }
                }
                if best_d.is_finite() {
                    depths[v * (w as usize) + u] = best_d;
                }
            }
        }
        let mut frame = make_u16_frame(w, h, &depths, 100.0);

        assert!(!filter.ingest_frame(&frame, &intr, &map_body, support_h, 10.0));
        assert_eq!(filter.stats().confirmed_voxels, 0);
        frame.stamp_s = 100.15;
        assert!(filter.ingest_frame(&frame, &intr, &map_body, support_h, 10.15));

        let box_hits: Vec<[f64; 3]> = filter
            .confirmed_points()
            .iter()
            .copied()
            .filter(|p| (1.70..=1.86).contains(&p[0]) && p[2] >= 0.12 && p[2] <= 0.42)
            .collect();
        assert!(
            !box_hits.is_empty(),
            "expected confirmed voxels on blind-cone box at x~1.78, got {:?}",
            filter.confirmed_points()
        );
    }

    #[test]
    fn duplicate_source_stamp_ignored() {
        let pose6 = [0.423359, -0.000496, 0.113707, -1.919862, 0.0, -FRAC_PI_2];
        let cfg = DepthConfig {
            enabled: true,
            camera_to_body: pose6,
            extrinsic_set: true,
            pixel_stride: 2,
            min_frame_hits: 1,
            confirm_frames: 2,
            max_hz: 30.0,
            ..DepthConfig::default()
        };
        let mut filter = DepthSupplementFilter::new(cfg, 0.05);
        let intr = make_intr(32, 24, 30.0, 30.0);
        let pose = RigidTransform {
            tx: 0.0,
            ty: 0.0,
            tz: 0.39,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 0.0,
        };
        let depths = vec![0.8; 32 * 24];
        let frame_a = make_u16_frame(32, 24, &depths, 100.0);
        let frame_dup = make_u16_frame(32, 24, &depths, 100.0);
        let frame_b = make_u16_frame(32, 24, &depths, 100.15);

        assert!(!filter.ingest_frame(&frame_a, &intr, &pose, 0.39, 10.0));
        assert_eq!(filter.stats().frames_applied, 1);

        // Even past min_period_s, identical stamp_s must not count toward 2-frame confirmation.
        assert!(!filter.ingest_frame(&frame_dup, &intr, &pose, 0.39, 10.2));
        assert_eq!(filter.stats().frames_applied, 1);
        assert_eq!(filter.stats().confirmed_voxels, 0);

        assert!(filter.ingest_frame(&frame_b, &intr, &pose, 0.39, 10.35));
        assert_eq!(filter.stats().frames_applied, 2);
        assert!(filter.stats().confirmed_voxels > 0);
    }

    // Configured half-extents filter Thunder V4 front legs while default Go2 extents keep them outside.
    #[test]
    fn self_filter_extents() {
        let leg_pt = [0.42, 0.25, -0.20];
        let go2 = DepthConfig::default();
        assert!(!chassis_self_filtered(
            leg_pt,
            go2.self_filter_half_length_m,
            go2.self_filter_half_width_m,
        ));
        assert!(chassis_self_filtered(leg_pt, 0.50, 0.32));

        // Verify end-to-end filtering of points inside configured half-length/width.
        let cfg = DepthConfig {
            enabled: true,
            camera_to_body: [0.0, 0.0, 0.0, -FRAC_PI_2, 0.0, -FRAC_PI_2],
            extrinsic_set: true,
            pixel_stride: 1,
            min_frame_hits: 1,
            confirm_frames: 1,
            self_filter_half_length_m: 0.50,
            self_filter_half_width_m: 0.32,
            ..DepthConfig::default()
        };
        let mut filter = DepthSupplementFilter::new(cfg, 0.05);
        let intr = make_intr(16, 16, 40.0, 40.0);
        let pose = RigidTransform {
            tx: 0.0,
            ty: 0.0,
            tz: 0.40,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 0.0,
        };
        // Depth = 0.42 m straight ahead lies inside Thunder V4's 0.50 m half-length box.
        let frame = make_u16_frame(16, 16, &vec![0.42; 16 * 16], 1.0);
        assert!(!filter.ingest_frame(&frame, &intr, &pose, 0.40, 1.0));
        assert!(filter.confirmed_points().is_empty());
    }

    #[test]
    #[ignore]
    fn bench_depth_ingest() {
        let pose6 = [0.423359, -0.000496, 0.113707, -1.919862, 0.0, -FRAC_PI_2];
        let w = 640u32;
        let h = 480u32;
        let intr = make_intr(w, h, 385.0, 385.0);
        let pose = RigidTransform {
            tx: 1.5,
            ty: -0.4,
            tz: 0.39,
            qx: 0.0,
            qy: 0.0,
            qz: 0.258819,
            qw: 0.9659258,
            stamp_s: 0.0,
        };
        let mut depths = vec![0.0_f64; (w * h) as usize];
        for v in 0..h as usize {
            for u in 0..w as usize {
                // Realistic mix: 70% valid near-field floor/wall, 30% far/zero.
                if (u + v) % 10 < 7 {
                    depths[v * w as usize + u] = 0.65 + 1.4 * (v as f64 / h as f64);
                }
            }
        }
        let base_frame = make_u16_frame(w, h, &depths, 1.0);
        for stride in [4usize, 2, 1] {
            let cfg = DepthConfig {
                enabled: true,
                camera_to_body: pose6,
                extrinsic_set: true,
                pixel_stride: stride,
                min_frame_hits: 2,
                confirm_frames: 2,
                max_hz: 30.0,
                ..DepthConfig::default()
            };
            let mut filter = DepthSupplementFilter::new(cfg, 0.05);
            let mut frame = base_frame.clone();
            let iters = 200usize;
            // Warmup
            for i in 0..5 {
                frame.stamp_s = 1.0 + i as f64 * 0.1;
                let _ = filter.ingest_frame(&frame, &intr, &pose, 0.39, 1.0 + i as f64 * 0.1);
            }
            let t0 = std::time::Instant::now();
            for i in 0..iters {
                let ts = 10.0 + i as f64 * 0.1;
                frame.stamp_s = ts;
                let _ = filter.ingest_frame(&frame, &intr, &pose, 0.39, ts);
            }
            let us = t0.elapsed().as_secs_f64() * 1e6 / iters as f64;
            eprintln!(
                "[depth 640x480 stride={stride}] {:.1} us/frame | active={} confirmed={}",
                us,
                filter.stats().active_voxels,
                filter.stats().confirmed_voxels
            );
        }
    }
}
