//! Near-field 3D depth-camera blind-spot filter and temporal voxel confirmation.
//!
//! Covers LiDAR near-field blind zones exclusively for `navd` local 3D collision
//! avoidance (`ObstacleScene3D` / `SCAN` / final safety). Depth points never enter
//! `slamd`, `mapd`, `MotionLayer`, or LiDAR ray-clearing.

use std::collections::HashMap;
use std::f64::consts::FRAC_PI_2;
use std::hash::{BuildHasherDefault, Hasher};

use lingtu_zenoh_bus::generated::messages as msg;

use crate::traversability::RigidTransform;

const MAX_DEPTH_VOXELS: usize = 4096;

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

    /// Sample valid metric depth (meters) at pixel `(u, v)`, returning `None` for invalid/zero/OOB.
    pub fn sample_depth_m(&self, u: usize, v: usize, fallback_scale: f64) -> Option<f64> {
        if u >= self.width as usize || v >= self.height as usize {
            return None;
        }
        let scale = self
            .inline_intrinsics
            .filter(|i| i.depth_scale.is_finite() && i.depth_scale > 0.0)
            .map(|i| i.depth_scale)
            .unwrap_or(fallback_scale);
        let d = match self.encoding.as_str() {
            "16UC1" | "mono16" => {
                if !scale.is_finite() || scale <= 0.0 {
                    return None;
                }
                let off = v.checked_mul(self.step)?.checked_add(u.checked_mul(2)?)?;
                if off + 2 > self.data.len() {
                    return None;
                }
                let raw = read_u16_le(&self.data, off);
                if raw == 0 {
                    return None;
                }
                raw as f64 * scale
            }
            "32FC1" => {
                let off = v.checked_mul(self.step)?.checked_add(u.checked_mul(4)?)?;
                if off + 4 > self.data.len() {
                    return None;
                }
                read_f32_le(&self.data, off)
            }
            _ => return None,
        };
        (d.is_finite() && (0.10..=15.0).contains(&d)).then_some(d)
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
    pub ground_samples: usize,
    pub ground_delta_z_m: Option<f64>,
    pub ground_pitch_err_deg: Option<f64>,
}

#[derive(Clone, Copy, Debug)]
struct VoxelState {
    streak: u8,
    last_seen_mono_s: f64,
    confirmed: bool,
}

#[derive(Clone, Copy)]
enum DepthEncoding {
    U16Le(f64),
    F32Le,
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

fn chassis_self_filtered(p_body: [f64; 3]) -> bool {
    p_body[0].abs() <= 0.28
        && p_body[1].abs() <= 0.20
        && p_body[2] >= -0.40
        && p_body[2] <= 0.12
}

#[derive(Default)]
struct FastVoxelHasher(u64);

impl Hasher for FastVoxelHasher {
    #[inline(always)]
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }

    #[inline(always)]
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        }
    }

    #[inline(always)]
    fn write_i32(&mut self, i: i32) {
        self.0 = (self.0 ^ (i as u32 as u64)).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }
}

type FastVoxelMap<K, V> = HashMap<K, V, BuildHasherDefault<FastVoxelHasher>>;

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
    voxel_size_m: f64,
    voxels: FastVoxelMap<(i32, i32, i32), VoxelState>,
    confirmed_points: Vec<[f64; 3]>,
    next_points_scratch: Vec<[f64; 3]>,
    keys_scratch: Vec<(i32, i32, i32)>,
    frame_counts: FastVoxelMap<(i32, i32, i32), u16>,
    stats: DepthStats,
    last_applied_mono_s: Option<f64>,
    last_source_stamp_s: Option<f64>,
}

impl DepthSupplementFilter {
    pub fn new(cfg: DepthConfig, voxel_size_m: f64) -> Self {
        let enabled = cfg.enabled;
        let cam_to_body = transform_from_xyz_rpy(cfg.camera_to_body);
        let cam_to_body_r = cam_to_body.rot_matrix();
        let cam_to_body_t = [cam_to_body.tx, cam_to_body.ty, cam_to_body.tz];
        let res = if voxel_size_m.is_finite() {
            voxel_size_m.clamp(0.04, 0.20)
        } else {
            0.05
        };
        Self {
            cfg,
            cam_to_body_r,
            cam_to_body_t,
            voxel_size_m: res,
            voxels: FastVoxelMap::with_capacity_and_hasher(512, BuildHasherDefault::default()),
            confirmed_points: Vec::new(),
            next_points_scratch: Vec::new(),
            keys_scratch: Vec::new(),
            frame_counts: FastVoxelMap::with_capacity_and_hasher(
                512,
                BuildHasherDefault::default(),
            ),
            stats: DepthStats {
                enabled,
                source: "none",
                ..DepthStats::default()
            },
            last_applied_mono_s: None,
            last_source_stamp_s: None,
        }
    }

    pub fn enabled(&self) -> bool {
        self.cfg.enabled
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
        support_height_m: f64,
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
        let min_period_s = 1.0 / self.cfg.max_hz.clamp(1.0, 30.0);
        if let Some(prev_s) = self.last_applied_mono_s {
            if mono_s >= prev_s && (mono_s - prev_s) < min_period_s {
                return false;
            }
        }

        let eff_scale = if intr.depth_scale.is_finite() && intr.depth_scale > 0.0 {
            intr.depth_scale
        } else {
            self.cfg.depth_scale
        };
        let (enc, bpp) = match frame.encoding.as_str() {
            "16UC1" | "mono16" => {
                if !eff_scale.is_finite() || eff_scale <= 0.0 {
                    return false;
                }
                (DepthEncoding::U16Le(eff_scale), 2usize)
            }
            "32FC1" => (DepthEncoding::F32Le, 4usize),
            _ => return false,
        };

        let w = frame.width as usize;
        let h = frame.height as usize;
        if w < 3 || h < 3 {
            return false;
        }
        let Some(min_row_bytes) = w.checked_mul(bpp) else {
            return false;
        };
        if frame.step < min_row_bytes {
            return false;
        }
        let Some(min_bytes) = frame.step.checked_mul(h) else {
            return false;
        };
        if frame.data.len() < min_bytes {
            return false;
        }

        let sx = w as f64 / intr.width as f64;
        let sy = h as f64 / intr.height as f64;
        let inv_fx = 1.0 / (intr.fx * sx);
        let inv_fy = 1.0 / (intr.fy * sy);
        let cx = intr.cx * sx;
        let cy = intr.cy * sy;
        let stride = self.cfg.pixel_stride.clamp(1, 16);
        let min_r = self.cfg.min_range_m.clamp(0.10, 2.0);
        let max_r = self.cfg.max_range_m.clamp(min_r + 0.10, 5.0);
        let inv_res = 1.0 / self.voxel_size_m;
        let expected_ground_z = -support_height_m;

        let r_cb = self.cam_to_body_r;
        let t_cb = self.cam_to_body_t;
        let r_mb = map_body.rot_matrix();
        let t_mb = [map_body.tx, map_body.ty, map_body.tz];

        self.frame_counts.clear();
        let mut g_n = 0usize;
        let mut g_sum_dz = 0.0_f64;
        let mut g_sum_x = 0.0_f64;
        let mut g_sum_xx = 0.0_f64;
        let mut g_sum_z = 0.0_f64;
        let mut g_sum_xz = 0.0_f64;

        let mut prev_key = (i32::MIN, i32::MIN, i32::MIN);
        let mut prev_run: u16 = 0;
        let data = frame.data.as_slice();
        let step = frame.step;

        let mut push_pixel = |d: f64, xn: f64, by0: f64, by1: f64, by2: f64| {
            let pb0 = t_cb[0] + d * (r_cb[0][0] * xn + by0);
            let pb1 = t_cb[1] + d * (r_cb[1][0] * xn + by1);
            let pb2 = t_cb[2] + d * (r_cb[2][0] * xn + by2);
            if chassis_self_filtered([pb0, pb1, pb2]) {
                return;
            }
            if (0.60..=2.00).contains(&pb0)
                && pb1.abs() <= 0.40
                && (pb2 - expected_ground_z).abs() <= 0.10
            {
                g_n += 1;
                g_sum_dz += pb2 - expected_ground_z;
                g_sum_x += pb0;
                g_sum_xx += pb0 * pb0;
                g_sum_z += pb2;
                g_sum_xz += pb0 * pb2;
            }
            let pm0 = t_mb[0] + r_mb[0][0] * pb0 + r_mb[0][1] * pb1 + r_mb[0][2] * pb2;
            let pm1 = t_mb[1] + r_mb[1][0] * pb0 + r_mb[1][1] * pb1 + r_mb[1][2] * pb2;
            let pm2 = t_mb[2] + r_mb[2][0] * pb0 + r_mb[2][1] * pb1 + r_mb[2][2] * pb2;
            if !pm0.is_finite() || !pm1.is_finite() || !pm2.is_finite() {
                return;
            }
            let key = (
                (pm0 * inv_res).floor() as i32,
                (pm1 * inv_res).floor() as i32,
                (pm2 * inv_res).floor() as i32,
            );
            if key == prev_key {
                prev_run = prev_run.saturating_add(1);
                return;
            }
            if prev_run != 0 {
                self.frame_counts
                    .entry(prev_key)
                    .and_modify(|c| *c = c.saturating_add(prev_run))
                    .or_insert(prev_run);
            }
            prev_key = key;
            prev_run = 1;
        };

        match enc {
            DepthEncoding::U16Le(scale) => {
                // Conservative integer range bounds reject zero/far pixels before touching neighbors.
                let min_raw_lo = ((min_r / scale).floor().clamp(1.0, u16::MAX as f64)) as u16;
                let max_raw_hi = ((max_r / scale).ceil().clamp(0.0, u16::MAX as f64)) as u16;
                for v in (1..h - 1).step_by(stride) {
                    let yn = (v as f64 - cy) * inv_fy;
                    let by0 = r_cb[0][1] * yn + r_cb[0][2];
                    let by1 = r_cb[1][1] * yn + r_cb[1][2];
                    let by2 = r_cb[2][1] * yn + r_cb[2][2];
                    let row = v * step;
                    let row_up = row - step;
                    let row_dn = row + step;
                    for u in (1..w - 1).step_by(stride) {
                        let u2 = u * 2;
                        let raw = read_u16_le(data, row + u2);
                        if raw < min_raw_lo || raw > max_raw_hi {
                            continue;
                        }
                        let l = read_u16_le(data, row + u2 - 2);
                        let r = read_u16_le(data, row + u2 + 2);
                        let up = read_u16_le(data, row_up + u2);
                        let dn = read_u16_le(data, row_dn + u2);
                        if l == 0 || r == 0 || up == 0 || dn == 0 {
                            continue;
                        }
                        let d = (raw as f64) * scale;
                        if d < min_r || d > max_r {
                            continue;
                        }
                        let max_diff = raw
                            .abs_diff(l)
                            .max(raw.abs_diff(r))
                            .max(raw.abs_diff(up))
                            .max(raw.abs_diff(dn));
                        if (max_diff as f64) * scale > 0.08_f64.max(0.06 * d) {
                            continue;
                        }
                        let xn = (u as f64 - cx) * inv_fx;
                        push_pixel(d, xn, by0, by1, by2);
                    }
                }
            }
            DepthEncoding::F32Le => {
                for v in (1..h - 1).step_by(stride) {
                    let yn = (v as f64 - cy) * inv_fy;
                    let by0 = r_cb[0][1] * yn + r_cb[0][2];
                    let by1 = r_cb[1][1] * yn + r_cb[1][2];
                    let by2 = r_cb[2][1] * yn + r_cb[2][2];
                    let row = v * step;
                    let row_up = row - step;
                    let row_dn = row + step;
                    for u in (1..w - 1).step_by(stride) {
                        let u4 = u * 4;
                        let d = read_f32_le(data, row + u4);
                        if !d.is_finite() || d < min_r || d > max_r {
                            continue;
                        }
                        let grad_lim = 0.08_f64.max(0.06 * d);
                        let l = read_f32_le(data, row + u4 - 4);
                        let r = read_f32_le(data, row + u4 + 4);
                        let up = read_f32_le(data, row_up + u4);
                        let dn = read_f32_le(data, row_dn + u4);
                        if !(l > 0.0
                            && (l - d).abs() <= grad_lim
                            && r > 0.0
                            && (r - d).abs() <= grad_lim
                            && up > 0.0
                            && (up - d).abs() <= grad_lim
                            && dn > 0.0
                            && (dn - d).abs() <= grad_lim)
                        {
                            continue;
                        }
                        let xn = (u as f64 - cx) * inv_fx;
                        push_pixel(d, xn, by0, by1, by2);
                    }
                }
            }
        }
        if prev_run != 0 {
            self.frame_counts
                .entry(prev_key)
                .and_modify(|c| *c = c.saturating_add(prev_run))
                .or_insert(prev_run);
        }

        self.stats.ground_samples = g_n;
        if g_n >= 15 {
            let nf = g_n as f64;
            let mean_x = g_sum_x / nf;
            let mean_z = g_sum_z / nf;
            let var_x = g_sum_xx - nf * mean_x * mean_x;
            self.stats.ground_delta_z_m = Some(g_sum_dz / nf);
            self.stats.ground_pitch_err_deg = if var_x >= 1e-3 {
                let slope = (g_sum_xz - nf * mean_x * mean_z) / var_x;
                Some(slope.atan().to_degrees())
            } else {
                None
            };
        } else {
            self.stats.ground_delta_z_m = None;
            self.stats.ground_pitch_err_deg = None;
        }

        let ttl_s = self.cfg.ttl_s.clamp(0.10, 2.0);
        let confirm = self.cfg.confirm_frames.clamp(1, 5);
        let min_hits = self.cfg.min_frame_hits.max(1);

        for (&key, &cnt) in &self.frame_counts {
            if cnt < min_hits {
                continue;
            }
            let entry = self.voxels.entry(key).or_insert(VoxelState {
                streak: 0,
                last_seen_mono_s: mono_s,
                confirmed: false,
            });
            // Reset expired entries before advancing streak so TTL semantics match a pre-pass retain.
            if mono_s < entry.last_seen_mono_s || (mono_s - entry.last_seen_mono_s) > ttl_s {
                entry.streak = 0;
                entry.confirmed = false;
            }
            entry.streak = entry.streak.saturating_add(1).min(confirm);
            entry.last_seen_mono_s = mono_s;
            entry.confirmed = entry.streak >= confirm;
        }
        // Single fused pass drops both TTL-expired voxels and unconfirmed misses from this frame.
        self.voxels.retain(|_, v| {
            mono_s >= v.last_seen_mono_s
                && (mono_s - v.last_seen_mono_s) <= ttl_s
                && (v.confirmed || v.last_seen_mono_s >= mono_s)
        });

        if self.voxels.len() > MAX_DEPTH_VOXELS {
            let mut by_age: Vec<((i32, i32, i32), f64)> = self
                .voxels
                .iter()
                .map(|(&k, v)| (k, v.last_seen_mono_s))
                .collect();
            by_age.sort_by(|a, b| a.1.total_cmp(&b.1));
            let drop_n = self.voxels.len() - MAX_DEPTH_VOXELS;
            for (k, _) in by_age.into_iter().take(drop_n) {
                self.voxels.remove(&k);
            }
        }

        self.last_applied_mono_s = Some(mono_s);
        if frame.stamp_s.is_finite() && frame.stamp_s > 0.0 {
            self.last_source_stamp_s = Some(frame.stamp_s);
        }
        self.stats.frames_applied += 1;
        self.stats.last_mono_s = Some(mono_s);
        self.rebuild_confirmed()
    }

    pub fn prune(&mut self, mono_s: f64) -> bool {
        if self.voxels.is_empty() || !mono_s.is_finite() {
            return false;
        }
        let ttl_s = self.cfg.ttl_s.clamp(0.10, 2.0);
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
        self.last_applied_mono_s = None;
        self.stats.active_voxels = 0;
        self.stats.confirmed_voxels = 0;
        self.stats.last_mono_s = None;
        self.stats.ground_samples = 0;
        self.stats.ground_delta_z_m = None;
        self.stats.ground_pitch_err_deg = None;
    }

    pub fn live_obstacle_columns(
        &self,
        ground_z: f64,
        body_height_m: f64,
        col_res_m: f64,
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
        let mut cols: FastVoxelMap<(i32, i32), (u32, f64, f64)> =
            FastVoxelMap::with_capacity_and_hasher(64, BuildHasherDefault::default());
        for p in &self.confirmed_points {
            if p[2] < z_lo || p[2] > z_hi {
                continue;
            }
            let gx = (p[0] / col_res_m).floor() as i32;
            let gy = (p[1] / col_res_m).floor() as i32;
            cols.entry((gx, gy))
                .and_modify(|e| {
                    e.0 += 1;
                    e.1 = e.1.min(p[2]);
                    e.2 = e.2.max(p[2]);
                })
                .or_insert((1, p[2], p[2]));
        }
        cols.into_iter()
            .filter_map(|((gx, gy), (cnt, min_z, max_z))| {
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
        for &(ix, iy, iz) in &self.keys_scratch {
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
        assert!(filter.stats().ground_samples >= 15);
        assert!(filter.stats().ground_delta_z_m.unwrap().abs() < 0.04);
        assert!(filter.stats().ground_pitch_err_deg.unwrap().abs() < 2.0);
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
