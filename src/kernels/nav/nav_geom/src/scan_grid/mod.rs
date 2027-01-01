//! Deterministic 3D twin-cylinder + yaw-rotated OBB voxel collision, braking,
//! terrain-following, and swept-trajectory queries for local navigation.
//!
//! Zero `unsafe` in pure logic: live bitmap slices (`ScanBitmaps`) are borrowed at call sites.

use std::sync::Arc;

use crate::body::{self, LtNavAabb, LtNavVec3, NavTerrain, ObbBox};

pub const BODY_SWEEP_SPACING_M: f64 = 0.01;
const BOUNDARY_EPSILON: f64 = 1e-4;
const CONTACT_EPSILON: f64 = 1e-12;
pub const SURFACE_MAX_DZ_M: f64 = 0.23;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanNoGoBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanPrediction {
    pub start_x: f64,
    pub start_y: f64,
    pub end_x: f64,
    pub end_y: f64,
    pub radius: f64,
    pub min_z: f64,
    pub max_z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanGridConfig {
    pub valid: u8,
    pub check_obstacle: u8,
    pub collision_valid: u8,
    pub allow_boundary_departure: u8,
    pub configured_resolution: f64,
    pub cylinder_offset: f64,
    pub cylinder_radius: f64,
    pub clearance_below: f64,
    pub clearance_above: f64,
    pub heading_align_threshold_rad: f64,
    pub max_departure_yaw_rate_rad_s: f64,
    pub heading_sweep_padding: f64,
    pub robot_yaw: f64,
    pub robot_pos: [f64; 3],
    pub prediction_age_s: f64,
    pub prediction_horizon_s: f64,
    pub size_x: i32,
    pub size_y: i32,
    pub size_z: i32,
    pub resolution: f64,
    pub aabb_min: [f64; 3],
    pub aabb_max: [f64; 3],
    pub grid_from_planning_translation: [f64; 3],
    pub grid_from_planning_yaw: f64,
    pub grid_from_planning_cos: f64,
    pub grid_from_planning_sin: f64,
    pub inflated_bits: *const u8,
    pub inflated_bytes: usize,
    pub measured_bits: *const u8,
    pub measured_bytes: usize,
    pub body_headings: *const f64,
    pub body_headings_count: usize,
    pub no_go_boxes: *const LtScanNoGoBox,
    pub no_go_count: usize,
    pub predictions: *const LtScanPrediction,
    pub prediction_count: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum SurfaceProbe {
    Clear(f64),
    Blocked,
    Missing,
}

#[derive(Clone, Copy, Debug)]
struct SurfaceEndpoints {
    z_front: f64,
    z_rear: f64,
    floor_front: Option<f64>,
    floor_rear: Option<f64>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ScanBitmaps<'a> {
    pub inflated: &'a [u8],
    pub measured: &'a [u8],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyProfile3d {
    pub support_height_m: f64,
    pub upper_half_length_m: f64,
    pub upper_half_width_m: f64,
    pub upper_clearance_below_m: f64,
    pub upper_clearance_above_m: f64,
    pub lower_half_length_m: f64,
    pub lower_half_width_m: f64,
    pub wheel_ground_margin_m: f64,
    pub wheelbase_half_m: f64,
    pub track_half_m: f64,
    pub max_step_height_m: f64,
    pub max_climb_pitch_rad: f64,
}

impl Default for BodyProfile3d {
    fn default() -> Self {
        Self {
            support_height_m: 0.437,
            upper_half_length_m: 0.48,
            upper_half_width_m: 0.31,
            upper_clearance_below_m: 0.05,
            upper_clearance_above_m: 0.35,
            lower_half_length_m: 0.52,
            lower_half_width_m: 0.30,
            wheel_ground_margin_m: 0.06,
            wheelbase_half_m: 0.40,
            track_half_m: 0.22,
            max_step_height_m: 0.25,
            max_climb_pitch_rad: 0.75,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupportPose3d {
    pub base_z: f64,
    pub pitch: f64,
    pub roll: f64,
    pub wheels_observed: u8,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SupportQuery {
    Supported(SupportPose3d),
    Unobserved,
    Blocked,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupportPoseFast {
    pub pose: SupportPose3d,
    pub pitch_sin: f64,
    pub pitch_cos: f64,
    pub roll_sin: f64,
    pub roll_cos: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SupportQueryFast {
    Supported(SupportPoseFast),
    Unobserved,
    Blocked,
}


mod grid;
mod obb;
mod support_cache;
mod view;
mod view_braking;
#[cfg(test)]
mod tests;

pub use grid::ScanGrid;
use obb::{Obb3d, ObbColFilter};
pub use support_cache::{
    SupportLayerCell, SupportSurfaceCache, SUP_AGREE2, SUP_DESPIKED, SUP_MULTI_LAYER,
    SUP_RAW_CENTER, SUP_VALID,
};
pub use view::ScanGridView;


#[derive(Clone, Copy, Debug)]
struct BodyProfileDerived {
    res: f64,
    inv_res: f64,
    res_div_64: f64,
    wb: f64,
    inv_2wb: f64,
    tr: f64,
    inv_2tr: f64,
    max_tan_roll: f64,
    max_climb_pitch_sin: f64,
    tan_climb: f64,
    tan_pitch_base: f64,
    tan_pitch_cap: f64,
    step_half_plus_res: f64,
    max_tan_pitch: f64,
    max_dz_m: f64,
    compat_dz: f64,
    drop_tol: f64,
    lat_lim: f64,
    low_bot: f64,
    low_top: f64,
    union_hl: f64,
    union_hw: f64,
    union_z_min: f64,
    union_z_max: f64,
}

impl BodyProfileDerived {
    fn new(profile: BodyProfile3d, grid_res: f64) -> Self {
        let res = grid_res.max(0.02);
        let inv_res = 1.0 / res;
        let res_div_64 = res * (1.0 / 64.0);
        let wb = profile.wheelbase_half_m.max(0.15);
        let inv_2wb = 0.5 / wb;
        let tr = profile.track_half_m.max(0.10);
        let inv_2tr = 0.5 / tr;
        let max_roll_rad = 0.48_f64
            .max(((profile.max_step_height_m + res) * inv_2tr).atan() + 0.04)
            .min(0.68);
        let max_tan_roll = max_roll_rad.tan();
        let max_climb_pitch_rad = profile.max_climb_pitch_rad;
        let max_climb_pitch_sin = max_climb_pitch_rad.sin();
        let tan_climb = max_climb_pitch_rad.tan();
        let tan_pitch_base = (max_climb_pitch_rad + 0.08).min(0.92).tan();
        let tan_pitch_cap = 0.92_f64.tan();
        let step_half_plus_res = 0.5 * profile.max_step_height_m + res;
        let max_tan_pitch = tan_pitch_base
            .max(tan_climb + step_half_plus_res * inv_2wb)
            .min(tan_pitch_cap);
        let max_dz_m = (wb * tan_climb + profile.max_step_height_m).max(0.45);
        let compat_dz = (res * 1.5).max(0.11);
        let drop_tol = profile.max_step_height_m + 0.05;
        let lat_lim = (2.0 * profile.max_step_height_m).max(profile.max_step_height_m + 0.10);
        // Honor the robot's physical wheel-ground clearance without inflating to 10 cm on
        // 8 cm grids (which allowed 16 cm low curbs and handrail bottom bars to slip under).
        let ankle_margin = profile.wheel_ground_margin_m.max(0.02);
        let low_bot = -(profile.support_height_m - ankle_margin).max(0.08);
        let low_top = -profile.upper_clearance_below_m.min(low_bot.abs() - 0.01);
        let union_hl = profile.lower_half_length_m.max(profile.upper_half_length_m);
        let union_hw = profile.lower_half_width_m.max(profile.upper_half_width_m);
        let union_z_min = low_bot.min(-profile.upper_clearance_below_m);
        let union_z_max = low_top.max(profile.upper_clearance_above_m);
        Self {
            res,
            inv_res,
            res_div_64,
            wb,
            inv_2wb,
            tr,
            inv_2tr,
            max_tan_roll,
            max_climb_pitch_sin,
            tan_climb,
            tan_pitch_base,
            tan_pitch_cap,
            step_half_plus_res,
            max_tan_pitch,
            max_dz_m,
            compat_dz,
            drop_tol,
            lat_lim,
            low_bot,
            low_top,
            union_hl,
            union_hw,
            union_z_min,
            union_z_max,
        }
    }

    #[inline(always)]
    fn max_tan_pitch_for_inv2wb(&self, inv_2wb_xy: f64) -> f64 {
        self.tan_pitch_base
            .max(self.tan_climb + self.step_half_plus_res * inv_2wb_xy)
            .min(self.tan_pitch_cap)
    }
}

/// Branchless IEEE-754 `floor(x) as i64` without libm `call floor` on baseline SSE2 targets.
#[inline(always)]
fn fast_floor_i64(x: f64) -> i64 {
    let i = x as i64;
    i.saturating_sub(i64::from((i as f64) > x))
}

/// Branchless clamped `round(x) as i16` without libm `call round` on baseline SSE2 targets.
#[inline(always)]
fn fast_round_i16(x: f64) -> i16 {
    let c = x.clamp(i16::MIN as f64, i16::MAX as f64);
    (if c >= 0.0 { c + 0.5 } else { c - 0.5 }) as i16
}

#[inline(always)]
fn fast_round_i16_f32(x: f32) -> i16 {
    let c = x.clamp(i16::MIN as f32, i16::MAX as f32);
    (if c >= 0.0 { c + 0.5 } else { c - 0.5 }) as i16
}

/// Fast branchless `atan(x)` accurate to `< 5.5e-6 rad` across all finite reals (zero libm calls).
#[inline(always)]
fn fast_atan(x: f64) -> f64 {
    if x == 0.0 {
        return 0.0;
    }
    let ax = x.abs();
    const TAN_PI_8: f64 = 0.414_213_562_373_095_05;
    const TAN_3PI_8: f64 = 2.414_213_562_373_095;
    let (u, base, flip) = if ax <= TAN_PI_8 {
        (ax, 0.0, false)
    } else if ax <= TAN_3PI_8 {
        ((ax - 1.0) / (ax + 1.0), std::f64::consts::FRAC_PI_4, false)
    } else {
        (1.0 / ax, std::f64::consts::FRAC_PI_2, true)
    };
    let u2 = u * u;
    let poly = u
        * (1.0
            + u2 * (-1.0 / 3.0
                + u2 * (1.0 / 5.0 + u2 * (-1.0 / 7.0 + u2 * (1.0 / 9.0)))));
    let mag = if flip { base - poly } else { base + poly };
    if x < 0.0 { -mag } else { mag }
}

/// Convert `tan(theta)` to `(theta, sin(theta), cos(theta))` using 1 `sqrt` and `fast_atan`.
#[inline(always)]
fn tan_to_angle_sin_cos(t: f64) -> (f64, f64, f64) {
    if t == 0.0 {
        return (0.0, 0.0, 1.0);
    }
    let inv_hyp = 1.0 / (1.0 + t * t).sqrt();
    (fast_atan(t), t * inv_hyp, inv_hyp)
}

#[inline(always)]
fn closest_bit_to(bits: u128, iz_c: usize, prefer_up: bool) -> Option<usize> {
    if bits == 0 {
        return None;
    }
    if (bits & (1u128 << iz_c)) != 0 {
        return Some(iz_c);
    }
    if (bits & (bits - 1)) == 0 {
        return Some(bits.trailing_zeros() as usize);
    }
    let up_mask = if iz_c < 127 { bits & (u128::MAX << (iz_c + 1)) } else { 0 };
    let dn_mask = if iz_c > 0 { bits & (u128::MAX >> (128 - iz_c)) } else { 0 };
    match (
        (up_mask != 0).then(|| up_mask.trailing_zeros() as usize),
        (dn_mask != 0).then(|| 127 - dn_mask.leading_zeros() as usize),
    ) {
        (Some(u), Some(d)) => {
            let (du, dd) = (u - iz_c, iz_c - d);
            Some(if du < dd || (du == dd && prefer_up) { u } else { d })
        }
        (Some(u), None) => Some(u),
        (None, Some(d)) => Some(d),
        (None, None) => None,
    }
}


#[derive(Clone, Copy, Debug)]
pub struct GridAxis {
    pub resolution: f64,
    pub inv_resolution: f64,
    pub base: i64,
    pub phase: f64,
    pub origin_cell: f64,
}

impl GridAxis {
    #[inline]
    pub fn new(minimum: f64, cell_size: f64) -> Self {
        let inv_resolution = 1.0 / cell_size;
        let origin = minimum / cell_size;
        let base = origin.round() as i64;
        let mut phase = origin - (base as f64);
        let rounding = 4.0 * f64::EPSILON * (1.0_f64).max(origin.abs());
        if phase.abs() <= rounding {
            phase = 0.0;
        }
        Self {
            resolution: cell_size,
            inv_resolution,
            base,
            phase,
            origin_cell: (base as f64) + phase,
        }
    }

    #[inline(always)]
    pub fn coordinate(&self, value: f64) -> f64 {
        value * self.inv_resolution - self.phase
    }

    #[inline(always)]
    pub fn cell_coord(&self, value: f64) -> f64 {
        value * self.inv_resolution - self.origin_cell
    }

    #[inline(always)]
    pub fn index(&self, value: f64) -> i64 {
        fast_floor_i64(self.coordinate(value)) - self.base
    }

    #[inline(always)]
    fn index_clamped(&self, value: f64, last: usize) -> usize {
        let u = self.cell_coord(value);
        if !(u > 0.0) {
            0
        } else if u >= last as f64 {
            last
        } else {
            u as usize
        }
    }
}

#[inline]
pub fn normalize_angle(mut a: f64) -> f64 {
    a = (a + std::f64::consts::PI) % (2.0 * std::f64::consts::PI);
    if a < 0.0 {
        a += 2.0 * std::f64::consts::PI;
    }
    a - std::f64::consts::PI
}

#[inline(always)]
fn distance_2d(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

#[inline(always)]
fn finite_vec3(p: [f64; 3]) -> bool {
    p[0].is_finite() && p[1].is_finite() && p[2].is_finite()
}

#[inline]
fn point_segment_squared(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length = dx * dx + dy * dy;
    let t = if length > 1e-12 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let ex = p[0] - a[0] - t * dx;
    let ey = p[1] - a[1] - t * dy;
    ex * ex + ey * ey
}

#[inline]
fn segment_squared(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> f64 {
    let (ax, ay) = (b[0] - a[0], b[1] - a[1]);
    let (bx, by) = (d[0] - c[0], d[1] - c[1]);
    let cross = ax * by - ay * bx;
    if cross.abs() > 1e-12 {
        let t = ((c[0] - a[0]) * by - (c[1] - a[1]) * bx) / cross;
        let u = ((c[0] - a[0]) * ay - (c[1] - a[1]) * ax) / cross;
        if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
            return 0.0;
        }
    }
    point_segment_squared(a, c, d)
        .min(point_segment_squared(b, c, d))
        .min(point_segment_squared(c, a, b))
        .min(point_segment_squared(d, a, b))
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn valid_braking_args(
    body_pos: [f64; 3],
    body_yaw: f64,
    vx: f64,
    vy: f64,
    wz: f64,
    reaction_s: f64,
    linear_decel: f64,
    yaw_decel: f64,
) -> bool {
    vx.is_finite()
        && vy.is_finite()
        && wz.is_finite()
        && body_yaw.is_finite()
        && finite_vec3(body_pos)
        && reaction_s.is_finite()
        && reaction_s >= 0.0
        && linear_decel.is_finite()
        && linear_decel > 0.0
        && yaw_decel.is_finite()
        && yaw_decel > 0.0
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn braking_arc_pose(
    body_pos: [f64; 3],
    body_yaw: f64,
    body_cos: f64,
    body_sin: f64,
    vx: f64,
    vy: f64,
    wz: f64,
    time: f64,
) -> (f64, f64, f64) {
    let angle = wz * time;
    let (x, y) = if wz.abs() > 1e-6 {
        (
            (vx * angle.sin() + vy * (angle.cos() - 1.0)) / wz,
            (vx * (1.0 - angle.cos()) + vy * angle.sin()) / wz,
        )
    } else {
        (vx * time, vy * time)
    };
    (
        body_pos[0] + body_cos * x - body_sin * y,
        body_pos[1] + body_sin * x + body_cos * y,
        body_yaw + angle,
    )
}

#[inline]
pub fn bisect_braking_scale(mut check: impl FnMut(f64) -> i32) -> f64 {
    if check(1.0) == 0 {
        return 1.0;
    }
    if check(0.0) != 0 {
        return 0.0;
    }
    let (mut safe, mut blocked) = (0.0, 1.0);
    for _ in 0..8 {
        let scale = 0.5 * (safe + blocked);
        if check(scale) == 0 {
            safe = scale;
        } else {
            blocked = scale;
        }
    }
    safe
}

#[inline(always)]
fn load_le_u64(src: &[u8], offset: usize) -> u64 {
    let mut bytes = [0u8; 8];
    bytes.copy_from_slice(&src[offset..offset + 8]);
    u64::from_le_bytes(bytes)
}

#[inline(always)]
fn load_unaligned_u64_bits(bits: &[u8], bit_pos: usize) -> u64 {
    let bp = bit_pos >> 3;
    let sh = (bit_pos & 7) as u32;
    if sh == 0 {
        load_le_u64(bits, bp)
    } else {
        let hi = if bp + 8 < bits.len() {
            bits[bp + 8] as u64
        } else {
            0
        };
        (load_le_u64(bits, bp) >> sh) | (hi << (64 - sh))
    }
}

/// Hacker's Delight 8x8 SWAR bit-matrix transpose: maps bit `(row=r, col=c)` at `8*r + c`
/// to bit `(row=c, col=r)` at `8*c + r` in 9 bitwise ops (zero branches, zero `unsafe`).
#[inline(always)]
fn transpose_8x8_bits(mut x: u64) -> u64 {
    let mut t = (x ^ (x >> 7)) & 0x00AA_00AA_00AA_00AA;
    x = x ^ t ^ (t << 7);
    t = (x ^ (x >> 14)) & 0x0000_CCCC_0000_CCCC;
    x = x ^ t ^ (t << 14);
    t = (x ^ (x >> 28)) & 0x0000_0000_F0F0_F0F0;
    x ^ t ^ (t << 28)
}

#[inline(always)]
fn z_range_mask_u128(lo: usize, hi: usize) -> u128 {
    debug_assert!(lo <= hi && hi < 128);
    (u128::MAX >> (127 - hi)) & (u128::MAX << lo)
}

/// Transpose Z-major surface bitmap (`sz <= 128`) into 1 `u128` per `(x, y)` column via
/// L1-tiled 8x8 SWAR bit-matrix transpose (skips empty 512-voxel blocks in 1 branch).
pub fn build_z_cols_u128(bits: &[u8], sx: usize, sy: usize, sz: usize, cols: &mut Vec<u128>) {
    let plane = sx.saturating_mul(sy);
    if plane == 0 || sz == 0 || sz > 128 || bits.len().saturating_mul(8) < plane.saturating_mul(sz)
    {
        cols.clear();
        return;
    }
    if cols.len() != plane {
        cols.resize(plane, 0);
    }

    let full_words = plane >> 6;
    let byte_aligned_plane = (plane & 7) == 0;
    let plane_bytes = plane >> 3;
    if sz <= 64 {
        // Single-write 64-column L1 stack tile (512 B): avoids upfront memset and 7x u128 RMWs.
        let mut tile = [0u64; 64];
        for w_idx in 0..full_words {
            tile.fill(0);
            let base_xy = w_idx << 6;
            let base_b = w_idx << 3;
            let mut iz_base = 0usize;
            while iz_base < sz {
                let z_cnt = (sz - iz_base).min(8);
                let mut w = [0u64; 8];
                let mut any = 0u64;
                if byte_aligned_plane {
                    for dz in 0..z_cnt {
                        let val = load_le_u64(bits, (iz_base + dz) * plane_bytes + base_b);
                        w[dz] = val;
                        any |= val;
                    }
                } else {
                    for dz in 0..z_cnt {
                        let val = load_unaligned_u64_bits(bits, (iz_base + dz) * plane + base_xy);
                        w[dz] = val;
                        any |= val;
                    }
                }
                if any != 0 {
                    for b in 0..8usize {
                        let shift = b << 3;
                        if ((any >> shift) & 0xFF) == 0 {
                            continue;
                        }
                        let x = ((w[0] >> shift) & 0xFF)
                            | (((w[1] >> shift) & 0xFF) << 8)
                            | (((w[2] >> shift) & 0xFF) << 16)
                            | (((w[3] >> shift) & 0xFF) << 24)
                            | (((w[4] >> shift) & 0xFF) << 32)
                            | (((w[5] >> shift) & 0xFF) << 40)
                            | (((w[6] >> shift) & 0xFF) << 48)
                            | (((w[7] >> shift) & 0xFF) << 56);
                        let tx = transpose_8x8_bits(x);
                        tile[shift] |= (tx & 0xFF) << iz_base;
                        tile[shift + 1] |= ((tx >> 8) & 0xFF) << iz_base;
                        tile[shift + 2] |= ((tx >> 16) & 0xFF) << iz_base;
                        tile[shift + 3] |= ((tx >> 24) & 0xFF) << iz_base;
                        tile[shift + 4] |= ((tx >> 32) & 0xFF) << iz_base;
                        tile[shift + 5] |= ((tx >> 40) & 0xFF) << iz_base;
                        tile[shift + 6] |= ((tx >> 48) & 0xFF) << iz_base;
                        tile[shift + 7] |= ((tx >> 56) & 0xFF) << iz_base;
                    }
                }
                iz_base += 8;
            }
            let out = &mut cols[base_xy..base_xy + 64];
            for i in 0..64 {
                out[i] = tile[i] as u128;
            }
        }
    } else {
        // 4 words = 256 columns = 4 KB of `u128` destinations kept L1-resident across all Z-blocks.
        cols[..full_words << 6].fill(0);
        const TILE_WORDS: usize = 4;
        let mut w_tile = 0usize;
        while w_tile < full_words {
            let w_end = (w_tile + TILE_WORDS).min(full_words);
            let mut iz_base = 0usize;
            while iz_base < sz {
                let z_cnt = (sz - iz_base).min(8);
                for w_idx in w_tile..w_end {
                    let base_xy = w_idx << 6;
                    let mut w = [0u64; 8];
                    let mut any = 0u64;
                    if byte_aligned_plane {
                        let base_b = w_idx << 3;
                        for dz in 0..z_cnt {
                            let val = load_le_u64(bits, (iz_base + dz) * plane_bytes + base_b);
                            w[dz] = val;
                            any |= val;
                        }
                    } else {
                        for dz in 0..z_cnt {
                            let val =
                                load_unaligned_u64_bits(bits, (iz_base + dz) * plane + base_xy);
                            w[dz] = val;
                            any |= val;
                        }
                    }
                    if any == 0 {
                        continue;
                    }
                    for b in 0..8usize {
                        let shift = b << 3;
                        if ((any >> shift) & 0xFF) == 0 {
                            continue;
                        }
                        let x = ((w[0] >> shift) & 0xFF)
                            | (((w[1] >> shift) & 0xFF) << 8)
                            | (((w[2] >> shift) & 0xFF) << 16)
                            | (((w[3] >> shift) & 0xFF) << 24)
                            | (((w[4] >> shift) & 0xFF) << 32)
                            | (((w[5] >> shift) & 0xFF) << 40)
                            | (((w[6] >> shift) & 0xFF) << 48)
                            | (((w[7] >> shift) & 0xFF) << 56);
                        let tx = transpose_8x8_bits(x);
                        let dst = &mut cols[base_xy + shift..base_xy + shift + 8];
                        if iz_base < 64 {
                            dst[0] |= ((tx & 0xFF) << iz_base) as u128;
                            dst[1] |= (((tx >> 8) & 0xFF) << iz_base) as u128;
                            dst[2] |= (((tx >> 16) & 0xFF) << iz_base) as u128;
                            dst[3] |= (((tx >> 24) & 0xFF) << iz_base) as u128;
                            dst[4] |= (((tx >> 32) & 0xFF) << iz_base) as u128;
                            dst[5] |= (((tx >> 40) & 0xFF) << iz_base) as u128;
                            dst[6] |= (((tx >> 48) & 0xFF) << iz_base) as u128;
                            dst[7] |= (((tx >> 56) & 0xFF) << iz_base) as u128;
                        } else {
                            let sh = iz_base - 64;
                            dst[0] |= (((tx & 0xFF) << sh) as u128) << 64;
                            dst[1] |= ((((tx >> 8) & 0xFF) << sh) as u128) << 64;
                            dst[2] |= ((((tx >> 16) & 0xFF) << sh) as u128) << 64;
                            dst[3] |= ((((tx >> 24) & 0xFF) << sh) as u128) << 64;
                            dst[4] |= ((((tx >> 32) & 0xFF) << sh) as u128) << 64;
                            dst[5] |= ((((tx >> 40) & 0xFF) << sh) as u128) << 64;
                            dst[6] |= ((((tx >> 48) & 0xFF) << sh) as u128) << 64;
                            dst[7] |= ((((tx >> 56) & 0xFF) << sh) as u128) << 64;
                        }
                    }
                }
                iz_base += 8;
            }
            w_tile = w_end;
        }
    }

    let tail_start = full_words << 6;
    if tail_start < plane {
        cols[tail_start..plane].fill(0);
        let avail_bytes = bits.len();
        for iz in 0..sz {
            let z_bit = 1u128 << iz;
            let slice_bit_start = iz * plane;
            for xy in tail_start..plane {
                let lin = slice_bit_start + xy;
                let byte_idx = lin >> 3;
                if byte_idx >= avail_bytes {
                    break;
                }
                if (bits[byte_idx] & (1u8 << (lin & 7))) != 0 {
                    cols[xy] |= z_bit;
                }
            }
        }
    }
}

