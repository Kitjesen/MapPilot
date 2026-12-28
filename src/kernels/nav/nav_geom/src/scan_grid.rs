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

/// Bit flags on `SupportLayerCell`.
pub const SUP_VALID: u8 = 1 << 0;
pub const SUP_RAW_CENTER: u8 = 1 << 1;
pub const SUP_MULTI_LAYER: u8 = 1 << 2;
pub const SUP_AGREE2: u8 = 1 << 6;
pub const SUP_DESPIKED: u8 = 1 << 7;

/// Compact 8-byte pre-smoothed 1st-order Taylor support patch for one vertical surface layer.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SupportLayerCell {
    /// Smoothed elevation at voxel center relative to `aabb_min[2]`, quantized in 1/256 m (Q8).
    pub z_smooth_q8: i16,
    /// Discrete support voxel Z index (`0..127`) for raw or recovered layer, or `u8::MAX` if empty.
    pub raw_iz: u8,
    /// Bit flags (`SUP_VALID`, `SUP_RAW_CENTER`, `SUP_MULTI_LAYER`, `SUP_AGREE2`, `SUP_DESPIKED`).
    pub flags: u8,
    /// First-order surface slope `dz/dx` at voxel center, quantized in 1/64 m/m (Q6).
    pub gx_q6: i16,
    /// First-order surface slope `dz/dy` at voxel center, quantized in 1/64 m/m (Q6).
    pub gy_q6: i16,
}

const _: () = assert!(std::mem::size_of::<SupportLayerCell>() == 8);

/// Per-frame O(1) multi-layer 3D support + coarse obstacle cache built once per map update.
#[derive(Clone, Debug, Default)]
pub struct SupportSurfaceCache {
    pub sx: usize,
    pub sy: usize,
    pub sz: usize,
    pub bx: usize,
    pub by: usize,
    pub aabb_min_z: f64,
    pub res: f64,
    pub primary: Vec<SupportLayerCell>,
    pub extra_layers: Vec<SupportLayerCell>,
    /// Packed `(start << 7) | (len & 0x7F)` per column when multi-layer columns exist.
    pub extra_spans: Vec<u32>,
    /// Per-column `known_free` Z-bitmasks (`u128`, 1 `popcnt` per vertical air check).
    pub kf_z_cols: Vec<u128>,
    /// 4x4-column coarse Z-OR summary of `obstacle_z_cols` for ~6 ns empty-block early-out.
    pub obs_block4_z: Vec<u128>,
    pub has_kf: bool,
    body_profile: Option<BodyProfile3d>,
}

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

/// Monomorphized column-bitmask trait allowing single-register `u64` cache rebuilds for
/// `sz <= 64` (all standard 48/56-layer maps) and `u128` for `65..=128`.
trait ColMask: Copy + PartialEq + Eq {
    const ZERO: Self;
    fn from_u128(v: u128) -> Self;
    fn bit(iz: usize) -> Self;
    fn is_zero(self) -> bool;
    fn is_single_bit(self) -> bool;
    fn lowest_bit(self) -> Self;
    fn tz(self) -> usize;
    fn bitor(self, o: Self) -> Self;
    fn bitand(self, o: Self) -> Self;
    fn bitxor(self, o: Self) -> Self;
    fn bitnot(self) -> Self;
    fn shl1(self) -> Self;
    fn shr1(self) -> Self;
    fn below_bit(self) -> Self;
    fn closest_bit(self, iz_c: usize) -> Option<usize>;
}

impl ColMask for u64 {
    const ZERO: Self = 0;
    #[inline(always)] fn from_u128(v: u128) -> Self { v as u64 }
    #[inline(always)] fn bit(iz: usize) -> Self { 1u64 << iz }
    #[inline(always)] fn is_zero(self) -> bool { self == 0 }
    #[inline(always)] fn is_single_bit(self) -> bool { self != 0 && (self & (self - 1)) == 0 }
    #[inline(always)] fn lowest_bit(self) -> Self { self & self.wrapping_neg() }
    #[inline(always)] fn tz(self) -> usize { self.trailing_zeros() as usize }
    #[inline(always)] fn bitor(self, o: Self) -> Self { self | o }
    #[inline(always)] fn bitand(self, o: Self) -> Self { self & o }
    #[inline(always)] fn bitxor(self, o: Self) -> Self { self ^ o }
    #[inline(always)] fn bitnot(self) -> Self { !self }
    #[inline(always)] fn shl1(self) -> Self { self << 1 }
    #[inline(always)] fn shr1(self) -> Self { self >> 1 }
    #[inline(always)] fn below_bit(self) -> Self { self - 1 }
    #[inline(always)]
    fn closest_bit(self, iz_c: usize) -> Option<usize> {
        if self == 0 {
            return None;
        }
        if (self & (1u64 << iz_c)) != 0 {
            return Some(iz_c);
        }
        if (self & (self - 1)) == 0 {
            return Some(self.trailing_zeros() as usize);
        }
        let up_mask = if iz_c < 63 { self & (u64::MAX << (iz_c + 1)) } else { 0 };
        let dn_mask = if iz_c > 0 { self & (u64::MAX >> (64 - iz_c)) } else { 0 };
        match (
            (up_mask != 0).then(|| up_mask.trailing_zeros() as usize),
            (dn_mask != 0).then(|| 63 - dn_mask.leading_zeros() as usize),
        ) {
            (Some(u), Some(d)) => Some(if u - iz_c <= iz_c - d { u } else { d }),
            (Some(u), None) => Some(u),
            (None, Some(d)) => Some(d),
            (None, None) => None,
        }
    }
}

impl ColMask for u128 {
    const ZERO: Self = 0;
    #[inline(always)] fn from_u128(v: u128) -> Self { v }
    #[inline(always)] fn bit(iz: usize) -> Self { 1u128 << iz }
    #[inline(always)] fn is_zero(self) -> bool { self == 0 }
    #[inline(always)] fn is_single_bit(self) -> bool { self != 0 && (self & (self - 1)) == 0 }
    #[inline(always)] fn lowest_bit(self) -> Self { self & self.wrapping_neg() }
    #[inline(always)] fn tz(self) -> usize { self.trailing_zeros() as usize }
    #[inline(always)] fn bitor(self, o: Self) -> Self { self | o }
    #[inline(always)] fn bitand(self, o: Self) -> Self { self & o }
    #[inline(always)] fn bitxor(self, o: Self) -> Self { self ^ o }
    #[inline(always)] fn bitnot(self) -> Self { !self }
    #[inline(always)] fn shl1(self) -> Self { self << 1 }
    #[inline(always)] fn shr1(self) -> Self { self >> 1 }
    #[inline(always)] fn below_bit(self) -> Self { self - 1 }
    #[inline(always)]
    fn closest_bit(self, iz_c: usize) -> Option<usize> {
        closest_bit_to(self, iz_c, true)
    }
}

struct ComplexCtx<'a, M: ColMask> {
    plane: usize,
    z_rel_q8: &'a [i16; 128],
    compat_mask: &'a [M; 128],
    dz_mask: &'a [M; 128],
    res_q8: f32,
}

#[cold]
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn process_complex_cell<M: ColMask>(
    ctx: &ComplexCtx<'_, M>,
    primary: &mut [SupportLayerCell],
    extra_layers: &mut Vec<SupportLayerCell>,
    extra_spans: &mut Vec<u32>,
    col_layers: &mut [SupportLayerCell; 128],
    col: usize,
    raw: M,
    nb0: M,
    nb1: M,
    nb2: M,
    nb3: M,
    nb5: M,
    nb6: M,
    nb7: M,
    nb8: M,
    nb_or: M,
) {
    const W0_C: f32 = 1.0 / 0.65;
    const W0_1: f32 = 1.0 / 1.65;
    const W0_2: f32 = 1.0 / 2.65;
    const DW_1: f32 = 2.0 * W0_1 * W0_1;
    const DW_2: f32 = 2.0 * W0_2 * W0_2;
    const W0_LUT: [f32; 9] = [W0_2, W0_1, W0_2, W0_1, W0_C, W0_1, W0_2, W0_1, W0_2];
    const DWX_LUT: [f32; 9] = [-DW_2, 0.0, DW_2, -DW_1, 0.0, DW_1, -DW_2, 0.0, DW_2];
    const DWY_LUT: [f32; 9] = [-DW_2, -DW_1, -DW_2, 0.0, 0.0, 0.0, DW_2, DW_1, DW_2];

    let taylor_patch = |nbs: &[M; 9], ref_iz: usize, ref_bit: M| -> (i16, i16, i16) {
        let cmask = ctx.compat_mask[ref_iz];
        let bit_up = ref_bit.shl1();
        let bit_dn = ref_bit.shr1();
        let mut w_sum = 0.0_f32;
        let mut wd_sum = 0.0_f32;
        let mut gx_d = 0.0_f32;
        let mut gx_w = 0.0_f32;
        let mut gy_d = 0.0_f32;
        let mut gy_w = 0.0_f32;
        for k in 0..9 {
            let m = nbs[k].bitand(cmask);
            if m.is_zero() {
                continue;
            }
            let w = W0_LUT[k];
            let dwx = DWX_LUT[k];
            let dwy = DWY_LUT[k];
            w_sum += w;
            gx_w += dwx;
            gy_w += dwy;
            if !m.bitand(ref_bit).is_zero() {
                continue;
            }
            let has_up = !m.bitand(bit_up).is_zero();
            let has_dn = !m.bitand(bit_dn).is_zero();
            if has_up && !has_dn {
                wd_sum += w;
                gx_d += dwx;
                gy_d += dwy;
            } else if has_dn && !has_up {
                wd_sum -= w;
                gx_d -= dwx;
                gy_d -= dwy;
            } else {
                let hz_iz = if m.is_single_bit() {
                    m.tz()
                } else {
                    m.closest_bit(ref_iz).unwrap()
                };
                let dv = (hz_iz as isize - ref_iz as isize) as f32;
                wd_sum += w * dv;
                gx_d += dwx * dv;
                gy_d += dwy * dv;
            }
        }
        if w_sum <= 0.0 {
            return (ctx.z_rel_q8[ref_iz], 0, 0);
        }
        let inv_w = 1.0 / w_sum;
        let dz_v = wd_sum * inv_w;
        let z_q8 = fast_round_i16_f32((ref_iz as f32 + 0.5 + dz_v) * ctx.res_q8);
        let scale_g = inv_w * 64.0;
        let gx_q6 = fast_round_i16_f32((gx_d - dz_v * gx_w) * scale_g);
        let gy_q6 = fast_round_i16_f32((gy_d - dz_v * gy_w) * scale_g);
        (z_q8, gx_q6, gy_q6)
    };

    let nbs = [nb0, nb1, nb2, nb3, raw, nb5, nb6, nb7, nb8];
    let mut n_layers = 0usize;

    // A. Raw center layers (preserve EVERY vertical surface layer in column).
    let mut rem_raw = raw;
    while !rem_raw.is_zero() {
        let bit = rem_raw.lowest_bit();
        let iz = bit.tz();
        rem_raw = rem_raw.bitxor(bit);
        let mut flags = SUP_VALID | SUP_RAW_CENTER;
        let mut despike_iz = None;
        if iz > 0 {
            let lo_mask = ctx.dz_mask[iz].bitand(bit.below_bit());
            if !nb_or.bitand(lo_mask).is_zero() {
                let n_high = u8::from(!nb0.bitand(bit).is_zero())
                    + u8::from(!nb1.bitand(bit).is_zero())
                    + u8::from(!nb2.bitand(bit).is_zero())
                    + u8::from(!nb3.bitand(bit).is_zero())
                    + 1
                    + u8::from(!nb5.bitand(bit).is_zero())
                    + u8::from(!nb6.bitand(bit).is_zero())
                    + u8::from(!nb7.bitand(bit).is_zero())
                    + u8::from(!nb8.bitand(bit).is_zero());
                if n_high <= 2 {
                    let mut low_vals = [u8::MAX; 9];
                    let mut n_low_any = 0usize;
                    for &m in &nbs {
                        if m.bitand(bit).is_zero() {
                            if let Some(liz) = m.bitand(lo_mask).closest_bit(iz) {
                                low_vals[n_low_any] = liz as u8;
                                n_low_any += 1;
                            }
                        }
                    }
                    if n_low_any >= 5 {
                        for a in 0..n_low_any {
                            let cand = low_vals[a];
                            if low_vals[..n_low_any]
                                .iter()
                                .filter(|&&v| v == cand)
                                .count()
                                >= 5
                            {
                                despike_iz = Some(cand as usize);
                                break;
                            }
                        }
                    }
                }
            }
        }
        let (z_q8, gx_q6, gy_q6) = if let Some(low_iz) = despike_iz {
            flags |= SUP_DESPIKED;
            taylor_patch(&nbs, low_iz, M::bit(low_iz))
        } else if nb_or
            .bitand(ctx.compat_mask[iz])
            .bitand(bit.bitnot())
            .is_zero()
        {
            (ctx.z_rel_q8[iz], 0, 0)
        } else {
            taylor_patch(&nbs, iz, bit)
        };
        col_layers[n_layers] = SupportLayerCell {
            z_smooth_q8: z_q8,
            raw_iz: iz as u8,
            flags,
            gx_q6,
            gy_q6,
        };
        n_layers += 1;
    }

    // B. 3x3 tire-patch recovered layers for neighbor surfaces missing in `col`.
    let raw_near = if !raw.is_zero() {
        raw.bitor(raw.shl1()).bitor(raw.shr1())
    } else {
        M::ZERO
    };
    let mut rec_bits = nb_or.bitand(raw_near.bitnot());
    while !rec_bits.is_zero() && n_layers < 128 {
        let bit = rec_bits.lowest_bit();
        let iz_nb = bit.tz();
        rec_bits = rec_bits.bitxor(bit);
        let agree = u8::from(!nb0.bitand(bit).is_zero())
            + u8::from(!nb1.bitand(bit).is_zero())
            + u8::from(!nb2.bitand(bit).is_zero())
            + u8::from(!nb3.bitand(bit).is_zero())
            + u8::from(!nb5.bitand(bit).is_zero())
            + u8::from(!nb6.bitand(bit).is_zero())
            + u8::from(!nb7.bitand(bit).is_zero())
            + u8::from(!nb8.bitand(bit).is_zero());
        let mut flags = SUP_VALID;
        if agree >= 2 {
            flags |= SUP_AGREE2;
        }
        let (z_q8, gx_q6, gy_q6) = if nb_or
            .bitand(ctx.compat_mask[iz_nb])
            .bitand(bit.bitnot())
            .is_zero()
        {
            (ctx.z_rel_q8[iz_nb], 0, 0)
        } else {
            taylor_patch(&nbs, iz_nb, bit)
        };
        col_layers[n_layers] = SupportLayerCell {
            z_smooth_q8: z_q8,
            raw_iz: iz_nb as u8,
            flags,
            gx_q6,
            gy_q6,
        };
        n_layers += 1;
    }

    if n_layers == 0 {
        primary[col] = SupportLayerCell::default();
    } else if n_layers == 1 {
        primary[col] = col_layers[0];
    } else {
        if extra_spans.len() < ctx.plane {
            extra_spans.resize(ctx.plane, 0);
        }
        col_layers[0].flags |= SUP_MULTI_LAYER;
        primary[col] = col_layers[0];
        let start = extra_layers.len();
        let extra_cnt = (n_layers - 1).min(127);
        extra_layers.extend_from_slice(&col_layers[1..1 + extra_cnt]);
        extra_spans[col] = ((start as u32) << 7) | (extra_cnt as u32);
    }
}

impl SupportSurfaceCache {
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn build(
        grid: &ScanGrid,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
        known_free_bits: &[u8],
    ) -> Self {
        let mut cache = Self::new();
        cache.rebuild_into(grid, support_z_cols, obstacle_z_cols, known_free_bits);
        cache
    }

    #[inline(always)]
    pub fn is_valid_for(&self, g: &ScanGrid) -> bool {
        if g.size_x <= 0 || g.size_y <= 0 || g.size_z <= 0 || g.size_z > 128 {
            return false;
        }
        let (Some(profile), Some(d)) = (g.body_profile, g.body_derived) else {
            return false;
        };
        let sx = g.size_x as usize;
        let sy = g.size_y as usize;
        let sz = g.size_z as usize;
        self.sx == sx
            && self.sy == sy
            && self.sz == sz
            && self.primary.len() == sx * sy
            && self.aabb_min_z.to_bits() == g.aabb_min[2].to_bits()
            && self.res.to_bits() == d.res.to_bits()
            && self.body_profile == Some(profile)
    }

    pub fn rebuild_into(
        &mut self,
        grid: &ScanGrid,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
        known_free_bits: &[u8],
    ) {
        let Some((sx, sy, sz, plane, d)) = self.prepare_rebuild(grid, support_z_cols) else {
            return;
        };
        // 1. Transpose known_free bitmap into u128 per-column bitmasks (L1-tiled 8x8 SWAR).
        if known_free_bits.len().saturating_mul(8) >= grid.cell_count {
            build_z_cols_u128(known_free_bits, sx, sy, sz, &mut self.kf_z_cols);
            self.has_kf = self.kf_z_cols.len() == plane;
        } else {
            self.kf_z_cols.clear();
        }
        self.rebuild_layers_from_cols(d, support_z_cols, obstacle_z_cols);
    }

    /// Zero-copy `known_free` column overload avoiding Z-major bitmap transpose when the
    /// caller already holds per-column `u128` `known_free` bitmasks.
    pub fn rebuild_into_with_kf_cols(
        &mut self,
        grid: &ScanGrid,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
        kf_z_cols: &[u128],
    ) {
        let Some((_sx, _sy, _sz, plane, d)) = self.prepare_rebuild(grid, support_z_cols) else {
            return;
        };
        if kf_z_cols.len() >= plane {
            self.kf_z_cols.resize(plane, 0);
            self.kf_z_cols.copy_from_slice(&kf_z_cols[..plane]);
            self.has_kf = true;
        } else {
            self.kf_z_cols.clear();
        }
        self.rebuild_layers_from_cols(d, support_z_cols, obstacle_z_cols);
    }

    fn prepare_rebuild(
        &mut self,
        grid: &ScanGrid,
        support_z_cols: &[u128],
    ) -> Option<(usize, usize, usize, usize, BodyProfileDerived)> {
        self.extra_layers.clear();
        self.extra_spans.clear();
        self.has_kf = false;
        let sx = grid.size_x.max(0) as usize;
        let sy = grid.size_y.max(0) as usize;
        let sz = grid.size_z.max(0) as usize;
        let plane = sx.saturating_mul(sy);
        let (Some(profile), Some(d)) = (grid.body_profile, grid.body_derived) else {
            self.sx = 0;
            self.sy = 0;
            self.sz = 0;
            self.body_profile = None;
            self.primary.clear();
            self.kf_z_cols.clear();
            self.obs_block4_z.clear();
            return None;
        };
        if !grid.valid || plane == 0 || sz == 0 || sz > 128 || support_z_cols.len() < plane {
            self.sx = 0;
            self.sy = 0;
            self.sz = 0;
            self.body_profile = None;
            self.primary.clear();
            self.kf_z_cols.clear();
            self.obs_block4_z.clear();
            return None;
        }
        let bx = sx.div_ceil(4);
        let by = sy.div_ceil(4);
        self.sx = sx;
        self.sy = sy;
        self.sz = sz;
        self.bx = bx;
        self.by = by;
        self.aabb_min_z = grid.aabb_min[2];
        self.res = d.res;
        self.body_profile = Some(profile);
        Some((sx, sy, sz, plane, d))
    }

    fn rebuild_layers_from_cols(
        &mut self,
        d: BodyProfileDerived,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
    ) {
        if self.sz <= 64 {
            self.rebuild_layers_typed::<u64>(d, support_z_cols, obstacle_z_cols);
        } else {
            self.rebuild_layers_typed::<u128>(d, support_z_cols, obstacle_z_cols);
        }
    }

    fn rebuild_layers_typed<M: ColMask>(
        &mut self,
        d: BodyProfileDerived,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
    ) {
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let bx = self.bx;
        let by = self.by;
        let plane = sx * sy;

        // 2. Build 4x4-column coarse Z-OR obstacle summary.
        let bplane = bx * by;
        self.obs_block4_z.resize(bplane, 0);
        self.obs_block4_z.fill(0);
        if obstacle_z_cols.len() >= plane {
            for iy in 0..sy {
                let row = &obstacle_z_cols[iy * sx..(iy + 1) * sx];
                let brow = &mut self.obs_block4_z[(iy >> 2) * bx..((iy >> 2) + 1) * bx];
                for ix in 0..sx {
                    brow[ix >> 2] |= row[ix];
                }
            }
        }

        // 3. Precompute per-Z masks and centers once (sz <= 128).
        let mut z_rel_q8 = [0i16; 128];
        let mut compat_mask = [M::ZERO; 128];
        let mut dz_mask = [M::ZERO; 128];
        let compat_cells = ((d.compat_dz + 1e-9) * d.inv_res).floor() as usize;
        let max_dz_cells = ((d.max_dz_m + 1e-9) * d.inv_res).floor() as usize;
        let res_q8 = (d.res * 256.0) as f32;
        for iz in 0..sz {
            let z_rel = (iz as f64 + 0.5) * d.res;
            z_rel_q8[iz] = fast_round_i16(z_rel * 256.0);
            compat_mask[iz] = M::from_u128(z_range_mask_u128(
                iz.saturating_sub(compat_cells),
                (iz + compat_cells).min(sz - 1),
            ));
            dz_mask[iz] = M::from_u128(z_range_mask_u128(
                iz.saturating_sub(max_dz_cells),
                (iz + max_dz_cells).min(sz - 1),
            ));
        }

        // Every cell is written once in the streaming interior + border pass; avoid an extra
        // upfront 148 KB memset of `primary` and skip clearing `extra_spans` (guarded by SUP_MULTI_LAYER).
        let empty_cell = SupportLayerCell::default();
        if self.primary.len() != plane {
            self.primary.resize(plane, empty_cell);
        }
        let mut col_layers = [empty_cell; 128];
        let cctx = ComplexCtx {
            plane,
            z_rel_q8: &z_rel_q8,
            compat_mask: &compat_mask,
            dz_mask: &dz_mask,
            res_q8,
        };
        let primary = &mut self.primary;
        let extra_layers = &mut self.extra_layers;
        let extra_spans = &mut self.extra_spans;

        // Fast interior pass: single-register sliding 3-column window + zero-allocation shortcuts
        // for empty, flat, 1-height recovered hole, and single-bit +-1 sloped ramp columns.
        if sx >= 3 && sy >= 3 {
            for iy in 1..(sy - 1) {
                let row_off = iy * sx;
                let r_prev = &support_z_cols[(iy - 1) * sx..iy * sx];
                let r_cur = &support_z_cols[row_off..row_off + sx];
                let r_next = &support_z_cols[(iy + 1) * sx..(iy + 2) * sx];

                let (mut p0, mut p1) = (M::from_u128(r_prev[0]), M::from_u128(r_prev[1]));
                let (mut c0, mut c1) = (M::from_u128(r_cur[0]), M::from_u128(r_cur[1]));
                let (mut n0, mut n1) = (M::from_u128(r_next[0]), M::from_u128(r_next[1]));
                let mut v0 = p0.bitor(c0).bitor(n0);
                let mut v1 = p1.bitor(c1).bitor(n1);

                for ix in 1..(sx - 1) {
                    let p2 = M::from_u128(r_prev[ix + 1]);
                    let c2 = M::from_u128(r_cur[ix + 1]);
                    let n2 = M::from_u128(r_next[ix + 1]);
                    let v2 = p2.bitor(c2).bitor(n2);
                    let all_or = v0.bitor(v1).bitor(v2);
                    let col = row_off + ix;
                    if all_or.is_zero() {
                        primary[col] = empty_cell;
                    } else if c1.is_single_bit() && all_or == c1 {
                        let iz = c1.tz();
                        primary[col] = SupportLayerCell {
                            z_smooth_q8: z_rel_q8[iz],
                            raw_iz: iz as u8,
                            flags: SUP_VALID | SUP_RAW_CENTER,
                            gx_q6: 0,
                            gy_q6: 0,
                        };
                    } else if c1.is_zero() && all_or.is_single_bit() {
                        let iz_nb = all_or.tz();
                        let agree = u8::from(!p0.is_zero())
                            + u8::from(!p1.is_zero())
                            + u8::from(!p2.is_zero())
                            + u8::from(!c0.is_zero())
                            + u8::from(!c2.is_zero())
                            + u8::from(!n0.is_zero())
                            + u8::from(!n1.is_zero())
                            + u8::from(!n2.is_zero());
                        primary[col] = SupportLayerCell {
                            z_smooth_q8: z_rel_q8[iz_nb],
                            raw_iz: iz_nb as u8,
                            flags: SUP_VALID | if agree >= 2 { SUP_AGREE2 } else { 0 },
                            gx_q6: 0,
                            gy_q6: 0,
                        };
                    } else {
                        let nb_or = v0.bitor(p1).bitor(n1).bitor(v2);
                        process_complex_cell(
                            &cctx,
                            primary,
                            extra_layers,
                            extra_spans,
                            &mut col_layers,
                            col,
                            c1,
                            p0,
                            p1,
                            p2,
                            c0,
                            c2,
                            n0,
                            n1,
                            n2,
                            nb_or,
                        );
                    }
                    p0 = p1;
                    p1 = p2;
                    c0 = c1;
                    c1 = c2;
                    n0 = n1;
                    n1 = n2;
                    v0 = v1;
                    v1 = v2;
                }
            }
        }

        // Border rows/cols (or full grid when sx < 3 || sy < 3).
        let mut handle_border = |ix: usize, iy: usize| {
            let col = iy * sx + ix;
            let raw = M::from_u128(support_z_cols[col]);
            let has_up = iy > 0;
            let has_dn = iy + 1 < sy;
            let has_l = ix > 0;
            let has_r = ix + 1 < sx;
            let nb0 = if has_up && has_l { M::from_u128(support_z_cols[col - sx - 1]) } else { M::ZERO };
            let nb1 = if has_up { M::from_u128(support_z_cols[col - sx]) } else { M::ZERO };
            let nb2 = if has_up && has_r { M::from_u128(support_z_cols[col - sx + 1]) } else { M::ZERO };
            let nb3 = if has_l { M::from_u128(support_z_cols[col - 1]) } else { M::ZERO };
            let nb5 = if has_r { M::from_u128(support_z_cols[col + 1]) } else { M::ZERO };
            let nb6 = if has_dn && has_l { M::from_u128(support_z_cols[col + sx - 1]) } else { M::ZERO };
            let nb7 = if has_dn { M::from_u128(support_z_cols[col + sx]) } else { M::ZERO };
            let nb8 = if has_dn && has_r { M::from_u128(support_z_cols[col + sx + 1]) } else { M::ZERO };
            let nb_or = nb0.bitor(nb1).bitor(nb2).bitor(nb3).bitor(nb5).bitor(nb6).bitor(nb7).bitor(nb8);
            if raw.is_zero() && nb_or.is_zero() {
                primary[col] = empty_cell;
                return;
            }
            if raw.is_single_bit() && nb_or.bitand(raw.bitnot()).is_zero() {
                let iz = raw.tz();
                primary[col] = SupportLayerCell {
                    z_smooth_q8: z_rel_q8[iz],
                    raw_iz: iz as u8,
                    flags: SUP_VALID | SUP_RAW_CENTER,
                    gx_q6: 0,
                    gy_q6: 0,
                };
            } else {
                process_complex_cell(
                    &cctx,
                    primary,
                    extra_layers,
                    extra_spans,
                    &mut col_layers,
                    col,
                    raw,
                    nb0,
                    nb1,
                    nb2,
                    nb3,
                    nb5,
                    nb6,
                    nb7,
                    nb8,
                    nb_or,
                );
            }
        };
        if sx < 3 || sy < 3 {
            for iy in 0..sy {
                for ix in 0..sx {
                    handle_border(ix, iy);
                }
            }
        } else {
            for ix in 0..sx {
                handle_border(ix, 0);
                handle_border(ix, sy - 1);
            }
            for iy in 1..(sy - 1) {
                handle_border(0, iy);
                handle_border(sx - 1, iy);
            }
        }
    }

    #[inline(always)]
    fn extra_slice(&self, col: usize) -> &[SupportLayerCell] {
        let span = self.extra_spans[col];
        let start = (span >> 7) as usize;
        let len = (span & 0x7F) as usize;
        &self.extra_layers[start..start + len]
    }
}

/// Oriented 3D box supporting exact 15-axis OBB-vs-AABB SAT intersection.
#[derive(Clone, Copy)]
struct Obb3d {
    center: [f64; 3],
    half: [f64; 3],
    ex: [f64; 3],
    ey: [f64; 3],
    ez: [f64; 3],
    aex: [f64; 3],
    aey: [f64; 3],
    aez: [f64; 3],
    world_ext: [f64; 3],
}

impl Obb3d {
    #[inline(always)]
    fn new(center: [f64; 3], half: [f64; 3], ex: [f64; 3], ey: [f64; 3], ez: [f64; 3]) -> Self {
        let aex = [ex[0].abs(), ex[1].abs(), ex[2].abs()];
        let aey = [ey[0].abs(), ey[1].abs(), ey[2].abs()];
        let aez = [ez[0].abs(), ez[1].abs(), ez[2].abs()];
        let world_ext = [
            half[0] * aex[0] + half[1] * aey[0] + half[2] * aez[0],
            half[0] * aex[1] + half[1] * aey[1] + half[2] * aez[1],
            half[0] * aex[2] + half[1] * aey[2] + half[2] * aez[2],
        ];
        Self { center, half, ex, ey, ez, aex, aey, aez, world_ext }
    }

    #[inline(always)]
    fn bounds(&self) -> ([f64; 3], [f64; 3]) {
        (
            [
                self.center[0] - self.world_ext[0],
                self.center[1] - self.world_ext[1],
                self.center[2] - self.world_ext[2],
            ],
            [
                self.center[0] + self.world_ext[0],
                self.center[1] + self.world_ext[1],
                self.center[2] + self.world_ext[2],
            ],
        )
    }

    /// Exact 15-axis 3D OBB-vs-AABB separating axis test (3 world + 3 OBB + 9 edge cross axes).
    #[inline(always)]
    fn intersects_aabb(&self, c: [f64; 3], h: [f64; 3]) -> bool {
        let tx = c[0] - self.center[0];
        if tx.abs() > self.world_ext[0] + h[0] + CONTACT_EPSILON {
            return false;
        }
        let ty = c[1] - self.center[1];
        if ty.abs() > self.world_ext[1] + h[1] + CONTACT_EPSILON {
            return false;
        }
        let tz = c[2] - self.center[2];
        if tz.abs() > self.world_ext[2] + h[2] + CONTACT_EPSILON {
            return false;
        }
        if (tx * self.ex[0] + ty * self.ex[1] + tz * self.ex[2]).abs()
            > self.half[0] + h[0] * self.aex[0] + h[1] * self.aex[1] + h[2] * self.aex[2] + CONTACT_EPSILON
        {
            return false;
        }
        if (tx * self.ey[0] + ty * self.ey[1] + tz * self.ey[2]).abs()
            > self.half[1] + h[0] * self.aey[0] + h[1] * self.aey[1] + h[2] * self.aey[2] + CONTACT_EPSILON
        {
            return false;
        }
        if (tx * self.ez[0] + ty * self.ez[1] + tz * self.ez[2]).abs()
            > self.half[2] + h[0] * self.aez[0] + h[1] * self.aez[1] + h[2] * self.aez[2] + CONTACT_EPSILON
        {
            return false;
        }
        // 9 edge cross-product axes: world_i x e_j.
        macro_rules! sep {
            ($proj:expr, $r_obb:expr, $r_aabb:expr) => {
                if ($proj).abs() > ($r_obb) + ($r_aabb) + CONTACT_EPSILON {
                    return false;
                }
            };
        }
        sep!(-ty * self.ex[2] + tz * self.ex[1], self.half[1] * self.aez[0] + self.half[2] * self.aey[0], h[1] * self.aex[2] + h[2] * self.aex[1]);
        sep!(-ty * self.ey[2] + tz * self.ey[1], self.half[0] * self.aez[0] + self.half[2] * self.aex[0], h[1] * self.aey[2] + h[2] * self.aey[1]);
        sep!(-ty * self.ez[2] + tz * self.ez[1], self.half[0] * self.aey[0] + self.half[1] * self.aex[0], h[1] * self.aez[2] + h[2] * self.aez[1]);
        sep!(tx * self.ex[2] - tz * self.ex[0], self.half[1] * self.aez[1] + self.half[2] * self.aey[1], h[0] * self.aex[2] + h[2] * self.aex[0]);
        sep!(tx * self.ey[2] - tz * self.ey[0], self.half[0] * self.aez[1] + self.half[2] * self.aex[1], h[0] * self.aey[2] + h[2] * self.aey[0]);
        sep!(tx * self.ez[2] - tz * self.ez[0], self.half[0] * self.aey[1] + self.half[1] * self.aex[1], h[0] * self.aez[2] + h[2] * self.aez[0]);
        sep!(-tx * self.ex[1] + ty * self.ex[0], self.half[1] * self.aez[2] + self.half[2] * self.aey[2], h[0] * self.aex[1] + h[1] * self.aex[0]);
        sep!(-tx * self.ey[1] + ty * self.ey[0], self.half[0] * self.aez[2] + self.half[2] * self.aex[2], h[0] * self.aey[1] + h[1] * self.aey[0]);
        sep!(-tx * self.ez[1] + ty * self.ez[0], self.half[0] * self.aey[2] + self.half[1] * self.aex[2], h[0] * self.aez[1] + h[1] * self.aez[0]);
        true
    }
}

#[derive(Clone, Copy)]
pub struct ScanGridView<'a> {
    pub grid: &'a ScanGrid,
    pub bits: ScanBitmaps<'a>,
    pub support_bits: &'a [u8],
    pub obstacle_bits: &'a [u8],
    pub known_free_bits: &'a [u8],
    pub support_z_cols: &'a [u128],
    pub obstacle_z_cols: &'a [u128],
    pub support_cache: Option<&'a SupportSurfaceCache>,
}

impl<'a> ScanGridView<'a> {
    #[inline]
    pub fn with_surface_layers(
        mut self,
        support_bits: &'a [u8],
        obstacle_bits: &'a [u8],
        known_free_bits: &'a [u8],
    ) -> Self {
        self.support_bits = support_bits;
        self.obstacle_bits = obstacle_bits;
        self.known_free_bits = known_free_bits;
        self
    }

    #[inline]
    pub fn with_surface_layer_cols(
        mut self,
        support_z_cols: &'a [u128],
        obstacle_z_cols: &'a [u128],
    ) -> Self {
        self.support_z_cols = support_z_cols;
        self.obstacle_z_cols = obstacle_z_cols;
        self
    }

    #[inline]
    pub fn with_support_cache(mut self, cache: &'a SupportSurfaceCache) -> Self {
        self.support_cache = Some(cache);
        self
    }

    /// Zero-trig version of `has_step_deviation` accepting precomputed planning-frame `(cy, sy)`.
    #[inline]
    pub fn has_step_deviation_sc(
        &self,
        xy: [f64; 2],
        cy: f64,
        sy: f64,
        sp: SupportPose3d,
        ref_base_z: f64,
    ) -> bool {
        let res = self.grid.effective_resolution();
        let tr = self
            .grid
            .body_profile
            .map_or(0.20, |p| p.track_half_m.max(0.10));
        let (z_thr, ang_thr) = if res > 0.055 {
            (
                (res + 0.02).max(0.08),
                ((res / (2.0 * tr)).atan() + 0.02).clamp(0.14, 0.24),
            )
        } else {
            (0.08, 0.14)
        };
        if (sp.base_z - ref_base_z).abs() >= z_thr
            || sp.pitch.abs() >= ang_thr
            || sp.roll.abs() >= ang_thr
        {
            return true;
        }
        let Some(profile) = self.grid.body_profile else {
            return false;
        };
        let g = self.grid;
        let sx = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let sz = g.size_z as usize;
        let plane = sx * sy_u;
        if sz == 0 || sz > 128 || self.support_z_cols.len() < plane {
            return false;
        }
        let gp = if g.gfp_identity {
            [xy[0], xy[1], ref_base_z]
        } else {
            g.to_grid_point([xy[0], xy[1], ref_base_z])
        };
        let floor_z = gp[2] - profile.support_height_m;
        let z_lo_r = g.axes[2].index(floor_z + 0.10);
        let z_hi_r = g.axes[2].index(floor_z + profile.max_step_height_m + 0.08);
        if z_hi_r < 0 || z_lo_r >= sz as i64 || z_lo_r > z_hi_r {
            return false;
        }
        let z_mask = z_range_mask_u128(
            z_lo_r.clamp(0, sz as i64 - 1) as usize,
            z_hi_r.clamp(0, sz as i64 - 1) as usize,
        );
        let (syaw, cyaw) = if g.gfp_identity {
            (sy, cy)
        } else {
            (
                sy * g.grid_from_planning_cos + cy * g.grid_from_planning_sin,
                cy * g.grid_from_planning_cos - sy * g.grid_from_planning_sin,
            )
        };
        let wb = profile.wheelbase_half_m.max(0.15);
        for ox in [0.0, wb, -wb] {
            let ix = g.axes[0].index(gp[0] + ox * cyaw);
            let iy = g.axes[1].index(gp[1] + ox * syaw);
            if ix >= 0
                && ix < sx as i64
                && iy >= 0
                && iy < sy_u as i64
                && (self.support_z_cols[(iy as usize) * sx + (ix as usize)] & z_mask) != 0
            {
                return true;
            }
        }
        false
    }

    /// True when 4-wheel support deviates from flat `ref_base_z` or an elevated step
    /// sits along the chassis centerline between left/right wheels.
    #[inline]
    pub fn has_step_deviation(
        &self,
        xy: [f64; 2],
        yaw: f64,
        sp: SupportPose3d,
        ref_base_z: f64,
    ) -> bool {
        let res = self.grid.effective_resolution();
        let tr = self
            .grid
            .body_profile
            .map_or(0.20, |p| p.track_half_m.max(0.10));
        let (z_thr, ang_thr) = if res > 0.055 {
            (
                (res + 0.02).max(0.08),
                ((res / (2.0 * tr)).atan() + 0.02).clamp(0.14, 0.24),
            )
        } else {
            (0.08, 0.14)
        };
        if (sp.base_z - ref_base_z).abs() >= z_thr
            || sp.pitch.abs() >= ang_thr
            || sp.roll.abs() >= ang_thr
        {
            return true;
        }
        let (sy, cy) = yaw.sin_cos();
        self.has_step_deviation_sc(xy, cy, sy, sp, ref_base_z)
    }

    #[inline]
    pub fn has_surface_layers(&self) -> bool {
        let req = self.grid.cell_count.div_ceil(8);
        req > 0 && self.support_bits.len() >= req && self.obstacle_bits.len() >= req
    }

    #[inline]
    pub fn cylinder_occupancy(&self, center: [f64; 3], yaw: f64) -> i32 {
        self.grid.cylinder_occupancy(self.bits, center, yaw)
    }

    #[inline]
    pub fn cylinder_occupancy_pitched(
        &self,
        center: [f64; 3],
        yaw: f64,
        cos_yaw: f64,
        sin_yaw: f64,
        z_half_delta: f64,
    ) -> i32 {
        self.grid
            .cylinder_occupancy_pitched(self.bits, center, yaw, cos_yaw, sin_yaw, z_half_delta)
    }

    #[inline]
    pub fn surface_cylinder_occupancy_pitched(
        &self,
        center: [f64; 3],
        yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> i32 {
        self.grid.surface_cylinder_occupancy_pitched(
            self.bits,
            center,
            yaw,
            pose_pitch,
            support_height_m,
        )
    }

    #[inline]
    pub fn flat_occ_z_plane(&self, z_planning: f64) -> Option<usize> {
        self.grid.flat_occ_z_plane(self.bits, z_planning)
    }

    #[inline(always)]
    pub fn cylinder_occupancy_flat(
        &self,
        x: f64,
        y: f64,
        ox: f64,
        oy: f64,
        z_plane_off: usize,
    ) -> i32 {
        self.grid
            .cylinder_occupancy_flat(self.bits.inflated, x, y, ox, oy, z_plane_off)
    }

    #[inline]
    pub fn inflated_occupancy(&self, center: [f64; 3], yaw: f64) -> i32 {
        self.grid.inflated_occupancy(self.bits, center, yaw)
    }

    #[inline]
    pub fn inflate_occupancy_segment(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        self.grid
            .inflate_occupancy_segment(self.bits, start, start_yaw, end, end_yaw)
    }

    #[inline]
    pub fn segment_inflated_occupancy(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        self.grid
            .segment_inflated_occupancy(self.bits, start, start_yaw, end, end_yaw)
    }

    #[inline]
    pub fn prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> bool {
        self.grid
            .prediction_intersects(start, start_yaw, end, end_yaw)
    }

    #[inline]
    pub fn prediction_intersects_surface(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> bool {
        self.grid.prediction_intersects_surface(
            self.bits,
            start,
            start_yaw,
            end,
            end_yaw,
            pose_pitch,
            support_height_m,
        )
    }

    #[inline]
    pub fn cylinder_offset(&self) -> f64 {
        self.grid.cylinder_offset()
    }

    #[inline]
    pub fn boundary_departure_free(
        &self,
        start_pos: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
    ) -> bool {
        self.grid
            .boundary_departure_free(self.bits, start_pos, start_yaw, end)
    }

    #[inline]
    pub fn boundary_departure_free_surface(
        &self,
        start_pos: [f64; 3],
        start_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        end: [f64; 3],
    ) -> bool {
        self.grid.boundary_departure_free_surface(
            self.bits,
            start_pos,
            start_yaw,
            pitch,
            support_height_m,
            end,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        if self.has_surface_layers() {
            if let Some(bp) = self.grid.body_profile {
                return self.braking_occupancy_full_body(
                    body_pos,
                    body_yaw,
                    0.0,
                    bp.support_height_m,
                    vx,
                    vy,
                    wz,
                    reaction_s,
                    linear_decel,
                    yaw_decel,
                );
            }
        }
        self.grid.braking_occupancy(
            self.bits,
            body_pos,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        if self.has_surface_layers() {
            if let Some(bp) = self.grid.body_profile {
                return self.braking_scale_full_body(
                    body_pos,
                    body_yaw,
                    0.0,
                    bp.support_height_m,
                    vx,
                    vy,
                    wz,
                    reaction_s,
                    linear_decel,
                    yaw_decel,
                );
            }
        }
        self.grid.braking_scale(
            self.bits,
            body_pos,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_pitched(
        &self,
        pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        if !pitch.is_finite() {
            return -1;
        }
        if self.has_surface_layers() && self.grid.body_profile.is_some() {
            return self.braking_occupancy_full_body(
                pos,
                yaw,
                pitch,
                support_height_m,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            );
        }
        self.grid.braking_occupancy_pitched(
            self.bits,
            pos,
            yaw,
            pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_pitched_split(
        &self,
        pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> (i32, i32) {
        if !pitch.is_finite() {
            return (-1, 0);
        }
        if self.has_surface_layers() && self.grid.body_profile.is_some() {
            return self.braking_occupancy_full_body_impl(
                pos,
                yaw,
                pitch,
                support_height_m,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
                true,
            );
        }
        self.grid.braking_occupancy_pitched_split(
            self.bits,
            pos,
            yaw,
            pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale_pitched(
        &self,
        pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        if !pitch.is_finite() {
            return 0.0;
        }
        if self.has_surface_layers() && self.grid.body_profile.is_some() {
            return self.braking_scale_full_body(
                pos,
                yaw,
                pitch,
                support_height_m,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            );
        }
        self.grid.braking_scale_pitched(
            self.bits,
            pos,
            yaw,
            pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    /// An operator twist has no prevalidated path. Include the measured bumper
    /// sweep on level ground, and retain the terrain-following check on stairs.
    #[allow(clippy::too_many_arguments)]
    pub fn direct_braking_occupancy(
        &self,
        pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        if self.has_surface_layers() && self.grid.body_profile.is_some() {
            return self.braking_occupancy_full_body(
                pos, yaw, pitch, support_height_m, vx, vy, wz, reaction_s, linear_decel, yaw_decel,
            );
        }
        if !pitch.is_finite() || pitch.abs() > 0.08 {
            return self.braking_occupancy_pitched(
                pos, yaw, pitch, support_height_m, vx, vy, wz, reaction_s, linear_decel, yaw_decel,
            );
        }
        self.grid.braking_occupancy_impl(
            self.bits, pos, yaw, self.grid.turn_box, vx, vy, wz, reaction_s, linear_decel,
            yaw_decel,
        )
    }

    /// Check the configured OBB footprint against measured 3D voxels and no-go regions.
    fn box_sweep_clear(&self, pos: [f64; 3], yaw: f64, end: [f64; 3], end_yaw: f64) -> bool {
        let Some(obb) = self.grid.turn_box else {
            return true;
        };
        if !self.grid.check_obstacle && self.grid.no_go_boxes.is_empty() {
            return true;
        }
        if self.grid.check_obstacle && !self.grid.has_measured_storage(self.bits) {
            return false;
        }
        if self.grid.no_go_boxes.is_empty() && self.empty_sweep_volume(pos, end, obb) {
            return true;
        }
        self.grid
            .obb_sweep_occupancy(self.bits, obb, pos, yaw, end, end_yaw)
            == 0
    }

    // Coarse AABB pre-check across all sampled orientations including half-step padding.
    fn empty_sweep_volume(&self, pos: [f64; 3], end: [f64; 3], obb: ObbBox) -> bool {
        let g = self.grid;
        let a = g.to_grid_point(pos);
        let b = g.to_grid_point(end);
        let r = obb.sweep_radius() + BODY_SWEEP_SPACING_M;
        let pad = 0.5 * BODY_SWEEP_SPACING_M + CONTACT_EPSILON;
        let lo = [
            a[0].min(b[0]) - r,
            a[1].min(b[1]) - r,
            a[2].min(b[2]) + obb.center[2] - obb.half_size[2] - pad,
        ];
        let hi = [
            a[0].max(b[0]) + r,
            a[1].max(b[1]) + r,
            a[2].max(b[2]) + obb.center[2] + obb.half_size[2] + pad,
        ];
        let mut first = [0usize; 3];
        let mut last = [0usize; 3];
        let dims = [g.size_x as usize, g.size_y as usize, g.size_z as usize];
        for i in 0..3 {
            if lo[i] <= g.aabb_min[i] || hi[i] >= g.aabb_max[i] {
                return false;
            }
            first[i] = g.axes[i].index(lo[i]) as usize;
            last[i] = g.axes[i].index(hi[i]) as usize;
            if last[i] >= dims[i] || first[i] > last[i] {
                return false;
            }
        }
        for iz in first[2]..=last[2] {
            for iy in first[1]..=last[1] {
                let row = (iz * dims[1] + iy) * dims[0];
                let bytes = &self.bits.measured[(row + first[0]) / 8..=(row + last[0]) / 8];
                if bytes.iter().any(|&b| b != 0)
                    && (first[0]..=last[0])
                        .any(|x| ScanGrid::measured_linear(self.bits.measured, row + x))
                {
                    return false;
                }
            }
        }
        true
    }

    /// True when a symmetric platform turn box is attached (enables turn-shift & hit refinement).
    #[inline]
    pub fn has_turn_box(&self) -> bool {
        self.grid.turn_box.is_some_and(|b| !b.is_offset_xy())
    }

    /// 3D turn clearance check; uses classified 3D full-body obstacle layers when available so
    /// stair treads in `support_bits` never falsely block turns, falling back to raw twin-cylinder
    /// and box sweeps otherwise.
    pub fn turn_clear(&self, pos: [f64; 3], yaw: f64, target_yaw: f64) -> bool {
        self.turn_clear_horizon(pos, yaw, target_yaw, 0.0)
    }

    /// 3D turn clearance check with spatiotemporal dynamic prediction checking over
    /// `[0.0, duration_s.clamp(0.0, 2.0)]`. Skips prediction checks when none exist.
    pub fn turn_clear_horizon(
        &self,
        pos: [f64; 3],
        start_yaw: f64,
        end_yaw: f64,
        duration_s: f64,
    ) -> bool {
        if !self.grid.valid()
            || !finite_vec3(pos)
            || !start_yaw.is_finite()
            || !end_yaw.is_finite()
            || !duration_s.is_finite()
        {
            return false;
        }
        let end_t = duration_s.clamp(0.0, 2.0);
        let delta = normalize_angle(end_yaw - start_yaw);
        const MAX_SUBSTEP_RAD: f64 = 0.25;
        let steps = ((delta.abs() / MAX_SUBSTEP_RAD).ceil() as i32).max(1);
        let check_dyn = self.grid.check_obstacle && !self.grid.predictions.is_empty();
        if self.has_surface_layers() && self.grid.body_profile().is_some() {
            let (mut cur_z, mut cur_pitch, mut cur_roll) = match self
                .query_4wheel_support_pitched([pos[0], pos[1]], start_yaw, pos[2], 0.0)
            {
                SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                _ => (pos[2], 0.0, 0.0),
            };
            let mut prev_z = cur_z;
            let mut prev_yaw = start_yaw;
            let mut prev_rf = [cur_z, cur_z];
            for i in 0..=steps {
                let sample_yaw = if i == steps {
                    end_yaw
                } else {
                    start_yaw + delta * (i as f64) / (steps as f64)
                };
                match self.query_4wheel_support_pitched(
                    [pos[0], pos[1]],
                    sample_yaw,
                    cur_z,
                    cur_pitch,
                ) {
                    SupportQuery::Supported(sp) => {
                        cur_z = sp.base_z;
                        cur_pitch = sp.pitch;
                        cur_roll = sp.roll;
                    }
                    SupportQuery::Unobserved => {}
                    SupportQuery::Blocked => return false,
                }
                let p = [pos[0], pos[1], cur_z];
                if self.full_body_occupancy_3d(p, sample_yaw, cur_pitch, cur_roll) != 0 {
                    return false;
                }
                if check_dyn {
                    let dz = self.grid.cylinder_offset * cur_pitch.sin();
                    let cur_rf = [cur_z - dz, cur_z + dz];
                    if i > 0 {
                        let t0 = end_t * ((i - 1) as f64) / (steps as f64);
                        let t1 = end_t * (i as f64) / (steps as f64);
                        if self.grid.timed_prediction_intersects_pitched(
                            [pos[0], pos[1], prev_z],
                            prev_yaw,
                            prev_rf,
                            p,
                            sample_yaw,
                            cur_rf,
                            t0,
                            t1,
                        ) {
                            return false;
                        }
                    }
                    prev_z = cur_z;
                    prev_yaw = sample_yaw;
                    prev_rf = cur_rf;
                }
            }
            return true;
        }
        let mut prev_yaw = start_yaw;
        for i in 1..=steps {
            let t0 = end_t * ((i - 1) as f64) / (steps as f64);
            let t1 = end_t * (i as f64) / (steps as f64);
            let next_yaw = if i == steps {
                end_yaw
            } else {
                start_yaw + delta * (i as f64) / (steps as f64)
            };
            if self
                .grid
                .measured_segment_occupancy(self.bits, pos, prev_yaw, pos, next_yaw)
                != 0
            {
                return false;
            }
            if check_dyn
                && self
                    .grid
                    .timed_prediction_intersects(pos, prev_yaw, pos, next_yaw, t0, t1)
            {
                return false;
            }
            prev_yaw = next_yaw;
        }
        self.box_sweep_clear(pos, start_yaw, pos, end_yaw)
    }

    /// Checks whether observed measured floor voxels exist beneath `(pos[0], pos[1])`
    /// (±0.15 m XY) within `[pos[2] - support_height_m - 0.25, pos[2] - support_height_m + 0.25]`.
    pub fn has_ground_support(&self, pos: [f64; 3], support_height_m: f64) -> bool {
        if !self.grid.valid()
            || !self.grid.collision_valid
            || !finite_vec3(pos)
            || !support_height_m.is_finite()
            || support_height_m <= 0.05
            || self.grid.size_x <= 0
            || self.grid.size_y <= 0
            || self.grid.size_z <= 0
            || self.bits.measured.is_empty()
        {
            return false;
        }
        let gp = self.grid.to_grid_point(pos);
        let ix0 = self.grid.axes[0].index(gp[0] - 0.15).max(0);
        let ix1 = self.grid.axes[0]
            .index(gp[0] + 0.15)
            .min(self.grid.size_x as i64 - 1);
        let iy0 = self.grid.axes[1].index(gp[1] - 0.15).max(0);
        let iy1 = self.grid.axes[1]
            .index(gp[1] + 0.15)
            .min(self.grid.size_y as i64 - 1);
        let floor_z = gp[2] - support_height_m;
        let iz0 = self.grid.axes[2].index(floor_z - 0.25).max(0);
        let iz1 = self.grid.axes[2]
            .index(floor_z + 0.25)
            .min(self.grid.size_z as i64 - 1);
        if ix0 > ix1 || iy0 > iy1 || iz0 > iz1 {
            return false;
        }
        let sx = self.grid.size_x as usize;
        let sy = self.grid.size_y as usize;
        let plane = sx * sy;
        for iz in (iz0 as usize)..=(iz1 as usize) {
            let z_off = iz * plane;
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row_off = z_off + iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    if ScanGrid::measured_linear(self.bits.measured, row_off + ix) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// True when `pos` (in planning frame) falls inside the local 3D grid AABB.
    #[inline]
    pub fn contains_point(&self, pos: [f64; 3]) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) {
            return false;
        }
        let gp = self.grid.to_grid_point(pos);
        gp[0] >= self.grid.aabb_min_eps[0]
            && gp[0] <= self.grid.aabb_max_eps[0]
            && gp[1] >= self.grid.aabb_min_eps[1]
            && gp[1] <= self.grid.aabb_max_eps[1]
            && gp[2] >= self.grid.aabb_min_eps[2]
            && gp[2] <= self.grid.aabb_max_eps[2]
    }

    /// True when the local measured grid has observed ground directly below `pos`
    /// at least `min_drop_m` lower than the expected floor (`pos[2] - support_height_m`),
    /// proving `pos` is mid-air above a lower surface rather than in an unobserved zone.
    pub fn has_lower_surface_below(
        &self,
        pos: [f64; 3],
        support_height_m: f64,
        min_drop_m: f64,
    ) -> bool {
        if !self.grid.valid()
            || !self.grid.collision_valid
            || !finite_vec3(pos)
            || !support_height_m.is_finite()
            || support_height_m <= 0.05
            || !min_drop_m.is_finite()
            || min_drop_m <= 0.0
            || self.grid.size_x <= 0
            || self.grid.size_y <= 0
            || self.grid.size_z <= 0
            || self.bits.measured.is_empty()
        {
            return false;
        }
        let gp = self.grid.to_grid_point(pos);
        let expected_floor_z = gp[2] - support_height_m;
        if gp[0] < self.grid.aabb_min[0]
            || gp[0] > self.grid.aabb_max[0]
            || gp[1] < self.grid.aabb_min[1]
            || gp[1] > self.grid.aabb_max[1]
            || expected_floor_z < self.grid.aabb_min[2]
            || expected_floor_z > self.grid.aabb_max[2]
        {
            return false;
        }
        // Solid floor at the current level means the robot stands on an upper floor or
        // landing rather than mid-air over a lower drop-off.
        if self.has_ground_support(pos, support_height_m) {
            return false;
        }
        let ix0 = self.grid.axes[0].index(gp[0] - 0.15).max(0);
        let ix1 = self.grid.axes[0]
            .index(gp[0] + 0.15)
            .min(self.grid.size_x as i64 - 1);
        let iy0 = self.grid.axes[1].index(gp[1] - 0.15).max(0);
        let iy1 = self.grid.axes[1]
            .index(gp[1] + 0.15)
            .min(self.grid.size_y as i64 - 1);
        let iz_hi = self.grid.axes[2]
            .index(expected_floor_z - min_drop_m)
            .min(self.grid.size_z as i64 - 1);
        if ix0 > ix1 || iy0 > iy1 || iz_hi < 0 {
            return false;
        }
        let sx = self.grid.size_x as usize;
        let sy = self.grid.size_y as usize;
        let plane = sx * sy;
        for iz in 0..=(iz_hi as usize) {
            let z_off = iz * plane;
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row_off = z_off + iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    if ScanGrid::measured_linear(self.bits.measured, row_off + ix) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// True if measured obstacle voxels lie along the sensor-to-floor sightline from `from`
    /// to `to`'s floor footprint (handles both flat/descending low-obstacle shadows without
    /// overhead lintels masking drop-offs, and ascending stair/mezzanine sightline occlusion).
    pub fn ray_occluded(&self, from: [f64; 3], to: [f64; 3], support_height_m: f64) -> bool {
        if !self.grid.valid()
            || !self.grid.collision_valid
            || !finite_vec3(from)
            || !finite_vec3(to)
            || !support_height_m.is_finite()
            || self.bits.measured.is_empty()
            || self.grid.size_x <= 0
            || self.grid.size_y <= 0
            || self.grid.size_z <= 0
        {
            return false;
        }
        let dist_xy = (to[0] - from[0]).hypot(to[1] - from[1]);
        if dist_xy <= 0.22 {
            return false;
        }
        let target_floor_z = to[2] - support_height_m.max(0.05);
        let start_d = 0.12_f64;
        let end_d = dist_xy - 0.08;
        let step = self.grid.resolution.max(0.05);
        let samples = ((end_d - start_d) / step).ceil().max(1.0) as usize;
        let sx = self.grid.size_x as usize;
        let sy = self.grid.size_y as usize;
        let sz = self.grid.size_z as i64;
        let plane = sx * sy;
        for i in 0..=samples {
            let d = start_d + (end_d - start_d) * (i as f64) / (samples as f64);
            let t = d / dist_xy;
            let ray_z = from[2] + t * (target_floor_z - from[2]);
            let (z_lo, z_hi) = if target_floor_z > from[2] {
                (
                    (ray_z - 0.10).max(from[2] + 0.05),
                    (ray_z + 0.10).min(target_floor_z - 0.05),
                )
            } else {
                (
                    (ray_z - 0.10).max(target_floor_z + 0.08),
                    (ray_z + 0.10).min(from[2] + 0.05),
                )
            };
            if z_lo > z_hi {
                continue;
            }
            let p = [
                from[0] + t * (to[0] - from[0]),
                from[1] + t * (to[1] - from[1]),
                ray_z,
            ];
            let gp = self.grid.to_grid_point(p);
            let ix = self.grid.axes[0].index(gp[0]);
            let iy = self.grid.axes[1].index(gp[1]);
            if ix < 0 || ix >= sx as i64 || iy < 0 || iy >= sy as i64 {
                continue;
            }
            let g_lo = self.grid.to_grid_point([p[0], p[1], z_lo])[2];
            let g_hi = self.grid.to_grid_point([p[0], p[1], z_hi])[2];
            let iz0 = self.grid.axes[2].index(g_lo).max(0);
            let iz1 = self.grid.axes[2].index(g_hi).min(sz - 1);
            if iz0 > iz1 {
                continue;
            }
            let xy_off = (iy as usize) * sx + (ix as usize);
            for iz in (iz0 as usize)..=(iz1 as usize) {
                if ScanGrid::measured_linear(self.bits.measured, iz * plane + xy_off) {
                    return true;
                }
            }
        }
        false
    }

    #[inline]
    pub fn pose_clear(&self, pos: [f64; 3], yaw: f64) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) || !yaw.is_finite() {
            return false;
        }
        if self.has_surface_layers() && self.grid.body_profile().is_some() {
            let (z, pitch, roll) =
                match self.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], 0.0) {
                    SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                    SupportQuery::Unobserved => (pos[2], 0.0, 0.0),
                    SupportQuery::Blocked => return false,
                };
            let p = [pos[0], pos[1], z];
            if self.grid.check_obstacle && !self.grid.predictions.is_empty() {
                let dz = self.grid.cylinder_offset * pitch.sin();
                let z_rf = [z - dz, z + dz];
                if self.grid.timed_prediction_intersects_pitched(
                    p, yaw, z_rf, p, yaw, z_rf, 0.0, 0.0,
                ) {
                    return false;
                }
            }
            return self.full_body_occupancy_3d(p, yaw, pitch, roll) == 0;
        }
        self.inflated_occupancy(pos, yaw) == 0 && self.cylinder_occupancy(pos, yaw) == 0
    }

    #[inline]
    pub fn follow_surface_z(
        &self,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
    ) -> f64 {
        self.grid
            .follow_surface_z(self.bits, x, y, ref_z, support_height_m, max_dz)
    }

    #[inline]
    pub fn estimate_forward_pitch(
        &self,
        pos: [f64; 3],
        heading: f64,
        support_height_m: f64,
    ) -> f64 {
        if self.has_surface_layers() {
            // Prefer classified multi-level stair/ramp support before raw `bits.measured`
            // probing, kept near the wheelbase nose so flat landings do not tilt prematurely.
            if let Some(p) = self
                .tread_ahead(pos, heading, 0.0, 0.70, true)
                .filter(|&p| p > 0.08)
            {
                return p;
            }
            if let Some(p) = self
                .tread_ahead(pos, heading, 0.0, 0.75, false)
                .filter(|&p| p < -0.08)
            {
                return p;
            }
        }
        self.grid
            .estimate_forward_pitch(self.bits, pos, heading, support_height_m)
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn follow_surface_z_probed(
        &self,
        x: f64,
        y: f64,
        yaw: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
        step_fwd_m: f64,
        pitch: f64,
    ) -> (f64, i8) {
        self.grid.follow_surface_z_probed(
            self.bits,
            x,
            y,
            yaw,
            ref_z,
            support_height_m,
            max_dz,
            step_fwd_m,
            pitch,
        )
    }

    #[inline]
    #[allow(clippy::too_many_arguments)]
    pub fn follow_surface_z_pitched(
        &self,
        x: f64,
        y: f64,
        yaw: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
        step_fwd_m: f64,
        pitch: f64,
    ) -> f64 {
        self.follow_surface_z_probed(x, y, yaw, ref_z, support_height_m, max_dz, step_fwd_m, pitch)
            .0
    }

    pub fn query_4wheel_support_pitched(
        &self,
        xy: [f64; 2],
        yaw: f64,
        ref_base_z: f64,
        ref_pitch: f64,
    ) -> SupportQuery {
        if !yaw.is_finite() {
            return SupportQuery::Blocked;
        }
        let (sy, cy) = yaw.sin_cos();
        let ref_pitch_sin = if ref_pitch.is_finite() {
            ref_pitch.sin()
        } else {
            0.0
        };
        match self.query_4wheel_support_fast(xy, cy, sy, ref_base_z, ref_pitch_sin) {
            SupportQueryFast::Supported(f) => SupportQuery::Supported(f.pose),
            SupportQueryFast::Unobserved => SupportQuery::Unobserved,
            SupportQueryFast::Blocked => SupportQuery::Blocked,
        }
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn eval_cache_cell_z_uv(
        cell: SupportLayerCell,
        wheel_ref_z: f64,
        fx: f64,
        fy: f64,
        ix_u: usize,
        iy_u: usize,
        aabb_min_z: f64,
        res: f64,
        res_div_64: f64,
    ) -> f64 {
        if (cell.flags & SUP_DESPIKED) != 0 {
            let raw_z = aabb_min_z + (cell.raw_iz as f64 + 0.5) * res;
            if raw_z <= wheel_ref_z + 0.5 * res {
                return raw_z;
            }
        }
        let du = fx - (ix_u as f64 + 0.5);
        let dv = fy - (iy_u as f64 + 0.5);
        aabb_min_z
            + (cell.z_smooth_q8 as f64) * (1.0 / 256.0)
            + ((cell.gx_q6 as f64) * du + (cell.gy_q6 as f64) * dv) * res_div_64
    }

    /// Authoritative zero-trig 4-wheel support query using `SupportSurfaceCache` when attached
    /// and falling back through the unified slow path on multi-layer/recovered/uncached columns.
    /// `cy`, `sy` are `yaw.cos()`, `yaw.sin()` in planning frame; `ref_pitch_sin` is `ref_pitch.sin()`.
    #[inline(always)]
    pub fn query_4wheel_support_fast(
        &self,
        xy: [f64; 2],
        cy: f64,
        sy: f64,
        ref_base_z: f64,
        ref_pitch_sin: f64,
    ) -> SupportQueryFast {
        let g = self.grid;
        let (Some(profile), Some(d)) = (g.body_profile, g.body_derived) else {
            return SupportQueryFast::Blocked;
        };
        if !g.valid
            || !xy[0].is_finite()
            || !xy[1].is_finite()
            || !cy.is_finite()
            || !sy.is_finite()
            || !ref_base_z.is_finite()
            || g.size_x <= 0
            || g.size_y <= 0
            || g.size_z <= 0
        {
            return SupportQueryFast::Blocked;
        }
        let cache = self.support_cache.filter(|c| c.is_valid_for(g));
        if cache.is_none() && !self.has_surface_layers() {
            return SupportQueryFast::Blocked;
        }

        let grid_pt = if g.gfp_identity {
            [xy[0], xy[1], ref_base_z]
        } else {
            g.to_grid_point([xy[0], xy[1], ref_base_z])
        };
        let (cyaw, syaw) = if g.gfp_identity {
            (cy, sy)
        } else {
            (
                cy * g.grid_from_planning_cos - sy * g.grid_from_planning_sin,
                sy * g.grid_from_planning_cos + cy * g.grid_from_planning_sin,
            )
        };
        let sp_hint = if ref_pitch_sin.is_finite() {
            ref_pitch_sin.clamp(-d.max_climb_pitch_sin, d.max_climb_pitch_sin)
        } else {
            0.0
        };
        let (tan_hint, wb_xy, inv_2wb_xy, max_tan_pitch) = if sp_hint == 0.0 {
            (0.0, d.wb, d.inv_2wb, d.max_tan_pitch)
        } else {
            let cp = (1.0 - sp_hint * sp_hint).max(0.0).sqrt();
            let inv_cp = if cp > 1e-6 { 1.0 / cp } else { 0.0 };
            let th = sp_hint * inv_cp;
            let (wxy, inv_2w) = if cp >= 0.78 {
                (d.wb * cp, d.inv_2wb * inv_cp)
            } else {
                let w = d.wb * 0.78;
                (w, 0.5 / w)
            };
            (th, wxy, inv_2w, d.max_tan_pitch_for_inv2wb(inv_2w))
        };

        let sz_u = g.size_z as usize;
        let sz_last = sz_u - 1;
        let res = d.res;
        let ref_floor_z = grid_pt[2] - profile.support_height_m;
        let iz_lo = g.axes[2].index_clamped(ref_floor_z - d.max_dz_m, sz_last);
        let iz_hi = g.axes[2].index_clamped(ref_floor_z + d.max_dz_m, sz_last);

        if let Some(cache) = cache {
            let sx_u = cache.sx;
            let sx_f = sx_u as f64;
            let sy_f = cache.sy as f64;
            let aabb_min_z = cache.aabb_min_z;

            let fcx = wb_xy * cyaw;
            let fsy = wb_xy * syaw;
            let lcx = d.tr * cyaw;
            let lsy = d.tr * syaw;
            let ax0_inv = g.axes[0].inv_resolution;
            let ax0_off = g.axes[0].origin_cell;
            let ax1_inv = g.axes[1].inv_resolution;
            let ax1_off = g.axes[1].origin_cell;
            let fx0 = (grid_pt[0] + fcx - lsy) * ax0_inv - ax0_off;
            let fy0 = (grid_pt[1] + fsy + lcx) * ax1_inv - ax1_off;
            let fx1 = (grid_pt[0] + fcx + lsy) * ax0_inv - ax0_off;
            let fy1 = (grid_pt[1] + fsy - lcx) * ax1_inv - ax1_off;
            let fx2 = (grid_pt[0] - fcx - lsy) * ax0_inv - ax0_off;
            let fy2 = (grid_pt[1] - fsy + lcx) * ax1_inv - ax1_off;
            let fx3 = (grid_pt[0] - fcx + lsy) * ax0_inv - ax0_off;
            let fy3 = (grid_pt[1] - fsy - lcx) * ax1_inv - ax1_off;
            if !(fx0 >= 0.0
                && fx0 < sx_f
                && fy0 >= 0.0
                && fy0 < sy_f
                && fx1 >= 0.0
                && fx1 < sx_f
                && fy1 >= 0.0
                && fy1 < sy_f
                && fx2 >= 0.0
                && fx2 < sx_f
                && fy2 >= 0.0
                && fy2 < sy_f
                && fx3 >= 0.0
                && fx3 < sx_f
                && fy3 >= 0.0
                && fy3 < sy_f)
            {
                return SupportQueryFast::Blocked;
            }
            let (u0x, u0y) = (fx0 as usize, fy0 as usize);
            let (u1x, u1y) = (fx1 as usize, fy1 as usize);
            let (u2x, u2y) = (fx2 as usize, fy2 as usize);
            let (u3x, u3y) = (fx3 as usize, fy3 as usize);
            let primary = cache.primary.as_slice();
            let p0 = primary[u0y * sx_u + u0x];
            let p1 = primary[u1y * sx_u + u1x];
            let p2 = primary[u2y * sx_u + u2x];
            let p3 = primary[u3y * sx_u + u3x];

            // Hot fast-path: all 4 wheels sit on single-layer raw support.
            let flags_or = p0.flags | p1.flags | p2.flags | p3.flags;
            let flags_and = p0.flags & p1.flags & p2.flags & p3.flags;
            if (flags_or & SUP_MULTI_LAYER) == 0 && (flags_and & SUP_RAW_CENTER) != 0 {
                let z0i = p0.raw_iz as usize;
                let ref_f = ref_floor_z + wb_xy * tan_hint;
                let ref_r = ref_floor_z - wb_xy * tan_hint;
                if (flags_or & SUP_DESPIKED) == 0
                    && (p0.gx_q6 | p0.gy_q6 | p1.gx_q6 | p1.gy_q6 | p2.gx_q6 | p2.gy_q6 | p3.gx_q6 | p3.gy_q6) == 0
                    && p0.raw_iz == p1.raw_iz
                    && p0.raw_iz == p2.raw_iz
                    && p0.raw_iz == p3.raw_iz
                    && p0.z_smooth_q8 == p1.z_smooth_q8
                    && p0.z_smooth_q8 == p2.z_smooth_q8
                    && p0.z_smooth_q8 == p3.z_smooth_q8
                {
                    if z0i >= iz_lo
                        && z0i <= iz_hi
                        && aabb_min_z + (z0i as f64 + 0.5) * res >= ref_f.max(ref_r) - d.drop_tol
                    {
                        let mean_floor = aabb_min_z + (p0.z_smooth_q8 as f64) * (1.0 / 256.0);
                        return SupportQueryFast::Supported(SupportPoseFast {
                            pose: SupportPose3d {
                                base_z: mean_floor + profile.support_height_m
                                    - g.grid_from_planning_translation[2],
                                pitch: 0.0,
                                roll: 0.0,
                                wheels_observed: 4,
                            },
                            pitch_sin: 0.0,
                            pitch_cos: 1.0,
                            roll_sin: 0.0,
                            roll_cos: 1.0,
                        });
                    }
                } else {
                    let z1i = p1.raw_iz as usize;
                    let z2i = p2.raw_iz as usize;
                    let z3i = p3.raw_iz as usize;
                    let ceil_iz = |z_min: f64| -> usize {
                        let t = (z_min - aabb_min_z) * d.inv_res - 0.5 - 1e-9;
                        if !(t > 0.0) {
                            0
                        } else if t >= sz_u as f64 {
                            sz_u
                        } else {
                            let ti = t as usize;
                            ti + usize::from((ti as f64) < t)
                        }
                    };
                    let lo_f = iz_lo.max(ceil_iz(ref_f - d.drop_tol));
                    let lo_r = iz_lo.max(ceil_iz(ref_r - d.drop_tol));
                    if z0i >= lo_f
                        && z0i <= iz_hi
                        && z1i >= lo_f
                        && z1i <= iz_hi
                        && z2i >= lo_r
                        && z2i <= iz_hi
                        && z3i >= lo_r
                        && z3i <= iz_hi
                    {
                        let r64 = d.res_div_64;
                        let z_fl = Self::eval_cache_cell_z_uv(
                            p0, ref_f, fx0, fy0, u0x, u0y, aabb_min_z, res, r64,
                        );
                        let z_fr = Self::eval_cache_cell_z_uv(
                            p1, ref_f, fx1, fy1, u1x, u1y, aabb_min_z, res, r64,
                        );
                        let z_rl = Self::eval_cache_cell_z_uv(
                            p2, ref_r, fx2, fy2, u2x, u2y, aabb_min_z, res, r64,
                        );
                        let z_rr = Self::eval_cache_cell_z_uv(
                            p3, ref_r, fx3, fy3, u3x, u3y, aabb_min_z, res, r64,
                        );
                        return Self::finish_4wheel_fast(
                            g,
                            profile,
                            d,
                            inv_2wb_xy,
                            max_tan_pitch,
                            z_fl,
                            z_fr,
                            z_rl,
                            z_rr,
                        );
                    }
                }
            }
        }

        self.query_4wheel_support_slow(
            cache,
            profile,
            d,
            grid_pt,
            cyaw,
            syaw,
            tan_hint,
            wb_xy,
            inv_2wb_xy,
            max_tan_pitch,
            ref_floor_z,
            iz_lo,
            iz_hi,
        )
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn finish_4wheel_fast(
        g: &ScanGrid,
        profile: BodyProfile3d,
        d: BodyProfileDerived,
        inv_2wb_xy: f64,
        max_tan_pitch: f64,
        z_fl: f64,
        z_fr: f64,
        z_rl: f64,
        z_rr: f64,
    ) -> SupportQueryFast {
        if (z_fl - z_fr).abs() > d.lat_lim || (z_rl - z_rr).abs() > d.lat_lim {
            return SupportQueryFast::Blocked;
        }
        let z_front = 0.5 * (z_fl + z_fr);
        let z_rear = 0.5 * (z_rl + z_rr);
        let z_left = 0.5 * (z_fl + z_rl);
        let z_right = 0.5 * (z_fr + z_rr);
        let tan_pitch = (z_front - z_rear) * inv_2wb_xy;
        let tan_roll = (z_left - z_right) * d.inv_2tr;
        if tan_pitch.abs() > max_tan_pitch || tan_roll.abs() > d.max_tan_roll {
            return SupportQueryFast::Blocked;
        }
        let (pitch, pitch_sin, pitch_cos) = tan_to_angle_sin_cos(tan_pitch);
        let (roll, roll_sin, roll_cos) = tan_to_angle_sin_cos(tan_roll);
        let mean_floor = 0.25 * (z_fl + z_fr + z_rl + z_rr);
        SupportQueryFast::Supported(SupportPoseFast {
            pose: SupportPose3d {
                base_z: mean_floor + profile.support_height_m - g.grid_from_planning_translation[2],
                pitch,
                roll,
                wheels_observed: 4,
            },
            pitch_sin,
            pitch_cos,
            roll_sin,
            roll_cos,
        })
    }

    #[cold]
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn query_4wheel_support_slow(
        &self,
        cache: Option<&SupportSurfaceCache>,
        profile: BodyProfile3d,
        d: BodyProfileDerived,
        grid_pt: [f64; 3],
        cyaw: f64,
        syaw: f64,
        tan_hint: f64,
        wb_xy: f64,
        inv_2wb_xy: f64,
        max_tan_pitch: f64,
        ref_floor_z: f64,
        iz_lo: usize,
        iz_hi: usize,
    ) -> SupportQueryFast {
        let g = self.grid;
        let sx_i = g.size_x as i64;
        let sy_i = g.size_y as i64;
        let sz_i = g.size_z as i64;
        let sx_u = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let sz_u = g.size_z as usize;
        let plane = sx_u * sy_u;
        let res = d.res;
        let inv_res = d.inv_res;
        let aabb_min_z = g.aabb_min[2];
        let use_sup_cols = sz_u <= 128 && self.support_z_cols.len() >= plane;
        let best_in_col = |ix: usize, iy: usize, target_z: f64| -> Option<f64> {
            let col = iy * sx_u + ix;
            let f_iz = (target_z - aabb_min_z) * inv_res - 0.5;
            let iz_c = (f_iz.round() as isize).clamp(iz_lo as isize, iz_hi as isize) as usize;
            let prefer_up = f_iz >= iz_c as f64;
            if sz_u <= 128 {
                let bits = self.col_support_mask(col, plane, iz_lo, iz_hi);
                return closest_bit_to(bits, iz_c, prefer_up)
                    .map(|chosen| aabb_min_z + (chosen as f64 + 0.5) * res);
            }
            let check_iz = |iz: usize| -> Option<f64> {
                let lin = iz * plane + col;
                ((self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0)
                    .then(|| aabb_min_z + (iz as f64 + 0.5) * res)
            };
            if let Some(z_w) = check_iz(iz_c) {
                return Some(z_w);
            }
            let max_step = (iz_c - iz_lo).max(iz_hi - iz_c);
            for step in 1..=max_step {
                let up = (iz_c + step <= iz_hi).then_some(iz_c + step);
                let dn = (step <= iz_c - iz_lo).then(|| iz_c - step);
                let (a, b) = if prefer_up { (up, dn) } else { (dn, up) };
                if let Some(z_w) = a.and_then(check_iz).or_else(|| b.and_then(check_iz)) {
                    return Some(z_w);
                }
            }
            None
        };

        let smooth_wheel_z =
            |wx: f64, wy: f64, ix_u: usize, iy_u: usize, anchor_z: f64, wheel_ref_z: f64| -> f64 {
                let mut ref_z = anchor_z;
                if anchor_z > wheel_ref_z + 0.5 * res {
                    let (mut n_ref, mut n_high) = (0u8, 0u8);
                    for dy in -1_isize..=1 {
                        let ny = iy_u as isize + dy;
                        if ny < 0 || ny >= sy_u as isize {
                            continue;
                        }
                        for dx in -1_isize..=1 {
                            let nx = ix_u as isize + dx;
                            if nx < 0 || nx >= sx_u as isize {
                                continue;
                            }
                            if let Some(hz) = best_in_col(nx as usize, ny as usize, wheel_ref_z) {
                                if (hz - wheel_ref_z).abs() <= 0.5 * res + 1e-4 {
                                    n_ref += 1;
                                } else if (hz - anchor_z).abs() <= 0.5 * res + 1e-4 {
                                    n_high += 1;
                                }
                            }
                        }
                    }
                    if n_ref >= 5 && n_high <= 2 {
                        ref_z = wheel_ref_z;
                    }
                }
                let (mut w_sum, mut wz_sum) = (0.0_f64, 0.0_f64);
                for dy in -1_isize..=1 {
                    let ny = iy_u as isize + dy;
                    if ny < 0 || ny >= sy_u as isize {
                        continue;
                    }
                    let uy = (g.aabb_min[1] + (ny as f64 + 0.5) * res - wy) * inv_res;
                    for dx in -1_isize..=1 {
                        let nx = ix_u as isize + dx;
                        if nx < 0 || nx >= sx_u as isize {
                            continue;
                        }
                        if let Some(hz) = best_in_col(nx as usize, ny as usize, ref_z) {
                            if (hz - ref_z).abs() <= d.compat_dz {
                                let ux = (g.aabb_min[0] + (nx as f64 + 0.5) * res - wx) * inv_res;
                                let w = 1.0 / (0.65 + ux * ux + uy * uy);
                                w_sum += w;
                                wz_sum += w * hz;
                            }
                        }
                    }
                }
                if w_sum > 0.0 { wz_sum / w_sum } else { anchor_z }
            };

        let offsets = [(wb_xy, d.tr), (wb_xy, -d.tr), (-wb_xy, d.tr), (-wb_xy, -d.tr)];
        let mut wz_arr = [None::<f64>; 4];
        let mut obs_cols: [Option<(usize, f64, f64)>; 4] = [None; 4];
        let mut drop_cols: [Option<(usize, f64, Option<f64>, Option<f64>)>; 4] = [None; 4];
        let mut observed = 0u8;

        for (wi, &(ox, oy)) in offsets.iter().enumerate() {
            let wx = grid_pt[0] + ox * cyaw - oy * syaw;
            let wy = grid_pt[1] + ox * syaw + oy * cyaw;
            let ix0 = g.axes[0].index(wx);
            let iy0 = g.axes[1].index(wy);
            if ix0 < 0 || ix0 >= sx_i || iy0 < 0 || iy0 >= sy_i {
                return SupportQueryFast::Blocked;
            }
            let (ix_u, iy_u) = (ix0 as usize, iy0 as usize);
            let col = iy_u * sx_u + ix_u;
            let wheel_ref_z = ref_floor_z + ox * tan_hint;

            let (center_hit, chosen_raw, chosen_smooth) = if let Some(cache) = cache {
                let p = cache.primary[col];
                let mut best_raw: Option<(SupportLayerCell, f64, f64)> = None;
                let mut best_rec: Option<(SupportLayerCell, f64, f64)> = None;
                let f_iz = (wheel_ref_z - aabb_min_z) * inv_res - 0.5;
                let prefer_up = f_iz >= f_iz.round();
                let mut consider = |cell: SupportLayerCell| {
                    if (cell.flags & SUP_VALID) == 0 {
                        return;
                    }
                    let iz = cell.raw_iz as usize;
                    if iz < iz_lo || iz > iz_hi {
                        return;
                    }
                    let cz = aabb_min_z + (iz as f64 + 0.5) * res;
                    let err = (cz - wheel_ref_z).abs();
                    let target = if (cell.flags & SUP_RAW_CENTER) != 0 {
                        &mut best_raw
                    } else {
                        &mut best_rec
                    };
                    let replace = match *target {
                        None => true,
                        Some((_, prev_z, prev_err)) => {
                            if (err - prev_err).abs() <= 1e-9 {
                                if prefer_up { cz > prev_z } else { cz < prev_z }
                            } else {
                                err < prev_err
                            }
                        }
                    };
                    if replace {
                        *target = Some((cell, cz, err));
                    }
                };
                if (p.flags & SUP_VALID) != 0 {
                    consider(p);
                }
                if (p.flags & SUP_MULTI_LAYER) != 0 {
                    for &extra in cache.extra_slice(col) {
                        consider(extra);
                    }
                }
                let ch = best_raw.map(|(_, z, _)| z);
                let dropped = ch.is_none_or(|hz| hz < wheel_ref_z - d.drop_tol);
                let mut chosen = best_raw.map(|(c, z, _)| (c, z));
                if ch.is_none_or(|hz| hz < wheel_ref_z - 0.12) {
                    if let Some((rc, rz, rerr)) = best_rec {
                        let better = best_raw.is_none_or(|(_, _, cerr)| rerr < cerr);
                        if better && (dropped || (rc.flags & SUP_AGREE2) != 0) {
                            chosen = Some((rc, rz));
                        }
                    }
                }
                let fx = g.axes[0].cell_coord(wx);
                let fy = g.axes[1].cell_coord(wy);
                let smooth = chosen.map(|(cell, _)| {
                    Self::eval_cache_cell_z_uv(
                        cell,
                        wheel_ref_z,
                        fx,
                        fy,
                        ix_u,
                        iy_u,
                        aabb_min_z,
                        res,
                        d.res_div_64,
                    )
                });
                (ch, chosen.map(|(_, z)| z), smooth)
            } else {
                let ch = best_in_col(ix_u, iy_u, wheel_ref_z);
                let dropped = ch.is_none_or(|hz| hz < wheel_ref_z - d.drop_tol);
                let mut hit = ch;
                if hit.is_none_or(|hz| hz < wheel_ref_z - 0.12) {
                    let mut best_nb: Option<f64> = None;
                    let mut nb_vals = [f64::NAN; 8];
                    let mut nb_len = 0usize;
                    for dy in -1_isize..=1 {
                        let ny = iy_u as isize + dy;
                        if ny < 0 || ny >= sy_u as isize {
                            continue;
                        }
                        for dx in -1_isize..=1 {
                            if dx == 0 && dy == 0 {
                                continue;
                            }
                            let nx = ix_u as isize + dx;
                            if nx < 0 || nx >= sx_u as isize {
                                continue;
                            }
                            if let Some(hz) = best_in_col(nx as usize, ny as usize, wheel_ref_z) {
                                nb_vals[nb_len] = hz;
                                nb_len += 1;
                                if best_nb.is_none_or(|prev| {
                                    (hz - wheel_ref_z).abs() < (prev - wheel_ref_z).abs()
                                }) {
                                    best_nb = Some(hz);
                                }
                            }
                        }
                    }
                    if let Some(nb_z) = best_nb {
                        if hit.is_none_or(|prev| {
                            (nb_z - wheel_ref_z).abs() < (prev - wheel_ref_z).abs()
                        }) {
                            let agree = nb_vals[..nb_len]
                                .iter()
                                .filter(|&&v| (v - nb_z).abs() <= 0.5 * res + 1e-4)
                                .count();
                            if dropped || agree >= 2 {
                                hit = Some(nb_z);
                            }
                        }
                    }
                }
                let smooth = hit.map(|z_w| smooth_wheel_z(wx, wy, ix_u, iy_u, z_w, wheel_ref_z));
                (ch, hit, smooth)
            };

            let center_dropped = center_hit.is_none_or(|hz| hz < wheel_ref_z - d.drop_tol);
            if center_dropped {
                drop_cols[wi] = Some((col, wheel_ref_z, center_hit, chosen_raw));
            } else if let Some(z_w) = center_hit {
                obs_cols[wi] = Some((col, z_w, wheel_ref_z));
            }
            if let Some(z_sm) = chosen_smooth {
                wz_arr[wi] = Some(z_sm);
                observed += 1;
            }
        }

        // Strict drop-off verification: reject confirmed drop-off air or observed lower floors.
        let has_kf = cache.map_or_else(
            || self.known_free_bits.len().saturating_mul(8) >= g.cell_count,
            |c| c.has_kf,
        );
        let has_meas = self.bits.measured.len().saturating_mul(8) >= g.cell_count;
        let col_has_lower = |col: usize, z_lo: f64, z_hi: f64| -> bool {
            let raw_lo = g.axes[2].index(z_lo);
            let raw_hi = g.axes[2].index(z_hi);
            if raw_hi < 0 || raw_lo >= sz_i || raw_lo > raw_hi {
                return false;
            }
            let lo = raw_lo.clamp(0, sz_i - 1) as usize;
            let hi = raw_hi.clamp(0, sz_i - 1) as usize;
            if sz_u <= 128 && (!self.support_bits.is_empty() || use_sup_cols) {
                if self.col_support_mask(col, plane, lo, hi) != 0 {
                    return true;
                }
            } else if !self.support_bits.is_empty() {
                for iz in lo..=hi {
                    let lin = iz * plane + col;
                    if (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                        return true;
                    }
                }
            }
            if has_meas {
                for iz in lo..=hi {
                    if ScanGrid::measured_linear(self.bits.measured, iz * plane + col) {
                        return true;
                    }
                }
            }
            false
        };

        let slab_tol = (res * 1.5).max(0.12);
        for &(col, wheel_ref_z, center_hit, recovered_hit) in drop_cols.iter().flatten() {
            let on_elevated_slab = has_kf
                && obs_cols
                    .iter()
                    .flatten()
                    .filter(|&&(ocol, z_w, obs_ref_z)| {
                        (z_w - obs_ref_z).abs() <= slab_tol
                            && self.col_known_free_count(
                                ocol,
                                z_w - d.max_dz_m - 0.15,
                                z_w - d.drop_tol,
                            ) >= 2
                    })
                    .count()
                    >= 2;

            if let Some(hz) = recovered_hit {
                if has_kf {
                    if on_elevated_slab {
                        // On a multi-floor elevated slab over room air, block iff air pierces
                        // the slab plane itself.
                        if self.col_has_known_free(col, hz - 0.45 * res, hz + 0.45 * res) {
                            return SupportQueryFast::Blocked;
                        }
                    } else if let Some(cz) = center_hit {
                        // Verified center support (e.g. descending stair tread): block only on
                        // confirmed void strictly below `cz`.
                        if self.col_known_free_count(col, cz - d.max_dz_m - 0.15, cz - slab_tol) >= 2
                        {
                            return SupportQueryFast::Blocked;
                        }
                    } else {
                        // 1-cell hole recovered from 3x3 patch on solid ground: require confirmed
                        // multi-cell downward drop-off air (matching verified center support) so
                        // a single grazing ray bit never turns a pinhole into a cliff.
                        let check_hi = (hz - slab_tol).min(wheel_ref_z - d.drop_tol);
                        if self.col_known_free_count(col, wheel_ref_z - d.max_dz_m - 0.15, check_hi)
                            >= 2
                        {
                            return SupportQueryFast::Blocked;
                        }
                    }
                }
            } else {
                // Zero support in the entire 3x3 tire patch under this wheel.
                if has_kf {
                    let drop_air = if on_elevated_slab {
                        self.col_has_known_free(col, wheel_ref_z - 0.06, wheel_ref_z + 0.45 * res)
                    } else {
                        self.col_has_known_free(
                            col,
                            wheel_ref_z - d.max_dz_m - 0.15,
                            wheel_ref_z - d.drop_tol,
                        )
                    };
                    if drop_air {
                        return SupportQueryFast::Blocked;
                    }
                }
                if !has_kf
                    && !on_elevated_slab
                    && col_has_lower(col, wheel_ref_z - d.max_dz_m - 0.60, wheel_ref_z - 0.35)
                {
                    return SupportQueryFast::Blocked;
                }
            }
        }

        // Strict 4-wheel support requirement: never invent a 4th floating leg over a void
        // or pass on 1-2 legs near startup.
        if observed < 4 {
            return SupportQueryFast::Unobserved;
        }
        Self::finish_4wheel_fast(
            g,
            profile,
            d,
            inv_2wb_xy,
            max_tan_pitch,
            wz_arr[0].unwrap(),
            wz_arr[1].unwrap(),
            wz_arr[2].unwrap(),
            wz_arr[3].unwrap(),
        )
    }

    pub fn full_body_occupancy_3d(
        &self,
        base_pos: [f64; 3],
        yaw: f64,
        pitch: f64,
        roll: f64,
    ) -> i32 {
        let g = self.grid;
        if !g.valid || !finite_vec3(base_pos) || !yaw.is_finite() || !pitch.is_finite() || !roll.is_finite() {
            return -1;
        }
        let (sy, cy) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sr, cr) = roll.sin_cos();
        self.full_body_occupancy_3d_sc(base_pos, cy, sy, sp, cp, sr, cr)
    }

    /// Zero-trig fused single-pass lower+upper 3D OBB occupancy query with 4x4 `obs_block4_z`
    /// coarse early-out (~10 ns in open space), exact 15-axis SAT, and `NavTerrain` sub-voxel
    /// `hit_bounds` refinement. `cy`, `sy` are planning-frame `yaw.cos()`, `yaw.sin()`.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub fn full_body_occupancy_3d_sc(
        &self,
        base_pos: [f64; 3],
        cy: f64,
        sy: f64,
        sp: f64,
        cp: f64,
        sr: f64,
        cr: f64,
    ) -> i32 {
        let g = self.grid;
        if let (Some(cache), Some(d)) = (self.support_cache, g.body_derived) {
            if g.valid
                && g.gfp_identity
                && g.check_obstacle
                && g.no_go_boxes.is_empty()
                && cp >= 0.0
                && cr >= 0.0
                && cy.is_finite()
                && sy.is_finite()
                && sp.is_finite()
                && cp.is_finite()
                && sr.is_finite()
                && cr.is_finite()
                && base_pos[2].is_finite()
                && cache.is_valid_for(g)
                && cache.obs_block4_z.len() == cache.bx * cache.by
                && self.has_surface_layers()
            {
                let z_max_abs = d.union_z_min.abs().max(d.union_z_max.abs());
                let ax = d.union_hl * (cp * cy).abs()
                    + d.union_hw * (-sp * sr * cy - cr * sy).abs()
                    + z_max_abs * (-sp * cr * cy + sr * sy).abs();
                let ay = d.union_hl * (cp * sy).abs()
                    + d.union_hw * (-sp * sr * sy + cr * cy).abs()
                    + z_max_abs * (-sp * cr * sy - sr * cy).abs();
                let pad_z = d.union_hl * sp.abs() + d.union_hw * (cp * sr).abs();
                let x_lo = base_pos[0] - ax;
                let x_hi = base_pos[0] + ax;
                let y_lo = base_pos[1] - ay;
                let y_hi = base_pos[1] + ay;
                let z_lo = base_pos[2] + d.union_z_min - pad_z;
                let z_hi = base_pos[2] + d.union_z_max + pad_z;
                if x_lo >= g.aabb_min[0]
                    && x_hi <= g.aabb_max[0]
                    && y_lo >= g.aabb_min[1]
                    && y_hi <= g.aabb_max[1]
                    && z_lo >= g.aabb_min[2]
                    && z_hi <= g.aabb_max[2]
                {
                    let ix0 = g.axes[0].index_clamped(x_lo - CONTACT_EPSILON, cache.sx - 1);
                    let ix1 = g.axes[0].index_clamped(x_hi + CONTACT_EPSILON, cache.sx - 1);
                    let iy0 = g.axes[1].index_clamped(y_lo - CONTACT_EPSILON, cache.sy - 1);
                    let iy1 = g.axes[1].index_clamped(y_hi + CONTACT_EPSILON, cache.sy - 1);
                    let iz0 = g.axes[2].index_clamped(z_lo - CONTACT_EPSILON, cache.sz - 1);
                    let iz1 = g.axes[2].index_clamped(z_hi + CONTACT_EPSILON, cache.sz - 1);
                    let z_mask = z_range_mask_u128(iz0, iz1);
                    let bx0 = ix0 >> 2;
                    let bx1 = ix1 >> 2;
                    let by0 = iy0 >> 2;
                    let by1 = iy1 >> 2;
                    let mut any_obs = 0u128;
                    for by in by0..=by1 {
                        let brow = by * cache.bx;
                        for &b in &cache.obs_block4_z[brow + bx0..=brow + bx1] {
                            any_obs |= b;
                        }
                    }
                    if (any_obs & z_mask) == 0 {
                        return 0;
                    }
                }
            }
        }
        self.full_body_occupancy_3d_sc_detailed(base_pos, cy, sy, sp, cp, sr, cr)
    }

    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn full_body_occupancy_3d_sc_detailed(
        &self,
        base_pos: [f64; 3],
        cy: f64,
        sy: f64,
        sp: f64,
        cp: f64,
        sr: f64,
        cr: f64,
    ) -> i32 {
        let g = self.grid;
        if !g.valid
            || !finite_vec3(base_pos)
            || !cy.is_finite()
            || !sy.is_finite()
            || !sp.is_finite()
            || !cp.is_finite()
            || !sr.is_finite()
            || !cr.is_finite()
        {
            return -1;
        }
        let (Some(profile), Some(d)) = (g.body_profile, g.body_derived) else {
            return self.cylinder_occupancy_pitched(
                base_pos,
                sy.atan2(cy),
                cy,
                sy,
                g.cylinder_offset * sp,
            );
        };
        if !self.has_surface_layers() {
            return self.cylinder_occupancy_pitched(
                base_pos,
                sy.atan2(cy),
                cy,
                sy,
                g.cylinder_offset * sp,
            );
        }
        let pos_g = if g.gfp_identity {
            base_pos
        } else {
            g.to_grid_point(base_pos)
        };
        let (gcy, gsy) = if g.gfp_identity {
            (cy, sy)
        } else {
            (
                cy * g.grid_from_planning_cos - sy * g.grid_from_planning_sin,
                sy * g.grid_from_planning_cos + cy * g.grid_from_planning_sin,
            )
        };
        if !g.no_go_boxes.is_empty() {
            let rad_eff = profile.lower_half_width_m;
            for region in &g.no_go_boxes {
                if pos_g[2] + profile.upper_clearance_above_m < region.min[2]
                    || pos_g[2] - profile.support_height_m > region.max[2]
                {
                    continue;
                }
                let off_n = (profile.lower_half_length_m - rad_eff).max(0.0);
                for sign in [-1.0_f64, 0.0, 1.0] {
                    let px = pos_g[0] + sign * off_n * gcy;
                    let py = pos_g[1] + sign * off_n * gsy;
                    let dx = (region.min[0] - px).max(0.0).max(px - region.max[0]);
                    let dy = (region.min[1] - py).max(0.0).max(py - region.max[1]);
                    if dx * dx + dy * dy <= rad_eff * rad_eff {
                        return 1;
                    }
                }
            }
        }
        if !g.check_obstacle {
            return 0;
        }

        let res = g.resolution.max(0.01);
        let half_res = 0.5 * res;
        let sx = g.size_x as usize;
        let sy_u = g.size_y as usize;
        let sz_u = g.size_z as usize;
        let plane = sx * sy_u;
        if self.obstacle_bits.len() * 8 < plane * sz_u {
            return 0;
        }

        let low_bot = d.low_bot;
        let low_top = d.low_top;
        let has_low = low_bot < low_top;
        let up_bot = -profile.upper_clearance_below_m;
        let up_top = profile.upper_clearance_above_m;
        let has_up = up_bot < up_top;
        if !has_low && !has_up {
            return 0;
        }

        let cz_low = 0.5 * (low_bot + low_top);
        let hz_low = 0.5 * (low_top - low_bot);
        let cz_up = 0.5 * (up_bot + up_top);
        let hz_up = 0.5 * (up_top - up_bot);

        let ex = [cp * gcy, cp * gsy, sp];
        let ey = [-sp * sr * gcy - cr * gsy, -sp * sr * gsy + cr * gcy, cp * sr];
        let ez = [-sp * cr * gcy + sr * gsy, -sp * cr * gsy - sr * gcy, cp * cr];

        // Quadruped kinematics: `pos_g` is `base_link` (torso origin vertically above the
        // 4 supporting feet at `pos_g - [0, 0, H]`). Keep the pitched upper torso anchored at
        // `pos_g` (matching live SLAM odometry and preserving full vertical headroom), while
        // centering the lower leg/ankle box vertically beneath `pos_g` (`[pos_g.x, pos_g.y,
        // pos_g.z + cz_low]`) so steep stairs do not shove legs forward into the next riser
        // or shift the torso backward away from real front obstacles.
        let torso_g = pos_g;

        let low_obb = Obb3d::new(
            [pos_g[0], pos_g[1], pos_g[2] + cz_low],
            [profile.lower_half_length_m, profile.lower_half_width_m, hz_low],
            ex,
            ey,
            ez,
        );
        let up_obb = Obb3d::new(
            [
                torso_g[0] + cz_up * ez[0],
                torso_g[1] + cz_up * ez[1],
                torso_g[2] + cz_up * ez[2],
            ],
            [profile.upper_half_length_m, profile.upper_half_width_m, hz_up],
            ex,
            ey,
            ez,
        );
        let is_oob = |lo: [f64; 3], hi: [f64; 3]| -> bool {
            lo[0] < g.aabb_min[0]
                || hi[0] > g.aabb_max[0]
                || lo[1] < g.aabb_min[1]
                || hi[1] > g.aabb_max[1]
                || lo[2] < g.aabb_min[2]
                || hi[2] > g.aabb_max[2]
        };

        let (low_lo, low_hi) = low_obb.bounds();
        let (up_lo, up_hi) = up_obb.bounds();
        let any_oob = (has_low && is_oob(low_lo, low_hi)) || (has_up && is_oob(up_lo, up_hi));
        let (u_lo, u_hi) = match (has_low, has_up) {
            (true, true) => (
                [low_lo[0].min(up_lo[0]), low_lo[1].min(up_lo[1]), low_lo[2].min(up_lo[2])],
                [low_hi[0].max(up_hi[0]), low_hi[1].max(up_hi[1]), low_hi[2].max(up_hi[2])],
            ),
            (true, false) => (low_lo, low_hi),
            (false, true) => (up_lo, up_hi),
            (false, false) => return 0,
        };
        let raw_ix0 = g.axes[0].index(u_lo[0] - CONTACT_EPSILON);
        let raw_ix1 = g.axes[0].index(u_hi[0] + CONTACT_EPSILON);
        let raw_iy0 = g.axes[1].index(u_lo[1] - CONTACT_EPSILON);
        let raw_iy1 = g.axes[1].index(u_hi[1] + CONTACT_EPSILON);
        let raw_iz0 = g.axes[2].index(u_lo[2] - CONTACT_EPSILON);
        let raw_iz1 = g.axes[2].index(u_hi[2] + CONTACT_EPSILON);
        if raw_ix1 < 0
            || raw_ix0 >= g.size_x as i64
            || raw_iy1 < 0
            || raw_iy0 >= g.size_y as i64
            || raw_iz1 < 0
            || raw_iz0 >= g.size_z as i64
        {
            return -1;
        }
        let ix0 = raw_ix0.clamp(0, g.size_x as i64 - 1) as usize;
        let ix1 = raw_ix1.clamp(0, g.size_x as i64 - 1) as usize;
        let iy0 = raw_iy0.clamp(0, g.size_y as i64 - 1) as usize;
        let iy1 = raw_iy1.clamp(0, g.size_y as i64 - 1) as usize;
        let iz0 = raw_iz0.clamp(0, g.size_z as i64 - 1) as usize;
        let iz1 = raw_iz1.clamp(0, g.size_z as i64 - 1) as usize;

        let hit_bounds = g.hit_bounds.as_deref();
        let hits_aabb = |c: [f64; 3], h: [f64; 3]| -> bool {
            (has_low && low_obb.intersects_aabb(c, h))
                || (has_up && up_obb.intersects_aabb(c, h))
        };
        let refine_voxel = |vc: [f64; 3]| -> bool {
            let Some(hb) = hit_bounds else {
                return true;
            };
            let cell = LtNavAabb {
                center: LtNavVec3 { x: vc[0], y: vc[1], z: vc[2] },
                half_size: LtNavVec3 { x: half_res, y: half_res, z: half_res },
            };
            !hb.hit_bounds_clear_by(&cell, |s| {
                hits_aabb(
                    [s.center.x, s.center.y, s.center.z],
                    [s.half_size.x, s.half_size.y, s.half_size.z],
                )
            })
        };

        let use_obs_cols = sz_u <= 128 && self.obstacle_z_cols.len() >= plane;
        if use_obs_cols {
            let z_union_mask = z_range_mask_u128(iz0, iz1);
            let block_cache = self
                .support_cache
                .filter(|c| c.is_valid_for(g) && c.obs_block4_z.len() == c.bx * c.by);
            if let Some(cache) = block_cache {
                let bx0 = ix0 >> 2;
                let bx1 = ix1 >> 2;
                let by0 = iy0 >> 2;
                let by1 = iy1 >> 2;
                let mut any_obs = 0u128;
                for by in by0..=by1 {
                    let brow = by * cache.bx;
                    for bx in bx0..=bx1 {
                        any_obs |= cache.obs_block4_z[brow + bx];
                    }
                }
                if (any_obs & z_union_mask) == 0 {
                    return if any_oob { -1 } else { 0 };
                }
            }

            // Level-pose exact 5-axis SAT fast path (Z-bitmask + exact XY SAT + optional hit_bounds).
            if sp.abs() <= 1e-12 && sr.abs() <= 1e-12 && cp > 0.0 && cr > 0.0 {
                let z_mask_box = |obb: &Obb3d, enabled: bool| -> u128 {
                    if !enabled {
                        return 0;
                    }
                    let r_lo = g.axes[2].index(obb.center[2] - obb.half[2] - CONTACT_EPSILON);
                    let r_hi = g.axes[2].index(obb.center[2] + obb.half[2] + CONTACT_EPSILON);
                    if r_hi < 0 || r_lo >= sz_u as i64 || r_lo > r_hi {
                        return 0;
                    }
                    let lo = r_lo.clamp(0, sz_u as i64 - 1) as usize;
                    let hi = r_hi.clamp(0, sz_u as i64 - 1) as usize;
                    let mut mask = z_range_mask_u128(lo, hi);
                    let lim = obb.half[2] + half_res + CONTACT_EPSILON;
                    if ((g.aabb_min[2] + (lo as f64 + 0.5) * res) - obb.center[2]).abs() > lim {
                        mask &= !(1u128 << lo);
                    }
                    if ((g.aabb_min[2] + (hi as f64 + 0.5) * res) - obb.center[2]).abs() > lim {
                        mask &= !(1u128 << hi);
                    }
                    mask
                };
                let low_mask = z_mask_box(&low_obb, has_low);
                let up_mask = z_mask_box(&up_obb, has_up);
                let both_mask = low_mask | up_mask;
                if both_mask == 0 {
                    return if any_oob { -1 } else { 0 };
                }
                let r_proj = half_res * (gcy.abs() + gsy.abs()) + CONTACT_EPSILON;
                let low_hx = low_obb.half[0] + r_proj;
                let low_hy = low_obb.half[1] + r_proj;
                let low_wx = low_obb.world_ext[0] + half_res + CONTACT_EPSILON;
                let low_wy = low_obb.world_ext[1] + half_res + CONTACT_EPSILON;
                let up_hx = up_obb.half[0] + r_proj;
                let up_hy = up_obb.half[1] + r_proj;
                let up_wx = up_obb.world_ext[0] + half_res + CONTACT_EPSILON;
                let up_wy = up_obb.world_ext[1] + half_res + CONTACT_EPSILON;
                let x_base = g.aabb_min[0] + half_res - torso_g[0];
                let y_base = g.aabb_min[1] + half_res - torso_g[1];
                let obs_cols = self.obstacle_z_cols;
                for iy in iy0..=iy1 {
                    let vy = y_base + (iy as f64) * res;
                    let yx = vy * gsy;
                    let yy = vy * gcy;
                    let row_col = iy * sx;
                    let mut ix = ix0;
                    while ix <= ix1 {
                        if let Some(cache) = block_cache {
                            let bx = ix >> 2;
                            if (cache.obs_block4_z[(iy >> 2) * cache.bx + bx] & both_mask) == 0 {
                                ix = ((bx + 1) << 2).min(ix1 + 1);
                                continue;
                            }
                        }
                        let col_bits = obs_cols[row_col + ix];
                        if (col_bits & both_mask) != 0 {
                            let vx = x_base + (ix as f64) * res;
                            let bx_abs = (vx * gcy + yx).abs();
                            let by_abs = (-vx * gsy + yy).abs();
                            let low_hit = (col_bits & low_mask) != 0
                                && vx.abs() <= low_wx
                                && vy.abs() <= low_wy
                                && bx_abs <= low_hx
                                && by_abs <= low_hy;
                            let up_hit = (col_bits & up_mask) != 0
                                && vx.abs() <= up_wx
                                && vy.abs() <= up_wy
                                && bx_abs <= up_hx
                                && by_abs <= up_hy;
                            if low_hit || up_hit {
                                if hit_bounds.is_none() {
                                    return 1;
                                }
                                let mut hit_bits = (if low_hit { col_bits & low_mask } else { 0 })
                                    | (if up_hit { col_bits & up_mask } else { 0 });
                                let cx = g.aabb_min[0] + (ix as f64 + 0.5) * res;
                                let cy_v = g.aabb_min[1] + (iy as f64 + 0.5) * res;
                                while hit_bits != 0 {
                                    let iz = hit_bits.trailing_zeros() as usize;
                                    hit_bits &= hit_bits - 1;
                                    let cz = g.aabb_min[2] + (iz as f64 + 0.5) * res;
                                    if refine_voxel([cx, cy_v, cz]) {
                                        return 1;
                                    }
                                }
                            }
                        }
                        ix += 1;
                    }
                }
                return if any_oob { -1 } else { 0 };
            }

            // Pitched/rolled exact 15-axis 3D OBB-vs-AABB SAT over column bitmasks.
            let obs_cols = self.obstacle_z_cols;
            let hv = [half_res; 3];
            for iy in iy0..=iy1 {
                let cy_v = g.aabb_min[1] + (iy as f64 + 0.5) * res;
                let row_col = iy * sx;
                let mut ix = ix0;
                while ix <= ix1 {
                    if let Some(cache) = block_cache {
                        let bx = ix >> 2;
                        if (cache.obs_block4_z[(iy >> 2) * cache.bx + bx] & z_union_mask) == 0 {
                            ix = ((bx + 1) << 2).min(ix1 + 1);
                            continue;
                        }
                    }
                    let mut col_bits = obs_cols[row_col + ix] & z_union_mask;
                    if col_bits != 0 {
                        let cx = g.aabb_min[0] + (ix as f64 + 0.5) * res;
                        while col_bits != 0 {
                            let iz = col_bits.trailing_zeros() as usize;
                            col_bits &= col_bits - 1;
                            let cz = g.aabb_min[2] + (iz as f64 + 0.5) * res;
                            let vc = [cx, cy_v, cz];
                            if hits_aabb(vc, hv) && refine_voxel(vc) {
                                return 1;
                            }
                        }
                    }
                    ix += 1;
                }
            }
            return if any_oob { -1 } else { 0 };
        }

        // Raw Z-major bitmap fallback (sz > 128 or obstacle_z_cols not attached) with identical SAT.
        let bits = self.obstacle_bits;
        let hv = [half_res; 3];
        for iz in iz0..=iz1 {
            let cz = g.aabb_min[2] + (iz as f64 + 0.5) * res;
            let z_off = iz * plane;
            for iy in iy0..=iy1 {
                let cy_v = g.aabb_min[1] + (iy as f64 + 0.5) * res;
                let row_off = z_off + iy * sx;
                let start_bit = row_off + ix0;
                let end_bit = row_off + ix1;
                let b0 = start_bit >> 3;
                let b1 = end_bit >> 3;
                for (b, &raw_byte) in bits[b0..=b1].iter().enumerate() {
                    if raw_byte == 0 {
                        continue;
                    }
                    let mut byte = raw_byte;
                    let bi = b0 + b;
                    if bi == b0 {
                        byte &= 0xFFu8 << (start_bit & 7);
                    }
                    if bi == b1 {
                        byte &= 0xFFu8 >> (7 - (end_bit & 7));
                    }
                    while byte != 0 {
                        let tz = byte.trailing_zeros() as usize;
                        byte &= byte - 1;
                        let ix = (bi << 3) + tz - row_off;
                        let cx = g.aabb_min[0] + (ix as f64 + 0.5) * res;
                        let vc = [cx, cy_v, cz];
                        if hits_aabb(vc, hv) && refine_voxel(vc) {
                            return 1;
                        }
                    }
                }
            }
        }
        if any_oob { -1 } else { 0 }
    }

    fn col_known_free_count(&self, col: usize, z_lo: f64, z_hi: f64) -> usize {
        let g = self.grid;
        let sz = g.size_z as i64;
        let raw_lo = g.axes[2].index(z_lo);
        let raw_hi = g.axes[2].index(z_hi);
        if raw_hi < 0 || raw_lo >= sz || raw_lo > raw_hi {
            return 0;
        }
        let lo = raw_lo.clamp(0, sz - 1) as usize;
        let hi = raw_hi.clamp(0, sz - 1) as usize;
        if let Some(cache) = self.support_cache {
            if cache.is_valid_for(g)
                && cache.has_kf
                && col < cache.kf_z_cols.len()
                && (sz as usize) <= 128
            {
                return (cache.kf_z_cols[col] & z_range_mask_u128(lo, hi)).count_ones() as usize;
            }
        }
        if self.known_free_bits.len().saturating_mul(8) < g.cell_count {
            return 0;
        }
        let plane = (g.size_x as usize) * (g.size_y as usize);
        let mut cnt = 0usize;
        for iz in lo..=hi {
            let lin = iz * plane + col;
            if (self.known_free_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                cnt += 1;
            }
        }
        cnt
    }

    fn col_has_known_free(&self, col: usize, z_lo: f64, z_hi: f64) -> bool {
        self.col_known_free_count(col, z_lo, z_hi) > 0
    }

    /// Return the support Z-bitmask in `iz_lo..=iz_hi` for column `col` (`sz <= 128`).
    #[inline]
    fn col_support_mask(&self, col: usize, plane: usize, iz_lo: usize, iz_hi: usize) -> u128 {
        if self.support_z_cols.len() >= plane {
            return self.support_z_cols[col] & z_range_mask_u128(iz_lo, iz_hi);
        }
        let mut bits = 0u128;
        for iz in iz_lo..=iz_hi {
            let lin = iz * plane + col;
            if (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                bits |= 1u128 << iz;
            }
        }
        bits
    }

    /// Detects a verified rising stair tread strictly ahead along `heading` without
    /// confirmed drop-off air in the intervening shadow, returning a bounded nose-up pitch.
    pub fn rising_tread_ahead(
        &self,
        pos: [f64; 3],
        heading: f64,
        ref_pitch: f64,
        max_dist_m: f64,
    ) -> Option<f64> {
        self.tread_ahead(pos, heading, ref_pitch, max_dist_m, true)
    }

    fn tread_ahead(
        &self,
        pos: [f64; 3],
        heading: f64,
        ref_pitch: f64,
        max_dist_m: f64,
        ascending: bool,
    ) -> Option<f64> {
        let profile = self.grid.body_profile?;
        let g = self.grid;
        if !self.has_surface_layers()
            || !g.valid
            || !finite_vec3(pos)
            || !heading.is_finite()
            || !max_dist_m.is_finite()
            || max_dist_m <= 0.0
        {
            return None;
        }
        let res = g.resolution.max(0.02);
        let sx = g.size_x as usize;
        let sy = g.size_y as usize;
        let sz = g.size_z as usize;
        if sx == 0 || sy == 0 || sz == 0 || sz > 128 {
            return None;
        }
        let plane = sx * sy;
        let gp = g.to_grid_point(pos);
        let gyaw = heading + g.grid_from_planning_yaw;
        let (sh, ch) = gyaw.sin_cos();
        let est_floor_z = gp[2] - profile.support_height_m;
        let c_ix = g.axes[0].index(gp[0]);
        let c_iy = g.axes[1].index(gp[1]);
        let in_center = c_ix >= 0 && c_ix < sx as i64 && c_iy >= 0 && c_iy < sy as i64;
        let floor_z = if in_center {
            let lo = g.axes[2].index(est_floor_z - 0.16).clamp(0, sz as i64 - 1) as usize;
            let hi = g.axes[2].index(est_floor_z + 0.16).clamp(0, sz as i64 - 1) as usize;
            let col = (c_iy as usize) * sx + (c_ix as usize);
            let mut bits = self.col_support_mask(col, plane, lo, hi);
            let mut best: Option<(f64, f64)> = None;
            while bits != 0 {
                let iz = bits.trailing_zeros() as usize;
                bits &= bits - 1;
                let zc = g.aabb_min[2] + (iz as f64 + 0.5) * res;
                let err = (zc - est_floor_z).abs();
                if best.is_none_or(|(be, _)| err < be) {
                    best = Some((err, zc));
                }
            }
            best.map_or(est_floor_z, |(_, zc)| zc)
        } else {
            est_floor_z
        };

        let (band_lo_r, band_hi_r) = if ascending {
            (
                g.axes[2].index(floor_z + 0.06),
                g.axes[2].index(floor_z + (profile.max_step_height_m * 2.2).max(0.55)),
            )
        } else {
            let min_drop = 0.10_f64.max(res + 0.02);
            let max_drop = (profile.max_step_height_m * 2.5).max(0.60);
            let floor_iz_r = g.axes[2].index(floor_z);
            let mut hi = g.axes[2].index(floor_z - min_drop);
            if floor_iz_r >= 0 {
                hi = hi.min(floor_iz_r - 1);
            }
            (g.axes[2].index(floor_z - max_drop), hi)
        };
        if band_hi_r < 0 || band_lo_r >= sz as i64 || band_lo_r > band_hi_r {
            return None;
        }
        let band_lo = band_lo_r.clamp(0, sz as i64 - 1) as usize;
        let band_hi = band_hi_r.clamp(0, sz as i64 - 1) as usize;
        let same_lo = g.axes[2].index(floor_z - 0.06).clamp(0, sz as i64 - 1) as usize;
        let same_hi = g.axes[2].index(floor_z + 0.08).clamp(0, sz as i64 - 1) as usize;
        let (drop_lo, drop_hi) = (floor_z - 0.30, floor_z - res);

        let sup_band_z = |ix: usize, iy: usize| -> Option<f64> {
            let col = iy * sx + ix;
            if !ascending && same_lo <= same_hi && self.col_support_mask(col, plane, same_lo, same_hi) != 0 {
                return None;
            }
            let bits = self.col_support_mask(col, plane, band_lo, band_hi);
            if bits == 0 {
                return None;
            }
            let iz = if ascending {
                bits.trailing_zeros() as usize
            } else {
                127 - bits.leading_zeros() as usize
            };
            Some(g.aabb_min[2] + (iz as f64 + 0.5) * res)
        };

        let lat_off = (0.5 * profile.track_half_m).max(0.08);
        let step_d = res.max(0.05);
        let dist_cap = max_dist_m.clamp(0.10, if ascending { 1.15 } else { 1.50 });
        let steps = (dist_cap / step_d).ceil() as usize;
        let max_pitch = profile.max_climb_pitch_rad.clamp(0.65, 0.78);
        let pitch_hint = if !ref_pitch.is_finite() {
            0.0
        } else if ascending {
            ref_pitch.clamp(0.0, max_pitch)
        } else {
            ref_pitch.clamp(-max_pitch, 0.0)
        };
        for i in 1..=steps {
            let d = (i as f64 * step_d).min(dist_cap);
            let fx = gp[0] + d * ch;
            let fy = gp[1] + d * sh;
            let ix = g.axes[0].index(fx);
            let iy = g.axes[1].index(fy);
            if ix < 0 || ix >= sx as i64 || iy < 0 || iy >= sy as i64 {
                return None;
            }
            if ascending
                && self.col_has_known_free((iy as usize) * sx + (ix as usize), drop_lo, drop_hi)
            {
                return None;
            }
            let center_z = sup_band_z(ix as usize, iy as usize);
            let side_z = |sgn: f64| -> Option<f64> {
                let six = g.axes[0].index(fx - sgn * lat_off * sh);
                let siy = g.axes[1].index(fy + sgn * lat_off * ch);
                if six < 0 || six >= sx as i64 || siy < 0 || siy >= sy as i64 {
                    return None;
                }
                sup_band_z(six as usize, siy as usize)
            };
            let hit_z = match (center_z, side_z(1.0), side_z(-1.0)) {
                (Some(cz), _, _) => Some(cz),
                (None, Some(lz), Some(rz)) if (lz - rz).abs() <= profile.max_step_height_m => {
                    Some(0.5 * (lz + rz))
                }
                _ => None,
            };
            if let Some(hz) = hit_z {
                let raw = (hz - floor_z).atan2(d.max(res));
                let pitch = if ascending {
                    raw.max(pitch_hint).clamp(0.18, max_pitch)
                } else {
                    raw.min(pitch_hint).clamp(-max_pitch, -0.18)
                };
                return Some(pitch);
            }
        }
        None
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_full_body(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        let (st, dn) = self.braking_occupancy_full_body_impl(
            body_pos,
            body_yaw,
            pose_pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
            false,
        );
        if st != 0 { st } else { dn }
    }

    #[allow(clippy::too_many_arguments)]
    fn braking_occupancy_full_body_impl(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
        split_static_dyn: bool,
    ) -> (i32, i32) {
        let g = self.grid;
        if !g.valid
            || !pose_pitch.is_finite()
            || !valid_braking_args(
                body_pos,
                body_yaw,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        {
            return (-1, 0);
        }
        let Some(profile) = g.body_profile else {
            return g.braking_occupancy_pitched_impl(
                self.bits,
                body_pos,
                body_yaw,
                pose_pitch,
                support_height_m,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
                split_static_dyn,
            );
        };
        let init_pose = self.query_4wheel_support_pitched(
            [body_pos[0], body_pos[1]],
            body_yaw,
            body_pos[2],
            pose_pitch,
        );
        let (init_z, init_pitch, init_roll) = match init_pose {
            SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
            _ => (body_pos[2], pose_pitch, 0.0),
        };
        let mut prev_pos = [body_pos[0], body_pos[1], init_z];
        let start_occ = self.full_body_occupancy_3d(prev_pos, body_yaw, init_pitch, init_roll);
        let start_departing = g.allow_boundary_departure && start_occ > 0;
        if start_occ != 0 && !start_departing {
            return (start_occ, 0);
        }

        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let r_outer = profile.lower_half_length_m.hypot(profile.lower_half_width_m);
        let swept_length = (speed + r_outer * wz.abs()) * effective_duration;
        let res = g.effective_resolution();
        let sampling_spacing = (0.5 * res).max(1e-3);
        let check_dyn = !g.predictions.is_empty();
        let samples = 1.max(
            (swept_length / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.04)
                .max(duration / 0.01)
                .ceil() as i32,
        );
        let (body_sin, body_cos) = body_yaw.sin_cos();

        let mut prev_yaw = body_yaw;
        let mut prev_pitch = init_pitch;
        let mut prev_time = 0.0_f64;
        let bridge_m = profile.wheelbase_half_m.clamp(0.25, 0.42);
        // Align with MPPI: tolerate a single isolated <= 1-voxel stair noise pinhole only
        // when entered from continuous verified Support and immediately followed by Support.
        let mut last_supported = matches!(init_pose, SupportQuery::Supported(_));
        let mut supported_dist = if last_supported { res } else { 0.0 };
        let mut unobs_dist = 0.0_f64;
        let mut unobs_dz = 0.0_f64;
        let mut blocked_origin: Option<[f64; 2]> = None;
        let mut pinhole_used = false;
        let mut dyn_hit = false;
        for i in 1..=samples {
            let elapsed = duration * (i as f64) / (samples as f64);
            let braking = 0.0_f64.max(elapsed - reaction_s);
            let time = if stop_time > 0.0 {
                elapsed - 0.5 * braking * braking / stop_time
            } else {
                elapsed
            };
            let (nx, ny, next_yaw) =
                braking_arc_pose(body_pos, body_yaw, body_cos, body_sin, vx, vy, wz, time);
            let step_xy = (nx - prev_pos[0]).hypot(ny - prev_pos[1]);
            let step_fwd = (nx - prev_pos[0]) * prev_yaw.cos()
                + (ny - prev_pos[1]) * prev_yaw.sin();
            let (next_pos, cur_pitch, cur_roll) = match self.query_4wheel_support_pitched(
                [nx, ny],
                next_yaw,
                prev_pos[2],
                prev_pitch,
            ) {
                SupportQuery::Supported(sp) => {
                    prev_pitch = sp.pitch;
                    if last_supported {
                        supported_dist += step_xy;
                    } else {
                        supported_dist = 0.0;
                    }
                    last_supported = true;
                    unobs_dist = 0.0;
                    unobs_dz = 0.0;
                    blocked_origin = None;
                    ([nx, ny, sp.base_z], sp.pitch, sp.roll)
                }
                SupportQuery::Unobserved => {
                    if blocked_origin.is_some() {
                        return (1, i32::from(dyn_hit));
                    }
                    last_supported = false;
                    supported_dist = 0.0;
                    let rising_ahead = if prev_pitch <= 0.16 && step_fwd > 0.0 && unobs_dist < bridge_m {
                        let scan_dist = (profile.wheelbase_half_m + 0.45).min(1.15);
                        self.rising_tread_ahead(prev_pos, next_yaw, prev_pitch, scan_dist)
                    } else {
                        None
                    };
                    if let Some(rp) = rising_ahead {
                        if rp > prev_pitch {
                            prev_pitch = rp;
                        }
                    }
                    let nz = if unobs_dist < bridge_m && prev_pitch.abs() > 0.04 {
                        let raw_dz =
                            (step_fwd * prev_pitch.tan().clamp(-0.85, 0.85)).clamp(-0.10, 0.10);
                        let next_udz = (unobs_dz + raw_dz).clamp(-0.26, 0.26);
                        let z_next = prev_pos[2] + (next_udz - unobs_dz);
                        unobs_dz = next_udz;
                        z_next
                    } else {
                        prev_pos[2]
                    };
                    unobs_dist += step_xy;
                    let eff_pitch = if unobs_dist <= bridge_m {
                        prev_pitch
                    } else if unobs_dist <= 0.65 && prev_pitch.abs() > 0.20 {
                        0.75 * prev_pitch
                    } else {
                        0.0
                    };
                    ([nx, ny, nz], eff_pitch, 0.0)
                }
                SupportQuery::Blocked => {
                    let origin = match blocked_origin {
                        Some(o) => o,
                        None => {
                            if !last_supported
                                || supported_dist < res
                                || pinhole_used
                                || step_xy <= 1e-6
                            {
                                return (1, i32::from(dyn_hit));
                            }
                            let o = [nx, ny];
                            blocked_origin = Some(o);
                            pinhole_used = true;
                            o
                        }
                    };
                    if (nx - origin[0]).hypot(ny - origin[1]) > res + 1e-6 {
                        return (1, i32::from(dyn_hit));
                    }
                    let nz = if prev_pitch.abs() > 0.04 {
                        prev_pos[2]
                            + (step_fwd * prev_pitch.tan().clamp(-0.85, 0.85)).clamp(-0.10, 0.10)
                    } else {
                        prev_pos[2]
                    };
                    ([nx, ny, nz], prev_pitch, 0.0)
                }
            };
            if check_dyn
                && !dyn_hit
                && g.timed_prediction_intersects(
                    prev_pos, prev_yaw, next_pos, next_yaw, prev_time, elapsed,
                )
            {
                if !split_static_dyn {
                    return (0, 1);
                }
                dyn_hit = true;
            }
            let occ = self.full_body_occupancy_3d(next_pos, next_yaw, cur_pitch, cur_roll);
            if occ != 0 && (!start_departing || i == samples || elapsed > 0.70 * duration) {
                return (occ, i32::from(dyn_hit));
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_time = elapsed;
        }
        if let Some(origin) = blocked_origin {
            // Confirm this was a <= 1-voxel noise pinhole (not the edge of a real cliff/void)
            // by verifying solid Supported ground immediately beyond the pinhole along motion.
            let span = (prev_pos[0] - origin[0]).hypot(prev_pos[1] - origin[1]);
            let rem = (res - span).max(0.0) + 0.5 * res;
            let (dx, dy) = (prev_pos[0] - body_pos[0], prev_pos[1] - body_pos[1]);
            let norm = dx.hypot(dy);
            if norm <= 1e-6 {
                return (1, i32::from(dyn_hit));
            }
            let px = prev_pos[0] + rem * (dx / norm);
            let py = prev_pos[1] + rem * (dy / norm);
            let pz_ref = if prev_pitch.abs() > 0.04 {
                let fwd = rem * ((dx / norm) * prev_yaw.cos() + (dy / norm) * prev_yaw.sin());
                prev_pos[2] + (fwd * prev_pitch.tan().clamp(-0.85, 0.85)).clamp(-0.15, 0.15)
            } else {
                prev_pos[2]
            };
            match self.query_4wheel_support_pitched([px, py], prev_yaw, pz_ref, prev_pitch) {
                SupportQuery::Supported(sp)
                    if self.full_body_occupancy_3d([px, py, sp.base_z], prev_yaw, sp.pitch, sp.roll)
                        == 0 => {}
                _ => return (1, i32::from(dyn_hit)),
            }
        }
        (0, i32::from(dyn_hit))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale_full_body(
        &self,
        body_pos: [f64; 3],
        body_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        bisect_braking_scale(|s| {
            self.braking_occupancy_full_body(
                body_pos,
                body_yaw,
                pose_pitch,
                support_height_m,
                vx * s,
                vy * s,
                wz * s,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        })
    }

    /// Estimate climb/descent entry pitch from passable stepped terrain ahead so flat-floor
    /// stair approaches tilt the front cylinder onto step 1 instead of braking into risers.
    pub fn stair_entry_pitch(&self, pos: [f64; 3], heading: f64, support_height_m: f64) -> f64 {
        if !support_height_m.is_finite() || support_height_m <= 0.05 || !heading.is_finite() {
            return 0.0;
        }
        let (s, c) = heading.sin_cos();
        let mut z = pos[2];
        let mut max_span = 0.0_f64;
        for step in 1..=3 {
            let d = step as f64 * 0.25;
            let nz = self.follow_surface_z(
                pos[0] + d * c,
                pos[1] + d * s,
                z,
                support_height_m,
                0.22,
            );
            if (nz - z).abs() > 1e-4 {
                max_span = d;
            }
            z = nz;
        }
        let dz = z - pos[2];
        let max_pitch = self
            .grid
            .body_profile
            .map_or(0.65, |p| p.max_climb_pitch_rad.clamp(0.65, 0.78));
        if max_span > 0.0 && dz.abs() >= 0.09 {
            (dz / max_span).atan().clamp(-max_pitch, max_pitch)
        } else {
            0.0
        }
    }

    pub fn escape_clear(&self, pos: [f64; 3], yaw: f64, target_pos: [f64; 3]) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) || !yaw.is_finite() || !finite_vec3(target_pos) {
            return false;
        }
        if self.prediction_intersects(pos, yaw, target_pos, yaw) {
            return false;
        }
        if self.cylinder_occupancy(target_pos, yaw) != 0 {
            return false;
        }
        if self.segment_inflated_occupancy(pos, yaw, target_pos, yaw) == 0 {
            if self.cylinder_occupancy(pos, yaw) == 0 {
                let dist = (target_pos[0] - pos[0]).hypot(target_pos[1] - pos[1]);
                let steps = ((dist / 0.20).ceil() as i32).max(1);
                for i in 1..steps {
                    let t = (i as f64) / (steps as f64);
                    let sample = [
                        pos[0] + t * (target_pos[0] - pos[0]),
                        pos[1] + t * (target_pos[1] - pos[1]),
                        pos[2] + t * (target_pos[2] - pos[2]),
                    ];
                    if self.cylinder_occupancy(sample, yaw) != 0 {
                        return false;
                    }
                }
            }
            return true;
        }
        self.boundary_departure_free(pos, yaw, target_pos)
    }

    fn follow_surface_endpoint(
        &self,
        pos: [f64; 3],
        target_xy: [f64; 2],
        support_height_m: f64,
    ) -> [f64; 3] {
        let dx = target_xy[0] - pos[0];
        let dy = target_xy[1] - pos[1];
        let dist = dx.hypot(dy);
        if dist <= 1e-6 {
            return [target_xy[0], target_xy[1], pos[2]];
        }
        let steps = ((dist / 0.15).ceil() as usize).max(1);
        let mut z = pos[2];
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let raw_z = self.follow_surface_z(
                pos[0] + t * dx,
                pos[1] + t * dy,
                z,
                support_height_m,
                SURFACE_MAX_DZ_M,
            );
            let grade_bound = dist * t * 0.90 + 0.26;
            z = raw_z.clamp(pos[2] - grade_bound, pos[2] + grade_bound);
        }
        [target_xy[0], target_xy[1], z]
    }

    /// Ground-support check for short escape translations (`pos -> target`), shared by
    /// margin-escape braking, `teleop_avoid`, and `RotateRecovery`.
    /// Rejects confirmed lower drop-offs (`has_lower_surface_below`) and unobserved open cliffs
    /// (preventing cliff ratcheting), while tolerating low-obstacle sightline occlusion, single
    /// ring gaps (`dist_xy >= 0.30` with supported midpoint), and near-torso shadows bridged by
    /// observed same-level floor immediately beyond the shadow.
    pub fn escape_ground_supported(
        &self,
        pos: [f64; 3],
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        if !support_height_m.is_finite()
            || support_height_m <= 0.05
            || !self.has_ground_support(pos, support_height_m)
        {
            return true;
        }
        let dx = target[0] - pos[0];
        let dy = target[1] - pos[1];
        let dist_xy = dx.hypot(dy);
        if dist_xy <= 1e-6 {
            return true;
        }
        let steps = ((dist_xy / 0.15).ceil() as usize).max(1);
        let mut z = pos[2];
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let sx = pos[0] + t * dx;
            let sy = pos[1] + t * dy;
            let raw_z = self.follow_surface_z(sx, sy, z, support_height_m, SURFACE_MAX_DZ_M);
            let grade_bound = dist_xy * t * 0.90 + 0.26;
            z = raw_z.clamp(pos[2] - grade_bound, pos[2] + grade_bound);
            let sample = [sx, sy, z];
            if self.has_lower_surface_below(sample, support_height_m, 0.25) {
                return false;
            }
            if dist_xy > 0.45
                && i < steps
                && !self.has_ground_support(sample, support_height_m)
                && !self.ray_occluded(pos, sample, support_height_m)
            {
                return false;
            }
        }
        let terrain_target = [target[0], target[1], z];
        if self.has_ground_support(terrain_target, support_height_m)
            || self.ray_occluded(pos, terrain_target, support_height_m)
        {
            return true;
        }
        if dist_xy > 0.45 {
            return false;
        }
        if dist_xy >= 0.30 {
            // Place the ring-gap midpoint at least 0.20 m past `pos` so `has_ground_support`'s
            // +-0.15 m window cannot re-sample floor directly under `pos` over an open rear ledge.
            let t_mid = (0.20 / dist_xy).max(0.5);
            let mid = [
                pos[0] + t_mid * dx,
                pos[1] + t_mid * dy,
                pos[2] + t_mid * (terrain_target[2] - pos[2]),
            ];
            if self.has_ground_support(mid, support_height_m) {
                return true;
            }
        }
        let ux = dx / dist_xy;
        let uy = dy / dist_xy;
        let far_dists = [(dist_xy + 0.30).max(0.45), (dist_xy + 0.50).max(0.65)];
        for d in far_dists {
            let far = [pos[0] + d * ux, pos[1] + d * uy, terrain_target[2]];
            if self.has_ground_support(far, support_height_m) {
                return true;
            }
        }
        false
    }

    fn has_layer_support_near(
        &self,
        pos: [f64; 3],
        support_height_m: f64,
        xy_pad: f64,
        dz_m: f64,
    ) -> bool {
        let g = self.grid;
        if !g.valid() || !finite_vec3(pos) || g.size_x <= 0 || g.size_y <= 0 || g.size_z <= 0 {
            return false;
        }
        let gp = g.to_grid_point(pos);
        let sx = g.size_x as usize;
        let sy = g.size_y as usize;
        let sz = g.size_z as usize;
        let ix0 = g.axes[0].index(gp[0] - xy_pad).max(0);
        let ix1 = g.axes[0].index(gp[0] + xy_pad).min(sx as i64 - 1);
        let iy0 = g.axes[1].index(gp[1] - xy_pad).max(0);
        let iy1 = g.axes[1].index(gp[1] + xy_pad).min(sy as i64 - 1);
        let floor_z = gp[2] - support_height_m;
        let iz0 = g.axes[2].index(floor_z - dz_m).max(0);
        let iz1 = g.axes[2].index(floor_z + dz_m).min(sz as i64 - 1);
        if ix0 > ix1 || iy0 > iy1 || iz0 > iz1 {
            return false;
        }
        let plane = sx * sy;
        if sz <= 128 {
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row = iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    if self.col_support_mask(row + ix, plane, iz0 as usize, iz1 as usize) != 0 {
                        return true;
                    }
                }
            }
            return false;
        }
        for iz in (iz0 as usize)..=(iz1 as usize) {
            let z_off = iz * plane;
            for iy in (iy0 as usize)..=(iy1 as usize) {
                let row_off = z_off + iy * sx;
                for ix in (ix0 as usize)..=(ix1 as usize) {
                    let lin = row_off + ix;
                    if (self.support_bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// 3D terrain-aware escape-translation clearance plus OBB corner sweep and
    /// ground-support verification along the escape segment and at `target`.
    pub fn escape_clear_supported(
        &self,
        pos: [f64; 3],
        yaw: f64,
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        if !self.grid.valid() || !finite_vec3(pos) || !yaw.is_finite() || !finite_vec3(target) {
            return false;
        }
        if !support_height_m.is_finite() || support_height_m <= 0.05 {
            return self.escape_clear(pos, yaw, target)
                && self.box_sweep_clear(pos, yaw, target, yaw);
        }
        if let Some(profile) = self.grid.body_profile().filter(|_| self.has_surface_layers()) {
            let dx = target[0] - pos[0];
            let dy = target[1] - pos[1];
            let dist = dx.hypot(dy);
            let steps = ((dist / 0.10).ceil() as i32).max(1);
            let start_q = self.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], 0.0);
            let (start_z, start_pitch, start_roll) = match start_q {
                SupportQuery::Supported(s) => (s.base_z, s.pitch, s.roll),
                _ => (pos[2], 0.0, 0.0),
            };
            let mut cur_z = start_z;
            let mut cur_pitch = start_pitch;
            let mut cur_roll = start_roll;
            // Mirror `control.rs::try_recovery_margin_escape` and `teleop_avoid.rs`:
            // when `pos` itself already overlaps an obstacle (`start_in_collision`),
            // allow short (`<= 0.50 m`) boundary departure out of the initial overlap
            // before `t = 0.70`, while still requiring support on every step and zero
            // occupancy from `t = 0.70` through `target`.
            let start_departing = self.grid.allow_boundary_departure
                && dist <= 0.50 + 1e-6
                && self.full_body_occupancy_3d(
                    [pos[0], pos[1], start_z],
                    yaw,
                    start_pitch,
                    start_roll,
                ) != 0;
            let mut end_supported = false;
            let mut unobs_run = 0i32;
            let mut max_unobs_run = 0i32;
            for i in 1..=steps {
                let t = (i as f64) / (steps as f64);
                let sx = pos[0] + t * dx;
                let sy = pos[1] + t * dy;
                match self.query_4wheel_support_pitched([sx, sy], yaw, cur_z, cur_pitch) {
                    SupportQuery::Supported(sp) => {
                        cur_z = sp.base_z;
                        cur_pitch = sp.pitch;
                        cur_roll = sp.roll;
                        unobs_run = 0;
                        if i == steps {
                            end_supported = true;
                        }
                    }
                    SupportQuery::Unobserved => {
                        unobs_run += 1;
                        max_unobs_run = max_unobs_run.max(unobs_run);
                    }
                    SupportQuery::Blocked => return false,
                }
                if (!start_departing || t >= 0.70 - 1e-6)
                    && self.full_body_occupancy_3d([sx, sy, cur_z], yaw, cur_pitch, cur_roll) != 0
                {
                    return false;
                }
            }
            if start_departing {
                let mx = pos[0] + 0.70 * dx;
                let my = pos[1] + 0.70 * dy;
                let mz_ref = start_z + 0.70 * (cur_z - start_z);
                let (mz, mp, mr) =
                    match self.query_4wheel_support_pitched([mx, my], yaw, mz_ref, cur_pitch) {
                        SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                        SupportQuery::Unobserved => (mz_ref, 0.0, 0.0),
                        SupportQuery::Blocked => return false,
                    };
                if self.full_body_occupancy_3d([mx, my, mz], yaw, mp, mr) != 0 {
                    return false;
                }
            }
            let start_pos = [pos[0], pos[1], start_z];
            let end_pos = [target[0], target[1], cur_z];
            if self.grid.no_go_sweep(start_pos, yaw, end_pos, yaw) {
                return false;
            }
            if !self.grid.predictions.is_empty() {
                let s_dz = self.grid.cylinder_offset * start_pitch.sin();
                let e_dz = self.grid.cylinder_offset * cur_pitch.sin();
                if self.grid.prediction_intersects_pitched(
                    start_pos,
                    yaw,
                    [start_z - s_dz, start_z + s_dz],
                    end_pos,
                    yaw,
                    [cur_z - e_dz, cur_z + e_dz],
                ) {
                    return false;
                }
            }
            if dist <= 1e-6 {
                return true;
            }
            let step_dz = profile.max_step_height_m.max(0.25);
            let step_len = dist / (steps as f64);
            if end_supported {
                return (max_unobs_run as f64) * step_len <= 0.45 + 1e-6;
            }
            // Synthetic obstacle-only grids without classified floor under the robot
            // footprint keep obstacle-only clearance; real scenes with floor under `pos`
            // reject unobserved cliffs unless a short (<= 0.45 m) near-torso shadow is
            // bridged on both wheel tracks by same-level support immediately beyond `target`.
            let (sy, cy) = yaw.sin_cos();
            let wb = profile.wheelbase_half_m.max(0.15);
            let tr = profile.track_half_m.max(0.10);
            let start_has_floor = matches!(start_q, SupportQuery::Supported(_))
                || self.has_layer_support_near(pos, support_height_m, 0.15, step_dz)
                || [(wb, tr), (wb, -tr), (-wb, tr), (-wb, -tr)]
                    .into_iter()
                    .any(|(ox, oy)| {
                        self.has_layer_support_near(
                            [pos[0] + ox * cy - oy * sy, pos[1] + ox * sy + oy * cy, pos[2]],
                            support_height_m,
                            0.10,
                            step_dz,
                        )
                    });
            if !start_has_floor {
                return true;
            }
            if dist > 0.45 {
                return false;
            }
            let ux = dx / dist;
            let uy = dy / dist;
            let lat_pad = self.grid.resolution.max(0.05);
            for d in [
                dist + 0.12,
                dist + 0.24,
                (dist + 0.36).max(0.45),
                (dist + 0.48).max(0.56),
                (dist + 0.60).max(0.65),
            ] {
                let fx = pos[0] + d * ux;
                let fy = pos[1] + d * uy;
                let left = [fx - tr * sy, fy + tr * cy, cur_z];
                let right = [fx + tr * sy, fy - tr * cy, cur_z];
                if self.has_layer_support_near(left, support_height_m, lat_pad, step_dz)
                    && self.has_layer_support_near(right, support_height_m, lat_pad, step_dz)
                {
                    return true;
                }
            }
            return false;
        }
        if self.bits.measured.is_empty() {
            return self.escape_clear(pos, yaw, target)
                && self.box_sweep_clear(pos, yaw, target, yaw);
        }
        let terrain_target =
            self.follow_surface_endpoint(pos, [target[0], target[1]], support_height_m);
        if self.prediction_intersects_surface(pos, yaw, terrain_target, yaw, 0.0, support_height_m)
            || self.grid.no_go_sweep(pos, yaw, terrain_target, yaw)
            || self.surface_cylinder_occupancy_pitched(terrain_target, yaw, 0.0, support_height_m)
                != 0
            || !self.box_sweep_clear(pos, yaw, terrain_target, yaw)
        {
            return false;
        }
        if self.surface_cylinder_occupancy_pitched(pos, yaw, 0.0, support_height_m) == 0 {
            let dx = terrain_target[0] - pos[0];
            let dy = terrain_target[1] - pos[1];
            let dist = dx.hypot(dy);
            let steps = ((dist / 0.15).ceil() as usize).max(1);
            let mut z = pos[2];
            for i in 1..steps {
                let t = i as f64 / steps as f64;
                let sx = pos[0] + t * dx;
                let sy = pos[1] + t * dy;
                let raw_z = self.follow_surface_z(sx, sy, z, support_height_m, SURFACE_MAX_DZ_M);
                let grade_bound = dist * t * 0.90 + 0.26;
                z = raw_z.clamp(pos[2] - grade_bound, pos[2] + grade_bound);
                if self.surface_cylinder_occupancy_pitched(
                    [sx, sy, z],
                    yaw,
                    0.0,
                    support_height_m,
                ) != 0
                {
                    return false;
                }
            }
        } else if !self.boundary_departure_free_surface(
            pos,
            yaw,
            0.0,
            support_height_m,
            terrain_target,
        ) {
            return false;
        }
        self.escape_ground_supported(pos, terrain_target, support_height_m)
    }

    /// A buffer exit may clear the starting overlap, but must retain floor support.
    pub fn supported_departure(
        &self,
        pos: [f64; 3],
        yaw: f64,
        _pitch: f64,
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        self.boundary_departure_free(pos, yaw, target)
            && self.translation_supported(pos, target, support_height_m)
    }

    pub fn translation_supported(
        &self,
        pos: [f64; 3],
        target: [f64; 3],
        support_height_m: f64,
    ) -> bool {
        if !support_height_m.is_finite()
            || support_height_m <= 0.05
            || !self.has_ground_support(pos, support_height_m)
        {
            return true;
        }
        if !self.has_ground_support(target, support_height_m) {
            return false;
        }
        let dist = (target[0] - pos[0]).hypot(target[1] - pos[1]);
        let steps = ((dist / 0.15).ceil() as i32).max(1);
        for i in 1..steps {
            let t = (i as f64) / (steps as f64);
            let sample = [
                pos[0] + t * (target[0] - pos[0]),
                pos[1] + t * (target[1] - pos[1]),
                pos[2] + t * (target[2] - pos[2]),
            ];
            if !self.has_ground_support(sample, support_height_m) {
                return false;
            }
        }
        true
    }

    /// Clusters the first statically occupied span along a sparse 3D reference route
    /// strictly forward from `robot_pos` projected onto the closest polyline segment.
    pub fn blocked_reference_span(
        &self,
        robot_pos: [f64; 3],
        route_xyz: &[f64],
        voxel_resolution: f64,
    ) -> Option<([f64; 3], f64)> {
        let count = route_xyz.len() / 3;
        if !self.grid.valid() || !finite_vec3(robot_pos) || count < 2 {
            return None;
        }
        let pt = |idx: usize| -> [f64; 3] {
            [route_xyz[idx * 3], route_xyz[idx * 3 + 1], route_xyz[idx * 3 + 2]]
        };
        let mut best_seg = 0usize;
        let mut best_t = 0.0_f64;
        let mut best_dist_sq = f64::INFINITY;
        for seg in 0..(count - 1) {
            let a = pt(seg);
            let b = pt(seg + 1);
            if !finite_vec3(a) || !finite_vec3(b) {
                continue;
            }
            let (abx, aby, abz) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
            let len_sq = abx * abx + aby * aby + abz * abz;
            let t = if len_sq > 1e-12 {
                (((robot_pos[0] - a[0]) * abx
                    + (robot_pos[1] - a[1]) * aby
                    + (robot_pos[2] - a[2]) * abz)
                    / len_sq)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let px = a[0] + t * abx - robot_pos[0];
            let py = a[1] + t * aby - robot_pos[1];
            let pz = a[2] + t * abz - robot_pos[2];
            let d_sq = px * px + py * py + pz * pz;
            if d_sq < best_dist_sq {
                best_dist_sq = d_sq;
                best_seg = seg;
                best_t = t;
            }
        }
        if !best_dist_sq.is_finite() {
            return None;
        }
        let step = if voxel_resolution.is_finite() {
            voxel_resolution.max(0.1)
        } else {
            0.1
        };
        const MIN_RADIUS_M: f64 = 0.3;
        const MAX_RADIUS_M: f64 = 1.5;
        const MAX_CLUSTER_SPAN_M: f64 = 3.0;
        let mut first_blocked: Option<[f64; 3]> = None;
        let mut last_blocked = [0.0; 3];
        let make_span = |first: [f64; 3], last: [f64; 3]| -> ([f64; 3], f64) {
            let span = (last[0] - first[0]).hypot(last[1] - first[1]);
            (
                [
                    0.5 * (first[0] + last[0]),
                    0.5 * (first[1] + last[1]),
                    0.5 * (first[2] + last[2]),
                ],
                (0.5 * span + MIN_RADIUS_M).clamp(MIN_RADIUS_M, MAX_RADIUS_M),
            )
        };

        // Twin cylinders sit at horizontal offset `cylinder_offset`, so vertical offset along the
        // route polyline is `offset * (dz / xy_len)` (capped at 0.75 ~ 36.9 deg grade).
        let seg_slope_tan = |seg_idx: usize| -> f64 {
            let a = pt(seg_idx);
            let b = pt(seg_idx + 1);
            if !finite_vec3(a) || !finite_vec3(b) {
                return 0.0;
            }
            let dz = b[2] - a[2];
            if dz.abs() <= 1e-4 {
                return 0.0;
            }
            let xy_len = (b[0] - a[0]).hypot(b[1] - a[1]);
            if xy_len <= 1e-9 {
                0.0
            } else {
                (dz / xy_len).clamp(-0.75, 0.75)
            }
        };

        let mut prev = {
            let a = pt(best_seg);
            let b = pt(best_seg + 1);
            [
                a[0] + best_t * (b[0] - a[0]),
                a[1] + best_t * (b[1] - a[1]),
                a[2] + best_t * (b[2] - a[2]),
            ]
        };
        for seg in best_seg..(count - 1) {
            let a = pt(seg);
            let b = pt(seg + 1);
            if !finite_vec3(a) || !finite_vec3(b) {
                continue;
            }
            let full_xy = (b[0] - a[0]).hypot(b[1] - a[1]);
            let seg_start = if seg == best_seg { prev } else { a };
            let start_s = if seg == best_seg { best_t * full_xy } else { 0.0 };
            if seg != best_seg {
                prev = a;
            }
            let (dx, dy, dz) = (b[0] - seg_start[0], b[1] - seg_start[1], b[2] - seg_start[2]);
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            if len <= 1e-9 {
                continue;
            }
            let seg_xy = dx.hypot(dy);
            let yaw = dy.atan2(dx);
            let seg_dir = |seg_idx: usize| -> Option<[f64; 2]> {
                let sa = pt(seg_idx);
                let sb = pt(seg_idx + 1);
                if !finite_vec3(sa) || !finite_vec3(sb) {
                    return None;
                }
                let l = (sb[0] - sa[0]).hypot(sb[1] - sa[1]);
                (l > 1e-6).then_some([(sb[0] - sa[0]) / l, (sb[1] - sa[1]) / l])
            };
            let cur_dir = seg_dir(seg);
            let aligned_with = |other_idx: Option<usize>| -> bool {
                match (cur_dir, other_idx.and_then(seg_dir)) {
                    (Some(d0), Some(d1)) => d0[0] * d1[0] + d0[1] * d1[1] > 0.5,
                    _ => false,
                }
            };
            let cur_slope = seg_slope_tan(seg);
            let eff_prev_slope = if seg > 0 && aligned_with(Some(seg - 1)) {
                seg_slope_tan(seg - 1)
            } else {
                0.0
            };
            let eff_next_slope = if seg + 1 < count - 1 && aligned_with(Some(seg + 1)) {
                seg_slope_tan(seg + 1)
            } else {
                0.0
            };
            let off = self.grid.cylinder_offset;
            let lookahead = off + self.grid.cylinder_radius;
            let slope_dz = |s_xy: f64| -> (f64, f64) {
                let rem_fwd = (full_xy - s_xy).max(0.0);
                let mut raw_fwd =
                    off.min(rem_fwd) * cur_slope + (off - rem_fwd).max(0.0) * eff_next_slope;
                // Keep front cylinder at upper-landing height while center is still on the flat
                // crest before descending stairs so it clears the crest edge's horizontal inflation.
                if cur_slope >= -1e-4 && eff_next_slope < 0.0 {
                    raw_fwd = raw_fwd.max(0.0);
                }
                let rem_back = s_xy.max(0.0);
                let raw_back =
                    -(off.min(rem_back) * cur_slope + (off - rem_back).max(0.0) * eff_prev_slope);
                // Vertical cylinder inflation smears higher treads horizontally across both cylinders'
                // uphill rims on stairs; apply a small slope-scaled allowance (zero on flat ground).
                let fwd_slope = if rem_fwd < lookahead
                    && eff_next_slope > 0.0
                    && eff_next_slope > cur_slope.abs()
                {
                    eff_next_slope
                } else if rem_fwd < off && eff_next_slope.abs() > cur_slope.abs() {
                    eff_next_slope.abs()
                } else {
                    cur_slope.abs()
                };
                let back_slope = if rem_back < off && eff_prev_slope.abs() > cur_slope.abs() {
                    eff_prev_slope.abs()
                } else {
                    cur_slope.abs()
                };
                (
                    raw_fwd + (0.10 * fwd_slope).min(0.06),
                    raw_back + (0.10 * back_slope).min(0.06),
                )
            };
            let samples = ((len / step).ceil() as i32).max(1);
            let mut prev_s = start_s;
            for k in 1..=samples {
                let t = (k as f64) / (samples as f64);
                let next_s = start_s + t * seg_xy;
                let next = [
                    seg_start[0] + t * dx,
                    seg_start[1] + t * dy,
                    seg_start[2] + t * dz,
                ];
                let (p_dz_f, p_dz_b) = slope_dz(prev_s);
                let (n_dz_f, n_dz_b) = slope_dz(next_s);
                let has_slope_pitch = p_dz_f.abs() > 1e-6
                    || p_dz_b.abs() > 1e-6
                    || n_dz_f.abs() > 1e-6
                    || n_dz_b.abs() > 1e-6;
                // Static-only check (includes no_go_sweep, excludes transient dynamic predictions).
                let has_layers = self.has_surface_layers();
                let state = if has_layers && self.grid.body_profile.is_some() {
                    if self.grid.no_go_sweep(prev, yaw, next, yaw) {
                        1
                    } else if !self.grid.check_obstacle {
                        0
                    } else {
                        let rem_fwd = (full_xy - next_s).max(0.0);
                        let raw_fwd = off.min(rem_fwd) * cur_slope
                            + (off - rem_fwd).max(0.0) * eff_next_slope;
                        let rem_back = next_s.max(0.0);
                        let raw_back = -(off.min(rem_back) * cur_slope
                            + (off - rem_back).max(0.0) * eff_prev_slope);
                        let seg_pitch = if off > 1e-6 {
                            ((raw_fwd - raw_back) / (2.0 * off)).atan().clamp(-0.75, 0.75)
                        } else {
                            cur_slope.atan().clamp(-0.75, 0.75)
                        };
                        let (pz, pp, pr) = match self.query_4wheel_support_pitched(
                            [next[0], next[1]],
                            yaw,
                            next[2],
                            seg_pitch,
                        ) {
                            SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                            _ => (next[2], seg_pitch, 0.0),
                        };
                        self.full_body_occupancy_3d([next[0], next[1], pz], yaw, pp, pr)
                    }
                } else {
                    let check_bits = if has_layers {
                        ScanBitmaps {
                            inflated: self.obstacle_bits,
                            measured: self.bits.measured,
                        }
                    } else {
                        self.bits
                    };
                    if has_slope_pitch {
                        if self.grid.no_go_sweep(prev, yaw, next, yaw) {
                            1
                        } else if !self.grid.check_obstacle {
                            0
                        } else {
                            let gy = yaw + self.grid.grid_from_planning_yaw;
                            let ox = off * gy.cos();
                            let oy = off * gy.sin();
                            let pg = self.grid.to_grid_point(prev);
                            let ng = self.grid.to_grid_point(next);
                            let f_state = self.grid.occupied_grid_segment(
                                check_bits,
                                [pg[0] + ox, pg[1] + oy, pg[2] + p_dz_f],
                                [ng[0] + ox, ng[1] + oy, ng[2] + n_dz_f],
                                false,
                            );
                            if f_state != 0 {
                                f_state
                            } else {
                                self.grid.occupied_grid_segment(
                                    check_bits,
                                    [pg[0] - ox, pg[1] - oy, pg[2] + p_dz_b],
                                    [ng[0] - ox, ng[1] - oy, ng[2] + n_dz_b],
                                    false,
                                )
                            }
                        }
                    } else {
                        self.grid
                            .measured_segment_occupancy(check_bits, prev, yaw, next, yaw)
                    }
                };
                if state < 0 {
                    return first_blocked.map(|first| make_span(first, last_blocked));
                }
                if state > 0 {
                    if first_blocked.is_none() {
                        first_blocked = Some(next);
                    }
                    last_blocked = next;
                    if let Some(first) = first_blocked {
                        if (last_blocked[0] - first[0]).hypot(last_blocked[1] - first[1])
                            >= MAX_CLUSTER_SPAN_M
                        {
                            return Some(make_span(first, last_blocked));
                        }
                    }
                } else if let Some(first) = first_blocked {
                    return Some(make_span(first, last_blocked));
                }
                prev = next;
                prev_s = next_s;
            }
        }
        first_blocked.map(|first| make_span(first, last_blocked))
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

#[derive(Clone)]
pub struct ScanGrid {
    valid: bool,
    check_obstacle: bool,
    collision_valid: bool,
    allow_boundary_departure: bool,
    configured_resolution: f64,
    cylinder_offset: f64,
    cylinder_radius: f64,
    clearance_below: f64,
    clearance_above: f64,
    robot_yaw: f64,
    robot_pos: [f64; 3],
    prediction_age_s: f64,
    prediction_horizon_s: f64,
    size_x: i32,
    size_y: i32,
    size_z: i32,
    cell_count: usize,
    resolution: f64,
    axes: [GridAxis; 3],
    aabb_min: [f64; 3],
    aabb_max: [f64; 3],
    aabb_min_eps: [f64; 3],
    aabb_max_eps: [f64; 3],
    grid_from_planning_translation: [f64; 3],
    grid_from_planning_yaw: f64,
    grid_from_planning_cos: f64,
    grid_from_planning_sin: f64,
    gfp_identity: bool,
    no_go_boxes: Vec<LtScanNoGoBox>,
    predictions: Vec<LtScanPrediction>,
    turn_box: Option<ObbBox>,
    body_profile: Option<BodyProfile3d>,
    body_derived: Option<BodyProfileDerived>,
    hit_bounds: Option<Arc<NavTerrain>>,
}

impl ScanGrid {
    #[inline]
    pub fn view<'a>(&'a self, bits: ScanBitmaps<'a>) -> ScanGridView<'a> {
        ScanGridView {
            grid: self,
            bits,
            support_bits: &[],
            obstacle_bits: &[],
            known_free_bits: &[],
            support_z_cols: &[],
            obstacle_z_cols: &[],
            support_cache: None,
        }
    }

    pub fn from_parts(
        cfg: &LtScanGridConfig,
        no_go_boxes: Vec<LtScanNoGoBox>,
        predictions: Vec<LtScanPrediction>,
    ) -> Self {
        let cell_count = if cfg.size_x > 0 && cfg.size_y > 0 && cfg.size_z > 0 {
            (cfg.size_x as usize)
                .checked_mul(cfg.size_y as usize)
                .and_then(|xy| xy.checked_mul(cfg.size_z as usize))
                .unwrap_or(0)
        } else {
            0
        };
        let safe_res = if cfg.resolution.is_finite() && cfg.resolution > 0.0 {
            cfg.resolution
        } else if cfg.configured_resolution.is_finite() && cfg.configured_resolution > 0.0 {
            cfg.configured_resolution
        } else {
            1.0
        };
        let axes = [
            GridAxis::new(cfg.aabb_min[0], safe_res),
            GridAxis::new(cfg.aabb_min[1], safe_res),
            GridAxis::new(cfg.aabb_min[2], safe_res),
        ];
        let axis_origin = [
            (axes[0].base as f64 + axes[0].phase) * safe_res,
            (axes[1].base as f64 + axes[1].phase) * safe_res,
            (axes[2].base as f64 + axes[2].phase) * safe_res,
        ];
        let aabb_min_eps = [
            cfg.aabb_min[0].max(axis_origin[0]) + BOUNDARY_EPSILON,
            cfg.aabb_min[1].max(axis_origin[1]) + BOUNDARY_EPSILON,
            cfg.aabb_min[2].max(axis_origin[2]) + BOUNDARY_EPSILON,
        ];
        let aabb_max_eps = [
            cfg.aabb_max[0] - BOUNDARY_EPSILON,
            cfg.aabb_max[1] - BOUNDARY_EPSILON,
            cfg.aabb_max[2] - BOUNDARY_EPSILON,
        ];
        let gfp_identity = cfg.grid_from_planning_translation == [0.0, 0.0, 0.0]
            && (cfg.grid_from_planning_cos - 1.0).abs() <= 1e-12
            && cfg.grid_from_planning_sin.abs() <= 1e-12;

        Self {
            valid: cfg.valid != 0,
            check_obstacle: cfg.check_obstacle != 0,
            collision_valid: cfg.collision_valid != 0,
            allow_boundary_departure: cfg.allow_boundary_departure != 0,
            configured_resolution: cfg.configured_resolution,
            cylinder_offset: cfg.cylinder_offset,
            cylinder_radius: cfg.cylinder_radius,
            clearance_below: cfg.clearance_below,
            clearance_above: cfg.clearance_above,
            robot_yaw: cfg.robot_yaw,
            robot_pos: cfg.robot_pos,
            prediction_age_s: cfg.prediction_age_s,
            prediction_horizon_s: cfg.prediction_horizon_s,
            size_x: cfg.size_x,
            size_y: cfg.size_y,
            size_z: cfg.size_z,
            cell_count,
            resolution: cfg.resolution,
            axes,
            aabb_min: cfg.aabb_min,
            aabb_max: cfg.aabb_max,
            aabb_min_eps,
            aabb_max_eps,
            grid_from_planning_translation: cfg.grid_from_planning_translation,
            grid_from_planning_yaw: cfg.grid_from_planning_yaw,
            grid_from_planning_cos: cfg.grid_from_planning_cos,
            grid_from_planning_sin: cfg.grid_from_planning_sin,
            gfp_identity,
            no_go_boxes,
            predictions,
            turn_box: None,
            body_profile: None,
            body_derived: None,
            hit_bounds: None,
        }
    }

    pub fn with_body_profile(mut self, profile: BodyProfile3d) -> Self {
        self.body_derived = Some(BodyProfileDerived::new(profile, self.resolution));
        self.body_profile = Some(profile);
        self
    }

    #[inline]
    pub fn body_profile(&self) -> Option<BodyProfile3d> {
        self.body_profile
    }

    /// Attach sub-voxel hit bounds locally for recovery turn refinement.
    pub fn with_hit_bounds(mut self, bounds: Arc<NavTerrain>) -> Self {
        self.hit_bounds = Some(bounds);
        self
    }

    /// Supplement twin-cylinder turns with a symmetric rectangular footprint in the height band.
    pub fn with_turn_box(mut self, half_extents: Option<[f64; 2]>) -> Self {
        self.turn_box = half_extents
            .and_then(|[hx, hy]| ObbBox::symmetric_turn(hx, hy, self.clearance_below, self.clearance_above));
        self
    }

    /// Attach an explicit body-frame OBB (e.g. asymmetric front-boom footprint) for turn/escape sweeps.
    pub fn with_obb_box(mut self, obb: Option<ObbBox>) -> Self {
        self.turn_box = obb.filter(ObbBox::is_valid);
        self
    }

    /// Update per-tick dynamic fields in-place without reallocating the grid.
    pub fn update_dynamic_state(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        allow_boundary_departure: bool,
        prediction_age_s: f64,
        prediction_horizon_s: f64,
        predictions: &[LtScanPrediction],
    ) {
        self.robot_pos = robot_pos;
        self.robot_yaw = robot_yaw;
        self.allow_boundary_departure = allow_boundary_departure;
        self.prediction_age_s = prediction_age_s;
        self.prediction_horizon_s = prediction_horizon_s;
        self.predictions.clear();
        self.predictions.extend_from_slice(predictions);
    }

    #[inline(always)]
    pub fn valid(&self) -> bool {
        self.valid
    }

    #[inline(always)]
    pub fn has_offset_obb(&self) -> bool {
        self.turn_box.is_some_and(|b| b.is_offset_xy())
    }

    #[inline(always)]
    pub fn allow_boundary_departure(&self) -> bool {
        self.allow_boundary_departure
    }

    #[inline(always)]
    pub fn robot_yaw(&self) -> f64 {
        self.robot_yaw
    }

    #[inline(always)]
    pub fn check_obstacle(&self) -> bool {
        self.check_obstacle
    }

    #[inline(always)]
    pub fn collision_valid(&self) -> bool {
        self.collision_valid
    }

    #[inline(always)]
    pub fn cylinder_radius(&self) -> f64 {
        self.cylinder_radius
    }

    #[inline(always)]
    pub fn cylinder_offset(&self) -> f64 {
        self.cylinder_offset
    }

    #[inline(always)]
    pub fn clearance_below(&self) -> f64 {
        self.clearance_below
    }

    #[inline(always)]
    pub fn clearance_above(&self) -> f64 {
        self.clearance_above
    }

    #[inline(always)]
    pub fn dimensions(&self) -> (i32, i32, i32) {
        (self.size_x, self.size_y, self.size_z)
    }

    #[inline(always)]
    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    #[inline(always)]
    pub fn aabb_min(&self) -> [f64; 3] {
        self.aabb_min
    }

    #[inline(always)]
    pub fn no_go_boxes(&self) -> &[LtScanNoGoBox] {
        &self.no_go_boxes
    }

    #[inline(always)]
    pub fn predictions(&self) -> &[LtScanPrediction] {
        &self.predictions
    }

    #[inline(always)]
    pub fn prediction_timing(&self) -> (f64, f64) {
        (self.prediction_age_s, self.prediction_horizon_s)
    }

    #[inline(always)]
    pub fn grid_from_planning_transform(&self) -> ([f64; 3], f64, f64) {
        (
            self.grid_from_planning_translation,
            self.grid_from_planning_cos,
            self.grid_from_planning_sin,
        )
    }

    #[inline(always)]
    pub fn grid_from_planning_yaw(&self) -> f64 {
        self.grid_from_planning_yaw
    }

    #[inline(always)]
    pub fn cell_count(&self) -> usize {
        self.cell_count
    }

    #[inline(always)]
    fn effective_resolution(&self) -> f64 {
        if self.check_obstacle {
            self.resolution
        } else {
            self.configured_resolution
        }
    }

    #[inline(always)]
    fn at_robot_position(&self, p: [f64; 3]) -> bool {
        (p[0] - self.robot_pos[0]).abs() <= 1e-6
            && (p[1] - self.robot_pos[1]).abs() <= 1e-6
            && (p[2] - self.robot_pos[2]).abs() <= 1e-6
    }

    #[inline(always)]
    fn prediction_fraction(&self, ahead_s: f64) -> f64 {
        if self.prediction_horizon_s > 1e-9 {
            ((self.prediction_age_s + ahead_s) / self.prediction_horizon_s).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    #[inline(always)]
    fn to_grid_point(&self, p: [f64; 3]) -> [f64; 3] {
        let c = self.grid_from_planning_cos;
        let s = self.grid_from_planning_sin;
        [
            self.grid_from_planning_translation[0] + c * p[0] - s * p[1],
            self.grid_from_planning_translation[1] + s * p[0] + c * p[1],
            self.grid_from_planning_translation[2] + p[2],
        ]
    }

    #[inline(always)]
    fn occupied_linear(&self, inflated: &[u8], linear: usize) -> bool {
        if !self.collision_valid || linear >= self.cell_count {
            return true;
        }
        let byte_idx = linear >> 3;
        byte_idx >= inflated.len() || (inflated[byte_idx] & (1u8 << (linear & 7))) != 0
    }

    #[inline(always)]
    fn measured_linear(measured: &[u8], linear: usize) -> bool {
        let byte_idx = linear >> 3;
        byte_idx < measured.len() && (measured[byte_idx] & (1u8 << (linear & 7))) != 0
    }

    #[inline(always)]
    fn has_measured_storage(&self, bits: ScanBitmaps<'_>) -> bool {
        !bits.measured.is_empty() && bits.measured.len() == self.cell_count.div_ceil(8)
    }

    #[inline]
    fn occupied_grid_state(&self, bits: ScanBitmaps<'_>, point: [f64; 3]) -> i32 {
        if !finite_vec3(point) {
            return -1;
        }
        if point[0] < self.aabb_min[0] + BOUNDARY_EPSILON
            || point[1] < self.aabb_min[1] + BOUNDARY_EPSILON
            || point[2] < self.aabb_min[2] + BOUNDARY_EPSILON
            || point[0] > self.aabb_max[0] - BOUNDARY_EPSILON
            || point[1] > self.aabb_max[1] - BOUNDARY_EPSILON
            || point[2] > self.aabb_max[2] - BOUNDARY_EPSILON
        {
            return -1;
        }
        let x = self.axes[0].index(point[0]);
        let y = self.axes[1].index(point[1]);
        let z = self.axes[2].index(point[2]);
        if x < 0
            || x >= self.size_x as i64
            || y < 0
            || y >= self.size_y as i64
            || z < 0
            || z >= self.size_z as i64
        {
            return -1;
        }
        let linear = ((z as usize) * (self.size_y as usize) + (y as usize))
            * (self.size_x as usize)
            + (x as usize);
        i32::from(self.occupied_linear(bits.inflated, linear))
    }

    #[inline(always)]
    fn occupied_fast(&self, bits: ScanBitmaps<'_>, planning_point: [f64; 3]) -> i32 {
        if !self.valid {
            return -1;
        }
        let gp = if self.gfp_identity {
            planning_point
        } else {
            self.to_grid_point(planning_point)
        };
        // A reciprocal multiply can select a different cell from the braking DDA.
        self.occupied_grid_state(bits, gp)
    }

    /// Precompute the flat-Z inflated bitmap plane offset once per tick when grid == planning frame.
    #[inline]
    pub fn flat_occ_z_plane(&self, bits: ScanBitmaps<'_>, z_planning: f64) -> Option<usize> {
        if !(self.valid
            && self.check_obstacle
            && self.collision_valid
            && self.no_go_boxes.is_empty()
            && self.gfp_identity
            && z_planning >= self.aabb_min_eps[2]
            && z_planning <= self.aabb_max_eps[2])
            || bits.inflated.len().saturating_mul(8) < self.cell_count
        {
            return None;
        }
        let iz = self.axes[2].index(z_planning) as usize;
        if iz >= self.size_z as usize {
            return None;
        }
        Some(iz * (self.size_y as usize) * (self.size_x as usize))
    }

    /// Twin-cylinder occupancy on the precomputed Z plane.
    #[inline(always)]
    pub fn cylinder_occupancy_flat(
        &self,
        inflated: &[u8],
        x: f64,
        y: f64,
        ox: f64,
        oy: f64,
        z_plane_off: usize,
    ) -> i32 {
        let (sx, sy) = (self.size_x as usize, self.size_y as usize);
        let (min_x, max_x) = (self.aabb_min_eps[0], self.aabb_max_eps[0]);
        let (min_y, max_y) = (self.aabb_min_eps[1], self.aabb_max_eps[1]);
        for (px, py) in [(x + ox, y + oy), (x - ox, y - oy)] {
            if !(px >= min_x && px <= max_x && py >= min_y && py <= max_y) {
                return -1;
            }
            let ix = self.axes[0].index(px) as usize;
            let iy = self.axes[1].index(py) as usize;
            if ix >= sx || iy >= sy {
                return -1;
            }
            if self.occupied_linear(inflated, z_plane_off + iy * sx + ix) {
                return 1;
            }
        }
        0
    }

    #[allow(clippy::too_many_arguments)]
    fn probe_surface_column(
        &self,
        bits: ScanBitmaps<'_>,
        ix: usize,
        iy: usize,
        ref_z: f64,
        ref_floor_z: f64,
        ref_floor_iz: i64,
        support_height_m: f64,
        quant_max_dz: f64,
        z_lo: usize,
        z_hi: usize,
    ) -> SurfaceProbe {
        let sx = self.size_x as usize;
        let sy = self.size_y as usize;
        let sz = self.size_z as usize;
        let plane = sx * sy;
        let xy_lin = iy * sx + ix;
        // Caller supplies effective support height (crouched or standing) in grid-invariant
        // metric units; keep overhead headroom relative to the probed floor elevation.
        let head_above_floor = support_height_m + self.clearance_above.max(0.10);
        let mut best_iz: Option<usize> = None;
        for iz in (z_lo..=z_hi).rev() {
            if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                best_iz = Some(iz);
                break;
            }
        }
        let Some(floor_iz) = best_iz else {
            let obs_hi_ref = self.axes[2]
                .index(ref_floor_z + head_above_floor)
                .clamp(-1, sz as i64 - 1);
            let above_lo = (z_hi as i64 + 1).min(sz as i64);
            if above_lo <= obs_hi_ref {
                for iz in (above_lo as usize)..=(obs_hi_ref as usize) {
                    if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                        return SurfaceProbe::Blocked;
                    }
                }
            }
            return SurfaceProbe::Missing;
        };
        let floor_z = self.aabb_min[2] + (floor_iz as f64 + 0.5) * self.resolution;
        if (floor_z - ref_floor_z).abs() > quant_max_dz + 1e-6 {
            return SurfaceProbe::Blocked;
        }
        // Reject vertical walls or solid curbs (> max_dz) continuing past the upper search bound.
        if floor_iz == z_hi
            && floor_iz + 1 < sz
            && Self::measured_linear(bits.measured, (floor_iz + 1) * plane + xy_lin)
        {
            return SurfaceProbe::Blocked;
        }
        let obs_lo = self.axes[2]
            .index(floor_z + quant_max_dz.max(self.resolution * 2.5))
            .max(floor_iz as i64 + 1)
            .min(z_hi as i64 + 1)
            .min(sz as i64);
        let obs_hi = self.axes[2]
            .index(floor_z + head_above_floor)
            .clamp(-1, sz as i64 - 1);
        if obs_lo <= obs_hi {
            for iz in (obs_lo as usize)..=(obs_hi as usize) {
                if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                    return SurfaceProbe::Blocked;
                }
            }
        }
        // Preserve continuous metric elevation when already in the measured ground layer so
        // 5 cm voxel quantization (or 1-ULP boundary drift at z = 0) cannot jump `ref_floor_z`.
        if floor_iz as i64 == ref_floor_iz
            || (floor_z - ref_floor_z).abs() <= 0.5 * self.resolution + 1e-6
        {
            return SurfaceProbe::Clear(ref_z);
        }
        SurfaceProbe::Clear(ref_z + (floor_z - ref_floor_z).clamp(-quant_max_dz, quant_max_dz))
    }

    /// Probe clean ground elevation at `(x, y)` relative to `ref_z`, distinguishing
    /// traversable ground from vertical barriers/curbs/overhangs (`Blocked`) and unobserved columns (`Missing`).
    /// Clear neighboring ground cells bridge 1-2 voxel scan holes even next to walls, handrails, or next risers;
    /// returns `Blocked` only if the center column is blocked or no clear ground exists in the neighborhood.
    fn probe_surface_z(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
    ) -> SurfaceProbe {
        let max_ring = ((0.10 / self.resolution).round() as i64).clamp(1, 2);
        self.probe_surface_z_ring(bits, x, y, ref_z, support_height_m, max_dz, max_ring)
    }

    #[allow(clippy::too_many_arguments)]
    fn probe_surface_z_ring(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
        max_ring: i64,
    ) -> SurfaceProbe {
        if !self.valid
            || !self.collision_valid
            || !x.is_finite()
            || !y.is_finite()
            || !ref_z.is_finite()
            || !support_height_m.is_finite()
            || support_height_m <= 0.05
            || !max_dz.is_finite()
            || max_dz <= 0.0
            || self.size_x <= 0
            || self.size_y <= 0
            || self.size_z <= 0
        {
            return SurfaceProbe::Missing;
        }
        let gp = self.to_grid_point([x, y, ref_z]);
        let ix = self.axes[0].index(gp[0]);
        let iy = self.axes[1].index(gp[1]);
        if ix < 0 || ix >= self.size_x as i64 || iy < 0 || iy >= self.size_y as i64 {
            return SurfaceProbe::Missing;
        }
        let sz = self.size_z as usize;
        let ref_floor_z = gp[2] - support_height_m;
        let ref_floor_iz = self.axes[2].index(ref_floor_z);
        // Include half-voxel quantization tolerance so a real `max_dz` riser (e.g. 0.23 m on
        // a 0.05 m grid: 0.025 -> 0.255 m, layer 0 -> layer 5) resolves cleanly while a 0.28 m
        // solid box exceeds `quant_max_dz` or continues into `z_hi + 1` and returns Blocked.
        let quant_max_dz = max_dz + 0.5 * self.resolution;
        let z_lo = self.axes[2]
            .index(ref_floor_z - quant_max_dz)
            .clamp(0, sz as i64 - 1) as usize;
        let z_hi = self.axes[2]
            .index(ref_floor_z + quant_max_dz)
            .clamp(0, sz as i64 - 1) as usize;
        let center = self.probe_surface_column(
            bits,
            ix as usize,
            iy as usize,
            ref_z,
            ref_floor_z,
            ref_floor_iz,
            support_height_m,
            quant_max_dz,
            z_lo,
            z_hi,
        );
        if center != SurfaceProbe::Missing {
            return center;
        }
        let mut saw_blocked = false;
        for r in 1..=max_ring {
            let mut sum_dz = 0.0_f64;
            let mut count = 0usize;
            for dy in -r..=r {
                for dx in -r..=r {
                    if dx.abs().max(dy.abs()) != r {
                        continue;
                    }
                    let nx = ix + dx;
                    let ny = iy + dy;
                    if nx < 0 || nx >= self.size_x as i64 || ny < 0 || ny >= self.size_y as i64 {
                        continue;
                    }
                    match self.probe_surface_column(
                        bits,
                        nx as usize,
                        ny as usize,
                        ref_z,
                        ref_floor_z,
                        ref_floor_iz,
                        support_height_m,
                        quant_max_dz,
                        z_lo,
                        z_hi,
                    ) {
                        SurfaceProbe::Blocked => saw_blocked = true,
                        SurfaceProbe::Clear(z) => {
                            sum_dz += z - ref_z;
                            count += 1;
                        }
                        SurfaceProbe::Missing => {}
                    }
                }
            }
            if count > 0 {
                return SurfaceProbe::Clear(ref_z + sum_dz / count as f64);
            }
        }
        if saw_blocked {
            SurfaceProbe::Blocked
        } else {
            SurfaceProbe::Missing
        }
    }

    /// Estimate gently-sloped or discrete-step floor elevation at `(x, y)` relative to `ref_z`,
    /// bounded by `max_dz` while rejecting columns with vertical obstacles above ground.
    pub fn follow_surface_z(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
    ) -> f64 {
        match self.probe_surface_z(bits, x, y, ref_z, support_height_m, max_dz) {
            SurfaceProbe::Clear(z) => z,
            SurfaceProbe::Blocked | SurfaceProbe::Missing => ref_z,
        }
    }

    /// Follow terrain elevation using front/rear wheelbase support along confirmed
    /// stair `pitch` (`|pitch| > 0.08`) and report probe status (`1` Clear, `0` Missing, `-1` Blocked).
    #[allow(clippy::too_many_arguments)]
    pub fn follow_surface_z_probed(
        &self,
        bits: ScanBitmaps<'_>,
        x: f64,
        y: f64,
        yaw: f64,
        ref_z: f64,
        support_height_m: f64,
        max_dz: f64,
        step_fwd_m: f64,
        pitch: f64,
    ) -> (f64, i8) {
        let center = self.probe_surface_z(bits, x, y, ref_z, support_height_m, max_dz);
        if matches!(center, SurfaceProbe::Blocked) {
            return (ref_z, -1);
        }
        if !pitch.is_finite() || pitch.abs() <= 0.08 || !yaw.is_finite() {
            return match center {
                SurfaceProbe::Clear(z) => (z, 1),
                SurfaceProbe::Missing => (ref_z, 0),
                SurfaceProbe::Blocked => (ref_z, -1),
            };
        }
        let off = self.cylinder_offset;
        let (sy, cy) = yaw.sin_cos();
        let (fx, fy) = (x + off * cy, y + off * sy);
        let (rx, ry) = (x - off * cy, y - off * sy);
        match center {
            SurfaceProbe::Clear(zc) => {
                let front = self.probe_surface_z(bits, fx, fy, zc, support_height_m, max_dz);
                if matches!(front, SurfaceProbe::Blocked) {
                    return (ref_z, -1);
                }
                let rear = self.probe_surface_z(bits, rx, ry, zc, support_height_m, max_dz);
                let zr = match rear {
                    SurfaceProbe::Clear(z) => z,
                    SurfaceProbe::Missing | SurfaceProbe::Blocked => {
                        zc - (off * pitch.tan()).clamp(-max_dz, max_dz)
                    }
                };
                let zf = match front {
                    SurfaceProbe::Clear(z) => z,
                    SurfaceProbe::Missing => {
                        if matches!(rear, SurfaceProbe::Clear(zr_hit) if (zc - zr_hit).abs() <= 0.03) {
                            zc
                        } else {
                            zc + (off * pitch.tan()).clamp(-max_dz, max_dz)
                        }
                    }
                    SurfaceProbe::Blocked => unreachable!(),
                };
                let mid = 0.5 * (zf + zr);
                let support_z = if pitch > 0.0 { zc.max(mid) } else { zc.min(mid) };
                (support_z.clamp(ref_z - max_dz, ref_z + max_dz), 1)
            }
            SurfaceProbe::Missing => {
                if step_fwd_m.is_finite() && max_dz.is_finite() && max_dz > 0.0 {
                    (ref_z + (step_fwd_m * pitch.tan()).clamp(-max_dz, max_dz), 0)
                } else {
                    (ref_z, 0)
                }
            }
            SurfaceProbe::Blocked => (ref_z, -1),
        }
    }

    /// Estimate consistent ahead stair/ramp nose-up pitch (rad) within 1.60 m along `heading`.
    pub fn estimate_forward_pitch(
        &self,
        bits: ScanBitmaps<'_>,
        pos: [f64; 3],
        heading: f64,
        support_height_m: f64,
    ) -> f64 {
        if !self.valid
            || !self.collision_valid
            || !self.check_obstacle
            || self.has_offset_obb()
            || !finite_vec3(pos)
            || !heading.is_finite()
            || !support_height_m.is_finite()
            || support_height_m <= 0.05
        {
            return 0.0;
        }
        let z0 = match self.probe_surface_z(bits, pos[0], pos[1], pos[2], support_height_m, 0.22) {
            SurfaceProbe::Clear(z) => z,
            SurfaceProbe::Blocked => return 0.0,
            SurfaceProbe::Missing => pos[2],
        };
        let (sh, ch) = heading.sin_cos();
        let step_d = self.resolution.clamp(0.04, 0.08);
        let max_steps = (1.60 / step_d).round() as usize;
        let track_half = self
            .body_profile
            .map_or(0.24, |p| p.track_half_m.max(0.10));
        let max_pitch = self
            .body_profile
            .map_or(0.65, |p| p.max_climb_pitch_rad.clamp(0.65, 0.78));
        let lat_offs = [0.0, -track_half, track_half];
        const STEP_MAX_DZ: f64 = 0.22;

        let mut slopes = [0.0_f64; 3];
        let mut slope_count = 0usize;
        let mut side_blocked = 0usize;
        for &lat in &lat_offs {
            let mut z_cur = z0;
            let mut hits = 0usize;
            let mut empty_run = 0usize;
            let mut last_d = 0.0_f64;
            let mut last_dz = 0.0_f64;
            let mut first_change_d = 0.0_f64;
            let mut first_change_z = 0.0_f64;
            let mut last_change_d = 0.0_f64;
            let mut last_change_z = 0.0_f64;
            for step_idx in 1..=max_steps {
                let d = (step_idx as f64) * step_d;
                let x = pos[0] + d * ch - lat * sh;
                let y = pos[1] + d * sh + lat * ch;
                match self.probe_surface_z(bits, x, y, z_cur, support_height_m, STEP_MAX_DZ) {
                    SurfaceProbe::Clear(nz) => {
                        if hits > 0 && (nz - z_cur).abs() >= 0.04 {
                            if first_change_d == 0.0 {
                                first_change_d = d;
                                first_change_z = nz;
                            }
                            last_change_d = d;
                            last_change_z = nz;
                        }
                        z_cur = nz;
                        hits += 1;
                        empty_run = 0;
                        last_d = d;
                        last_dz = nz - z0;
                    }
                    SurfaceProbe::Blocked => {
                        if lat == 0.0 {
                            return 0.0;
                        }
                        side_blocked += 1;
                        if side_blocked >= 2 {
                            return 0.0;
                        }
                        break;
                    }
                    SurfaceProbe::Missing => {
                        empty_run += 1;
                        if (empty_run as f64) * step_d >= 0.32 {
                            break;
                        }
                    }
                }
            }
            if hits >= 3 && last_d >= 0.40 && last_dz.abs() >= 0.10 {
                let span_d = last_change_d - first_change_d;
                let span_dz = last_change_z - first_change_z;
                let slope = if first_change_d > 0.0
                    && span_d >= 0.18
                    && span_dz.abs() >= 0.08
                    && span_dz * last_dz > 0.0
                {
                    span_dz.atan2(span_d)
                } else if last_change_d >= 0.20
                    && (last_d - last_change_d) <= 0.28
                    && (last_change_z - z0).abs() >= 0.10
                {
                    (last_change_z - z0).atan2(last_change_d)
                } else {
                    last_dz.atan2(last_d)
                };
                slopes[slope_count] = slope;
                slope_count += 1;
            }
        }
        if slope_count < 2 {
            return 0.0;
        }
        let sign = slopes[0].signum();
        if sign == 0.0 || slopes[..slope_count].iter().any(|s| s * sign <= 0.0) {
            return 0.0;
        }
        slopes[..slope_count].sort_by(|a, b| a.total_cmp(b));
        let pitch = if slope_count == 2 {
            0.5 * (slopes[0] + slopes[1])
        } else {
            slopes[1]
        };
        if pitch.abs() <= 0.08 {
            0.0
        } else {
            pitch.clamp(-max_pitch, max_pitch)
        }
    }

    pub fn occupied_grid_segment(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        end: [f64; 3],
        leave_initial_cell: bool,
    ) -> i32 {
        let start_state = self.occupied_grid_state(bits, start);
        let end_state = self.occupied_grid_state(bits, end);
        if start_state < 0 || end_state < 0 {
            return -1;
        }
        if (!leave_initial_cell && start_state != 0) || end_state != 0 {
            return 1;
        }
        let from = [
            self.axes[0].coordinate(start[0]),
            self.axes[1].coordinate(start[1]),
            self.axes[2].coordinate(start[2]),
        ];
        let to = [
            self.axes[0].coordinate(end[0]),
            self.axes[1].coordinate(end[1]),
            self.axes[2].coordinate(end[2]),
        ];
        let mut cell = [0i64; 3];
        let mut target = [0i64; 3];
        let mut step = [0i32; 3];
        let mut next = [f64::INFINITY; 3];
        let mut delta = [0.0_f64; 3];
        for axis in 0..3 {
            cell[axis] = (from[axis].floor() as i64) - self.axes[axis].base;
            target[axis] = (to[axis].floor() as i64) - self.axes[axis].base;
            if cell[axis] == target[axis] {
                continue;
            }
            let dir = to[axis] - from[axis];
            step[axis] = if dir > 0.0 { 1 } else { -1 };
            delta[axis] = 1.0 / dir.abs();
            let boundary = from[axis].floor() + if step[axis] > 0 { 1.0 } else { 0.0 };
            next[axis] = (boundary - from[axis]) / dir;
        }
        let init_xy = (cell[0], cell[1]);
        let moves_xy = (target[0], target[1]) != init_xy;
        let (sx, sy) = (self.size_x as usize, self.size_y as usize);
        while cell != target {
            let crossing = next[0].min(next[1]).min(next[2]);
            let tol = 4.0 * f64::EPSILON * (1.0_f64).max(crossing.abs());
            let crosses = [
                next[0] - crossing <= tol,
                next[1] - crossing <= tol,
                next[2] - crossing <= tol,
            ];
            for dir in [1i32, -1i32] {
                let mut moved = false;
                for axis in 0..3 {
                    if !crosses[axis] || step[axis] != dir {
                        continue;
                    }
                    cell[axis] += step[axis] as i64;
                    next[axis] = if cell[axis] == target[axis] {
                        f64::INFINITY
                    } else {
                        next[axis] + delta[axis]
                    };
                    moved = true;
                }
                if !moved {
                    continue;
                }
                // On sloped/stair wall departures, Z can step within `(init_ix, init_iy)` before
                // exiting laterally; skip only that initial inflated wall column when moving in XY.
                let in_init_col = leave_initial_cell
                    && start_state != 0
                    && moves_xy
                    && (cell[0], cell[1]) == init_xy;
                if in_init_col {
                    continue;
                }
                let linear =
                    ((cell[2] as usize) * sy + (cell[1] as usize)) * sx + (cell[0] as usize);
                if self.occupied_linear(bits.inflated, linear) {
                    return 1;
                }
            }
        }
        0
    }

    #[inline]
    pub fn no_go_pose(&self, center: [f64; 3], yaw: f64, padding: f64) -> bool {
        if self.no_go_boxes.is_empty() {
            return false;
        }
        let pos = self.to_grid_point(center);
        let (sy, cy) = (yaw + self.grid_from_planning_yaw).sin_cos();
        let r = self.cylinder_radius + padding;
        let r_sq = r * r;
        for region in &self.no_go_boxes {
            if pos[2] + self.clearance_above + padding < region.min[2]
                || pos[2] - self.clearance_below - padding > region.max[2]
            {
                continue;
            }
            for sign in [-1.0_f64, 1.0_f64] {
                let x = pos[0] + sign * self.cylinder_offset * cy;
                let y = pos[1] + sign * self.cylinder_offset * sy;
                let dx = (region.min[0] - x).max(0.0).max(x - region.max[0]);
                let dy = (region.min[1] - y).max(0.0).max(y - region.max[1]);
                if dx * dx + dy * dy <= r_sq {
                    return true;
                }
            }
        }
        false
    }

    fn no_go_sweep(&self, start: [f64; 3], start_yaw: f64, end: [f64; 3], end_yaw: f64) -> bool {
        if self.no_go_boxes.is_empty() {
            return false;
        }
        if self.no_go_pose(start, start_yaw, 0.0) || self.no_go_pose(end, end_yaw, 0.0) {
            return true;
        }
        let angle = normalize_angle(end_yaw - start_yaw);
        let (dx, dy, dz) = (end[0] - start[0], end[1] - start[1], end[2] - start[2]);
        let travel = (dx * dx + dy * dy + dz * dz).sqrt() + self.cylinder_offset * angle.abs();
        let samples = 1.max((travel / BODY_SWEEP_SPACING_M).ceil() as i32);
        let pad = travel / (2.0 * (samples as f64));
        for i in 0..samples {
            let t = ((i as f64) + 0.5) / (samples as f64);
            if self.no_go_pose(
                [start[0] + t * dx, start[1] + t * dy, start[2] + t * dz],
                start_yaw + t * angle,
                pad,
            ) {
                return true;
            }
        }
        false
    }

    fn obb_pose_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        obb: ObbBox,
        center: [f64; 3],
        yaw: f64,
        pad: f64,
    ) -> i32 {
        if !self.valid || !finite_vec3(center) || !yaw.is_finite() {
            return -1;
        }
        let gp = self.to_grid_point(center);
        let (sin, cos) = (yaw + self.grid_from_planning_yaw).sin_cos();
        for region in &self.no_go_boxes {
            let box_aabb = LtNavAabb {
                center: LtNavVec3 {
                    x: 0.5 * (region.min[0] + region.max[0]),
                    y: 0.5 * (region.min[1] + region.max[1]),
                    z: 0.5 * (region.min[2] + region.max[2]),
                },
                half_size: LtNavVec3 {
                    x: 0.5 * (region.max[0] - region.min[0]),
                    y: 0.5 * (region.max[1] - region.min[1]),
                    z: 0.5 * (region.max[2] - region.min[2]),
                },
            };
            if obb.intersects_aabb(gp, cos, sin, pad, &box_aabb) {
                return 1;
            }
        }
        if !self.check_obstacle {
            return 0;
        }
        if !self.has_measured_storage(bits) {
            return -1;
        }
        let (lo, hi) = obb.world_bounds(gp, cos, sin, pad);
        for i in 0..3 {
            if lo[i] <= self.aabb_min[i] || hi[i] >= self.aabb_max[i] {
                return -1;
            }
        }
        let res = self.resolution;
        let half_res = 0.5 * res;
        let x0 = ((lo[0] - CONTACT_EPSILON - self.aabb_min[0]) / res).floor() as i32;
        let y0 = ((lo[1] - CONTACT_EPSILON - self.aabb_min[1]) / res).floor() as i32;
        let z0 = ((lo[2] - CONTACT_EPSILON - self.aabb_min[2]) / res).floor() as i32;
        let x1 = ((hi[0] + CONTACT_EPSILON - self.aabb_min[0]) / res).floor() as i32;
        let y1 = ((hi[1] + CONTACT_EPSILON - self.aabb_min[1]) / res).floor() as i32;
        let z1 = ((hi[2] + CONTACT_EPSILON - self.aabb_min[2]) / res).floor() as i32;
        let (sx, sy, sz) = (self.size_x, self.size_y, self.size_z);
        let (sx_u, sy_u) = (sx as usize, sy as usize);
        if x0 < 0 || x1 >= sx {
            return -1;
        }
        let hit_bounds = self.hit_bounds.as_deref();
        for z in z0..=z1 {
            if z < 0 || z >= sz {
                return -1;
            }
            let cz = self.aabb_min[2] + ((z as f64) + 0.5) * res;
            let z_plane = (z as usize) * sy_u;
            for y in y0..=y1 {
                if y < 0 || y >= sy {
                    return -1;
                }
                let cy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                let row_base = (z_plane + (y as usize)) * sx_u;
                let first = (row_base + x0 as usize) / 8;
                let last = (row_base + x1 as usize) / 8;
                if bits.measured[first..=last].iter().all(|&byte| byte == 0) {
                    continue;
                }
                for x in x0..=x1 {
                    if !Self::measured_linear(bits.measured, row_base + (x as usize)) {
                        continue;
                    }
                    let cell = LtNavAabb {
                        center: LtNavVec3 {
                            x: self.aabb_min[0] + ((x as f64) + 0.5) * res,
                            y: cy,
                            z: cz,
                        },
                        half_size: LtNavVec3 {
                            x: half_res,
                            y: half_res,
                            z: half_res,
                        },
                    };
                    if !obb.intersects_aabb(gp, cos, sin, pad, &cell) {
                        continue;
                    }
                    if let Some(hb) = hit_bounds {
                        if hb.hit_bounds_clear_obb(&obb, gp, cos, sin, pad, &cell) {
                            continue;
                        }
                    }
                    return 1;
                }
            }
        }
        0
    }

    fn obb_sweep_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        obb: ObbBox,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        if !self.valid
            || !start_yaw.is_finite()
            || !end_yaw.is_finite()
            || !finite_vec3(start)
            || !finite_vec3(end)
        {
            return -1;
        }
        let distance = body::sweep_bound(obb.sweep_radius(), start, start_yaw, end, end_yaw);
        let start_state = self.obb_pose_occupancy(bits, obb, start, start_yaw, 0.0);
        if start_state != 0 || distance <= 1e-12 {
            return start_state;
        }
        let end_state = self.obb_pose_occupancy(bits, obb, end, end_yaw, 0.0);
        if end_state != 0 {
            return end_state;
        }
        let spacing = BODY_SWEEP_SPACING_M.min(0.25 * self.resolution);
        let samples = 1.max((distance / spacing).ceil() as i32);
        let pad = distance / (2.0 * (samples as f64));
        let yaw_delta = body::shortest_yaw_delta(start_yaw, end_yaw);
        for sample in 0..samples {
            let t = ((sample as f64) + 0.5) / (samples as f64);
            let pos = [
                start[0] + t * (end[0] - start[0]),
                start[1] + t * (end[1] - start[1]),
                start[2] + t * (end[2] - start[2]),
            ];
            let state = self.obb_pose_occupancy(bits, obb, pos, start_yaw + t * yaw_delta, pad);
            if state != 0 {
                return state;
            }
        }
        0
    }

    #[inline]
    pub fn cylinder_occupancy(&self, bits: ScanBitmaps<'_>, center: [f64; 3], yaw: f64) -> i32 {
        if !self.valid {
            return -1;
        }
        let (s, c) = yaw.sin_cos();
        self.cylinder_occupancy_pitched(bits, center, yaw, c, s, 0.0)
    }

    #[inline]
    pub fn cylinder_occupancy_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        yaw: f64,
        c: f64,
        s: f64,
        z_half_delta: f64,
    ) -> i32 {
        if !self.valid {
            return -1;
        }
        if !self.no_go_boxes.is_empty() && self.no_go_pose(center, yaw, 0.0) {
            return 1;
        }
        if !self.check_obstacle {
            return 0;
        }
        let front = self.occupied_fast(
            bits,
            [
                center[0] + self.cylinder_offset * c,
                center[1] + self.cylinder_offset * s,
                center[2] + z_half_delta,
            ],
        );
        if front != 0 {
            return front;
        }
        self.occupied_fast(
            bits,
            [
                center[0] - self.cylinder_offset * c,
                center[1] - self.cylinder_offset * s,
                center[2] - z_half_delta,
            ],
        )
    }

    fn surface_cylinder_z_endpoints(
        &self,
        bits: ScanBitmaps<'_>,
        pos: [f64; 3],
        cos_yaw: f64,
        sin_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> Option<SurfaceEndpoints> {
        let max_ring = ((0.10 / self.resolution).round() as i64).clamp(1, 2);
        self.surface_cylinder_z_endpoints_anchored(
            bits,
            pos,
            cos_yaw,
            sin_yaw,
            pose_pitch,
            support_height_m,
            None,
            max_ring,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn surface_cylinder_z_endpoints_anchored(
        &self,
        bits: ScanBitmaps<'_>,
        pos: [f64; 3],
        cos_yaw: f64,
        sin_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
        pre_probed_center_z: Option<f64>,
        max_ring: i64,
    ) -> Option<SurfaceEndpoints> {
        let pitch_dz = if pose_pitch.abs() > 0.08 {
            self.cylinder_offset * pose_pitch.sin()
        } else {
            0.0
        };
        if !support_height_m.is_finite()
            || support_height_m <= 0.05
            || self.cylinder_offset <= 1e-6
        {
            return Some(SurfaceEndpoints {
                z_front: pos[2] + pitch_dz,
                z_rear: pos[2] - pitch_dz,
                floor_front: None,
                floor_rear: None,
            });
        }
        let ox = self.cylinder_offset * cos_yaw;
        let oy = self.cylinder_offset * sin_yaw;
        // Anchor front/rear probes to actual ground under `pos` (never `pos[2] ± pitch_dz`)
        // so pitch cannot stack with `SURFACE_MAX_DZ_M` to vault a 0.28 m curb on a landing.
        // Propagate `SurfaceProbe::Blocked` as `None` so callers fail closed instead of
        // folding blocked columns back onto `pos[2]`.
        let probe_ref_z = if let Some(cz) = pre_probed_center_z {
            cz
        } else {
            match self.probe_surface_z_ring(
                bits,
                pos[0],
                pos[1],
                pos[2],
                support_height_m,
                SURFACE_MAX_DZ_M,
                max_ring,
            ) {
                SurfaceProbe::Clear(z) => z,
                SurfaceProbe::Blocked => return None,
                SurfaceProbe::Missing => pos[2],
            }
        };
        let quant_span_min = SURFACE_MAX_DZ_M + 0.5 * self.resolution;
        let probe_end = |dx: f64, dy: f64| -> SurfaceProbe {
            if self.cylinder_offset <= 0.22 {
                self.probe_surface_z_ring(
                    bits,
                    pos[0] + dx,
                    pos[1] + dy,
                    probe_ref_z,
                    support_height_m,
                    SURFACE_MAX_DZ_M,
                    max_ring,
                )
            } else {
                let mid = self.probe_surface_z_ring(
                    bits,
                    pos[0] + 0.5 * dx,
                    pos[1] + 0.5 * dy,
                    probe_ref_z,
                    support_height_m,
                    SURFACE_MAX_DZ_M,
                    max_ring,
                );
                let mid_ref = match mid {
                    SurfaceProbe::Clear(z) => z,
                    SurfaceProbe::Blocked => return SurfaceProbe::Blocked,
                    SurfaceProbe::Missing => probe_ref_z,
                };
                match self.probe_surface_z_ring(
                    bits,
                    pos[0] + dx,
                    pos[1] + dy,
                    mid_ref,
                    support_height_m,
                    SURFACE_MAX_DZ_M,
                    max_ring,
                ) {
                    SurfaceProbe::Clear(z) => {
                        let span = (self.cylinder_offset * 1.15).max(quant_span_min);
                        SurfaceProbe::Clear(z.clamp(probe_ref_z - span, probe_ref_z + span))
                    }
                    other => other,
                }
            }
        };
        let fp = probe_end(ox, oy);
        let rp = probe_end(-ox, -oy);
        let (mut z_front, floor_front) = match fp {
            SurfaceProbe::Clear(z) => (z, Some(z - support_height_m)),
            SurfaceProbe::Blocked => return None,
            SurfaceProbe::Missing => (pos[2] + pitch_dz, None),
        };
        let (mut z_rear, floor_rear) = match rp {
            SurfaceProbe::Clear(z) => (z, Some(z - support_height_m)),
            SurfaceProbe::Blocked => return None,
            SurfaceProbe::Missing => (pos[2] - pitch_dz, None),
        };
        // Preserve crouched body height on flat/sloped ground without pulling a stair-straddling
        // robot downward into risers.
        if pos[2] < probe_ref_z - 0.04 && pos[2] < z_front.min(z_rear) - 0.04 {
            let crouch = pos[2] - probe_ref_z;
            z_front += crouch;
            z_rear += crouch;
        }
        Some(SurfaceEndpoints {
            z_front,
            z_rear,
            floor_front,
            floor_rear,
        })
    }

    /// Verify whether a shin-layer inflated hit (`z_shin`) is caused by a genuine non-climbable
    /// obstacle (e.g. >=0.28 m solid box, side box, crossbar, or inflated-only negative obstacle)
    /// rather than a climbable stair tread `k+2` reachable via an intermediate tread `k+1`.
    #[allow(clippy::too_many_arguments)]
    fn shin_voxel_blocked(
        &self,
        bits: ScanBitmaps<'_>,
        cyl_xy: [f64; 2],
        floor_z: f64,
        z_cyl: f64,
        z_shin: f64,
        support_height_m: f64,
    ) -> bool {
        if bits.measured.is_empty() || self.resolution <= 1e-6 {
            return true;
        }
        let sx = self.size_x as usize;
        let sy = self.size_y as usize;
        let sz = self.size_z as usize;
        if sx == 0 || sy == 0 || sz == 0 {
            return true;
        }
        let plane = sx * sy;
        let gc = self.to_grid_point([cyl_xy[0], cyl_xy[1], z_shin]);
        let gf_z = self.to_grid_point([cyl_xy[0], cyl_xy[1], floor_z])[2];
        let cx = self.axes[0].index(gc[0]);
        let cy = self.axes[1].index(gc[1]);
        let iz_shin = self.axes[2].index(gc[2]);
        let iz_floor = self.axes[2].index(gf_z);
        let dz_up = (self.clearance_below / self.resolution).ceil().max(1.0) as i64;
        let dz_dn = (self.clearance_above / self.resolution).ceil().max(1.0) as i64;
        let iz_lo = (iz_shin - dz_up).max(iz_floor + 1).clamp(0, sz as i64 - 1);
        let iz_hi = (iz_shin + dz_dn).clamp(0, sz as i64 - 1);
        if iz_lo > iz_hi {
            return true;
        }
        let r = self.cylinder_radius.max(self.resolution);
        let r_cells = (r / self.resolution).ceil() as i64;
        let r_sq = (r + 0.5 * self.resolution).powi(2);
        let mut saw_measured = false;
        for dy in -r_cells..=r_cells {
            let ny = cy + dy;
            if ny < 0 || ny >= sy as i64 {
                continue;
            }
            let vy = self.aabb_min[1] + (ny as f64 + 0.5) * self.resolution;
            let dgy = vy - gc[1];
            let row_off = (ny as usize) * sx;
            for dx in -r_cells..=r_cells {
                let nx = cx + dx;
                if nx < 0 || nx >= sx as i64 {
                    continue;
                }
                let vx = self.aabb_min[0] + (nx as f64 + 0.5) * self.resolution;
                let dgx = vx - gc[0];
                if dgx * dgx + dgy * dgy > r_sq {
                    continue;
                }
                let xy_lin = row_off + (nx as usize);
                let mut col_hit = false;
                for iz in (iz_lo as usize)..=(iz_hi as usize) {
                    if Self::measured_linear(bits.measured, iz * plane + xy_lin) {
                        col_hit = true;
                        break;
                    }
                }
                if !col_hit {
                    continue;
                }
                saw_measured = true;
                let (dpx, dpy) = if self.gfp_identity {
                    (dgx, dgy)
                } else {
                    (
                        self.grid_from_planning_cos * dgx + self.grid_from_planning_sin * dgy,
                        -self.grid_from_planning_sin * dgx + self.grid_from_planning_cos * dgy,
                    )
                };
                let m = [cyl_xy[0] + dpx, cyl_xy[1] + dpy];
                if matches!(
                    self.probe_surface_z(
                        bits,
                        m[0],
                        m[1],
                        z_cyl,
                        support_height_m,
                        SURFACE_MAX_DZ_M,
                    ),
                    SurfaceProbe::Clear(_)
                ) {
                    continue;
                }
                if dpx * dpx + dpy * dpy >= 0.20 * 0.20 {
                    let mid = [0.5 * (cyl_xy[0] + m[0]), 0.5 * (cyl_xy[1] + m[1])];
                    if let SurfaceProbe::Clear(z_mid) = self.probe_surface_z(
                        bits,
                        mid[0],
                        mid[1],
                        z_cyl,
                        support_height_m,
                        SURFACE_MAX_DZ_M,
                    ) {
                        if z_mid > z_cyl + 0.08
                            && matches!(
                                self.probe_surface_z(
                                    bits,
                                    m[0],
                                    m[1],
                                    z_mid,
                                    support_height_m,
                                    SURFACE_MAX_DZ_M,
                                ),
                                SurfaceProbe::Clear(_)
                            )
                        {
                            continue;
                        }
                    }
                }
                return true;
            }
        }
        !saw_measured
    }

    /// Evaluate twin-cylinder occupancy on `ep`, applying symmetric 1-voxel climbable-riser
    /// inflation lift to front/rear endpoints and Thunder-class shin-layer verification.
    /// Returns `(lifted_endpoints, occupancy)` so braking and boundary-departure reuse the
    /// exact lifted Z heights.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn evaluate_surface_endpoints(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        yaw: f64,
        cy: f64,
        sy: f64,
        mut ep: SurfaceEndpoints,
        support_height_m: f64,
    ) -> (SurfaceEndpoints, i32) {
        let z_mid = 0.5 * (ep.z_front + ep.z_rear);
        let z_half = 0.5 * (ep.z_front - ep.z_rear);
        let mut occ = self.cylinder_occupancy_pitched(
            bits,
            [center[0], center[1], z_mid],
            yaw,
            cy,
            sy,
            z_half,
        );
        // On a 5 cm grid, a climbable 0.23 m riser (e.g. 0.025 -> 0.255 m, layer 0 -> layer 5)
        // inflates 1 voxel into the lower cylinder layer while within `cylinder_radius` of the
        // riser face. Once a climbable riser termination with open tread headroom is confirmed
        // (`SurfaceProbe::Clear`), verify clearance 1 voxel higher symmetrically for both front
        // and rear cylinders so 0.23 m ascent/descent passes while 0.28 m boxes/walls/beams stop.
        if occ == 1
            && self.check_obstacle
            && support_height_m.is_finite()
            && support_height_m > 0.05
            && !(!self.no_go_boxes.is_empty() && self.no_go_pose(center, yaw, 0.0))
        {
            let ox = self.cylinder_offset * cy;
            let oy = self.cylinder_offset * sy;
            let lead = self.cylinder_offset + self.cylinder_radius;
            let front_pos = [center[0] + ox, center[1] + oy];
            let rear_pos = [center[0] - ox, center[1] - oy];
            let mut front_occ = self.occupied_fast(bits, [front_pos[0], front_pos[1], ep.z_front]);
            let mut rear_occ = self.occupied_fast(bits, [rear_pos[0], rear_pos[1], ep.z_rear]);
            let try_lift = |end_xy: [f64; 2],
                            z_end: f64,
                            other_floor: Option<f64>,
                            other_z: f64,
                            sign: f64|
             -> (f64, i32) {
                let mut z_cap: Option<f64> = None;
                if other_floor.is_some() && other_z > z_end + 0.15 {
                    z_cap = Some(other_z);
                } else if let SurfaceProbe::Clear(z_beyond) = self.probe_surface_z(
                    bits,
                    center[0] + sign * lead * cy,
                    center[1] + sign * lead * sy,
                    z_end,
                    support_height_m,
                    SURFACE_MAX_DZ_M,
                ) {
                    if z_beyond > z_end + 0.15 {
                        z_cap = Some(z_beyond);
                    }
                }
                if let Some(cap) = z_cap {
                    let z_lift = (z_end + self.resolution).min(cap);
                    let lifted_occ = self.occupied_fast(bits, [end_xy[0], end_xy[1], z_lift]);
                    if lifted_occ == 0 {
                        return (z_lift, 0);
                    }
                    return (z_end, lifted_occ);
                }
                (z_end, 1)
            };
            let orig_front = ep.z_front;
            let orig_rear = ep.z_rear;
            if front_occ == 1 {
                let (zf, fo) = try_lift(front_pos, orig_front, ep.floor_rear, orig_rear, 1.0);
                ep.z_front = zf;
                front_occ = fo;
            }
            if front_occ == 0 && rear_occ == 1 {
                let (zr, ro) = try_lift(rear_pos, orig_rear, ep.floor_front, orig_front, -1.0);
                ep.z_rear = zr;
                rear_occ = ro;
            }
            occ = if front_occ != 0 { front_occ } else { rear_occ };
        }
        if occ != 0 {
            return (ep, occ);
        }
        // High-torso / small-clearance_below robots (e.g. Thunder V4: h=0.39, clearance_below=0.05)
        // have a leg-collision gap between max step height and torso bottom; check the shin layer
        // above max step height and verify hits against measured stairs vs solid curbs/boxes.
        let shin_ceiling = SURFACE_MAX_DZ_M + self.resolution + self.clearance_below;
        if self.check_obstacle
            && support_height_m.is_finite()
            && support_height_m > shin_ceiling + 1e-6
        {
            let ox = self.cylinder_offset * cy;
            let oy = self.cylinder_offset * sy;
            if let Some(ff) = ep.floor_front {
                let z_shin = ff + shin_ceiling;
                let fxy = [center[0] + ox, center[1] + oy];
                if z_shin < ep.z_front - 1e-6
                    && self.occupied_fast(bits, [fxy[0], fxy[1], z_shin]) == 1
                    && self.shin_voxel_blocked(bits, fxy, ff, ep.z_front, z_shin, support_height_m)
                {
                    return (ep, 1);
                }
            }
            if let Some(rf) = ep.floor_rear {
                let z_shin = rf + shin_ceiling;
                let rxy = [center[0] - ox, center[1] - oy];
                if z_shin < ep.z_rear - 1e-6
                    && self.occupied_fast(bits, [rxy[0], rxy[1], z_shin]) == 1
                    && self.shin_voxel_blocked(bits, rxy, rf, ep.z_rear, z_shin, support_height_m)
                {
                    return (ep, 1);
                }
            }
        }
        (ep, 0)
    }

    /// Twin-cylinder occupancy aligned to local measured terrain slope (or `pose_pitch` on sparse scans).
    /// Always checks terrain probes when `support_height_m > 0.05` and measured voxels exist so
    /// non-climbable curbs/overhangs cannot bypass flat-slice checks.
    pub fn surface_cylinder_occupancy_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> i32 {
        if !self.valid || !yaw.is_finite() || !pose_pitch.is_finite() || !finite_vec3(center) {
            return -1;
        }
        let (sy, cy) = yaw.sin_cos();
        let terrain_aware = support_height_m.is_finite()
            && support_height_m > 0.05
            && self.cylinder_offset > 1e-6;
        if !terrain_aware || bits.measured.is_empty() {
            let z_half = if pose_pitch.abs() > 0.08 {
                self.cylinder_offset * pose_pitch.sin()
            } else {
                0.0
            };
            return self.cylinder_occupancy_pitched(bits, center, yaw, cy, sy, z_half);
        }
        if !self.check_obstacle {
            return i32::from(!self.no_go_boxes.is_empty() && self.no_go_pose(center, yaw, 0.0));
        }
        let Some(ep) = self.surface_cylinder_z_endpoints(
            bits,
            center,
            cy,
            sy,
            pose_pitch,
            support_height_m,
        ) else {
            return 1;
        };
        self.evaluate_surface_endpoints(bits, center, yaw, cy, sy, ep, support_height_m)
            .1
    }

    pub fn prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> bool {
        self.prediction_intersects_pitched(
            start,
            start_yaw,
            [start[2], start[2]],
            end,
            end_yaw,
            [end[2], end[2]],
        )
    }

    pub fn prediction_intersects_pitched(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        start_z_rear_front: [f64; 2],
        end: [f64; 3],
        end_yaw: f64,
        end_z_rear_front: [f64; 2],
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        let age_fraction = self.prediction_fraction(0.0);
        let (s_from, c_from) = start_yaw.sin_cos();
        let (s_to, c_to) = end_yaw.sin_cos();
        let union_min_z = start_z_rear_front[0]
            .min(start_z_rear_front[1])
            .min(end_z_rear_front[0])
            .min(end_z_rear_front[1]);
        let union_max_z = start_z_rear_front[0]
            .max(start_z_rear_front[1])
            .max(end_z_rear_front[0])
            .max(end_z_rear_front[1]);
        for pred in &self.predictions {
            if union_max_z < pred.min_z || union_min_z > pred.max_z {
                continue;
            }
            let current = [
                pred.start_x + age_fraction * (pred.end_x - pred.start_x),
                pred.start_y + age_fraction * (pred.end_y - pred.start_y),
            ];
            let pred_end = [pred.end_x, pred.end_y];
            let r_sq = pred.radius * pred.radius;
            for (idx, sign) in [(0usize, -1.0_f64), (1usize, 1.0_f64)] {
                let cyl_min_z = start_z_rear_front[idx].min(end_z_rear_front[idx]);
                let cyl_max_z = start_z_rear_front[idx].max(end_z_rear_front[idx]);
                if cyl_max_z < pred.min_z || cyl_min_z > pred.max_z {
                    continue;
                }
                let from = [
                    start[0] + sign * self.cylinder_offset * c_from,
                    start[1] + sign * self.cylinder_offset * s_from,
                ];
                let to = [
                    end[0] + sign * self.cylinder_offset * c_to,
                    end[1] + sign * self.cylinder_offset * s_to,
                ];
                if segment_squared(from, to, current, pred_end) <= r_sq {
                    return true;
                }
            }
        }
        false
    }

    #[allow(clippy::too_many_arguments)]
    pub fn prediction_intersects_surface(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        let pitch_dz = if pose_pitch.is_finite() && pose_pitch.abs() > 0.08 {
            self.cylinder_offset * pose_pitch.sin()
        } else {
            0.0
        };
        let (ss, sc) = start_yaw.sin_cos();
        let (es, ec) = end_yaw.sin_cos();
        let s_rf = self
            .surface_cylinder_z_endpoints(bits, start, sc, ss, pose_pitch, support_height_m)
            .map_or([start[2] - pitch_dz, start[2] + pitch_dz], |ep| {
                [ep.z_rear, ep.z_front]
            });
        let e_rf = self
            .surface_cylinder_z_endpoints(bits, end, ec, es, pose_pitch, support_height_m)
            .map_or([end[2] - pitch_dz, end[2] + pitch_dz], |ep| {
                [ep.z_rear, ep.z_front]
            });
        self.prediction_intersects_pitched(start, start_yaw, s_rf, end, end_yaw, e_rf)
    }

    pub fn timed_prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
    ) -> bool {
        self.timed_prediction_intersects_pitched(
            start,
            start_yaw,
            [start[2], start[2]],
            end,
            end_yaw,
            [end[2], end[2]],
            start_ahead_s,
            end_ahead_s,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn timed_prediction_intersects_pitched(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        start_z_rear_front: [f64; 2],
        end: [f64; 3],
        end_yaw: f64,
        end_z_rear_front: [f64; 2],
        start_ahead_s: f64,
        end_ahead_s: f64,
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        let (s_from, c_from) = start_yaw.sin_cos();
        let (s_to, c_to) = end_yaw.sin_cos();
        let split = if self.prediction_horizon_s > 1e-9 {
            (self.prediction_horizon_s - self.prediction_age_s).clamp(start_ahead_s, end_ahead_s)
        } else {
            start_ahead_s
        };
        let times = [start_ahead_s, split, end_ahead_s];
        let union_min_z = start_z_rear_front[0]
            .min(start_z_rear_front[1])
            .min(end_z_rear_front[0])
            .min(end_z_rear_front[1]);
        let union_max_z = start_z_rear_front[0]
            .max(start_z_rear_front[1])
            .max(end_z_rear_front[0])
            .max(end_z_rear_front[1]);

        for pred in &self.predictions {
            if union_max_z < pred.min_z || union_min_z > pred.max_z {
                continue;
            }
            let r_sq = pred.radius * pred.radius;
            let center_at = |ahead: f64| -> [f64; 2] {
                let f = self.prediction_fraction(ahead);
                [
                    pred.start_x + f * (pred.end_x - pred.start_x),
                    pred.start_y + f * (pred.end_y - pred.start_y),
                ]
            };
            for (idx, sign) in [(0usize, -1.0_f64), (1usize, 1.0_f64)] {
                let cyl_min_z = start_z_rear_front[idx].min(end_z_rear_front[idx]);
                let cyl_max_z = start_z_rear_front[idx].max(end_z_rear_front[idx]);
                if cyl_max_z < pred.min_z || cyl_min_z > pred.max_z {
                    continue;
                }
                let from = [
                    start[0] + sign * self.cylinder_offset * c_from,
                    start[1] + sign * self.cylinder_offset * s_from,
                ];
                let to = [
                    end[0] + sign * self.cylinder_offset * c_to,
                    end[1] + sign * self.cylinder_offset * s_to,
                ];
                if end_ahead_s == start_ahead_s {
                    if point_segment_squared(center_at(start_ahead_s), from, to) <= r_sq {
                        return true;
                    }
                    continue;
                }
                let rel_at = |ahead: f64| -> [f64; 2] {
                    let f = if end_ahead_s > start_ahead_s {
                        (ahead - start_ahead_s) / (end_ahead_s - start_ahead_s)
                    } else {
                        0.0
                    };
                    let center = center_at(ahead);
                    [
                        from[0] + f * (to[0] - from[0]) - center[0],
                        from[1] + f * (to[1] - from[1]) - center[1],
                    ]
                };
                for i in 0..2 {
                    if point_segment_squared([0.0, 0.0], rel_at(times[i]), rel_at(times[i + 1]))
                        <= r_sq
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    pub fn measured_segment_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        if self.no_go_sweep(start, start_yaw, end, end_yaw) {
            return 1;
        }
        if !self.check_obstacle {
            return 0;
        }
        let start_grid = self.to_grid_point(start);
        let end_grid = self.to_grid_point(end);
        let (sf, cf) = (start_yaw + self.grid_from_planning_yaw).sin_cos();
        let (st, ct) = (end_yaw + self.grid_from_planning_yaw).sin_cos();
        let from_off = [self.cylinder_offset * cf, self.cylinder_offset * sf];
        let to_off = [self.cylinder_offset * ct, self.cylinder_offset * st];
        for sign in [1.0_f64, -1.0_f64] {
            let state = self.occupied_grid_segment(
                bits,
                [
                    start_grid[0] + sign * from_off[0],
                    start_grid[1] + sign * from_off[1],
                    start_grid[2],
                ],
                [
                    end_grid[0] + sign * to_off[0],
                    end_grid[1] + sign * to_off[1],
                    end_grid[2],
                ],
                false,
            );
            if state != 0 {
                return state;
            }
        }
        0
    }

    #[inline]
    pub fn inflated_occupancy(&self, bits: ScanBitmaps<'_>, center: [f64; 3], yaw: f64) -> i32 {
        if !self.valid {
            return -1;
        }
        if self.no_go_pose(center, yaw, 0.0) {
            return 1;
        }
        if !self.check_obstacle {
            return 0;
        }
        if self.timed_prediction_intersects(center, yaw, center, yaw, 0.0, 0.0) {
            return 1;
        }
        self.cylinder_occupancy(bits, center, yaw)
    }

    #[inline]
    pub fn segment_inflated_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        if !self.valid {
            return -1;
        }
        if self.check_obstacle
            && self.timed_prediction_intersects(start, start_yaw, end, end_yaw, 0.0, 0.0)
        {
            return 1;
        }
        self.measured_segment_occupancy(bits, start, start_yaw, end, end_yaw)
    }

    pub fn boundary_departure_free(
        &self,
        bits: ScanBitmaps<'_>,
        start_pos: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
    ) -> bool {
        if self.no_go_sweep(start_pos, start_yaw, end, start_yaw)
            || self.prediction_intersects(start_pos, start_yaw, end, start_yaw)
        {
            return false;
        }
        if !self.valid
            || !start_yaw.is_finite()
            || (start_pos[2] - end[2]).abs() > 1e-6
            || distance_2d(start_pos, end) > 0.5
            || self.inflated_occupancy(bits, end, start_yaw) != 0
        {
            return false;
        }
        let (sy, cy) = start_yaw.sin_cos();
        let to_grid = |p: [f64; 3], sign: f64| -> [f64; 3] {
            self.to_grid_point([
                p[0] + sign * self.cylinder_offset * cy,
                p[1] + sign * self.cylinder_offset * sy,
                p[2],
            ])
        };
        let dx = end[0] - start_pos[0];
        let dy = end[1] - start_pos[1];
        let along = cy * dx + sy * dy;
        let across = cy * dy - sy * dx;
        for sign in [-1.0_f64, 1.0_f64] {
            let from = to_grid(start_pos, sign);
            let state = self.occupied_grid_segment(bits, from, to_grid(end, sign), true);
            if state == 0 {
                continue;
            }
            // An inflated wall can cover several cells of the trailing cylinder.
            // Only a straight departure can prove that all new volume is clear.
            if state < 0
                || sign * along >= 0.0
                || across.abs() > CONTACT_EPSILON
                || self.occupied_grid_state(bits, from) != 1
            {
                return false;
            }
            let Some(mut strip) = self.turn_box else {
                return false;
            };
            let half = 0.5 * self.cylinder_radius;
            strip.center[0] = sign * (self.cylinder_offset + half);
            strip.center[1] = 0.0;
            strip.half_size[0] = half;
            strip.half_size[1] = self.cylinder_radius;
            if self.obb_pose_occupancy(bits, strip, start_pos, start_yaw, 0.0) != 1 {
                return false;
            }
            // The leading half of the cylinder swept through the entire translation.
            let reach = half + 0.5 * along.abs();
            strip.center[0] = sign * (self.cylinder_offset - reach);
            strip.half_size[0] = reach;
            if self.obb_pose_occupancy(bits, strip, start_pos, start_yaw, 0.0) != 0 {
                return false;
            }
        }
        if let Some(obb) = self.turn_box {
            if self.obb_pose_occupancy(bits, obb, end, start_yaw, 0.0) != 0 {
                return false;
            }
            // Only the leading faces enter new volume on a fixed-heading translation.
            // Sweeping the whole start box would forbid leaving an existing buffer overlap.
            for (i, delta) in [along, across].into_iter().enumerate() {
                if delta.abs() <= CONTACT_EPSILON {
                    continue;
                }
                let mut face = obb;
                face.center[i] += obb.half_size[i].copysign(delta);
                face.half_size[i] = 0.0;
                if self.obb_sweep_occupancy(bits, face, start_pos, start_yaw, end, start_yaw) != 0 {
                    return false;
                }
            }
        }
        true
    }

    pub fn boundary_departure_free_surface(
        &self,
        bits: ScanBitmaps<'_>,
        start_pos: [f64; 3],
        start_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        end: [f64; 3],
    ) -> bool {
        if !pitch.is_finite() {
            return false;
        }
        let terrain_aware = support_height_m.is_finite() && support_height_m > 0.05;
        if !terrain_aware && pitch.abs() <= 0.08 {
            return self.boundary_departure_free(bits, start_pos, start_yaw, end);
        }
        if self.no_go_sweep(start_pos, start_yaw, end, start_yaw) {
            return false;
        }
        let max_dz = (distance_2d(start_pos, end) * 0.90 + 0.26).max(0.30);
        if !self.valid
            || !start_yaw.is_finite()
            || !finite_vec3(start_pos)
            || !finite_vec3(end)
            || (start_pos[2] - end[2]).abs() > max_dz
            || distance_2d(start_pos, end) > 0.5
        {
            return false;
        }
        let (sy, cy) = start_yaw.sin_cos();
        let pitch_dz = if pitch.abs() > 0.08 {
            self.cylinder_offset * pitch.sin()
        } else {
            0.0
        };
        let (e_zf, e_zr) = if terrain_aware && self.cylinder_offset > 1e-6 && !bits.measured.is_empty()
        {
            if !self.check_obstacle {
                if !self.no_go_boxes.is_empty() && self.no_go_pose(end, start_yaw, 0.0) {
                    return false;
                }
                (end[2] + pitch_dz, end[2] - pitch_dz)
            } else {
                let Some(raw_end_ep) =
                    self.surface_cylinder_z_endpoints(bits, end, cy, sy, pitch, support_height_m)
                else {
                    return false;
                };
                let (end_ep, end_occ) = self.evaluate_surface_endpoints(
                    bits,
                    end,
                    start_yaw,
                    cy,
                    sy,
                    raw_end_ep,
                    support_height_m,
                );
                if end_occ != 0 {
                    return false;
                }
                (end_ep.z_front, end_ep.z_rear)
            }
        } else {
            if self.surface_cylinder_occupancy_pitched(bits, end, start_yaw, pitch, support_height_m)
                != 0
            {
                return false;
            }
            (end[2] + pitch_dz, end[2] - pitch_dz)
        };
        let (s_zf, s_zr) = self
            .surface_cylinder_z_endpoints(bits, start_pos, cy, sy, pitch, support_height_m)
            .map_or((start_pos[2] + pitch_dz, start_pos[2] - pitch_dz), |raw_ep| {
                let (lifted_ep, _) = self.evaluate_surface_endpoints(
                    bits,
                    start_pos,
                    start_yaw,
                    cy,
                    sy,
                    raw_ep,
                    support_height_m,
                );
                (lifted_ep.z_front, lifted_ep.z_rear)
            });
        if self.prediction_intersects_pitched(
            start_pos,
            start_yaw,
            [s_zr, s_zf],
            end,
            start_yaw,
            [e_zr, e_zf],
        ) {
            return false;
        }
        let ox = self.cylinder_offset * cy;
        let oy = self.cylinder_offset * sy;
        let segs = [
            (
                self.to_grid_point([start_pos[0] + ox, start_pos[1] + oy, s_zf]),
                self.to_grid_point([end[0] + ox, end[1] + oy, e_zf]),
            ),
            (
                self.to_grid_point([start_pos[0] - ox, start_pos[1] - oy, s_zr]),
                self.to_grid_point([end[0] - ox, end[1] - oy, e_zr]),
            ),
        ];
        for (a, b) in segs {
            if self.occupied_grid_segment(bits, a, b, true) != 0 {
                return false;
            }
        }
        true
    }

    pub fn inflate_occupancy_segment(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        if !self.valid {
            return -1;
        }
        let (dx, dy, dz) = (end[0] - start[0], end[1] - start[1], end[2] - start[2]);
        let norm = (dx * dx + dy * dy + dz * dz).sqrt();
        let steps = 1.max((norm / self.effective_resolution()).ceil() as i32);
        let turn = (end_yaw - start_yaw).sin().atan2((end_yaw - start_yaw).cos());
        let clear_departure = self.allow_boundary_departure
            && turn.abs() <= 1e-6
            && self.at_robot_position(start)
            && self.boundary_departure_free(bits, start, start_yaw, end);
        for i in 0..=steps {
            if i == 0 && clear_departure {
                continue;
            }
            let frac = (i as f64) / (steps as f64);
            let occ = self.cylinder_occupancy(
                bits,
                [start[0] + frac * dx, start[1] + frac * dy, start[2] + frac * dz],
                start_yaw + frac * turn,
            );
            if occ != 0 {
                return occ;
            }
        }
        0
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        self.braking_occupancy_impl(
            bits,
            body_pos,
            body_yaw,
            None,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn braking_occupancy_impl(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        braking_box: Option<ObbBox>,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        if !self.valid
            || !valid_braking_args(
                body_pos,
                body_yaw,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        {
            return -1;
        }
        let (body_sin, body_cos) = body_yaw.sin_cos();
        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let pose_at = |time: f64| {
            braking_arc_pose(body_pos, body_yaw, body_cos, body_sin, vx, vy, wz, time)
        };
        if let Some(obb) = braking_box {
            let radius = obb.sweep_radius();
            let point_speed = speed + radius * wz.abs();
            let mut start = 0.0;
            let mut span = effective_duration;
            loop {
                let half = 0.5 * span;
                let (x, y, heading) = pose_at(start + half);
                // In the midpoint frame bound translation, heading drift and corner travel.
                // A clear bound covers the entire interval. Refine only near obstacles.
                let pad = wz.abs() * half * (radius + speed * effective_duration);
                let mut hull = obb;
                hull.half_size[0] += vx.abs() * half + pad;
                hull.half_size[1] += vy.abs() * half + pad;
                let state = self.obb_pose_occupancy(bits, hull, [x, y, body_pos[2]], heading, 0.0);
                if state == 0 {
                    start += span;
                    if start >= effective_duration {
                        break;
                    }
                    span = (2.0 * span).min(effective_duration - start);
                } else if (wz == 0.0 && (vx == 0.0 || vy == 0.0))
                    || point_speed * span <= BOUNDARY_EPSILON
                    || self.obb_pose_occupancy(bits, obb, [x, y, body_pos[2]], heading, 0.0) != 0
                {
                    return state;
                } else {
                    span = half;
                }
            }
        }
        let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;
        let spacing = (0.5 * self.effective_resolution()).max(1e-3);
        let spatial_samples = (swept_length / spacing).max(wz.abs() * effective_duration / 0.05);
        // Only enforce 100 Hz temporal oversampling when timed dynamic predictions exist.
        let samples = 1.max(
            if self.predictions.is_empty() {
                spatial_samples
            } else {
                spatial_samples.max(duration / 0.01)
            }
            .ceil() as i32,
        );

        let mut prev_pos = body_pos;
        let mut prev_yaw = body_yaw;
        let mut prev_time = 0.0_f64;
        for i in 1..=samples {
            let elapsed = duration * (i as f64) / (samples as f64);
            let braking = 0.0_f64.max(elapsed - reaction_s);
            let time = if stop_time > 0.0 {
                elapsed - 0.5 * braking * braking / stop_time
            } else {
                elapsed
            };
            let (nx, ny, next_yaw) = pose_at(time);
            let next_pos = [nx, ny, body_pos[2]];
            if self.timed_prediction_intersects(
                prev_pos, prev_yaw, next_pos, next_yaw, prev_time, elapsed,
            ) {
                return 1;
            }
            let occupied =
                self.measured_segment_occupancy(bits, prev_pos, prev_yaw, next_pos, next_yaw);
            if occupied != 0 {
                return occupied;
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_time = elapsed;
        }
        0
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        bisect_braking_scale(|s| {
            self.braking_occupancy(
                bits,
                body_pos,
                body_yaw,
                vx * s,
                vy * s,
                wz * s,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        let (st, dn) = self.braking_occupancy_pitched_impl(
            bits,
            body_pos,
            body_yaw,
            pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
            false,
        );
        if st != 0 { st } else { dn }
    }

    /// Single-pass fused static + dynamic braking occupancy check returning `(static_occ, dyn_occ)`.
    /// Eliminates running the surface-probing braking sweep twice when separating static vs dynamic blocks.
    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy_pitched_split(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> (i32, i32) {
        self.braking_occupancy_pitched_impl(
            bits,
            body_pos,
            body_yaw,
            pitch,
            support_height_m,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn braking_occupancy_pitched_impl(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
        split_static_dyn: bool,
    ) -> (i32, i32) {
        if !self.valid
            || !pitch.is_finite()
            || !valid_braking_args(
                body_pos,
                body_yaw,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        {
            return (-1, 0);
        }
        let follow_z = support_height_m.is_finite() && support_height_m > 0.05;
        if !split_static_dyn && !follow_z && pitch.abs() <= 0.08 {
            let occ = self.braking_occupancy(
                bits,
                body_pos,
                body_yaw,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            );
            return (occ, 0);
        }

        let (body_sin, body_cos) = body_yaw.sin_cos();
        let surface_probing = follow_z
            && self.cylinder_offset > 1e-6
            && self.check_obstacle
            && !bits.measured.is_empty();
        let (start_z_rf, eff_support_h) = if surface_probing {
            let Some(ep) = self.surface_cylinder_z_endpoints(
                bits,
                body_pos,
                body_cos,
                body_sin,
                pitch,
                support_height_m,
            ) else {
                return (1, 0);
            };
            // Preserve crouched body height across all subsequent braking steps without
            // altering standing or stair-straddling height.
            let eff_h = match (ep.floor_front, ep.floor_rear) {
                (Some(ff), Some(rf)) => {
                    (0.5 * (ep.z_front + ep.z_rear) - 0.5 * (ff + rf)).clamp(0.15, support_height_m)
                }
                _ => support_height_m,
            };
            let (lifted_ep, start_occ) = self.evaluate_surface_endpoints(
                bits,
                body_pos,
                body_yaw,
                body_cos,
                body_sin,
                ep,
                eff_h,
            );
            if start_occ != 0 {
                return (start_occ, 0);
            }
            ([lifted_ep.z_rear, lifted_ep.z_front], eff_h)
        } else {
            let start_occ = self.surface_cylinder_occupancy_pitched(
                bits,
                body_pos,
                body_yaw,
                pitch,
                support_height_m,
            );
            if start_occ != 0 {
                return (start_occ, 0);
            }
            let z_half = if pitch.abs() > 0.08 {
                self.cylinder_offset * pitch.sin()
            } else {
                0.0
            };
            ([body_pos[2] - z_half, body_pos[2] + z_half], support_height_m)
        };

        let speed = vx.hypot(vy);
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;
        let res = self.effective_resolution();
        let sampling_spacing = (0.5 * res).max(1e-3);
        let check_dyn = !self.predictions.is_empty();
        let temporal_samples = if check_dyn { duration / 0.01 } else { 0.0 };
        let samples = 1.max(
            (swept_length / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.05)
                .max(temporal_samples)
                .ceil() as i32,
        );

        let voxel_key =
            |x: f64, y: f64, z: f64, cy: f64, sy: f64| -> (i64, i64, i64, i64, i64, i64) {
                let ox = self.cylinder_offset * cy;
                let oy = self.cylinder_offset * sy;
                let gc = self.to_grid_point([x, y, z]);
                let gf = self.to_grid_point([x + ox, y + oy, z]);
                let gr = self.to_grid_point([x - ox, y - oy, z]);
                (
                    self.axes[0].index(gc[0]),
                    self.axes[1].index(gc[1]),
                    self.axes[0].index(gf[0]),
                    self.axes[1].index(gf[1]),
                    self.axes[0].index(gr[0]),
                    self.axes[1].index(gr[1]),
                )
            };
        let can_dedup_voxel = surface_probing && self.cylinder_offset <= 0.22;
        let mut last_voxel_key = can_dedup_voxel
            .then(|| voxel_key(body_pos[0], body_pos[1], body_pos[2], body_cos, body_sin));
        let max_ring = ((0.10 / self.resolution).round() as i64).clamp(1, 2);
        let mut prev_pos = body_pos;
        let mut prev_yaw = body_yaw;
        let mut prev_z_rf = start_z_rf;
        let mut prev_time = 0.0_f64;
        let mut cum_xy = 0.0_f64;
        let mut dyn_hit = false;
        for i in 1..=samples {
            let elapsed = duration * (i as f64) / (samples as f64);
            let braking = 0.0_f64.max(elapsed - reaction_s);
            let time = if stop_time > 0.0 {
                elapsed - 0.5 * braking * braking / stop_time
            } else {
                elapsed
            };
            let (nx, ny, next_yaw) =
                braking_arc_pose(body_pos, body_yaw, body_cos, body_sin, vx, vy, wz, time);
            let step_xy = (nx - prev_pos[0]).hypot(ny - prev_pos[1]);
            cum_xy += step_xy;
            let (eff_n_sin, eff_n_cos) = next_yaw.sin_cos();
            let cur_key = can_dedup_voxel
                .then(|| voxel_key(nx, ny, prev_pos[2], eff_n_cos, eff_n_sin));
            let (next_pos, next_z_rf, occupied) = if cur_key.is_some() && cur_key == last_voxel_key
            {
                // Consecutive sub-voxel braking samples in identical center/front/rear cells
                // reuse verified static voxel clearance while still checking no-go & predictions.
                let ng_occ = if !self.no_go_boxes.is_empty()
                    && self.no_go_pose([nx, ny, prev_pos[2]], next_yaw, 0.0)
                {
                    1
                } else {
                    0
                };
                ([nx, ny, prev_pos[2]], prev_z_rf, ng_occ)
            } else {
                let nz = if follow_z && step_xy > 1e-6 && !bits.measured.is_empty() {
                    match self.probe_surface_z_ring(
                        bits,
                        nx,
                        ny,
                        prev_pos[2],
                        eff_support_h,
                        SURFACE_MAX_DZ_M,
                        max_ring,
                    ) {
                        SurfaceProbe::Blocked => return (1, i32::from(dyn_hit)),
                        SurfaceProbe::Clear(raw_nz) => {
                            let grade_bound = cum_xy * 0.90 + 0.26;
                            raw_nz.clamp(body_pos[2] - grade_bound, body_pos[2] + grade_bound)
                        }
                        SurfaceProbe::Missing => prev_pos[2],
                    }
                } else {
                    prev_pos[2]
                };
                let next_pos = [nx, ny, nz];
                let (next_z_rf, occupied) = if surface_probing {
                    let Some(ep) = self.surface_cylinder_z_endpoints_anchored(
                        bits,
                        next_pos,
                        eff_n_cos,
                        eff_n_sin,
                        pitch,
                        eff_support_h,
                        Some(nz),
                        max_ring,
                    ) else {
                        return (1, i32::from(dyn_hit));
                    };
                    let (lifted_ep, occ) = self.evaluate_surface_endpoints(
                        bits,
                        next_pos,
                        next_yaw,
                        eff_n_cos,
                        eff_n_sin,
                        ep,
                        eff_support_h,
                    );
                    ([lifted_ep.z_rear, lifted_ep.z_front], occ)
                } else {
                    let occ = self.surface_cylinder_occupancy_pitched(
                        bits,
                        next_pos,
                        next_yaw,
                        pitch,
                        eff_support_h,
                    );
                    let z_half = if pitch.abs() > 0.08 {
                        self.cylinder_offset * pitch.sin()
                    } else {
                        0.0
                    };
                    ([next_pos[2] - z_half, next_pos[2] + z_half], occ)
                };
                if occupied == 0 {
                    last_voxel_key = cur_key;
                }
                (next_pos, next_z_rf, occupied)
            };
            if check_dyn && !dyn_hit {
                if self.timed_prediction_intersects_pitched(
                    prev_pos,
                    prev_yaw,
                    prev_z_rf,
                    next_pos,
                    next_yaw,
                    next_z_rf,
                    prev_time,
                    elapsed,
                ) {
                    if !split_static_dyn {
                        return (0, 1);
                    }
                    dyn_hit = true;
                }
            }
            if occupied != 0 {
                return (occupied, i32::from(dyn_hit));
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_z_rf = next_z_rf;
            prev_time = elapsed;
        }
        (0, i32::from(dyn_hit))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale_pitched(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        pitch: f64,
        support_height_m: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        let follow_z = support_height_m.is_finite() && support_height_m > 0.05;
        if !follow_z && pitch.is_finite() && pitch.abs() <= 0.08 {
            return self.braking_scale(
                bits,
                body_pos,
                body_yaw,
                vx,
                vy,
                wz,
                reaction_s,
                linear_decel,
                yaw_decel,
            );
        }
        bisect_braking_scale(|s| {
            self.braking_occupancy_pitched(
                bits,
                body_pos,
                body_yaw,
                pitch,
                support_height_m,
                vx * s,
                vy * s,
                wz * s,
                reaction_s,
                linear_decel,
                yaw_decel,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set_bit(buf: &mut [u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) {
        let idx = (z * sy + y) * sx + x;
        buf[idx >> 3] |= 1u8 << (idx & 7);
    }

    #[allow(clippy::too_many_arguments)]
    fn stamp_voxel_inflated(
        inf: &mut [u8],
        meas: &mut [u8],
        dims: [usize; 3],
        res: f64,
        r_m: f64,
        dz_dn_m: f64,
        dz_up_m: f64,
        ix: isize,
        iy: isize,
        iz: isize,
    ) {
        let [sx, sy, sz] = dims;
        if ix >= 0
            && ix < sx as isize
            && iy >= 0
            && iy < sy as isize
            && iz >= 0
            && iz < sz as isize
        {
            set_bit(meas, sx, sy, ix as usize, iy as usize, iz as usize);
        }
        let r_cells = (r_m / res).ceil() as isize;
        let dz_dn = (dz_dn_m / res).ceil() as isize;
        let dz_up = (dz_up_m / res).ceil() as isize;
        for dx in -r_cells..=r_cells {
            for dy in -r_cells..=r_cells {
                if (dx as f64 * res).hypot(dy as f64 * res) > r_m + 1e-6 {
                    continue;
                }
                let (nx, ny) = (ix + dx, iy + dy);
                if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                    continue;
                }
                for dz in -dz_dn..=dz_up {
                    let nz = iz + dz;
                    if nz >= 0 && nz < sz as isize {
                        set_bit(inf, sx, sy, nx as usize, ny as usize, nz as usize);
                    }
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn stamp_pt_inflated(
        inf: &mut [u8],
        meas: &mut [u8],
        dims: [usize; 3],
        origin: [f64; 3],
        res: f64,
        r_m: f64,
        dz_dn_m: f64,
        dz_up_m: f64,
        p: [f64; 3],
    ) {
        let ix = ((p[0] - origin[0]) / res).floor() as isize;
        let iy = ((p[1] - origin[1]) / res).floor() as isize;
        let iz = ((p[2] - origin[2]) / res).floor() as isize;
        stamp_voxel_inflated(inf, meas, dims, res, r_m, dz_dn_m, dz_up_m, ix, iy, iz);
    }

    #[allow(clippy::too_many_arguments)]
    fn stamp_box_inflated(
        inf: &mut [u8],
        meas: &mut [u8],
        dims: [usize; 3],
        origin: [f64; 3],
        res: f64,
        r_m: f64,
        dz_dn_m: f64,
        dz_up_m: f64,
        xr: (f64, f64),
        yr: (f64, f64),
        zr: (f64, f64),
    ) {
        let ix0 = ((xr.0 - origin[0]) / res).floor().max(0.0) as isize;
        let ix1 = ((xr.1 - origin[0]) / res).floor().min(dims[0] as f64 - 1.0) as isize;
        let iy0 = ((yr.0 - origin[1]) / res).floor().max(0.0) as isize;
        let iy1 = ((yr.1 - origin[1]) / res).floor().min(dims[1] as f64 - 1.0) as isize;
        let iz0 = ((zr.0 - origin[2]) / res).floor().max(0.0) as isize;
        let iz1 = ((zr.1 - origin[2]) / res).floor().min(dims[2] as f64 - 1.0) as isize;
        for ix in ix0..=ix1 {
            for iy in iy0..=iy1 {
                for iz in iz0..=iz1 {
                    stamp_voxel_inflated(inf, meas, dims, res, r_m, dz_dn_m, dz_up_m, ix, iy, iz);
                }
            }
        }
    }

    fn make_cfg(sx: i32, sy: i32, sz: i32, res: f64) -> LtScanGridConfig {
        LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: res,
            cylinder_offset: 0.18,
            cylinder_radius: 0.40,
            clearance_below: 0.25,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.5],
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution: res,
            aabb_min: [-2.0, -2.0, 0.0],
            aabb_max: [
                -2.0 + (sx as f64) * res,
                -2.0 + (sy as f64) * res,
                (sz as f64) * res,
            ],
            grid_from_planning_translation: [0.0, 0.0, 0.0],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        }
    }

    fn make_test_grid(
        sx: i32,
        sy: i32,
        sz: i32,
        res: f64,
        no_go: &[LtScanNoGoBox],
        preds: &[LtScanPrediction],
    ) -> ScanGrid {
        let cfg = make_cfg(sx, sy, sz, res);
        ScanGrid::from_parts(&cfg, no_go.to_vec(), preds.to_vec())
    }

    // The cloud writer and DDA use floor(world / resolution), even on cell faces.
    #[test]
    fn cylinder_cell_faces() {
        let grid = make_test_grid(80, 80, 24, 0.05, &[], &[]);
        for center in [[0.27, 0.01, 0.35], [0.27, -1e-18, 0.325]] {
            let off = grid.cylinder_offset;
            let front = [center[0] + off, center[1], center[2]];
            let [x, y, z] = std::array::from_fn(|i| grid.axes[i].index(front[i]) as usize);
            for occupied in [true, false] {
                let mut inflated = vec![0; grid.cell_count.div_ceil(8)];
                let (iy, iz) = match (occupied, center[1] < 0.0) {
                    (true, _) => (y, z),
                    (false, true) => (y + 1, z),
                    (false, false) => (y, z + 1),
                };
                set_bit(&mut inflated, 80, 80, x, iy, iz);
                let bits = ScanBitmaps {
                    inflated: &inflated,
                    measured: &[],
                };
                let expected = i32::from(occupied);
                assert_eq!(grid.occupied_grid_state(bits, front), expected);
                assert_eq!(
                    grid.measured_segment_occupancy(bits, center, 0.0, center, 0.0),
                    expected
                );
                assert_eq!(grid.cylinder_occupancy(bits, center, 0.0), expected);
                let plane = grid.flat_occ_z_plane(bits, center[2]).unwrap();
                assert_eq!(plane, z * 80 * 80);
                assert_eq!(
                    grid.cylinder_occupancy_flat(&inflated, center[0], center[1], off, 0.0, plane),
                    expected
                );
            }
        }
    }

    // Twin-cylinder occupancy and DDA segment traversal.
    #[test]
    fn twin_cylinder() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        set_bit(&mut inf, sx, sy, 30, 20, 5);

        let grid = make_test_grid(40, 40, 20, 0.1, &[], &[]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.0, 0.55], 0.0), 0);
        assert_eq!(grid.cylinder_occupancy(bits, [0.87, 0.05, 0.55], 0.0), 1);
        assert_eq!(grid.cylinder_occupancy(bits, [10.0, 0.0, 0.55], 0.0), -1);
        assert_eq!(
            grid.segment_inflated_occupancy(bits, [0.2, 0.05, 0.55], 0.0, [1.4, 0.05, 0.55], 0.0),
            1
        );
    }

    // No-go regions, predictions, boundary departure, and braking scale.
    #[test]
    fn no_go_braking() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        set_bit(&mut inf, sx, sy, 21, 20, 5);
        set_bit(&mut inf, sx, sy, 30, 20, 5);

        let no_go = [LtScanNoGoBox {
            min: [-1.5, 1.0, 0.0],
            max: [1.5, 1.8, 1.2],
        }];
        let preds = [LtScanPrediction {
            start_x: 0.5,
            start_y: -1.2,
            end_x: 0.5,
            end_y: 0.2,
            radius: 0.55,
            min_z: 0.1,
            max_z: 1.0,
        }];
        let grid = make_test_grid(40, 40, 20, 0.1, &no_go, &preds);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };

        assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.8, 0.55], 0.0), 1);
        assert!(grid.timed_prediction_intersects(
            [0.0, -0.2, 0.55],
            0.0,
            [1.0, -0.2, 0.55],
            0.0,
            0.0,
            1.0
        ));
        assert!(!grid.boundary_departure_free(
            bits,
            [0.0, 0.05, 0.55],
            std::f64::consts::PI,
            [-0.35, 0.05, 0.55]
        ));

        let grid_static = make_test_grid(40, 40, 20, 0.1, &[], &[]);
        assert!(grid_static.boundary_departure_free(
            bits,
            [0.0, 0.05, 0.55],
            std::f64::consts::PI,
            [-0.35, 0.05, 0.55]
        ));

        let scale = grid_static.braking_scale(
            bits,
            [0.4, 0.05, 0.55],
            0.0,
            2.0,
            0.0,
            0.0,
            0.05,
            2.0,
            2.0,
        );
        assert!(scale > 0.0 && scale < 1.0);
    }

    // Gentle ramp columns follow the measured slope floor, while wall columns stay anchored.
    #[test]
    fn follow_surface_z_ramp_vs_wall() {
        let (sx, sy, sz, res) = (40usize, 40usize, 30usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        set_bit(&mut meas, sx, sy, 36, 20, 2);
        set_bit(&mut meas, sx, sy, 38, 20, 3);
        set_bit(&mut meas, sx, sy, 39, 20, 4);
        set_bit(&mut meas, sx, sy, 39, 21, 4);
        for z in 9..=14 {
            set_bit(&mut meas, sx, sy, 39, 21, z);
        }
        let grid = make_test_grid(40, 40, 30, res, &[], &[]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let support_h = 0.40;
        let ref_z = 0.525;
        let ramp_z = grid.follow_surface_z(bits, -0.025, -0.975, ref_z, support_h, 0.15);
        assert!((ramp_z - 0.625).abs() < 1e-6);
        let wall_z = grid.follow_surface_z(bits, -0.025, -0.925, ref_z, support_h, 0.15);
        assert!((wall_z - ref_z).abs() < 1e-6);
    }

    // Zero prediction_horizon_s must not yield 0/0 = NaN.
    #[test]
    fn prediction_horizon_zero_no_nan() {
        let mut cfg = make_cfg(40, 40, 20, 0.1);
        cfg.prediction_age_s = 0.0;
        cfg.prediction_horizon_s = 0.0;
        let pred = LtScanPrediction {
            start_x: 0.25,
            start_y: 0.0,
            end_x: 0.25,
            end_y: 0.0,
            radius: 0.30,
            min_z: 0.1,
            max_z: 1.0,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![pred]);
        assert!(grid.prediction_intersects([0.0, 0.0, 0.5], 0.0, [0.4, 0.0, 0.5], 0.0));
        assert!(grid.timed_prediction_intersects(
            [0.0, 0.0, 0.5],
            0.0,
            [0.4, 0.0, 0.5],
            0.0,
            0.0,
            0.5
        ));
    }

    // Pitched braking follows rising stair treads without false collision yet stops for walls.
    #[test]
    fn braking_pitched_follows_stairs() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let slope = 0.50_f64;
        let pitch = slope.atan();
        for ix in 20..76 {
            let x = -2.0 + (ix as f64 + 0.5) * res;
            let z_floor = (0.20 + slope * (x + 0.50)).max(0.05);
            let iz_floor = (z_floor / res).floor() as usize;
            let iz_inf_top = ((z_floor + 0.20) / res).floor() as usize;
            for iy in 12..28 {
                if iz_floor < sz {
                    set_bit(&mut meas, sx, sy, ix, iy, iz_floor);
                }
                for iz in 0..=iz_inf_top.min(sz - 1) {
                    set_bit(&mut inf, sx, sy, ix, iy, iz);
                }
            }
        }
        let grid = make_test_grid(sx as i32, sy as i32, sz as i32, res, &[], &[]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let view = grid.view(bits);
        let pos = [0.0, -1.0, 0.83];
        assert_eq!(view.braking_occupancy(pos, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0), 1);
        assert_eq!(
            view.braking_occupancy_pitched(pos, 0.0, pitch, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        // Strictly flat fast-path when support_height_m == 0.0 matches braking_scale identically.
        assert_eq!(
            view.braking_scale_pitched(pos, 0.0, 0.02, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            view.braking_scale(pos, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0)
        );
        // With support_height_m > 0.05, local terrain alignment climbs even at pitch = 0.0.
        assert_eq!(
            view.braking_occupancy_pitched(pos, 0.0, 0.0, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        assert_eq!(
            view.braking_scale_pitched(pos, 0.0, 0.0, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            1.0
        );
        let wall_ix = ((0.35 - (-2.0)) / res) as usize;
        for iy in 14..26 {
            for iz in 10..34 {
                set_bit(&mut meas, sx, sy, wall_ix, iy, iz);
                set_bit(&mut inf, sx, sy, wall_ix, iy, iz);
            }
        }
        let view_wall = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_eq!(
            view_wall.braking_occupancy_pitched(pos, 0.0, pitch, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            1
        );
    }

    // The front cylinder is two inflated cells inside the buffer. The physical
    // wall is in front, and any new contact in the retreat corridor must veto it.
    #[test]
    fn deep_margin_departure() {
        let mut cfg = make_cfg(80, 80, 24, 0.05);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        let grid = ScanGrid::from_parts(&cfg, vec![], vec![]).with_turn_box(Some([0.43, 0.205]));
        let mut inflated = vec![0u8; (80usize * 80 * 24).div_ceil(8)];
        let mut measured = inflated.clone();
        for x in 42..=47 {
            set_bit(&mut inflated, 80, 80, x, 40, 10);
        }
        let from = [0.0, 0.0, 0.525];
        let to = [-0.20, 0.0, 0.525];
        let can_reverse = |measured: &[u8]| {
            grid.view(ScanBitmaps { inflated: &inflated, measured })
                .boundary_departure_free(from, 0.0, to)
        };
        assert!(!can_reverse(&measured));
        set_bit(&mut measured, 80, 80, 47, 40, 10);
        assert!(can_reverse(&measured));
        set_bit(&mut measured, 80, 80, 29, 43, 10);
        assert!(!can_reverse(&measured));
    }

    // The bumper sweeps a post outside the inflated cylinders' path.
    #[test]
    fn bumper_braking() {
        let mut cfg = make_cfg(80, 80, 24, 0.05);
        cfg.cylinder_radius = 0.31;
        cfg.cylinder_offset = 0.17;
        let grid = ScanGrid::from_parts(&cfg, vec![], vec![]).with_turn_box(Some([0.55, 0.35]));
        let pos = [0.0, 0.0, 0.5];
        let inflated = vec![0u8; (80usize * 80 * 24).div_ceil(8)];
        let mut measured = inflated.clone();
        set_bit(&mut measured, 80, 80, 52, 46, 10);
        let view = grid.view(ScanBitmaps { inflated: &inflated, measured: &measured });
        assert!(view.turn_clear(pos, 0.0, 0.0));
        let check = |p, vx| {
            view.direct_braking_occupancy(p, 0.0, 0.0, 0.39, vx, 0.0, 0.0, 0.35, 4.0, 4.0)
        };
        let scale = bisect_braking_scale(|s| check(pos, 0.5 * s));
        assert!(scale > 0.0 && scale < 1.0, "bumper scale={scale}");
        assert_eq!(check(pos, -0.5), 0);
        assert!(!view.boundary_departure_free(pos, 0.0, [0.2, 0.0, 0.5]));

        // A buffered initial overlap must allow moving away, never deeper into the post.
        let near = [0.06, 0.0, 0.5];
        assert_eq!(bisect_braking_scale(|s| check(near, 0.5 * s)), 0.0);
        assert!(view.boundary_departure_free(near, 0.0, [-0.14, 0.0, 0.5]));
        assert!(!view.boundary_departure_free(near, 0.0, [0.26, -0.2, 0.5]));
        assert!(!view.boundary_departure_free(near, 0.0, [0.26, 0.0, 0.5]));
    }

    // Both endpoint boxes are clear; only intermediate yaw sweeps the pillar.
    #[test]
    fn turn_box_sweep() {
        let (sx, sy, sz) = (81usize, 80usize, 24usize);
        let mut measured = vec![0u8; (sx * sy * sz).div_ceil(8)];
        let inflated = measured.clone();
        let pos = [0.0, 0.0, 0.5];
        let end = std::f64::consts::FRAC_PI_2;
        let far = LtScanPrediction {
            start_x: 1.6,
            start_y: 1.4,
            end_x: 1.6,
            end_y: 1.5,
            radius: 0.5,
            min_z: 0.0,
            max_z: 1.8,
        };
        let grid = make_test_grid(81, 80, 24, 0.05, &[], &[far]).with_turn_box(Some([0.55, 0.35]));
        let empty = grid.view(ScanBitmaps {
            inflated: &inflated,
            measured: &inflated,
        });
        assert!(empty.turn_clear_horizon(pos, 0.0, end, 1.0));
        assert!(!empty.turn_clear([1.65, 0.0, 0.5], 0.0, end));
        set_bit(&mut measured, sx, sy, 48, 48, 10);
        let v = grid.view(ScanBitmaps {
            inflated: &inflated,
            measured: &measured,
        });
        assert!(v.turn_clear(pos, 0.0, 0.0));
        assert!(v.turn_clear(pos, end, end));
        assert!(!v.turn_clear(pos, 0.0, end));
        assert!(!v.turn_clear_horizon(pos, 0.0, end, 1.0));
        // Both endpoint headings miss the post. The braking arc crosses it.
        let turn = |wz, delay| {
            v.direct_braking_occupancy(pos, 0.0, 0.0, 0.39, 0.0, 0.0, wz, delay, 4.0, 2.0)
        };
        assert_eq!(turn(1.0, end - 0.25), 1);
        assert_eq!(turn(0.1, 0.10), 0);
    }

    // Offset OBB and sub-voxel hit-bounds refinement on turn sweeps.
    #[test]
    fn offset_obb_and_hit_bounds() {
        let (sx, sy, sz) = (80usize, 80usize, 24usize);
        let mut measured = vec![0u8; (sx * sy * sz).div_ceil(8)];
        let inflated = measured.clone();
        // Voxel (48, 44, 10) -> [0.40..0.45, 0.20..0.25, 0.50..0.55].
        set_bit(&mut measured, sx, sy, 48, 44, 10);
        let obb = ObbBox {
            center: [0.18, 0.0, 0.0],
            half_size: [0.36, 0.10, 0.10],
        };
        let grid = make_test_grid(80, 80, 24, 0.05, &[], &[]).with_obb_box(Some(obb));
        assert!(grid.has_offset_obb());
        let bits = ScanBitmaps {
            inflated: &inflated,
            measured: &measured,
        };
        let view = grid.view(bits);
        assert!(!view.has_turn_box());
        assert!(view.turn_clear([0.0, 0.0, 0.52], 0.0, 0.0));
        assert!(!view.turn_clear([0.0, 0.0, 0.52], 0.0, 0.25));

        // Hit tucked at the far corner (0.445, 0.245) clears an OBB that only clips (0.41, 0.21).
        let tight = LtNavAabb {
            center: LtNavVec3 { x: 0.445, y: 0.245, z: 0.525 },
            half_size: LtNavVec3 { x: 0.003, y: 0.003, z: 0.005 },
        };
        let terrain = Arc::new(NavTerrain::from_hit_bounds(&[tight], 0.05).unwrap());
        let sym = make_test_grid(80, 80, 24, 0.05, &[], &[])
            .with_turn_box(Some([0.415, 0.215]))
            .with_hit_bounds(terrain);
        assert!(sym.view(bits).turn_clear([0.0, 0.0, 0.52], 0.0, 0.0));
    }

    // Diagonal escape clears cylinders while bumper clips a post.
    #[test]
    fn escape_corner_sweep() {
        let (sx, sy, sz) = (80usize, 80usize, 24usize);
        let mut measured = vec![0u8; (sx * sy * sz).div_ceil(8)];
        let inflated = measured.clone();
        set_bit(&mut measured, sx, sy, 51, 49, 10);
        let bits = ScanBitmaps {
            inflated: &inflated,
            measured: &measured,
        };
        let mut cfg = make_cfg(80, 80, 24, 0.05);
        cfg.cylinder_radius = 0.31;
        cfg.cylinder_offset = 0.17;
        let grid = ScanGrid::from_parts(&cfg, vec![], vec![]);
        let pos = [0.0, 0.0, 0.50];
        let toward = [0.10, 0.15, 0.50];
        assert!(grid.view(bits).escape_clear_supported(pos, 0.0, toward, 0.39));
        let boxed = grid.with_turn_box(Some([0.55, 0.35]));
        let view = boxed.view(bits);
        assert!(!view.escape_clear_supported(pos, 0.0, toward, 0.39));
        assert!(view.escape_clear_supported(pos, 0.0, [-0.10, -0.15, 0.50], 0.39));
    }

    // Ground support vetoes unobserved ledge escapes, and turn_clear_horizon detects closing actors.
    #[test]
    fn ground_support_and_turn_horizon() {
        let (sx, sy, sz, res) = (60usize, 60usize, 20usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let x_cliff = ((-0.20 - (-2.0)) / res) as usize;
        for ix in x_cliff..sx {
            for iy in 0..sy {
                set_bit(&mut meas, sx, sy, ix, iy, 2);
            }
        }
        let grid = make_test_grid(sx as i32, sy as i32, sz as i32, res, &[], &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let pos = [0.0, -0.5, 0.50];
        assert!(view.has_ground_support(pos, 0.38));
        assert!(view.escape_clear_supported(pos, 0.0, [0.40, -0.5, 0.50], 0.38));
        assert!(!view.escape_clear_supported(pos, 0.0, [-0.50, -0.5, 0.50], 0.38));

        let empty_meas = vec![0u8; bytes];
        let syn_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &empty_meas,
        });
        assert!(!syn_view.has_ground_support(pos, 0.38));
        assert!(syn_view.escape_clear_supported(pos, 0.0, [-0.50, -0.5, 0.50], 0.38));

        let closing = [LtScanPrediction {
            start_x: 0.0,
            start_y: 1.10,
            end_x: 0.0,
            end_y: 0.0,
            radius: 0.30,
            min_z: 0.1,
            max_z: 1.0,
        }];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.prediction_horizon_s = 1.2;
        let dyn_grid = ScanGrid::from_parts(&cfg, Vec::new(), closing.to_vec());
        let dyn_view = dyn_grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &empty_meas,
        });
        assert!(dyn_view.turn_clear([0.0, 0.0, 0.5], 0.0, 1.0));
        assert!(!dyn_view.turn_clear_horizon([0.0, 0.0, 0.5], 0.0, 1.0, 1.2));
        let boxed = dyn_grid.with_turn_box(Some([0.55, 0.35]));
        let view = boxed.view(ScanBitmaps {
            inflated: &inf,
            measured: &empty_meas,
        });
        assert!(!view.turn_clear_horizon([0.0, 0.0, 0.5], 0.0, 1.0, 1.2));
    }

    // blocked_reference_span projects onto active polyline segment and ignores dynamic predictions.
    #[test]
    fn blocked_span_projection_and_static_only() {
        let (sx, sy, sz, res) = (80usize, 40usize, 20usize, 0.1);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        set_bit(&mut inf, sx, sy, 10, 20, 5);
        set_bit(&mut inf, sx, sy, 50, 20, 5);

        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.0, -2.0, 0.0];
        cfg.aabb_max = [6.0, 2.0, 2.0];
        let ped = [LtScanPrediction {
            start_x: 1.5,
            start_y: 0.05,
            end_x: 1.5,
            end_y: 0.05,
            radius: 0.45,
            min_z: 0.1,
            max_z: 1.0,
        }];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), ped.to_vec());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let route = [-1.5, 0.05, 0.55, 4.0, 0.05, 0.55];
        let span = view
            .blocked_reference_span([2.0, 0.05, 0.55], &route, 0.1)
            .expect("must detect static blockage on final leg");
        assert!((span.0[0] - 3.0).abs() <= 0.35);

        inf.fill(0);
        set_bit(&mut inf, sx, sy, 10, 20, 5);
        let view_dyn_only = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(view_dyn_only
            .blocked_reference_span([0.5, 0.05, 0.55], &route, 0.1)
            .is_none());
    }

    #[test]
    fn full_body_catches_s2_rear_wheel_box_collision() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-0.5, -1.5, 0.0];
        cfg.aabb_max = [3.5, 1.5, 2.0];
        cfg.cylinder_offset = 0.17;
        cfg.cylinder_radius = 0.31;
        cfg.clearance_below = 0.05;
        cfg.clearance_above = 0.35;

        let ix = ((1.60 - cfg.aabb_min[0]) / res) as usize;
        for iy in 26..=34 {
            for iz in 14..=19 {
                set_bit(&mut meas, sx, sy, ix, iy, iz);
                set_bit(&mut obs, sx, sy, ix, iy, iz);
            }
        }
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let pitch = 23.0_f64.to_radians();
        let legacy = view.cylinder_occupancy_pitched(
            [1.95, 0.0, 1.25],
            0.0,
            1.0,
            0.0,
            cfg.cylinder_offset * pitch.sin(),
        );
        assert_eq!(legacy, 0, "legacy floating rear cylinder misses box top at 0.98 m");
        assert_eq!(
            view.full_body_occupancy_3d([1.95, 0.0, 1.25], 0.0, pitch, 0.0),
            1,
            "full 3D lower-body OBB must catch rear-wheel collision with box at 0.98 m"
        );
    }

    #[test]
    fn full_body_clears_24x28_stairs_and_blocks_box() {
        let (sx, sy, sz, res) = (90usize, 60usize, 50usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-0.5, -1.5, 0.0];
        cfg.aabb_max = [4.0, 1.5, 2.5];

        for ix in 0..sx {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let step_z = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
            };
            let iz_top = (step_z / res).round().clamp(0.0, (sz - 1) as f64) as usize;
            for iy in 6..54 {
                set_bit(&mut meas, sx, sy, ix, iy, iz_top);
                set_bit(&mut sup, sx, sy, ix, iy, iz_top);
            }
        }
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let SupportQuery::Supported(sp) =
            view.query_4wheel_support_pitched([1.49, 0.0], 0.0, 1.04, 0.0)
        else {
            panic!("24x28 stairs must provide valid 4-wheel support pose");
        };
        assert!(sp.pitch > 0.50, "expected steep stair pitch > 0.50, got {}", sp.pitch);
        assert_eq!(
            view.full_body_occupancy_3d([1.49, 0.0, sp.base_z], 0.0, sp.pitch, sp.roll),
            0,
            "clean 24x28 stairs must clear full-body 3D occupancy"
        );

        // Real obstacle ahead on stair tread inside the robot's front envelope must block.
        let box_ix = ((1.92 - cfg.aabb_min[0]) / res) as usize;
        let box_iz = (1.15 / res) as usize;
        for iy in 26..=34 {
            set_bit(&mut meas, sx, sy, box_ix, iy, box_iz);
            set_bit(&mut obs, sx, sy, box_ix, iy, box_iz);
        }
        let view2 = grid.view(ScanBitmaps { inflated: &inf, measured: &meas }).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view2.full_body_occupancy_3d([1.49, 0.0, sp.base_z], 0.0, sp.pitch, sp.roll),
            1,
            "obstacle ahead on stair tread must trigger full-body collision"
        );
    }

    #[test]
    fn full_body_braking_catches_rear_corner_yaw_sweep() {
        let (sx, sy, sz, res) = (60usize, 60usize, 24usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.5, -1.5, -0.10];
        cfg.aabb_max = [1.5, 1.5, 1.10];

        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup, sx, sy, ix, iy, 2);
                set_bit(&mut meas, sx, sy, ix, iy, 2);
            }
        }
        let px = ((-0.42 - cfg.aabb_min[0]) / res) as usize;
        let py = ((-0.37 - cfg.aabb_min[1]) / res) as usize;
        for iz in 4..12 {
            set_bit(&mut meas, sx, sy, px, py, iz);
            set_bit(&mut obs, sx, sy, px, py, iz);
        }
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(view.full_body_occupancy_3d([0.0, 0.0, 0.462], 0.0, 0.0, 0.0), 0);
        assert_eq!(
            view.braking_occupancy_full_body([0.0, 0.0, 0.462], 0.0, 0.0, 0.437, 0.0, 0.0, 1.2, 0.15, 1.5, 1.5),
            1,
            "yaw sweep must catch rear-corner obstacle collision"
        );
    }

    #[test]
    fn four_wheel_support_rejects_stair_side_dropoff() {
        let (sx, sy, sz, res) = (60usize, 60usize, 30usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.5, -1.5, -0.50];
        cfg.aabb_max = [1.5, 1.5, 1.00];

        let floor_iz = ((0.0 - cfg.aabb_min[2]) / res) as usize;
        let y_edge = ((0.0 - cfg.aabb_min[1]) / res) as usize;
        for ix in 0..sx {
            for iy in y_edge..sy {
                set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
            }
            for iy in 0..y_edge {
                for iz in 2..=4 {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(
            !matches!(
                view.query_4wheel_support_pitched([0.5, 0.05], 0.0, 0.46, 0.0),
                SupportQuery::Supported(_)
            ),
            "right wheels over confirmed air drop-off must reject support"
        );

        kf.fill(0);
        let drop_iz = 1usize;
        for ix in 0..sx {
            for iy in 0..y_edge {
                set_bit(&mut sup, sx, sy, ix, iy, drop_iz);
            }
        }
        let view_lat = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(
            !matches!(
                view_lat.query_4wheel_support_pitched([0.5, 0.0], 0.0, 0.46, 0.0),
                SupportQuery::Supported(_)
            ),
            "excessive lateral wheel height step must reject support"
        );
    }

    #[test]
    fn four_wheel_support_preserves_pitch_on_occluded_front_tread() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, 0.0];
        cfg.aabb_max = [3.0, 1.0, 2.0];
        cfg.robot_pos = [0.5, 0.0, 0.95];

        let rear_iz = (0.32 / res).floor() as usize;
        for ix in 16..=26 {
            for iy in 8..32 {
                set_bit(&mut sup, sx, sy, ix, iy, rear_iz);
            }
        }
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);

        // Without observed front support (only 2 rear wheels), strict 4-wheel support returns
        // Unobserved rather than fabricating support; planners/braking extrapolate along pitch.
        let ref_pitch = 0.45;
        assert_eq!(
            view.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.95, ref_pitch),
            SupportQuery::Unobserved,
            "2-wheel rear-only support with missing front treads must return Unobserved"
        );

        let f_ix0 = grid.axes[0].index(0.80) as usize;
        let f_ix1 = grid.axes[0].index(0.95) as usize;
        let f_iy_l = grid.axes[1].index(0.22) as usize;
        let f_iy_r = grid.axes[1].index(-0.22) as usize;
        for ix in f_ix0..=f_ix1 {
            for &iy in &[f_iy_l, f_iy_r] {
                for iz in 2..=6 {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        let view_kf = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_kf.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.95, ref_pitch),
            SupportQuery::Blocked,
            "confirmed air beneath front wheels must return Blocked"
        );
        assert_eq!(
            view_kf.query_4wheel_support_pitched([2.0, 0.0], 0.0, 0.95, ref_pitch),
            SupportQuery::Unobserved,
            "far unobserved terrain without known_free drop-off must return Unobserved"
        );
    }

    #[test]
    fn four_wheel_support_allows_straddled_24cm_stair_riser() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, 0.0];
        cfg.aabb_max = [3.0, 1.0, 2.0];
        cfg.robot_pos = [0.5, 0.0, 1.037];

        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(profile);

        let fx0 = grid.axes[0].index(0.80) as usize;
        let fx1 = grid.axes[0].index(0.95) as usize;
        let rx0 = grid.axes[0].index(0.05) as usize;
        let rx1 = grid.axes[0].index(0.20) as usize;
        let ly = grid.axes[1].index(0.22) as usize;
        let ry = grid.axes[1].index(-0.22) as usize;
        for fx in fx0..=fx1 {
            set_bit(&mut sup, sx, sy, fx, ly, grid.axes[2].index(0.96) as usize);
            set_bit(&mut sup, sx, sy, fx, ry, grid.axes[2].index(0.72) as usize);
        }
        for rx in rx0..=rx1 {
            set_bit(&mut sup, sx, sy, rx, ly, grid.axes[2].index(0.48) as usize);
            set_bit(&mut sup, sx, sy, rx, ry, grid.axes[2].index(0.24) as usize);
        }

        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        match view.query_4wheel_support_pitched([0.50, 0.0], 0.0, 1.037, 0.54) {
            SupportQuery::Supported(sp) => {
                assert_eq!(sp.wheels_observed, 4, "expected all 4 straddled wheels observed");
                assert!(
                    sp.roll.abs() > 0.48 && sp.roll.abs() < 0.64,
                    "expected straddled 24 cm stair roll around 29 deg, got {}",
                    sp.roll
                );
            }
            other => panic!("straddled 24 cm stair riser must be Supported, got {other:?}"),
        }

        sup.fill(0);
        for fx in fx0..=fx1 {
            set_bit(&mut sup, sx, sy, fx, ly, grid.axes[2].index(0.42) as usize);
            set_bit(&mut sup, sx, sy, fx, ry, grid.axes[2].index(0.02) as usize);
        }
        for rx in rx0..=rx1 {
            set_bit(&mut sup, sx, sy, rx, ly, grid.axes[2].index(0.42) as usize);
            set_bit(&mut sup, sx, sy, rx, ry, grid.axes[2].index(0.02) as usize);
        }
        let view_cliff = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_cliff.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.65, 0.0),
            SupportQuery::Blocked,
            "40 cm lateral drop-off must still return Blocked"
        );
    }

    #[test]
    fn four_wheel_support_climbs_24x28_risers() {
        let (sx, sy, sz, res) = (90usize, 60usize, 60usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-0.5, -1.5, -0.20];
        cfg.aabb_max = [4.0, 1.5, 2.80];

        for ix in 0..sx {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let step_z = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
            };
            let iz_top = ((step_z + 0.03 - cfg.aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            for iy in 6..54 {
                set_bit(&mut sup, sx, sy, ix, iy, iz_top);
            }
        }
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let ref_pitch = 34.0_f64.to_radians();
        for k in 0..=16 {
            let x = 1.96 + 0.02 * (k as f64);
            let ref_base_z = (x - 0.80) * (0.24 / 0.28) + profile.support_height_m + 0.03;
            match view.query_4wheel_support_pitched([x, 0.0], 0.0, ref_base_z, ref_pitch) {
                SupportQuery::Supported(sp) => {
                    assert_eq!(sp.wheels_observed, 4, "expected 4 wheels on 24x28 stair at x={x:.2}");
                    assert!(sp.pitch > 0.45 && sp.pitch <= 0.92, "unexpected pitch {} at x={x:.2}", sp.pitch);
                }
                other => panic!("24x28 stair stride at x={x:.2} must remain Supported, got {other:?}"),
            }
        }

        let drop_ix0 = grid.axes[0].index(2.20) as usize;
        let drop_ix1 = grid.axes[0].index(2.75) as usize;
        let air_iz0 = grid.axes[2].index(0.40) as usize;
        let air_iz1 = grid.axes[2].index(0.85) as usize;
        for ix in drop_ix0..=drop_ix1 {
            for iy in 6..54 {
                for iz in 0..sz {
                    let lin = (iz * sy + iy) * sx + ix;
                    sup[lin >> 3] &= !(1u8 << (lin & 7));
                }
                for iz in air_iz0..=air_iz1 {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        let view_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let base_z = (2.04 - 0.80) * (0.24 / 0.28) + profile.support_height_m + 0.03;
        assert_eq!(
            view_drop.query_4wheel_support_pitched([2.04, 0.0], 0.0, base_z, ref_pitch),
            SupportQuery::Blocked,
            "sheer 0.90 m drop-off beneath front wheels must return Blocked"
        );
    }

    // Oblique stair entry with 3 observed wheels or 1 elevated front wheel stays supported while full-side cliffs block.
    #[test]
    fn support_3wheel_oblique_stair_entry() {
        let (sx, sy, sz, res) = (60usize, 40usize, 36usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, -0.60];
        cfg.aabb_max = [2.0, 1.0, 1.20];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        let paint = |buf: &mut [u8], cx: f64, cy: f64, cz: f64| {
            let ix0 = grid.axes[0].index(cx - 0.05) as usize;
            let ix1 = grid.axes[0].index(cx + 0.05) as usize;
            let iy0 = grid.axes[1].index(cy - 0.05) as usize;
            let iy1 = grid.axes[1].index(cy + 0.05) as usize;
            let iz = grid.axes[2].index(cz) as usize;
            for ix in ix0..=ix1 {
                for iy in iy0..=iy1 {
                    set_bit(buf, sx, sy, ix, iy, iz);
                }
            }
        };

        let mut sup1 = vec![0u8; bytes];
        paint(&mut sup1, 0.90, 0.22, 0.025);
        paint(&mut sup1, 0.90, -0.22, 0.425);
        paint(&mut sup1, 0.10, -0.22, 0.025);
        let view1 = grid.view(bits).with_surface_layers(&sup1, &obs, &kf);
        assert_eq!(
            view1.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.46, 0.0),
            SupportQuery::Unobserved,
            "3-wheel pose with void under 4th leg must not invent phantom 4th-leg support"
        );

        let mut sup2 = vec![0u8; bytes];
        paint(&mut sup2, 0.90, 0.22, 0.025);
        paint(&mut sup2, 0.90, -0.22, 0.475);
        paint(&mut sup2, 0.10, 0.22, 0.025);
        paint(&mut sup2, 0.10, -0.22, 0.025);
        let view2 = grid.view(bits).with_surface_layers(&sup2, &obs, &kf);
        match view2.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.46, 0.0) {
            SupportQuery::Supported(sp) => {
                assert!(sp.pitch > 0.15 && sp.roll.abs() < 0.55, "unexpected 4-wheel oblique pose: {sp:?}");
            }
            other => panic!("4-wheel oblique stair entry must stay Supported, got {other:?}"),
        }

        let mut sup3 = vec![0u8; bytes];
        paint(&mut sup3, 0.90, 0.22, 0.025);
        paint(&mut sup3, 0.10, 0.22, 0.025);
        paint(&mut sup3, 0.90, -0.22, -0.425);
        paint(&mut sup3, 0.10, -0.22, -0.425);
        let view3 = grid.view(bits).with_surface_layers(&sup3, &obs, &kf);
        assert_eq!(
            view3.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.46, 0.0),
            SupportQuery::Blocked,
            "full-side cliff drop-off must return Blocked"
        );
    }

    // Pitched stairs tolerate occluded treads when obstacle_bits are clear, while
    // air drop-offs and flat unobserved ledges remain blocked.
    #[test]
    fn braking_full_body_stair_unobserved() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.50];
        cfg.aabb_max = [3.0, 1.5, 1.50];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // Support under robot at x in [-0.60, +0.20], z = 0.0; unobserved beyond x = 0.25.
        let floor_iz = ((0.0 - cfg.aabb_min[2]) / res) as usize;
        for ix in 8..=24 {
            for iy in 10..50 {
                set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
            }
        }
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.45, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
            0,
            "pitched stair braking check must tolerate unobserved forward tread"
        );
        assert_eq!(
            view.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.0, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
            0,
            "purely unobserved shadow without known_free drop-off is priced by planner, not hard-braked"
        );

        // Air drop-off ahead (known_free below step height) must still return 1 on both flat and pitched.
        for ix in 25..=45 {
            for iy in 10..50 {
                for iz in 0..=4 {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        let view_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_drop.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.45, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
            1,
            "air drop-off ahead must remain blocked even when pitched"
        );
        assert_eq!(
            view_drop.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.0, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
            1,
            "flat air drop-off ahead must remain hard-blocked"
        );
    }

    // Half-off lateral side cliffs stay Unobserved beyond 0.18 m, while confirmed known_free
    // drop-offs hard-block braking even on pitched approaches.
    #[test]
    fn unobs_side_cliff_cap() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.50];
        cfg.aabb_max = [3.0, 1.5, 1.50];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let floor_iz = ((0.0 - cfg.aabb_min[2]) / res) as usize;

        // 1. Support only on y >= 0.0: robot centered on y = 0 has FL+RL observed, FR+RR over cliff.
        let y0 = ((0.0 - cfg.aabb_min[1]) / res) as usize;
        for ix in 0..sx {
            for iy in y0..sy {
                set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
            }
        }
        let view_side = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_side.query_4wheel_support_pitched([0.45, 0.0], 0.0, 0.46, 0.0),
            SupportQuery::Unobserved,
            "half-off lateral unobserved cliff beyond 0.18 m must not claim Supported"
        );

        // 2. Pitched slope with confirmed drop-off air beyond x = 0.25 hard-blocks fast braking.
        sup.fill(0);
        for ix in 8..=24 {
            for iy in 10..50 {
                set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
            }
        }
        for ix in 25..=50 {
            for iy in 10..50 {
                for iz in 0..=3 {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        let view_void = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_void.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.35, 0.46, 1.6, 0.0, 0.0, 0.30, 1.0, 3.0),
            1,
            "pitched braking into confirmed drop-off void must hard-block"
        );
    }

    // 1-cell wheel shadow on an elevated thin deck / floating stair over scanned lower-floor air
    // stays Supported, while a plane-piercing stairwell opening at that wheel still blocks.
    #[test]
    fn floating_deck_wheel_shadow() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.10];
        cfg.aabb_max = [3.0, 1.5, 1.90];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let deck_iz = grid.axes[2].index(0.825) as usize;
        // Thin elevated deck at z=0.825 m with lower-floor known_free air underneath (z=0.10..0.60 m),
        // and a localized 3x3 shadow right under the FR wheel (+wheelbase_half, -track_half).
        let fr_ix = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fr_iy = grid.axes[1].index(-profile.track_half_m) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                for iz in 4..=(deck_iz - 4) {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
                if (ix as isize - fr_ix as isize).abs() > 1 || (iy as isize - fr_iy as isize).abs() > 1 {
                    set_bit(&mut sup, sx, sy, ix, iy, deck_iz);
                }
            }
        }
        let view_shadow = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_shadow.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.80 + profile.support_height_m, 0.0),
            SupportQuery::Unobserved,
            "3x3 void under FR over unpierced under-slab air must not invent phantom 4th leg"
        );
        // 1-cell floating-stair ring gap right over scanned Floor 1 support (0.40 m below)
        // must snap to the adjacent stair tread in the 3x3 tire patch instead of plunging to 1F.
        let mut sup_stair = vec![0u8; bytes];
        let mut kf_stair = vec![0u8; bytes];
        let f1_iz = grid.axes[2].index(0.025) as usize;
        let s4_iz = grid.axes[2].index(0.45) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup_stair, sx, sy, ix, iy, f1_iz);
                for iz in (f1_iz + 1)..=(s4_iz - 3) {
                    set_bit(&mut kf_stair, sx, sy, ix, iy, iz);
                }
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_stair, sx, sy, ix, iy, s4_iz);
                }
            }
        }
        let view_s4 = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
        match view_s4.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.45 + profile.support_height_m, 0.0) {
            SupportQuery::Supported(sp) => {
                assert!(
                    sp.roll.abs() < 0.05 && (sp.base_z - (0.45 + profile.support_height_m)).abs() < 0.06,
                    "1-cell stair shadow over Floor 1 must stay on Step 4, got {sp:?}"
                );
            }
            other => panic!("expected Supported on Step 4 over Floor 1, got {other:?}"),
        }

        // Plane-piercing stairwell opening at FR (known_free at deck_iz) must still block.
        set_bit(&mut kf, sx, sy, fr_ix, fr_iy, deck_iz);
        let view_open = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_open.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.80 + profile.support_height_m, 0.0),
            SupportQuery::Blocked,
            "plane-piercing stairwell void at FR must return Blocked"
        );
    }

    // 3x3 tire-patch neighbor snap must not override plane-piercing known_free at a wheel
    // center cell when a solid edge sits 1 cell (0.05 m) away over a real stairwell drop.
    #[test]
    fn wheel_snap_blocks_pierced_gap() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.10];
        cfg.aabb_max = [3.0, 1.5, 1.90];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let fr_ix = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fr_iy = grid.axes[1].index(-profile.track_half_m) as usize;

        // 1) Elevated stair tread at z=0.45 m over scanned Floor 1 (z=0.025 m, 0.425 m below)
        // with solid tread adjacent within 1 cell (0.05 m) of FR and plane-piercing known_free.
        let mut sup_stair = vec![0u8; bytes];
        let mut kf_stair = vec![0u8; bytes];
        let f1_iz = grid.axes[2].index(0.025) as usize;
        let s4_iz = grid.axes[2].index(0.45) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup_stair, sx, sy, ix, iy, f1_iz);
                for iz in (f1_iz + 1)..=(s4_iz - 3) {
                    set_bit(&mut kf_stair, sx, sy, ix, iy, iz);
                }
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_stair, sx, sy, ix, iy, s4_iz);
                }
            }
        }
        set_bit(&mut kf_stair, sx, sy, fr_ix, fr_iy, s4_iz);
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup_stair, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let view_raw = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
        let view_fast = view_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        let ref_z = 0.45 + profile.support_height_m;
        assert_eq!(
            view_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
            SupportQuery::Blocked,
            "1-cell pierced opening adjacent to solid tread must return Blocked"
        );
        assert_eq!(
            view_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
            SupportQuery::Blocked,
            "u128 surface columns must match Blocked on 1-cell pierced opening"
        );

        // 2) Elevated deck over deep void (center column misses completely) with solid edge
        // 1 cell away and plane-piercing known_free at deck_iz must also return Blocked.
        let mut sup_deck = vec![0u8; bytes];
        let mut kf_deck = vec![0u8; bytes];
        let deck_iz = grid.axes[2].index(0.825) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                for iz in 4..=(deck_iz - 4) {
                    set_bit(&mut kf_deck, sx, sy, ix, iy, iz);
                }
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_deck, sx, sy, ix, iy, deck_iz);
                }
            }
        }
        set_bit(&mut kf_deck, sx, sy, fr_ix, fr_iy, deck_iz);
        let view_deck = grid.view(bits).with_surface_layers(&sup_deck, &obs, &kf_deck);
        assert_eq!(
            view_deck.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.80 + profile.support_height_m, 0.0),
            SupportQuery::Blocked,
            "1-cell pierced deck opening adjacent to solid edge must return Blocked"
        );
    }

    // Over floating slabs (`obs_under_slab_air`), tread-plane known_free alone must veto 3x3
    // neighbor snap even when an oblique ray exits the column before reaching `drop_tol`.
    #[test]
    fn wheel_snap_shallow_pierced_gap() {
        let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
        let bytes = (sx * sy * sz + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.5, -0.10];
        cfg.aabb_max = [3.0, 1.5, 1.90];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let fr_ix = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fr_iy = grid.axes[1].index(-profile.track_half_m) as usize;

        // 1) Floating stair tread at z=0.45 m over Floor 1: under-slab known_free exists under
        // observed wheels, while FR column has ONLY tread-plane known_free at s4_iz (no deep kf).
        let mut sup_stair = vec![0u8; bytes];
        let mut kf_stair = vec![0u8; bytes];
        let f1_iz = grid.axes[2].index(0.025) as usize;
        let s4_iz = grid.axes[2].index(0.45) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup_stair, sx, sy, ix, iy, f1_iz);
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_stair, sx, sy, ix, iy, s4_iz);
                    for iz in (f1_iz + 1)..=(s4_iz - 3) {
                        set_bit(&mut kf_stair, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup_stair, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let ref_z = 0.45 + profile.support_height_m;
        // Without tread-plane known_free at FR, grazing shadow still snaps to adjacent tread.
        let view_shadow = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
        assert!(
            matches!(
                view_shadow.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
                SupportQuery::Supported(_)
            ),
            "unpierced 1-cell floating stair shadow must stay Supported"
        );
        // Adding ONLY tread-plane known_free at (fr_ix, fr_iy, s4_iz) must block both paths.
        set_bit(&mut kf_stair, sx, sy, fr_ix, fr_iy, s4_iz);
        let view_raw = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
        let view_fast = view_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        assert_eq!(
            view_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
            SupportQuery::Blocked,
            "shallow tread-plane known_free at FR must block (raw bitmap)"
        );
        assert_eq!(
            view_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
            SupportQuery::Blocked,
            "shallow tread-plane known_free at FR must block (u128 cols)"
        );

        // 2) Floating deck over open void (FR column empty below deck): tread-plane known_free
        // alone at deck_iz with solid deck 1 cell away must block both raw and u128 paths.
        let mut sup_deck = vec![0u8; bytes];
        let mut kf_deck = vec![0u8; bytes];
        let deck_iz = grid.axes[2].index(0.825) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                if ix != fr_ix || iy != fr_iy {
                    set_bit(&mut sup_deck, sx, sy, ix, iy, deck_iz);
                    for iz in 4..=(deck_iz - 4) {
                        set_bit(&mut kf_deck, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        set_bit(&mut kf_deck, sx, sy, fr_ix, fr_iy, deck_iz);
        build_z_cols_u128(&sup_deck, sx, sy, sz, &mut sup_cols);
        let view_deck_raw = grid.view(bits).with_surface_layers(&sup_deck, &obs, &kf_deck);
        let view_deck_fast = view_deck_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        let deck_ref_z = 0.80 + profile.support_height_m;
        assert_eq!(
            view_deck_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, deck_ref_z, 0.0),
            SupportQuery::Blocked,
            "shallow deck-plane known_free at FR must block (raw bitmap)"
        );
        assert_eq!(
            view_deck_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, deck_ref_z, 0.0),
            SupportQuery::Blocked,
            "shallow deck-plane known_free at FR must block (u128 cols)"
        );
    }

    fn build_discrete_stair_grid(
        add_stairs: bool,
    ) -> (ScanGrid, Vec<u8>, Vec<u8>, usize, usize, usize, f64) {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let ox = -1.0_f64;
        let oy = -1.0_f64;
        let mut stamp = |x: f64, y: f64, z: f64| {
            stamp_pt_inflated(
                &mut inf,
                &mut meas,
                [sx, sy, sz],
                [ox, oy, 0.0],
                res,
                0.25,
                0.24,
                0.10,
                [x, y, z],
            );
        };
        let stair_z = |x: f64| -> f64 {
            if !add_stairs || x < 0.0 {
                0.025
            } else if x >= 1.40 {
                0.025 + 6.0 * 0.16
            } else {
                let k = (x / 0.28).floor() as usize + 1;
                0.025 + (k as f64) * 0.16
            }
        };
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let z = stair_z(x);
            let prev_z = if ix > 0 { stair_z(x - res) } else { z };
            for iy in 4..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp(x, y, z);
                if z > prev_z + 0.01 {
                    let mut rz = prev_z;
                    while rz < z {
                        stamp(x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.10;
        cfg.clearance_above = 0.24;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        (grid, inf, meas, sx, sy, sz, res)
    }

    // Discrete 0.16 m / 0.28 m staircase passes flat approach, mid-stair, cresting, and descent.
    #[test]
    fn discrete_stairs_positive_cases() {
        let (grid, inf, meas, _, _, _, _) = build_discrete_stair_grid(true);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let h = 0.35;

        // 1. Flat approach at pitch = 0.0: flat braking blocks on rising treads, terrain-aware passes.
        let approach = [-0.20, 0.0, 0.025 + h];
        assert_eq!(view.braking_occupancy(approach, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0), 1);
        assert_eq!(
            view.braking_occupancy_pitched(approach, 0.0, 0.0, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        assert_eq!(
            view.braking_scale_pitched(approach, 0.0, 0.0, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            1.0
        );

        // 2. Mid-stair climb at pitch = 0.50 rad.
        let mid = [0.70, 0.0, 0.025 + 3.0 * 0.16 + h];
        assert_eq!(
            view.braking_occupancy_pitched(mid, 0.0, 0.50, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );

        // 3. Cresting from Step 5 (pitch = 0.50) onto the flat upper landing without dipping rear cylinder.
        let crest = [1.26, 0.0, 0.025 + 5.0 * 0.16 + h];
        assert_eq!(
            view.braking_occupancy_pitched(crest, 0.0, 0.50, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );

        // 4. Descending from the flat upper landing at pitch = 0.0 toward -X.
        let descent = [1.65, 0.0, 0.025 + 6.0 * 0.16 + h];
        assert_eq!(
            view.braking_occupancy_pitched(
                descent,
                std::f64::consts::PI,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0
        );
    }

    // Walls, 0.28 m boxes/curbs, stair-tread obstacles, and +0.45 m low overhangs must still stop.
    #[test]
    fn discrete_stairs_negative_stops() {
        let h = 0.35;
        let ox = -1.0_f64;
        let oy = -1.0_f64;
        let stamp_box = |inf: &mut [u8],
                         meas: &mut [u8],
                         sx: usize,
                         sy: usize,
                         sz: usize,
                         res: f64,
                         x_range: (f64, f64),
                         y_range: (f64, f64),
                         z_range: (f64, f64)| {
            stamp_box_inflated(
                inf,
                meas,
                [sx, sy, sz],
                [ox, oy, 0.0],
                res,
                0.25,
                0.24,
                0.10,
                x_range,
                y_range,
                z_range,
            );
        };

        // 1. Vertical wall on flat ground.
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        stamp_box(&mut inf, &mut meas, sx, sy, sz, res, (0.30, 0.36), (-0.6, 0.6), (0.025, 1.40));
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let ref_z = 0.025 + h;
        assert!((view.follow_surface_z(0.32, 0.0, ref_z, h, 0.22) - ref_z).abs() < 1e-6);
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.15, 0.0, ref_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );

        // 2. Solid 0.28 m curb/box on flat ground (exceeds climbable riser).
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        stamp_box(&mut inf, &mut meas, sx, sy, sz, res, (0.30, 0.70), (-0.6, 0.6), (0.025, 0.305));
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(
            (view.follow_surface_z(0.45, 0.0, ref_z, h, 0.22) - ref_z).abs() < 1e-6,
            "0.28 m box must not lift follow_surface_z"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.15, 0.0, ref_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );

        // 3. Obstacle sitting on Step 2 tread must stop both flat approach and pitched mid-stair.
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        stamp_box(
            &mut inf,
            &mut meas,
            sx,
            sy,
            sz,
            res,
            (0.32, 0.52),
            (-0.4, 0.4),
            (0.025 + 2.0 * 0.16, 0.025 + 2.0 * 0.16 + 0.35),
        );
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let step1_z = 0.025 + 0.16 + h;
        assert!((view.follow_surface_z(0.42, 0.0, step1_z, h, 0.22) - step1_z).abs() < 1e-6);
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.10, 0.0, ref_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, step1_z],
                0.0,
                0.50,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );

        // 4. Low overhang (+0.45 m above stairs) must stop both flat approach and pitched climb.
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        for ix in 25..38 {
            let x = ox + (ix as f64 + 0.5) * res;
            let k = (x / 0.28).floor().max(0.0) + 1.0;
            let z_over = 0.025 + k * 0.16 + 0.45;
            stamp_box(
                &mut inf,
                &mut meas,
                sx,
                sy,
                sz,
                res,
                (x, x),
                (-0.6, 0.6),
                (z_over, z_over + 0.10),
            );
        }
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!((view.follow_surface_z(0.42, 0.0, step1_z, h, 0.22) - step1_z).abs() < 1e-6);
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, step1_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, step1_z],
                0.0,
                0.50,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1
        );

        // 5. Solid 0.28 m box on the flat upper landing must stop even when robot still holds pose_pitch = 0.50.
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        let landing_floor = 0.025 + 6.0 * 0.16;
        let landing_z = landing_floor + h;
        stamp_box(
            &mut inf,
            &mut meas,
            sx,
            sy,
            sz,
            res,
            (1.72, 2.12),
            (-0.6, 0.6),
            (landing_floor, landing_floor + 0.28),
        );
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([1.56, 0.0, landing_z], 0.0, 0.50, h),
            1,
            "pitched cresting pose must not vault a 0.28 m box on the upper landing"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [1.45, 0.0, landing_z],
                0.0,
                0.50,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "pitched braking on upper landing must stop before a 0.28 m box"
        );
    }

    // blocked_reference_span stays clear on unobstructed discrete stairs yet flags stair-tread obstacles.
    #[test]
    fn blocked_span_pitched_stairs() {
        let h = 0.35;
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        // Route across lower flat landing -> 6 discrete 0.16/0.28 risers -> upper flat landing.
        let route = [
            -0.60,
            0.0,
            0.025 + h,
            -0.14,
            0.0,
            0.025 + h,
            1.54,
            0.0,
            0.025 + 6.0 * 0.16 + h,
            2.20,
            0.0,
            0.025 + 6.0 * 0.16 + h,
        ];
        let clear = view.blocked_reference_span([-0.50, 0.0, 0.025 + h], &route, 0.05);
        assert!(
            clear.is_none(),
            "unobstructed discrete stairs must not produce a static blocked span, got {clear:?}"
        );

        // Add a real 0.35 m obstacle on Step 2 tread (x in [0.32, 0.52]) -> must report blocked span.
        let dz_dn = (0.24_f64 / res).ceil() as isize;
        let dz_up = (0.10_f64 / res).ceil() as isize;
        for ix in 26..=30 {
            for iy in 14..=26 {
                for iz in 7..=14 {
                    stamp_voxel_inflated(
                        &mut inf,
                        &mut meas,
                        [sx, sy, sz],
                        res,
                        0.25,
                        0.24,
                        0.10,
                        ix as isize,
                        iy as isize,
                        iz as isize,
                    );
                }
            }
        }
        let blocked_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let span = blocked_view
            .blocked_reference_span([-0.50, 0.0, 0.025 + h], &route, 0.05)
            .expect("stair-tread obstacle must produce a static blocked span");
        assert!(
            (span.0[0] - 0.42).abs() <= 0.45,
            "expected blocked span centered near obstacle x=0.42, got {span:?}"
        );

        // Low +0.45 m overhang above stairs must also produce a static blocked span.
        let (grid2, mut inf2, mut meas2, sx, sy, sz, res) = build_discrete_stair_grid(true);
        for ix in 26..=36 {
            let x = -1.0 + (ix as f64 + 0.5) * res;
            let k = (x / 0.28).floor().max(0.0) + 1.0;
            let iz_over = ((0.025 + k * 0.16 + 0.45) / res).floor() as usize;
            for iy in 12..=28 {
                if iz_over < sz {
                    set_bit(&mut meas2, sx, sy, ix, iy, iz_over);
                    for dz in -dz_dn..=dz_up {
                        let nz = iz_over as isize + dz;
                        if nz >= 0 && nz < sz as isize {
                            set_bit(&mut inf2, sx, sy, ix, iy, nz as usize);
                        }
                    }
                }
            }
        }
        let over_view = grid2.view(ScanBitmaps {
            inflated: &inf2,
            measured: &meas2,
        });
        assert!(
            over_view
                .blocked_reference_span([-0.50, 0.0, 0.025 + h], &route, 0.05)
                .is_some(),
            "low +0.45 m overhang on stairs must produce a static blocked span"
        );
    }

    // Stair scan holes beside walls/handrails/next risers still bridge to clear tread neighbors;
    // a hole completely enclosed by obstacle columns still returns Blocked.
    #[test]
    fn stair_hole_beside_wall() {
        let h = 0.35;
        let assert_clear = |got: SurfaceProbe, expected: f64| match got {
            SurfaceProbe::Clear(z) => {
                assert!(
                    (z - expected).abs() < 1e-6,
                    "expected Clear({expected}), got Clear({z})"
                )
            }
            other => panic!("expected Clear({expected}), got {other:?}"),
        };
        let clear_col = |meas: &mut [u8], sx: usize, sy: usize, sz: usize, ix: usize, iy: usize| {
            for iz in 0..sz {
                let lin = (iz * sy + iy) * sx + ix;
                meas[lin >> 3] &= !(1u8 << (lin & 7));
            }
        };

        // 1. Scan hole at Step 1 (ix=22, iy=20) with solid wall columns 10 cm (iy=22) and 5 cm (iy=21) away.
        let (grid, inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        clear_col(&mut meas, sx, sy, sz, 22, 20);
        for iz in 3..25 {
            set_bit(&mut meas, sx, sy, 22, 22, iz);
        }
        let ref_z = 0.025 + h;
        let expected_step1 = 0.175 + h;
        let bits1 = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        assert_clear(
            grid.probe_surface_z(bits1, 0.125, 0.0, ref_z, h, 0.22),
            expected_step1,
        );
        assert!(
            (grid.follow_surface_z(bits1, 0.125, 0.0, ref_z, h, 0.22) - expected_step1).abs()
                < 1e-6
        );
        for iz in 3..25 {
            set_bit(&mut meas, sx, sy, 22, 21, iz);
        }
        let bits1_close = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        assert_clear(
            grid.probe_surface_z(bits1_close, 0.125, 0.0, ref_z, h, 0.22),
            expected_step1,
        );

        // 2. Scan-ring hole on Step 2 (ix=30, iy=20) directly before Step 3's riser (ix=31),
        // with a high handrail 10 cm laterally in measured bits and a side wall outside body radius (y >= 0.375 m).
        let (grid2, inf2, mut meas2, sx, sy, sz, _) = build_discrete_stair_grid(true);
        clear_col(&mut meas2, sx, sy, sz, 30, 20);
        let step1_z = 0.175 + h;
        let expected_step2 = 0.325 + h;
        let handrail_iz = ((0.325 + 0.50) / res).floor() as usize;
        set_bit(&mut meas2, sx, sy, 30, 22, handrail_iz);
        let bits2_rail = ScanBitmaps {
            inflated: &inf2,
            measured: &meas2,
        };
        assert_clear(
            grid2.probe_surface_z(bits2_rail, 0.525, 0.0, step1_z, h, 0.22),
            expected_step2,
        );

        let (grid3, mut inf3, mut meas3, sx, sy, sz, _) = build_discrete_stair_grid(true);
        clear_col(&mut meas3, sx, sy, sz, 30, 20);
        // Side wall at y = 0.375 m (iy = 27), inflated 0.25 m leaves robot centerline y = 0.0 clear.
        for ix in 20..42 {
            for iy in 27..=28 {
                for iz in 3..30 {
                    stamp_voxel_inflated(
                        &mut inf3,
                        &mut meas3,
                        [sx, sy, sz],
                        res,
                        0.25,
                        0.24,
                        0.10,
                        ix as isize,
                        iy as isize,
                        iz as isize,
                    );
                }
            }
        }
        let view3 = grid3.view(ScanBitmaps {
            inflated: &inf3,
            measured: &meas3,
        });
        let pose_at_hole = [0.335, 0.0, 0.325 + h];
        assert_eq!(
            view3.surface_cylinder_occupancy_pitched(pose_at_hole, 0.0, 0.50, h),
            0
        );
        assert_eq!(
            view3.braking_occupancy_pitched(
                pose_at_hole,
                0.0,
                0.50,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0
        );

        // 3. Hole completely surrounded by a 5x5 block of 0.40 m obstacle columns must still return Blocked.
        let (flat_grid, mut flat_inf, mut flat_meas, sx, sy, sz, _) =
            build_discrete_stair_grid(false);
        for ix in 28..=32 {
            for iy in 18..=22 {
                if ix == 30 && iy == 20 {
                    continue;
                }
                for iz in 0..=8 {
                    set_bit(&mut flat_meas, sx, sy, ix, iy, iz);
                    set_bit(&mut flat_inf, sx, sy, ix, iy, iz);
                }
            }
        }
        clear_col(&mut flat_meas, sx, sy, sz, 30, 20);
        let flat_bits = ScanBitmaps {
            inflated: &flat_inf,
            measured: &flat_meas,
        };
        assert_eq!(
            flat_grid.probe_surface_z(flat_bits, 0.525, 0.025, ref_z, h, 0.22),
            SurfaceProbe::Blocked
        );
        assert!(
            (flat_grid.follow_surface_z(flat_bits, 0.525, 0.025, ref_z, h, 0.22) - ref_z).abs()
                < 1e-6
        );
    }

    // Flat upper landing must still brake for obstacles sitting on descending stair treads.
    #[test]
    fn landing_brakes_on_descent() {
        let h = 0.35;
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        // Build flat upper landing at x in [-1.0, 0.0] at z = 0.345, descending treads at x > 0.0.
        meas.fill(0);
        inf.fill(0);
        for ix in 0..sx {
            let x = -1.0 + (ix as f64 + 0.5) * res;
            let floor_z = if x <= 0.0 {
                0.345
            } else {
                let k = (x / 0.28).floor() + 1.0;
                (0.345 - k * 0.16).max(0.025)
            };
            let iz = ((floor_z / res).floor() as usize).min(sz - 1);
            for iy in 0..sy {
                set_bit(&mut meas, sx, sy, ix, iy, iz);
            }
        }
        // Place a box resting on Step 2 (x in [0.35, 0.55], y in [-0.20, 0.20], z in [0.025, 0.48]),
        // vertically inflated up to z = 0.60 (< flat landing body height 0.695).
        for ix in 27..=31 {
            for iy in 16..=24 {
                for iz in 1..=9 {
                    set_bit(&mut meas, sx, sy, ix, iy, iz);
                }
                for iz in 0..=11 {
                    set_bit(&mut inf, sx, sy, ix, iy, iz);
                }
            }
        }
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let flat_occ = view.braking_occupancy(
            [-0.15, 0.0, 0.345 + h],
            0.0,
            0.8,
            0.0,
            0.0,
            0.25,
            1.5,
            2.0,
        );
        assert_eq!(
            flat_occ, 0,
            "flat check at landing height should miss lower-tread obstacle"
        );
        let occ = view.braking_occupancy_pitched(
            [-0.15, 0.0, 0.345 + h],
            0.0,
            0.0,
            h,
            0.8,
            0.0,
            0.0,
            0.25,
            1.5,
            2.0,
        );
        assert_ne!(
            occ, 0,
            "descending stair obstacle below flat landing must trigger braking"
        );
    }

    // Preserve crouched stance Z offset and bridge 2-step 0.30 m wheelbases on discrete stairs.
    #[test]
    fn stance_z_and_long_wheelbase() {
        let (grid, mut inf, meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        // Crouched stance: floor at 0.025, actual body Z = 0.325 (center of iz=6), support_h = 0.43.
        // Stamp the front cylinder center for pose [0.05, 0.0, 0.325] (x = 0.24, y = 0.0, z = 0.325).
        let ix_front = ((0.05_f64 + grid.cylinder_offset + 1.0) / res).floor() as usize;
        let iy_front = ((0.0_f64 + 1.0) / res).floor() as usize;
        let iz_obs = (0.325_f64 / res).floor() as usize;
        if iz_obs < sz {
            set_bit(&mut inf, sx, sy, ix_front, iy_front, iz_obs);
        }
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_ne!(
            view.surface_cylinder_occupancy_pitched([0.05, 0.0, 0.325], 0.0, 0.0, 0.43),
            0,
            "crouched stance must not teleport body Z upward past low obstacle"
        );
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([0.05, 0.0, 0.455], 0.0, 0.0, 0.43),
            0,
            "standing height must clear voxel at crouched body Z"
        );

        // Long wheelbase (0.30 m) on clean discrete stairs must remain collision-free.
        let (mut st_grid, st_inf, st_meas, _, _, _, _) = build_discrete_stair_grid(true);
        st_grid.cylinder_offset = 0.30;
        let st_view = st_grid.view(ScanBitmaps {
            inflated: &st_inf,
            measured: &st_meas,
        });
        let h = 0.35;
        assert_eq!(
            st_view.surface_cylinder_occupancy_pitched([0.335, 0.0, 0.325 + h], 0.0, 0.50, h),
            0,
            "0.30 m wheelbase on clean discrete stairs must not falsely collide"
        );
    }

    // ray_occluded detects low-box floor shadows while ignoring overhead lintels.
    #[test]
    fn ray_occluded_sightline() {
        let h = 0.45;
        let (grid, inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        // Low box at x = 0.50..0.60, y = -0.10..0.10, z = 0.15..0.22 (below body height 0.45).
        let iz_low = (0.20_f64 / res).floor() as usize;
        for ix in 30..=32 {
            for iy in 18..=22 {
                set_bit(&mut meas, sx, sy, ix, iy, iz_low);
            }
        }
        let low_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(
            low_view.ray_occluded([0.0, 0.0, h], [1.2, 0.0, h], h),
            "0.20 m low box must occlude the sensor-to-floor sightline"
        );

        // Overhead lintel at z = 0.58 (above sensor height 0.45) must NOT mask a drop-off.
        let (_, inf2, mut meas2, _, _, _, _) = build_discrete_stair_grid(false);
        let iz_hi = (0.58_f64 / res).floor() as usize;
        if iz_hi < sz {
            for ix in 30..=32 {
                for iy in 18..=22 {
                    set_bit(&mut meas2, sx, sy, ix, iy, iz_hi);
                }
            }
        }
        let hi_view = grid.view(ScanBitmaps {
            inflated: &inf2,
            measured: &meas2,
        });
        assert!(
            !hi_view.ray_occluded([0.0, 0.0, h], [1.2, 0.0, h], h),
            "overhead lintel above sensor height must not report floor occlusion"
        );
    }

    // Thunder V4 (h=0.39, clearance_below=0.05) approaching 0.28 m solid box and Go2 (h=0.35)
    // approaching 0.15 m step under 0.675 m low overhead beam must both stop.
    #[test]
    fn tv4_box_and_step_overhang() {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let stamp_box = |inf: &mut [u8],
                         meas: &mut [u8],
                         r_m: f64,
                         dz_dn_m: f64,
                         dz_up_m: f64,
                         xr: (f64, f64),
                         yr: (f64, f64),
                         zr: (f64, f64)| {
            stamp_box_inflated(
                inf,
                meas,
                [sx, sy, sz],
                [ox, oy, 0.0],
                res,
                r_m,
                dz_dn_m,
                dz_up_m,
                xr,
                yr,
                zr,
            );
        };

        // (a) Thunder V4 (h=0.39, clearance_below=0.05) approaching 0.28 m solid box.
        let mut inf_tv4 = vec![0u8; bytes];
        let mut meas_tv4 = vec![0u8; bytes];
        stamp_box(
            &mut inf_tv4,
            &mut meas_tv4,
            0.31,
            0.35,
            0.05,
            (-1.0, 3.9),
            (-0.8, 0.8),
            (0.025, 0.025),
        );
        stamp_box(
            &mut inf_tv4,
            &mut meas_tv4,
            0.31,
            0.35,
            0.05,
            (0.30, 0.70),
            (-0.6, 0.6),
            (0.025, 0.305),
        );
        let mut cfg_tv4 = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg_tv4.cylinder_offset = 0.17;
        cfg_tv4.cylinder_radius = 0.31;
        cfg_tv4.clearance_below = 0.05;
        cfg_tv4.clearance_above = 0.35;
        cfg_tv4.aabb_min = [ox, oy, 0.0];
        cfg_tv4.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid_tv4 = ScanGrid::from_parts(&cfg_tv4, Vec::new(), Vec::new());
        let view_tv4 = grid_tv4.view(ScanBitmaps {
            inflated: &inf_tv4,
            measured: &meas_tv4,
        });
        let tv4_z = 0.025 + 0.39;
        // Flat torso slice misses the 0.28 m box (0.305 + 0.05 < 0.415), proving why terrain + shin veto is required.
        assert_eq!(
            view_tv4.braking_occupancy([-0.15, 0.0, tv4_z], 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        assert_eq!(
            view_tv4.surface_cylinder_occupancy_pitched([0.16, 0.0, tv4_z], 0.0, 0.0, 0.39),
            1,
            "SurfaceProbe::Blocked on 0.28 m box must veto surface occupancy"
        );
        assert_eq!(
            view_tv4.braking_occupancy_pitched(
                [-0.15, 0.0, tv4_z],
                0.0,
                0.0,
                0.39,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "Thunder V4 approaching 0.28 m solid box must stop"
        );
        assert!(
            view_tv4.braking_scale_pitched(
                [0.05, 0.0, tv4_z],
                0.0,
                0.0,
                0.39,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ) <= 1e-6,
            "Thunder V4 next to 0.28 m box must clamp braking scale to zero"
        );

        // (b) Go2 (h=0.35, floor 0.025 m) approaching 0.15 m step (0.175 m) under 0.675 m overhead beam.
        let mut inf_go2 = vec![0u8; bytes];
        let mut meas_go2 = vec![0u8; bytes];
        stamp_box(
            &mut inf_go2,
            &mut meas_go2,
            0.25,
            0.24,
            0.10,
            (-1.0, -0.01),
            (-0.8, 0.8),
            (0.025, 0.025),
        );
        stamp_box(
            &mut inf_go2,
            &mut meas_go2,
            0.25,
            0.24,
            0.10,
            (0.0, 2.0),
            (-0.8, 0.8),
            (0.025, 0.175),
        );
        stamp_box(
            &mut inf_go2,
            &mut meas_go2,
            0.25,
            0.24,
            0.10,
            (0.05, 0.65),
            (-0.8, 0.8),
            (0.675, 0.725),
        );
        let mut cfg_go2 = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg_go2.cylinder_offset = 0.19;
        cfg_go2.cylinder_radius = 0.25;
        cfg_go2.clearance_below = 0.10;
        cfg_go2.clearance_above = 0.24;
        cfg_go2.aabb_min = [ox, oy, 0.0];
        cfg_go2.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid_go2 = ScanGrid::from_parts(&cfg_go2, Vec::new(), Vec::new());
        let view_go2 = grid_go2.view(ScanBitmaps {
            inflated: &inf_go2,
            measured: &meas_go2,
        });
        let go2_z = 0.025 + 0.35;
        // Flat slice at z=0.375 sits between step inflation (<=0.30) and beam inflation (>=0.40).
        assert_eq!(
            view_go2.braking_occupancy([-0.20, 0.0, go2_z], 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
        assert_eq!(
            view_go2.surface_cylinder_occupancy_pitched([0.0, 0.0, go2_z], 0.0, 0.0, 0.35),
            1,
            "stepping onto 0.15 m riser under 0.675 m beam must be blocked"
        );
        assert_eq!(
            view_go2.braking_occupancy_pitched(
                [-0.20, 0.0, go2_z],
                0.0,
                0.0,
                0.35,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "Go2 approaching 0.15 m step with 0.675 m low overhead beam must stop"
        );
    }

    // Moving obstacle (min_z=0.46) hitting pitched front cylinder (0.525) when body center is 0.45.
    #[test]
    fn pitched_front_pred_hit() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let pred = LtScanPrediction {
            start_x: 0.38,
            start_y: 0.0,
            end_x: 0.20,
            end_y: 0.0,
            radius: 0.35,
            min_z: 0.46,
            max_z: 1.60,
        };
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.aabb_min = [-1.0, -1.0, 0.0];
        cfg.aabb_max = [3.0, 1.0, 2.0];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![pred]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let start = [0.0, 0.0, 0.45];
        let end = [0.15, 0.0, 0.45];
        let pitch = (0.075_f64 / 0.19).asin(); // z_front = 0.525, z_rear = 0.375
        assert!(!grid.timed_prediction_intersects(start, 0.0, end, 0.0, 0.0, 0.4));
        assert!(grid.timed_prediction_intersects_pitched(
            start,
            0.0,
            [0.375, 0.525],
            end,
            0.0,
            [0.375, 0.525],
            0.0,
            0.4,
        ));
        assert!(grid.prediction_intersects_pitched(
            start,
            0.0,
            [0.375, 0.525],
            end,
            0.0,
            [0.375, 0.525]
        ));
        assert_eq!(
            view.braking_occupancy_pitched(start, 0.0, pitch, 0.0, 0.5, 0.0, 0.0, 0.2, 1.5, 2.0),
            1,
            "pitched braking must detect moving obstacle intersecting front cylinder at z=0.525"
        );

        // Moving obstacle strictly above the pitched front cylinder (min_z=0.60 > 0.525) remains clear.
        let high_pred = LtScanPrediction { min_z: 0.60, ..pred };
        let hi_grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![high_pred]);
        let hi_view = hi_grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(!hi_grid.timed_prediction_intersects_pitched(
            start,
            0.0,
            [0.375, 0.525],
            end,
            0.0,
            [0.375, 0.525],
            0.0,
            0.4,
        ));
        assert_eq!(
            hi_view.braking_occupancy_pitched(start, 0.0, pitch, 0.0, 0.5, 0.0, 0.0, 0.2, 1.5, 2.0),
            0
        );
    }

    // Real 0.23 m discrete risers (0.025 -> 0.255 m, layer 0 -> layer 5) pass on 5 cm grid
    // while 0.28 m solid boxes stop strictly across phases.
    #[test]
    fn riser_23cm_passes_box_28cm_stops() {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let stamp_pt = |inf: &mut [u8],
                        meas: &mut [u8],
                        r_m: f64,
                        dz_dn_m: f64,
                        dz_up_m: f64,
                        x: f64,
                        y: f64,
                        z: f64| {
            stamp_pt_inflated(
                inf,
                meas,
                [sx, sy, sz],
                [ox, oy, 0.0],
                res,
                r_m,
                dz_dn_m,
                dz_up_m,
                [x, y, z],
            );
        };

        // 1. Multi-step 0.23 m / 0.28 m discrete stairs starting at 0.025 -> 0.255 (layer 0 -> layer 5).
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let stair_z = |x: f64| -> f64 {
            if x < 0.0 {
                0.025
            } else if x >= 0.84 {
                0.025 + 3.0 * 0.23
            } else {
                let k = (x / 0.28).floor() + 1.0;
                0.025 + k * 0.23
            }
        };
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let z = stair_z(x);
            let prev_z = if ix > 0 { stair_z(x - res) } else { z };
            for iy in 4..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf, &mut meas, 0.25, 0.24, 0.10, x, y, z);
                if z > prev_z + 0.01 {
                    let mut rz = prev_z;
                    while rz < z {
                        stamp_pt(&mut inf, &mut meas, 0.25, 0.24, 0.10, x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.10;
        cfg.clearance_above = 0.24;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let view = grid.view(bits);
        let h = 0.35;
        let ref_z = 0.025 + h;
        assert!(
            matches!(
                grid.probe_surface_z(bits, 0.10, 0.0, ref_z, h, SURFACE_MAX_DZ_M),
                SurfaceProbe::Clear(_)
            ),
            "0.025 -> 0.255 m (layer 0 -> layer 5) riser must resolve Clear"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.20, 0.0, ref_z],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0,
            "flat approach onto 0.23 m discrete riser must pass"
        );

        // 2. Solid 0.28 m box on z = 0.00 m floor (0.00 -> 0.28, layer 0 -> layer 5 with pos[2] = 0.00 + h) must stop.
        let mut inf_b = vec![0u8; bytes];
        let mut meas_b = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 4..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf_b, &mut meas_b, 0.25, 0.24, 0.10, x, y, 0.00);
                if (0.15..=0.55).contains(&x) {
                    let mut rz = 0.05;
                    while rz <= 0.28 + 1e-6 {
                        stamp_pt(&mut inf_b, &mut meas_b, 0.25, 0.24, 0.10, x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let bits_b = ScanBitmaps {
            inflated: &inf_b,
            measured: &meas_b,
        };
        let view_b = grid.view(bits_b);
        assert_eq!(
            grid.probe_surface_z(bits_b, 0.35, 0.0, h, h, SURFACE_MAX_DZ_M),
            SurfaceProbe::Blocked,
            "0.28 m solid box on z=0.00 floor must return Blocked"
        );
        assert_eq!(
            view_b.braking_occupancy_pitched(
                [-0.15, 0.0, h],
                0.0,
                0.0,
                h,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "0.28 m solid box must stop braking"
        );
    }

    // Thunder V4 passes 0.16/0.28 stairs (ascent/descent/oblique) while 0.28 m side boxes
    // and narrow stepped curbs remain blocked.
    #[test]
    fn tv4_stairs_clear_and_box_blocked() {
        let (sx, sy, sz, res) = (100usize, 50usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.25_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let stamp_pt = |inf: &mut [u8], meas: &mut [u8], x: f64, y: f64, z: f64| {
            stamp_pt_inflated(
                inf,
                meas,
                [sx, sy, sz],
                [ox, oy, 0.0],
                res,
                0.31,
                0.35,
                0.05,
                [x, y, z],
            );
        };
        let stair_z = |x: f64| -> f64 {
            if x < 0.0 {
                0.025
            } else if x >= 6.0 * 0.28 {
                0.025 + 6.0 * 0.16
            } else {
                0.025 + ((x / 0.28).floor() + 1.0) * 0.16
            }
        };
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let z = stair_z(x);
            let prev_z = if ix > 0 { stair_z(x - res) } else { z };
            for iy in 2..(sy - 2) {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf, &mut meas, x, y, z);
                if z > prev_z + 0.01 {
                    let mut rz = prev_z;
                    while rz < z {
                        stamp_pt(&mut inf, &mut meas, x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.17;
        cfg.cylinder_radius = 0.31;
        cfg.clearance_below = 0.05;
        cfg.clearance_above = 0.35;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let h = 0.39;

        // Flat approach directly before Step 1 (front cylinder at x = -0.01 within 0.31 m of Step 2).
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
            0
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [-0.18, 0.0, 0.025 + h],
                0.0,
                0.0,
                h,
                0.5,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0
        );
        // Mid-stair tread, oblique 30-deg approach, and descending approach all stay clear.
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([0.38, 0.0, 0.345 + h], 0.0, 0.45, h),
            0
        );
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.52, 0.0, h),
            0
        );
        assert_eq!(
            view.surface_cylinder_occupancy_pitched(
                [-0.18, 0.0, 0.025 + h],
                std::f64::consts::PI,
                0.0,
                h
            ),
            0
        );

        // Place a 0.28 m solid box on the side of the approach (y in [0.225, 0.55]): must block.
        let mut inf_side = inf.clone();
        let mut meas_side = meas.clone();
        for ix in 16..24 {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 29..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                for rz in [0.025, 0.075, 0.125, 0.175, 0.225, 0.275, 0.305] {
                    stamp_pt(&mut inf_side, &mut meas_side, x, y, rz);
                }
            }
        }
        let side_view = grid.view(ScanBitmaps {
            inflated: &inf_side,
            measured: &meas_side,
        });
        assert_eq!(
            side_view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
            1,
            "0.28 m box beside stairs must still block Thunder V4"
        );

        // Narrow 8 cm chamfered/stepped curb (< 0.20 m from cylinder) rising to 0.305 m must block.
        let mut inf_curb = vec![0u8; bytes];
        let mut meas_curb = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 2..(sy - 2) {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf_curb, &mut meas_curb, x, y, 0.025);
                if (0.05..0.11).contains(&x) {
                    for rz in [0.075, 0.125, 0.175] {
                        stamp_pt(&mut inf_curb, &mut meas_curb, x, y, rz);
                    }
                } else if (0.11..0.35).contains(&x) {
                    for rz in [0.075, 0.125, 0.175, 0.225, 0.275, 0.305] {
                        stamp_pt(&mut inf_curb, &mut meas_curb, x, y, rz);
                    }
                }
            }
        }
        let curb_view = grid.view(ScanBitmaps {
            inflated: &inf_curb,
            measured: &meas_curb,
        });
        assert_eq!(
            curb_view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
            1,
            "narrow chamfered 0.28 m curb within 0.20 m must remain blocked"
        );

        // Shifted Z frame (grid_from_planning_translation[2]=0.50, aabb_min[2]=0.40) must not
        // bypass shin-layer detection when planning z_shin (0.355) < grid aabb_min[2] (0.40).
        let oz_shift = 0.40_f64;
        let mut inf_sh = vec![0u8; bytes];
        let mut meas_sh = vec![0u8; bytes];
        let stamp_shifted = |inf_b: &mut [u8], meas_b: &mut [u8], x: f64, y: f64, gz: f64| {
            stamp_pt_inflated(
                inf_b,
                meas_b,
                [sx, sy, sz],
                [ox, oy, oz_shift],
                res,
                0.31,
                0.35,
                0.05,
                [x, y, gz],
            );
        };
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            for iy in 2..(sy - 2) {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_shifted(&mut inf_sh, &mut meas_sh, x, y, 0.525); // planning floor 0.025 + 0.50
                if (0.20..=0.55).contains(&x) && (-0.5..=0.5).contains(&y) {
                    for gz in [0.575, 0.625, 0.675, 0.725, 0.775, 0.805] {
                        stamp_shifted(&mut inf_sh, &mut meas_sh, x, y, gz);
                    }
                }
            }
        }
        let mut cfg_sh = cfg;
        cfg_sh.aabb_min = [ox, oy, oz_shift];
        cfg_sh.aabb_max = [
            ox + sx as f64 * res,
            oy + sy as f64 * res,
            oz_shift + sz as f64 * res,
        ];
        cfg_sh.grid_from_planning_translation = [0.0, 0.0, 0.50];
        let g_sh = ScanGrid::from_parts(&cfg_sh, Vec::new(), Vec::new());
        let v_sh = g_sh.view(ScanBitmaps {
            inflated: &inf_sh,
            measured: &meas_sh,
        });
        assert_eq!(
            v_sh.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
            1,
            "shifted Z frame must still enforce Thunder V4 shin-layer box veto"
        );
    }

    // Non-zero grid_from_planning_translation[2] preserves overhead beam checks,
    // crouched braking stays crouched across i >= 1, and 10 cm scan-ring gaps bridge cleanly.
    #[test]
    fn crouch_braking_and_ring_gap() {
        let (grid_base, mut inf, meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
        // Stamp low obstacle at x = 0.55 (front cylinder center for pos.x = 0.36), z = 0.325 (iz = 6).
        let ix_obs = ((0.55_f64 + 1.0) / res).floor() as usize;
        let iy_obs = ((0.0_f64 + 1.0) / res).floor() as usize;
        let iz_obs = (0.325_f64 / res).floor() as usize;
        set_bit(&mut inf, sx, sy, ix_obs, iy_obs, iz_obs);
        set_bit(&mut inf, sx, sy, ix_obs + 1, iy_obs, iz_obs);
        let view = grid_base.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, 0.325],
                0.0,
                0.0,
                0.43,
                0.8,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "crouched braking must stay at crouched Z across i >= 1 and hit z=0.325 obstacle"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.05, 0.0, 0.455],
                0.0,
                0.0,
                0.43,
                0.8,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0,
            "standing braking must clear z=0.325 obstacle"
        );

        // Non-zero grid_from_planning_translation[2] = +0.20 m must still catch 0.675 m low beam.
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.10;
        cfg.clearance_above = 0.24;
        cfg.aabb_min = [-1.0, -1.0, 0.0];
        cfg.aabb_max = [
            -1.0 + sx as f64 * res,
            -1.0 + sy as f64 * res,
            sz as f64 * res,
        ];
        cfg.grid_from_planning_translation = [0.0, 0.0, 0.20];
        let g_shift = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let mut meas_beam = vec![0u8; meas.len()];
        let inf_beam = vec![0u8; inf.len()];
        for ix in 0..sx {
            for iy in 4..(sy - 4) {
                // Grid floor at z_grid = 0.225 (planning floor = 0.025); step at x >= 0.0 to z_grid = 0.375.
                let x = -1.0 + (ix as f64 + 0.5) * res;
                let gz = if x < 0.0 { 0.225 } else { 0.375 };
                set_bit(&mut meas_beam, sx, sy, ix, iy, (gz / res).floor() as usize);
                if (0.05..=0.65).contains(&x) {
                    set_bit(&mut meas_beam, sx, sy, ix, iy, (0.875_f64 / res).floor() as usize);
                }
            }
        }
        let v_shift = g_shift.view(ScanBitmaps {
            inflated: &inf_beam,
            measured: &meas_beam,
        });
        assert_eq!(
            v_shift.braking_occupancy_pitched(
                [-0.20, 0.0, 0.025 + 0.35],
                0.0,
                0.0,
                0.35,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            1,
            "positive grid_from_planning_translation[2] must not shrink overhead headroom check"
        );

        // 10 cm (2-voxel) scan-ring gap on Step 1 must bridge during braking (max_ring = 2).
        let (st_grid, st_inf, mut st_meas, ssx, ssy, ssz, _) = build_discrete_stair_grid(true);
        // Clear two consecutive X columns on Step 1 (ix=21..=22) in measured bits.
        for ix in 21..=22 {
            for iy in 0..ssy {
                for iz in 0..ssz {
                    let lin = (iz * ssy + iy) * ssx + ix;
                    st_meas[lin >> 3] &= !(1u8 << (lin & 7));
                }
            }
        }
        let st_view = st_grid.view(ScanBitmaps {
            inflated: &st_inf,
            measured: &st_meas,
        });
        assert_eq!(
            st_view.braking_occupancy_pitched(
                [-0.15, 0.0, 0.025 + 0.35],
                0.0,
                0.0,
                0.35,
                0.6,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0,
            "10 cm scan-ring gap on discrete stairs must bridge cleanly during braking"
        );
    }

    // Symmetric rear-cylinder 0.23 m riser lift on descent and sloped initial-column departure.
    #[test]
    fn rear_riser_lift_and_slope_depart() {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let stamp_pt = |inf: &mut [u8], meas: &mut [u8], x: f64, y: f64, z: f64| {
            stamp_pt_inflated(
                inf,
                meas,
                [sx, sy, sz],
                [ox, oy, 0.0],
                res,
                0.25,
                0.24,
                0.10,
                [x, y, z],
            );
        };
        // Step 1 at x < 0.0 (z = 0.255), lower floor at x >= 0.0 (z = 0.025).
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let z = if x < 0.0 { 0.255 } else { 0.025 };
            for iy in 4..36 {
                let y = oy + (iy as f64 + 0.5) * res;
                stamp_pt(&mut inf, &mut meas, x, y, z);
                if (-0.05..0.0).contains(&x) {
                    let mut rz = 0.025;
                    while rz < 0.255 {
                        stamp_pt(&mut inf, &mut meas, x, y, rz);
                        rz += res;
                    }
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.10;
        cfg.clearance_above = 0.24;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let h = 0.35;
        // Go2 facing +x just off the 0.23 m step: both cylinders on Floor 0, rear within 0.25 m of riser.
        assert_eq!(
            view.surface_cylinder_occupancy_pitched([0.20, 0.0, 0.025 + h], 0.0, 0.0, h),
            0,
            "symmetric rear-cylinder lift must clear Go2 descending 0.23 m step"
        );
        assert_eq!(
            view.braking_occupancy_pitched(
                [0.20, 0.0, 0.025 + h],
                0.0,
                0.0,
                h,
                0.5,
                0.0,
                0.0,
                0.2,
                1.5,
                2.0
            ),
            0
        );

        // Sloped wall departure where Z steps into (init_ix, init_iy, iz0 + 1) before exiting
        // the outermost wall column laterally along +y.
        let mut inf_s = vec![0u8; bytes];
        let mut meas_s = vec![0u8; bytes];
        for iy in 0..sy {
            let y = oy + (iy as f64 + 0.5) * res;
            let fz = (0.10 + 0.30 * (y + 1.0)).clamp(0.05, 1.20);
            let fiz = (fz / res).floor() as usize;
            for ix in 0..sx {
                set_bit(&mut meas_s, sx, sy, ix, iy, fiz);
            }
        }
        // Outermost inflated wall face ends at iy = 20 (y < 0.05); both cylinders sit at y = 0.005
        // (iy = 20) while sidestepping +y up the ramp so DDA crosses Z before exiting iy = 20.
        for ix in 0..sx {
            for iy in 0..=20 {
                for iz in 0..sz {
                    set_bit(&mut inf_s, sx, sy, ix, iy, iz);
                }
            }
        }
        let view_s = grid.view(ScanBitmaps {
            inflated: &inf_s,
            measured: &meas_s,
        });
        let start = [0.0, 0.005, 0.398 + h];
        let end = [0.0, 0.30, 0.49 + h];
        assert!(
            view_s.boundary_departure_free_surface(start, 0.0, 0.0, h, end),
            "sloped departure exiting initial wall column after Z step must succeed"
        );
        assert!(
            !view_s.boundary_departure_free_surface(start, 0.0, 0.0, h, [0.0, 0.005, 0.49 + h]),
            "pure-vertical move inside an occupied wall column must stay blocked"
        );
    }

    // escape_clear_supported & escape_ground_supported pass 12-deg ramps, near-torso shadows
    // bridged by far floor, and 0.30 m occluded floor, while vetoing unobserved cliffs & drops.
    #[test]
    fn escape_supported_ramp_and_shadow() {
        let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-2.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.cylinder_offset = 0.19;
        cfg.cylinder_radius = 0.25;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let h = 0.35;

        // 1. 12-deg ramp (tan ~ 0.213): flat target[2]=pos[2] follows ramp via escape_clear_supported.
        let inf = vec![0u8; bytes];
        let mut meas_ramp = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            let fz = (0.45 + 0.213 * x).clamp(0.025, 1.40);
            let fiz = (fz / res).floor() as usize;
            for iy in 4..36 {
                set_bit(&mut meas_ramp, sx, sy, ix, iy, fiz);
            }
        }
        let v_ramp = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_ramp,
        });
        assert!(
            v_ramp.escape_clear_supported([0.0, 0.0, 0.45 + h], 0.0, [-0.60, 0.0, 0.45 + h], h),
            "12-deg ramp recovery escape with flat target[2] must succeed"
        );

        // 2. Near-torso rear shadow (gap x in (-0.38, -0.04)) bridged by observed floor at x <= -0.40.
        let mut meas_sh = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            if x >= -0.04 || x <= -0.40 {
                for iy in 4..36 {
                    set_bit(&mut meas_sh, sx, sy, ix, iy, 12); // z = 0.625
                }
            }
        }
        let v_sh = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_sh,
        });
        let p0 = [0.0, 0.0, 0.625 + h];
        assert!(
            v_sh.escape_ground_supported(p0, [-0.22, 0.0, p0[2]], h),
            "near-torso shadow bridged by same-level floor must allow short reverse escape"
        );

        // 3. Unobserved open cliff (no floor for x < -0.02) must block 0.20 m & 0.25 m probes (no ratchet).
        let mut meas_cliff = vec![0u8; bytes];
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            if x >= -0.02 {
                for iy in 4..36 {
                    set_bit(&mut meas_cliff, sx, sy, ix, iy, 12);
                }
            }
        }
        let v_cliff = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_cliff,
        });
        assert!(!v_cliff.escape_ground_supported(p0, [-0.20, 0.0, p0[2]], h));
        assert!(!v_cliff.escape_ground_supported(p0, [-0.25, 0.0, p0[2]], h));
        assert!(!v_cliff.escape_clear_supported(p0, 0.0, [-0.25, 0.0, p0[2]], h));

        // 4. Confirmed lower drop-off (z = 0.125 below x < -0.04) blocks even if far floor exists.
        let mut meas_drop = meas_sh.clone();
        for ix in 0..sx {
            let x = ox + (ix as f64 + 0.5) * res;
            if (-0.38..-0.04).contains(&x) {
                for iy in 4..36 {
                    set_bit(&mut meas_drop, sx, sy, ix, iy, 2); // z = 0.125 (0.50 m drop)
                }
            }
        }
        let v_drop = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_drop,
        });
        assert!(
            !v_drop.escape_ground_supported(p0, [-0.22, 0.0, p0[2]], h),
            "confirmed lower surface below must veto reverse escape"
        );

        // 5. Short-range 0.30 m low-obstacle sightline occlusion is detected by ray_occluded.
        let mut meas_occ = meas_cliff.clone();
        let ix_box = ((-0.15 - ox) / res).floor() as usize;
        let iy_mid = ((0.0 - oy) / res).floor() as usize;
        for iz in 14..=17 {
            set_bit(&mut meas_occ, sx, sy, ix_box, iy_mid, iz);
        }
        let v_occ = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_occ,
        });
        assert!(v_occ.ray_occluded(p0, [-0.30, 0.0, p0[2]], h));
    }

    // Surface-layer escape_clear_supported allows short (<=0.50 m) boundary departure away from
    // an initial obstacle graze when allow_boundary_departure=1, while vetoing moves into it.
    #[test]
    fn escape_surface_layer_departure() {
        let (sx, sy, sz, res) = (60usize, 60usize, 24usize, 0.05);
        let (ox, oy) = (-1.5_f64, -1.5_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let profile = BodyProfile3d::default();
        let p0 = [0.0, 0.0, 0.20 + profile.support_height_m];
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.allow_boundary_departure = 1;
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);

        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let floor_iz = (0.20 / res) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut meas, sx, sy, ix, iy, floor_iz);
                set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
            }
        }
        // Grazing obstacle on the +y flank overlapping the start lower OBB.
        let oix = ((0.15 - ox) / res) as usize;
        let oiy = ((0.20 - oy) / res) as usize;
        for iz in (floor_iz + 2)..(floor_iz + 12) {
            set_bit(&mut obs, sx, sy, oix, oiy, iz);
        }
        let view = grid
            .view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            })
            .with_surface_layers(&sup, &obs, &kf);
        assert_ne!(view.full_body_occupancy_3d(p0, 0.0, 0.0, 0.0), 0);
        assert!(
            view.escape_clear_supported(p0, 0.0, [0.0, -0.45, p0[2]], profile.support_height_m),
            "departing away from grazing obstacle must pass"
        );
        assert!(
            !view.escape_clear_supported(p0, 0.0, [0.0, 0.45, p0[2]], profile.support_height_m),
            "moving toward grazing obstacle must remain blocked"
        );
        // Without allow_boundary_departure, starting in collision stays blocked.
        cfg.allow_boundary_departure = 0;
        let strict = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let strict_view = strict
            .view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            })
            .with_surface_layers(&sup, &obs, &kf);
        assert!(!strict_view.escape_clear_supported(
            p0,
            0.0,
            [0.0, -0.45, p0[2]],
            profile.support_height_m
        ));
    }

    // blocked_reference_span clears flat approach onto stairs and descending crest while
    // keeping 90-deg landing turns from pitching into end walls.
    #[test]
    fn blocked_span_stair_corners() {
        let h = 0.35;
        let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });

        // Descending route from upper flat landing (x >= 1.40) down 6 discrete stairs to lower landing.
        let top_z = 0.025 + 6.0 * 0.16 + h;
        let desc_route = [
            2.20,
            0.0,
            top_z,
            1.54,
            0.0,
            top_z,
            -0.14,
            0.0,
            0.025 + h,
            -0.60,
            0.0,
            0.025 + h,
        ];
        assert!(
            view.blocked_reference_span([2.10, 0.0, top_z], &desc_route, 0.05)
                .is_none(),
            "unobstructed descending crest must not trigger a false blocked span"
        );

        // Flat approach onto ascending stairs with Thunder V4 radius (0.31 m) must clear via off+r lookahead.
        let mut tv4_cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        tv4_cfg.cylinder_offset = 0.17;
        tv4_cfg.cylinder_radius = 0.31;
        tv4_cfg.clearance_below = 0.05;
        tv4_cfg.clearance_above = 0.35;
        tv4_cfg.aabb_min = [-1.0, -1.0, 0.0];
        tv4_cfg.aabb_max = [
            -1.0 + sx as f64 * res,
            -1.0 + sy as f64 * res,
            sz as f64 * res,
        ];
        let tv4_grid = ScanGrid::from_parts(&tv4_cfg, Vec::new(), Vec::new());
        let tv4_view = tv4_grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let asc_route = [
            -0.60,
            0.0,
            0.025 + 0.39,
            -0.14,
            0.0,
            0.025 + 0.39,
            1.54,
            0.0,
            0.025 + 6.0 * 0.16 + 0.39,
            2.20,
            0.0,
            0.025 + 6.0 * 0.16 + 0.39,
        ];
        assert!(
            tv4_view
                .blocked_reference_span([-0.55, 0.0, 0.025 + 0.39], &asc_route, 0.05)
                .is_none(),
            "Thunder V4 flat approach onto ascending stairs must not trigger a false blocked span"
        );

        // 90-deg landing turn onto stairs with a real wall directly beyond the turn corner at x = 0.10.
        let ix_wall = ((0.10 - (-1.0)) / res).floor() as usize;
        for iy in 14..=26 {
            for iz in 4..20 {
                set_bit(&mut meas, sx, sy, ix_wall, iy, iz);
                set_bit(&mut inf, sx, sy, ix_wall, iy, iz);
            }
        }
        let turn_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let turn_route = [
            -0.60,
            0.0,
            0.025 + h,
            -0.05,
            0.0,
            0.025 + h,
            -0.05,
            1.00,
            0.025 + 0.60 + h,
        ];
        assert!(
            turn_view
                .blocked_reference_span([-0.55, 0.0, 0.025 + h], &turn_route, 0.05)
                .is_some(),
            "90-deg landing turn must not project perpendicular stair slope past end wall"
        );
    }

    // has_lower_surface_below ignores out-of-Z-AABB goals; contains_point reports bounds;
    // ascending ray_occluded distinguishes occluded mezzanines from open mid-air.
    #[test]
    fn lower_surface_z_aabb_and_occluded() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-1.0_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        for ix in 0..sx {
            for iy in 4..36 {
                set_bit(&mut meas, sx, sy, ix, iy, 0); // Floor 1 at z = 0.025
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res]; // z in [0.0, 2.0]
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let h = 0.35;

        // Open mid-air inside Z AABB: detected as lower surface below and unoccluded.
        assert!(view.contains_point([2.0, 0.0, 1.15]));
        assert!(view.has_lower_surface_below([2.0, 0.0, 1.15], h, 0.25));
        assert!(!view.ray_occluded([0.0, 0.0, 0.35], [2.0, 0.0, 1.15], h));

        // 2nd-floor goal above local Z AABB (expected_floor_z = 2.15 > 2.0): never false-clamps to Floor 1.
        assert!(!view.contains_point([2.0, 0.0, 2.50]));
        assert!(!view.has_lower_surface_below([2.0, 0.0, 2.50], h, 0.25));

        // Mezzanine slab/stair riser occluding upward sightline from [0,0,0.35] to [2.0,0,1.55] (floor 1.20).
        let mut meas_mez = meas.clone();
        let ix_slab = ((1.20 - ox) / res).floor() as usize;
        let iy_mid = ((0.0 - oy) / res).floor() as usize;
        let iz_slab = (0.85_f64 / res).floor() as usize;
        set_bit(&mut meas_mez, sx, sy, ix_slab, iy_mid, iz_slab);
        let v_mez = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas_mez,
        });
        assert!(
            v_mez.ray_occluded([0.0, 0.0, 0.35], [2.0, 0.0, 1.55], h),
            "ascending sightline hitting mezzanine/stair slab must report occluded"
        );
    }

    // Verify single-pass braking_scale[_pitched], split braking, and u64 column bitset match exact queries.
    #[test]
    fn fast_braking_matches_bisection() {
        let (sx, sy, sz, res) = (80usize, 80usize, 40usize, 0.05);
        let (ox, oy) = (-2.0_f64, -2.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        // Flat floor at iz = 0, plus solid 0.50 m wall at x = 0.85..0.95.
        for ix in 4..76 {
            for iy in 4..76 {
                set_bit(&mut meas, sx, sy, ix, iy, 0);
            }
        }
        let ix_wall = ((0.85 - ox) / res).floor() as usize;
        for ix in ix_wall..=(ix_wall + 1) {
            for iy in 30..50 {
                for iz in 1..16 {
                    set_bit(&mut meas, sx, sy, ix, iy, iz);
                }
            }
        }
        for ix in (ix_wall - 5)..=(ix_wall + 6) {
            for iy in 25..55 {
                for iz in 0..22 {
                    set_bit(&mut inf, sx, sy, ix, iy, iz);
                }
            }
        }
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [ox, oy, 0.0];
        cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
        cfg.cylinder_offset = 0.18;
        cfg.cylinder_radius = 0.25;
        cfg.clearance_below = 0.20;
        cfg.clearance_above = 0.35;
        let preds = vec![LtScanPrediction {
            start_x: 0.45,
            start_y: 0.90,
            end_x: 0.45,
            end_y: -0.10,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.5,
        }];
        cfg.prediction_horizon_s = 1.2;

        // 1. Static pitched braking scale must yield a verified-safe scale close to bisection.
        let grid_static = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let s_fast = grid_static.braking_scale_pitched(
            bits,
            [0.0, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            1.0,
            0.0,
            0.15,
            0.15,
            1.2,
            2.0,
        );
        assert!(
            s_fast > 0.1 && s_fast < 0.95,
            "expected partial scale before wall, got {s_fast}"
        );
        assert_eq!(
            grid_static
                .braking_occupancy_pitched_split(
                    bits,
                    [0.0, 0.0, 0.375],
                    0.0,
                    0.0,
                    0.35,
                    s_fast,
                    0.0,
                    0.15 * s_fast,
                    0.15,
                    1.2,
                    2.0,
                )
                .0,
            0,
            "returned braking_scale_pitched={s_fast} must be collision-free"
        );
        // Slightly above s_fast must collide (tightness check).
        assert_ne!(
            grid_static
                .braking_occupancy_pitched_split(
                    bits,
                    [0.0, 0.0, 0.375],
                    0.0,
                    0.0,
                    0.35,
                    (s_fast + 0.08).min(1.0),
                    0.0,
                    0.15 * (s_fast + 0.08).min(1.0),
                    0.15,
                    1.2,
                    2.0,
                )
                .0,
            0,
            "braking_scale_pitched={s_fast} must not be overly conservative"
        );

        // 2. Dynamic + fused split check: static clear on short crawl, dynamic blocked on faster run.
        let grid_dyn = ScanGrid::from_parts(&cfg, Vec::new(), preds);
        let (st_occ, dn_occ) = grid_dyn.braking_occupancy_pitched_split(
            bits,
            [-0.5, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            0.8,
            0.0,
            0.0,
            0.15,
            1.0,
            2.0,
        );
        let ref_st = grid_static
            .braking_occupancy_pitched_split(
                bits,
                [-0.5, 0.0, 0.375],
                0.0,
                0.0,
                0.35,
                0.8,
                0.0,
                0.0,
                0.15,
                1.0,
                2.0,
            )
            .0;
        let ref_comb = grid_dyn.braking_occupancy_pitched(
            bits,
            [-0.5, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            0.8,
            0.0,
            0.0,
            0.15,
            1.0,
            2.0,
        );
        assert_eq!(st_occ, ref_st);
        assert_eq!(if st_occ != 0 { st_occ } else { dn_occ }, ref_comb);

        let s_dyn = grid_dyn.braking_scale_pitched(
            bits,
            [-0.5, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            1.0,
            0.0,
            0.0,
            0.15,
            1.0,
            2.0,
        );
        assert!(
            (0.0..1.0).contains(&s_dyn),
            "dynamic obstacle must reduce scale: {s_dyn}"
        );
        if s_dyn > 0.0 {
            assert_eq!(
                grid_dyn.braking_occupancy_pitched(
                    bits,
                    [-0.5, 0.0, 0.375],
                    0.0,
                    0.0,
                    0.35,
                    s_dyn,
                    0.0,
                    0.0,
                    0.15,
                    1.0,
                    2.0,
                ),
                0
            );
        }
    }

    // Column-indexed u128 bitmasks must match raw Z-major bitmap queries bit-for-bit across
    // multi-floor slabs, ramps, steps, sparse support, and pitched/rolled full-body OBBs.
    #[test]
    fn surface_layer_z_cols_exact_parity() {
        let (sx, sy, sz) = (64usize, 48usize, 80usize);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let res = 0.05;
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.6, -1.2, -0.5];
        cfg.aabb_max = [
            -1.6 + sx as f64 * res,
            -1.2 + sy as f64 * res,
            -0.5 + sz as f64 * res,
        ];
        cfg.cylinder_offset = 0.17;
        cfg.cylinder_radius = 0.31;
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
            let lin = iz * plane + iy * sx + ix;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        };
        // Ramp + multi-floor overhang + sparse gap + side obstacle boxes.
        for ix in 4usize..60 {
            let z_ramp = 10 + (ix.saturating_sub(14) / 3).min(24);
            for iy in 6..42 {
                if ix % 7 == 0 && iy % 5 == 0 {
                    continue; // sparse floor hole
                }
                set_bit(&mut sup, ix, iy, z_ramp);
                if ix >= 30 && iy >= 20 {
                    set_bit(&mut sup, ix, iy, (z_ramp + 36).min(sz - 1)); // upper floor
                }
            }
            for iz in (z_ramp + 2)..(z_ramp + 18).min(sz) {
                set_bit(&mut obs, ix, 6, iz);
                set_bit(&mut obs, ix, 41, iz);
            }
        }
        // Mid-ramp floating obstacle pillar.
        for ix in 34..38 {
            for iy in 22..27 {
                for iz in 20..36 {
                    set_bit(&mut obs, ix, iy, iz);
                }
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let raw_view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let fast_view = raw_view.with_surface_layer_cols(&sup_cols, &obs_cols);

        for ix in (8..56).step_by(3) {
            let x = -1.6 + (ix as f64 + 0.5) * res;
            for iy in (10..38).step_by(4) {
                let y = -1.2 + (iy as f64 + 0.5) * res;
                for &yaw in &[0.0_f64, 0.35, -0.62, 1.48] {
                    for &ref_z in &[0.45_f64, 0.72, 1.15, 2.25] {
                        for &pitch in &[0.0_f64, 0.28, -0.22] {
                            let q_raw = raw_view.query_4wheel_support_pitched([x, y], yaw, ref_z, pitch);
                            let q_fast = fast_view.query_4wheel_support_pitched([x, y], yaw, ref_z, pitch);
                            assert_eq!(
                                q_raw, q_fast,
                                "support mismatch at ({x:.2},{y:.2},{ref_z:.2}) yaw={yaw} pitch={pitch}"
                            );
                            let o_raw = raw_view.full_body_occupancy_3d([x, y, ref_z], yaw, pitch, 0.08);
                            let o_fast = fast_view.full_body_occupancy_3d([x, y, ref_z], yaw, pitch, 0.08);
                            assert_eq!(
                                o_raw, o_fast,
                                "obb mismatch at ({x:.2},{y:.2},{ref_z:.2}) yaw={yaw} pitch={pitch}"
                            );
                        }
                    }
                }
            }
        }

        // Non-64-aligned plane (53 x 37 = 1961), full 128 Z-layers including bit 127,
        // and exact IEEE-754 half-voxel boundaries (e.g. 0.15 / 0.05 vs 0.15 * 20.0).
        let (nsx, nsy, nsz) = (53usize, 37usize, 128usize);
        let nplane = nsx * nsy;
        let nbytes = (nplane * nsz).div_ceil(8);
        let mut ncfg = make_cfg(nsx as i32, nsy as i32, nsz as i32, res);
        ncfg.aabb_min = [-1.0, -0.9, 0.0];
        ncfg.aabb_max = [
            -1.0 + nsx as f64 * res,
            -0.9 + nsy as f64 * res,
            nsz as f64 * res,
        ];
        let ngrid = ScanGrid::from_parts(&ncfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let ninf = vec![0u8; nbytes];
        let nmeas = vec![0u8; nbytes];
        let mut nsup = vec![0u8; nbytes];
        let mut nobs = vec![0u8; nbytes];
        let nkf = vec![0u8; nbytes];
        let nset = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
            let lin = iz * nplane + iy * nsx + ix;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        };
        for ix in 2..50 {
            for iy in 2..35 {
                nset(&mut nsup, ix, iy, 2);
                nset(&mut nsup, ix, iy, 3); // adjacent layers for exact half-voxel tiebreak!
                if (ix + iy) % 3 == 0 {
                    nset(&mut nsup, ix, iy, 127); // top u128 bit
                }
                if ix == 26 && iy >= 10 && iy <= 26 {
                    nset(&mut nobs, ix, iy, 12);
                    nset(&mut nobs, ix, iy, 127);
                }
            }
        }
        let mut nsup_cols = Vec::new();
        let mut nobs_cols = Vec::new();
        build_z_cols_u128(&nsup, nsx, nsy, nsz, &mut nsup_cols);
        build_z_cols_u128(&nobs, nsx, nsy, nsz, &mut nobs_cols);
        assert_eq!(nsup_cols.len(), nplane);
        let nraw = ngrid
            .view(ScanBitmaps { inflated: &ninf, measured: &nmeas })
            .with_surface_layers(&nsup, &nobs, &nkf);
        let nfast = nraw.with_surface_layer_cols(&nsup_cols, &nobs_cols);
        let sh = BodyProfile3d::default().support_height_m;
        // Exact half-voxel targets (0.15 m -> 0.15/0.05 - 0.5 = 2.5) and top bit 127 (6.375 m).
        for &floor_z in &[0.15_f64, 0.175, 6.375] {
            let rz = floor_z + sh;
            for ix in (8..44).step_by(5) {
                let x = -1.0 + (ix as f64 + 0.5) * res;
                for iy in (8..30).step_by(5) {
                    let y = -0.9 + (iy as f64 + 0.5) * res;
                    for &yaw in &[0.0_f64, 0.42] {
                        assert_eq!(
                            nraw.query_4wheel_support_pitched([x, y], yaw, rz, 0.0),
                            nfast.query_4wheel_support_pitched([x, y], yaw, rz, 0.0),
                            "non-aligned half-voxel support mismatch at z={floor_z}"
                        );
                        assert_eq!(
                            nraw.full_body_occupancy_3d([x, y, rz], yaw, 0.12, -0.05),
                            nfast.full_body_occupancy_3d([x, y, rz], yaw, 0.12, -0.05),
                            "non-aligned obb mismatch at z={floor_z}"
                        );
                    }
                }
            }
        }

        // sz > 128 must clear column index and cleanly fall back to raw bitmap queries.
        let mut over_cols = vec![1u128; 16];
        build_z_cols_u128(&nsup, 16, 16, 136, &mut over_cols);
        assert!(over_cols.is_empty(), "sz > 128 must not populate truncated u128 columns");
    }

    // `blocked_reference_span` uses classified obstacle layers when attached (ignoring raw
    // inflated tread voxels) while still blocking real obstacles and raw fallback without layers.
    #[test]
    fn blocked_ref_span_uses_obs_layers() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, -0.20];
        cfg.aabb_max = [3.0, 1.0, 1.80];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let fz = grid.axes[2].index(0.025) as usize;
        for ix in 0..sx {
            for iy in 6..34 {
                set_bit(&mut sup, sx, sy, ix, iy, fz);
            }
        }
        // Raw inflated block at x=1.0 m representing stair tread smear (absent from obstacle_bits).
        let bx = grid.axes[0].index(1.0) as usize;
        for iy in 14..26 {
            for iz in fz..(fz + 10) {
                set_bit(&mut inf, sx, sy, bx, iy, iz);
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let route = [0.0, 0.0, 0.025 + profile.support_height_m, 1.8, 0.0, 0.025 + profile.support_height_m];
        let raw_view = grid.view(bits);
        assert!(
            raw_view.blocked_reference_span([0.0, 0.0, 0.025 + profile.support_height_m], &route, res).is_some(),
            "raw fallback without surface layers must still flag inflated voxels"
        );
        let layer_view = raw_view.with_surface_layers(&sup, &obs, &kf);
        assert!(
            layer_view.blocked_reference_span([0.0, 0.0, 0.025 + profile.support_height_m], &route, res).is_none(),
            "classified clean tread must not trigger blocked_reference_span"
        );
        set_bit(&mut obs, sx, sy, bx, 20, fz + 8);
        let obs_view = raw_view.with_surface_layers(&sup, &obs, &kf);
        assert!(
            obs_view.blocked_reference_span([0.0, 0.0, 0.025 + profile.support_height_m], &route, res).is_some(),
            "real obstacle in obstacle_bits must trigger blocked_reference_span"
        );
    }

    // Flat approach into a rising stair bridges a short occluded riser shadow when confirmed
    // rising support lies ahead, while drop-off air and obstacles strictly stop braking.
    #[test]
    fn braking_bridges_rising_stair_shadow() {
        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, -0.20];
        cfg.aabb_max = [3.0, 1.0, 1.80];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let f0 = grid.axes[2].index(0.025) as usize;
        let s1 = grid.axes[2].index(0.225) as usize;
        let s2 = grid.axes[2].index(0.425) as usize;
        for iy in 8..32 {
            for ix in 0..=26 {
                set_bit(&mut sup, sx, sy, ix, iy, f0);
                // Real LiDAR room air directly above the floor (iz = f0 + 1..) must not veto.
                for iz in (f0 + 1)..(f0 + 12) {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
            // Short occluded riser shadow in x in (0.35, 0.55) before rising treads.
            for ix in 31..=38 {
                set_bit(&mut sup, sx, sy, ix, iy, s1);
                for iz in (s1 + 1)..(s1 + 12) {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
            for ix in 39..60 {
                set_bit(&mut sup, sx, sy, ix, iy, s2);
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let start = [0.0, 0.0, 0.025 + profile.support_height_m];
        let v_ok = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(v_ok.rising_tread_ahead(start, 0.0, 0.0, 0.60).is_some());
        assert_eq!(
            v_ok.braking_occupancy_full_body(start, 0.0, 0.0, profile.support_height_m, 0.5, 0.0, 0.0, 0.15, 1.0, 2.0),
            0,
            "short occluded shadow ahead of verified rising stair must stay clear"
        );

        // Confirmed known_free drop-off inside the gap must block both helper and braking.
        for iy in 8..32 {
            for iz in (f0 - 4)..=f0 {
                set_bit(&mut kf, sx, sy, 29, iy, iz);
            }
        }
        let v_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(v_drop.rising_tread_ahead(start, 0.0, 0.0, 0.60).is_none());
        assert_eq!(
            v_drop.braking_occupancy_full_body(start, 0.0, 0.0, profile.support_height_m, 0.5, 0.0, 0.0, 0.15, 1.0, 2.0),
            1,
            "drop-off known_free in riser gap must remain blocked"
        );

        // Real obstacle voxel on rising tread (x = 0.65 m, inside the true pitched stopping bumper
        // at x = 0.69 m for x_end = 0.20 m, pitch = 0.245 rad) must still stop braking.
        kf.fill(0);
        let wx = grid.axes[0].index(0.65) as usize;
        for iy in 14..26 {
            for iz in s1..(s1 + 12) {
                set_bit(&mut obs, sx, sy, wx, iy, iz);
            }
        }
        let v_wall = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            v_wall.braking_occupancy_full_body(start, 0.0, 0.0, profile.support_height_m, 0.5, 0.0, 0.0, 0.15, 1.0, 2.0),
            1,
            "real obstacle on rising stair must still stop braking"
        );
    }

    // Ascending Step 1 (+16 cm) must not snap front wheels back to flat floor, and descending
    // stairs with open-air known_free above Step -2 must report negative pitch + Supported.
    #[test]
    fn stair_ascend_pitch_and_descend_support() {
        let (sx, sy, sz, res) = (64usize, 32usize, 32usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.6, -1.28, -0.80];
        cfg.aabb_max = [3.52, 1.28, 1.76];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // 1. Ascending: flat floor x < 0.34 m at z = 0.04, Step 1 x >= 0.34 m at z = 0.20 (+16 cm).
        // Front wheels at x = +wheelbase_half_m (~0.384 m) sit 1 cell onto Step 1.
        let mut sup_up = vec![0u8; bytes];
        let kf_up = vec![0u8; bytes];
        let z0 = grid.axes[2].index(0.04) as usize;
        let z1 = grid.axes[2].index(0.20) as usize;
        for ix in 0..sx {
            let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let iz = if wx < 0.34 { z0 } else { z1 };
            for iy in 4..28 {
                set_bit(&mut sup_up, sx, sy, ix, iy, iz);
            }
        }
        let v_up = grid.view(bits).with_surface_layers(&sup_up, &obs, &kf_up);
        let sp_up = match v_up.query_4wheel_support_pitched(
            [0.0, 0.0],
            0.0,
            0.04 + profile.support_height_m,
            0.0,
        ) {
            SupportQuery::Supported(sp) => sp,
            other => panic!("ascending Step 1 must be Supported, got {other:?}"),
        };
        assert!(
            sp_up.pitch > 0.14,
            "3x3 tire-patch search must not snap ascending Step 1 front wheels back to flat: pitch={:.3}",
            sp_up.pitch
        );

        // 2. Descending: flat landing x < 0.16 at z = 0.04, Step -1 [0.16, 0.44) at -0.13,
        // Step -2 [0.44, 0.80) at -0.30, Step -3 x >= 0.80 at -0.47, with downward LiDAR
        // known_free in open air directly above Steps -1..-3.
        let mut sup_dn = vec![0u8; bytes];
        let mut kf_dn = vec![0u8; bytes];
        for ix in 0..sx {
            let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_s = if wx < 0.16 {
                0.04
            } else if wx < 0.44 {
                -0.13
            } else if wx < 0.80 {
                -0.30
            } else {
                -0.47
            };
            let iz_s = grid.axes[2].index(z_s).clamp(0, sz as i64 - 1) as usize;
            for iy in 4..28 {
                set_bit(&mut sup_dn, sx, sy, ix, iy, iz_s);
                for iz in (iz_s + 1)..(iz_s + 8).min(sz) {
                    set_bit(&mut kf_dn, sx, sy, ix, iy, iz);
                }
            }
        }
        let v_dn = grid.view(bits).with_surface_layers(&sup_dn, &obs, &kf_dn);
        let base_dn = [0.0, 0.0, 0.04 + profile.support_height_m];
        let p_dn = v_dn.estimate_forward_pitch(base_dn, 0.0, profile.support_height_m);
        assert!(
            p_dn < -0.15,
            "descending stair crest must estimate negative nose-down pitch, got {p_dn:.3}"
        );
        // Front wheels reaching Step -2 (robot at x = 0.12 -> front wheel x = 0.50 on Step -2)
        // must stay Supported even with ref_pitch = 0.0 and room-air known_free above Step -2.
        let q_dn = v_dn.query_4wheel_support_pitched(
            [0.12, 0.0],
            0.0,
            0.04 + profile.support_height_m,
            0.0,
        );
        assert!(
            matches!(q_dn, SupportQuery::Supported(sp) if sp.pitch < -0.15),
            "descending Step -2 with open-air known_free above tread must stay Supported, got {q_dn:?}"
        );
    }

    // Sparse outdoor pinholes and rising-ramp room air must not trigger false cliff blocks,
    // while real 3x3 pits, full-width trenches, cliffs, and pierced floating decks stay Blocked.
    #[test]
    fn sparse_pinhole_and_ramp_support() {
        let (sx, sy, sz, res) = (64usize, 48usize, 32usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -1.28];
        cfg.aabb_max = [2.56, 1.92, 1.28];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let fz = grid.axes[2].index(0.04) as usize;
        let base_z = 0.04 + profile.support_height_m;

        let make_floor = || {
            let mut sup = vec![0u8; bytes];
            for iy in 4..44 {
                for ix in 4..60 {
                    set_bit(&mut sup, sx, sy, ix, iy, fz);
                }
            }
            sup
        };
        let clear_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
            let lin = (iz * sy + iy) * sx + ix;
            buf[lin >> 3] &= !(1u8 << (lin & 7));
        };

        // 1. Clean 1-cell sparse ring gap (no downward drop-off kf) recovers via 3x3 tire patch,
        // while downward drop-off kf below solid ground in a 2x2 void strictly blocks.
        let mut sup = make_floor();
        let mut kf = vec![0u8; bytes];
        let fl_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
        clear_bit(&mut sup, fl_x, fl_y, fz);
        let rl_x = grid.axes[0].index(-profile.wheelbase_half_m) as usize;
        let view_clean = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(
            matches!(
                view_clean.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
                SupportQuery::Supported(_)
            ),
            "clean 1-cell ring gap without downward drop kf must stay Supported"
        );
        for dy in 0..2 {
            for dx in 0..2 {
                clear_bit(&mut sup, fl_x + dx, fl_y + dy, fz);
                for iz in (fz - 5)..=(fz - 1) {
                    set_bit(&mut kf, sx, sy, fl_x + dx, fl_y + dy, iz);
                }
            }
        }
        let view_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "downward drop-off kf beneath 2x2 hole on solid ground must return Blocked"
        );

        // 2. Rising ramp: front wheels sit +24 cm higher with room-air kf below them, while a
        // lower flat-ground rear wheel has a 1x1 grazing gap; elevated wheel air must not flip
        // the lower flat wheel into floating-slab rejection.
        let mut sup_ramp = vec![0u8; bytes];
        let mut kf_ramp = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..60 {
                let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
                let iz = if wx >= 0.16 { fz + 3 } else { fz };
                set_bit(&mut sup_ramp, sx, sy, ix, iy, iz);
                if wx >= 0.16 {
                    // Normal room air beneath elevated ramp section.
                    for kz in (fz - 4)..=(fz - 1) {
                        set_bit(&mut kf_ramp, sx, sy, ix, iy, kz);
                    }
                }
            }
        }
        clear_bit(&mut sup_ramp, rl_x, fl_y, fz);
        set_bit(&mut kf_ramp, sx, sy, rl_x, fl_y, fz);
        let v_ramp = grid.view(bits).with_surface_layers(&sup_ramp, &obs, &kf_ramp);
        assert!(
            matches!(
                v_ramp.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
                SupportQuery::Supported(_)
            ),
            "elevated ramp wheel air must not falsely block lower flat-ground wheel"
        );

        // 3. Real 3x3 pit (24x24 cm) with known_free below stays Blocked.
        let mut sup_pit = make_floor();
        let mut kf_pit = vec![0u8; bytes];
        for dy in 0..3 {
            for dx in 0..3 {
                clear_bit(&mut sup_pit, fl_x + dx - 1, fl_y + dy - 1, fz);
                for iz in (fz - 5)..=fz {
                    set_bit(&mut kf_pit, sx, sy, fl_x + dx - 1, fl_y + dy - 1, iz);
                }
            }
        }
        let v_pit = grid.view(bits).with_surface_layers(&sup_pit, &obs, &kf_pit);
        assert_eq!(
            v_pit.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "3x3 pit with known_free below must remain Blocked"
        );

        // 4. Real 1-cell full-width trench with observed lower floor and known_free below stays Blocked.
        let mut sup_trench = make_floor();
        let mut meas_trench = vec![0u8; bytes];
        let mut kf_trench = vec![0u8; bytes];
        for iy in 0..sy {
            clear_bit(&mut sup_trench, fl_x, iy, fz);
            set_bit(&mut meas_trench, sx, sy, fl_x, iy, fz - 6);
            for iz in (fz - 5)..=(fz - 1) {
                set_bit(&mut kf_trench, sx, sy, fl_x, iy, iz);
            }
        }
        let bits_trench = ScanBitmaps { inflated: &inf, measured: &meas_trench };
        let v_trench = grid.view(bits_trench).with_surface_layers(&sup_trench, &obs, &kf_trench);
        assert_eq!(
            v_trench.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "1-cell full-width trench with observed trench bottom and known_free below must remain Blocked"
        );

        // 5. Real cliff edge (support terminates at x >= fl_x) stays Blocked.
        let mut sup_cliff = make_floor();
        let mut kf_cliff = vec![0u8; bytes];
        for iy in 0..sy {
            for ix in fl_x..sx {
                clear_bit(&mut sup_cliff, ix, iy, fz);
                for iz in (fz - 6)..=fz {
                    set_bit(&mut kf_cliff, sx, sy, ix, iy, iz);
                }
            }
        }
        let v_cliff = grid.view(bits).with_surface_layers(&sup_cliff, &obs, &kf_cliff);
        assert_eq!(
            v_cliff.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "real cliff drop-off must remain Blocked"
        );

        // 6. Floating elevated slab (all observed wheels over multi-cell air) with 1x1 pierced
        // hole stays Blocked.
        let mut sup_deck = make_floor();
        let mut kf_deck = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..60 {
                for iz in (fz - 8)..=(fz - 4) {
                    set_bit(&mut kf_deck, sx, sy, ix, iy, iz);
                }
            }
        }
        clear_bit(&mut sup_deck, fl_x, fl_y, fz);
        set_bit(&mut kf_deck, sx, sy, fl_x, fl_y, fz);
        let v_deck = grid.view(bits).with_surface_layers(&sup_deck, &obs, &kf_deck);
        assert_eq!(
            v_deck.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "1x1 pierced opening in floating deck must remain Blocked"
        );
    }

    // Quantized 8 cm voxel terraces, isolated 1-cell bumps, and 18 deg ramps must yield smooth
    // roll/pitch without 0.40-0.57 rad spikes while preserving sharp steps and side curbs.
    #[test]
    fn quantized_8cm_ramp_smooth_angles() {
        let (sx, sy, sz, res) = (64usize, 48usize, 40usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -1.28];
        cfg.aabb_max = [2.56, 1.92, 1.92];
        let profile = BodyProfile3d {
            support_height_m: 0.35,
            upper_half_length_m: 0.38,
            upper_half_width_m: 0.18,
            upper_clearance_below_m: 0.10,
            upper_clearance_above_m: 0.24,
            lower_half_length_m: 0.38,
            lower_half_width_m: 0.16,
            wheel_ground_margin_m: 0.06,
            wheelbase_half_m: 0.25,
            track_half_m: 0.14,
            max_step_height_m: 0.25,
            max_climb_pitch_rad: 0.75,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let fz = grid.axes[2].index(0.04) as usize;
        let base_z = 0.04 + profile.support_height_m;
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

        // 1. Flat road with a 1-voxel lateral terrace along y = 0 reports exact physical roll
        // atan(0.08 / 0.28) = 0.278 rad without artificial track widening outside the wheels.
        let mut sup_terrace = vec![0u8; bytes];
        for iy in 4..44 {
            let wy = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
            let iz = if wy >= 0.0 { fz + 1 } else { fz };
            for ix in 4..60 {
                set_bit(&mut sup_terrace, sx, sy, ix, iy, iz);
            }
        }
        build_z_cols_u128(&sup_terrace, sx, sy, sz, &mut sup_cols);
        let v_raw = grid.view(bits).with_surface_layers(&sup_terrace, &obs, &kf);
        let v_fast = v_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        let q_t = v_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0);
        assert_eq!(q_t, v_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0));
        match q_t {
            SupportQuery::Supported(sp) => {
                let expected_roll = (0.08_f64 / 0.28).atan();
                assert!(
                    (sp.roll - expected_roll).abs() < 0.03 && sp.pitch.abs() < 0.05,
                    "1-voxel lateral terrace must match true physical roll {expected_roll:.3}: {sp:?}"
                );
            }
            other => panic!("expected Supported on 1-voxel terrace, got {other:?}"),
        }

        // 2. Isolated 1-cell upward noise bump (+0.16 m) under FL on flat road must be filtered.
        let mut sup_bump = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..60 {
                set_bit(&mut sup_bump, sx, sy, ix, iy, fz);
            }
        }
        let fl_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
        let clear_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
            let lin = (iz * sy + iy) * sx + ix;
            buf[lin >> 3] &= !(1u8 << (lin & 7));
        };
        clear_bit(&mut sup_bump, fl_x, fl_y, fz);
        set_bit(&mut sup_bump, sx, sy, fl_x, fl_y, fz + 2);
        let v_bump = grid.view(bits).with_surface_layers(&sup_bump, &obs, &kf);
        match v_bump.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0) {
            SupportQuery::Supported(sp) => {
                assert!(
                    sp.roll.abs() < 0.06 && sp.pitch.abs() < 0.06,
                    "isolated 1-cell bump must not spike roll/pitch: {sp:?}"
                );
            }
            other => panic!("expected Supported on 1-cell bump, got {other:?}"),
        }

        // 3. Quantized 18 deg continuous ramp (tan = 0.3249, true pitch = 0.314 rad) across
        // all sub-voxel X phases stays smooth without 0.50-0.57 rad spikes.
        let mut sup_ramp = vec![0u8; bytes];
        let slope = 18.0_f64.to_radians().tan();
        for ix in 4..60 {
            let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_exact = 0.04 + wx * slope;
            let iz = ((z_exact - cfg.aabb_min[2]) / res)
                .floor()
                .clamp(0.0, (sz - 1) as f64) as usize;
            for iy in 4..44 {
                set_bit(&mut sup_ramp, sx, sy, ix, iy, iz);
            }
        }
        build_z_cols_u128(&sup_ramp, sx, sy, sz, &mut sup_cols);
        let vr_raw = grid.view(bits).with_surface_layers(&sup_ramp, &obs, &kf);
        let vr_fast = vr_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        for k in -5..=5_isize {
            let x = k as f64 * 0.08;
            let rz = 0.04 + x * slope + profile.support_height_m;
            let qr = vr_raw.query_4wheel_support_pitched([x, 0.0], 0.0, rz, 0.0);
            assert_eq!(qr, vr_fast.query_4wheel_support_pitched([x, 0.0], 0.0, rz, 0.0));
            match qr {
                SupportQuery::Supported(sp) => {
                    assert!(
                        (0.20..=0.42).contains(&sp.pitch) && sp.roll.abs() < 0.05,
                        "quantized 18 deg ramp spiked at x={x:.2}: {sp:?}"
                    );
                }
                other => panic!("expected Supported on 18 deg ramp at x={x:.2}, got {other:?}"),
            }
        }

        // 4. Discrete +0.16 m step keeps exact step pitch and 0.24 m side curb still blocks.
        let mut sup_step = vec![0u8; bytes];
        let mut sup_curb = vec![0u8; bytes];
        for iy in 4..44 {
            let wy = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
            for ix in 4..60 {
                let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
                set_bit(&mut sup_step, sx, sy, ix, iy, if wx >= 0.12 { fz + 2 } else { fz });
                set_bit(&mut sup_curb, sx, sy, ix, iy, if wy >= 0.0 { fz + 3 } else { fz });
            }
        }
        let v_step = grid.view(bits).with_surface_layers(&sup_step, &obs, &kf);
        match v_step.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0) {
            SupportQuery::Supported(sp) => {
                assert!(sp.pitch > 0.25, "discrete 16 cm step pitch must stay sharp: {sp:?}");
            }
            other => panic!("expected Supported on 16 cm step, got {other:?}"),
        }
        let v_curb = grid.view(bits).with_surface_layers(&sup_curb, &obs, &kf);
        assert_eq!(
            v_curb.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "real 24 cm lateral curb must still return Blocked"
        );
    }

    // 8 cm full-body OBB must clear ankle-height (6-8 cm) noise, +0.63 m overhead trim, and
    // side handrails past 0.205 m while strictly blocking >= 20 cm boxes, walls, and +0.48 m beams.
    #[test]
    fn ankle_and_trim_obb_clearance() {
        let (sx, sy, sz, res) = (64usize, 48usize, 40usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -1.28];
        cfg.aabb_max = [2.56, 1.92, 1.92];
        let profile = BodyProfile3d {
            support_height_m: 0.35,
            upper_half_length_m: 0.38,
            upper_half_width_m: 0.18,
            upper_clearance_below_m: 0.10,
            upper_clearance_above_m: 0.24,
            lower_half_length_m: 0.38,
            lower_half_width_m: 0.16,
            wheel_ground_margin_m: 0.06,
            wheelbase_half_m: 0.25,
            track_half_m: 0.14,
            max_step_height_m: 0.25,
            max_climb_pitch_rad: 0.75,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let fz = grid.axes[2].index(0.04) as usize;
        for iy in 4..44 {
            for ix in 4..60 {
                set_bit(&mut sup, sx, sy, ix, iy, fz);
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let mut sup_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        // Robot at gz = +0.055 m (base_z = +0.405 m), matching indoor_two_floor lobby geometry.
        let robot = [0.0, -0.015, 0.405];
        let cx = grid.axes[0].index(0.16) as usize;
        let cy = grid.axes[1].index(0.0) as usize;

        let check_obs_grid = |g: &ScanGrid, obs: &[u8], expected: i32, msg: &str| {
            let mut obs_cols = Vec::new();
            build_z_cols_u128(obs, sx, sy, sz, &mut obs_cols);
            let raw = g.view(bits).with_surface_layers(&sup, obs, &kf);
            let fast = raw.with_surface_layer_cols(&sup_cols, &obs_cols);
            let o_raw = raw.full_body_occupancy_3d(robot, 0.0, 0.0, 0.0);
            let o_fast = fast.full_body_occupancy_3d(robot, 0.0, 0.0, 0.0);
            assert_eq!(o_raw, o_fast, "z_cols parity mismatch: {msg}");
            assert_eq!(o_raw, expected, "{msg}");
        };
        let check_obs = |obs: &[u8], expected: i32, msg: &str| {
            check_obs_grid(&grid, obs, expected, msg);
        };

        // 1. Coarse 8 cm obstacle at iz = fz + 1 (z in [0.08, 0.16]) covers up to 16 cm low curb
        // so conservative coarse SAT blocks, while sub-voxel hit_bounds skirting (z <= 0.105) clears.
        let mut obs_ankle = vec![0u8; bytes];
        set_bit(&mut obs_ankle, sx, sy, cx, cy, fz + 1);
        check_obs(&obs_ankle, 1, "coarse 16 cm low curb voxel must not slip under ankle_margin");
        let skirt_hit = LtNavAabb {
            center: LtNavVec3 { x: 0.20, y: 0.04, z: 0.095 },
            half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.01 },
        };
        let grid_skirt = grid.clone().with_hit_bounds(Arc::new(
            NavTerrain::from_hit_bounds(&[skirt_hit], res).unwrap(),
        ));
        check_obs_grid(&grid_skirt, &obs_ankle, 0, "sub-voxel hit_bounds skirting below ankle_margin must clear");

        // 2. Overhead trim in coarse voxel [0.64, 0.72] overlaps 0.645 m coarsely, clears with hit_bounds at 0.68 m.
        let mut obs_trim = vec![0u8; bytes];
        set_bit(&mut obs_trim, sx, sy, cx, cy, fz + 8);
        let trim_hit = LtNavAabb {
            center: LtNavVec3 { x: 0.20, y: 0.04, z: 0.68 },
            half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.01 },
        };
        let grid_trim = grid.clone().with_hit_bounds(Arc::new(
            NavTerrain::from_hit_bounds(&[trim_hit], res).unwrap(),
        ));
        check_obs_grid(&grid_trim, &obs_trim, 0, "hit_bounds overhead trim above upper_clearance_above must clear");

        // 3. Side 2 cm handrail at y = +0.20 m inside coarse voxel [0.16, 0.24] clears with hit_bounds.
        let mut obs_rail = vec![0u8; bytes];
        let rail_y = grid.axes[1].index(0.20) as usize;
        set_bit(&mut obs_rail, sx, sy, cx, rail_y, fz + 6);
        let rail_hit = LtNavAabb {
            center: LtNavVec3 { x: 0.20, y: 0.20, z: 0.52 },
            half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.01 },
        };
        let grid_rail = grid.clone().with_hit_bounds(Arc::new(
            NavTerrain::from_hit_bounds(&[rail_hit], res).unwrap(),
        ));
        check_obs_grid(&grid_rail, &obs_rail, 0, "hit_bounds 2 cm side handrail outside upper_half_width must clear");

        // 4. Real 20 cm box (iz = 18, z = +0.20 m) blocks lower OBB.
        let mut obs_box = vec![0u8; bytes];
        set_bit(&mut obs_box, sx, sy, cx, cy, fz + 2);
        check_obs(&obs_box, 1, "real 20 cm box must block lower OBB");

        // 5. Real +0.48 m low overhang (iz = 22, z = +0.52 m) blocks upper OBB.
        let mut obs_beam = vec![0u8; bytes];
        set_bit(&mut obs_beam, sx, sy, cx, cy, fz + 6);
        check_obs(&obs_beam, 1, "real +0.48 m low overhang beam must block upper OBB");
    }

    // Sparse 0.40 m outdoor gap with grazing known-free returns Unobserved (and downhill
    // recovered sparse road returns Supported), while real 0.50 m drops and cliffs stay Blocked.
    #[test]
    fn sparse_outdoor_gap_vs_real_drop() {
        let (sx, sy, sz, res) = (64usize, 48usize, 32usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -1.28];
        cfg.aabb_max = [2.56, 1.92, 1.28];
        let profile = BodyProfile3d {
            support_height_m: 0.35,
            upper_half_length_m: 0.38,
            upper_half_width_m: 0.18,
            upper_clearance_below_m: 0.10,
            upper_clearance_above_m: 0.24,
            lower_half_length_m: 0.38,
            lower_half_width_m: 0.16,
            wheel_ground_margin_m: 0.06,
            wheelbase_half_m: 0.25,
            track_half_m: 0.14,
            max_step_height_m: 0.25,
            max_climb_pitch_rad: 0.75,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let fz = grid.axes[2].index(0.04) as usize;
        let base_z = 0.04 + profile.support_height_m;
        let fl_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

        // 1. Clean 0.40 m (5-cell) outdoor gap without downward drop-off kf returns Unobserved;
        // downward drop-off kf below drop_tol strictly returns Blocked.
        let mut sup_gap = vec![0u8; bytes];
        let kf_empty = vec![0u8; bytes];
        let mut kf_gap = vec![0u8; bytes];
        let meas_empty = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..60 {
                if ix < fl_x - 2 || ix > fl_x + 2 {
                    set_bit(&mut sup_gap, sx, sy, ix, iy, fz);
                }
            }
        }
        set_bit(&mut kf_gap, sx, sy, fl_x, fl_y, fz - 4);
        let mut sup_cols = Vec::new();
        build_z_cols_u128(&sup_gap, sx, sy, sz, &mut sup_cols);
        let bits_empty = ScanBitmaps { inflated: &inf, measured: &meas_empty };
        let v_gap_raw = grid.view(bits_empty).with_surface_layers(&sup_gap, &obs, &kf_empty);
        let v_gap_fast = v_gap_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        let q_gap = v_gap_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0);
        assert_eq!(q_gap, v_gap_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0));
        assert_eq!(
            q_gap,
            SupportQuery::Unobserved,
            "unobserved 0.40 m outdoor gap without downward drop-off kf must return Unobserved"
        );
        let v_kf_drop = grid.view(bits_empty).with_surface_layers(&sup_gap, &obs, &kf_gap);
        assert_eq!(
            v_kf_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "downward drop-off kf below drop_tol inside wide gap must return Blocked"
        );

        // 2. Real 0.50 m drop inside the same 0.40 m gap (observed lower surface at fz - 6)
        // must immediately return Blocked.
        let mut meas_drop = vec![0u8; bytes];
        set_bit(&mut meas_drop, sx, sy, fl_x, fl_y, fz - 6);
        let bits_drop = ScanBitmaps { inflated: &inf, measured: &meas_drop };
        let v_drop = grid
            .view(bits_drop)
            .with_surface_layers(&sup_gap, &obs, &kf_gap)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        assert_eq!(
            v_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "real 0.50 m observed lower floor inside gap must remain Blocked"
        );

        // 3. Downhill sparse road (-0.16 m) where FL misses center, 3x3 recovers downhill road,
        // and sky-air known-free sits above the recovered road -> Supported.
        let mut sup_dn = vec![0u8; bytes];
        let mut kf_dn = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..60 {
                let iz = if ix >= fl_x - 1 { fz - 2 } else { fz };
                if ix != fl_x || iy != fl_y {
                    set_bit(&mut sup_dn, sx, sy, ix, iy, iz);
                }
            }
        }
        for iz in (fz - 1)..=(fz + 6) {
            set_bit(&mut kf_dn, sx, sy, fl_x, fl_y, iz);
        }
        let v_dn = grid.view(bits_empty).with_surface_layers(&sup_dn, &obs, &kf_dn);
        assert!(
            matches!(
                v_dn.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
                SupportQuery::Supported(_)
            ),
            "downhill sparse road with sky air above recovered height must stay Supported"
        );

        // 4. Real cliff (no continuing ground ahead) even with 1 grazing kf cell stays Blocked.
        let mut sup_cliff = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..(fl_x - 1) {
                set_bit(&mut sup_cliff, sx, sy, ix, iy, fz);
            }
        }
        let v_cliff = grid.view(bits_empty).with_surface_layers(&sup_cliff, &obs, &kf_gap);
        assert_eq!(
            v_cliff.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "real cliff edge without continuing road must remain Blocked"
        );
    }

    // Elevated 1.48 m landing with 1-cell hole and room air underneath [0.92..1.40] stays
    // Supported, while stepping past the deck edge where known_free pierces 1.48 m stays Blocked.
    #[test]
    fn elevated_landing_slab_vs_edge_drop() {
        let (sx, sy, sz, res) = (64usize, 48usize, 40usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -0.80];
        cfg.aabb_max = [2.56, 1.92, 2.40];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // Slab voxel at z = 1.48 m (iz = 28 -> center -0.80 + 28.5*0.08 = 1.48 m),
        // room air underneath at [0.92..1.40] (iz = 21..=27) and above at [1.56..1.96].
        let slab_iz = grid.axes[2].index(1.48) as usize;
        let fr_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fr_y = grid.axes[1].index(-profile.track_half_m) as usize;
        let mut sup = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..=fr_x {
                for iz in (slab_iz - 7)..slab_iz {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
                for iz in (slab_iz + 1)..(slab_iz + 5).min(sz) {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
                if ix != fr_x || iy != fr_y {
                    set_bit(&mut sup, sx, sy, ix, iy, slab_iz);
                }
            }
        }
        // Climbing onto 1.48 m landing from ref_z = 1.43 m (5 cm below slab center): FR has
        // center_hit = None, nb3x3 = [1.48, 1.48, 1.48], under-slab air [0.92..1.40] only.
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
        let v_exact = grid
            .view(bits)
            .with_surface_layers(&sup, &obs, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        let v_cache = v_exact.with_support_cache(&cache);
        let ref_base_z = 1.43 + profile.support_height_m;
        assert!(
            matches!(
                v_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, 0.0),
                SupportQuery::Supported(_)
            ),
            "elevated 1.48 m landing with under-slab air [0.92..1.40] must stay Supported (exact)"
        );
        assert!(
            matches!(
                v_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, 0.0),
                SupportQuery::Supported(_)
            ),
            "elevated 1.48 m landing with under-slab air [0.92..1.40] must stay Supported (cache)"
        );

        // Stepping past the deck edge where known_free pierces 1.48 m slab plane -> Blocked.
        let mut kf_edge = kf.clone();
        for iy in 4..44 {
            for ix in (fr_x + 1)..60 {
                for iz in (slab_iz - 7)..=(slab_iz + 2) {
                    set_bit(&mut kf_edge, sx, sy, ix, iy, iz);
                }
            }
        }
        set_bit(&mut kf_edge, sx, sy, fr_x, fr_y, slab_iz);
        let cache_edge = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf_edge);
        let v_edge_exact = grid
            .view(bits)
            .with_surface_layers(&sup, &obs, &kf_edge)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        let v_edge_cache = v_edge_exact.with_support_cache(&cache_edge);
        assert_eq!(
            v_edge_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, 0.0),
            SupportQuery::Blocked,
            "pierced elevated deck opening/edge must stay Blocked (exact)"
        );
        assert_eq!(
            v_edge_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, 0.0),
            SupportQuery::Blocked,
            "pierced elevated deck opening/edge must stay Blocked (cache)"
        );
        assert_eq!(
            v_edge_exact.query_4wheel_support_pitched([0.16, 0.0], 0.0, ref_base_z, 0.0),
            SupportQuery::Blocked,
            "stepping off floating deck edge must stay Blocked (exact)"
        );
        assert_eq!(
            v_edge_cache.query_4wheel_support_pitched([0.16, 0.0], 0.0, ref_base_z, 0.0),
            SupportQuery::Blocked,
            "stepping off floating deck edge must stay Blocked (cache)"
        );
    }

    // Sparse outdoor/ramp holes (kf=3, lower=false, has_across=true) never falsely block,
    // 2-wheel sparse horizon reaches 1.50 m, while lower-floor pits/trenches & cliffs stay Blocked.
    #[test]
    fn sparse_outdoor_hole_vs_pit_and_cliff() {
        let (sx, sy, sz, res) = (80usize, 48usize, 32usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -1.28];
        cfg.aabb_max = [3.84, 1.92, 1.28];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas_empty = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let bits_empty = ScanBitmaps { inflated: &inf, measured: &meas_empty };
        let fz = grid.axes[2].index(0.04) as usize;
        let base_z = 0.04 + profile.support_height_m;
        let fl_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
        let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

        // 1. Clean 1-cell sparse ring gap (no downward drop kf) recovers via 3x3 tire patch -> Supported.
        let mut sup1 = vec![0u8; bytes];
        let kf_none = vec![0u8; bytes];
        let mut kf1 = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..76 {
                if ix != fl_x {
                    set_bit(&mut sup1, sx, sy, ix, iy, fz);
                }
            }
        }
        for iz in (fz - 6)..=(fz - 4) {
            set_bit(&mut kf1, sx, sy, fl_x, fl_y, iz);
        }
        let mut sc1 = Vec::new();
        build_z_cols_u128(&sup1, sx, sy, sz, &mut sc1);
        let cache1_clean = SupportSurfaceCache::build(&grid, &sc1, &obs_cols, &kf_none);
        let cache1 = SupportSurfaceCache::build(&grid, &sc1, &obs_cols, &kf1);
        let v1_exact = grid
            .view(bits_empty)
            .with_surface_layers(&sup1, &obs, &kf_none)
            .with_surface_layer_cols(&sc1, &obs_cols);
        let v1_cache = v1_exact.with_support_cache(&cache1_clean);
        assert!(
            matches!(
                v1_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
                SupportQuery::Supported(_)
            ),
            "clean 1-cell ring gap without downward drop kf must be Supported (exact)"
        );
        assert!(
            matches!(
                v1_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
                SupportQuery::Supported(_)
            ),
            "clean 1-cell ring gap without downward drop kf must be Supported (cache)"
        );

        // 2. Wider 3-cell unobserved gap (no downward drop kf) -> Unobserved; with drop kf -> Blocked.
        let mut sup3 = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..76 {
                if ix < fl_x - 1 || ix > fl_x + 1 {
                    set_bit(&mut sup3, sx, sy, ix, iy, fz);
                }
            }
        }
        let mut sc3 = Vec::new();
        build_z_cols_u128(&sup3, sx, sy, sz, &mut sc3);
        let cache3 = SupportSurfaceCache::build(&grid, &sc3, &obs_cols, &kf_none);
        let v3_exact = grid
            .view(bits_empty)
            .with_surface_layers(&sup3, &obs, &kf_none)
            .with_surface_layer_cols(&sc3, &obs_cols);
        let v3_cache = v3_exact.with_support_cache(&cache3);
        assert_eq!(
            v3_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Unobserved,
            "3-cell unobserved gap without downward drop kf must be Unobserved (exact)"
        );
        assert_eq!(
            v3_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Unobserved,
            "3-cell unobserved gap without downward drop kf must be Unobserved (cache)"
        );
        let v3_drop = grid
            .view(bits_empty)
            .with_surface_layers(&sup3, &obs, &kf1)
            .with_surface_layer_cols(&sc3, &obs_cols);
        assert_eq!(
            v3_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "3-cell gap with downward drop-off kf must return Blocked"
        );

        // 3. True pit/trench with observed lower floor (lower=true) -> Blocked on both paths.
        let mut meas_pit = vec![0u8; bytes];
        set_bit(&mut meas_pit, sx, sy, fl_x, fl_y, fz - 7);
        let bits_pit = ScanBitmaps { inflated: &inf, measured: &meas_pit };
        let v_pit_exact = grid
            .view(bits_pit)
            .with_surface_layers(&sup1, &obs, &kf1)
            .with_surface_layer_cols(&sc1, &obs_cols);
        let v_pit_cache = v_pit_exact.with_support_cache(&cache1);
        assert_eq!(
            v_pit_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "trench with lower=true must remain Blocked (exact)"
        );
        assert_eq!(
            v_pit_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "trench with lower=true must remain Blocked (cache)"
        );

        // 4. Real cliff (!has_across, even with 3 agreeing neighbors on the cliff lip) -> Blocked.
        let mut sup_cliff = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..fl_x {
                set_bit(&mut sup_cliff, sx, sy, ix, iy, fz);
            }
        }
        let mut sc_cliff = Vec::new();
        build_z_cols_u128(&sup_cliff, sx, sy, sz, &mut sc_cliff);
        let cache_cliff = SupportSurfaceCache::build(&grid, &sc_cliff, &obs_cols, &kf1);
        let v_cliff_exact = grid
            .view(bits_empty)
            .with_surface_layers(&sup_cliff, &obs, &kf1)
            .with_surface_layer_cols(&sc_cliff, &obs_cols);
        let v_cliff_cache = v_cliff_exact.with_support_cache(&cache_cliff);
        assert_eq!(
            v_cliff_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "open cliff edge with !has_across must stay Blocked (exact)"
        );
        assert_eq!(
            v_cliff_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "open cliff edge with !has_across must stay Blocked (cache)"
        );

        // 5. Strict 4-wheel requirement: 2-wheel partial support at 1.30 m stays Unobserved
        // (never fabricates missing rear axle support), and half-off side cliff stays Unobserved.
        let mut sup_hor = vec![0u8; bytes];
        let kf_empty = vec![0u8; bytes];
        let far_x = grid.axes[0].index(1.70) as usize;
        for iy in 4..44 {
            for ix in (far_x - 1)..=(far_x + 2) {
                set_bit(&mut sup_hor, sx, sy, ix, iy, fz);
            }
        }
        let mut sc_hor = Vec::new();
        build_z_cols_u128(&sup_hor, sx, sy, sz, &mut sc_hor);
        let cache_hor = SupportSurfaceCache::build(&grid, &sc_hor, &obs_cols, &kf_empty);
        let v_hor_exact = grid
            .view(bits_empty)
            .with_surface_layers(&sup_hor, &obs, &kf_empty)
            .with_surface_layer_cols(&sc_hor, &obs_cols);
        let v_hor_cache = v_hor_exact.with_support_cache(&cache_hor);
        assert_eq!(
            v_hor_exact.query_4wheel_support_pitched([1.30, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Unobserved,
            "2-wheel partial support without rear wheels must stay Unobserved (exact)"
        );
        assert_eq!(
            v_hor_cache.query_4wheel_support_pitched([1.30, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Unobserved,
            "2-wheel partial support without rear wheels must stay Unobserved (cache)"
        );
        // Half-off side cliff at 1.30 m (only y >= 0 supported -> z_r_side is None) -> Unobserved.
        let mut sup_half = vec![0u8; bytes];
        let y0 = grid.axes[1].index(0.0) as usize;
        for iy in y0..44 {
            for ix in 4..76 {
                set_bit(&mut sup_half, sx, sy, ix, iy, fz);
            }
        }
        let mut sc_half = Vec::new();
        build_z_cols_u128(&sup_half, sx, sy, sz, &mut sc_half);
        let cache_half = SupportSurfaceCache::build(&grid, &sc_half, &obs_cols, &kf_empty);
        let v_half_cache = grid
            .view(bits_empty)
            .with_surface_layers(&sup_half, &obs, &kf_empty)
            .with_surface_layer_cols(&sc_half, &obs_cols)
            .with_support_cache(&cache_half);
        assert_eq!(
            v_half_cache.query_4wheel_support_pitched([1.30, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Unobserved,
            "half-off lateral cliff at 1.30 m must stay Unobserved"
        );

        // 6. Wide 0.50 m stair-slope chasm (`res=0.05`, `kf` in `0..iz_f-6`, no 3x3 neighbors,
        // `deep_drop_air >= 4`, ground across chasm) must return Blocked on both exact and cache paths.
        let (csx, csy, csz, cres) = (120usize, 40usize, 48usize, 0.05_f64);
        let cbytes = (csx * csy * csz).div_ceil(8);
        let mut ccfg = make_cfg(csx as i32, csy as i32, csz as i32, cres);
        ccfg.aabb_min = [-1.0, -1.0, -0.40];
        ccfg.aabb_max = [5.0, 1.0, 2.00];
        let cgrid = ScanGrid::from_parts(&ccfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let cinf = vec![0u8; cbytes];
        let cmeas = vec![0u8; cbytes];
        let cobs = vec![0u8; cbytes];
        let mut csup = vec![0u8; cbytes];
        let mut ckf = vec![0u8; cbytes];
        let cslope = 0.425_f64;
        for ix in 0..csx {
            let wx = ccfg.aabb_min[0] + (ix as f64 + 0.5) * cres;
            let floor_z = (wx.max(0.0) * cslope).min(1.40);
            let iz_f = ((floor_z - ccfg.aabb_min[2]) / cres)
                .floor()
                .clamp(0.0, (csz - 1) as f64) as usize;
            if (0.75..=1.25).contains(&wx) {
                for iy in 0..csy {
                    for iz in 0..iz_f.saturating_sub(6) {
                        set_bit(&mut ckf, csx, csy, ix, iy, iz);
                    }
                }
            } else {
                for iy in 0..csy {
                    set_bit(&mut csup, csx, csy, ix, iy, iz_f);
                }
            }
        }
        let mut csc = Vec::new();
        let mut coc = Vec::new();
        build_z_cols_u128(&csup, csx, csy, csz, &mut csc);
        build_z_cols_u128(&cobs, csx, csy, csz, &mut coc);
        let ccache = SupportSurfaceCache::build(&cgrid, &csc, &coc, &ckf);
        let cbits = ScanBitmaps { inflated: &cinf, measured: &cmeas };
        let cv_exact = cgrid
            .view(cbits)
            .with_surface_layers(&csup, &cobs, &ckf)
            .with_surface_layer_cols(&csc, &coc);
        let cv_cache = cv_exact.with_support_cache(&ccache);
        let qz = 0.75 * cslope + profile.support_height_m;
        assert_eq!(
            cv_exact.query_4wheel_support_pitched([0.75, 0.0], 0.0, qz, cslope.atan()),
            SupportQuery::Blocked,
            "wide 0.50 m stair-slope chasm must return Blocked (exact)"
        );
        assert_eq!(
            cv_cache.query_4wheel_support_pitched([0.75, 0.0], 0.0, qz, cslope.atan()),
            SupportQuery::Blocked,
            "wide 0.50 m stair-slope chasm must return Blocked (cache)"
        );
    }

    // Verify SupportSurfaceCache + query_4wheel_support_fast + full_body_occupancy_3d_sc parity
    // on flat, 18 deg ramp, multi-floor stacked slab, 1-voxel terrace, and isolated bump.
    #[test]
    fn support_cache_parity_and_perf() {
        let (sx, sy, sz, res) = (100usize, 100usize, 48usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-4.0, -4.0, -1.28];
        cfg.aabb_max = [4.0, 4.0, 2.56];
        let profile = BodyProfile3d {
            support_height_m: 0.35,
            upper_half_length_m: 0.38,
            upper_half_width_m: 0.18,
            upper_clearance_below_m: 0.10,
            upper_clearance_above_m: 0.24,
            lower_half_length_m: 0.38,
            lower_half_width_m: 0.16,
            wheel_ground_margin_m: 0.06,
            wheelbase_half_m: 0.25,
            track_half_m: 0.14,
            max_step_height_m: 0.25,
            max_climb_pitch_rad: 0.75,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let fz = grid.axes[2].index(0.04) as usize;
        let f2 = grid.axes[2].index(1.48) as usize;

        // Build a rich combined scene:
        // - x in [-3.2, -1.0]: flat floor + isolated 1-cell upward noise bump at (-2.0, 0.0)
        // - x in [-1.0,  1.2]: 18 deg continuous ramp
        // - x in [ 1.2,  3.2]: multi-floor stacked slab (Floor 1 at fz, Floor 2 at f2)
        // - y >= 2.0: 1-voxel lateral terrace
        // - Obstacle pillar at (0.0, 1.2)
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let slope = 18.0_f64.to_radians().tan();
        for ix in 6..94 {
            let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            for iy in 6..94 {
                let wy = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
                if wx < -1.0 {
                    let iz = if wy >= 2.0 { fz + 1 } else { fz };
                    set_bit(&mut sup, sx, sy, ix, iy, iz);
                } else if wx < 1.2 {
                    let z_exact = 0.04 + (wx + 1.0) * slope;
                    let iz = ((z_exact - cfg.aabb_min[2]) / res)
                        .floor()
                        .clamp(0.0, (sz - 1) as f64) as usize;
                    set_bit(&mut sup, sx, sy, ix, iy, iz);
                } else {
                    set_bit(&mut sup, sx, sy, ix, iy, fz);
                    set_bit(&mut sup, sx, sy, ix, iy, f2);
                    for kz in (fz + 1)..(f2 - 1) {
                        set_bit(&mut kf, sx, sy, ix, iy, kz);
                    }
                }
            }
        }
        // Isolated 1-cell upward noise bump at (-2.0 + wb, +tr).
        let bx = grid.axes[0].index(-2.0 + profile.wheelbase_half_m) as usize;
        let by = grid.axes[1].index(profile.track_half_m) as usize;
        let lin_b = (fz * sy + by) * sx + bx;
        sup[lin_b >> 3] &= !(1u8 << (lin_b & 7));
        set_bit(&mut sup, sx, sy, bx, by, fz + 2);
        // Obstacle pillar at (0.0, 1.2).
        let ox = grid.axes[0].index(0.0) as usize;
        let oy = grid.axes[1].index(1.2) as usize;
        for iz in (fz + 4)..(fz + 16) {
            set_bit(&mut obs, sx, sy, ox, oy, iz);
        }

        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

        let t_build = std::time::Instant::now();
        let mut cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
        let build_us = t_build.elapsed().as_micros();
        // Warm steady-state rebuild_into (minimum of 10 runs to filter OS scheduling jitter).
        let mut min_rebuild_us = f64::INFINITY;
        for _ in 0..10 {
            let tr = std::time::Instant::now();
            cache.rebuild_into(&grid, &sup_cols, &obs_cols, &kf);
            min_rebuild_us = min_rebuild_us.min(tr.elapsed().as_nanos() as f64 / 1_000.0);
        }
        let mut kf_tmp = Vec::new();
        let mut min_kf_swar_us = f64::INFINITY;
        for _ in 0..10 {
            let tk = std::time::Instant::now();
            build_z_cols_u128(&kf, sx, sy, sz, &mut kf_tmp);
            min_kf_swar_us = min_kf_swar_us.min(tk.elapsed().as_nanos() as f64 / 1_000.0);
        }

        let v_exact = grid
            .view(bits)
            .with_surface_layers(&sup, &obs, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        let v_fast = v_exact.with_support_cache(&cache);

        let probes: [([f64; 2], f64, f64, f64, &str); 9] = [
            ([-2.5, -0.5], 0.0, 0.04 + profile.support_height_m, 0.0, "flat"),
            ([-2.0, 0.0], 0.0, 0.04 + profile.support_height_m, 0.0, "isolated_bump"),
            ([-2.2, 2.0], 0.0, 0.04 + profile.support_height_m, 0.0, "terrace"),
            ([-0.4, 0.0], 0.0, 0.04 + 0.6 * slope + profile.support_height_m, 0.30, "ramp_18_a"),
            ([0.12, 0.0], 0.0, 0.04 + 1.12 * slope + profile.support_height_m, 0.30, "ramp_18_b"),
            ([0.45, -0.3], 0.25, 0.04 + 1.45 * slope + profile.support_height_m, 0.28, "ramp_yaw"),
            ([2.2, 0.0], 0.0, 0.04 + profile.support_height_m, 0.0, "multi_floor_1f"),
            ([2.2, 0.0], 0.35, 1.48 + profile.support_height_m, 0.0, "multi_floor_2f"),
            ([0.0, 1.2], 0.0, 0.04 + 1.0 * slope + profile.support_height_m, 0.28, "obstacle_pillar"),
        ];
        for (xy, yaw, rz, rp, label) in probes {
            let q_ex = v_exact.query_4wheel_support_pitched(xy, yaw, rz, rp);
            let (syaw, cyaw) = yaw.sin_cos();
            let q_fa = v_fast.query_4wheel_support_fast(xy, cyaw, syaw, rz, rp.sin());
            match (q_ex, q_fa) {
                (SupportQuery::Supported(pe), SupportQueryFast::Supported(pf)) => {
                    assert!(
                        (pe.base_z - pf.pose.base_z).abs() < 0.012
                            && (pe.pitch - pf.pose.pitch).abs() < 0.025
                            && (pe.roll - pf.pose.roll).abs() < 0.025,
                        "cache support parity mismatch on {label}: exact={pe:?} fast={:?}",
                        pf.pose
                    );
                    assert!((pf.pitch_sin - pf.pose.pitch.sin()).abs() < 1e-4);
                    assert!((pf.pitch_cos - pf.pose.pitch.cos()).abs() < 1e-4);
                    assert!((pf.roll_sin - pf.pose.roll.sin()).abs() < 1e-4);
                    assert!((pf.roll_cos - pf.pose.roll.cos()).abs() < 1e-4);
                    let o_ex = v_exact.full_body_occupancy_3d([xy[0], xy[1], pe.base_z], yaw, pe.pitch, pe.roll);
                    let o_fa = v_fast.full_body_occupancy_3d_sc(
                        [xy[0], xy[1], pe.base_z],
                        cyaw,
                        syaw,
                        pe.pitch.sin(),
                        pe.pitch.cos(),
                        pe.roll.sin(),
                        pe.roll.cos(),
                    );
                    assert_eq!(o_ex, o_fa, "full_body_occupancy_3d_sc parity mismatch on {label}");
                    assert_eq!(
                        v_exact.has_step_deviation(xy, yaw, pe, rz),
                        v_fast.has_step_deviation_sc(xy, cyaw, syaw, pe, rz),
                        "has_step_deviation_sc mismatch on {label}"
                    );
                }
                (SupportQuery::Unobserved, SupportQueryFast::Unobserved)
                | (SupportQuery::Blocked, SupportQueryFast::Blocked) => {}
                (a, b) => panic!("query variant mismatch on {label}: exact={a:?} fast={b:?}"),
            }
        }
        // Verify level-pose OBB detects obstacle pillar and clears open space identically.
        assert_eq!(v_fast.full_body_occupancy_3d_sc([0.0, 1.2, 0.55], 1.0, 0.0, 0.0, 1.0, 0.0, 1.0), 1);
        assert_eq!(v_fast.full_body_occupancy_3d_sc([-2.5, -0.5, 0.39], 1.0, 0.0, 0.0, 1.0, 0.0, 1.0), 0);

        // Micro-benchmark timing (min of 5 rounds to filter host OS scheduling jitter).
        let n_iters = 50_000usize;
        let mut sink = 0.0_f64;
        fn bench_min_ns(n_iters: usize, sink: &mut f64, mut f: impl FnMut() -> f64) -> f64 {
            let mut best = f64::INFINITY;
            for _ in 0..5 {
                let t = std::time::Instant::now();
                *sink += f();
                best = best.min(t.elapsed().as_nanos() as f64 / n_iters as f64);
            }
            best
        }
        let sup_ns = bench_min_ns(n_iters, &mut sink, || {
            let mut s = 0.0;
            for i in 0..n_iters {
                let x = -3.1 + (i & 31) as f64 * 0.02;
                let y = -1.2 + ((i >> 5) & 31) as f64 * 0.03;
                if let SupportQueryFast::Supported(pf) =
                    v_fast.query_4wheel_support_fast([x, y], 1.0, 0.0, 0.39, 0.0)
                {
                    s += pf.pose.base_z;
                }
            }
            s
        });
        let obb_ns = bench_min_ns(n_iters, &mut sink, || {
            let mut s = 0.0;
            for i in 0..n_iters {
                let x = -3.1 + (i & 31) as f64 * 0.02;
                let y = -1.2 + ((i >> 5) & 31) as f64 * 0.03;
                s += v_fast.full_body_occupancy_3d_sc([x, y, 0.39], 1.0, 0.0, 0.0, 1.0, 0.0, 1.0)
                    as f64;
            }
            s
        });
        let ramp_ns = bench_min_ns(n_iters, &mut sink, || {
            let mut s = 0.0;
            for i in 0..n_iters {
                let x = -0.6 + (i & 31) as f64 * 0.03;
                let y = -1.0 + ((i >> 5) & 31) as f64 * 0.04;
                let rz = 0.04 + (x + 1.0) * slope + profile.support_height_m;
                if let SupportQueryFast::Supported(pf) =
                    v_fast.query_4wheel_support_fast([x, y], 1.0, 0.0, rz, 0.30)
                {
                    s += pf.pose.base_z + pf.pitch_sin;
                }
            }
            s
        });
        let both_ns = bench_min_ns(n_iters, &mut sink, || {
            let mut s = 0.0;
            for i in 0..n_iters {
                let x = -3.1 + (i & 31) as f64 * 0.02;
                let y = -1.2 + ((i >> 5) & 31) as f64 * 0.03;
                if let SupportQueryFast::Supported(pf) =
                    v_fast.query_4wheel_support_fast([x, y], 1.0, 0.0, 0.39, 0.0)
                {
                    let occ = v_fast.full_body_occupancy_3d_sc(
                        [x, y, pf.pose.base_z],
                        1.0,
                        0.0,
                        pf.pitch_sin,
                        pf.pitch_cos,
                        pf.roll_sin,
                        pf.roll_cos,
                    );
                    s += pf.pose.base_z + occ as f64;
                }
            }
            s
        });
        let n_exact = 5_000usize;
        let t_ex = std::time::Instant::now();
        for i in 0..n_exact {
            let x = -3.1 + (i & 31) as f64 * 0.02;
            let y = -1.2 + ((i >> 5) & 31) as f64 * 0.03;
            if let SupportQuery::Supported(pe) =
                v_exact.query_4wheel_support_pitched([x, y], 0.0, 0.39, 0.0)
            {
                let occ = v_exact.full_body_occupancy_3d([x, y, pe.base_z], 0.0, pe.pitch, pe.roll);
                sink += pe.base_z + occ as f64;
            }
        }
        let exact_ns = t_ex.elapsed().as_nanos() as f64 / n_exact as f64;
        assert!(sink.is_finite());
        eprintln!(
            "[perf] SupportSurfaceCache(100x100x48): build={build_us} us, rebuild_min={min_rebuild_us:.1} us (kf_swar={min_kf_swar_us:.1} us) | fast_sup_flat={sup_ns:.1} ns, fast_obb_flat={obb_ns:.1} ns, fast_sup+obb={both_ns:.1} ns, fast_sup_ramp={ramp_ns:.1} ns vs exact_sup+obb={exact_ns:.1} ns"
        );
        if !cfg!(debug_assertions) {
            assert!(
                sup_ns < 300.0 && ramp_ns < 300.0 && both_ns < 300.0,
                "SupportSurfaceCache fast path exceeded 300 ns budget: flat_sup={sup_ns:.1} ns, obb={obb_ns:.1} ns, ramp_sup={ramp_ns:.1} ns, flat_sup+obb={both_ns:.1} ns (exact={exact_ns:.1} ns, rebuild={min_rebuild_us:.1} us)"
            );
        }

        // Dense outdoor 136x136x56 campus benchmark (matching hdl_campus with dense known_free
        // across empty sky columns, sparse LiDAR ring gaps, and uneven slopes): verify bit-exact
        // parity between `rebuild_into` and `rebuild_into_with_kf_cols` and `< 500 us` in release.
        let (osx, osy, osz, ores) = (136usize, 136usize, 56usize, 0.08_f64);
        let obytes = (osx * osy * osz).div_ceil(8);
        let mut ocfg = make_cfg(osx as i32, osy as i32, osz as i32, ores);
        ocfg.aabb_min = [-5.44, -5.44, -1.60];
        ocfg.aabb_max = [5.44, 5.44, 2.88];
        let ogrid = ScanGrid::from_parts(&ocfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let mut osup = vec![0u8; obytes];
        let mut oobs = vec![0u8; obytes];
        let mut okf = vec![0u8; obytes];
        for iy in 0..osy {
            for ix in 0..osx {
                let dx = ix as isize - 68;
                let dy = iy as isize - 68;
                let r2 = dx * dx + dy * dy;
                // Dense outdoor known_free sky column across the entire 136x136 grid.
                let gz = (20 + ((ix + iy) / 14).min(12)) as usize;
                for kz in (gz + 1)..(gz + 14).min(osz) {
                    set_bit(&mut okf, osx, osy, ix, iy, kz);
                }
                // Sparse LiDAR ground rings with realistic 1-cell ring gaps and multi-height steps.
                if r2 <= 54 * 54 && ((ix ^ iy) & 3) != 0 {
                    set_bit(&mut osup, osx, osy, ix, iy, gz);
                    if (r2 % 37) == 0 && gz + 2 < osz {
                        set_bit(&mut osup, osx, osy, ix, iy, gz + 2);
                    }
                }
                if (ix == 40 || ix == 96) && (30..106).contains(&iy) {
                    for kz in (gz + 2)..(gz + 12).min(osz) {
                        set_bit(&mut oobs, osx, osy, ix, iy, kz);
                    }
                }
            }
        }
        let mut osup_cols = Vec::new();
        let mut oobs_cols = Vec::new();
        let mut okf_cols = Vec::new();
        build_z_cols_u128(&osup, osx, osy, osz, &mut osup_cols);
        build_z_cols_u128(&oobs, osx, osy, osz, &mut oobs_cols);
        build_z_cols_u128(&okf, osx, osy, osz, &mut okf_cols);

        let mut ocache_bits = SupportSurfaceCache::new();
        let mut ocache_cols = SupportSurfaceCache::new();
        ocache_bits.rebuild_into(&ogrid, &osup_cols, &oobs_cols, &okf);
        ocache_cols.rebuild_into_with_kf_cols(&ogrid, &osup_cols, &oobs_cols, &okf_cols);
        assert_eq!(ocache_bits.primary, ocache_cols.primary);
        assert_eq!(ocache_bits.extra_layers, ocache_cols.extra_layers);
        assert_eq!(ocache_bits.extra_spans, ocache_cols.extra_spans);
        assert_eq!(ocache_bits.kf_z_cols, ocache_cols.kf_z_cols);
        assert_eq!(ocache_bits.obs_block4_z, ocache_cols.obs_block4_z);

        let mut min_outdoor_bits_us = f64::INFINITY;
        let mut min_outdoor_cols_us = f64::INFINITY;
        for _ in 0..10 {
            let t0 = std::time::Instant::now();
            ocache_bits.rebuild_into(&ogrid, &osup_cols, &oobs_cols, &okf);
            min_outdoor_bits_us =
                min_outdoor_bits_us.min(t0.elapsed().as_nanos() as f64 / 1_000.0);
            let t1 = std::time::Instant::now();
            ocache_cols.rebuild_into_with_kf_cols(&ogrid, &osup_cols, &oobs_cols, &okf_cols);
            min_outdoor_cols_us =
                min_outdoor_cols_us.min(t1.elapsed().as_nanos() as f64 / 1_000.0);
        }
        eprintln!(
            "[perf] SupportSurfaceCache outdoor(136x136x56, dense_kf): rebuild_into={min_outdoor_bits_us:.1} us, rebuild_into_with_kf_cols={min_outdoor_cols_us:.1} us"
        );
        if !cfg!(debug_assertions) {
            assert!(
                min_outdoor_cols_us < 500.0 && min_outdoor_bits_us < 500.0,
                "136x136x56 dense-kf outdoor SupportSurfaceCache rebuild exceeded 500 us budget: bits={min_outdoor_bits_us:.1} us, cols={min_outdoor_cols_us:.1} us"
            );
        }
    }

    // Verify L1-tiled 8x8 SWAR `build_z_cols_u128` matches naive bit-by-bit transpose exactly
    // across aligned, non-64-aligned, partial-Z, sparse, and dense bitmaps.
    #[test]
    fn swar_build_z_cols_bit_exact_parity() {
        let ref_transpose = |bits: &[u8], sx: usize, sy: usize, sz: usize| -> Vec<u128> {
            let plane = sx * sy;
            let mut out = vec![0u128; plane];
            for iz in 0..sz {
                let z_bit = 1u128 << iz;
                let off = iz * plane;
                for xy in 0..plane {
                    let lin = off + xy;
                    if (bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                        out[xy] |= z_bit;
                    }
                }
            }
            out
        };
        let shapes = [(64usize, 48usize, 80usize), (53, 37, 128), (7, 9, 13), (32, 32, 43)];
        let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next_byte = || -> u8 {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 56) as u8
        };
        let mut got = Vec::new();
        for &(sx, sy, sz) in &shapes {
            let bytes = (sx * sy * sz).div_ceil(8);
            // 1. Dense (~50%) pseudo-random bitmap.
            let dense: Vec<u8> = (0..bytes).map(|_| next_byte()).collect();
            build_z_cols_u128(&dense, sx, sy, sz, &mut got);
            assert_eq!(
                got,
                ref_transpose(&dense, sx, sy, sz),
                "SWAR dense transpose mismatch for {sx}x{sy}x{sz}"
            );
            // 2. Sparse (~3%) bitmap.
            let sparse: Vec<u8> = (0..bytes)
                .map(|_| next_byte() & next_byte() & next_byte() & next_byte())
                .collect();
            build_z_cols_u128(&sparse, sx, sy, sz, &mut got);
            assert_eq!(
                got,
                ref_transpose(&sparse, sx, sy, sz),
                "SWAR sparse transpose mismatch for {sx}x{sy}x{sz}"
            );
        }
    }

    // Narrow 0.80 m stairwell with steep 0.72 rad steps uses track_half lateral offsets
    // (avoiding +/-0.24 m wall hits) and exceeds the legacy 0.65 rad pitch cap.
    #[test]
    fn steep_stair_pitch_and_shadow_decay() {
        let (sx, sy, sz, res) = (80usize, 40usize, 50usize, 0.05_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, -0.10];
        cfg.aabb_max = [3.0, 1.0, 2.40];
        let profile = BodyProfile3d {
            track_half_m: 0.14,
            max_climb_pitch_rad: 0.78,
            ..BodyProfile3d::default()
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        // Narrow stairwell: clear floor y in [-0.20, 0.20], side walls at |y| >= 0.22 m,
        // steep 0.20 m / 0.24 m treads (tan = 0.833 -> atan = 0.695 rad, exact 4-voxel risers).
        for ix in 0..sx {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let fz = if x < 0.0 {
                0.025
            } else {
                let k = (x / 0.24).floor() + 1.0;
                (0.025 + k * 0.20).min(2.025)
            };
            let iz_f = grid.axes[2].index(fz).clamp(0, sz as i64 - 1) as usize;
            for iy in 0..sy {
                let y = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
                if y.abs() <= 0.20 {
                    set_bit(&mut meas, sx, sy, ix, iy, iz_f);
                    set_bit(&mut sup, sx, sy, ix, iy, iz_f);
                } else if y.abs() <= 0.35 {
                    for iz in iz_f..(iz_f + 16).min(sz) {
                        set_bit(&mut meas, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let p_raw = grid.estimate_forward_pitch(
            bits,
            [-0.10, 0.0, 0.025 + profile.support_height_m],
            0.0,
            profile.support_height_m,
        );
        assert!(
            p_raw > 0.66 && p_raw <= 0.78,
            "narrow steep stairwell must use track_half offsets and report pitch in (0.66, 0.78], got {p_raw:.3}"
        );
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let p_ahead = view
            .rising_tread_ahead([-0.10, 0.0, 0.025 + profile.support_height_m], 0.0, 0.72, 1.0)
            .expect("rising_tread_ahead must detect steep rising tread");
        assert!(
            p_ahead > 0.66 && p_ahead <= 0.78,
            "tread_ahead must honor max_climb_pitch_rad up to 0.78, got {p_ahead:.3}"
        );
    }

    // Surface-layered pose_clear and turn_clear_horizon ignore stair treads in inflated/measured
    // bits while still honoring dynamic predictions, obstacle_bits, and Unobserved fallback.
    #[test]
    fn layer_turn_and_pose_clear() {
        let (sx, sy, sz, res) = (80usize, 80usize, 32usize, 0.05_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.0, -2.0, 0.0];
        cfg.aabb_max = [2.0, 2.0, 1.6];
        cfg.prediction_horizon_s = 1.0;
        let profile = BodyProfile3d::default();
        let pos = [0.0, 0.0, 0.15 + profile.support_height_m];

        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let iz_floor = (0.15 / res) as usize;
        let iz_body = ((pos[2] + 0.05) / res) as usize;
        for ix in 0..sx {
            for iy in 0..sy {
                set_bit(&mut sup, sx, sy, ix, iy, iz_floor);
                set_bit(&mut meas, sx, sy, ix, iy, iz_floor);
                // Raw inflated bit at body height (would block legacy non-layer check).
                set_bit(&mut inf, sx, sy, ix, iy, iz_body);
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // Distant dynamic prediction: surface-layer turn_clear_horizon & pose_clear must pass.
        let far = LtScanPrediction {
            start_x: 1.8,
            start_y: 1.8,
            end_x: 1.8,
            end_y: 1.8,
            radius: 0.25,
            min_z: 0.1,
            max_z: 1.2,
        };
        let g_far = ScanGrid::from_parts(&cfg, Vec::new(), vec![far]).with_body_profile(profile);
        let v_far = g_far.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(v_far.pose_clear(pos, 0.0));
        assert!(v_far.turn_clear_horizon(pos, 0.0, 1.0, 1.0));

        // Closing prediction arrives at robot within 1.0 s -> turn_clear passes (t=0), horizon fails.
        let closing = LtScanPrediction {
            start_x: 0.0,
            start_y: 1.1,
            end_x: 0.0,
            end_y: 0.0,
            radius: 0.30,
            min_z: 0.1,
            max_z: 1.2,
        };
        let g_close =
            ScanGrid::from_parts(&cfg, Vec::new(), vec![closing]).with_body_profile(profile);
        let v_close = g_close.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(v_close.pose_clear(pos, 0.0));
        assert!(v_close.turn_clear(pos, 0.0, 1.0));
        assert!(!v_close.turn_clear_horizon(pos, 0.0, 1.0, 1.0));

        // Prediction already overlapping at t=0 -> both pose_clear and turn_clear fail.
        let hit_now = LtScanPrediction {
            start_x: 0.0,
            start_y: 0.0,
            end_x: 0.0,
            end_y: 0.0,
            radius: 0.30,
            min_z: 0.1,
            max_z: 1.2,
        };
        let g_hit =
            ScanGrid::from_parts(&cfg, Vec::new(), vec![hit_now]).with_body_profile(profile);
        let v_hit = g_hit.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(!v_hit.pose_clear(pos, 0.0));
        assert!(!v_hit.turn_clear(pos, 0.0, 0.5));

        // Unobserved floor (empty sup/kf) preserves Unobserved fallback; obstacle_bits blocks.
        let empty_sup = vec![0u8; bytes];
        let v_unobs = g_far.view(bits).with_surface_layers(&empty_sup, &obs, &kf);
        assert!(v_unobs.pose_clear(pos, 0.0));
        set_bit(&mut obs, sx, sy, 40, 40, iz_body);
        let v_obs = g_far.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert!(!v_obs.pose_clear(pos, 0.0));
    }

    // Regression (a): on a 35 deg stair climb, full_body_occupancy_3d keeps the upper torso
    // anchored at `base_link` (`pos_g`, preserving real nose-front & overhead soffit clearance)
    // while centering the lower leg box vertically above the feet without shoving it +12 cm
    // forward into the next riser.
    #[test]
    fn slope_35deg_torso_alignment() {
        let (sx, sy, sz, res) = (100usize, 40usize, 60usize, 0.05_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.0, -1.0, -0.20];
        cfg.aabb_max = [4.0, 1.0, 2.80];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let pitch = 35.0_f64.to_radians();
        let (sp, cp) = pitch.sin_cos();
        let slope = pitch.tan();
        for ix in 0..sx {
            let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let fz = (0.10 + (wx + 0.5) * slope).clamp(0.0, 2.2);
            let iz = grid.axes[2].index(fz).clamp(0, sz as i64 - 1) as usize;
            for iy in 4..36 {
                set_bit(&mut sup, sx, sy, ix, iy, iz);
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let x0 = 1.50;
        let floor0 = 0.10 + (x0 + 0.5) * slope;
        let base_pos = [x0, 0.0, floor0 + profile.support_height_m];
        let ex = [cp, 0.0, sp];
        let ez = [-sp, 0.0, cp];
        let cz_low = 0.5 * (-(profile.support_height_m - profile.wheel_ground_margin_m) - profile.upper_clearance_below_m);

        // 1. Lower-leg obstacle 60 cm ahead of the vertically centered leg box along `ex`
        // (8 cm past the 0.52 m lower front bumper, yet inside the old +12.2 cm forward-shifted
        // lower box) must CLEAR.
        let mut obs_ahead = vec![0u8; bytes];
        let p_ahead = [
            base_pos[0] + 0.60 * ex[0],
            0.0,
            base_pos[2] + cz_low + 0.60 * ex[2],
        ];
        set_bit(
            &mut obs_ahead,
            sx,
            sy,
            grid.axes[0].index(p_ahead[0]) as usize,
            grid.axes[1].index(p_ahead[1]) as usize,
            grid.axes[2].index(p_ahead[2]) as usize,
        );
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&obs_ahead, sx, sy, sz, &mut obs_cols);
        let v_ahead = grid
            .view(bits)
            .with_surface_layers(&sup, &obs_ahead, &kf)
            .with_surface_layer_cols(&[], &obs_cols);
        assert_eq!(
            v_ahead.full_body_occupancy_3d(base_pos, 0.0, pitch, 0.0),
            0,
            "lower obstacle 60 cm ahead along 35 deg ramp must clear without +12 cm forward shift"
        );

        // 2. Low soffit 3 cm inside the true vertical-standing roof (`base_pos + (up_top - 0.03)*ez`)
        // must BLOCK (never silently drop the roof by -7.9 cm on stairs).
        let mut obs_ceil = vec![0u8; bytes];
        let p_ceil = [
            base_pos[0] + (profile.upper_clearance_above_m - 0.03) * ez[0],
            0.0,
            base_pos[2] + (profile.upper_clearance_above_m - 0.03) * ez[2],
        ];
        set_bit(
            &mut obs_ceil,
            sx,
            sy,
            grid.axes[0].index(p_ceil[0]) as usize,
            grid.axes[1].index(p_ceil[1]) as usize,
            grid.axes[2].index(p_ceil[2]) as usize,
        );
        build_z_cols_u128(&obs_ceil, sx, sy, sz, &mut obs_cols);
        let v_ceil = grid
            .view(bits)
            .with_surface_layers(&sup, &obs_ceil, &kf)
            .with_surface_layer_cols(&[], &obs_cols);
        assert_eq!(
            v_ceil.full_body_occupancy_3d(base_pos, 0.0, pitch, 0.0),
            1,
            "low soffit inside vertical-standing upper roof must block"
        );

        // 3. Wall directly ahead of the torso nose (`base_pos + 0.42 * ex`) must BLOCK
        // (never silently shift the torso -25 cm backward away from a front wall).
        let mut obs_hit = vec![0u8; bytes];
        let p_hit = [
            base_pos[0] + 0.42 * ex[0] + 0.10 * ez[0],
            0.0,
            base_pos[2] + 0.42 * ex[2] + 0.10 * ez[2],
        ];
        set_bit(
            &mut obs_hit,
            sx,
            sy,
            grid.axes[0].index(p_hit[0]) as usize,
            grid.axes[1].index(p_hit[1]) as usize,
            grid.axes[2].index(p_hit[2]) as usize,
        );
        build_z_cols_u128(&obs_hit, sx, sy, sz, &mut obs_cols);
        let v_hit = grid
            .view(bits)
            .with_surface_layers(&sup, &obs_hit, &kf)
            .with_surface_layer_cols(&[], &obs_cols);
        assert_eq!(
            v_hit.full_body_occupancy_3d(base_pos, 0.0, pitch, 0.0),
            1,
            "front wall ahead of base_link torso on 35 deg stair must block"
        );
    }

    // Regression (b): 2 cm handrail hit_bounds clears 6 cm away from body edge, while
    // 45 deg yaw XY bounds, Z half-voxel extent, Z OOB guard, and 14 cm curbs stay conservative.
    #[test]
    fn hit_bounds_handrail_clearance() {
        let (sx, sy, sz, res) = (64usize, 48usize, 32usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -0.64];
        cfg.aabb_max = [2.56, 1.92, 1.92];
        let profile = BodyProfile3d::default(); // upper_half_width = 0.31 m
        let grid_coarse =
            ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let fz = grid_coarse.axes[2].index(0.04) as usize;
        for iy in 2..46 {
            for ix in 2..62 {
                set_bit(&mut sup, sx, sy, ix, iy, fz);
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // 2 cm stair handrail at y = 0.39 m (spans [0.38, 0.40]) inside coarse voxel y in [0.32, 0.40].
        // Robot at y = +0.02 has body edge at y = +0.33 m (6 cm away from rail, yet overlaps coarse voxel).
        let mut obs_rail = vec![0u8; bytes];
        let rx = grid_coarse.axes[0].index(0.04) as usize;
        let ry = grid_coarse.axes[1].index(0.36) as usize;
        let rz = grid_coarse.axes[2].index(0.52) as usize;
        set_bit(&mut obs_rail, sx, sy, rx, ry, rz);
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&obs_rail, sx, sy, sz, &mut obs_cols);

        let rail_aabb = LtNavAabb {
            center: LtNavVec3 { x: 0.04, y: 0.39, z: 0.52 },
            half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.02 },
        };
        let grid_hb = grid_coarse.clone().with_hit_bounds(Arc::new(
            NavTerrain::from_hit_bounds(&[rail_aabb], res).unwrap(),
        ));
        let pos_far = [0.0, 0.02, 0.04 + profile.support_height_m];
        // Coarse voxel without hit_bounds conservatively blocks; refined hit_bounds clears 6 cm away.
        assert_eq!(
            grid_coarse
                .view(bits)
                .with_surface_layers(&sup, &obs_rail, &kf)
                .with_surface_layer_cols(&[], &obs_cols)
                .full_body_occupancy_3d(pos_far, 0.0, 0.0, 0.0),
            1,
            "coarse 8 cm voxel overlapping body edge must block without hit_bounds"
        );
        for use_cols in [false, true] {
            let mut v = grid_hb.view(bits).with_surface_layers(&sup, &obs_rail, &kf);
            if use_cols {
                v = v.with_surface_layer_cols(&[], &obs_cols);
            }
            assert_eq!(
                v.full_body_occupancy_3d(pos_far, 0.0, 0.0, 0.0),
                0,
                "2 cm handrail 6 cm away must clear with hit_bounds (use_cols={use_cols})"
            );
            assert_eq!(
                v.full_body_occupancy_3d(pos_far, 0.0, 0.05, 0.0),
                0,
                "2 cm handrail 6 cm away must also clear in pitched SAT with hit_bounds"
            );
            // Moving robot edge to y = 0.385 m (overlapping [0.38, 0.40]) must block.
            let pos_touch = [0.0, 0.075, 0.04 + profile.support_height_m];
            assert_eq!(
                v.full_body_occupancy_3d(pos_touch, 0.0, 0.0, 0.0),
                1,
                "touching 2 cm handrail must still block with hit_bounds"
            );
        }

        // 45 deg yaw conservative XY SAT: coarse voxel center (-0.28, +0.20) has nearest corner
        // (-0.24, +0.16) 2.7 cm INSIDE the rotated torso (projected center dist 0.3394 m > old
        // 0.31 + 0.025 = 0.335 m, inside true 0.31 + 0.04*sqrt(2) = 0.3666 m), whereas (-0.28, +0.28)
        // stays genuinely outside.
        let yaw45 = std::f64::consts::FRAC_PI_4;
        let mut obs45 = vec![0u8; bytes];
        set_bit(
            &mut obs45,
            sx,
            sy,
            grid_coarse.axes[0].index(-0.28) as usize,
            grid_coarse.axes[1].index(0.20) as usize,
            rz,
        );
        build_z_cols_u128(&obs45, sx, sy, sz, &mut obs_cols);
        let v45 = grid_coarse
            .view(bits)
            .with_surface_layers(&sup, &obs45, &kf)
            .with_surface_layer_cols(&[], &obs_cols);
        assert_eq!(
            v45.full_body_occupancy_3d([0.0, 0.0, 0.04 + profile.support_height_m], yaw45, 0.0, 0.0),
            1,
            "45 deg yaw coarse voxel corner must not under-cover by -3.16 cm"
        );
        obs45.fill(0);
        set_bit(
            &mut obs45,
            sx,
            sy,
            grid_coarse.axes[0].index(-0.28) as usize,
            grid_coarse.axes[1].index(0.28) as usize,
            rz,
        );
        build_z_cols_u128(&obs45, sx, sy, sz, &mut obs_cols);
        let v45_out = grid_coarse
            .view(bits)
            .with_surface_layers(&sup, &obs45, &kf)
            .with_surface_layer_cols(&[], &obs_cols);
        assert_eq!(
            v45_out.full_body_occupancy_3d(
                [0.0, 0.0, 0.04 + profile.support_height_m],
                yaw45,
                0.0,
                0.0
            ),
            0,
            "45 deg yaw voxel genuinely outside rotated torso must stay clear"
        );

        // Explicit Z out-of-bounds guard: base_z near aabb_max[2] so upper box exits Z must return -1.
        let empty_obs = vec![0u8; bytes];
        let v_empty = grid_coarse.view(bits).with_surface_layers(&sup, &empty_obs, &kf);
        assert_eq!(
            v_empty.full_body_occupancy_3d([0.0, 0.0, 1.80], 0.0, 0.0, 0.0),
            -1,
            "upper box protruding past aabb_max[2] must return -1 (OOB)"
        );
        assert_eq!(
            v_empty.full_body_occupancy_3d([0.0, 0.0, -0.40], 0.0, 0.0, 0.0),
            -1,
            "lower box protruding below aabb_min[2] must return -1 (OOB)"
        );
    }

    // Regression (c): SupportSurfaceCache::is_valid_for must invalidate on aabb_min_z,
    // resolution, or body_profile changes even when (size_x, size_y, size_z) stay identical.
    #[test]
    fn support_cache_invalidation() {
        let (sx, sy, sz, res) = (16usize, 16usize, 16usize, 0.08_f64);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-0.64, -0.64, -0.32];
        cfg.aabb_max = [0.64, 0.64, 0.96];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let sup_cols = vec![1u128 << 4; sx * sy];
        let obs_cols = vec![0u128; sx * sy];
        let kf = vec![0u8; (sx * sy * sz).div_ceil(8)];
        let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
        assert!(cache.is_valid_for(&grid));

        // 1. Shift aabb_min_z -> invalid.
        let mut cfg_z = cfg;
        cfg_z.aabb_min[2] += 0.08;
        cfg_z.aabb_max[2] += 0.08;
        let grid_z = ScanGrid::from_parts(&cfg_z, Vec::new(), Vec::new()).with_body_profile(profile);
        assert!(!cache.is_valid_for(&grid_z), "cache must invalidate on aabb_min_z change");

        // 2. Change resolution -> invalid.
        let mut cfg_res = cfg;
        cfg_res.resolution = 0.05;
        cfg_res.aabb_max = [
            cfg_res.aabb_min[0] + sx as f64 * 0.05,
            cfg_res.aabb_min[1] + sy as f64 * 0.05,
            cfg_res.aabb_min[2] + sz as f64 * 0.05,
        ];
        let grid_res =
            ScanGrid::from_parts(&cfg_res, Vec::new(), Vec::new()).with_body_profile(profile);
        assert!(!cache.is_valid_for(&grid_res), "cache must invalidate on resolution change");

        // 3. Change body_profile -> invalid.
        let mut prof2 = profile;
        prof2.max_step_height_m = 0.18;
        let grid_prof = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(prof2);
        assert!(!cache.is_valid_for(&grid_prof), "cache must invalidate on body_profile change");
    }

    // Regression (d): real cliff with 3 legs on ledge and 1 leg over void is REJECTED
    // (both with downward drop-off kf -> Blocked and in -7 deg blind zone kf=0 -> Unobserved,
    // never Supported), and 1-leg near_startup is also rejected.
    #[test]
    fn cliff_3legs_1void_rejected() {
        let (sx, sy, sz, res) = (64usize, 48usize, 32usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -1.28];
        cfg.aabb_max = [2.56, 1.92, 1.28];
        cfg.robot_pos = [0.0, 0.0, 0.04 + BodyProfile3d::default().support_height_m];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let fz = grid.axes[2].index(0.04) as usize;
        let base_z = 0.04 + profile.support_height_m;

        // Ledge supports FL, RL, RR while the front-right quadrant (x >= 0.24, y <= -0.08) is void.
        let mut sup = vec![0u8; bytes];
        let mut kf_drop = vec![0u8; bytes];
        let kf_blind = vec![0u8; bytes];
        for iy in 4..44 {
            let wy = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
            for ix in 4..60 {
                let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
                if wx >= 0.24 && wy <= -0.08 {
                    for iz in (fz - 6)..=(fz - 4) {
                        set_bit(&mut kf_drop, sx, sy, ix, iy, iz);
                    }
                } else {
                    set_bit(&mut sup, sx, sy, ix, iy, fz);
                }
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let cache_blind = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf_blind);
        let cache_drop = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf_drop);

        let v_blind = grid
            .view(bits)
            .with_surface_layers(&sup, &obs, &kf_blind)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        let v_blind_c = v_blind.with_support_cache(&cache_blind);
        assert_eq!(
            v_blind.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Unobserved,
            "3 legs on ledge + 1 leg over blind-zone void must NOT claim Supported (exact)"
        );
        assert_eq!(
            v_blind_c.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Unobserved,
            "3 legs on ledge + 1 leg over blind-zone void must NOT claim Supported (cache)"
        );

        let v_drop = grid
            .view(bits)
            .with_surface_layers(&sup, &obs, &kf_drop)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        let v_drop_c = v_drop.with_support_cache(&cache_drop);
        assert_eq!(
            v_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "3 legs on ledge + 1 leg over confirmed drop void must return Blocked (exact)"
        );
        assert_eq!(
            v_drop_c.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Blocked,
            "3 legs on ledge + 1 leg over confirmed drop void must return Blocked (cache)"
        );

        // 1-leg near_startup check (within 0.18 m of robot_pos): only RL supported -> Unobserved.
        let mut sup_1leg = vec![0u8; bytes];
        let rl_x = grid.axes[0].index(-profile.wheelbase_half_m) as usize;
        let rl_y = grid.axes[1].index(profile.track_half_m) as usize;
        set_bit(&mut sup_1leg, sx, sy, rl_x, rl_y, fz);
        let v_1leg = grid.view(bits).with_surface_layers(&sup_1leg, &obs, &kf_blind);
        assert_eq!(
            v_1leg.query_4wheel_support_pitched([0.05, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Unobserved,
            "1-leg support near startup must never claim Supported"
        );
    }

    // Regression (e): braking_occupancy_full_body aligns with MPPI by bridging an isolated
    // 1-voxel noise pinhole when clear Support resumes immediately, while hard-braking on real cliffs.
    #[test]
    fn braking_pinhole_vs_real_cliff() {
        let (sx, sy, sz, res) = (80usize, 48usize, 32usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -1.28];
        cfg.aabb_max = [3.84, 1.92, 1.28];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let fz = grid.axes[2].index(0.04) as usize;
        let start = [0.0, 0.0, 0.04 + profile.support_height_m];

        // 1. Continuous floor with a single 1-voxel noise pinhole at front-wheel x = +0.52 m.
        let mut sup_pin = vec![0u8; bytes];
        let mut kf_pin = vec![0u8; bytes];
        let pin_x = grid.axes[0].index(0.52) as usize;
        let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
        for iy in 4..44 {
            for ix in 4..76 {
                if ix != pin_x || iy != fl_y {
                    set_bit(&mut sup_pin, sx, sy, ix, iy, fz);
                }
            }
        }
        for iz in (fz - 5)..=(fz - 4) {
            set_bit(&mut kf_pin, sx, sy, pin_x, fl_y, iz);
        }
        let v_pin = grid.view(bits).with_surface_layers(&sup_pin, &obs, &kf_pin);
        assert_eq!(
            v_pin.braking_occupancy_full_body(
                start, 0.0, 0.0, profile.support_height_m, 0.6, 0.0, 0.0, 0.15, 1.0, 2.0
            ),
            0,
            "isolated 1-voxel noise pinhole with clear Support beyond must not trigger braking whiplash"
        );
        assert!(
            (v_pin.braking_scale_full_body(
                start, 0.0, 0.0, profile.support_height_m, 0.6, 0.0, 0.0, 0.15, 1.0, 2.0
            ) - 1.0)
                .abs()
                < 1e-6
        );

        // 2. Real cliff starting at x = +0.52 m (no continuing support beyond) must hard-brake.
        let mut sup_cliff = vec![0u8; bytes];
        let mut kf_cliff = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..pin_x {
                set_bit(&mut sup_cliff, sx, sy, ix, iy, fz);
            }
            for ix in pin_x..76 {
                for iz in (fz - 5)..=(fz - 4) {
                    set_bit(&mut kf_cliff, sx, sy, ix, iy, iz);
                }
            }
        }
        let v_cliff = grid.view(bits).with_surface_layers(&sup_cliff, &obs, &kf_cliff);
        assert_eq!(
            v_cliff.braking_occupancy_full_body(
                start, 0.0, 0.0, profile.support_height_m, 0.6, 0.0, 0.0, 0.15, 1.0, 2.0
            ),
            1,
            "real cliff ahead must strictly hard-brake"
        );
    }

    // Combined yaw/pitch/roll 3D SAT parity across cached cols, uncached cols, and raw bitmap,
    // plus non-identity grid_from_planning transform and 180-deg inverted orientation check.
    #[test]
    fn rot_tilt_sat_parity() {
        let (sx, sy, sz, res) = (64usize, 64usize, 48usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -2.56, -0.96];
        cfg.aabb_max = [2.56, 2.56, 2.88];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let sup = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let base_pos = [0.0, 0.0, 0.80];

        // 1. Combined yaw + pitch + roll (positive and negative) 3-way parity.
        for &(yaw, pitch, roll) in &[(0.65_f64, 0.52_f64, 0.30_f64), (-0.80, -0.45, -0.25)] {
            let (syaw, cyaw) = yaw.sin_cos();
            let (sp, cp) = pitch.sin_cos();
            let (sr, cr) = roll.sin_cos();
            let ex = [cp * cyaw, cp * syaw, sp];
            let ey = [-sp * sr * cyaw - cr * syaw, -sp * sr * syaw + cr * cyaw, cp * sr];
            let ez = [-sp * cr * cyaw + sr * syaw, -sp * cr * syaw - sr * cyaw, cp * cr];
            let torso = base_pos;
            let p_in = [
                torso[0] + 0.44 * ex[0] + 0.27 * ey[0] + 0.30 * ez[0],
                torso[1] + 0.44 * ex[1] + 0.27 * ey[1] + 0.30 * ez[1],
                torso[2] + 0.44 * ex[2] + 0.27 * ey[2] + 0.30 * ez[2],
            ];
            let p_out = [
                torso[0] + 0.62 * ex[0] + 0.45 * ey[0] + 0.48 * ez[0],
                torso[1] + 0.62 * ex[1] + 0.45 * ey[1] + 0.48 * ez[1],
                torso[2] + 0.62 * ex[2] + 0.45 * ey[2] + 0.48 * ez[2],
            ];
            for (pt, expected, tag) in [(p_in, 1, "tilted corner hit"), (p_out, 0, "tilted corner clear")] {
                let mut obs = vec![0u8; bytes];
                set_bit(
                    &mut obs,
                    sx,
                    sy,
                    grid.axes[0].index(pt[0]) as usize,
                    grid.axes[1].index(pt[1]) as usize,
                    grid.axes[2].index(pt[2]) as usize,
                );
                let mut obs_cols = Vec::new();
                let sup_cols = vec![0u128; sx * sy];
                build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
                let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
                let v_raw = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
                let v_cols = v_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
                let v_cache = v_cols.with_support_cache(&cache);
                assert_eq!(v_raw.full_body_occupancy_3d(base_pos, yaw, pitch, roll), expected, "{tag} (raw)");
                assert_eq!(v_cols.full_body_occupancy_3d(base_pos, yaw, pitch, roll), expected, "{tag} (cols)");
                assert_eq!(v_cache.full_body_occupancy_3d(base_pos, yaw, pitch, roll), expected, "{tag} (cache)");
            }
        }

        // 2. Non-identity grid_from_planning transform (+90 deg yaw + translation).
        let mut cfg_rot = cfg;
        cfg_rot.grid_from_planning_translation = [0.20, -0.30, 0.10];
        cfg_rot.grid_from_planning_yaw = std::f64::consts::FRAC_PI_2;
        cfg_rot.grid_from_planning_cos = 0.0;
        cfg_rot.grid_from_planning_sin = 1.0;
        let grid_rot = ScanGrid::from_parts(&cfg_rot, Vec::new(), Vec::new()).with_body_profile(profile);
        let mut obs_rot = vec![0u8; bytes];
        // Planning [0, 0, 0.50], yaw = 0 -> grid [0.20, -0.30, 0.60], facing +Y.
        // Voxel at grid [0.20, +0.10, 0.72] sits 40 cm ahead along +Y (inside front nose).
        set_bit(
            &mut obs_rot,
            sx,
            sy,
            grid_rot.axes[0].index(0.20) as usize,
            grid_rot.axes[1].index(0.10) as usize,
            grid_rot.axes[2].index(0.72) as usize,
        );
        let v_rot = grid_rot.view(bits).with_surface_layers(&sup, &obs_rot, &kf);
        assert_eq!(v_rot.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.0, 0.0), 1);
        obs_rot.fill(0);
        // Voxel at grid [0.64, -0.30, 0.72] sits 44 cm to +X (lateral > 31 cm half-width -> clear).
        set_bit(
            &mut obs_rot,
            sx,
            sy,
            grid_rot.axes[0].index(0.64) as usize,
            grid_rot.axes[1].index(-0.30) as usize,
            grid_rot.axes[2].index(0.72) as usize,
        );
        let v_rot_clear = grid_rot.view(bits).with_surface_layers(&sup, &obs_rot, &kf);
        assert_eq!(v_rot_clear.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.0, 0.0), 0);

        // 3. 180-deg inverted orientation (sp=0, cp=-1) must NOT take upright fast path.
        // With `torso_g = pos_g`, upright `up_obb` spans `[base_z, base_z + 0.35]` whereas
        // inverted `cp=-1` flips `up_obb` to `[base_z - 0.35, base_z]`.
        let mut obs_inv = vec![0u8; bytes];
        let z_inv = base_pos[2] + 0.20;
        set_bit(
            &mut obs_inv,
            sx,
            sy,
            grid.axes[0].index(0.0) as usize,
            grid.axes[1].index(0.0) as usize,
            grid.axes[2].index(z_inv) as usize,
        );
        let mut obs_cols = Vec::new();
        let sup_cols = vec![0u128; sx * sy];
        build_z_cols_u128(&obs_inv, sx, sy, sz, &mut obs_cols);
        let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
        let v_inv = grid
            .view(bits)
            .with_surface_layers(&sup, &obs_inv, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols)
            .with_support_cache(&cache);
        assert_eq!(v_inv.full_body_occupancy_3d_sc(base_pos, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0), 1);
        assert_eq!(
            v_inv.full_body_occupancy_3d_sc(base_pos, 1.0, 0.0, 0.0, -1.0, 0.0, 1.0),
            0,
            "inverted cp=-1 pose must flip up_obb downward instead of taking upright fast path"
        );
    }

    // Contact-boundary verification: exact X/Z faces, 10 cm low curb on 8 cm grid, 4x4 block &
    // 64-bit Z word boundaries, and hit_bounds exact inclusive lower face.
    #[test]
    fn contact_boundary_precision() {
        let (sx, sy, sz, res) = (48usize, 48usize, 80usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.92, -1.92, -0.64];
        cfg.aabb_max = [1.92, 1.92, 5.76];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let sup = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let sup_cols = vec![0u128; sx * sy];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // 1. Exact X face contact: voxel [0.64, 0.72] vs lower front bumper (hl = 0.52).
        let mut obs = vec![0u8; bytes];
        let ox = grid.axes[0].index(0.68) as usize;
        let oy = grid.axes[1].index(0.0) as usize;
        let oz = grid.axes[2].index(0.32) as usize;
        set_bit(&mut obs, sx, sy, ox, oy, oz);
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
        let v = grid
            .view(bits)
            .with_surface_layers(&sup, &obs, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols)
            .with_support_cache(&cache);
        assert_eq!(v.full_body_occupancy_3d([0.12, 0.0, 0.50], 0.0, 0.0, 0.0), 1, "exact X face contact");
        assert_eq!(v.full_body_occupancy_3d([0.12 - 1e-4, 0.0, 0.50], 0.0, 0.0, 0.0), 0, "0.1 mm X clearance");

        // 2. Exact Z top face contact: voxel [0.96, 1.04] vs upper top (base_z + 0.35).
        obs.fill(0);
        let oz_top = grid.axes[2].index(1.00) as usize;
        set_bit(&mut obs, sx, sy, grid.axes[0].index(0.0) as usize, oy, oz_top);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let cache_z = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
        let vz = grid
            .view(bits)
            .with_surface_layers(&sup, &obs, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols)
            .with_support_cache(&cache_z);
        assert_eq!(vz.full_body_occupancy_3d([0.0, 0.0, 0.61], 0.0, 0.0, 0.0), 1, "exact Z face contact");
        assert_eq!(vz.full_body_occupancy_3d([0.0, 0.0, 0.61 - 1e-4], 0.0, 0.0, 0.0), 0, "0.1 mm Z clearance");

        // 3. Low curb at z in [0.08, 0.16] on 8 cm grid (floor z = 0.04, low_bot = 0.10) must block.
        obs.fill(0);
        set_bit(&mut obs, sx, sy, grid.axes[0].index(0.30) as usize, oy, grid.axes[2].index(0.12) as usize);
        let v_curb = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            v_curb.full_body_occupancy_3d([0.0, 0.0, 0.04 + profile.support_height_m], 0.0, 0.0, 0.0),
            1,
            "low curb above wheel_ground_margin must not slip under lower box on 8 cm grid"
        );

        // 4. 4x4 obs_block4_z tile boundary (ix=4, iy=4) + 64-bit Z word boundary (iz=64).
        obs.fill(0);
        let (bx_ix, bx_iy, bx_iz) = (28usize, 28usize, 64usize);
        set_bit(&mut obs, sx, sy, bx_ix, bx_iy, bx_iz);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let cache64 = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
        let v64 = grid
            .view(bits)
            .with_surface_layers(&sup, &obs, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols)
            .with_support_cache(&cache64);
        let pt64 = [
            cfg.aabb_min[0] + (bx_ix as f64 + 0.5) * res,
            cfg.aabb_min[1] + (bx_iy as f64 + 0.5) * res,
            cfg.aabb_min[2] + (bx_iz as f64 + 0.5) * res,
        ];
        assert_eq!(v64.full_body_occupancy_3d(pt64, 0.0, 0.0, 0.0), 1, "iz=64 across u64/u128 boundary");

        // 5. hit_bounds exact inclusive lower face x = 0.64 inside voxel [0.64, 0.72].
        obs.fill(0);
        set_bit(&mut obs, sx, sy, ox, oy, oz);
        let hb_face = LtNavAabb {
            center: LtNavVec3 { x: 0.64, y: 0.04, z: 0.32 },
            half_size: LtNavVec3 { x: 0.002, y: 0.002, z: 0.002 },
        };
        let grid_hb = grid.clone().with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[hb_face], res).unwrap()));
        let v_hb = grid_hb.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(v_hb.full_body_occupancy_3d([0.12, 0.0, 0.50], 0.0, 0.0, 0.0), 1, "hit_bounds inclusive lower face");
        assert_eq!(v_hb.full_body_occupancy_3d([0.10, 0.0, 0.50], 0.0, 0.0, 0.0), 0, "clear before hit_bounds face");
    }

    // Degenerate geometry safety: zero-thickness hit_bounds, NaN/Inf inputs (including fast-path
    // cp=NaN), zero-height upper profile, and sz > 128 raw bitmap fallback.
    #[test]
    fn degenerate_geom_safety() {
        let (sx, sy, sz, res) = (40usize, 40usize, 32usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.60, -1.60, -0.64];
        cfg.aabb_max = [1.60, 1.60, 1.92];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let sup = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let sup_cols = vec![0u128; sx * sy];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // 1. Zero-thickness point hit_bounds (half_size == 0).
        let mut obs = vec![0u8; bytes];
        let (ox, oy, oz) = (
            grid.axes[0].index(0.52) as usize,
            grid.axes[1].index(0.04) as usize,
            grid.axes[2].index(0.44) as usize,
        );
        set_bit(&mut obs, sx, sy, ox, oy, oz);
        let pt_hit = LtNavAabb {
            center: LtNavVec3 { x: 0.55, y: 0.04, z: 0.44 },
            half_size: LtNavVec3 { x: 0.0, y: 0.0, z: 0.0 },
        };
        let grid_pt = grid.clone().with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[pt_hit], res).unwrap()));
        let v_pt = grid_pt.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(v_pt.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.0, 0.0), 0, "point hit 3 cm ahead clears");
        assert_eq!(v_pt.full_body_occupancy_3d([0.04, 0.0, 0.50], 0.0, 0.0, 0.0), 1, "point hit inside box blocks");
        assert_eq!(v_pt.full_body_occupancy_3d([0.04, 0.0, 0.50], 0.0, 0.08, 0.05), 0, "tilted nose lifts clear of 0.55 point");
        assert_eq!(v_pt.full_body_occupancy_3d([0.08, 0.0, 0.50], 0.0, 0.08, 0.05), 1, "point hit inside tilted box blocks");

        // 2. Non-finite inputs must fail closed (-1), including fast-path cp=NaN.
        let obs_empty = vec![0u8; bytes];
        let obs_cols = vec![0u128; sx * sy];
        let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
        let vc = grid
            .view(bits)
            .with_surface_layers(&sup, &obs_empty, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols)
            .with_support_cache(&cache);
        assert_eq!(vc.full_body_occupancy_3d([f64::NAN, 0.0, 0.50], 0.0, 0.0, 0.0), -1);
        assert_eq!(vc.full_body_occupancy_3d([0.0, 0.0, f64::INFINITY], 0.0, 0.0, 0.0), -1);
        assert_eq!(vc.full_body_occupancy_3d([0.0, 0.0, 0.50], f64::NAN, 0.0, 0.0), -1);
        assert_eq!(vc.full_body_occupancy_3d_sc([0.0, 0.0, 0.50], 1.0, 0.0, 0.0, f64::NAN, 0.0, 1.0), -1);
        assert_eq!(vc.full_body_occupancy_3d_sc([0.0, 0.0, 0.50], 1.0, 0.0, 0.0, 1.0, 0.0, f64::INFINITY), -1);

        // 3. Degenerate zero-height upper box: lower box still detects collisions & OOB.
        let mut prof_no_up = profile;
        prof_no_up.upper_clearance_below_m = 0.0;
        prof_no_up.upper_clearance_above_m = 0.0;
        let g_noup = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(prof_no_up);
        let v_noup = g_noup.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(v_noup.full_body_occupancy_3d([0.04, 0.0, 0.50], 0.0, 0.0, 0.0), 1);
        assert_eq!(v_noup.full_body_occupancy_3d([0.0, 0.0, -0.50], 0.0, 0.0, 0.0), -1);

        // 4. Tall grid sz = 140 (> 128) forces raw Z-major bitmap fallback with hit_bounds.
        let (sx2, sy2, sz2) = (32usize, 32usize, 140usize);
        let bytes2 = (sx2 * sy2 * sz2).div_ceil(8);
        let mut cfg2 = make_cfg(sx2 as i32, sy2 as i32, sz2 as i32, res);
        cfg2.aabb_min = [-1.28, -1.28, -0.64];
        cfg2.aabb_max = [1.28, 1.28, -0.64 + sz2 as f64 * res];
        let mut obs2 = vec![0u8; bytes2];
        let sup2 = vec![0u8; bytes2];
        let kf2 = vec![0u8; bytes2];
        let inf2 = vec![0u8; bytes2];
        let meas2 = vec![0u8; bytes2];
        let bits2 = ScanBitmaps { inflated: &inf2, measured: &meas2 };
        let g2_base = ScanGrid::from_parts(&cfg2, Vec::new(), Vec::new()).with_body_profile(profile);
        let iz_hi = 130usize;
        let z_hi = cfg2.aabb_min[2] + (iz_hi as f64 + 0.5) * res;
        set_bit(&mut obs2, sx2, sy2, g2_base.axes[0].index(0.52) as usize, g2_base.axes[1].index(0.04) as usize, iz_hi);
        let hb2 = LtNavAabb {
            center: LtNavVec3 { x: 0.55, y: 0.04, z: z_hi },
            half_size: LtNavVec3 { x: 0.005, y: 0.005, z: 0.01 },
        };
        let g2 = g2_base.with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[hb2], res).unwrap()));
        let v2 = g2.view(bits2).with_surface_layers(&sup2, &obs2, &kf2);
        assert_eq!(v2.full_body_occupancy_3d([0.04, 0.0, z_hi], 0.0, 0.0, 0.0), 0, "sz>128 hit_bounds clear");
        assert_eq!(v2.full_body_occupancy_3d([0.08, 0.0, z_hi], 0.0, 0.0, 0.0), 1, "sz>128 hit_bounds hit");
    }

    // Unknown occupancy & partial-OOB safety: unobserved hit_bounds voxels remain conservatively
    // blocked, partial OOB still catches in-bounds obstacles (1 beats -1), and Blocked->Unobserved
    // braking transitions hard-stop.
    #[test]
    fn unknown_occ_and_partial_oob() {
        let (sx, sy, sz, res) = (48usize, 40usize, 32usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-1.92, -1.60, -0.64];
        cfg.aabb_max = [1.92, 1.60, 1.92];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let sup = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // 1. Obstacle voxel without any hit_bounds sample (e.g. synthetic glass barrier) -> blocked (1).
        let mut obs = vec![0u8; bytes];
        set_bit(
            &mut obs,
            sx,
            sy,
            grid.axes[0].index(0.20) as usize,
            grid.axes[1].index(0.0) as usize,
            grid.axes[2].index(0.50) as usize,
        );
        let unrelated = LtNavAabb {
            center: LtNavVec3 { x: -1.20, y: -1.20, z: 0.50 },
            half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.01 },
        };
        let g_unobs_hb = grid.clone().with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[unrelated], res).unwrap()));
        let g_empty_hb = grid.clone().with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[], res).unwrap()));
        for g_test in [&g_unobs_hb, &g_empty_hb] {
            let v = g_test.view(bits).with_surface_layers(&sup, &obs, &kf);
            assert_eq!(v.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.0, 0.0), 1, "unobserved hit_bounds must stay blocked");
            assert_eq!(v.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.15, 0.0), 1, "unobserved hit_bounds pitched must stay blocked");
        }

        // 2. Partial OOB (upper box pokes 5 cm above aabb_max[2] = 1.92 at base_z = 1.62):
        // empty grid returns -1, but an in-bounds obstacle hitting the upper box MUST return 1.
        let obs_empty = vec![0u8; bytes];
        let v_oob_empty = grid.view(bits).with_surface_layers(&sup, &obs_empty, &kf);
        assert_eq!(v_oob_empty.full_body_occupancy_3d([0.0, 0.0, 1.62], 0.0, 0.0, 0.0), -1);
        let mut obs_up_in = vec![0u8; bytes];
        set_bit(
            &mut obs_up_in,
            sx,
            sy,
            grid.axes[0].index(0.0) as usize,
            grid.axes[1].index(0.0) as usize,
            grid.axes[2].index(1.80) as usize,
        );
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&obs_up_in, sx, sy, sz, &mut obs_cols);
        let v_oob_hit = grid
            .view(bits)
            .with_surface_layers(&sup, &obs_up_in, &kf)
            .with_surface_layer_cols(&[], &obs_cols);
        assert_eq!(
            v_oob_hit.full_body_occupancy_3d([0.0, 0.0, 1.62], 0.0, 0.0, 0.0),
            1,
            "partial up_oob must still catch in-bounds upper obstacle (1 beats -1)"
        );
        // Same for partial low_oob protruding past aabb_max[0] = 1.92 at x = 1.45 (front = 1.97).
        assert_eq!(v_oob_empty.full_body_occupancy_3d([1.45, 0.0, 0.50], 0.0, 0.0, 0.0), -1);
        let mut obs_low_in = vec![0u8; bytes];
        set_bit(
            &mut obs_low_in,
            sx,
            sy,
            grid.axes[0].index(1.20) as usize,
            grid.axes[1].index(0.0) as usize,
            grid.axes[2].index(0.30) as usize,
        );
        let v_low_oob_hit = grid.view(bits).with_surface_layers(&sup, &obs_low_in, &kf);
        assert_eq!(
            v_low_oob_hit.full_body_occupancy_3d([1.45, 0.0, 0.50], 0.0, 0.0, 0.0),
            1,
            "partial low_oob must still catch in-bounds lower obstacle (1 beats -1)"
        );

        // 3. Braking transition Supported -> 1-voxel Blocked edge -> Unobserved blind-zone void
        // must hard-brake (never bridge a cliff into unknown space).
        let fz = grid.axes[2].index(0.04) as usize;
        let edge_x = grid.axes[0].index(0.52) as usize;
        let mut sup_ledge = vec![0u8; bytes];
        let mut kf_edge = vec![0u8; bytes];
        for iy in 4..36 {
            for ix in 4..edge_x {
                set_bit(&mut sup_ledge, sx, sy, ix, iy, fz);
            }
            // Only the 1-voxel cliff rim has kf drop-off; beyond edge_x is blind-zone Unobserved.
            for iz in (fz - 5)..=(fz - 4) {
                set_bit(&mut kf_edge, sx, sy, edge_x, iy, iz);
            }
        }
        let v_blind_cliff = grid.view(bits).with_surface_layers(&sup_ledge, &obs_empty, &kf_edge);
        assert_eq!(
            v_blind_cliff.braking_occupancy_full_body(
                [0.0, 0.0, 0.04 + profile.support_height_m],
                0.0,
                0.0,
                profile.support_height_m,
                0.6,
                0.0,
                0.0,
                0.15,
                1.0,
                2.0,
            ),
            1,
            "Blocked->Unobserved blind-zone cliff must strictly hard-brake"
        );
    }

    // Surface-layer escape_clear_supported passes 2F slabs over 1F (with rear shadow) and
    // 25 cm stairs while vetoing upper-deck edge drops; estimate_forward_pitch prefers
    // classified tread_ahead over raw bits.measured STEP_MAX_DZ=0.22 preemption.
    #[test]
    fn escape_multifloor_and_25cm_pitch() {
        let (sx, sy, sz, res) = (80usize, 48usize, 48usize, 0.05_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.0, -1.2, 0.0];
        cfg.aabb_max = [2.0, 1.2, 2.4];
        let profile = BodyProfile3d {
            support_height_m: 0.35,
            wheelbase_half_m: 0.25,
            track_half_m: 0.14,
            max_step_height_m: 0.25,
            ..BodyProfile3d::default()
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];

        // 1F at z = 0.075 (iz = 1) everywhere; 2F slab at z = 1.475 (iz = 29) for x in [-1.4, 0.4]
        // with a short rear shadow gap in (-0.30, -0.05) and room air underneath (below slab core).
        let iz_1f = 1usize;
        let iz_2f = 29usize;
        for iy in 4..44 {
            for ix in 4..76 {
                let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
                set_bit(&mut meas, sx, sy, ix, iy, iz_1f);
                set_bit(&mut sup, sx, sy, ix, iy, iz_1f);
                if (-1.40..=0.40).contains(&x) && !(-0.30..-0.05).contains(&x) {
                    set_bit(&mut meas, sx, sy, ix, iy, iz_2f);
                    set_bit(&mut sup, sx, sy, ix, iy, iz_2f);
                }
                if (-1.40..=0.40).contains(&x) {
                    for iz in (iz_2f - 10)..(iz_2f - 1) {
                        set_bit(&mut kf, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        // Deck edge drop-off air at x > 0.40 piercing iz_2f.
        for iy in 4..44 {
            for ix in 4..76 {
                let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
                if x > 0.40 {
                    for iz in (iz_2f - 6)..=(iz_2f + 2) {
                        set_bit(&mut kf, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let p2f = [0.0, 0.0, 1.475 + profile.support_height_m];
        assert!(
            view.escape_clear_supported(p2f, 0.0, [-0.30, 0.0, p2f[2]], profile.support_height_m),
            "2F slab over 1F with short rear shadow must not be falsely vetoed as a cliff"
        );
        assert!(
            !view.escape_clear_supported(p2f, 0.0, [0.40, 0.0, p2f[2]], profile.support_height_m),
            "stepping off 2F slab edge must remain vetoed"
        );

        // 25 cm stair step (iz = 4 -> 9 -> 14, +0.25 m per step > SURFACE_MAX_DZ_M=0.23):
        // lower raw clutter in `meas` (that yields negative raw pitch) must not preempt
        // classified rising `tread_ahead`.
        let mut meas_st = vec![0u8; bytes];
        let mut sup_st = vec![0u8; bytes];
        let kf_st = vec![0u8; bytes];
        for iy in 6..42 {
            for ix in 4..76 {
                let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
                let iz_s = if x < 0.25 {
                    4
                } else if x < 0.65 {
                    9
                } else {
                    14
                };
                set_bit(&mut sup_st, sx, sy, ix, iy, iz_s);
                let iz_m = if x < 0.25 {
                    4
                } else if x < 0.65 {
                    2
                } else {
                    1
                };
                set_bit(&mut meas_st, sx, sy, ix, iy, iz_m);
            }
        }
        let bits_st = ScanBitmaps { inflated: &inf, measured: &meas_st };
        let v_st = grid.view(bits_st).with_surface_layers(&sup_st, &obs, &kf_st);
        let p_st = [0.0, 0.0, 0.225 + profile.support_height_m];
        assert!(
            grid.estimate_forward_pitch(bits_st, p_st, 0.0, profile.support_height_m) < -0.08,
            "raw probe fixture should produce negative pitch that previously preempted tread_ahead"
        );
        assert!(
            v_st.escape_clear_supported(p_st, 0.0, [0.35, 0.0, p_st[2]], profile.support_height_m),
            "25 cm stair escape must succeed without 0.23 m follow_surface_endpoint cap"
        );
        let pitch = v_st.estimate_forward_pitch(p_st, 0.0, profile.support_height_m);
        assert!(
            pitch > 0.25,
            "surface-layer estimate_forward_pitch must prefer classified +25 cm tread_ahead, got {pitch:.3}"
        );
    }

    // Elevated 35 deg switchback stair over sub-stair air compares each observed wheel
    // against its own pitched wheel_ref_z instead of the dropped wheel's wheel_ref_z.
    #[test]
    fn elevated_stair_pitched_slab() {
        let (sx, sy, sz, res) = (64usize, 48usize, 48usize, 0.08_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.56, -1.92, -0.80];
        cfg.aabb_max = [2.56, 1.92, 3.04];
        let profile = BodyProfile3d::default();
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        let pitch = 35.0_f64.to_radians();
        let tan_p = pitch.tan();
        let ref_floor_z = 1.40_f64;
        let wb_xy = profile.wheelbase_half_m * pitch.cos();
        let fl_x = grid.axes[0].index(wb_xy) as usize;
        let fl_y = grid.axes[1].index(profile.track_half_m) as usize;

        let mut sup = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..60 {
                let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
                let z = ref_floor_z + x * tan_p;
                let iz = grid.axes[2].index(z);
                if iz >= 6 && (iz as usize) + 2 < sz {
                    let iz_u = iz as usize;
                    // Open sub-stair room air below the elevated switchback stair.
                    for kz in (iz_u - 6)..=(iz_u - 4) {
                        set_bit(&mut kf, sx, sy, ix, iy, kz);
                    }
                    // 1-cell tread shadow directly at FL wheel center (recovered from 3x3 patch).
                    if ix != fl_x || iy != fl_y {
                        set_bit(&mut sup, sx, sy, ix, iy, iz_u);
                    }
                }
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
        let v_exact = grid
            .view(bits)
            .with_surface_layers(&sup, &obs, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        let v_cache = v_exact.with_support_cache(&cache);
        let ref_base_z = ref_floor_z + profile.support_height_m;
        assert!(
            matches!(
                v_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, pitch),
                SupportQuery::Supported(_)
            ),
            "35 deg elevated stair over sub-stair air must stay Supported (exact)"
        );
        assert!(
            matches!(
                v_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, pitch),
                SupportQuery::Supported(_)
            ),
            "35 deg elevated stair over sub-stair air must stay Supported (cache)"
        );
    }

    // Dense bridge probes detect a narrow observed floor strip beyond a near-torso shadow
    // while still vetoing an actual unobserved drop with no floor beyond the target.
    #[test]
    fn escape_bridge_dense_floor_strip() {
        let (sx, sy, sz, res) = (80usize, 48usize, 32usize, 0.05_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
        cfg.aabb_min = [-2.0, -1.2, 0.0];
        cfg.aabb_max = [2.0, 1.2, 1.6];
        let profile = BodyProfile3d {
            support_height_m: 0.35,
            wheelbase_half_m: 0.25,
            track_half_m: 0.14,
            max_step_height_m: 0.25,
            ..BodyProfile3d::default()
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        let inf = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let iz_f = 2usize; // z = 0.125
        // Floor under front wheels at x in [0.15, 0.35] so start_has_floor is true,
        // and a narrow observed floor strip at x = -0.725 (caught by d = dist + 0.36 = 0.71,
        // missed by the previous sparse probes at 0.47, 0.65, 0.85).
        for iy in 6..42 {
            for ix in 4..76 {
                let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
                if (0.15..=0.35).contains(&x) || (-0.75..=-0.70).contains(&x) {
                    set_bit(&mut meas, sx, sy, ix, iy, iz_f);
                    set_bit(&mut sup, sx, sy, ix, iy, iz_f);
                }
            }
        }
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
        let pos = [0.0, 0.0, 0.125 + profile.support_height_m];
        assert!(
            view.escape_clear_supported(pos, 0.0, [-0.35, 0.0, pos[2]], profile.support_height_m),
            "dense bridge probe must detect observed floor strip at x=-0.725"
        );
        assert!(
            !view.escape_clear_supported(pos, 0.0, [0.35, 0.0, pos[2]], profile.support_height_m),
            "true unobserved drop with no floor beyond +0.35 must stay vetoed"
        );
    }
}
