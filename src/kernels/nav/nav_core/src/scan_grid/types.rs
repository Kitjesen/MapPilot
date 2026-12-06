//! C-ABI structs, `ScanBody`, `GridAxis`, B-spline helpers, and 2D/bit geometry utilities.

use crate::body::{self, LtNavBodyPart, LtNavTerrainSurface};

use super::INLINE_BODY_PARTS;

pub const LT_SCAN_TRAJ_HIT_INVALID: i32 = -1;
pub const LT_SCAN_TRAJ_HIT_CLEAR: i32 = 0;
pub const LT_SCAN_TRAJ_HIT_STATIC: i32 = 1;
pub const LT_SCAN_TRAJ_HIT_DYNAMIC: i32 = 2;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtScanBsplineCheckResult {
    pub hit_kind: i32,
    pub hit_time_s: f64,
    pub hit_static_checked: u8,
}

#[derive(Clone, Copy)]
pub struct ScanBspline3d<'a> {
    pub controls: &'a [f64],
    pub cols: usize,
    pub degree: usize,
    pub last_knot: usize,
    pub knots: &'a [f64],
    pub uniform_knots: bool,
    pub uniform_step: f64,
}

impl<'a> ScanBspline3d<'a> {
    #[inline]
    pub fn eval_t(&self, time: f64) -> [f64; 3] {
        crate::bspline::evaluate_de_boor_3d(
            self.controls,
            self.cols,
            self.degree,
            self.last_knot,
            self.knots,
            self.uniform_knots,
            self.uniform_step,
            time + self.knots[self.degree],
        )
    }
}

// Keep small body-part surface caches inline on the stack to avoid per-tick heap allocations.
#[allow(clippy::large_enum_variant)]
pub(super) enum PartSurfaceCache {
    Inline {
        buf: [Option<LtNavTerrainSurface>; INLINE_BODY_PARTS],
        len: usize,
    },
    Heap(Vec<Option<LtNavTerrainSurface>>),
}

impl PartSurfaceCache {
    #[inline]
    pub(super) fn new(len: usize) -> Self {
        if len <= INLINE_BODY_PARTS {
            Self::Inline {
                buf: [None; INLINE_BODY_PARTS],
                len,
            }
        } else {
            Self::Heap(vec![None; len])
        }
    }

    #[inline]
    pub(super) fn as_mut_slice(&mut self) -> &mut [Option<LtNavTerrainSurface>] {
        match self {
            Self::Inline { buf, len } => &mut buf[..*len],
            Self::Heap(vec) => vec.as_mut_slice(),
        }
    }
}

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
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtScanClearanceSample {
    pub distance_m: f64,
    pub normal_x: f64,
    pub normal_y: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanClearanceDeparture {
    pub origin: [f64; 3],
    pub current_yaw: f64,
    pub min_clearance_m: f64,
    pub max_distance_m: f64,
    pub preview_yaw: f64,
    pub has_preview_yaw: u8,
    pub can_start: u8,
    pub started: u8,
    pub active: u8,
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

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanBodyConfig {
    pub parts: *const LtNavBodyPart,
    pub part_count: usize,
    pub margin_m: f64,
    pub horizontal_margin_m: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ScanBitmaps<'a> {
    pub inflated: &'a [u8],
    pub measured: &'a [u8],
}

#[derive(Clone, Debug)]
pub struct ScanBody {
    pub parts: Vec<LtNavBodyPart>,
    pub margin_m: f64,
    pub horizontal_margin_m: f64,
    pub sweep_radius: f64,
    pub source_sweep_radius: f64,
}

impl ScanBody {
    pub fn new(parts: Vec<LtNavBodyPart>, margin_m: f64, horizontal_margin_m: f64) -> Option<Self> {
        if parts.is_empty() || !margin_m.is_finite() || !horizontal_margin_m.is_finite() {
            return None;
        }
        let sweep_radius = body::sweep_radius(&parts, margin_m, horizontal_margin_m);
        let source_sweep_radius = body::sweep_radius(&parts, 0.0, 0.0);
        Some(Self {
            parts,
            margin_m,
            horizontal_margin_m,
            sweep_radius,
            source_sweep_radius,
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GridAxis {
    pub resolution: f64,
    pub base: i64,
    pub phase: f64,
}

impl GridAxis {
    #[inline]
    pub fn new(minimum: f64, cell_size: f64) -> Self {
        let origin = minimum / cell_size;
        let base = origin.round() as i64;
        let mut phase = origin - (base as f64);
        let rounding = 4.0 * f64::EPSILON * (1.0_f64).max(origin.abs());
        if phase.abs() <= rounding {
            phase = 0.0;
        }
        Self {
            resolution: cell_size,
            base,
            phase,
        }
    }

    #[inline(always)]
    pub fn coordinate(&self, value: f64) -> f64 {
        value / self.resolution - self.phase
    }

    #[inline(always)]
    pub fn index(&self, value: f64) -> i64 {
        (self.coordinate(value).floor() as i64) - self.base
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
pub(super) fn distance_2d(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

#[inline(always)]
pub(super) fn finite_vec3(p: [f64; 3]) -> bool {
    p[0].is_finite() && p[1].is_finite() && p[2].is_finite()
}

#[inline]
pub(super) fn point_segment_squared(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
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
pub(super) fn segment_squared(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> f64 {
    let ax = b[0] - a[0];
    let ay = b[1] - a[1];
    let bx = d[0] - c[0];
    let by = d[1] - c[1];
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

#[inline(always)]
pub(super) fn load_le_u64(src: &[u8], offset: usize) -> u64 {
    let mut bytes = [0u8; 8];
    bytes.copy_from_slice(&src[offset..offset + 8]);
    u64::from_le_bytes(bytes)
}

#[inline(always)]
pub(super) fn read_word_at_signed_bit(words: &[u64], bit_count: usize, bit_pos: i64) -> u64 {
    let word_count = words.len();
    if bit_pos >= (bit_count as i64) || bit_pos + 64 <= 0 {
        return 0;
    }
    if bit_pos >= 0 {
        let u_pos = bit_pos as usize;
        let word_idx = u_pos >> 6;
        let shift = (u_pos & 63) as u32;
        let lo = if word_idx < word_count {
            words[word_idx]
        } else {
            0
        };
        if shift == 0 {
            return lo;
        }
        let hi = if word_idx + 1 < word_count {
            words[word_idx + 1]
        } else {
            0
        };
        (lo >> shift) | (hi << (64 - shift))
    } else {
        words[0] << ((-bit_pos) as u32)
    }
}
