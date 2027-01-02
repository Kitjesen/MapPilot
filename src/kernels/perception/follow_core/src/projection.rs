//! Pure-Rust 2D-to-3D person depth projection with optional Brown-Conrady undistortion.

use crate::types::{CameraIntrinsics, DepthBuffer, DepthPixels, Transform3D};

const PERSON_DEPTH_BIN_M: f64 = 0.12;
const PERSON_DEPTH_MAX_BINS: f64 = 100_000.0;
const PERSON_DEPTH_MIN_PIXELS: usize = 12;
const PERSON_DEPTH_MIN_FRACTION: f64 = 0.04;
const PERSON_DEPTH_ANCHOR_X: f64 = 0.50;
const PERSON_DEPTH_ANCHOR_Y: f64 = 0.35;
const PERSON_DEPTH_PATCH_HALF_WIDTH: f64 = 0.12;
const PERSON_DEPTH_PATCH_HALF_HEIGHT: f64 = 0.12;
const PERSON_DEPTH_SHOULDER_ANCHOR_Y: f64 = 0.15;
const PERSON_DEPTH_SHOULDER_HALF_HEIGHT: f64 = 0.07;
const PERSON_DEPTH_SHOULDER_MIN_FRACTION: f64 = 0.15;

pub fn median_f64(vals: &mut [f64]) -> f64 {
    let n = vals.len();
    if n == 0 {
        return 0.0;
    }
    // Avoid select_nth_unstable_by worst-case partitioning on constant quantized depth plateaus.
    let first = vals[0];
    let first_bits = first.to_bits();
    if vals.iter().all(|&x| x.to_bits() == first_bits) {
        return first;
    }
    let mid = n / 2;
    let (_, hi, _) = vals.select_nth_unstable_by(mid, f64::total_cmp);
    let hi_val = *hi;
    if n % 2 == 1 {
        hi_val
    } else {
        let lo_val = vals[..mid]
            .iter()
            .copied()
            .max_by(f64::total_cmp)
            .unwrap_or(hi_val);
        0.5 * (lo_val + hi_val)
    }
}

/// Iterative Brown-Conrady inverse distortion matching `cv2.undistortPoints` normalized coordinates.
pub fn undistort_normalized_ray(u: f64, v: f64, k: &CameraIntrinsics) -> [f64; 2] {
    let x0 = (u - k.cx) / k.fx;
    let y0 = (v - k.cy) / k.fy;
    if !k.has_distortion() {
        return [x0, y0];
    }
    let [k1, k2, p1, p2, k3] = k.dist;
    let mut x = x0;
    let mut y = y0;
    for _ in 0..5 {
        let r2 = x * x + y * y;
        let radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
        if !radial.is_finite() || radial.abs() < 1e-12 {
            return [f64::NAN, f64::NAN];
        }
        let dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        let dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        x = (x0 - dx) / radial;
        y = (y0 - dy) / radial;
    }
    [x, y]
}

fn anchor_patch(
    [x1, y1, box_w, box_h]: [usize; 4],
    [w, h]: [usize; 2],
    anchor_y: f64,
    half_height: f64,
) -> Option<([f64; 2], usize, usize, usize, usize)> {
    let anchor_u = x1 as f64 + PERSON_DEPTH_ANCHOR_X * box_w as f64;
    let anchor_v = y1 as f64 + anchor_y * box_h as f64;
    let half_w = (((box_w as f64) * PERSON_DEPTH_PATCH_HALF_WIDTH).round_ties_even() as isize).max(2);
    let half_h = (((box_h as f64) * half_height).round_ties_even() as isize).max(2);
    let cu = anchor_u.round_ties_even() as isize;
    let cv = anchor_v.round_ties_even() as isize;
    let px1 = (cu - half_w).max(0) as usize;
    let px2 = ((cu + half_w + 1).max(0) as usize).min(w);
    let py1 = (cv - half_h).max(0) as usize;
    let py2 = ((cv + half_h + 1).max(0) as usize).min(h);
    if px2 <= px1 || py2 <= py1 {
        return None;
    }
    Some(([anchor_u, anchor_v], px1, px2, py1, py2))
}

#[inline]
fn collect_histogram_layers(
    depths: &[f64],
    min_depth: f64,
    max_depth: f64,
    bin_count: usize,
    first_only: bool,
    counts: &mut [i64],
    full: &mut [i64],
) -> Vec<(f64, f64)> {
    let span = max_depth - min_depth;
    let step = span / bin_count as f64;
    let inv_span = (bin_count as f64) / span;
    let required = (PERSON_DEPTH_MIN_PIXELS as i64)
        .max(((depths.len() as f64) * PERSON_DEPTH_MIN_FRACTION).ceil() as i64);
    let edge_at = |k: usize| -> f64 {
        if k >= bin_count {
            max_depth
        } else {
            min_depth + (k as f64) * step
        }
    };

    for &d in depths {
        let scaled = (d - min_depth) * inv_span;
        let mut idx = if scaled <= 0.0 {
            0
        } else {
            (scaled as usize).min(bin_count - 1)
        };
        while idx > 0 && d < min_depth + (idx as f64) * step {
            idx -= 1;
        }
        while idx + 1 < bin_count && d >= min_depth + ((idx + 1) as f64) * step {
            idx += 1;
        }
        counts[idx] += 1;
    }

    for (i, &c) in counts.iter().enumerate() {
        full[i] += c;
        full[i + 1] += c;
        full[i + 2] += c;
    }
    let out_len = bin_count.max(3);
    let start = (full.len() - out_len) / 2;
    let support = &full[start..start + out_len];

    let mut bounds = Vec::new();
    let mut prev: Option<usize> = None;
    for (seed, &sup) in support.iter().enumerate() {
        if sup < required || prev.is_some_and(|p| seed <= p + 2) {
            continue;
        }
        let mut peak = seed;
        while peak + 1 < bin_count
            && (support[peak + 1] > support[peak]
                || (support[peak + 1] == support[peak] && counts[peak + 1] > counts[peak]))
        {
            peak += 1;
        }
        if prev.is_some_and(|p| peak <= p + 2) {
            continue;
        }
        prev = Some(peak);
        let lo = edge_at(peak.saturating_sub(1).min(bin_count));
        let hi = edge_at((peak + 2).min(bin_count));
        if depths.iter().filter(|&&d| d >= lo && d <= hi).count() as i64 >= required {
            bounds.push((lo, hi));
            if first_only {
                break;
            }
        }
    }
    bounds
}

fn histogram_layers(
    depths: &[f64],
    min_depth: f64,
    max_depth: f64,
    first_only: bool,
) -> Vec<(f64, f64)> {
    if depths.len() < PERSON_DEPTH_MIN_PIXELS {
        return Vec::new();
    }
    let span = max_depth - min_depth;
    if !span.is_finite() || span <= 0.0 {
        return Vec::new();
    }
    let bins_f = (span / PERSON_DEPTH_BIN_M).ceil().max(1.0);
    if !bins_f.is_finite() || bins_f > PERSON_DEPTH_MAX_BINS {
        return Vec::new();
    }
    let bin_count = bins_f as usize;
    if bin_count <= 64 {
        let mut counts = [0i64; 64];
        let mut full = [0i64; 66];
        collect_histogram_layers(
            depths,
            min_depth,
            max_depth,
            bin_count,
            first_only,
            &mut counts[..bin_count],
            &mut full[..bin_count + 2],
        )
    } else {
        let mut counts = vec![0i64; bin_count];
        let mut full = vec![0i64; bin_count + 2];
        collect_histogram_layers(
            depths,
            min_depth,
            max_depth,
            bin_count,
            first_only,
            &mut counts,
            &mut full,
        )
    }
}

fn patch_valid_depths(
    depth: &DepthBuffer,
    x1: usize,
    x2: usize,
    y1: usize,
    y2: usize,
) -> Vec<f64> {
    let w = depth.width as usize;
    let h = depth.height as usize;
    let scale = depth.scale_m;
    let [lo, hi] = depth.range_m;
    if !scale.is_finite() || scale <= 0.0 || y2 > h || x2 > w {
        return Vec::new();
    }
    let mut out = Vec::with_capacity((x2 - x1) * (y2 - y1));
    match &depth.pixels {
        DepthPixels::U16(px) => {
            if px.len() < w.saturating_mul(h) {
                return out;
            }
            let min_raw = (lo / scale).ceil().max(1.0).min(u16::MAX as f64 + 1.0) as u32;
            let max_raw = (hi / scale).floor().clamp(0.0, u16::MAX as f64) as u32;
            if min_raw > max_raw {
                return out;
            }
            let (min_u16, max_u16) = (min_raw as u16, max_raw as u16);
            for r in y1..y2 {
                let row = &px[r * w + x1..r * w + x2];
                for &raw in row {
                    if raw >= min_u16 && raw <= max_u16 {
                        out.push((raw as f64) * scale);
                    }
                }
            }
        }
        DepthPixels::F32(px) => {
            if px.len() < w.saturating_mul(h) {
                return out;
            }
            for r in y1..y2 {
                let row = &px[r * w + x1..r * w + x2];
                for &raw in row {
                    let z = (raw as f64) * scale;
                    if z.is_finite() && z > 0.0 && z >= lo && z <= hi {
                        out.push(z);
                    }
                }
            }
        }
    }
    out
}

const PERSON_DEPTH_STACK_BINS: usize = 128;
const PERSON_DEPTH_MAX_PEAKS: usize = 44;
const PERSON_DEPTH_MEDIAN_HIST_MAX: usize = 1024;

#[inline]
fn exact_u16_ge(target_m: f64, scale: f64, min_u16: u16, max_u16: u16) -> u16 {
    let mut r = (target_m / scale).floor().clamp(min_u16 as f64, max_u16 as f64) as u16;
    while r > min_u16 && ((r - 1) as f64) * scale >= target_m {
        r -= 1;
    }
    while r < max_u16 && (r as f64) * scale < target_m {
        r += 1;
    }
    r
}

#[inline]
fn exact_u16_le(target_m: f64, scale: f64, min_u16: u16, max_u16: u16) -> u16 {
    let mut r = (target_m / scale).ceil().clamp(min_u16 as f64, max_u16 as f64) as u16;
    while r < max_u16 && ((r + 1) as f64) * scale <= target_m {
        r += 1;
    }
    while r > min_u16 && (r as f64) * scale > target_m {
        r -= 1;
    }
    r
}

struct U16HistGrid {
    bin_count: usize,
    min_u16: u16,
    max_u16: u16,
    inv_q24: u64,
    // `bin_start[k]` is the first raw `u16` whose `raw * scale >= edge(k)` (sentinel `max_u16 + 1` at `bin_count`).
    bin_start: [u32; PERSON_DEPTH_STACK_BINS + 1],
    min_d: f64,
    max_d: f64,
    step: f64,
    scale: f64,
}

impl U16HistGrid {
    fn new(min_d: f64, max_d: f64, scale: f64) -> Option<Self> {
        let span = max_d - min_d;
        if !scale.is_finite() || scale <= 0.0 || !span.is_finite() || span <= 0.0 {
            return None;
        }
        let bins_f = (span / PERSON_DEPTH_BIN_M).ceil().max(1.0);
        if !bins_f.is_finite() || bins_f > PERSON_DEPTH_STACK_BINS as f64 {
            return None;
        }
        let min_raw = (min_d / scale).ceil().max(1.0).min(u16::MAX as f64 + 1.0) as u32;
        let max_raw = (max_d / scale).floor().clamp(0.0, u16::MAX as f64) as u32;
        if min_raw > max_raw {
            return None;
        }
        let (min_u16, max_u16) = (min_raw as u16, max_raw as u16);
        let bin_count = bins_f as usize;
        let step = span / bin_count as f64;
        let raw_step = step / scale;
        if !raw_step.is_finite() || raw_step <= 0.0 {
            return None;
        }
        let inv_q24 = ((1u64 << 24) as f64 / raw_step).min((u64::MAX / 65536) as f64) as u64;
        let mut bin_start = [0u32; PERSON_DEPTH_STACK_BINS + 1];
        bin_start[0] = min_u16 as u32;
        let inv_scale = 1.0 / scale;
        for k in 1..bin_count {
            let edge = min_d + (k as f64) * step;
            let mut r = (edge * inv_scale)
                .floor()
                .clamp(min_u16 as f64, (max_u16 as f64) + 1.0) as u32;
            while r > min_u16 as u32 && ((r - 1) as f64) * scale >= edge {
                r -= 1;
            }
            while r <= max_u16 as u32 && (r as f64) * scale < edge {
                r += 1;
            }
            bin_start[k] = r;
        }
        bin_start[bin_count] = max_u16 as u32 + 1;
        Some(Self {
            bin_count,
            min_u16,
            max_u16,
            inv_q24,
            bin_start,
            min_d,
            max_d,
            step,
            scale,
        })
    }

    #[inline(always)]
    fn edge_at(&self, k: usize) -> f64 {
        if k >= self.bin_count {
            self.max_d
        } else {
            self.min_d + (k as f64) * self.step
        }
    }

    /// Single-pass stack histogram over a `u16` patch; returns `(total_valid, peak_count, bounds)`.
    fn scan_patch_layers(
        &self,
        px: &[u16],
        w: usize,
        x1: usize,
        x2: usize,
        y1: usize,
        y2: usize,
        first_only: bool,
    ) -> (usize, usize, [(u16, u16); PERSON_DEPTH_MAX_PEAKS]) {
        let bc = self.bin_count;
        let bc_last = bc - 1;
        let mut counts = [0u32; PERSON_DEPTH_STACK_BINS];
        let mut bin_min = [u16::MAX; PERSON_DEPTH_STACK_BINS];
        let mut bin_max = [0u16; PERSON_DEPTH_STACK_BINS];

        let (min_u16, max_u16) = (self.min_u16, self.max_u16);
        let inv_q24 = self.inv_q24;
        let bin_start = &self.bin_start;
        let mut total_valid = 0usize;
        for r in y1..y2 {
            let row = &px[r * w + x1..r * w + x2];
            for &raw in row {
                if raw >= min_u16 && raw <= max_u16 {
                    let mut idx =
                        ((((raw - min_u16) as u64) * inv_q24) >> 24) as usize;
                    if idx > bc_last {
                        idx = bc_last;
                    }
                    let r32 = raw as u32;
                    if idx > 0 && r32 < bin_start[idx] {
                        idx -= 1;
                    } else if idx < bc_last && r32 >= bin_start[idx + 1] {
                        idx += 1;
                    }
                    counts[idx] += 1;
                    bin_min[idx] = bin_min[idx].min(raw);
                    bin_max[idx] = bin_max[idx].max(raw);
                    total_valid += 1;
                }
            }
        }

        let mut out = [(0u16, 0u16); PERSON_DEPTH_MAX_PEAKS];
        if total_valid < PERSON_DEPTH_MIN_PIXELS {
            return (total_valid, 0, out);
        }

        let mut full = [0u32; PERSON_DEPTH_STACK_BINS + 2];
        for i in 0..bc {
            let c = counts[i];
            full[i] += c;
            full[i + 1] += c;
            full[i + 2] += c;
        }
        let out_len = bc.max(3);
        let start = (bc + 2 - out_len) / 2;
        let support = &full[start..start + out_len];
        let required = (PERSON_DEPTH_MIN_PIXELS as u32)
            .max(((total_valid as f64) * PERSON_DEPTH_MIN_FRACTION).ceil() as u32);

        let mut n_out = 0usize;
        let mut prev: Option<usize> = None;
        for (seed, &sup) in support.iter().enumerate() {
            if sup < required || prev.is_some_and(|p| seed <= p + 2) {
                continue;
            }
            let mut peak = seed;
            while peak + 1 < bc
                && (support[peak + 1] > support[peak]
                    || (support[peak + 1] == support[peak] && counts[peak + 1] > counts[peak]))
            {
                peak += 1;
            }
            if prev.is_some_and(|p| peak <= p + 2) {
                continue;
            }
            prev = Some(peak);
            let b_lo = peak.saturating_sub(1).min(bc);
            let b_hi_excl = (peak + 2).min(bc);
            let mut win_cnt = 0u32;
            let mut l_min = u16::MAX;
            let mut l_max = 0u16;
            for b in b_lo..b_hi_excl {
                let c = counts[b];
                if c > 0 {
                    win_cnt += c;
                    l_min = l_min.min(bin_min[b]);
                    l_max = l_max.max(bin_max[b]);
                }
            }
            // Inclusive upper-edge parity: only check the rare exact boundary raw when present.
            if b_hi_excl < bc && counts[b_hi_excl] > 0 {
                let er_u32 = self.bin_start[b_hi_excl];
                if bin_min[b_hi_excl] as u32 == er_u32
                    && (er_u32 as f64) * self.scale == self.edge_at(b_hi_excl)
                {
                    let er = er_u32 as u16;
                    if win_cnt < required && win_cnt + counts[b_hi_excl] >= required {
                        let mut eq = 0u32;
                        for r in y1..y2 {
                            for &raw in &px[r * w + x1..r * w + x2] {
                                eq += u32::from(raw == er);
                            }
                        }
                        win_cnt += eq;
                    }
                    if win_cnt >= required {
                        l_min = l_min.min(er);
                        l_max = l_max.max(er);
                    }
                }
            }
            if win_cnt >= required && l_min <= l_max && n_out < PERSON_DEPTH_MAX_PEAKS {
                out[n_out] = (l_min, l_max);
                n_out += 1;
                if first_only {
                    break;
                }
            }
        }
        (total_valid, n_out, out)
    }

    /// Exact median of all `u16` samples in `[l_min, l_max]` inside the patch (zero-alloc O(N) counting sort).
    fn patch_band_median_m(
        &self,
        px: &[u16],
        w: usize,
        x1: usize,
        x2: usize,
        y1: usize,
        y2: usize,
        l_min: u16,
        l_max: u16,
    ) -> f64 {
        // Fast path: all valid samples in the winning layer share the exact same raw depth.
        if l_min == l_max {
            return (l_min as f64) * self.scale;
        }
        let span = (l_max.saturating_sub(l_min)) as usize + 1;
        if span <= PERSON_DEPTH_MEDIAN_HIST_MAX {
            let mut hist = [0u32; PERSON_DEPTH_MEDIAN_HIST_MAX];
            let mut total = 0usize;
            for r in y1..y2 {
                let row = &px[r * w + x1..r * w + x2];
                for &raw in row {
                    if raw >= l_min && raw <= l_max {
                        hist[(raw - l_min) as usize] += 1;
                        total += 1;
                    }
                }
            }
            if total == 0 {
                return 0.0;
            }
            let target_lo = (total - 1) / 2;
            let target_hi = total / 2;
            let mut acc = 0usize;
            let mut v_lo = l_min;
            let mut v_hi = l_min;
            let mut found_lo = false;
            for (off, &c) in hist[..span].iter().enumerate() {
                if c == 0 {
                    continue;
                }
                acc += c as usize;
                if !found_lo && acc > target_lo {
                    v_lo = l_min + off as u16;
                    found_lo = true;
                }
                if acc > target_hi {
                    v_hi = l_min + off as u16;
                    break;
                }
            }
            if v_lo == v_hi {
                (v_lo as f64) * self.scale
            } else {
                0.5 * ((v_lo as f64) * self.scale + (v_hi as f64) * self.scale)
            }
        } else {
            let mut vals = Vec::with_capacity((x2 - x1) * (y2 - y1));
            for r in y1..y2 {
                let row = &px[r * w + x1..r * w + x2];
                for &raw in row {
                    if raw >= l_min && raw <= l_max {
                        vals.push((raw as f64) * self.scale);
                    }
                }
            }
            median_f64(&mut vals)
        }
    }
}

fn person_depth_sample_u16(
    px: &[u16],
    w: usize,
    h: usize,
    scale: f64,
    min_d: f64,
    max_d: f64,
    [x1, y1, bw, bh]: [usize; 4],
) -> Option<[f64; 3]> {
    if px.len() < w.saturating_mul(h) {
        return None;
    }
    let grid = U16HistGrid::new(min_d, max_d, scale)?;
    let (torso_anchor, tx1, tx2, ty1, ty2) = anchor_patch(
        [x1, y1, bw, bh],
        [w, h],
        PERSON_DEPTH_ANCHOR_Y,
        PERSON_DEPTH_PATCH_HALF_HEIGHT,
    )?;
    if (tx2 - tx1) * (ty2 - ty1) < PERSON_DEPTH_MIN_PIXELS {
        return None;
    }
    let (_, n_torso, torso_bounds) =
        grid.scan_patch_layers(px, w, tx1, tx2, ty1, ty2, false);
    if n_torso == 0 {
        return None;
    }

    let shoulder = anchor_patch(
        [x1, y1, bw, bh],
        [w, h],
        PERSON_DEPTH_SHOULDER_ANCHOR_Y,
        PERSON_DEPTH_SHOULDER_HALF_HEIGHT,
    );
    let Some((shoulder_anchor, sx1, sx2, sy1, sy2)) =
        shoulder.filter(|&(_, sx1, sx2, sy1, sy2)| (sx2 - sx1) * (sy2 - sy1) >= PERSON_DEPTH_MIN_PIXELS)
    else {
        let (l_min, l_max) = torso_bounds[0];
        let z = grid.patch_band_median_m(px, w, tx1, tx2, ty1, ty2, l_min, l_max);
        return Some([torso_anchor[0], torso_anchor[1], z]);
    };

    // Precompute exact shoulder confirmation raw bounds for each torso peak.
    let mut s_band = [(0u16, 0u16); PERSON_DEPTH_MAX_PEAKS];
    let mut s_hits = [0usize; PERSON_DEPTH_MAX_PEAKS];
    for i in 0..n_torso {
        let (l_min, l_max) = torso_bounds[i];
        let b_lo = (l_min as f64) * scale - PERSON_DEPTH_BIN_M;
        let b_hi = (l_max as f64) * scale + PERSON_DEPTH_BIN_M;
        s_band[i] = (
            exact_u16_ge(b_lo, scale, grid.min_u16, grid.max_u16),
            exact_u16_le(b_hi, scale, grid.min_u16, grid.max_u16),
        );
    }

    let mut s_total = 0usize;
    let (min_u16, max_u16) = (grid.min_u16, grid.max_u16);
    if n_torso == 1 {
        let (b0, b1) = s_band[0];
        let mut h0 = 0usize;
        for r in sy1..sy2 {
            let row = &px[r * w + sx1..r * w + sx2];
            for &raw in row {
                s_total += usize::from(raw >= min_u16 && raw <= max_u16);
                h0 += usize::from(raw >= b0 && raw <= b1);
            }
        }
        s_hits[0] = h0;
    } else if n_torso == 2 {
        let (a0, a1) = s_band[0];
        let (b0, b1) = s_band[1];
        let (mut h0, mut h1) = (0usize, 0usize);
        for r in sy1..sy2 {
            let row = &px[r * w + sx1..r * w + sx2];
            for &raw in row {
                s_total += usize::from(raw >= min_u16 && raw <= max_u16);
                h0 += usize::from(raw >= a0 && raw <= a1);
                h1 += usize::from(raw >= b0 && raw <= b1);
            }
        }
        s_hits[0] = h0;
        s_hits[1] = h1;
    } else {
        for r in sy1..sy2 {
            let row = &px[r * w + sx1..r * w + sx2];
            for &raw in row {
                let valid = usize::from(raw >= min_u16 && raw <= max_u16);
                s_total += valid;
                for i in 0..n_torso {
                    let (b0, b1) = s_band[i];
                    s_hits[i] += usize::from(raw >= b0 && raw <= b1);
                }
            }
        }
    }

    if s_total < PERSON_DEPTH_MIN_PIXELS {
        let (l_min, l_max) = torso_bounds[0];
        let z = grid.patch_band_median_m(px, w, tx1, tx2, ty1, ty2, l_min, l_max);
        return Some([torso_anchor[0], torso_anchor[1], z]);
    }

    let shoulder_req = (PERSON_DEPTH_MIN_PIXELS / 2)
        .max(((s_total as f64) * PERSON_DEPTH_SHOULDER_MIN_FRACTION).ceil() as usize);
    for i in 0..n_torso {
        if s_hits[i] >= shoulder_req {
            let (l_min, l_max) = torso_bounds[i];
            let z = grid.patch_band_median_m(px, w, tx1, tx2, ty1, ty2, l_min, l_max);
            return Some([torso_anchor[0], torso_anchor[1], z]);
        }
    }

    let (_, n_s, s_bounds) = grid.scan_patch_layers(px, w, sx1, sx2, sy1, sy2, true);
    if n_s == 0 {
        return None;
    }
    let (s_min, s_max) = s_bounds[0];
    let z = grid.patch_band_median_m(px, w, sx1, sx2, sy1, sy2, s_min, s_max);
    Some([shoulder_anchor[0], shoulder_anchor[1], z])
}

pub fn person_depth_sample(depth: &DepthBuffer, bbox: [f64; 4]) -> Option<[f64; 3]> {
    if !bbox.iter().all(|v| v.is_finite()) || depth.width == 0 || depth.height == 0 {
        return None;
    }
    let w = depth.width as usize;
    let h = depth.height as usize;
    let x1 = bbox[0].floor().clamp(0.0, w as f64) as usize;
    let y1 = bbox[1].floor().clamp(0.0, h as f64) as usize;
    let x2 = bbox[2].ceil().clamp(0.0, w as f64) as usize;
    let y2 = bbox[3].ceil().clamp(0.0, h as f64) as usize;
    if x2 <= x1 || y2 <= y1 {
        return None;
    }
    let bw = x2 - x1;
    let bh = y2 - y1;
    if let DepthPixels::U16(ref px) = depth.pixels {
        let [min_d, max_d] = depth.range_m;
        let span = max_d - min_d;
        if depth.scale_m.is_finite()
            && depth.scale_m > 0.0
            && span.is_finite()
            && span > 0.0
            && (span / PERSON_DEPTH_BIN_M).ceil() <= PERSON_DEPTH_STACK_BINS as f64
        {
            return person_depth_sample_u16(px, w, h, depth.scale_m, min_d, max_d, [x1, y1, bw, bh]);
        }
    }
    let (torso_anchor, tx1, tx2, ty1, ty2) = anchor_patch(
        [x1, y1, bw, bh],
        [w, h],
        PERSON_DEPTH_ANCHOR_Y,
        PERSON_DEPTH_PATCH_HALF_HEIGHT,
    )?;
    if (tx2 - tx1) * (ty2 - ty1) < PERSON_DEPTH_MIN_PIXELS {
        return None;
    }
    let [min_d, max_d] = depth.range_m;
    let mut torso_valid = patch_valid_depths(depth, tx1, tx2, ty1, ty2);
    let torso_bounds = histogram_layers(&torso_valid, min_d, max_d, false);
    if torso_bounds.is_empty() {
        return None;
    }

    let shoulder = anchor_patch(
        [x1, y1, bw, bh],
        [w, h],
        PERSON_DEPTH_SHOULDER_ANCHOR_Y,
        PERSON_DEPTH_SHOULDER_HALF_HEIGHT,
    );
    let mut shoulder_depths = shoulder.and_then(|(_, sx1, sx2, sy1, sy2)| {
        if (sx2 - sx1) * (sy2 - sy1) < PERSON_DEPTH_MIN_PIXELS {
            return None;
        }
        let sd = patch_valid_depths(depth, sx1, sx2, sy1, sy2);
        (sd.len() >= PERSON_DEPTH_MIN_PIXELS).then_some(sd)
    });

    let Some(ref mut s_depths) = shoulder_depths else {
        let (lo, hi) = torso_bounds[0];
        torso_valid.retain(|&d| d >= lo && d <= hi);
        return Some([torso_anchor[0], torso_anchor[1], median_f64(&mut torso_valid)]);
    };

    let shoulder_req = (PERSON_DEPTH_MIN_PIXELS / 2)
        .max(((s_depths.len() as f64) * PERSON_DEPTH_SHOULDER_MIN_FRACTION).ceil() as usize);
    for (t_lo, t_hi) in torso_bounds {
        let mut l_min = f64::INFINITY;
        let mut l_max = f64::NEG_INFINITY;
        for &d in &torso_valid {
            if d >= t_lo && d <= t_hi {
                l_min = l_min.min(d);
                l_max = l_max.max(d);
            }
        }
        let band_lo = l_min - PERSON_DEPTH_BIN_M;
        let band_hi = l_max + PERSON_DEPTH_BIN_M;
        if s_depths.iter().filter(|&&d| d >= band_lo && d <= band_hi).count() >= shoulder_req {
            torso_valid.retain(|&d| d >= t_lo && d <= t_hi);
            return Some([torso_anchor[0], torso_anchor[1], median_f64(&mut torso_valid)]);
        }
    }

    let (shoulder_anchor, _, _, _, _) = shoulder?;
    let s_bounds = histogram_layers(s_depths, min_d, max_d, true);
    let &(s_lo, s_hi) = s_bounds.first()?;
    s_depths.retain(|&d| d >= s_lo && d <= s_hi);
    Some([shoulder_anchor[0], shoulder_anchor[1], median_f64(s_depths)])
}

pub fn project_person_3d(
    bbox: [f64; 4],
    depth: &DepthBuffer,
    intrinsics: &CameraIntrinsics,
    map_from_camera: Option<&Transform3D>,
) -> Option<[f64; 3]> {
    if !(intrinsics.fx.is_finite()
        && intrinsics.fy.is_finite()
        && intrinsics.cx.is_finite()
        && intrinsics.cy.is_finite()
        && intrinsics.fx > 0.0
        && intrinsics.fy > 0.0)
    {
        return None;
    }
    let [u, v, z] = person_depth_sample(depth, bbox)?;
    let [rx, ry] = undistort_normalized_ray(u, v, intrinsics);
    let cam = [rx * z, ry * z, z];
    if !cam.iter().all(|v| v.is_finite()) {
        return None;
    }
    match map_from_camera {
        None => Some(cam),
        Some(tf) => {
            let wx = tf[0][0] * cam[0] + tf[0][1] * cam[1] + tf[0][2] * cam[2] + tf[0][3];
            let wy = tf[1][0] * cam[0] + tf[1][1] * cam[1] + tf[1][2] * cam[2] + tf[1][3];
            let wz = tf[2][0] * cam[0] + tf[2][1] * cam[1] + tf[2][2] * cam[2] + tf[2][3];
            (wx.is_finite() && wy.is_finite() && wz.is_finite()).then_some([wx, wy, wz])
        }
    }
}
