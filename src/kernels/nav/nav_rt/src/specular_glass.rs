//! Pre-contact 3D LiDAR specular-peak and dual-return glass detector.
//!
//! Combines intensity-peak glass detection with tangential plane extrapolation
//! (TOPGN, arXiv:2408.05608) and multi-return / behind-plane transmission
//! verification (Zhao et al., arXiv:2406.10494). These are hypotheses: an
//! isolated reflector can resemble glass, and a pane without returns or
//! structural cues cannot be distinguished from an opening by this detector.
//!
//! Confirmed glass segments are emitted as a non-destructive 3D overlay applied
//! during `LocalObstacleMap` bitmap packing so oblique rays penetrating the glass
//! cannot erase the detected barrier from LiDAR log-odds.

use std::f64::consts::PI;

const N_BINS: usize = 180; // 2-degree azimuth sectors
const BIN_RAD: f64 = 2.0 * PI / (N_BINS as f64);
const INV_BIN_RAD: f64 = (N_BINS as f64) / (2.0 * PI);

pub const DEFAULT_SPEC_INTENSITY_MIN: f32 = 155.0;
const SPEC_INTENSITY_MIN: f32 = DEFAULT_SPEC_INTENSITY_MIN;
const MIN_RANGE_M: f64 = 0.22;
const MIN_RANGE_SQ: f64 = MIN_RANGE_M * MIN_RANGE_M;
const MAX_SCAN_RANGE_SQ: f64 = 64.0;
const MAX_RANGE_M: f64 = 4.80;

// Minimax 9th-order octant atan2 (~0.005 deg max error vs 2.0 deg azimuth bins, zero libm call).
#[inline(always)]
fn fast_atan2_f32(y: f32, x: f32) -> f32 {
    let ax = x.abs();
    let ay = y.abs();
    let swap = ay > ax;
    let z = if swap { ax / ay } else { ay / ax };
    let z2 = z * z;
    let poly = z
        * (0.999_866_0
            + z2 * (-0.330_299_5
                + z2 * (0.180_141_0 + z2 * (-0.085_133_0 + z2 * 0.020_835_1))));
    let mut a = if swap {
        std::f32::consts::FRAC_PI_2 - poly
    } else {
        poly
    };
    if x < 0.0 {
        a = std::f32::consts::PI - a;
    }
    if y < 0.0 { -a } else { a }
}
const MIN_HEIGHT_M: f64 = 0.18;
const MAX_HEIGHT_M: f64 = 1.75;
const RAIL_MIN_H_M: f64 = 0.04;
const RAIL_MAX_H_M: f64 = 0.14;
const HEADER_MIN_H_M: f64 = 1.85;
const HEADER_MAX_H_M: f64 = 2.55;

const MIN_SPEC_POINTS: u16 = 3;
const MIN_Z_SPAN_M: f64 = 0.14;
const MAX_SPEC_BINS: usize = 8; // <= 16 deg Fresnel hotspot (rejects uniformly glossy walls)
const BEHIND_MARGIN_M: f64 = 0.45;
const COPLANAR_TOL_M: f64 = 0.22;
const MIN_TRANS_BINS: usize = 4;
const MIN_GLASS_OBS_SPAN_M: f64 = 0.13;
const MIN_SLIDE_CONFIRM_M: f64 = 0.10;
const MAX_NORMAL_INCIDENCE_SLOPE: f64 = 0.27; // |tan(theta_inc)| <= tan(15 deg)
const MAX_PLANE_FLATNESS_M: f64 = 0.08;
const MAX_PLANE_HALF_SPAN_M: f64 = 6.00;

const CONFIRM_HITS: u32 = 2;
const PLANE_TTL_S: f64 = 20.0;
const MIN_CARVE_RANGE_M: f64 = 0.55;
const MAX_PLANES: usize = 8;

#[derive(Clone, Copy)]
struct AzBin {
    count: u16,
    spec_count: u16,
    max_intensity: f32,
    min_r: f64,
    max_r: f64,
    spec_min_r: f64,
    spec_sum_x: f64,
    spec_sum_y: f64,
    spec_min_z: f64,
    spec_max_z: f64,
    torso_min_z: f64,
    torso_max_z: f64,
    rail_count: u16,
    rail_min_r: f64,
    rail_sum_x: f64,
    rail_sum_y: f64,
    header_count: u16,
    header_min_r: f64,
}

impl Default for AzBin {
    fn default() -> Self {
        Self {
            count: 0,
            spec_count: 0,
            max_intensity: 0.0,
            min_r: f64::INFINITY,
            max_r: 0.0,
            spec_min_r: f64::INFINITY,
            spec_sum_x: 0.0,
            spec_sum_y: 0.0,
            spec_min_z: f64::INFINITY,
            spec_max_z: f64::NEG_INFINITY,
            torso_min_z: f64::INFINITY,
            torso_max_z: f64::NEG_INFINITY,
            rail_count: 0,
            rail_min_r: f64::INFINITY,
            rail_sum_x: 0.0,
            rail_sum_y: 0.0,
            header_count: 0,
            header_min_r: f64::INFINITY,
        }
    }
}

#[derive(Clone, Copy)]
enum Glint {
    Rail,
    Visible,
    // Normal ray coordinate when the moving highlight first clipped on one side.
    Clipped(f64),
    // Save the pre-loss bounds so a temporary occlusion leaves no new barrier.
    Missing([f64; 2]),
}

struct GlassPlaneTrack {
    anchor: [f64; 2],
    normal: [f64; 2],
    /// Observed tangential range of direct specular reflections along `t = (-ny, nx)`.
    t_min_obs: f64,
    t_max_obs: f64,
    /// Extrapolated glass segment bounds clipped against solid walls/frames.
    t_min_ext: f64,
    t_max_ext: f64,
    /// Persistent normal-incidence doorway carve bounds so subsequent scans cannot re-seal
    /// an open doorway via speculative overhang extrapolation.
    carved_min: f64,
    carved_max: f64,
    glint: Glint,
    z_lo: f64,
    z_hi: f64,
    hits: u32,
    dual_return: bool,
    last_seen_s: f64,
    points: Vec<[f64; 3]>,
}

impl GlassPlaneTrack {
    #[inline]
    fn tangent(&self) -> [f64; 2] {
        [-self.normal[1], self.normal[0]]
    }

    #[inline]
    fn signed_dist(&self, xy: [f64; 2]) -> f64 {
        (xy[0] - self.anchor[0]) * self.normal[0] + (xy[1] - self.anchor[1]) * self.normal[1]
    }

    #[inline]
    fn tangent_coord(&self, xy: [f64; 2]) -> f64 {
        let t = self.tangent();
        (xy[0] - self.anchor[0]) * t[0] + (xy[1] - self.anchor[1]) * t[1]
    }

    #[inline]
    fn is_confirmed(&self) -> bool {
        let obs_span = self.t_max_obs - self.t_min_obs;
        // A narrow glint needs extra evidence to distinguish it from a shiny pole.
        self.hits >= CONFIRM_HITS
            && (obs_span >= MIN_GLASS_OBS_SPAN_M
                || (obs_span >= MIN_SLIDE_CONFIRM_M && (self.hits >= 3 || self.dual_return)))
    }

    // Only speculative overhang can shrink. Keep one sector and the voxel uncertainty.
    fn trim_edge(&mut self, ray: f64, pad: f64) {
        if ray > 0.0 {
            self.carved_max = self.carved_max.min(self.t_max_obs + pad);
            self.t_max_ext = self.t_max_ext.min(self.carved_max);
        } else {
            self.carved_min = self.carved_min.max(self.t_min_obs - pad);
            self.t_min_ext = self.t_min_ext.max(self.carved_min);
        }
    }

    // An abrupt loss over the observed core also removes the evidence for a
    // doorway. Protect the current crossing until we can see the pane again.
    fn missing_glint(&mut self, ray: f64, body_t: f64, overhang: f64, pad: f64) {
        if !matches!(self.glint, Glint::Missing(_)) {
            if (self.t_min_obs..=self.t_max_obs).contains(&ray) {
                self.glint = Glint::Missing([self.t_min_ext, self.t_max_ext]);
            } else if let Glint::Clipped(prev) = self.glint {
                if (prev > 0.0 && ray > self.t_max_obs.max(prev))
                    || (prev < 0.0 && ray < self.t_min_obs.min(prev))
                {
                    self.trim_edge(ray, pad);
                    self.glint = Glint::Visible;
                }
            }
        }
        // Without new optical evidence a lateral motion cannot reopen the
        // side we just protected. Restore the saved bounds on reacquisition.
        if matches!(self.glint, Glint::Missing(_)) {
            self.t_min_ext = self.t_min_ext.min((body_t.min(ray) - overhang).max(self.carved_min))
                .max(-MAX_PLANE_HALF_SPAN_M);
            self.t_max_ext = self.t_max_ext.max((body_t.max(ray) + overhang).min(self.carved_max))
                .min(MAX_PLANE_HALF_SPAN_M);
        }
    }

    // Use paired, vertically supported jambs only when a confirmed pane loses
    // its normal return. A real measured endpoint always takes precedence.
    fn bracket_loss(&mut self, bins: &[AzBin; N_BINS], origin: [f64; 2]) {
        let (mut left, mut right) = (f64::NEG_INFINITY, f64::INFINITY);
        for (i, b) in bins.iter().enumerate() {
            if b.count < 2 || b.torso_max_z - b.torso_min_z < 0.30
                || b.torso_max_z < self.z_lo || b.torso_min_z > self.z_hi
            {
                continue;
            }
            let (s, c) = ((i as f64 + 0.5) * BIN_RAD - PI).sin_cos();
            let xy = [origin[0] + b.min_r * c, origin[1] + b.min_r * s];
            if self.signed_dist(xy).abs() > COPLANAR_TOL_M {
                continue;
            }
            let t = self.tangent_coord(xy);
            if t < self.t_min_obs {
                left = left.max(t);
            } else if t > self.t_max_obs {
                right = right.min(t);
            }
        }
        if left.is_finite() && right.is_finite() {
            self.t_min_ext = self.t_min_ext.min(left.max(self.carved_min)).max(-MAX_PLANE_HALF_SPAN_M);
            self.t_max_ext = self.t_max_ext.max(right.min(self.carved_max)).min(MAX_PLANE_HALF_SPAN_M);
        }
    }

    // Compare with the published segment so sub-threshold motion accumulates across scans.
    fn raster_stale(&self, tolerance: f64) -> bool {
        let (Some(a), Some(b)) = (self.points.first(), self.points.last()) else {
            return true;
        };
        (self.t_min_ext - self.tangent_coord([a[0], a[1]])).abs() > tolerance
            || (self.t_max_ext - self.tangent_coord([b[0], b[1]])).abs() > tolerance
            || (self.z_lo - a[2]).abs() > tolerance
    }

    fn rasterize(&mut self, half_voxel: f64) {
        self.points.clear();
        if !self.is_confirmed() {
            return;
        }
        let t_axis = self.tangent();
        let span = (self.t_max_ext - self.t_min_ext).max(0.0);
        let n_lat = ((span / 0.075).ceil() as usize).clamp(1, 160);
        let z0 = self.z_lo;
        let z_span = (self.z_hi - self.z_lo).clamp(0.30, 0.70);
        let n_z = 5usize;
        let dz = z_span / ((n_z - 1) as f64);
        self.points.reserve(2 * (n_lat + 1) * n_z);
        let [dx, dy] = self.normal.map(|n| n * half_voxel);
        for li in 0..=n_lat {
            let frac = (li as f64) / (n_lat as f64);
            let s = self.t_min_ext + frac * span;
            let x = self.anchor[0] + s * t_axis[0];
            let y = self.anchor[1] + s * t_axis[1];
            for zi in 0..n_z {
                // A pane on a voxel face can otherwise move half a cell away from
                // the approaching body when represented by the occupied cell center.
                let z = z0 + (zi as f64) * dz;
                self.points.push([x - dx, y - dy, z]);
                if half_voxel > 0.0 {
                    self.points.push([x + dx, y + dy, z]);
                }
            }
        }
    }
}

pub struct SpecularGlassDetector {
    enabled: bool,
    spec_intensity_min: f32,
    last_body: Option<[f64; 3]>,
    pub(crate) peak_points: usize,
    overhang_m: f64,
    half_voxel_m: f64,
    planes: Vec<GlassPlaneTrack>,
    flat_points: Vec<[f64; 3]>,
    confirmed_planes_total: u64,
    rev: u64,
}

impl Default for SpecularGlassDetector {
    fn default() -> Self {
        // Standalone point-cloud users have no robot profile or voxel grid.
        Self::new(0.55, 0.0)
    }
}

impl SpecularGlassDetector {
    pub(crate) fn new(half_width_m: f64, voxel_m: f64) -> Self {
        Self {
            enabled: true,
            spec_intensity_min: SPEC_INTENSITY_MIN,
            last_body: None,
            peak_points: 0,
            // TOPGN extends a hotspot by the robot radius. Here the observed
            // segment already has width, and its endpoints have cell uncertainty.
            overhang_m: half_width_m + std::f64::consts::FRAC_1_SQRT_2 * voxel_m,
            half_voxel_m: 0.5 * voxel_m,
            planes: Vec::new(),
            flat_points: Vec::new(),
            confirmed_planes_total: 0,
            rev: 0,
        }
    }

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        if !enabled && !self.planes.is_empty() {
            self.clear();
        }
    }

    pub fn set_spec_intensity_min(&mut self, threshold: f32) {
        if threshold.is_finite() && threshold > 0.0 {
            self.spec_intensity_min = threshold.clamp(1.0, 65535.0);
        }
    }

    pub fn clear(&mut self) {
        self.last_body = None;
        self.peak_points = 0;
        self.planes.clear();
        self.flat_points.clear();
        self.rev = self.rev.wrapping_add(1);
    }

    #[inline]
    pub fn points(&self) -> &[[f64; 3]] {
        &self.flat_points
    }

    #[inline]
    pub fn rev(&self) -> u64 {
        self.rev
    }

    #[inline]
    pub fn active_plane_count(&self) -> usize {
        self.planes.iter().filter(|p| p.is_confirmed()).count()
    }

    pub fn active_segments(&self) -> Vec<[f64; 6]> {
        self.planes
            .iter()
            .filter(|p| p.is_confirmed())
            .map(|p| {
                let t = p.tangent();
                [
                    p.anchor[0] + p.t_min_ext * t[0],
                    p.anchor[1] + p.t_min_ext * t[1],
                    p.z_lo,
                    p.anchor[0] + p.t_max_ext * t[0],
                    p.anchor[1] + p.t_max_ext * t[1],
                    p.z_hi,
                ]
            })
            .collect()
    }

    #[inline]
    pub fn confirmed_planes_total(&self) -> u64 {
        self.confirmed_planes_total
    }

    fn rebuild_flat(&mut self) {
        self.flat_points.clear();
        for p in &self.planes {
            if !p.points.is_empty() {
                self.flat_points.extend_from_slice(&p.points);
            }
        }
    }

    /// Process body-height `[wx, wy, wz, intensity]` points from one LiDAR scan.
    /// Returns `true` when the active glass overlay point set changed.
    pub fn ingest_scan(
        &mut self,
        sensor_origin: [f64; 3],
        ground_z: f64,
        pts_xyzi: &[[f32; 4]],
        mono_s: f64,
    ) -> bool {
        self.ingest_scan_at(sensor_origin, sensor_origin, ground_z, pts_xyzi, mono_s)
    }

    pub(crate) fn ingest_scan_at(
        &mut self,
        sensor_origin: [f64; 3],
        body: [f64; 3],
        ground_z: f64,
        pts_xyzi: &[[f32; 4]],
        mono_s: f64,
    ) -> bool {
        self.peak_points = 0;
        if !self.enabled
            || !mono_s.is_finite()
            || !sensor_origin[0].is_finite()
            || !sensor_origin[1].is_finite()
        {
            return false;
        }
        let mut changed = false;

        // 1. Prune expired planes and self-heal if the robot physically walked through a plane
        //    on the same vertical floor (never evict a lower-floor glass wall from a mezzanine).
        let previous = self.last_body.replace(body);
        let before_n = self.planes.len();
        self.planes.retain(|p| {
            // Inside the normal ray's near limit even a visible edge can lose
            // its glint while the body is still beside it. Time cannot open it.
            let near_edge = p.is_confirmed() && !matches!(p.glint, Glint::Rail)
                && p.signed_dist([sensor_origin[0], sensor_origin[1]]).abs() < MIN_CARVE_RANGE_M
                && (p.t_min_ext - self.overhang_m..=p.t_max_ext + self.overhang_m)
                    .contains(&p.tangent_coord([body[0], body[1]]));
            let near_loss = (near_edge || matches!(p.glint, Glint::Missing(_)))
                && (p.z_lo - 0.55..=p.z_hi + 0.55).contains(&body[2])
                && (body[0] - p.anchor[0]).hypot(body[1] - p.anchor[1]) <= MAX_RANGE_M;
            (near_loss || mono_s <= p.last_seen_s + PLANE_TTL_S) && !previous.is_some_and(|from| {
                crate::glass_guard::crosses_pane(
                    from, body, p.anchor, p.tangent(),
                    [p.t_min_ext, p.t_max_ext], [p.z_lo - 0.55, p.z_hi + 0.55],
                )
            })
        });
        if self.planes.len() != before_n {
            changed = true;
        }

        if pts_xyzi.is_empty() {
            if changed {
                self.rebuild_flat();
                self.rev = self.rev.wrapping_add(1);
            }
            return changed;
        }

        // 2. Single-pass 2-degree azimuth histogram (zero heap allocation).
        let mut bins = [AzBin::default(); N_BINS];
        let mut any_rail = false;
        let ox = sensor_origin[0];
        let oy = sensor_origin[1];

        for &[wx, wy, wz, inten] in pts_xyzi {
            if !wx.is_finite() || !wy.is_finite() || !wz.is_finite() || !inten.is_finite() {
                continue;
            }
            let h = (wz as f64) - ground_z;
            let in_torso = (MIN_HEIGHT_M..=MAX_HEIGHT_M).contains(&h);
            let in_rail = (RAIL_MIN_H_M..=RAIL_MAX_H_M).contains(&h);
            let in_header = (HEADER_MIN_H_M..=HEADER_MAX_H_M).contains(&h);
            if !in_torso && !in_rail && !in_header {
                continue;
            }
            let dx = (wx as f64) - ox;
            let dy = (wy as f64) - oy;
            let r2 = dx * dx + dy * dy;
            if !(MIN_RANGE_SQ..=MAX_SCAN_RANGE_SQ).contains(&r2) {
                continue;
            }
            let r = r2.sqrt();
            let ang = fast_atan2_f32(dy as f32, dx as f32);
            let mut b = (((ang + std::f32::consts::PI) as f64) * INV_BIN_RAD) as isize;
            if b < 0 {
                b = 0;
            } else if b >= N_BINS as isize {
                b = (N_BINS - 1) as isize;
            }
            let bin = &mut bins[b as usize];
            if in_rail {
                if (0.40..=MAX_RANGE_M).contains(&r) {
                    any_rail = true;
                    // Keep only foreground floor-track returns per 2-deg bin so background walls
                    // or baseboards seen behind transparent AR glass never pull the rail backward.
                    if bin.rail_count == 0 || r < bin.rail_min_r - 0.25 {
                        bin.rail_count = 1;
                        bin.rail_min_r = r;
                        bin.rail_sum_x = wx as f64;
                        bin.rail_sum_y = wy as f64;
                    } else if (r - bin.rail_min_r).abs() <= 0.25 {
                        bin.rail_count = bin.rail_count.saturating_add(1);
                        if r < bin.rail_min_r {
                            bin.rail_min_r = r;
                        }
                        bin.rail_sum_x += wx as f64;
                        bin.rail_sum_y += wy as f64;
                    }
                }
                continue;
            }
            if in_header {
                if (0.40..=MAX_RANGE_M).contains(&r) {
                    bin.header_count = bin.header_count.saturating_add(1);
                    if r < bin.header_min_r {
                        bin.header_min_r = r;
                    }
                }
                continue;
            }
            bin.count = bin.count.saturating_add(1);
            let z64 = wz as f64;
            if r < bin.min_r {
                // Strictly closer foreground return replaces any earlier far-background Z span
                // so a low foreground box + far background wall cannot masquerade as a tall jamb.
                if r < bin.min_r - 0.25 {
                    bin.torso_min_z = z64;
                    bin.torso_max_z = z64;
                }
                bin.min_r = r;
            }
            if r > bin.max_r {
                bin.max_r = r;
            }
            if (r - bin.min_r).abs() <= 0.25 {
                if z64 < bin.torso_min_z {
                    bin.torso_min_z = z64;
                }
                if z64 > bin.torso_max_z {
                    bin.torso_max_z = z64;
                }
            }
            if inten > bin.max_intensity {
                bin.max_intensity = inten;
            }
            if inten >= self.spec_intensity_min && r <= MAX_RANGE_M {
                self.peak_points += 1;
                bin.spec_count = bin.spec_count.saturating_add(1);
                if r < bin.spec_min_r {
                    bin.spec_min_r = r;
                }
                bin.spec_sum_x += wx as f64;
                bin.spec_sum_y += wy as f64;
                if z64 < bin.spec_min_z {
                    bin.spec_min_z = z64;
                }
                if z64 > bin.spec_max_z {
                    bin.spec_max_z = z64;
                }
            }
        }

        // 2b. Distinguish a clipped, sliding highlight from an unobservable pane.
        // A far return alone cannot open a door after the normal reflection failed.
        for p in &mut self.planes {
            if !p.is_confirmed() || body[2] < p.z_lo - 0.55 || body[2] > p.z_hi + 0.55 {
                continue;
            }
            let sd = p.signed_dist([ox, oy]);
            let r_perp = sd.abs();
            let carve_range = (MIN_CARVE_RANGE_M..=3.80).contains(&r_perp);
            if !carve_range && !matches!(p.glint, Glint::Missing(_) | Glint::Clipped(_)) {
                continue;
            }
            let tc_r = p.tangent_coord([ox, oy]);
            let in_pos_ext = tc_r > p.t_max_obs + 0.08 && tc_r <= p.t_max_ext + 0.08;
            let in_neg_ext = tc_r < p.t_min_obs - 0.08 && tc_r >= p.t_min_ext - 0.08;
            if matches!(p.glint, Glint::Rail) && !in_pos_ext && !in_neg_ext {
                continue;
            }
            let sgn = -sd.signum();
            let dir_x = sgn * p.normal[0];
            let dir_y = sgn * p.normal[1];
            let mut bi_c = ((dir_y.atan2(dir_x) + PI) * INV_BIN_RAD).floor() as isize;
            if bi_c < 0 {
                bi_c = 0;
            } else if bi_c >= N_BINS as isize {
                bi_c = (N_BINS - 1) as isize;
            }
            // A foreground occluder can also hide the reflection. In that case
            // this scan provides neither a new opening nor evidence of signal loss.
            let mut normal_blocked = false;
            let mut clear_through = false;
            for off in -1..=1isize {
                let bi = ((bi_c + off).rem_euclid(N_BINS as isize)) as usize;
                let b = &bins[bi];
                if (b.spec_count > 0 && (b.spec_min_r - r_perp).abs() <= 0.24)
                    || (b.count > 0 && b.min_r <= r_perp + COPLANAR_TOL_M)
                {
                    normal_blocked = true;
                }
                if off == 0 && b.count > 0 && b.min_r > r_perp + BEHIND_MARGIN_M {
                    clear_through = true;
                }
            }
            if normal_blocked && !matches!(p.glint, Glint::Missing(_)) {
                continue;
            }
            if !matches!(p.glint, Glint::Rail) && mono_s > p.last_seen_s {
                let pad = r_perp * BIN_RAD.tan() + std::f64::consts::SQRT_2 * self.half_voxel_m;
                if !normal_blocked && matches!(p.glint, Glint::Missing(_)) {
                    p.bracket_loss(&bins, [ox, oy]);
                }
                p.missing_glint(tc_r, p.tangent_coord([body[0], body[1]]), self.overhang_m, pad);
            }
            if carve_range && clear_through && !normal_blocked && !matches!(p.glint, Glint::Missing(_)) {
                if in_pos_ext {
                    let carved = (tc_r - 0.06).max(p.t_max_obs + 0.04).min(p.t_max_ext);
                    p.t_max_ext = carved;
                    p.carved_max = p.carved_max.min(carved);
                } else if in_neg_ext {
                    let carved = (tc_r + 0.06).min(p.t_min_obs - 0.04).max(p.t_min_ext);
                    p.t_min_ext = carved;
                    p.carved_min = p.carved_min.max(carved);
                }
            }
            if p.raster_stale(0.03) {
                p.rasterize(self.half_voxel_m);
                changed = true;
            }
        }

        if self.peak_points == 0 && !any_rail {
            if changed {
                self.rebuild_flat();
                self.rev = self.rev.wrapping_add(1);
            }
            return changed;
        }

        // 2c. Pure-LiDAR architectural floor-track / header-rail + torso-void glass detector:
        // detects zero-return anti-reflective or oblique glass walls (no specular glint, no
        // camera) from an elevated aluminum floor track (h in [0.04, 0.16 m]) with a verified
        // torso-band transmission void above it, anchored by either a coplanar ceiling header
        // rail or vertical structural jambs at both ends (rejects curbs, steps, and thresholds).
        if any_rail {
            let mut rail_vis = [false; N_BINS];
            for start in 0..N_BINS {
                if rail_vis[start] || bins[start].rail_count == 0 {
                    continue;
                }
                let mut s = start;
                let mut guard = 0usize;
                while guard < N_BINS {
                    let prev = (s + N_BINS - 1) % N_BINS;
                    if !rail_vis[prev] && bins[prev].rail_count > 0 {
                        s = prev;
                    } else {
                        break;
                    }
                    guard += 1;
                }
                let mut rbins = [0usize; 96];
                let mut rlen = 0usize;
                let mut cur = s;
                let mut gap = 0usize;
                for _ in 0..N_BINS {
                    if bins[cur].rail_count > 0 {
                        rail_vis[cur] = true;
                        if rlen < rbins.len() {
                            rbins[rlen] = cur;
                            rlen += 1;
                        }
                        gap = 0;
                    } else if gap == 0 {
                        gap = 1;
                    } else {
                        break;
                    }
                    cur = (cur + 1) % N_BINS;
                }
                if rlen < 5 {
                    continue;
                }
                let b0 = &bins[rbins[0]];
                let b1 = &bins[rbins[rlen - 1]];
                let p0 = [
                    b0.rail_sum_x / (b0.rail_count as f64),
                    b0.rail_sum_y / (b0.rail_count as f64),
                ];
                let p1 = [
                    b1.rail_sum_x / (b1.rail_count as f64),
                    b1.rail_sum_y / (b1.rail_count as f64),
                ];
                let dx = p1[0] - p0[0];
                let dy = p1[1] - p0[1];
                let span = dx.hypot(dy);
                if !(0.48..=5.50).contains(&span) {
                    continue;
                }
                let tx = dx / span;
                let ty = dy / span;
                let mut nx = -ty;
                let mut ny = tx;
                let cx = 0.5 * (p0[0] + p1[0]);
                let cy = 0.5 * (p0[1] + p1[1]);
                // Orient normal from sensor toward the glass rail (matches specular convention).
                if (cx - ox) * nx + (cy - oy) * ny < 0.0 {
                    nx = -nx;
                    ny = -ny;
                }
                // Check linearity + torso-band transparency void + header coplanarity.
                let mut max_dev = 0.0_f64;
                let mut opaque_torso = 0usize;
                let mut void_bins = 0usize;
                let mut pen_bins = 0usize;
                let mut header_bins = 0usize;
                let mut interior_n = 0usize;
                for (k, &bi) in rbins[..rlen].iter().enumerate() {
                    let b = &bins[bi];
                    let bx = b.rail_sum_x / (b.rail_count as f64);
                    let by = b.rail_sum_y / (b.rail_count as f64);
                    let dev = ((bx - p0[0]) * nx + (by - p0[1]) * ny).abs();
                    max_dev = max_dev.max(dev);
                    let r_rail = (bx - ox).hypot(by - oy);
                    if b.header_count > 0 && (b.header_min_r - r_rail).abs() <= 0.24 {
                        header_bins += 1;
                    }
                    if k > 0 && k + 1 < rlen {
                        interior_n += 1;
                        if b.count > 0 && (b.min_r - r_rail).abs() <= 0.20 {
                            opaque_torso += 1;
                        } else if b.count == 0 || b.min_r > r_rail + 0.35 {
                            void_bins += 1;
                        }
                        if b.count > 0 && b.max_r > r_rail + 0.40 {
                            pen_bins += 1;
                        }
                    }
                }
                if max_dev > 0.06 || interior_n < 3 || opaque_torso > 1 {
                    continue;
                }
                if void_bins * 4 < interior_n * 3 || pen_bins < 2 {
                    continue;
                }
                // Require either a coplanar ceiling header rail OR vertical structural jambs at
                // both endpoints with at least one freestanding doorway/mullion edge (excludes
                // standalone curbs, wall-to-wall corridor steps, and flat open doorways).
                let has_jamb = |edge_bi: usize, ep: [f64; 2]| -> bool {
                    let r_ep = (ep[0] - ox).hypot(ep[1] - oy);
                    for off in -2..=2isize {
                        let bi = ((edge_bi as isize + off).rem_euclid(N_BINS as isize)) as usize;
                        let b = &bins[bi];
                        if b.count >= 2
                            && (b.min_r - r_ep).abs() <= 0.26
                            && (b.torso_max_z - b.torso_min_z) >= 0.30
                        {
                            return true;
                        }
                    }
                    false
                };
                let is_freestanding_jamb =
                    |edge_bi: usize, out_dir: isize, ep: [f64; 2]| -> bool {
                        let r_ep = (ep[0] - ox).hypot(ep[1] - oy);
                        let mut open_out = 0usize;
                        for step in 2..=4isize {
                            let bi = ((edge_bi as isize + out_dir * step)
                                .rem_euclid(N_BINS as isize))
                                as usize;
                            let b = &bins[bi];
                            if b.count == 0 || b.min_r > r_ep + 0.35 {
                                open_out += 1;
                            }
                        }
                        open_out >= 2
                    };
                let jamb_ok = has_jamb(rbins[0], p0)
                    && has_jamb(rbins[rlen - 1], p1)
                    && (is_freestanding_jamb(rbins[0], -1, p0)
                        || is_freestanding_jamb(rbins[rlen - 1], 1, p1));
                if header_bins < 3 && !jamb_ok {
                    continue;
                }
                let half_span = (0.5 * span - 0.04).max(0.15);
                let z_lo = ground_z + 0.22;
                let z_hi = ground_z + 0.92;
                if self.upsert_plane(
                    [cx, cy],
                    [nx, ny],
                    -half_span,
                    half_span,
                    -half_span,
                    half_span,
                    z_lo,
                    z_hi,
                    None,
                    true,
                    false,
                    mono_s,
                ) {
                    changed = true;
                }
            }
        }

        if self.peak_points == 0 {
            if changed {
                self.rebuild_flat();
                self.rev = self.rev.wrapping_add(1);
            }
            return changed;
        }

        // 3. Extract contiguous specular hotspot clusters (wrapping around 0 / 180 boundary).
        let mut visited = [false; N_BINS];
        for start in 0..N_BINS {
            if visited[start] || bins[start].spec_count == 0 {
                continue;
            }
            // Walk backward to the true start of a wrapped run.
            let mut s = start;
            let mut guard = 0usize;
            while guard < N_BINS {
                let prev = (s + N_BINS - 1) % N_BINS;
                let prev2 = (s + N_BINS - 2) % N_BINS;
                if !visited[prev] && bins[prev].spec_count > 0 {
                    s = prev;
                } else if !visited[prev]
                    && !visited[prev2]
                    && bins[prev].spec_count == 0
                    && bins[prev2].spec_count > 0
                {
                    s = prev2;
                } else {
                    break;
                }
                guard += 1;
            }

            let mut run_bins = [0usize; 32];
            let mut run_len = 0usize;
            let mut cur = s;
            let mut gap = 0usize;
            for _ in 0..N_BINS {
                if bins[cur].spec_count > 0 {
                    visited[cur] = true;
                    if run_len < run_bins.len() {
                        run_bins[run_len] = cur;
                    }
                    run_len += 1;
                    gap = 0;
                } else if gap == 0 {
                    gap = 1;
                } else {
                    break;
                }
                cur = (cur + 1) % N_BINS;
            }
            if run_len == 0 || run_len > MAX_SPEC_BINS {
                continue;
            }

            // Aggregate cluster geometry and check same-sector dual returns.
            let mut spec_pts: u32 = 0;
            let mut sum_x = 0.0;
            let mut sum_y = 0.0;
            let mut min_z = f64::INFINITY;
            let mut max_z = f64::NEG_INFINITY;
            let mut dual_bins = 0usize;
            for (k, &bi) in run_bins[..run_len].iter().enumerate() {
                let b = &bins[bi];
                spec_pts += b.spec_count as u32;
                sum_x += b.spec_sum_x;
                sum_y += b.spec_sum_y;
                min_z = min_z.min(b.spec_min_z);
                max_z = max_z.max(b.spec_max_z);
                // Require interior bin (or >=3-bin cluster) for dual-return so a thin pole's
                // silhouette edge inside one 2-deg sector cannot mimic a glass dual-return.
                let interior = run_len >= 3 && k > 0 && k + 1 < run_len;
                if interior && b.max_r > b.spec_min_r + BEHIND_MARGIN_M {
                    dual_bins += 1;
                }
            }
            if spec_pts < MIN_SPEC_POINTS as u32 || (max_z - min_z) < MIN_Z_SPAN_M {
                continue;
            }

            let cx = sum_x / (spec_pts as f64);
            let cy = sum_y / (spec_pts as f64);
            let r0 = (cx - ox).hypot(cy - oy);
            if !(MIN_RANGE_M..=MAX_RANGE_M).contains(&r0) {
                continue;
            }
            let nx = (cx - ox) / r0;
            let ny = (cy - oy) / r0;
            let tx = -ny;
            let ty = nx;
            let center_ang = (cy - oy).atan2(cx - ox);

            // Measure observed tangential span and verify normal-incidence orthogonality:
            // Fresnel glass peaks only appear near 0 deg incidence (surface perpendicular to LOS),
            // whereas wall-mounted retro-reflectors viewed obliquely tilt strongly in depth along `t`.
            let mut obs_t_min = 0.0_f64;
            let mut obs_t_max = 0.0_f64;
            let mut sum_tt = 0.0_f64;
            let mut sum_tn = 0.0_f64;
            let mut max_abs_nc = 0.0_f64;
            for &bi in &run_bins[..run_len] {
                let b = &bins[bi];
                if b.spec_count > 0 {
                    let bx = b.spec_sum_x / (b.spec_count as f64);
                    let by = b.spec_sum_y / (b.spec_count as f64);
                    let tc = (bx - cx) * tx + (by - cy) * ty;
                    let nc = (bx - cx) * nx + (by - cy) * ny;
                    obs_t_min = obs_t_min.min(tc);
                    obs_t_max = obs_t_max.max(tc);
                    sum_tt += tc * tc;
                    sum_tn += tc * nc;
                    max_abs_nc = max_abs_nc.max(nc.abs());
                }
            }
            if max_abs_nc > MAX_PLANE_FLATNESS_M {
                continue;
            }
            if sum_tt > 1e-4 && (sum_tn / sum_tt).abs() > MAX_NORMAL_INCIDENCE_SLOPE {
                continue;
            }
            // A 1-bin specular hit (common at close range 0.25-0.60 m under narrow +-3.5 deg
            // Fresnel cones) cannot spawn a new plane, but may extend an already-confirmed
            // collinear glass plane while sliding parallel along it.
            let single_bin_ext_only = run_len < 2;

            // 4. Verify transmission behind the candidate glass plane on flanking sectors
            //    and locate solid doorframe/wall clip bounds on both sides.
            let mut trans_bins = 0usize;
            let mut solid_coplanar = 0usize;
            let mut clip_pos = f64::INFINITY;
            let mut clip_neg = f64::NEG_INFINITY;
            let first_bin = run_bins[0];
            let last_bin = run_bins[run_len - 1];

            for side in [-1isize, 1isize] {
                let edge = if side > 0 { last_bin } else { first_bin };
                let mut side_solid = 0usize;
                for step in 2..=12isize {
                    let bi = ((edge as isize + side * step).rem_euclid(N_BINS as isize)) as usize;
                    let ang = -PI + (bi as f64 + 0.5) * BIN_RAD;
                    let mut dphi = ang - center_ang;
                    while dphi > PI {
                        dphi -= 2.0 * PI;
                    }
                    while dphi < -PI {
                        dphi += 2.0 * PI;
                    }
                    let c_dphi = dphi.cos();
                    if c_dphi <= 0.72 {
                        break;
                    }
                    let r_plane = r0 / c_dphi;
                    let lat_t = r0 * dphi.tan();
                    let b = &bins[bi];
                    // An absent flank can support a narrow glint in an open hall.
                    // It cannot, by itself, carve a door in an established pane.
                    if b.count == 0 || b.min_r > r_plane + BEHIND_MARGIN_M {
                        trans_bins += 1;
                    } else if (b.min_r - r_plane).abs() <= COPLANAR_TOL_M {
                        solid_coplanar += 1;
                        side_solid += 1;
                        if lat_t > 0.0 {
                            clip_pos = clip_pos.min((lat_t - 0.08).max(obs_t_max));
                        } else {
                            clip_neg = clip_neg.max((lat_t + 0.08).min(obs_t_min));
                        }
                        // Stop once the flanking scan reaches the solid doorframe/wall boundary
                        // so walls outside a 0.9-2.0 m framed glass door do not swamp `trans_bins`.
                        if side_solid >= 2 {
                            break;
                        }
                    } else if b.min_r < r_plane - 0.15 {
                        // Foreground obstacle occluding this side — stop clipping further.
                        if lat_t > 0.0 {
                            clip_pos = clip_pos.min(lat_t.max(obs_t_max));
                        } else {
                            clip_neg = clip_neg.max(lat_t.min(obs_t_min));
                        }
                        break;
                    }
                }
            }

            let has_dual = dual_bins >= 1;
            if !has_dual && (trans_bins < MIN_TRANS_BINS || trans_bins <= solid_coplanar) {
                continue;
            }

            let z_lo = (ground_z + 0.22).max(min_z - 0.08);
            let z_hi = (z_lo + 0.55).max(max_z + 0.08).min(ground_z + 1.20);
            let ext_lo = (obs_t_min - self.overhang_m).max(clip_neg);
            let ext_hi = (obs_t_max + self.overhang_m).min(clip_pos);

            // 5. Associate with existing glass plane track or spawn a new track.
            if self.upsert_plane(
                [cx, cy],
                [nx, ny],
                obs_t_min,
                obs_t_max,
                ext_lo,
                ext_hi,
                z_lo,
                z_hi,
                Some(r0),
                has_dual,
                single_bin_ext_only,
                mono_s,
            ) {
                changed = true;
            }
        }

        if changed {
            self.rebuild_flat();
            self.rev = self.rev.wrapping_add(1);
        }
        changed
    }

    #[allow(clippy::too_many_arguments)]
    fn upsert_plane(
        &mut self,
        center: [f64; 2],
        normal: [f64; 2],
        obs_t_min: f64,
        obs_t_max: f64,
        ext_lo: f64,
        ext_hi: f64,
        z_lo: f64,
        z_hi: f64,
        glint_range: Option<f64>,
        has_dual: bool,
        single_bin_ext_only: bool,
        mono_s: f64,
    ) -> bool {
        let [cx, cy] = center;
        let [nx, ny] = normal;
        let mut changed = false;
        let mut matched_idx = None;
        for (pi, p) in self.planes.iter().enumerate() {
            if single_bin_ext_only && !p.is_confirmed() {
                continue;
            }
            // Keep stacked multi-floor glass walls strictly separated by Z band.
            if p.z_hi < z_lo - 0.55 || p.z_lo > z_hi + 0.55 {
                continue;
            }
            let ndot = p.normal[0] * nx + p.normal[1] * ny;
            let min_ndot = if single_bin_ext_only { 0.94 } else { 0.90 };
            if ndot.abs() < min_ndot {
                continue;
            }
            let pdist = p.signed_dist([cx, cy]).abs();
            let max_pdist = if single_bin_ext_only { 0.14 } else { 0.18 };
            if pdist > max_pdist {
                continue;
            }
            let tc = p.tangent_coord([cx, cy]);
            // Coplanar panels on opposite sides of an opening are distinct. Only join
            // direct observations that intersect the existing, possibly carved segment.
            let a = tc + ndot * obs_t_min;
            let b = tc + ndot * obs_t_max;
            if a.min(b) <= p.t_max_ext && a.max(b) >= p.t_min_ext {
                matched_idx = Some(pi);
                break;
            }
        }

        if let Some(pi) = matched_idx {
            let p = &mut self.planes[pi];
            let was_confirmed = p.is_confirmed();
            let tc = p.tangent_coord([cx, cy]);
            let t_sign = if (p.normal[0] * nx + p.normal[1] * ny) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            let (o_lo, o_hi) = if t_sign > 0.0 {
                (tc + obs_t_min, tc + obs_t_max)
            } else {
                (tc - obs_t_max, tc - obs_t_min)
            };
            let (e_lo, e_hi) = if t_sign > 0.0 {
                (tc + ext_lo, tc + ext_hi)
            } else {
                (tc - ext_hi, tc - ext_lo)
            };
            let (old_min, old_max) = (p.t_min_obs, p.t_max_obs);
            p.t_min_obs = old_min.min(o_lo).max(-MAX_PLANE_HALF_SPAN_M);
            p.t_max_obs = old_max.max(o_hi).min(MAX_PLANE_HALF_SPAN_M);
            if o_hi > p.carved_max {
                p.carved_max = f64::INFINITY;
            }
            if o_lo < p.carved_min {
                p.carved_min = f64::NEG_INFINITY;
            }
            if let Some(r) = glint_range.filter(|_| mono_s > p.last_seen_s) {
                if let Glint::Missing([lo, hi]) = p.glint {
                    p.t_min_ext = lo;
                    p.t_max_ext = hi;
                }
                // The normal ray moves along the track while the measured edge stays put.
                // Require a second scan advancing toward the same edge before trimming it.
                let skew = p.normal[0] * ny - p.normal[1] * nx;
                let ray = tc - r * skew;
                let bin = r * BIN_RAD.tan();
                let clipped = was_confirmed && tc.abs() > MIN_SLIDE_CONFIRM_M
                    && skew * tc.signum() < -(0.5 * BIN_RAD).sin()
                    && if tc > 0.0 { (o_hi - old_max).abs() <= bin } else { (o_lo - old_min).abs() <= bin };
                if clipped {
                    if let Glint::Clipped(prev) = p.glint {
                        if prev * ray > 0.0 && ray.abs() > prev.abs() {
                            p.trim_edge(ray, bin + std::f64::consts::SQRT_2 * self.half_voxel_m);
                        }
                    }
                    p.glint = Glint::Clipped(ray);
                } else {
                    p.glint = Glint::Visible;
                }
            }
            p.t_min_ext = p
                .t_min_ext
                .min(e_lo.max(p.carved_min))
                .min(p.t_min_obs)
                .max(-MAX_PLANE_HALF_SPAN_M);
            p.t_max_ext = p
                .t_max_ext
                .max(e_hi.min(p.carved_max))
                .max(p.t_max_obs)
                .min(MAX_PLANE_HALF_SPAN_M);
            p.z_lo = p.z_lo.min(z_lo);
            p.z_hi = p.z_hi.max(z_hi);
            // Rail and glint candidates in one scan share a single confirmation vote.
            if mono_s > p.last_seen_s {
                p.hits = p.hits.saturating_add(1);
                p.last_seen_s = mono_s;
            }
            p.dual_return |= has_dual;
            let now_confirmed = p.is_confirmed();
            if now_confirmed && p.raster_stale(0.04) {
                if !was_confirmed {
                    self.confirmed_planes_total += 1;
                }
                p.rasterize(self.half_voxel_m);
                changed = true;
            }
        } else if !single_bin_ext_only {
            if self.planes.len() >= MAX_PLANES {
                let evict = self
                    .planes
                    .iter()
                    .enumerate()
                    .min_by(|(_, a), (_, b)| {
                        a.is_confirmed()
                            .cmp(&b.is_confirmed())
                            .then_with(|| a.last_seen_s.total_cmp(&b.last_seen_s))
                    })
                    .map(|(i, _)| i)
                    .unwrap_or(0);
                self.planes.remove(evict);
                changed = true;
            }
            let mut trk = GlassPlaneTrack {
                anchor: [cx, cy],
                normal: [nx, ny],
                t_min_obs: obs_t_min,
                t_max_obs: obs_t_max,
                t_min_ext: ext_lo,
                t_max_ext: ext_hi,
                carved_min: f64::NEG_INFINITY,
                carved_max: f64::INFINITY,
                glint: if glint_range.is_some() { Glint::Visible } else { Glint::Rail },
                z_lo,
                z_hi,
                hits: 1,
                dual_return: has_dual,
                last_seen_s: mono_s,
                points: Vec::new(),
            };
            if trk.is_confirmed() {
                trk.rasterize(self.half_voxel_m);
                self.confirmed_planes_total += 1;
                changed = true;
            }
            self.planes.push(trk);
        }
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synth_glass_scan(origin: [f64; 3], glass_x: f64, glass_y0: f64, glass_y1: f64, back_x: f64) -> Vec<[f32; 4]> {
        let mut pts = Vec::new();
        for bi in 0..360 {
            let ang = (bi as f64) * (2.0 * PI / 360.0);
            let dx = ang.cos();
            let dy = ang.sin();
            if dx <= 0.15 {
                continue;
            }
            let t_glass = (glass_x - origin[0]) / dx;
            let y_glass = origin[1] + t_glass * dy;
            let hits_glass = t_glass > 0.3 && y_glass >= glass_y0 && y_glass <= glass_y1;
            let cos_inc = dx; // wall normal is (+1, 0)
            let near_normal = hits_glass && cos_inc >= 0.994; // <= ~6.3 deg Fresnel specular lobe
            if near_normal {
                for &z in &[0.30_f32, 0.50, 0.70] {
                    pts.push([glass_x as f32, y_glass as f32, z, 215.0]);
                }
            }
            if !near_normal || !hits_glass {
                let t_back = (back_x - origin[0]) / dx;
                let y_back = origin[1] + t_back * dy;
                if t_back > 0.3 && t_back < 7.5 && y_back.abs() <= 2.2 {
                    for &z in &[0.30_f32, 0.50, 0.70] {
                        pts.push([back_x as f32, y_back as f32, z, 55.0]);
                    }
                }
            }
        }
        pts
    }

    #[test]
    fn glass_requires_distinct_scans() {
        let origin = [0.0, 0.0, 0.45];
        let mut points = Vec::new();
        for deg in -28_i32..=28 {
            let slope = (deg as f32).to_radians().tan();
            points.push([5.0, 5.0 * slope, 0.55, 45.0]);
            if (4..=7).contains(&deg.abs()) {
                for z in [0.3, 0.5, 0.7] {
                    points.push([2.5, 2.5 * slope, z, 215.0]);
                }
            }
        }
        let mut det = SpecularGlassDetector::default();
        for t in [1.0, 1.0] {
            det.ingest_scan(origin, 0.0, &points, t);
            assert!(det.points().is_empty(), "two glints in one scan are one observation");
        }
        det.ingest_scan(origin, 0.0, &points, 1.1);
        // The two distinct patches can each confirm only on the second scan.
        assert_eq!(det.active_plane_count(), 2);
    }

    #[test]
    fn glass_without_back_wall() {
        let origin = [0.0, 0.0, 0.45];
        let mut scan = synth_glass_scan(origin, 2.5, -1.5, 1.5, 5.5);
        scan.retain(|p| p[0] < 3.0);
        let mut det = SpecularGlassDetector::default();
        for t in [1.0, 1.1, 1.2] {
            det.ingest_scan(origin, 0.0, &scan, t);
        }
        assert_eq!(det.active_plane_count(), 1, "a distant wall can lie beyond LiDAR range");
    }

    // Two short fixed side panels with an open sliding door in between.
    #[test]
    fn glass_keeps_panel_gap() {
        let mut points = Vec::new();
        for side in [-1.0_f32, 1.0] {
            for i in 0..=24 {
                let y = side * (0.35 + i as f32 * 0.025);
                points.extend([
                    [2.0, y, 0.08, 0.0],
                    [2.0, y, 2.05, 0.0],
                    [4.0, 2.0 * y, 0.55, 50.0],
                ]);
            }
        }
        let mut det = SpecularGlassDetector::default();
        for t in [1.0, 1.1] {
            det.ingest_scan([0.0, 0.0, 0.45], 0.0, &points, t);
        }
        assert_eq!(det.active_plane_count(), 2);
        assert!(det.points().iter().all(|p| p[1].abs() >= 0.35));
    }

    // The highlight slides along a pane but stops at its edge. The doorway
    // looks out of lidar range, so a far return is never available for carving.
    #[test]
    fn sliding_glass_edge() {
        for side in [-1.0, 1.0] {
            let mut det = SpecularGlassDetector::new(0.35, 0.05);
            let (lo, hi) = if side > 0.0 { (-1.5, 0.5) } else { (-0.5, 1.5) };
            for i in 0..=11 {
                let origin = [1.25, side * 0.05 * i as f64, 0.45];
                let scan = synth_glass_scan(origin, 2.5, lo, hi, 12.0);
                det.ingest_scan(origin, 0.0, &scan, 1.0 + 0.1 * i as f64);
            }
            assert_eq!(det.active_plane_count(), 1);
            let end = det.points().iter().map(|p| side * p[1]).fold(f64::NEG_INFINITY, f64::max);
            assert!((0.50..=0.60).contains(&end), "published edge {end}");
        }
    }

    #[test]
    fn glass_loss_and_return() {
        for side in [-1.0, 1.0] {
            let mut det = SpecularGlassDetector::new(0.35, 0.05);
            let tip = |d: &SpecularGlassDetector| {
                d.points().iter().map(|p| side * p[1]).fold(f64::NEG_INFINITY, f64::max)
            };
            let observe = |d: &mut SpecularGlassDetector, y: f64, frame: i32, limit: f64| {
                let origin = [1.25, side * y, 0.45];
                let mut scan = synth_glass_scan(origin, 2.5, -2.0, 2.0, 4.8);
                scan.retain(|p| p[3] < 150.0 || side * p[1] as f64 <= limit);
                d.ingest_scan(origin, 0.0, &scan, 1.0 + 0.1 * frame as f64);
            };
            for i in 0..=8 {
                observe(&mut det, 0.05 * i as f64, i, 2.0);
            }
            let prev = tip(&det);
            // One asymmetric scan on a continuous pane cannot certify an edge.
            observe(&mut det, 0.45, 9, 0.50);
            assert!(tip(&det) >= prev - 0.01, "one missing flank {} -> {}", prev, tip(&det));
            for i in 10..=13 {
                observe(&mut det, 0.05 * i as f64, i, 2.0);
            }
            assert!(tip(&det) > 1.0, "direct reflections return {}", tip(&det));
            // An unobservable return at the center of a confirmed pane is not an opening.
            for i in 14..=24 {
                observe(&mut det, 0.05 * i as f64, i, -5.0);
            }
            assert!(tip(&det) > 1.4, "uncertain pane side {}", tip(&det));
            for i in 25..=32 {
                let y = 0.65 + (i - 25) as f64 * 0.05;
                observe(&mut det, y, i, 0.88);
            }
            assert!((0.87..=1.0).contains(&tip(&det)), "reobserved edge {}", tip(&det));
        }
    }

    #[test]
    fn sliding_rotated_panes() {
        for theta in [0.7_f64, 2.1, std::f64::consts::PI, -2.7] {
            let (s, c) = theta.sin_cos();
            let mut det = SpecularGlassDetector::new(0.35, 0.05);
            for i in 0..=11 {
                let origin = [1.25, 0.05 * i as f64, 0.45];
                let mut scan = synth_glass_scan(origin, 2.5, -1.5, 0.5, 12.0);
                for p in &mut scan {
                    let (x, y) = (p[0] as f64, p[1] as f64);
                    p[0] = (x*c-y*s) as f32;
                    p[1] = (x*s+y*c) as f32;
                }
                let [x,y,z] = origin;
                det.ingest_scan([x*c-y*s, x*s+y*c,z], 0.0, &scan, 1.0 + 0.1 * i as f64);
            }
            let end = det.points().iter().map(|p| -s*p[0]+c*p[1]).fold(f64::NEG_INFINITY, f64::max);
            assert!((0.5..=0.60).contains(&end), "theta={theta} edge {end}");
        }
    }

    // A dropout between upright returns must not make the inferred ends
    // oscillate with body yaw. Reacquiring the highlight restores the bounds.
    #[test]
    fn dropout_between_posts() {
        let mut det = SpecularGlassDetector::new(0.35, 0.05);
        let origin = [1.0, 0.0, 0.45];
        let glints = synth_glass_scan(origin, 2.5, -1.5, 1.5, 8.0);
        for t in [1.0, 1.1] {
            det.ingest_scan(origin, 0.0, &glints, t);
        }
        let end = |d: &SpecularGlassDetector| {
            d.points().iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max)
        };
        let initial = end(&det);
        assert!(initial.is_finite() && initial < 0.8);
        let mut posts = vec![[4.5, 0.0, 0.45, 40.0]];
        for sign in [-1.0, 1.0] {
            for z in [0.25, 0.45, 0.65] {
                posts.push([2.5, sign * 1.2, z, 55.0]);
            }
        }
        det.ingest_scan(origin, 0.0, &posts, 1.2);
        assert_eq!(end(&det), initial);
        det.ingest_scan(origin, 0.0, &posts, 1.3);
        let uncertain_end = end(&det);
        assert!((1.15..1.25).contains(&uncertain_end), "extent {uncertain_end}");
        // Lack of evidence does not certify that it is safe to cross after the TTL.
        det.ingest_scan(origin, 0.0, &posts, 22.0);
        assert_eq!(end(&det), uncertain_end);
        det.ingest_scan(origin, 0.0, &glints, 22.1);
        assert!((end(&det) - initial).abs() < 0.01);
        det.ingest_scan(origin, 0.0, &[], 43.0);
        assert!(det.points().is_empty());
    }

    // The front sensor can be too close for normal-incidence carving while
    // the body is still waiting beside the measured edge.
    #[test]
    fn close_pane_survives_wait() {
        let mut det = SpecularGlassDetector::new(0.35, 0.05);
        let origin = [1.0, 0.0, 0.45];
        let glints = synth_glass_scan(origin, 2.5, -1.5, 1.5, 8.0);
        for t in [1.0, 1.1] {
            det.ingest_scan(origin, 0.0, &glints, t);
        }
        let before = det.points().to_vec();
        assert!(!before.is_empty());
        let wall = [[2.1, 1.4, 0.55, 50.0]];
        let eye = [2.15, 0.8, 0.45];
        let body = [1.9, 0.5, 0.39];
        for t in [1.2, 15.0, 22.0] {
            det.ingest_scan_at(eye, body, 0.0, &wall, t);
            assert_eq!(det.points().len(), before.len(), "lost pane at {t}");
        }
        assert_eq!(det.points(), before);
        // Moving away along the wall leaves the old edge outside the body.
        det.ingest_scan_at([2.15, 2.5, 0.45], [1.9, 2.2, 0.39], 0.0, &wall, 22.1);
        assert!(det.points().is_empty());
    }

    #[test]
    fn occlusion_keeps_extent() {
        let mut det = SpecularGlassDetector::new(0.35, 0.05);
        let origin = [1.0, 0.0, 0.45];
        let glints = synth_glass_scan(origin, 2.5, -1.5, 1.5, 8.0);
        for t in [1.0, 1.1] {
            det.ingest_scan(origin, 0.0, &glints, t);
        }
        let before = det.points().to_vec();
        assert!(!before.is_empty());
        for i in 0..=8 {
            let y = i as f32 * 0.08;
            let fore = [[1.6, y, 0.4, 40.0], [1.6, y, 0.8, 40.0]];
            det.ingest_scan([1.0, y as f64, 0.45], 0.0, &fore, 1.2 + 0.1 * i as f64);
        }
        assert_eq!(det.points(), before);
    }

    #[test]
    fn glass_tracks_slow_slide() {
        let mut det = SpecularGlassDetector::default();
        let edge = |d: &SpecularGlassDetector| {
            d.points().iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max)
        };
        let mut initial = 0.0;
        for i in 0..=16 {
            let origin = [0.5, 0.02 * i as f64, 0.45];
            let scan = synth_glass_scan(origin, 2.5, -1.5, 1.5, 5.5);
            det.ingest_scan(origin, 0.0, &scan, 1.0 + 0.1 * i as f64);
            if i == 1 {
                assert_eq!(det.active_plane_count(), 1);
                initial = edge(&det);
            }
        }
        // Fifteen small updates move the hotspot 30 cm along the pane.
        assert!(edge(&det) >= initial + 0.25, "{} -> {}", initial, edge(&det));
    }

    // Normal-incidence specular peak + flanking transmission must confirm a glass barrier
    // pre-contact within 2 frames, while solid matte walls, uniformly glossy walls, and
    // wall-mounted retro-reflectors must produce zero false positives.
    #[test]
    fn specular_glass_detects_and_rejects_false_positives() {
        let mut det = SpecularGlassDetector::default();

        // 1) Solid matte wall (intensity 60) -> 0 detections.
        let mut matte = Vec::new();
        for iy in -25..=25 {
            let y = iy as f32 * 0.08;
            for &z in &[0.30_f32, 0.50, 0.70] {
                matte.push([2.5_f32, y, z, 60.0]);
            }
        }
        assert!(!det.ingest_scan([0.0, 0.0, 0.45], 0.0, &matte, 1.0));
        assert!(!det.ingest_scan([0.0, 0.0, 0.45], 0.0, &matte, 1.1));
        assert_eq!(det.active_plane_count(), 0);

        // 2) Retro-reflective sign (intensity 230) mounted on a solid matte wall -> 0 detections.
        let mut sign_wall = matte.clone();
        for iy in -2..=2 {
            let y = iy as f32 * 0.06;
            for &z in &[0.30_f32, 0.50, 0.70] {
                sign_wall.push([2.5_f32, y, z, 230.0]);
            }
        }
        assert!(!det.ingest_scan([0.0, 0.0, 0.45], 0.0, &sign_wall, 1.2));
        assert!(!det.ingest_scan([0.0, 0.0, 0.45], 0.0, &sign_wall, 1.3));
        assert_eq!(det.active_plane_count(), 0);

        // 3) Uniformly glossy solid wall (intensity 210 across 40 deg) -> 0 detections.
        let mut glossy = Vec::new();
        for iy in -25..=25 {
            let y = iy as f32 * 0.08;
            for &z in &[0.30_f32, 0.50, 0.70] {
                glossy.push([2.5_f32, y, z, 210.0]);
            }
        }
        assert!(!det.ingest_scan([0.0, 0.0, 0.45], 0.0, &glossy, 1.4));
        assert!(!det.ingest_scan([0.0, 0.0, 0.45], 0.0, &glossy, 1.5));
        assert_eq!(det.active_plane_count(), 0);

        // 4) Real transparent glass wall at x = 3.2 m (y in [-1.5, 0.35], background wall at x = 6.5 m).
        let scan1 = synth_glass_scan([0.8, 0.0, 0.45], 3.2, -1.5, 0.35, 6.5);
        let scan2 = synth_glass_scan([1.0, 0.0, 0.45], 3.2, -1.5, 0.35, 6.5);
        det.ingest_scan([0.8, 0.0, 0.45], 0.0, &scan1, 2.0);
        assert_eq!(det.active_plane_count(), 0, "1st frame must wait for confirmation");
        assert!(det.ingest_scan([1.0, 0.0, 0.45], 0.0, &scan2, 2.1));
        assert_eq!(det.active_plane_count(), 1);
        assert!(!det.points().is_empty());
        // All emitted glass points must lie right on the glass plane x ~= 3.2 m.
        for p in det.points() {
            assert!((p[0] - 3.2).abs() < 0.06, "point {p:?} off glass plane");
        }

        // 5) Self-healing: if the robot walks straight across the plane, it auto-prunes.
        assert!(det.ingest_scan([3.5, 0.0, 0.45], 0.0, &[], 2.5));
        assert_eq!(det.active_plane_count(), 0);
        assert!(det.points().is_empty());
    }

    // Pure-LiDAR floor-track + torso-void detector confirms 100% zero-return AR glass viewed
    // obliquely (zero specular glint, zero camera) while rejecting standalone curbs, flat
    // doorway thresholds, and solid walls with baseboards.
    #[test]
    fn frame_rail_detects_oblique_ar_glass_and_rejects_curbs() {
        let mut det = SpecularGlassDetector::default();
        let origin = [0.6, 0.4, 0.45];

        // 1) Oblique 100% zero-return AR glass at x = 3.25, y in [-1.35, +0.35]:
        //    8 cm aluminum floor track (h = 0.08 m), two vertical jambs, back wall at x = 6.2,
        //    intensity = 0.0 everywhere (no specular glint).
        let mut ar_scan = Vec::new();
        for iy in -27..=7 {
            let y = iy as f32 * 0.05;
            ar_scan.push([3.25_f32, y, 0.08_f32, 0.0]);
            ar_scan.push([3.25_f32, y, 0.12_f32, 0.0]);
            // Penetrating back wall behind glass
            ar_scan.push([6.20_f32, y, 0.55_f32, 0.0]);
        }
        for &jy in &[-1.35_f32, 0.35_f32] {
            for iz in 0..6 {
                ar_scan.push([3.25_f32, jy, 0.25 + iz as f32 * 0.16, 0.0]);
            }
        }
        assert!(!det.ingest_scan(origin, 0.0, &ar_scan, 1.0));
        assert_eq!(det.active_plane_count(), 0);
        assert!(det.ingest_scan(origin, 0.0, &ar_scan, 1.15));
        assert_eq!(det.active_plane_count(), 1);
        assert!(
            det.points().iter().all(|p| (p[0] - 3.25).abs() < 0.08 && p[1] <= 0.38),
            "rail glass overlay must stay tightly on x=3.25 without spilling into open doorway"
        );

        // 2) Standalone floor curb (no vertical jambs, no ceiling header) -> 0 detections.
        let mut curb_det = SpecularGlassDetector::default();
        let mut curb_scan = Vec::new();
        for iy in -20..=20 {
            let y = iy as f32 * 0.05;
            curb_scan.push([3.0_f32, y, 0.08_f32, 0.0]);
            curb_scan.push([6.2_f32, y, 0.55_f32, 0.0]);
        }
        for k in 0..3 {
            curb_det.ingest_scan(origin, 0.0, &curb_scan, 1.0 + k as f64 * 0.15);
        }
        assert_eq!(curb_det.active_plane_count(), 0, "standalone curb must not trigger glass wall");

        // 3) Flat 2 cm open doorway threshold + jambs -> below 4 cm rail floor -> 0 detections.
        let mut thresh_det = SpecularGlassDetector::default();
        let mut thresh_scan = Vec::new();
        for iy in -15..=15 {
            let y = iy as f32 * 0.05;
            thresh_scan.push([3.0_f32, y, 0.02_f32, 0.0]);
            thresh_scan.push([6.2_f32, y, 0.55_f32, 0.0]);
        }
        for &jy in &[-0.75_f32, 0.75_f32] {
            for iz in 0..6 {
                thresh_scan.push([3.0_f32, jy, 0.25 + iz as f32 * 0.16, 0.0]);
            }
        }
        for k in 0..3 {
            thresh_det.ingest_scan(origin, 0.0, &thresh_scan, 1.0 + k as f64 * 0.15);
        }
        assert_eq!(thresh_det.active_plane_count(), 0, "flat 2 cm doorway threshold must stay open");

        // 4) Solid matte wall with baseboard -> dense torso hits reject glass -> 0 detections.
        let mut wall_det = SpecularGlassDetector::default();
        let mut wall_scan = ar_scan.clone();
        for iy in -27..=7 {
            let y = iy as f32 * 0.05;
            wall_scan.push([3.25_f32, y, 0.55_f32, 0.0]);
        }
        for k in 0..3 {
            wall_det.ingest_scan(origin, 0.0, &wall_scan, 1.0 + k as f64 * 0.15);
        }
        assert_eq!(wall_det.active_plane_count(), 0, "solid wall with baseboard must not trigger glass");

        // 5) Wall-to-wall 8 cm corridor step/curb meeting continuous corridor side walls (no
        //    ceiling header, no freestanding doorway jamb) -> 0 false glass detections.
        let mut step_det = SpecularGlassDetector::default();
        let mut step_scan = Vec::new();
        for iy in -26..=26 {
            let y = iy as f32 * 0.05;
            step_scan.push([3.25_f32, y, 0.08_f32, 0.0]);
            step_scan.push([6.20_f32, y, 0.55_f32, 0.0]);
        }
        for ix in 10..=40 {
            let x = ix as f32 * 0.10;
            for &wy in &[-1.35_f32, 1.35_f32] {
                for iz in 0..5 {
                    step_scan.push([x, wy, 0.25 + iz as f32 * 0.16, 0.0]);
                }
            }
        }
        for k in 0..3 {
            step_det.ingest_scan([0.6, 0.0, 0.45], 0.0, &step_scan, 1.0 + k as f64 * 0.15);
        }
        assert_eq!(step_det.active_plane_count(), 0, "wall-to-wall corridor curb must not trigger glass");

        // 6) Curb flanked by low 0.28 m boxes where far background wall points arrive FIRST in the
        //    same azimuth bin must not inherit background Z to fake tall structural door jambs.
        let mut bg_det = SpecularGlassDetector::default();
        let mut bg_scan = Vec::new();
        for &jy in &[-0.85_f32, 0.85_f32] {
            // Far background wall arrives first at z = 1.10 m, followed by a low 0.28 m box at x = 3.0 m.
            bg_scan.push([6.2_f32, jy * 2.07, 1.10_f32, 0.0]);
            bg_scan.push([3.0_f32, jy, 0.26_f32, 0.0]);
            bg_scan.push([3.0_f32, jy, 0.28_f32, 0.0]);
        }
        for iy in -16..=16 {
            let y = iy as f32 * 0.05;
            bg_scan.push([3.0_f32, y, 0.08_f32, 0.0]);
            bg_scan.push([6.2_f32, y, 0.55_f32, 0.0]);
        }
        for k in 0..3 {
            bg_det.ingest_scan(origin, 0.0, &bg_scan, 1.0 + k as f64 * 0.15);
        }
        assert_eq!(
            bg_det.active_plane_count(),
            0,
            "far background Z must not merge with low foreground box into a false jamb"
        );
    }

    // Stacked multi-floor glass walls at identical XY must stay distinct by Z band, and walking
    // on Floor 2 directly above Floor 1's glass must neither merge nor evict Floor 1's plane.
    #[test]
    fn multifloor_glass_planes_stay_isolated() {
        let mut det = SpecularGlassDetector::default();
        let make_floor_scan = |ground_z: f64| {
            let mut pts = synth_glass_scan([0.8, 0.0, ground_z + 0.45], 2.5, -1.5, 1.5, 5.5);
            for p in &mut pts {
                p[2] += ground_z as f32;
            }
            pts
        };
        let scan_f1 = make_floor_scan(0.0);
        det.ingest_scan([0.8, 0.0, 0.45], 0.0, &scan_f1, 1.0);
        det.ingest_scan([0.85, 0.0, 0.45], 0.0, &scan_f1, 1.2);
        assert_eq!(det.active_plane_count(), 1);

        // Floor 2 glass directly above (ground_z = 3.2 m) must confirm as a second distinct plane.
        let scan_f2 = make_floor_scan(3.2);
        det.ingest_scan([0.8, 0.0, 3.65], 3.2, &scan_f2, 1.4);
        det.ingest_scan([0.85, 0.0, 3.65], 3.2, &scan_f2, 1.6);
        assert_eq!(det.active_plane_count(), 2, "Floor 1 and Floor 2 planes must not merge");
        assert!(
            det.points().iter().all(|p| p[2] < 1.30 || p[2] > 3.10),
            "no points may bridge the empty inter-floor ceiling band"
        );

        // Walking across x = 2.5 on Floor 2 (z = 3.65) may evict Floor 2's plane, never Floor 1's.
        det.ingest_scan([3.2, 0.0, 3.65], 3.2, &[], 1.8);
        assert_eq!(det.active_plane_count(), 1, "Floor 2 traversal must preserve Floor 1 glass");
        assert!(det.points().iter().all(|p| p[2] < 1.30));
    }

    // Verifies: (1) 1.2 m framed glass door flanked by solid walls confirms on single-return LiDAR;
    // (2) normal-incidence doorway carving stays carved across subsequent specular scans;
    // (3) AR floor-rail detector ignores background baseboards behind transparent glass.
    #[test]
    fn framed_door_carve_and_rail_fg_gate() {
        // 1) 1.2 m framed glass door (`y in [-0.6, 0.6]`) set in a continuous solid wall at x = 2.5 m.
        let mut door_det = SpecularGlassDetector::default();
        let origin = [0.0, 0.0, 0.45];
        let mut door_scan = Vec::new();
        for bi in 0..360 {
            let ang = (bi as f64) * (2.0 * PI / 360.0);
            let (dy, dx) = ang.sin_cos();
            if dx <= 0.25 {
                continue;
            }
            let t = 2.5 / dx;
            let y = t * dy;
            if y.abs() <= 0.60 {
                if y.abs() <= 0.16 {
                    for z in [0.35_f32, 0.55, 0.75] {
                        door_scan.push([2.5, y as f32, z, 210.0]);
                    }
                } else {
                    let tb = 5.5 / dx;
                    door_scan.push([5.5, (tb * dy) as f32, 0.55, 45.0]);
                }
            } else if y.abs() <= 3.0 {
                for z in [0.35_f32, 0.55, 0.75] {
                    door_scan.push([2.5, y as f32, z, 45.0]);
                }
            }
        }
        door_det.ingest_scan(origin, 0.0, &door_scan, 1.0);
        door_det.ingest_scan([0.05, 0.0, 0.45], 0.0, &door_scan, 1.2);
        assert_eq!(
            door_det.active_plane_count(),
            1,
            "1.2 m framed glass door set in a solid wall must confirm cleanly"
        );

        // 2) Normal-incidence doorway carving must stay carved even when the adjacent glass pane
        //    keeps producing specular glints on the same and subsequent scans.
        let mut carve_det = SpecularGlassDetector::default();
        let s1 = synth_glass_scan([0.5, 0.0, 0.45], 2.5, -1.2, 0.15, 5.5);
        carve_det.ingest_scan([0.5, 0.0, 0.45], 0.0, &s1, 1.0);
        carve_det.ingest_scan([0.55, 0.0, 0.45], 0.0, &s1, 1.2);
        assert_eq!(carve_det.active_plane_count(), 1);
        let max_y_before = carve_det
            .points()
            .iter()
            .map(|p| p[1])
            .fold(f64::NEG_INFINITY, f64::max);
        // A side return alone says nothing about the unobserved sector ahead.
        let side = [[0.55, 2.0, 0.55, 45.0]];
        assert!(!carve_det.ingest_scan([0.55, 0.48, 0.45], 0.0, &side, 1.3));
        // Move perpendicular to the open doorway at y = 0.48 while glass at y <= 0.15 still glints.
        let mut s_carve = synth_glass_scan([0.55, 0.0, 0.45], 2.5, -1.2, 0.15, 5.5);
        s_carve.push([5.5, 0.48, 0.55, 45.0]);
        carve_det.ingest_scan([0.55, 0.48, 0.45], 0.0, &s_carve, 1.4);
        let max_y_after = carve_det
            .points()
            .iter()
            .map(|p| p[1])
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            max_y_after < max_y_before - 0.15 && max_y_after <= 0.44,
            "carved doorway must stay open across same-scan specular upsert: before={max_y_before:.2}, after={max_y_after:.2}"
        );

        // 3) AR floor-rail with background baseboard at x = 4.2 m behind glass rail at x = 2.0 m
        //    must keep the rail anchored at x ~ 2.0 m (foreground-gated).
        let mut rail_det = SpecularGlassDetector::default();
        let mut rail_scan = Vec::new();
        for iy in -18..=18 {
            let y = iy as f32 * 0.05;
            rail_scan.push([2.0, y, 0.08, 0.0]);
            rail_scan.push([2.0, y, 2.05, 0.0]);
            // Background room baseboard within MAX_RANGE_M (4.2 m) behind transparent glass.
            rail_scan.push([4.2, y * 2.1, 0.08, 0.0]);
            rail_scan.push([4.2, y * 2.1, 0.65, 0.0]);
        }
        for k in 0..3 {
            rail_det.ingest_scan(origin, 0.0, &rail_scan, 1.0 + k as f64 * 0.15);
        }
        assert_eq!(rail_det.active_plane_count(), 1, "background baseboard must not defeat AR rail");
        let mean_x = rail_det.points().iter().map(|p| p[0]).sum::<f64>()
            / rail_det.points().len().max(1) as f64;
        assert!(
            (mean_x - 2.0).abs() < 0.12,
            "AR glass barrier must stay at foreground rail x=2.0 m, got {mean_x:.2}"
        );
    }
}
