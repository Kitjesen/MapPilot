//! Pre-contact 3D LiDAR specular-peak and dual-return glass detector.
//!
//! Combines intensity-peak glass detection with tangential plane extrapolation
//! (TOPGN, arXiv:2408.05608) and multi-return / behind-plane transmission
//! verification (Zhao et al., arXiv:2406.10494) to detect transparent glass walls
//! 1-4 m before physical contact without false positives on matte walls, glossy
//! solid walls, wall-mounted retro-reflectors, or thin metal poles.
//!
//! Confirmed glass segments are emitted as a non-destructive 3D overlay applied
//! during `LocalObstacleMap` bitmap packing so oblique rays penetrating the glass
//! cannot erase the detected barrier from LiDAR log-odds.

use std::f64::consts::PI;

const N_BINS: usize = 180; // 2-degree azimuth sectors
const BIN_RAD: f64 = 2.0 * PI / (N_BINS as f64);
const INV_BIN_RAD: f64 = (N_BINS as f64) / (2.0 * PI);

const SPEC_INTENSITY_MIN: f32 = 155.0;
const MIN_RANGE_M: f64 = 0.22;
const MAX_RANGE_M: f64 = 4.80;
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
const EXTRAP_HALF_M: f64 = 0.55;
const MAX_PLANE_HALF_SPAN_M: f64 = 6.00;

const CONFIRM_HITS: u32 = 2;
const PLANE_TTL_S: f64 = 20.0;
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

struct GlassPlaneTrack {
    anchor: [f64; 2],
    normal: [f64; 2],
    /// Observed tangential range of direct specular reflections along `t = (-ny, nx)`.
    t_min_obs: f64,
    t_max_obs: f64,
    /// Extrapolated glass segment bounds clipped against solid walls/frames.
    t_min_ext: f64,
    t_max_ext: f64,
    z_lo: f64,
    z_hi: f64,
    hits: u32,
    dual_return: bool,
    last_robot_side: f64,
    expires_s: f64,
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
        // Require physical planar span (>= 11 cm, or >= 7 cm with multi-frame / dual-return
        // evidence) so thin shiny poles (<= 5 cm) can never masquerade as glass walls.
        self.hits >= CONFIRM_HITS
            && (obs_span >= MIN_GLASS_OBS_SPAN_M
                || (obs_span >= MIN_SLIDE_CONFIRM_M && (self.hits >= 3 || self.dual_return)))
    }

    fn rasterize(&mut self) {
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
        self.points.reserve((n_lat + 1) * n_z);
        for li in 0..=n_lat {
            let frac = (li as f64) / (n_lat as f64);
            let s = self.t_min_ext + frac * span;
            let x = self.anchor[0] + s * t_axis[0];
            let y = self.anchor[1] + s * t_axis[1];
            for zi in 0..n_z {
                self.points.push([x, y, z0 + (zi as f64) * dz]);
            }
        }
    }
}

pub struct SpecularGlassDetector {
    enabled: bool,
    planes: Vec<GlassPlaneTrack>,
    flat_points: Vec<[f64; 3]>,
    confirmed_planes_total: u64,
    rev: u64,
}

impl Default for SpecularGlassDetector {
    fn default() -> Self {
        Self {
            enabled: true,
            planes: Vec::new(),
            flat_points: Vec::new(),
            confirmed_planes_total: 0,
            rev: 0,
        }
    }
}

impl SpecularGlassDetector {
    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        if !enabled && !self.planes.is_empty() {
            self.planes.clear();
            self.flat_points.clear();
            self.rev = self.rev.wrapping_add(1);
        }
    }

    pub fn clear(&mut self) {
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
        let robot_xy = [sensor_origin[0], sensor_origin[1]];
        let robot_z = sensor_origin[2];
        let before_n = self.planes.len();
        self.planes.retain_mut(|p| {
            if mono_s > p.expires_s {
                return false;
            }
            if robot_z < p.z_lo - 0.55 || robot_z > p.z_hi + 0.55 {
                return true;
            }
            let sd = p.signed_dist(robot_xy);
            let tc = p.tangent_coord(robot_xy);
            let in_span = tc >= p.t_min_ext - 0.10 && tc <= p.t_max_ext + 0.10;
            if in_span && p.last_robot_side.abs() > 0.12 && sd * p.last_robot_side < 0.0 {
                return false;
            }
            if sd.abs() > 0.12 {
                p.last_robot_side = sd;
            }
            true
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
        let mut any_specular = false;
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
            let r = dx.hypot(dy);
            if !(MIN_RANGE_M..=8.0).contains(&r) {
                continue;
            }
            let mut b = ((dy.atan2(dx) + PI) * INV_BIN_RAD).floor() as isize;
            if b < 0 {
                b = 0;
            } else if b >= N_BINS as isize {
                b = (N_BINS - 1) as isize;
            }
            let bin = &mut bins[b as usize];
            if in_rail {
                if (0.40..=MAX_RANGE_M).contains(&r) {
                    any_rail = true;
                    bin.rail_count = bin.rail_count.saturating_add(1);
                    if r < bin.rail_min_r {
                        bin.rail_min_r = r;
                    }
                    bin.rail_sum_x += wx as f64;
                    bin.rail_sum_y += wy as f64;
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
            if inten >= SPEC_INTENSITY_MIN && r <= MAX_RANGE_M {
                any_specular = true;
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

        // 2b. Normal-incidence doorway carving: if the laser aimed straight perpendicular (0 deg)
        // at an *extrapolated* region beyond `[t_min_obs, t_max_obs]` passes cleanly through to
        // `> r_perp + BEHIND_MARGIN_M` with zero specular return, trim the speculative overhang
        // back to the observed glass edge so open doorways stay full width. Never erases the
        // directly observed specular core `[t_min_obs, t_max_obs]`.
        for p in &mut self.planes {
            if !p.is_confirmed() || robot_z < p.z_lo - 0.55 || robot_z > p.z_hi + 0.55 {
                continue;
            }
            let sd = p.signed_dist(robot_xy);
            let r_perp = sd.abs();
            if !(0.55..=3.80).contains(&r_perp) {
                continue;
            }
            let tc_r = p.tangent_coord(robot_xy);
            let in_pos_ext = tc_r > p.t_max_obs + 0.08 && tc_r <= p.t_max_ext + 0.08;
            let in_neg_ext = tc_r < p.t_min_obs - 0.08 && tc_r >= p.t_min_ext - 0.08;
            if !in_pos_ext && !in_neg_ext {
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
            let mut hit_on_plane = false;
            let mut clear_through = false;
            for off in -1..=1isize {
                let bi = ((bi_c + off).rem_euclid(N_BINS as isize)) as usize;
                let b = &bins[bi];
                if (b.spec_count > 0 && (b.spec_min_r - r_perp).abs() <= 0.24)
                    || (b.count > 0 && (b.min_r - r_perp).abs() <= 0.22)
                {
                    hit_on_plane = true;
                }
                if off == 0 && (b.count == 0 || b.min_r > r_perp + BEHIND_MARGIN_M) {
                    clear_through = true;
                }
            }
            if clear_through && !hit_on_plane {
                let prev = (p.t_min_ext, p.t_max_ext);
                if in_pos_ext {
                    p.t_max_ext = (tc_r - 0.06).max(p.t_max_obs + 0.04).min(p.t_max_ext);
                } else if in_neg_ext {
                    p.t_min_ext = (tc_r + 0.06).min(p.t_min_obs - 0.04).max(p.t_min_ext);
                }
                if (p.t_min_ext - prev.0).abs() > 0.03 || (p.t_max_ext - prev.1).abs() > 0.03 {
                    p.rasterize();
                    changed = true;
                }
            }
        }

        if !any_specular && !any_rail {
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
                let mut rbins = [0usize; 56];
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
                    robot_xy,
                    [cx, cy],
                    [nx, ny],
                    -half_span,
                    half_span,
                    -half_span,
                    half_span,
                    z_lo,
                    z_hi,
                    true,
                    false,
                    mono_s,
                ) {
                    changed = true;
                }
            }
        }

        if !any_specular {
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
                    if b.count == 0 || b.min_r > r_plane + BEHIND_MARGIN_M {
                        trans_bins += 1;
                    } else if (b.min_r - r_plane).abs() <= COPLANAR_TOL_M {
                        solid_coplanar += 1;
                        if lat_t > 0.0 {
                            clip_pos = clip_pos.min((lat_t - 0.08).max(obs_t_max));
                        } else {
                            clip_neg = clip_neg.max((lat_t + 0.08).min(obs_t_min));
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
            let ext_lo = (obs_t_min - EXTRAP_HALF_M).max(clip_neg);
            let ext_hi = (obs_t_max + EXTRAP_HALF_M).min(clip_pos);

            // 5. Associate with existing glass plane track or spawn a new track.
            if self.upsert_plane(
                robot_xy,
                [cx, cy],
                [nx, ny],
                obs_t_min,
                obs_t_max,
                ext_lo,
                ext_hi,
                z_lo,
                z_hi,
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
        robot_xy: [f64; 2],
        center: [f64; 2],
        normal: [f64; 2],
        obs_t_min: f64,
        obs_t_max: f64,
        ext_lo: f64,
        ext_hi: f64,
        z_lo: f64,
        z_hi: f64,
        has_dual: bool,
        single_bin_ext_only: bool,
        mono_s: f64,
    ) -> bool {
        let [cx, cy] = center;
        let [nx, ny] = normal;
        let r0 = (cx - robot_xy[0]).hypot(cy - robot_xy[1]);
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
            let max_tc_gap = if single_bin_ext_only { 0.45 } else { 1.10 };
            if tc >= p.t_min_ext - max_tc_gap && tc <= p.t_max_ext + max_tc_gap {
                matched_idx = Some(pi);
                break;
            }
        }

        if let Some(pi) = matched_idx {
            let p = &mut self.planes[pi];
            let was_confirmed = p.is_confirmed();
            let prev_ext = (p.t_min_ext, p.t_max_ext);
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
            p.t_min_obs = p.t_min_obs.min(o_lo).max(-MAX_PLANE_HALF_SPAN_M);
            p.t_max_obs = p.t_max_obs.max(o_hi).min(MAX_PLANE_HALF_SPAN_M);
            p.t_min_ext = p.t_min_ext.min(e_lo).max(-MAX_PLANE_HALF_SPAN_M);
            p.t_max_ext = p.t_max_ext.max(e_hi).min(MAX_PLANE_HALF_SPAN_M);
            p.z_lo = p.z_lo.min(z_lo);
            p.z_hi = p.z_hi.max(z_hi);
            p.hits = p.hits.saturating_add(1);
            p.dual_return |= has_dual;
            p.expires_s = mono_s + PLANE_TTL_S;
            let sd = p.signed_dist(robot_xy);
            if sd.abs() > 0.12 {
                p.last_robot_side = sd;
            }
            let now_confirmed = p.is_confirmed();
            if now_confirmed
                && (!was_confirmed
                    || (p.t_min_ext - prev_ext.0).abs() > 0.04
                    || (p.t_max_ext - prev_ext.1).abs() > 0.04)
            {
                if !was_confirmed {
                    self.confirmed_planes_total += 1;
                }
                p.rasterize();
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
                            .then_with(|| a.expires_s.total_cmp(&b.expires_s))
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
                z_lo,
                z_hi,
                hits: 1,
                dual_return: has_dual,
                last_robot_side: -r0,
                expires_s: mono_s + PLANE_TTL_S,
                points: Vec::new(),
            };
            if trk.is_confirmed() {
                trk.rasterize();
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
}
