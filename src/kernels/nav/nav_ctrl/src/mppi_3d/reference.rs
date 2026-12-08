use std::f64::consts::PI;

use crate::control::LtNavTwist;
use lingtu_nav_geom::scan_grid::{FlatOccPlane, ScanGridView};

use super::{
    Mppi3dController, RefSample, MAX_REF_SAMPLES, REF_SAMPLE_STEP_M, REF_WINDOW_M,
};

impl Mppi3dController {
    pub(super) fn extract_local_reference(
        &mut self,
        pos: [f64; 3],
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
    ) -> (f64, f64) {
        let fallback_pts = [pos, goal_xyz];
        let pts: &[[f64; 3]] = if reference_path.len() >= 2 {
            reference_path
        } else {
            &fallback_pts
        };
        let n = pts.len();

        // Compute total path length and find closest segment with forward cursor bias.
        let mut cum_s = 0.0;
        let mut total_len = 0.0;
        for i in 0..(n - 1) {
            total_len += (pts[i + 1][0] - pts[i][0]).hypot(pts[i + 1][1] - pts[i][1]);
        }

        let search_lo = self.path_cursor.saturating_sub(4).min(n - 2);
        let search_hi = (self.path_cursor + 24).min(n - 2);
        let (mut best_seg, mut best_t, mut best_d2) =
            closest_segment(pos, pts, search_lo, search_hi);
        if best_d2 > 1.5 * 1.5 {
            let (g_seg, g_t, g_d2) = closest_segment(pos, pts, 0, n - 2);
            if g_d2 < best_d2 {
                best_seg = g_seg;
                best_t = g_t;
                best_d2 = g_d2;
            }
        }
        let _ = best_d2;
        self.path_cursor = best_seg;

        for i in 0..best_seg {
            cum_s += (pts[i + 1][0] - pts[i][0]).hypot(pts[i + 1][1] - pts[i][1]);
        }
        let seg_len = (pts[best_seg + 1][0] - pts[best_seg][0])
            .hypot(pts[best_seg + 1][1] - pts[best_seg][1]);
        let start_s = cum_s + best_t * seg_len;
        let progress = if total_len > 1e-4 {
            (start_s / total_len).clamp(0.0, 1.0)
        } else {
            0.0
        };

        // Resample local 3D window [start_s, min(total_len, start_s + REF_WINDOW_M)].
        let mut count = 0usize;
        let mut cur_seg = best_seg;
        let mut cur_t = best_t;
        let mut cur_s = start_s;
        let max_s = (start_s + REF_WINDOW_M).min(total_len);

        while count < MAX_REF_SAMPLES {
            let a = pts[cur_seg];
            let b = pts[cur_seg + 1];
            let p = [
                a[0] + cur_t * (b[0] - a[0]),
                a[1] + cur_t * (b[1] - a[1]),
                a[2] + cur_t * (b[2] - a[2]),
            ];
            let sdx = b[0] - a[0];
            let sdy = b[1] - a[1];
            let slen2 = sdx * sdx + sdy * sdy;
            let (tc, ts) = if slen2 > 1e-10 {
                let inv = 1.0 / slen2.sqrt();
                (sdx * inv, sdy * inv)
            } else {
                (1.0, 0.0)
            };
            self.ref_local[count] = RefSample {
                pos: p,
                s: cur_s,
                tan_cos: tc,
                tan_sin: ts,
                slope_sin: 0.0,
                seg_vx: 0.0,
                seg_vy: 0.0,
                seg_inv_l2: 0.0,
                seg_inv_len: 0.0,
                seg_ds: 0.0,
                seg_dz: 0.0,
                seg_dslope: 0.0,
                seg_dtan_cos: 0.0,
                seg_dtan_sin: 0.0,
            };
            count += 1;

            if cur_s >= max_s - 1e-4 || count >= MAX_REF_SAMPLES {
                break;
            }
            let target_next = (cur_s + REF_SAMPLE_STEP_M).min(max_s);
            let mut remain = target_next - cur_s;
            while remain > 1e-6 {
                let s_len = (pts[cur_seg + 1][0] - pts[cur_seg][0])
                    .hypot(pts[cur_seg + 1][1] - pts[cur_seg][1]);
                let left_in_seg = (1.0 - cur_t) * s_len;
                if remain <= left_in_seg || cur_seg + 2 >= n {
                    if s_len > 1e-9 {
                        cur_t = (cur_t + remain / s_len).clamp(0.0, 1.0);
                    } else {
                        cur_t = 1.0;
                    }
                    cur_s = target_next;
                    break;
                }
                remain -= left_in_seg;
                cur_s += left_in_seg;
                cur_seg += 1;
                cur_t = 0.0;
            }
        }

        // Smooth tangents, 3D pitch slopes, and precomputed segment projection terms once per tick.
        let mut is_flat = true;
        if count >= 2 {
            for i in 0..count {
                let p0 = self.ref_local[i.saturating_sub(1)].pos;
                let p1 = self.ref_local[(i + 1).min(count - 1)].pos;
                let dx = p1[0] - p0[0];
                let dy = p1[1] - p0[1];
                let dz = p1[2] - p0[2];
                let dxy = (dx * dx + dy * dy).sqrt();
                if dxy > 1e-4 {
                    let inv_xy = 1.0 / dxy;
                    self.ref_local[i].tan_cos = dx * inv_xy;
                    self.ref_local[i].tan_sin = dy * inv_xy;
                    let ds3 = (dxy * dxy + dz * dz).sqrt();
                    self.ref_local[i].slope_sin = if dz.abs() > 1e-4 {
                        (dz / ds3).clamp(-0.65, 0.65)
                    } else {
                        0.0
                    };
                }
                if (self.ref_local[i].pos[2] - pos[2]).abs() > 1e-3 {
                    is_flat = false;
                }
            }
            for i in 0..(count - 1) {
                let a = self.ref_local[i];
                let b = self.ref_local[i + 1];
                let vx = b.pos[0] - a.pos[0];
                let vy = b.pos[1] - a.pos[1];
                let l2 = vx * vx + vy * vy;
                self.ref_local[i].seg_vx = vx;
                self.ref_local[i].seg_vy = vy;
                self.ref_local[i].seg_inv_l2 = if l2 > 1e-10 { 1.0 / l2 } else { 0.0 };
                self.ref_local[i].seg_inv_len = if l2 > 1e-12 { 1.0 / l2.sqrt() } else { 0.0 };
                self.ref_local[i].seg_ds = b.s - a.s;
                self.ref_local[i].seg_dz = b.pos[2] - a.pos[2];
                self.ref_local[i].seg_dslope = b.slope_sin - a.slope_sin;
                self.ref_local[i].seg_dtan_cos = b.tan_cos - a.tan_cos;
                self.ref_local[i].seg_dtan_sin = b.tan_sin - a.tan_sin;
            }
        } else if count == 1 && (self.ref_local[0].pos[2] - pos[2]).abs() > 1e-3 {
            is_flat = false;
        }

        self.ref_len = count;
        self.ref_is_flat = is_flat;
        self.ref_total_s = if count > 0 {
            self.ref_local[count - 1].s
        } else {
            start_s
        };
        (start_s, progress)
    }

    #[inline]
    pub(super) fn sample_ref_at_s(&self, s_query: f64) -> [f64; 3] {
        if self.ref_len == 0 {
            return [0.0; 3];
        }
        if self.ref_len == 1 || s_query <= self.ref_local[0].s {
            return self.ref_local[0].pos;
        }
        let last = self.ref_len - 1;
        if s_query >= self.ref_local[last].s {
            return self.ref_local[last].pos;
        }
        for i in 0..last {
            let a = self.ref_local[i];
            let b = self.ref_local[i + 1];
            if s_query <= b.s {
                let ds = (b.s - a.s).max(1e-6);
                let frac = ((s_query - a.s) / ds).clamp(0.0, 1.0);
                return [
                    a.pos[0] + frac * (b.pos[0] - a.pos[0]),
                    a.pos[1] + frac * (b.pos[1] - a.pos[1]),
                    a.pos[2] + frac * (b.pos[2] - a.pos[2]),
                ];
            }
        }
        self.ref_local[last].pos
    }

    /// Project `(x, y)` onto `ref_local` starting near `hint_idx` using precomputed segment terms
    /// (zero `hypot`, zero division, zero trig), returning
    /// `(arc_s, cross_sq, signed_cross, tan_cos, tan_sin, z_ref, slope_sin, new_hint_idx)`.
    #[inline(always)]
    pub(super) fn project_local(
        &self,
        x: f64,
        y: f64,
        hint_idx: usize,
    ) -> (f64, f64, f64, f64, f64, f64, f64, usize) {
        if self.ref_len == 0 {
            return (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0);
        }
        if self.ref_len == 1 {
            let p = self.ref_local[0];
            let dx = x - p.pos[0];
            let dy = y - p.pos[1];
            return (p.s, dx * dx + dy * dy, 0.0, p.tan_cos, p.tan_sin, p.pos[2], p.slope_sin, 0);
        }
        let last = self.ref_len - 1;
        let lo = hint_idx.saturating_sub(1).min(last - 1);
        let hi_fast = (hint_idx + 2).min(last - 1);
        let mut best_i = lo;
        let mut best_t = 0.0;
        let mut best_d2 = f64::INFINITY;
        for i in lo..=hi_fast {
            let a = &self.ref_local[i];
            let rx = x - a.pos[0];
            let ry = y - a.pos[1];
            let t = ((rx * a.seg_vx + ry * a.seg_vy) * a.seg_inv_l2).clamp(0.0, 1.0);
            let ex = rx - t * a.seg_vx;
            let ey = ry - t * a.seg_vy;
            let d2 = ex * ex + ey * ey;
            if d2 < best_d2 {
                best_d2 = d2;
                best_i = i;
                best_t = t;
            }
        }
        // Expand search window only when reaching the edge of the narrow 3-segment bracket.
        if best_i == hi_fast && best_t > 0.99 && hi_fast + 1 < last {
            let hi_ext = (hint_idx + 5).min(last - 1);
            for i in (hi_fast + 1)..=hi_ext {
                let a = &self.ref_local[i];
                let rx = x - a.pos[0];
                let ry = y - a.pos[1];
                let t = ((rx * a.seg_vx + ry * a.seg_vy) * a.seg_inv_l2).clamp(0.0, 1.0);
                let ex = rx - t * a.seg_vx;
                let ey = ry - t * a.seg_vy;
                let d2 = ex * ex + ey * ey;
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_i = i;
                    best_t = t;
                }
            }
        }
        let a = &self.ref_local[best_i];
        let s = a.s + best_t * a.seg_ds;
        let z = a.pos[2] + best_t * a.seg_dz;
        let slope_sin = a.slope_sin + best_t * a.seg_dslope;
        let px = a.pos[0] + best_t * a.seg_vx;
        let py = a.pos[1] + best_t * a.seg_vy;
        // Positive signed cross = robot lies to the left of path direction.
        let signed_cross = (a.seg_vx * (y - py) - a.seg_vy * (x - px)) * a.seg_inv_len;
        let tc = a.tan_cos + best_t * a.seg_dtan_cos;
        let ts = a.tan_sin + best_t * a.seg_dtan_sin;
        let t_l2 = tc * tc + ts * ts;
        let (tan_cos, tan_sin) = if t_l2 > 0.999 {
            (tc, ts)
        } else if t_l2 > 1e-12 {
            let inv = 1.0 / t_l2.sqrt();
            (tc * inv, ts * inv)
        } else {
            (a.tan_cos, a.tan_sin)
        };
        (s, best_d2, signed_cross, tan_cos, tan_sin, z, slope_sin, best_i)
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn shape_command(
        &mut self,
        raw: LtNavTwist,
        dt: f64,
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        v_min: f64,
        acc_max: f64,
        w_acc_max: f64,
        execution_frozen: bool,
    ) -> LtNavTwist {
        let mut vx = if execution_frozen {
            0.0
        } else {
            raw.vx.clamp(v_lo, v_max)
        };
        let mut vy = if execution_frozen {
            0.0
        } else {
            raw.vy.clamp(-vy_max, vy_max)
        };
        let mut wz = raw.wz.clamp(-w_max, w_max);

        // Suppress tiny lateral/yaw micro-jitter below physical actuation deadband.
        if vy.abs() < 0.012 {
            vy = 0.0;
        }
        if wz.abs() < 0.015 && self.last_yaw_error_rad.abs() < 0.08 {
            wz = 0.0;
        }

        let brake_max = (2.2 * acc_max).max(2.0);
        let prev = self.last_cmd;
        vx = if execution_frozen {
            0.0
        } else {
            slew_asym(prev.vx, vx, acc_max * dt, brake_max * dt)
        };
        vy = if execution_frozen {
            0.0
        } else {
            slew_asym(prev.vy, vy, acc_max * dt, brake_max * dt)
        };
        wz = slew_asym(prev.wz, wz, w_acc_max * dt, (2.0 * w_acc_max).max(3.5) * dt);

        // Enforce min_speed_mps cleanly so startup acceleration never emits sub-threshold
        // creep that triggers BELOW_MIN_MOTION in evaluate_final_safety.
        // Only suppress translation when explicitly frozen or when the planner itself asked
        // for sub-threshold creep; never block a deliberate turning-launch (`raw_lin >= v_min`).
        let lin = vx.hypot(vy);
        let raw_lin = raw.vx.hypot(raw.vy);
        if lin > 1e-6 && lin < v_min {
            if execution_frozen || raw_lin < v_min {
                vx = 0.0;
                vy = 0.0;
            } else {
                let sc = v_min / lin;
                vx *= sc;
                vy *= sc;
            }
        }

        let cmd = LtNavTwist { vx, vy, wz };
        self.last_cmd = cmd;
        let entry = (cmd, dt);
        if (self.cmd_hist_len as usize) < self.cmd_hist.len() {
            self.cmd_hist[self.cmd_hist_len as usize] = entry;
            self.cmd_hist_len += 1;
        } else {
            self.cmd_hist.copy_within(1.., 0);
            self.cmd_hist[self.cmd_hist.len() - 1] = entry;
        }
        cmd
    }

    /// Probe `ref_local` ahead in exact 3D twin-cylinder occupancy; when a static obstacle blocks
    /// the centerline, scan outward inside corridor walls to locate the nearest 3D-passable lane.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn find_bypass_lane(
        &self,
        pos: [f64; 3],
        start_s: f64,
        z_ref_offset: f64,
        start_cross: f64,
        cyl_off: f64,
        flat_occ_plane: Option<FlatOccPlane<'_>>,
        grid: &ScanGridView<'_>,
    ) -> (bool, f64) {
        if self.ref_total_s <= start_s + 0.35 {
            return (false, 0.0);
        }
        let occ_at = |s_val: f64, lat: f64, hint: &mut usize| -> i32 {
            let base = self.sample_ref_at_s(s_val);
            let (_, _, _, tc, ts, _, _, next_h) = self.project_local(base[0], base[1], *hint);
            *hint = next_h;
            let px = base[0] - lat * ts;
            let py = base[1] + lat * tc;
            if let Some(fp) = flat_occ_plane {
                fp.twin_cylinder_local(
                    (px - pos[0]) as f32,
                    (py - pos[1]) as f32,
                    (cyl_off * tc) as f32,
                    (cyl_off * ts) as f32,
                )
            } else {
                let decay = (1.0 - (s_val - start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                grid.cylinder_occupancy_pitched(
                    [px, py, base[2] + z_ref_offset * decay],
                    ts.atan2(tc),
                    tc,
                    ts,
                    0.0,
                )
            }
        };

        let mut hint = 0usize;
        let mut s_block = None;
        for &ds in &[0.45_f64, 0.85, 1.25, 1.65, 2.05] {
            let s_probe = start_s + ds;
            if s_probe > self.ref_total_s {
                break;
            }
            if occ_at(s_probe, 0.0, &mut hint) != 0 {
                s_block = Some(s_probe);
                break;
            }
        }
        let Some(sb) = s_block else {
            return (false, 0.0);
        };

        let s_back = (sb + 0.45).min(self.ref_total_s);
        let s_approach = (sb - 0.55).max(start_s);
        let max_scan = 1.80_f64;
        let step = 0.12_f64;

        let scan_side = |sign: f64| -> Option<f64> {
            let mut h_app = 0usize;
            let mut h_blk = 0usize;
            let mut h_bck = 0usize;
            let mut gap_lo: Option<f64> = None;
            let mut gap_hi = 0.0_f64;
            let mut d = 0.0_f64;
            while d <= max_scan + 1e-6 {
                let lat = start_cross + sign * d;
                if lat.abs() > 1.85 {
                    break;
                }
                // Stop scanning outward once we hit a corridor wall at the approach section.
                if d > 0.05 && occ_at(s_approach, lat, &mut h_app) != 0 {
                    break;
                }
                let free_blk = occ_at(sb, lat, &mut h_blk) == 0
                    && occ_at(s_back, lat, &mut h_bck) == 0;
                if free_blk {
                    if gap_lo.is_none() {
                        gap_lo = Some(lat);
                    }
                    gap_hi = lat;
                } else if gap_lo.is_some() {
                    break;
                }
                d += step;
            }
            let lo = gap_lo?;
            let width = (gap_hi - lo).abs();
            // Center inside narrow gaps; keep tight 0.22 m obstacle clearance in wide open rooms.
            Some(lo + sign * (0.5 * width).min(0.22))
        };

        let pos_opt = scan_side(1.0);
        let neg_opt = scan_side(-1.0);
        let chosen = match (pos_opt, neg_opt) {
            (Some(p), Some(n)) => {
                let dp = (p - start_cross).abs()
                    - if self.detour_side > 0 { 0.25 } else { 0.0 };
                let dn = (n - start_cross).abs()
                    - if self.detour_side < 0 { 0.25 } else { 0.0 };
                if dp <= dn { p } else { n }
            }
            (Some(p), None) => p,
            (None, Some(n)) => n,
            (None, None) => 0.0,
        };
        (true, chosen)
    }

}

#[inline]
pub(super) fn slew_asym(prev: f64, target: f64, accel_step: f64, brake_step: f64) -> f64 {
    let braking = target.abs() < prev.abs() || (prev.abs() > 1e-6 && target * prev < 0.0);
    let max_step = if braking { brake_step } else { accel_step };
    prev + (target - prev).clamp(-max_step, max_step)
}

#[inline]
pub(super) fn normalize_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

pub(super) fn closest_segment(pos: [f64; 3], pts: &[[f64; 3]], lo: usize, hi: usize) -> (usize, f64, f64) {
    let mut best_seg = lo;
    let mut best_t = 0.0;
    let mut best_d2 = f64::INFINITY;
    for i in lo..=hi {
        let a = pts[i];
        let b = pts[i + 1];
        let vx = b[0] - a[0];
        let vy = b[1] - a[1];
        let vz = b[2] - a[2];
        let l2 = vx * vx + vy * vy + vz * vz;
        let t = if l2 > 1e-10 {
            (((pos[0] - a[0]) * vx + (pos[1] - a[1]) * vy + (pos[2] - a[2]) * vz) / l2)
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dx = pos[0] - (a[0] + t * vx);
        let dy = pos[1] - (a[1] + t * vy);
        let dz = pos[2] - (a[2] + t * vz);
        let d2 = dx * dx + dy * dy + dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            best_seg = i;
            best_t = t;
        }
    }
    (best_seg, best_t, best_d2)
}

