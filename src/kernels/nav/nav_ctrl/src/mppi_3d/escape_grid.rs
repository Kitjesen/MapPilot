//! Deterministic cold-path local escape grid search (`0.0 us` overhead in normal cruise).
//!
//! Only invoked when open-loop MPPI rollouts stall in a tight static local minimum (e.g. narrow
//! S-bends, diagonal doorways, or dead-end pockets). Searches a bounded 5.05 m x 5.05 m
//! robot-centered grid at 0.05 m lattice spacing using fast-certified 3D clearance / oriented
//! footprint checks and clearance-weighted A* (medial-axis centering), shortcuts the grid
//! staircase into smooth collision-free chords, and converts the verified escape polyline into
//! closed-loop MPPI candidate sequences that still pass the controller's exact 3D verifier.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use lingtu_nav_geom::scan_grid::{FlatOccPlane, ScanGridView, SupportQuery};
use lingtu_nav_local::esdf_3d::{EsdfFlatPlane, LocalEsdf3d};

use super::rollout::{rect_corners_blocked_3d, rect_corners_blocked_flat};
use super::{normalize_angle, Mppi3dController, HORIZON_DT_S, HORIZON_STEPS, K_ESCAPE_SEEDS, K_MAX_TOTAL};

const GRID_HALF: isize = 50; // 101 x 101 cells @ 0.05 m = 5.05 m x 5.05 m matching ScanGrid 1:1
const GRID_DIM: usize = (2 * GRID_HALF + 1) as usize;
const GRID_CELLS: usize = GRID_DIM * GRID_DIM;
const CELL_M: f64 = 0.05;
const MAX_POPS: usize = 4800;
const CACHE_TTL_S: f64 = 0.20;
const MAX_LOCAL_RETREAT_M: f64 = 1.50;
const MAX_LOCAL_PATH_M: f64 = 6.20;

#[derive(Clone, Copy)]
struct HeapNode {
    f: f32,
    idx: u16,
}

impl PartialEq for HeapNode {
    fn eq(&self, other: &Self) -> bool {
        self.idx == other.idx
    }
}
impl Eq for HeapNode {}
impl PartialOrd for HeapNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for HeapNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f.total_cmp(&self.f).then_with(|| self.idx.cmp(&other.idx))
    }
}

/// Pre-allocated scratch buffers for cold-path deterministic escape A* (zero steady-state allocs).
pub(super) struct EscapeGridScratch {
    g_score: Vec<f32>,
    parent: Vec<u16>,
    // 0 = unknown, 1 = free, 2 = blocked
    cell_state: Vec<u8>,
    cell_clr: Vec<f32>,
    stamp: Vec<u32>,
    cur_stamp: u32,
    pub(super) searches: u64,
    heap: BinaryHeap<HeapNode>,
    cached_path: Vec<[f64; 2]>,
    cached_at_s: f64,
    cached_origin: [f64; 3],
    cached_revision: u64,
    pub(super) resuming: bool,
}

impl EscapeGridScratch {
    pub(super) fn new() -> Self {
        Self {
            g_score: vec![f32::INFINITY; GRID_CELLS],
            parent: vec![u16::MAX; GRID_CELLS],
            cell_state: vec![0u8; GRID_CELLS],
            cell_clr: vec![0.0_f32; GRID_CELLS],
            stamp: vec![0u32; GRID_CELLS],
            cur_stamp: 0,
            searches: 0,
            heap: BinaryHeap::with_capacity(512),
            cached_path: Vec::with_capacity(64),
            cached_at_s: -10.0,
            cached_origin: [0.0; 3],
            cached_revision: 0,
            resuming: false,
        }
    }

    pub(super) fn clear(&mut self) {
        self.cached_path.clear();
        self.resuming = false;
        self.cached_at_s = -10.0;
    }

    #[inline]
    pub(super) fn is_recently_active(&self, now_s: f64) -> bool {
        self.cached_path.len() >= 2
            && now_s.is_finite()
            && (now_s - self.cached_at_s) >= 0.0
            && (now_s - self.cached_at_s) < 0.45
    }

    #[inline]
    fn begin_search(&mut self) {
        self.cur_stamp = self.cur_stamp.wrapping_add(1);
        if self.cur_stamp == 0 {
            self.stamp.fill(0);
            self.cur_stamp = 1;
        }
        self.heap.clear();
    }

    #[inline]
    fn ensure_cell(&mut self, idx: usize) {
        if self.stamp[idx] != self.cur_stamp {
            self.stamp[idx] = self.cur_stamp;
            self.g_score[idx] = f32::INFINITY;
            self.parent[idx] = u16::MAX;
            self.cell_state[idx] = 0;
            self.cell_clr[idx] = 0.0;
        }
    }
}

#[inline]
fn cell_idx(gx: isize, gy: isize) -> Option<usize> {
    let ix = gx + GRID_HALF;
    let iy = gy + GRID_HALF;
    if ix < 0 || iy < 0 || ix >= GRID_DIM as isize || iy >= GRID_DIM as isize {
        None
    } else {
        Some((iy as usize) * GRID_DIM + (ix as usize))
    }
}

#[inline]
fn world_to_cell(origin: [f64; 2], wx: f64, wy: f64) -> Option<(isize, isize)> {
    let gx = ((wx - origin[0]) / CELL_M).round() as isize;
    let gy = ((wy - origin[1]) / CELL_M).round() as isize;
    cell_idx(gx, gy).map(|_| (gx, gy))
}

impl Mppi3dController {
    /// Cold-path deterministic local A* escape guide.
    /// Returns `(new_end_idx, has_escape_path, esc_progress_m)` after appending up to 8 closed-loop
    /// tracking candidates along the exact collision-free local escape polyline, with each
    /// candidate's verified arc-length progress along the escape polyline.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn append_local_escape_seeds(
        &mut self,
        start_idx: usize,
        pos: [f64; 3],
        yaw: f64,
        start_s: f64,
        start_tan_cos: f64,
        start_tan_sin: f64,
        cyl_rad: f64,
        cyl_off: f64,
        rect_corner_guard: Option<(f64, f64, f64, f64)>,
        esdf_exact_rect: bool,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        now_s: f64,
        stationary: bool,
        flat_plane: Option<EsdfFlatPlane<'_>>,
        flat_occ_plane: Option<FlatOccPlane<'_>>,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
    ) -> (usize, bool, [f64; K_ESCAPE_SEEDS]) {
        let mut esc_prog = [0.0_f64; K_ESCAPE_SEEDS];
        if start_idx >= K_MAX_TOTAL || self.ref_len == 0 {
            return (start_idx, false, esc_prog);
        }

        // A changed scene or a move beyond half a cell needs fresh clearance
        // checks before a previous guide can be offered to the rollout verifier.
        let min_cache_clr = if let Some((_, hw, rmin, _)) = rect_corner_guard {
            (hw + rmin - 0.005).max(0.05)
        } else {
            (cyl_rad - 0.04).max(0.10)
        };
        let scratch = &self.escape_scratch;
        let age = now_s - scratch.cached_at_s;
        let nearby = (pos[0] - scratch.cached_origin[0]).hypot(pos[1] - scratch.cached_origin[1]);
        // One sub-cell solve per obstacle snapshot, including unreachable goals.
        // A seed only proposes controls. MPPI verifies the rollout at the live pose.
        let same_search = stationary && esdf.valid()
            && scratch.cached_revision == esdf.revision()
            && nearby < 0.5 * CELL_M
            && (pos[2] - scratch.cached_origin[2]).abs() < 0.5 * CELL_M;
        let fresh = (0.0..CACHE_TTL_S).contains(&age);
        let reuse_guide = fresh
            && !scratch.cached_path.is_empty()
            && nearby < 0.40
            && scratch.cached_path.iter().skip(1).all(|&[px, py]| {
                if let Some(fp) = flat_plane {
                    let (rx, ry) = ((px - pos[0]) as f32, (py - pos[1]) as f32);
                    if fp.inside_safe_xy(rx, ry, (min_cache_clr + 0.05) as f32) {
                        return (fp.distance_local(rx, ry) as f64) >= min_cache_clr;
                    }
                } else if esdf.inside_safe_xy([px, py, pos[2]], min_cache_clr + 0.05) {
                    return (esdf.distance_m([px, py, pos[2]]) as f64) >= min_cache_clr;
                }
                grid.cylinder_occupancy([px, py, pos[2]], yaw) == 0
            });

        if !(reuse_guide || fresh && same_search) {
            self.solve_local_escape_astar(
                pos, yaw, start_s, start_tan_cos, start_tan_sin, cyl_rad, cyl_off,
                rect_corner_guard, esdf_exact_rect, now_s, flat_plane, flat_occ_plane, grid, esdf,
            );
        }

        if self.escape_scratch.cached_path.len() < 2 {
            if start_idx < K_MAX_TOTAL && self.ref_len >= 2 {
                let tgt = self.sample_ref_at_s((start_s + 0.90).min(self.ref_total_s));
                let fallback = [[pos[0], pos[1]], [tgt[0], tgt[1]]];
                let (seq, prog) = track_escape_polyline(
                    &fallback, pos, yaw, (0.32 * v_max).max(0.18).min(v_max), vy_max, w_max,
                    0.28, true, 0.12, false, HORIZON_STEPS,
                );
                self.candidates[start_idx] = seq;
                esc_prog[0] = prog;
                return (start_idx + 1, false, esc_prog);
            }
            return (start_idx, false, esc_prog);
        }

        // Convert the verified smooth escape polyline into up to 8 tracking candidates, including
        // tangent-aligned holonomic strafe-threaders, tight-angle doorway aligners (`ang_tol=0.045`),
        // and short-horizon safe-braking entries (`active_steps = 4..10`) so downstream S-bend
        // pure-pursuit drift cannot invalidate a stopping-safe entry move.
        let mut idx = start_idx;
        let cached = &self.escape_scratch.cached_path;
        // (v_frac, lookahead_m, turn_first, ang_tol, align_tangent, allow_vy, active_steps)
        // Holonomic robots keep 2 pure diff-drive (`allow_vy = false`) precision doorway threaders
        // so longitudinal narrow-gap alignment is always a strict superset of `vy = 0`.
        let specs: &[(f64, f64, bool, f64, bool, bool, usize)] = if vy_max > 0.05 {
            &[
                (0.56, 0.36, false, 0.12, false, true, HORIZON_STEPS),
                (0.34, 0.24, false, 0.12, true, true, HORIZON_STEPS),
                (0.24, 0.20, false, 0.08, true, true, 10),
                (0.46, 0.30, true, 0.10, false, true, HORIZON_STEPS),
                (0.28, 0.24, true, 0.045, true, true, 10),
                (0.18, 0.16, false, 0.06, true, true, 6),
                (0.32, 0.28, false, 0.10, true, false, HORIZON_STEPS),
                (0.24, 0.22, true, 0.045, true, false, 10),
            ]
        } else {
            &[
                (0.52, 0.38, false, 0.12, false, false, HORIZON_STEPS),
                (0.32, 0.28, false, 0.10, true, false, HORIZON_STEPS),
                (0.44, 0.34, true, 0.10, false, false, HORIZON_STEPS),
                (0.30, 0.26, true, 0.045, true, false, 10),
                (0.24, 0.22, false, 0.08, true, false, 8),
                (0.22, 0.20, true, 0.045, false, false, 7),
                (0.16, 0.18, true, 0.045, true, false, 6),
                (0.16, 0.14, true, 0.045, true, false, 4),
            ]
        };
        for &(v_frac, la, turn_first, ang_tol, align_tangent, allow_vy, active_steps) in specs {
            if idx >= K_MAX_TOTAL || (idx - start_idx) >= K_ESCAPE_SEEDS {
                break;
            }
            let (seq, prog) = track_escape_polyline(
                cached,
                pos,
                yaw,
                (v_frac * v_max).max(0.16).min(v_max),
                if allow_vy { vy_max } else { 0.0 },
                w_max,
                la,
                turn_first,
                ang_tol,
                align_tangent,
                active_steps,
            );
            self.candidates[idx] = seq;
            esc_prog[idx - start_idx] = prog;
            idx += 1;
        }
        (idx, true, esc_prog)
    }

    #[allow(clippy::too_many_arguments)]
    fn solve_local_escape_astar(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        start_s: f64,
        start_tan_cos: f64,
        start_tan_sin: f64,
        cyl_rad: f64,
        cyl_off: f64,
        rect_corner_guard: Option<(f64, f64, f64, f64)>,
        esdf_exact_rect: bool,
        now_s: f64,
        flat_plane: Option<EsdfFlatPlane<'_>>,
        flat_occ_plane: Option<FlatOccPlane<'_>>,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
    ) {
        self.escape_scratch.searches += 1;
        self.escape_scratch.cached_path.clear();
        self.escape_scratch.cached_at_s = now_s;
        self.escape_scratch.cached_origin = pos;
        self.escape_scratch.cached_revision = esdf.revision();
        let origin = [pos[0], pos[1]];
        let z0 = pos[2];

        // 8 symmetric headings (22.5 deg resolution = 16-bin SE(2) yaw coverage).
        let yaws: &[(f64, f64, f64)] = if cyl_off <= 0.06 && rect_corner_guard.is_none() {
            &[(yaw, yaw.cos(), yaw.sin())]
        } else {
            const C22: f64 = 0.923_879_532_511_286_7;
            const S22: f64 = 0.382_683_432_365_089_8;
            const C45: f64 = std::f64::consts::FRAC_1_SQRT_2;
            &[
                (0.0, 1.0, 0.0),
                (std::f64::consts::FRAC_PI_8, C22, S22),
                (std::f64::consts::FRAC_PI_4, C45, C45),
                (3.0 * std::f64::consts::FRAC_PI_8, S22, C22),
                (std::f64::consts::FRAC_PI_2, 0.0, 1.0),
                (-3.0 * std::f64::consts::FRAC_PI_8, S22, -C22),
                (-std::f64::consts::FRAC_PI_4, C45, -C45),
                (-std::f64::consts::FRAC_PI_8, C22, -S22),
            ]
        };

        let rect_params = rect_corner_guard.map(|(hl, hw, rmin, rshell)| {
            let circum_r = (hl.hypot(hw) + rmin + 0.01) as f32;
            let in_r = (hw + rmin) as f32;
            let xy_pad = (hl.hypot(hw) + rmin + 0.06) as f32;
            (hl, hw, rmin as f32, rshell as f32, circum_r, in_r, xy_pad)
        });
        let cyl_rad_f = cyl_rad as f32;
        let cyl_cert_f = (cyl_rad + cyl_off + 0.08) as f32;

        let has_layers = grid.has_surface_layers() && grid.grid.body_profile().is_some();
        let ref_slice = &self.ref_local[..self.ref_len];
        let layer_reject_r = grid
            .grid
            .body_profile()
            .map_or(cyl_rad_f, |bp| bp.lower_half_width_m.min(bp.upper_half_width_m) as f32)
            - 0.04;
        let layer_cert_r = grid
            .grid
            .body_profile()
            .map_or(cyl_cert_f, |bp| {
                bp.lower_half_length_m
                    .max(bp.upper_half_length_m)
                    .hypot(bp.lower_half_width_m.max(bp.upper_half_width_m)) as f32
                    + 0.08
            });
        let check_free = |wx: f64, wy: f64| -> (bool, f32) {
            let rx = (wx - origin[0]) as f32;
            let ry = (wy - origin[1]) as f32;

            if has_layers {
                // Find nearest reference sample Z and slope (stride 2 is exact within 10 cm).
                let mut z_probe = z0;
                let mut slope_sin = 0.0_f64;
                if !self.ref_is_flat && !ref_slice.is_empty() {
                    let mut best_d2 = f64::INFINITY;
                    let mut idx = 0usize;
                    while idx < ref_slice.len() {
                        let rs = &ref_slice[idx];
                        let d2 = (wx - rs.pos[0]).powi(2) + (wy - rs.pos[1]).powi(2);
                        if d2 < best_d2 {
                            best_d2 = d2;
                            if rs.pos[2].is_finite() {
                                z_probe = rs.pos[2];
                            }
                            slope_sin = rs.slope_sin;
                        }
                        idx += 2;
                    }
                }
                let esdf_d = if let Some(fp) = flat_plane {
                    fp.distance_local(rx, ry)
                } else if esdf.valid() {
                    esdf.distance_m([wx, wy, z_probe])
                } else {
                    layer_cert_r + 0.1
                };
                // 1-lookup fast-reject deep inside walls/boxes (avoids 8x full_body_occupancy_3d).
                if esdf.valid() && esdf_d < layer_reject_r {
                    return (false, 0.0);
                }
                let ref_pitch = slope_sin.clamp(-0.78, 0.78).asin();
                let far_from_obs = esdf.valid() && esdf_d >= layer_cert_r;
                let mut best_clr = -1.0_f32;
                let mut any_free = false;
                for &(ang, _c, _s) in yaws {
                    let ok = match grid.query_4wheel_support_pitched([wx, wy], ang, z_probe, ref_pitch) {
                        SupportQuery::Supported(sp) => {
                            far_from_obs
                                || grid.full_body_occupancy_3d([wx, wy, sp.base_z], ang, sp.pitch, sp.roll) == 0
                        }
                        SupportQuery::Unobserved => {
                            let climbing_now = self.ref_len > 0 && self.ref_local[0].slope_sin >= 0.14;
                            let max_unobs_r = if slope_sin >= 0.14 || climbing_now { 1.60 } else { 0.45 };
                            (wx - origin[0]).hypot(wy - origin[1]) <= max_unobs_r
                                && (far_from_obs
                                    || grid.full_body_occupancy_3d([wx, wy, z_probe], ang, ref_pitch, 0.0) == 0)
                        }
                        SupportQuery::Blocked => false,
                    };
                    if ok {
                        let d = if far_from_obs || !esdf.valid() {
                            esdf_d
                        } else {
                            esdf.twin_cylinder_distance_m([wx, wy, z_probe], ang, cyl_off)
                        };
                        any_free = true;
                        best_clr = best_clr.max((d - cyl_rad_f).max(0.0));
                        if far_from_obs || (cyl_off <= 0.06 && rect_corner_guard.is_none()) {
                            break;
                        }
                    }
                }
                return (any_free, best_clr.max(0.0));
            }

            // 1-lookup fast-certify / fast-reject on center ESDF (avoids 8x12=96 lookups on ~90% of cells).
            if let Some(fp) = flat_plane {
                if let Some((hl, hw, rmin_f, rshell_f, circum_r, in_r, xy_pad)) = rect_params {
                    if esdf_exact_rect && fp.inside_safe_xy(rx, ry, xy_pad) {
                        let d_c = fp.distance_local(rx, ry);
                        if d_c < in_r {
                            return (false, 0.0);
                        }
                        if d_c >= circum_r {
                            return (true, (d_c - cyl_rad_f).max(0.0));
                        }
                        let mut best_clr = -1.0_f32;
                        let mut any_free = false;
                        for &(_ang, c, s) in yaws {
                            let ox = (cyl_off * c) as f32;
                            let oy = (cyl_off * s) as f32;
                            let d = fp.twin_cylinder_local(rx, ry, ox, oy);
                            if d < in_r {
                                continue;
                            }
                            if d <= rshell_f
                                && rect_corners_blocked_flat(fp, rx, ry, c, s, hl, hw, rmin_f, d)
                            {
                                continue;
                            }
                            any_free = true;
                            let clr = (d - cyl_rad_f).max(0.0);
                            if clr > best_clr {
                                best_clr = clr;
                            }
                        }
                        return (any_free, best_clr.max(0.0));
                    }
                } else if fp.inside_safe_xy(rx, ry, cyl_cert_f) {
                    let d_c = fp.distance_local(rx, ry);
                    if d_c >= cyl_cert_f {
                        return (true, (d_c - cyl_rad_f).max(0.0));
                    }
                }
            }

            let mut best_clr = -1.0_f32;
            let mut any_free = false;
            for &(ang, c, s) in yaws {
                let ox = (cyl_off * c) as f32;
                let oy = (cyl_off * s) as f32;
                let occ = if let Some(focc) = flat_occ_plane {
                    focc.twin_cylinder_local(rx, ry, ox, oy)
                } else {
                    grid.cylinder_occupancy([wx, wy, z0], ang)
                };
                if occ == 0 {
                    let d = if let Some(fp) = flat_plane {
                        fp.twin_cylinder_local(rx, ry, ox, oy)
                    } else if esdf.valid() {
                        esdf.twin_cylinder_distance_m([wx, wy, z0], ang, cyl_off)
                    } else {
                        cyl_rad_f + 0.30
                    };
                    if let Some((hl, hw, rmin_f, rshell_f, _, _, _)) = rect_params {
                        if esdf.valid() && d <= rshell_f {
                            let blocked = if let Some(fp) = flat_plane {
                                rect_corners_blocked_flat(fp, rx, ry, c, s, hl, hw, rmin_f, d)
                            } else {
                                rect_corners_blocked_3d(esdf, [wx, wy, z0], c, s, 0.0, hl, hw, rmin_f)
                            };
                            if blocked {
                                continue;
                            }
                        }
                    }
                    any_free = true;
                    let clr = (d - cyl_rad_f).max(0.0);
                    if clr > best_clr {
                        best_clr = clr;
                    }
                    if cyl_off <= 0.06 && rect_corner_guard.is_none() {
                        break;
                    }
                }
            }
            (any_free, best_clr.max(0.0))
        };

        // Pick furthest collision-free goal along `ref_local` inside the 5.28 m local window.
        let mut goal_cell: Option<(isize, isize)> = None;
        for i in (0..self.ref_len).rev() {
            let rp = self.ref_local[i];
            if rp.s < start_s + 0.25 {
                break;
            }
            let Some((gx, gy)) = world_to_cell(origin, rp.pos[0], rp.pos[1]) else {
                continue;
            };
            if gx.abs().max(gy.abs()) < 4 {
                continue;
            }
            let wx = origin[0] + (gx as f64) * CELL_M;
            let wy = origin[1] + (gy as f64) * CELL_M;
            if check_free(wx, wy).0 {
                goal_cell = Some((gx, gy));
                break;
            }
        }
        let Some((goal_gx, goal_gy)) = goal_cell else {
            return;
        };
        let goal_idx = cell_idx(goal_gx, goal_gy).unwrap();
        let start_idx = cell_idx(0, 0).unwrap();

        let scratch = &mut self.escape_scratch;
        scratch.begin_search();
        scratch.ensure_cell(start_idx);
        scratch.cell_state[start_idx] = 1;
        scratch.g_score[start_idx] = 0.0;
        let h0 = ((goal_gx as f32).hypot(goal_gy as f32)) * (CELL_M as f32);
        scratch.heap.push(HeapNode {
            f: h0,
            idx: start_idx as u16,
        });

        const DIRS: [(isize, isize, f32); 8] = [
            (1, 0, CELL_M as f32),
            (-1, 0, CELL_M as f32),
            (0, 1, CELL_M as f32),
            (0, -1, CELL_M as f32),
            (1, 1, (CELL_M * std::f64::consts::SQRT_2) as f32),
            (1, -1, (CELL_M * std::f64::consts::SQRT_2) as f32),
            (-1, 1, (CELL_M * std::f64::consts::SQRT_2) as f32),
            (-1, -1, (CELL_M * std::f64::consts::SQRT_2) as f32),
        ];

        let mut pops = 0usize;
        let mut found_idx: Option<usize> = None;
        while let Some(HeapNode { f, idx }) = scratch.heap.pop() {
            let u = idx as usize;
            let gu = scratch.g_score[u];
            let ux = (u % GRID_DIM) as isize - GRID_HALF;
            let uy = (u / GRID_DIM) as isize - GRID_HALF;
            if u == goal_idx || ((goal_gx - ux).abs() <= 1 && (goal_gy - uy).abs() <= 1) {
                found_idx = Some(u);
                break;
            }
            let hu = ((goal_gx - ux) as f32).hypot((goal_gy - uy) as f32) * (CELL_M as f32);
            if f > gu + hu + 1e-4 {
                continue;
            }
            pops += 1;
            if pops >= MAX_POPS {
                break;
            }

            for &(dx, dy, step_len) in &DIRS {
                let nx = ux + dx;
                let ny = uy + dy;
                // Keep escape search strictly local: never synthesize a deep backward hallway
                // U-turn around a sealed corridor (those belong to global replanning via Blocked).
                let along_ref = ((nx as f64) * start_tan_cos + (ny as f64) * start_tan_sin) * CELL_M;
                if along_ref < -MAX_LOCAL_RETREAT_M {
                    continue;
                }
                let Some(v) = cell_idx(nx, ny) else {
                    continue;
                };
                scratch.ensure_cell(v);
                if scratch.cell_state[v] == 0 {
                    let wx = origin[0] + (nx as f64) * CELL_M;
                    let wy = origin[1] + (ny as f64) * CELL_M;
                    let (free, clr) = check_free(wx, wy);
                    scratch.cell_state[v] = if free { 1 } else { 2 };
                    scratch.cell_clr[v] = clr;
                }
                if scratch.cell_state[v] != 1 {
                    continue;
                }
                // Clearance-weighted edge cost centers escape route along narrow gap medial axis.
                let clr = scratch.cell_clr[v];
                let clr_mult = if clr < 0.30 {
                    let pen = (0.30 - clr) * (1.0 / 0.30);
                    1.0 + 3.2 * pen * pen
                } else {
                    1.0
                };
                let ng = gu + step_len * clr_mult;
                if ng < scratch.g_score[v] {
                    scratch.g_score[v] = ng;
                    scratch.parent[v] = idx;
                    let hv =
                        ((goal_gx - nx) as f32).hypot((goal_gy - ny) as f32) * (CELL_M as f32);
                    scratch.heap.push(HeapNode {
                        f: ng + hv,
                        idx: v as u16,
                    });
                }
            }
        }

        let Some(end_idx) = found_idx else {
            return;
        };

        // Reconstruct world-frame escape polyline + per-vertex clearance from start -> goal cell.
        let mut raw = Vec::with_capacity(64);
        let mut raw_clr = Vec::with_capacity(64);
        let mut cur = end_idx;
        while cur != start_idx && raw.len() < 220 {
            let cx = (cur % GRID_DIM) as isize - GRID_HALF;
            let cy = (cur / GRID_DIM) as isize - GRID_HALF;
            raw.push([origin[0] + (cx as f64) * CELL_M, origin[1] + (cy as f64) * CELL_M]);
            raw_clr.push(scratch.cell_clr[cur]);
            let p = scratch.parent[cur];
            if p == u16::MAX {
                return;
            }
            cur = p as usize;
        }
        raw.push(origin);
        raw_clr.push(scratch.cell_clr[start_idx]);
        raw.reverse();
        raw_clr.reverse();
        let raw_len_m: f64 = raw
            .windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
            .sum();
        if raw_len_m > MAX_LOCAL_PATH_M {
            return;
        }

        // Greedy clearance-preserving line-of-sight chord shortcutting (eliminates 0/45 deg
        // A* grid staircase chatter for diff-drive tracking without cutting close to corners).
        let mut anchors = Vec::with_capacity(16);
        let mut i = 0usize;
        anchors.push(raw[0]);
        while i + 1 < raw.len() {
            let mut best_j = i + 1;
            let max_j = (i + 24).min(raw.len() - 1);
            for j in ((i + 2)..=max_j).rev() {
                let min_raw_clr = raw_clr[i..=j]
                    .iter()
                    .copied()
                    .fold(f32::INFINITY, f32::min);
                let base_clr = min_raw_clr.min(0.20);
                // Keep shortcut chords strictly on the medial axis through narrow gaps (never shave
                // 2 cm off a 1 cm-margin doorway).
                let clr_floor = (base_clr * 0.85).max(base_clr - 0.005).max(0.0);
                let a = raw[i];
                let b = raw[j];
                let seg_len = (b[0] - a[0]).hypot(b[1] - a[1]);
                let steps = ((seg_len / 0.045).ceil() as usize).max(2);
                let mut ok = true;
                for s in 1..steps {
                    let t = (s as f64) / (steps as f64);
                    let (free, clr) = check_free(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]));
                    if !free || clr < clr_floor {
                        ok = false;
                        break;
                    }
                }
                if ok {
                    best_j = j;
                    break;
                }
            }
            anchors.push(raw[best_j]);
            i = best_j;
        }

        // Densify shortcutted chords to 0.08 m so pure-pursuit lookahead stays smooth.
        let mut smooth = Vec::with_capacity(64);
        smooth.push(anchors[0]);
        for seg in anchors.windows(2) {
            let a = seg[0];
            let b = seg[1];
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            let steps = ((len / 0.08).ceil() as usize).max(1);
            for s in 1..=steps {
                let t = (s as f64) / (steps as f64);
                smooth.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
            }
        }

        scratch.cached_path = smooth;
    }
}

/// Convert a verified smooth 2D escape polyline into an 18-step closed-loop control sequence.
/// When `active_steps < HORIZON_STEPS`, brakes cleanly to `[0, 0, 0]` after `active_steps` so
/// tight S-bend entries remain stopping-safe without downstream pure-pursuit drift.
#[allow(clippy::too_many_arguments)]
fn track_escape_polyline(
    path: &[[f64; 2]],
    pos: [f64; 3],
    yaw0: f64,
    v_cap: f64,
    vy_max: f64,
    w_max: f64,
    la: f64,
    turn_first: bool,
    ang_tol: f64,
    align_tangent: bool,
    active_steps: usize,
) -> ([[f64; 3]; HORIZON_STEPS], f64) {
    let mut seq = [[0.0; 3]; HORIZON_STEPS];
    let mut sx = pos[0];
    let mut sy = pos[1];
    let mut syaw = yaw0;

    let nearest_idx = |x: f64, y: f64| -> usize {
        let (mut best_i, mut best_d2) = (0usize, f64::INFINITY);
        for (i, p) in path.iter().enumerate() {
            let d2 = (p[0] - x) * (p[0] - x) + (p[1] - y) * (p[1] - y);
            if d2 < best_d2 {
                (best_d2, best_i) = (d2, i);
            }
        }
        best_i
    };
    let arc_at = |x: f64, y: f64| -> f64 {
        path[..=nearest_idx(x, y)]
            .windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
            .sum()
    };
    let start_arc = arc_at(sx, sy);

    for (step_idx, step_u) in seq.iter_mut().enumerate() {
        if step_idx >= active_steps {
            *step_u = [0.0, 0.0, 0.0];
            continue;
        }
        let best_i = nearest_idx(sx, sy);
        let mut ti = best_i;
        let mut acc = 0.0;
        while ti + 1 < path.len() && acc < la {
            acc += (path[ti + 1][0] - path[ti][0]).hypot(path[ti + 1][1] - path[ti][1]);
            ti += 1;
        }
        let tgt = path[ti];
        let dx = tgt[0] - sx;
        let dy = tgt[1] - sy;
        let dist = dx.hypot(dy);
        if dist < 0.04 {
            *step_u = [0.0, 0.0, 0.0];
            continue;
        }
        let chord_yaw = dy.atan2(dx);
        let tan_yaw = if align_tangent && path.len() >= 2 {
            let t0 = ti.saturating_sub(1);
            let t1 = (ti + 2).min(path.len() - 1);
            let tdx = path[t1][0] - path[t0][0];
            let tdy = path[t1][1] - path[t0][1];
            if tdx.hypot(tdy) > 0.04 {
                tdy.atan2(tdx)
            } else {
                chord_yaw
            }
        } else {
            chord_yaw
        };
        let ang_err = normalize_angle(chord_yaw - syaw);
        let tan_err = normalize_angle(tan_yaw - syaw);
        let (sy_s, cy_c) = syaw.sin_cos();
        let bx = dx * cy_c + dy * sy_s;
        let by = -dx * sy_s + dy * cy_c;

        let (vx, vy, wz) = if align_tangent && vy_max > 0.05 {
            // Tangent-aligned holonomic threader: keep rectangular chassis parallel to the gap
            // tangent (zero broadside corner sweep) while translating onto the medial axis.
            let wz = (2.4 * tan_err).clamp(-w_max, w_max);
            if turn_first && tan_err.abs() > ang_tol {
                let lat_scale = if tan_err.abs() < 0.25 { 1.4 } else { 0.0 };
                (0.0, (by * lat_scale).clamp(-vy_max, vy_max), wz)
            } else {
                let scale = (v_cap / dist).min(2.4);
                let align_f = (1.0 - 0.6 * (tan_err.abs() / 0.5).min(1.0)).max(0.2);
                let vx = (bx * scale * align_f).clamp(0.0, v_cap);
                let vy = (by * scale * 1.15).clamp(-vy_max, vy_max);
                (vx, vy, wz)
            }
        } else if turn_first && ang_err.abs() > ang_tol {
            (0.0, 0.0, (2.4 * ang_err).clamp(-w_max, w_max))
        } else if vy_max > 0.05 {
            let scale = (v_cap / dist).min(2.3);
            let vx = (bx * scale).clamp(0.0, v_cap);
            let vy = (by * scale).clamp(-vy_max, vy_max);
            let wz = (2.0 * ang_err).clamp(-w_max, w_max);
            (vx, vy, wz)
        } else {
            // Stanley-blended steering when `align_tangent` is set: suppresses diagonal corner
            // intrusion when entering tight gaps with a rectangular diff-drive chassis.
            let steer_err = if align_tangent {
                let p_near = path[best_i];
                let (ts, tc) = tan_yaw.sin_cos();
                let cross = -(sx - p_near[0]) * ts + (sy - p_near[1]) * tc;
                normalize_angle(tan_err - (2.4 * cross).atan2(v_cap + 0.14))
            } else {
                ang_err
            };
            let wz = (2.4 * steer_err).clamp(-w_max, w_max);
            let cos_scale = steer_err.cos().max(0.0);
            let vx = if steer_err.abs() > 0.95 {
                0.0
            } else {
                (v_cap * cos_scale * (1.0 - 0.35 * (wz.abs() / w_max.max(0.2)))).clamp(0.0, v_cap)
            };
            (vx, 0.0, wz)
        };
        *step_u = [vx, vy, wz];
        syaw = normalize_angle(syaw + wz * HORIZON_DT_S);
        let (ns, nc) = syaw.sin_cos();
        sx += (vx * nc - vy * ns) * HORIZON_DT_S;
        sy += (vx * ns + vy * nc) * HORIZON_DT_S;
    }
    let prog = (arc_at(sx, sy) - start_arc).max(0.0);
    (seq, prog)
}
