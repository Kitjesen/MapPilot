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
use std::time::Instant;

use lingtu_nav_geom::scan_grid::{FlatOccPlane, ScanGridView, SupportQueryFast};
use lingtu_nav_local::esdf_3d::{EsdfFlatPlane, LocalEsdf3d};

use super::rollout::{rect_corners_blocked_3d, rect_corners_blocked_flat};
use super::{
    normalize_angle, ActuatorModel, Mppi3dController, HORIZON_DT_S, HORIZON_STEPS,
    K_ESCAPE_SEEDS, K_MAX_TOTAL,
};

const GRID_HALF: isize = 50; // 101 x 101 cells @ 0.05 m = 5.05 m x 5.05 m matching ScanGrid 1:1
const GRID_DIM: usize = (2 * GRID_HALF + 1) as usize;
const GRID_CELLS: usize = GRID_DIM * GRID_DIM;
const CELL_M: f64 = 0.05;
const MAX_POPS_FLAT: usize = 4800;
const MAX_POPS_3D: usize = 4800;
// Enforce hard 8.0 ms wall-time deadline in release (cold-path only when open-loop MPPI stalls);
// in unoptimized debug builds rely on deterministic MAX_POPS_* expansion caps so detour tests stay exact.
const MAX_SEARCH_US: u128 = if cfg!(debug_assertions) { u128::MAX } else { 8_000 };
const CACHE_PATH_TTL_S: f64 = 0.35;
const CACHE_EMPTY_TTL_S: f64 = 0.22;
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
    // 0 = unknown, 1 = free observed, 2 = blocked, 3 = free unseen/soft-step (5x DimOS cost)
    cell_state: Vec<u8>,
    cell_clr: Vec<f32>,
    stamp: Vec<u32>,
    cur_stamp: u32,
    pub(super) searches: u64,
    heap: BinaryHeap<HeapNode>,
    cached_path: Vec<[f64; 2]>,
    cached_z_pitch: Vec<[f64; 2]>,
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
            cached_z_pitch: Vec::with_capacity(64),
            cached_at_s: -10.0,
            cached_origin: [0.0; 3],
            cached_revision: 0,
            resuming: false,
        }
    }

    pub(super) fn clear(&mut self) {
        self.cached_path.clear();
        self.cached_z_pitch.clear();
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
        step_z_bias: f64,
        rect_corner_guard: Option<(f64, f64, f64, f64)>,
        esdf_exact_rect: bool,
        on_slope: bool,
        actuator: ActuatorModel,
        init_exec_u: [f64; 3],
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

        let min_cache_clr = if let Some((_, hw, rmin, _)) = rect_corner_guard {
            (hw + rmin - 0.005).max(0.05)
        } else {
            (cyl_rad - 0.04).max(0.10)
        };
        let scratch = &self.escape_scratch;
        let age = now_s - scratch.cached_at_s;
        let nearby = (pos[0] - scratch.cached_origin[0]).hypot(pos[1] - scratch.cached_origin[1]);
        // Reuse valid paths across consecutive ticks, while caching an empty failure only when
        // stationary on the exact same map revision so a moving/turning robot never false-latches dead_end.
        let same_search = stationary
            && esdf.valid()
            && scratch.cached_revision == esdf.revision()
            && nearby < 0.05
            && (pos[2] - scratch.cached_origin[2]).abs() < 0.05;
        let fresh_empty = (0.0..CACHE_EMPTY_TTL_S).contains(&age);
        let fresh_path = (0.0..CACHE_PATH_TTL_S).contains(&age);
        let same_rev = !esdf.valid() || scratch.cached_revision == esdf.revision();
        let has_layers_cache = grid.has_surface_layers() && grid.grid.body_profile().is_some();
        let flat_cache = self.ref_is_flat && !on_slope;
        let max_z_drift = if flat_cache { 0.15 } else { 0.35 };
        let reuse_guide = fresh_path
            && scratch.cached_path.len() >= 2
            && scratch.cached_z_pitch.len() == scratch.cached_path.len()
            && nearby < 0.40
            && (pos[2] - scratch.cached_origin[2]).abs() < max_z_drift
            && scratch.cached_path.windows(2).enumerate().all(|(seg_i, seg)| {
                let [px, py] = seg[1];
                let [pz, slope_s] = if flat_cache {
                    [pos[2], 0.0]
                } else {
                    scratch.cached_z_pitch[seg_i + 1]
                };
                if let Some(fp) = flat_plane.filter(|_| flat_cache) {
                    let (rx, ry) = ((px - pos[0]) as f32, (py - pos[1]) as f32);
                    if fp.inside_safe_xy(rx, ry, (min_cache_clr + 0.05) as f32) {
                        if (fp.distance_local(rx, ry) as f64) >= min_cache_clr {
                            return true;
                        }
                        if !same_rev {
                            return false;
                        }
                    }
                } else if esdf.inside_safe_xy([px, py, pz], min_cache_clr + 0.05)
                    && esdf.contains_z(pz)
                {
                    if (esdf.distance_m([px, py, pz]) as f64) >= min_cache_clr {
                        return true;
                    }
                    if !same_rev {
                        return false;
                    }
                }
                let dx = px - seg[0][0];
                let dy = py - seg[0][1];
                let seg_len = dx.hypot(dy);
                let (cy, sy) = if seg_len > 1e-6 {
                    (dx / seg_len, dy / seg_len)
                } else {
                    (1.0, 0.0)
                };
                if has_layers_cache {
                    if flat_cache {
                        grid.full_body_occupancy_3d_sc([px, py, pos[2]], cy, sy, 0.0, 1.0, 0.0, 1.0)
                            == 0
                    } else {
                        let sp_seg =
                            (slope_s * (cy * start_tan_cos + sy * start_tan_sin)).clamp(-0.72, 0.72);
                        let cp_seg = (1.0 - sp_seg * sp_seg).max(0.0).sqrt();
                        if grid.full_body_occupancy_3d_sc(
                            [px, py, pz], cy, sy, sp_seg, cp_seg, 0.0, 1.0,
                        ) == 0
                        {
                            true
                        } else if on_slope {
                            // Lateral sidestep chords on stairs execute aligned to start_tan.
                            let sp_t = slope_s.clamp(-0.72, 0.72);
                            let cp_t = (1.0 - sp_t * sp_t).max(0.0).sqrt();
                            grid.full_body_occupancy_3d_sc(
                                [px, py, pz], start_tan_cos, start_tan_sin, sp_t, cp_t, 0.0, 1.0,
                            ) == 0
                        } else {
                            false
                        }
                    }
                } else if let Some(focc) = flat_occ_plane {
                    focc.twin_cylinder_local(
                        (px - pos[0]) as f32,
                        (py - pos[1]) as f32,
                        (cyl_off * cy) as f32,
                        (cyl_off * sy) as f32,
                    ) == 0
                } else {
                    grid.cylinder_occupancy([px, py, pz], sy.atan2(cy)) == 0
                }
            });

        if !(reuse_guide || (fresh_empty && same_search)) {
            self.solve_local_escape_astar(
                pos, yaw, start_s, start_tan_cos, start_tan_sin, cyl_rad, cyl_off, step_z_bias,
                rect_corner_guard, esdf_exact_rect, now_s, flat_plane, flat_occ_plane, grid, esdf,
            );
        }

        if self.escape_scratch.cached_path.len() < 2 {
            if start_idx < K_MAX_TOTAL && self.ref_len >= 2 {
                let tgt = self.sample_ref_at_s((start_s + 0.90).min(self.ref_total_s));
                let fallback = [[pos[0], pos[1]], [tgt[0], tgt[1]]];
                let (seq, prog) = track_escape_polyline(
                    &fallback, pos, yaw, (0.32 * v_max).max(0.18).min(v_max), vy_max, w_max,
                    0.28, true, 0.12, false, None, HORIZON_STEPS, on_slope, actuator, init_exec_u,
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
        let stair_yaw = start_tan_sin.atan2(start_tan_cos);
        // (v_frac, lookahead_m, turn_first, ang_tol, align_tangent, allow_vy, keep_stair_yaw, active_steps)
        // Holonomic robots keep 2 pure diff-drive (`allow_vy = false`) precision doorway threaders
        // on flat ground, and 3 stair-aligned strafe-climb threaders on slopes (avoiding lateral roll).
        let specs: &[(f64, f64, bool, f64, bool, bool, bool, usize)] = if vy_max > 0.05 && on_slope {
            &[
                (0.95, 0.55, false, 0.12, false, true, true, HORIZON_STEPS),
                (0.65, 0.42, false, 0.12, false, true, true, HORIZON_STEPS),
                (0.55, 0.36, true, 0.12, false, true, true, HORIZON_STEPS),
                (0.92, 0.46, false, 0.12, false, true, false, HORIZON_STEPS),
                (0.72, 0.36, false, 0.12, false, true, false, HORIZON_STEPS),
                (0.78, 0.36, false, 0.12, true, true, false, HORIZON_STEPS),
                (0.85, 0.36, true, 0.30, false, true, false, HORIZON_STEPS),
                (0.28, 0.24, true, 0.045, true, true, false, 10),
            ]
        } else if vy_max > 0.05 {
            &[
                (0.92, 0.46, false, 0.12, false, true, false, HORIZON_STEPS),
                (0.72, 0.36, false, 0.12, false, true, false, HORIZON_STEPS),
                (0.62, 0.30, true, 0.14, false, true, false, HORIZON_STEPS),
                (0.24, 0.20, false, 0.08, true, true, false, 10),
                (0.28, 0.24, true, 0.045, true, true, false, 10),
                (0.18, 0.16, false, 0.06, true, true, false, 6),
                (0.32, 0.28, false, 0.10, true, false, false, HORIZON_STEPS),
                (0.24, 0.22, true, 0.045, true, false, false, 10),
            ]
        } else {
            &[
                (0.92, 0.46, false, 0.12, false, false, false, HORIZON_STEPS),
                (0.70, 0.38, false, 0.12, false, false, false, HORIZON_STEPS),
                (0.32, 0.28, false, 0.10, true, false, false, HORIZON_STEPS),
                (0.85, 0.36, true, 0.30, false, false, false, HORIZON_STEPS),
                (0.30, 0.26, true, 0.045, true, false, false, 10),
                (0.24, 0.22, false, 0.08, true, false, false, 8),
                (0.22, 0.20, true, 0.045, false, false, false, 7),
                (0.16, 0.14, true, 0.045, true, false, false, 4),
            ]
        };
        for &(v_frac, la, turn_first, ang_tol, align_tangent, allow_vy, keep_stair_yaw, active_steps) in specs {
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
                keep_stair_yaw.then_some(stair_yaw),
                active_steps,
                on_slope,
                actuator,
                init_exec_u,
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
        step_z_bias: f64,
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
        self.escape_scratch.cached_z_pitch.clear();
        self.escape_scratch.cached_at_s = now_s;
        self.escape_scratch.cached_origin = pos;
        self.escape_scratch.cached_revision = esdf.revision();
        let t_start = Instant::now();
        let origin = [pos[0], pos[1]];
        let z0 = pos[2];
        let has_layers = grid.has_surface_layers() && grid.grid.body_profile().is_some();
        let layer_yaws: [(f64, f64); 8] = [
            yaw,
            yaw + std::f64::consts::FRAC_PI_8,
            yaw + std::f64::consts::FRAC_PI_4,
            yaw + 3.0 * std::f64::consts::FRAC_PI_8,
            yaw + std::f64::consts::FRAC_PI_2,
            yaw - 3.0 * std::f64::consts::FRAC_PI_8,
            yaw - std::f64::consts::FRAC_PI_4,
            yaw - std::f64::consts::FRAC_PI_8,
        ]
        .map(|a| {
            let (s, c) = a.sin_cos();
            (c, s)
        });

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

        let ref_slice = &self.ref_local[..self.ref_len];
        let esdf_res_f = esdf.resolution_m().max(0.05) as f32;
        let layer_reject_r = (grid
            .grid
            .body_profile()
            .map_or(cyl_rad_f, |bp| bp.lower_half_width_m.min(bp.upper_half_width_m) as f32)
            - esdf_res_f
            - 0.06)
            .max(0.04);
        let layer_cert_r = grid
            .grid
            .body_profile()
            .map_or(cyl_cert_f, |bp| {
                bp.lower_half_length_m
                    .max(bp.upper_half_length_m)
                    .hypot(bp.lower_half_width_m.max(bp.upper_half_width_m)) as f32
                    + 0.08
            });
        let check_free = |wx: f64, wy: f64| -> (u8, f32) {
            let rx = (wx - origin[0]) as f32;
            let ry = (wy - origin[1]) as f32;

            if has_layers {
                // Find nearest reference sample Z and slope (stride 2 is exact within 10 cm).
                let mut z_probe = z0;
                let mut slope_sin = 0.0_f64;
                let mut best_idx = 0usize;
                if !self.ref_is_flat && !ref_slice.is_empty() {
                    let mut best_d2 = f64::INFINITY;
                    let mut idx = 0usize;
                    while idx < ref_slice.len() {
                        let rs = &ref_slice[idx];
                        let d2 = (wx - rs.pos[0]).powi(2)
                            + (wy - rs.pos[1]).powi(2)
                            + 4.0 * (z0 - rs.pos[2]).powi(2);
                        if d2 < best_d2 {
                            best_d2 = d2;
                            best_idx = idx;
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
                // 1-lookup fast-reject deep inside walls/boxes on flat ground; on stairs/ramps
                // defer to exact 3D pitched support + full_body_occupancy_3d so Z lift runs first.
                if esdf.valid() && slope_sin.abs() < 0.08 && esdf_d < layer_reject_r {
                    return (2, 0.0);
                }
                let sp_hint = slope_sin.clamp(-0.78, 0.78);
                let cp_hint = (1.0 - sp_hint * sp_hint).max(0.0).sqrt();
                let far_from_obs = esdf.valid() && esdf_d >= layer_cert_r;
                let on_stair_cell = slope_sin.abs() >= 0.14
                    || (!self.ref_is_flat
                        && !ref_slice.is_empty()
                        && (ref_slice[(best_idx + 4).min(ref_slice.len() - 1)].pos[2] - z_probe)
                            .abs()
                            >= 0.06);
                let mut best_clr = -1.0_f32;
                let mut best_state = 2u8;
                // Check 8 symmetric headings starting from current yaw (2 when far from obstacles)
                // and exit on first observed-free heading so tight 22.5 deg landing slots open.
                let probe_yaws: &[(f64, f64)] = if far_from_obs {
                    &[layer_yaws[0], layer_yaws[4]]
                } else {
                    &layer_yaws
                };
                for &(cy, sy) in probe_yaws {
                    let (ok, priced) =
                        match grid.query_4wheel_support_fast([wx, wy], cy, sy, z_probe, sp_hint) {
                            SupportQueryFast::Supported(sf) => {
                                let clear = far_from_obs
                                    || grid.full_body_occupancy_3d_sc(
                                        [wx, wy, sf.pose.base_z],
                                        cy,
                                        sy,
                                        sf.pitch_sin,
                                        sf.pitch_cos,
                                        sf.roll_sin,
                                        sf.roll_cos,
                                    ) == 0;
                                let soft = !on_stair_cell
                                    && clear
                                    && grid.has_step_deviation_sc(
                                        [wx, wy],
                                        cy,
                                        sy,
                                        sf.pose,
                                        z_probe + step_z_bias,
                                    );
                                (clear, soft)
                            }
                            SupportQueryFast::Unobserved => {
                                let clear = far_from_obs
                                    || grid.full_body_occupancy_3d_sc(
                                        [wx, wy, z_probe],
                                        cy,
                                        sy,
                                        sp_hint,
                                        cp_hint,
                                        0.0,
                                        1.0,
                                    ) == 0;
                                (clear, !on_stair_cell)
                            }
                            SupportQueryFast::Blocked => (false, false),
                        };
                    if ok {
                        let d = if far_from_obs || !esdf.valid() {
                            esdf_d
                        } else {
                            esdf.twin_cylinder_distance_sincos([wx, wy, z_probe], cy, sy, cyl_off)
                        };
                        let st = if priced { 3u8 } else { 1u8 };
                        if best_state == 2 || (best_state == 3 && st == 1) {
                            best_state = st;
                        }
                        best_clr = best_clr.max((d - cyl_rad_f).max(0.0));
                        if best_state == 1 || (cyl_off <= 0.06 && rect_corner_guard.is_none()) {
                            break;
                        }
                    }
                }
                return (best_state, best_clr.max(0.0));
            }

            // 1-lookup fast-certify / fast-reject on center ESDF (avoids 8x12=96 lookups on ~90% of cells).
            if let Some(fp) = flat_plane {
                if let Some((hl, hw, rmin_f, rshell_f, circum_r, in_r, xy_pad)) = rect_params {
                    if esdf_exact_rect && fp.inside_safe_xy(rx, ry, xy_pad) {
                        let d_c = fp.distance_local(rx, ry);
                        if d_c < in_r {
                            return (2, 0.0);
                        }
                        if d_c >= circum_r {
                            return (1, (d_c - cyl_rad_f).max(0.0));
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
                        return (if any_free { 1 } else { 2 }, best_clr.max(0.0));
                    }
                } else if fp.inside_safe_xy(rx, ry, cyl_cert_f) {
                    let d_c = fp.distance_local(rx, ry);
                    if d_c >= cyl_cert_f {
                        return (1, (d_c - cyl_rad_f).max(0.0));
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
            (if any_free { 1 } else { 2 }, best_clr.max(0.0))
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
            if check_free(wx, wy).0 != 2 {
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

        let max_pops = if has_layers { MAX_POPS_3D } else { MAX_POPS_FLAT };
        let mut pops = 0usize;
        let mut found_idx: Option<usize> = None;
        let mut best_fwd_idx: Option<usize> = None;
        let mut best_fwd_score = f64::NEG_INFINITY;
        let mut best_soft_fwd_idx: Option<usize> = None;
        let mut best_soft_fwd_score = f64::NEG_INFINITY;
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
            if f > gu + 1.25 * hu + 1e-4 {
                continue;
            }
            if scratch.cell_state[u] != 2 {
                let along = ((ux as f64) * start_tan_cos + (uy as f64) * start_tan_sin) * CELL_M;
                let lat = (-(ux as f64) * start_tan_sin + (uy as f64) * start_tan_cos).abs() * CELL_M;
                if along >= 1.40
                    && lat <= 1.80
                    && (gu as f64) <= 1.9 * along
                    && hu < 0.50 * h0
                {
                    let score = along - 0.35 * lat;
                    if scratch.cell_state[u] == 1 {
                        if score > best_fwd_score {
                            best_fwd_score = score;
                            best_fwd_idx = Some(u);
                        }
                    } else if score > best_soft_fwd_score {
                        best_soft_fwd_score = score;
                        best_soft_fwd_idx = Some(u);
                    }
                }
            }
            pops += 1;
            if pops >= max_pops || ((pops & 63) == 0 && t_start.elapsed().as_micros() >= MAX_SEARCH_US) {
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
                    let (st, clr) = check_free(wx, wy);
                    scratch.cell_state[v] = st;
                    scratch.cell_clr[v] = clr;
                }
                if scratch.cell_state[v] == 2 {
                    continue;
                }
                // Clearance-weighted edge cost centers escape route along narrow gap medial axis;
                // DimOS-aligned 5x soft cost on unobserved/steppable cells prefers observed flat detours.
                let clr = scratch.cell_clr[v];
                let clr_mult = if clr < 0.30 {
                    let pen = (0.30 - clr) * (1.0 / 0.30);
                    1.0 + 3.2 * pen * pen
                } else {
                    1.0
                };
                let soft_mult = if scratch.cell_state[v] == 3 { 2.0_f32 } else { 1.0_f32 };
                let ng = gu + step_len * clr_mult * soft_mult;
                if ng < scratch.g_score[v] {
                    scratch.g_score[v] = ng;
                    scratch.parent[v] = idx;
                    let hv =
                        ((goal_gx - nx) as f32).hypot((goal_gy - ny) as f32) * (CELL_M as f32);
                    scratch.heap.push(HeapNode {
                        f: ng + 1.25 * hv,
                        idx: v as u16,
                    });
                }
            }
        }

        let Some(end_idx) = found_idx.or(best_fwd_idx).or(best_soft_fwd_idx) else {
            return;
        };

        // Reconstruct world-frame escape polyline + per-vertex clearance from start -> goal cell.
        let mut raw = Vec::with_capacity(64);
        let mut raw_clr = Vec::with_capacity(64);
        let mut raw_soft = Vec::with_capacity(64);
        let mut cur = end_idx;
        while cur != start_idx && raw.len() < 220 {
            let cx = (cur % GRID_DIM) as isize - GRID_HALF;
            let cy = (cur / GRID_DIM) as isize - GRID_HALF;
            raw.push([origin[0] + (cx as f64) * CELL_M, origin[1] + (cy as f64) * CELL_M]);
            raw_clr.push(scratch.cell_clr[cur]);
            raw_soft.push(scratch.cell_state[cur] == 3);
            let p = scratch.parent[cur];
            if p == u16::MAX {
                return;
            }
            cur = p as usize;
        }
        raw.push(origin);
        raw_clr.push(scratch.cell_clr[start_idx]);
        raw_soft.push(scratch.cell_state[start_idx] == 3);
        raw.reverse();
        raw_clr.reverse();
        raw_soft.reverse();
        let raw_len_m: f64 = raw
            .windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
            .sum();
        if raw_len_m > MAX_LOCAL_PATH_M {
            return;
        }

        // Greedy clearance-preserving line-of-sight chord shortcutting (eliminates 0/45 deg
        // A* grid staircase chatter for diff-drive tracking without cutting close to corners).
        // Respects the same wall-clock budget and reuses cached 3D surface cells to cap p99.
        let mut anchors = Vec::with_capacity(16);
        let mut i = 0usize;
        anchors.push(raw[0]);
        let mut budget_hit = t_start.elapsed().as_micros() >= MAX_SEARCH_US;
        while i + 1 < raw.len() {
            if budget_hit {
                anchors.extend_from_slice(&raw[(i + 1)..]);
                break;
            }
            let mut best_j = i + 1;
            let max_j = (i + 24).min(raw.len() - 1);
            for j in ((i + 2)..=max_j).rev() {
                if t_start.elapsed().as_micros() >= MAX_SEARCH_US {
                    budget_hit = true;
                    break;
                }
                let min_raw_clr = raw_clr[i..=j]
                    .iter()
                    .copied()
                    .fold(f32::INFINITY, f32::min);
                let allow_soft = raw_soft[i..=j].iter().any(|&s| s);
                let base_clr = min_raw_clr.min(0.20);
                // Keep shortcut chords strictly on the medial axis through narrow gaps (never shave
                // 2 cm off a 1 cm-margin doorway) and never cut across soft-step/unseen bypasses.
                let clr_floor = (base_clr * 0.85).max(base_clr - 0.005).max(0.0);
                let a = raw[i];
                let b = raw[j];
                let seg_len = (b[0] - a[0]).hypot(b[1] - a[1]);
                let steps = ((seg_len / 0.045).ceil() as usize).max(2);
                let mut ok = true;
                for s in 1..steps {
                    let t = (s as f64) / (steps as f64);
                    let px = a[0] + t * (b[0] - a[0]);
                    let py = a[1] + t * (b[1] - a[1]);
                    let (st, clr) = if has_layers {
                        if let Some((gx, gy)) = world_to_cell(origin, px, py) {
                            let v = cell_idx(gx, gy).unwrap();
                            scratch.ensure_cell(v);
                            if scratch.cell_state[v] == 0 {
                                let (cst, cclr) = check_free(
                                    origin[0] + (gx as f64) * CELL_M,
                                    origin[1] + (gy as f64) * CELL_M,
                                );
                                scratch.cell_state[v] = cst;
                                scratch.cell_clr[v] = cclr;
                            }
                            (scratch.cell_state[v], scratch.cell_clr[v])
                        } else {
                            check_free(px, py)
                        }
                    } else {
                        check_free(px, py)
                    };
                    if st == 2 || (!allow_soft && st == 3) || clr < clr_floor {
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

        let mut smooth_zp = Vec::with_capacity(smooth.len());
        for &[wx, wy] in &smooth {
            if self.ref_is_flat || ref_slice.is_empty() {
                smooth_zp.push([z0, 0.0]);
            } else {
                let mut z_p = z0;
                let mut s_p = 0.0_f64;
                let mut best_d2 = f64::INFINITY;
                for rs in ref_slice {
                    let d2 = (wx - rs.pos[0]).powi(2)
                        + (wy - rs.pos[1]).powi(2)
                        + 4.0 * (z0 - rs.pos[2]).powi(2);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        if rs.pos[2].is_finite() {
                            z_p = rs.pos[2];
                        }
                        s_p = rs.slope_sin;
                    }
                }
                if has_layers {
                    if let SupportQueryFast::Supported(sf) = grid.query_4wheel_support_fast(
                        [wx, wy],
                        start_tan_cos,
                        start_tan_sin,
                        z_p,
                        s_p.clamp(-0.78, 0.78),
                    ) {
                        z_p = sf.pose.base_z;
                    }
                }
                smooth_zp.push([z_p, s_p]);
            }
        }
        scratch.cached_path = smooth;
        scratch.cached_z_pitch = smooth_zp;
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
    keep_yaw: Option<f64>,
    active_steps: usize,
    on_slope: bool,
    actuator: ActuatorModel,
    init_exec_u: [f64; 3],
) -> ([[f64; 3]; HORIZON_STEPS], f64) {
    let mut seq = [[0.0; 3]; HORIZON_STEPS];
    let mut sx = pos[0];
    let mut sy = pos[1];
    let mut syaw = yaw0;
    let mut exec_u = init_exec_u;
    let lag_alpha = actuator.lag_alpha(HORIZON_DT_S);
    let vy_gain = if actuator.vy_gain.is_finite() { actuator.vy_gain.max(0.0) } else { 0.45 };
    let inv_vy_gain = 1.0 / vy_gain.max(0.25);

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

        let (vx, vy, wz) = if let Some(hold_yaw) = keep_yaw.filter(|_| vy_max > 0.05) {
            // Stair-aligned holonomic sidestep-climb: keep chassis aligned to stair axis
            // (zero lateral roll across risers) while strafing clear around center obstacles.
            let yaw_err = normalize_angle(hold_yaw - syaw);
            let wz = (2.4 * yaw_err).clamp(-w_max, w_max);
            let vy = (by * 2.2 * inv_vy_gain).clamp(-vy_max, vy_max);
            let vx = if turn_first && by.abs() > 0.14 {
                0.0
            } else {
                let scale = (v_cap / dist).min(2.3);
                let raw_vx = (bx * scale).clamp(0.0, v_cap);
                let vy_eff = vy.abs() * vy_gain;
                if by.abs() > 0.10 && vy_eff < by.abs() * scale {
                    raw_vx.min(bx.max(0.0) * (vy_eff / by.abs()))
                } else {
                    raw_vx
                }
            };
            (vx, vy, wz)
        } else if align_tangent && vy_max > 0.05 {
            // Tangent-aligned holonomic threader: keep rectangular chassis parallel to the gap
            // tangent (zero broadside corner sweep) while translating onto the medial axis.
            let raw_w = (2.4 * tan_err).clamp(-w_max, w_max);
            if turn_first && tan_err.abs() > ang_tol {
                let min_w = actuator.min_turn_rate(w_max);
                let wz = if raw_w.abs() < min_w { min_w.copysign(tan_err) } else { raw_w };
                let lat_scale = if tan_err.abs() < 0.25 { 1.4 * inv_vy_gain } else { 0.0 };
                let raw_vy = (by * lat_scale).clamp(-vy_max, vy_max);
                let vy = if raw_vy.abs() >= actuator.vy_deadband {
                    raw_vy
                } else if raw_vy.abs() > 0.05 && vy_max >= 1.15 * actuator.vy_deadband {
                    (1.15 * actuator.vy_deadband).copysign(raw_vy)
                } else {
                    0.0
                };
                (0.0, vy, wz)
            } else {
                let scale = (v_cap / dist).min(2.4);
                let align_f = (1.0 - 0.6 * (tan_err.abs() / 0.5).min(1.0)).max(0.2);
                let vx = (bx * scale * align_f).clamp(0.0, v_cap);
                let vy = (by * scale * 1.15 * inv_vy_gain).clamp(-vy_max, vy_max);
                (vx, vy, raw_w)
            }
        } else if turn_first && ang_err.abs() > ang_tol {
            let min_w = actuator.min_turn_rate(w_max);
            let raw_w = (2.4 * ang_err).clamp(-w_max, w_max);
            let wz = if raw_w.abs() < min_w { min_w.copysign(ang_err) } else { raw_w };
            (0.0, 0.0, wz)
        } else if vy_max > 0.05 {
            let scale = (v_cap / dist).min(2.3);
            let vx = (bx * scale).clamp(0.0, v_cap);
            let vy = (by * scale * inv_vy_gain).clamp(-vy_max, vy_max);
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
        let target_u = if on_slope {
            [vx, vy * vy_gain, wz]
        } else {
            actuator.effective_twist([vx, vy, wz])
        };
        for ax in 0..3 {
            exec_u[ax] += lag_alpha * (target_u[ax] - exec_u[ax]);
        }
        syaw = normalize_angle(syaw + exec_u[2] * HORIZON_DT_S);
        let (ns, nc) = syaw.sin_cos();
        sx += (exec_u[0] * nc - exec_u[1] * ns) * HORIZON_DT_S;
        sy += (exec_u[0] * ns + exec_u[1] * nc) * HORIZON_DT_S;
    }
    let prog = (arc_at(sx, sy) - start_arc).max(0.0);
    (seq, prog)
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_nav_geom::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};
    use lingtu_nav_local::esdf_3d::LocalEsdf3dConfig;
    use lingtu_nav_local::local_map::{LocalMapConfig, LocalObstacleMap};

    // A 10 m slanted dead-end fence sealing the escape box must not emit a false partial escape path.
    #[test]
    fn slanted_fence_blocks_escape() {
        let pos = [0.0, 0.0, 0.45];
        let goal = [3.5, 0.0, 0.45];
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 160,
            size_y: 160,
            size_z: 40,
            max_ray_range_m: 4.5,
            min_range_m: 0.10,
            inflation_radius_m: 0.31,
            inflate_z_min_m: -0.60,
            inflate_z_max_m: -0.10,
            roll_slide_m: 0.20,
        };
        let mut lm = LocalObstacleMap::new(cfg).unwrap();
        let mut pts = Vec::new();
        // Diagonal 10 m fence across x - y = 0.85 (blocks +X and forces lateral creep along +X/+Y).
        for i in -80..=80 {
            let s = i as f64 * 0.05;
            let fx = (0.85 + s) as f32;
            let fy = s as f32;
            for iz in 2..=12 {
                pts.extend_from_slice(&[fx, fy, iz as f32 * 0.08, 0.0]);
            }
        }
        let meta = lm.update([0.0, 0.0, 0.45], &pts);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        lm.pack_inflated(&mut inf);
        lm.pack_measured(&mut meas);

        let scfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 0,
            configured_resolution: meta.resolution_m,
            cylinder_offset: 0.17,
            cylinder_radius: 0.31,
            clearance_below: 0.10,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.35,
            max_departure_yaw_rate_rad_s: 0.8,
            heading_sweep_padding: 0.05,
            robot_yaw: 0.0,
            robot_pos: pos,
            prediction_age_s: 0.0,
            prediction_horizon_s: 0.0,
            size_x: meta.size_x as i32,
            size_y: meta.size_y as i32,
            size_z: meta.size_z as i32,
            resolution: meta.resolution_m,
            aabb_min: meta.min_xyz,
            aabb_max: meta.max_xyz,
            grid_from_planning_translation: [0.0; 3],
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
        };
        let grid = ScanGrid::from_parts(&scfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        let mut esdf = LocalEsdf3d::new(LocalEsdf3dConfig::default());
        esdf.rebuild(&view, pos, 1, 0);

        let mut ctrl = Mppi3dController::new();
        ctrl.extract_local_reference(pos, &[pos, goal], goal);
        let (_, found, _) = ctrl.append_local_escape_seeds(
            0, pos, 0.0, 0.0, 1.0, 0.0, 0.31, 0.17, 0.0, None, false, false,
            ActuatorModel::quadruped_default(), [0.0; 3], 0.8, 0.3, 1.0, 1.0, true,
            None, None, &view, &esdf,
        );
        assert!(!found, "10 m slanted dead-end fence must not report escape_path_found=true");
    }

    // Heavy 3D surface-layer baffle wall: enforces bounded A* expansion/wall-time cap (< 5 ms
    // in release) and caches/reuses guidance across consecutive 20 ms ticks until motion >= 0.15 m
    // or ESDF revision invalidation.
    #[test]
    fn escape_grid_budget_and_cache() {
        use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

        let pos = [0.0, 0.0, 0.45];
        let goal = [3.6, 0.0, 0.45];
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 160,
            size_y: 160,
            size_z: 36,
            max_ray_range_m: 4.5,
            min_range_m: 0.10,
            inflation_radius_m: 0.28,
            inflate_z_min_m: -0.60,
            inflate_z_max_m: 0.20,
            roll_slide_m: 0.20,
        };
        let mut lm = LocalObstacleMap::new(cfg).unwrap();
        let mut pts = Vec::new();
        // 1.6 m baffle wall across y in [-0.85, 0.75] at x = 0.90 leaving a clear +Y bypass.
        for iy in -17..=15 {
            let fy = iy as f32 * 0.05;
            for iz in 2..=12 {
                pts.extend_from_slice(&[0.90, fy, iz as f32 * 0.07, 0.0]);
            }
        }
        let meta = lm.update(pos, &pts);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        lm.pack_inflated(&mut inf);
        lm.pack_measured(&mut meas);

        let scfg = LtScanGridConfig {
            valid: 1, check_obstacle: 1, collision_valid: 1, allow_boundary_departure: 0,
            configured_resolution: meta.resolution_m, cylinder_offset: 0.15, cylinder_radius: 0.28,
            clearance_below: 0.15, clearance_above: 0.45, heading_align_threshold_rad: 0.35,
            max_departure_yaw_rate_rad_s: 0.8, heading_sweep_padding: 0.05,
            robot_yaw: 0.0, robot_pos: pos, prediction_age_s: 0.0, prediction_horizon_s: 0.0,
            size_x: meta.size_x as i32, size_y: meta.size_y as i32, size_z: meta.size_z as i32,
            resolution: meta.resolution_m, aabb_min: meta.min_xyz, aabb_max: meta.max_xyz,
            grid_from_planning_translation: [0.0; 3], grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0, grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(), inflated_bytes: 0,
            measured_bits: std::ptr::null(), measured_bytes: 0,
            body_headings: std::ptr::null(), body_headings_count: 0,
            no_go_boxes: std::ptr::null(), no_go_count: 0,
            predictions: std::ptr::null(), prediction_count: 0,
        };
        let grid = ScanGrid::from_parts(&scfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let (sx, sy, sz) = (meta.size_x, meta.size_y, meta.size_z);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let mut sup = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let iz_floor = ((0.0 - meta.min_xyz[2]) / meta.resolution_m)
            .floor()
            .clamp(0.0, (sz - 1) as f64) as usize;
        for iy in 0..sy {
            for ix in 0..sx {
                let lin = iz_floor * plane + iy * sx + ix;
                sup[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&meas, sx, sy, sz, &mut obs_cols);
        let view = grid
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &meas, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        let mut esdf = LocalEsdf3d::new(LocalEsdf3dConfig::default());
        esdf.rebuild(&view, pos, 1, 0);

        let mut ctrl = Mppi3dController::new();
        ctrl.extract_local_reference(pos, &[pos, goal], goal);

        let t0 = Instant::now();
        let (_, found0, _) = ctrl.append_local_escape_seeds(
            0, pos, 0.0, 0.0, 1.0, 0.0, 0.28, 0.15, 0.0, None, false, false,
            ActuatorModel::quadruped_default(), [0.0; 3], 0.85, 0.28, 1.2, 1.00, false,
            None, None, &view, &esdf,
        );
        let solve_ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert!(found0, "3D surface baffle must find an escape route within budget");
        assert_eq!(ctrl.escape_searches(), 1);
        #[cfg(not(debug_assertions))]
        assert!(
            solve_ms < 5.0,
            "3D escape_grid A* must stay below 5 ms budget, got {solve_ms:.2} ms"
        );
        let _ = solve_ms;

        // Consecutive 20 ms ticks with minor drift (< 0.15 m) reuse cached path without re-solving.
        for tick in 1..=8 {
            let p_tick = [pos[0], pos[1] + tick as f64 * 0.012, pos[2]];
            let (_, found_k, _) = ctrl.append_local_escape_seeds(
                0, p_tick, 0.0, 0.0, 1.0, 0.0, 0.28, 0.15, 0.0, None, false, false,
                ActuatorModel::quadruped_default(), [0.0; 3], 0.85, 0.28, 1.2,
                1.00 + tick as f64 * 0.02, false, None, None, &view, &esdf,
            );
            assert!(found_k, "cached escape path must remain valid on tick {tick}");
            assert_eq!(ctrl.escape_searches(), 1, "tick {tick} must hit escape cache");
        }

        // Moving past reuse radius (>= 0.45 m) refreshes the cached escape guide.
        let p_far = [pos[0], pos[1] + 0.45, pos[2]];
        let _ = ctrl.append_local_escape_seeds(
            0, p_far, 0.0, 0.0, 1.0, 0.0, 0.28, 0.15, 0.0, None, false, false,
            ActuatorModel::quadruped_default(), [0.0; 3], 0.85, 0.28, 1.2, 1.18, false,
            None, None, &view, &esdf,
        );
        assert_eq!(ctrl.escape_searches(), 2, "motion past reuse radius must refresh escape search");

        // Worst-case sealed wall across the full 5 m box invalidates the cached path immediately
        // and terminates well under 5 ms (release hard deadline) instead of spiking to 20-100+ ms.
        let mut wall_pts = Vec::new();
        for iy in -55..=55 {
            let fy = iy as f32 * 0.05;
            for iz in 2..=12 {
                wall_pts.extend_from_slice(&[0.90, fy, iz as f32 * 0.07, 0.0]);
            }
        }
        let mut lm_w = LocalObstacleMap::new(cfg).unwrap();
        let meta_w = lm_w.update(pos, &wall_pts);
        let mut inf_w = vec![0u8; meta_w.bitmap_bytes];
        let mut meas_w = vec![0u8; meta_w.bitmap_bytes];
        lm_w.pack_inflated(&mut inf_w);
        lm_w.pack_measured(&mut meas_w);
        let mut obs_cols_w = Vec::new();
        build_z_cols_u128(&meas_w, sx, sy, sz, &mut obs_cols_w);
        let view_w = grid
            .view(ScanBitmaps { inflated: &inf_w, measured: &meas_w })
            .with_surface_layers(&sup, &meas_w, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols_w);
        esdf.rebuild(&view_w, pos, 2, 0);
        let t_wall = Instant::now();
        let (_, found_wall, _) = ctrl.append_local_escape_seeds(
            0, pos, 0.0, 0.0, 1.0, 0.0, 0.28, 0.15, 0.0, None, false, false,
            ActuatorModel::quadruped_default(), [0.0; 3], 0.85, 0.28, 1.2, 1.20, false,
            None, None, &view_w, &esdf,
        );
        let wall_ms = t_wall.elapsed().as_secs_f64() * 1000.0;
        assert!(!found_wall, "full sealed wall must not report a false escape path");
        assert_eq!(ctrl.escape_searches(), 3, "new wall blocking cached path must trigger re-solve");
        #[cfg(not(debug_assertions))]
        assert!(
            wall_ms < 5.0,
            "sealed-wall worst-case escape_grid A* must stay below 5 ms, got {wall_ms:.2} ms"
        );
        let _ = wall_ms;

        // Failed search respects stationary cooldown on consecutive 20 ms ticks (< 0.05 m drift),
        // then re-solves once the robot moves >= 0.05 m.
        let _ = ctrl.append_local_escape_seeds(
            0, [pos[0], pos[1] + 0.03, pos[2]], 0.0, 0.0, 1.0, 0.0, 0.28, 0.15, 0.0, None, false,
            false, ActuatorModel::quadruped_default(), [0.0; 3], 0.85, 0.28, 1.2, 1.22, true,
            None, None, &view_w, &esdf,
        );
        assert_eq!(ctrl.escape_searches(), 3, "stationary failed search must honor 20 ms cooldown");
        let _ = ctrl.append_local_escape_seeds(
            0, [pos[0], pos[1] + 0.10, pos[2]], 0.0, 0.0, 1.0, 0.0, 0.28, 0.15, 0.0, None, false,
            false, ActuatorModel::quadruped_default(), [0.0; 3], 0.85, 0.28, 1.2, 1.24, true,
            None, None, &view_w, &esdf,
        );
        assert_eq!(ctrl.escape_searches(), 4, "motion >= 0.05 m must clear failed-search cooldown");
    }
}
