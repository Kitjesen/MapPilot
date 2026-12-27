//! Pure-Rust 4-state 3D swept depth grounding kernel for arcs, S-curves, and 3D paths.
//!
//! Matches Python `_probe_rollout_evidence` and `extract_navigable_trajectories` semantics
//! (`occupied > occluded > out_of_fov > free`, 3x3 body probe grid, 3x3 median depth patch,
//! contiguous `verified_free_m` prefix) while additionally emitting blind-zone shadow centroids
//! for active NBV occlusion-escape peeking.

#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

#[cfg(feature = "extension-module")]
use crate::py_array::{ensure_array, read_f32_vec, read_f64_vec};

pub const ST_FREE: u8 = 0;
pub const ST_OOF: u8 = 1;
pub const ST_OCCLUDED: u8 = 2;
pub const ST_OCCUPIED: u8 = 3;

pub const SHAPE_ARC: u8 = 0;
pub const SHAPE_SCURVE: u8 = 1;
pub const SHAPE_EXTERNAL: u8 = 2;

/// One sampled body pose along a rollout: `[x, y, yaw, z, s]`.
#[derive(Clone, Copy, Debug)]
pub struct RolloutPose {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub z: f64,
    pub s: f64,
}

/// Output summary for one probed pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseProbeOut {
    pub state: u8,
    pub hit_x: f64,
    pub hit_y: f64,
    pub min_clear: f64,
    pub has_shadow: bool,
    pub shadow_x: f64,
    pub shadow_y: f64,
}

/// Optional 2D occupancy grid descriptor (row-major `u8` with values >= 50 occupied).
pub struct OccGridRef<'a> {
    pub data: &'a [u8],
    pub rows: usize,
    pub cols: usize,
    pub origin_x: f64,
    pub origin_y: f64,
    pub res_m: f64,
}

/// Camera parameters (pinhole OpenCV basis, row-major 3x3 `K` and 4x4 `cam_to_world`).
pub struct CameraRef<'a> {
    pub depth: &'a [f32],
    pub width: usize,
    pub height: usize,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub t_c2w: [f64; 16],
}

/// Output candidate summary for one swept rollout.
#[derive(Clone, Debug)]
pub struct SweptCandidateOut {
    pub shape: u8,
    pub k1: f64,
    pub k2: f64,
    pub arc_len: f64,
    pub verified_free_m: f64,
    pub occ_ratio: f64,
    pub oof_ratio: f64,
    pub min_clear: f64,
    pub blocked: bool,
    pub hit_x: f64,
    pub hit_y: f64,
    pub has_shadow: bool,
    pub shadow_x: f64,
    pub shadow_y: f64,
    pub goal_x: f64,
    pub goal_y: f64,
    pub goal_yaw: f64,
    pub turn_cost: f64,
    pub hit_s: f64,
    pub polyline_xy: Vec<[f64; 2]>,
    pub polyline_z: Vec<f64>,
}

#[inline]
fn median_patch_3x3(depth: &[f32], w: usize, h: usize, u: isize, v: isize) -> Option<f64> {
    let mut vals = [0.0_f64; 9];
    let mut cnt = 0usize;
    for dv in -1_isize..=1 {
        let yy = v + dv;
        if yy < 0 || yy >= h as isize {
            continue;
        }
        let row = (yy as usize) * w;
        for du in -1_isize..=1 {
            let xx = u + du;
            if xx < 0 || xx >= w as isize {
                continue;
            }
            let d = depth[row + (xx as usize)] as f64;
            if d.is_finite() && (0.12..=20.0).contains(&d) {
                vals[cnt] = d;
                cnt += 1;
            }
        }
    }
    if cnt == 0 {
        return None;
    }
    vals[..cnt].sort_unstable_by(f64::total_cmp);
    let mid = cnt / 2;
    if cnt % 2 == 1 {
        Some(vals[mid])
    } else {
        Some(0.5 * (vals[mid - 1] + vals[mid]))
    }
}

/// Probe a single body pose (3 lateral x 3 height samples) with exact 4-state priority.
pub fn probe_pose_4state(
    pose: &RolloutPose,
    cam: &CameraRef<'_>,
    occ: Option<&OccGridRef<'_>>,
    half_w: f64,
    hit_tol: f64,
) -> PoseProbeOut {
    let nx = -pose.yaw.sin();
    let ny = pose.yaw.cos();
    let lats = [-half_w, 0.0, half_w];
    let z_offs = [0.18_f64, 0.36, 0.52];

    // Check optional occupancy grid first (same priority as Python).
    if let Some(g) = occ {
        if g.res_m > 1e-6 && g.rows > 0 && g.cols > 0 {
            for &lat in &lats {
                let px = pose.x + nx * lat;
                let py = pose.y + ny * lat;
                let gx = ((px - g.origin_x) / g.res_m).floor() as isize;
                let gy = ((py - g.origin_y) / g.res_m).floor() as isize;
                if gx >= 0 && gx < g.cols as isize && gy >= 0 && gy < g.rows as isize {
                    let idx = (gy as usize) * g.cols + (gx as usize);
                    if idx < g.data.len() && g.data[idx] >= 50 {
                        return PoseProbeOut {
                            state: ST_OCCUPIED,
                            hit_x: px,
                            hit_y: py,
                            min_clear: 0.0,
                            has_shadow: false,
                            shadow_x: 0.0,
                            shadow_y: 0.0,
                        };
                    }
                }
            }
        }
    }

    let t = &cam.t_c2w;
    let tx = t[3];
    let ty = t[7];
    let tz = t[11];

    let mut any_occ = false;
    let mut hit_x = 0.0;
    let mut hit_y = 0.0;
    let mut any_ocl = false;
    let mut any_oof = false;
    let mut min_clear = f64::INFINITY;
    let mut sh_x = 0.0;
    let mut sh_y = 0.0;
    let mut sh_n = 0usize;

    for &lat in &lats {
        let px = pose.x + nx * lat;
        let py = pose.y + ny * lat;
        for &zo in &z_offs {
            let pz = pose.z + zo;
            let dx = px - tx;
            let dy = py - ty;
            let dz = pz - tz;
            // Camera frame: p_c = R^T * (p_w - t).
            let xc = t[0] * dx + t[4] * dy + t[8] * dz;
            let yc = t[1] * dx + t[5] * dy + t[9] * dz;
            let zc = t[2] * dx + t[6] * dy + t[10] * dz;

            if zc <= 0.25 {
                any_oof = true;
                continue;
            }
            let u = (cam.fx * (xc / zc) + cam.cx).round_ties_even() as isize;
            let v = (cam.fy * (yc / zc) + cam.cy).round_ties_even() as isize;
            if u < 0 || u >= cam.width as isize || v < 0 || v >= cam.height as isize {
                any_oof = true;
                continue;
            }

            let Some(d_med) = median_patch_3x3(cam.depth, cam.width, cam.height, u, v) else {
                any_ocl = true;
                sh_x += px;
                sh_y += py;
                sh_n += 1;
                continue;
            };

            // Back-project (u, v, d_med) to world XYZ.
            let xn = (u as f64 - cam.cx) / cam.fx;
            let yn = (v as f64 - cam.cy) / cam.fy;
            let pcx = xn * d_med;
            let pcy = yn * d_med;
            let pcz = d_med;
            let wx = t[0] * pcx + t[1] * pcy + t[2] * pcz + tx;
            let wy = t[4] * pcx + t[5] * pcy + t[6] * pcz + ty;
            let wz = t[8] * pcx + t[9] * pcy + t[10] * pcz + tz;

            let lat_d = (wx - px).hypot(wy - py);
            if wz >= pose.z + 0.06 && wz <= pose.z + 0.70 && lat_d <= hit_tol {
                if !any_occ {
                    any_occ = true;
                    hit_x = wx;
                    hit_y = wy;
                }
            } else if d_med >= zc + 0.05 {
                let clr = d_med - zc;
                if clr < min_clear {
                    min_clear = clr;
                }
            } else {
                any_ocl = true;
                sh_x += px;
                sh_y += py;
                sh_n += 1;
            }
        }
    }

    if any_occ {
        PoseProbeOut {
            state: ST_OCCUPIED,
            hit_x,
            hit_y,
            min_clear: 0.0,
            has_shadow: false,
            shadow_x: 0.0,
            shadow_y: 0.0,
        }
    } else if any_ocl {
        let inv = 1.0 / (sh_n.max(1) as f64);
        PoseProbeOut {
            state: ST_OCCLUDED,
            hit_x: 0.0,
            hit_y: 0.0,
            min_clear,
            has_shadow: true,
            shadow_x: sh_x * inv,
            shadow_y: sh_y * inv,
        }
    } else if any_oof {
        PoseProbeOut {
            state: ST_OOF,
            hit_x: 0.0,
            hit_y: 0.0,
            min_clear,
            has_shadow: false,
            shadow_x: 0.0,
            shadow_y: 0.0,
        }
    } else {
        PoseProbeOut {
            state: ST_FREE,
            hit_x: 0.0,
            hit_y: 0.0,
            min_clear,
            has_shadow: false,
            shadow_x: 0.0,
            shadow_y: 0.0,
        }
    }
}

fn sample_arc_poses(
    rx: f64,
    ry: f64,
    yaw: f64,
    kappa: f64,
    ground_z: f64,
    max_range_m: f64,
    step_m: f64,
) -> Vec<RolloutPose> {
    let step = step_m.max(0.05);
    let limit = max_range_m.max(step);
    let count = ((limit / step).round() as usize).max(1) + 1;
    let cy = yaw.cos();
    let sy = yaw.sin();
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let s = (i as f64 * step).min(limit);
        let (x, y, th) = if kappa.abs() < 1e-4 {
            (rx + s * cy, ry + s * sy, yaw)
        } else {
            let theta = yaw + kappa * s;
            (
                rx + (theta.sin() - sy) / kappa,
                ry - (theta.cos() - cy) / kappa,
                theta,
            )
        };
        out.push(RolloutPose {
            x,
            y,
            yaw: th,
            z: ground_z,
            s,
        });
        if s >= limit - 1e-6 {
            break;
        }
    }
    out
}

fn sample_scurve_poses(
    rx: f64,
    ry: f64,
    yaw: f64,
    k1: f64,
    k2: f64,
    ground_z: f64,
    max_range_m: f64,
    step_m: f64,
) -> Vec<RolloutPose> {
    let s1 = (0.5 * max_range_m).max(0.10);
    let limit = max_range_m.max(step_m);
    let mut first = sample_arc_poses(rx, ry, yaw, k1, ground_z, limit.min(s1), step_m);
    let Some(mid) = first.last().copied() else {
        return first;
    };
    if limit <= s1 + 1e-6 {
        return first;
    }
    let second = sample_arc_poses(mid.x, mid.y, mid.yaw, k2, ground_z, limit - s1, step_m);
    for p in second.into_iter().skip(1) {
        first.push(RolloutPose {
            x: p.x,
            y: p.y,
            yaw: p.yaw,
            z: p.z,
            s: mid.s + p.s,
        });
    }
    first
}

fn resample_external_poses(
    pts: &[[f64; 3]],
    max_range_m: f64,
    ground_z: f64,
    step_m: f64,
) -> Vec<RolloutPose> {
    let mut clean: Vec<[f64; 3]> = Vec::with_capacity(pts.len());
    for p in pts {
        if !(p[0].is_finite() && p[1].is_finite()) {
            continue;
        }
        let z = if p[2].is_finite() { p[2] } else { ground_z };
        if let Some(prev) = clean.last() {
            if (p[0] - prev[0]).hypot(p[1] - prev[1]) <= 1e-4 {
                continue;
            }
        }
        clean.push([p[0], p[1], z]);
    }
    if clean.len() < 2 {
        return Vec::new();
    }
    let step = step_m.max(0.05);
    let limit = max_range_m.max(step);
    let mut sampled: Vec<[f64; 3]> = vec![clean[0]];
    let mut acc = 0.0;
    for win in clean.windows(2) {
        let p0 = win[0];
        let p1 = win[1];
        let seg = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
        if seg < 1e-5 {
            continue;
        }
        let rem = limit - acc;
        if rem <= 1e-6 {
            break;
        }
        let take = seg.min(rem);
        let n_sub = (take / step).ceil().max(1.0) as usize;
        for k in 1..=n_sub {
            let d_sub = take * (k as f64 / n_sub as f64);
            let frac = d_sub / seg;
            sampled.push([
                p0[0] + (p1[0] - p0[0]) * frac,
                p0[1] + (p1[1] - p0[1]) * frac,
                p0[2] + (p1[2] - p0[2]) * frac,
            ]);
        }
        acc += take;
        if acc >= limit - 1e-6 {
            break;
        }
    }
    if sampled.len() < 2 {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(sampled.len());
    let mut s_acc = 0.0;
    for i in 0..sampled.len() {
        if i > 0 {
            s_acc += (sampled[i][0] - sampled[i - 1][0]).hypot(sampled[i][1] - sampled[i - 1][1]);
        }
        let (dx, dy) = if i + 1 < sampled.len() {
            (sampled[i + 1][0] - sampled[i][0], sampled[i + 1][1] - sampled[i][1])
        } else {
            (sampled[i][0] - sampled[i - 1][0], sampled[i][1] - sampled[i - 1][1])
        };
        let th = if dx.hypot(dy) > 1e-6 { dy.atan2(dx) } else { 0.0 };
        out.push(RolloutPose {
            x: sampled[i][0],
            y: sampled[i][1],
            yaw: th,
            z: sampled[i][2],
            s: s_acc,
        });
    }
    out
}

#[allow(clippy::too_many_arguments)]
pub fn sweep_single_rollout(
    shape: u8,
    k1: f64,
    k2: f64,
    poses: &[RolloutPose],
    cam: &CameraRef<'_>,
    occ: Option<&OccGridRef<'_>>,
    half_w: f64,
    hit_tol: f64,
) -> Option<SweptCandidateOut> {
    if poses.is_empty() {
        return None;
    }
    let mut safe_idx = poses.len() - 1;
    let mut blocked = false;
    let mut hit_x = 0.0;
    let mut hit_y = 0.0;
    let mut hit_s = -1.0;
    let mut min_clear = f64::INFINITY;
    let mut verified_free_m = 0.0;
    let mut prefix_open = true;
    let mut fov_entered = false;
    let mut ocl_cnt = 0usize;
    let mut oof_cnt = 0usize;
    let mut checked = 0usize;
    let mut sh_x = 0.0;
    let mut sh_y = 0.0;
    let mut sh_n = 0usize;

    for (idx, pose) in poses.iter().enumerate() {
        if pose.s < 0.45 {
            continue;
        }
        checked += 1;
        let res = probe_pose_4state(pose, cam, occ, half_w, hit_tol);
        if res.state == ST_OCCUPIED {
            blocked = true;
            hit_x = res.hit_x;
            hit_y = res.hit_y;
            hit_s = pose.s;
            min_clear = 0.0;
            let s_limit = (pose.s - 0.35).max(0.0);
            safe_idx = 0;
            for (j, p_prev) in poses.iter().enumerate().take(idx) {
                if p_prev.s <= s_limit + 1e-6 {
                    safe_idx = j;
                }
            }
            break;
        }
        if res.min_clear.is_finite() && res.min_clear < min_clear {
            min_clear = res.min_clear;
        }
        if res.state == ST_OCCLUDED {
            fov_entered = true;
            prefix_open = false;
            ocl_cnt += 1;
            if res.has_shadow {
                sh_x += res.shadow_x;
                sh_y += res.shadow_y;
                sh_n += 1;
            }
        } else if res.state == ST_OOF {
            if fov_entered {
                prefix_open = false;
            }
            oof_cnt += 1;
        } else if prefix_open {
            fov_entered = true;
            if pose.s > verified_free_m {
                verified_free_m = pose.s;
            }
        }
    }

    let free_slice = &poses[..=safe_idx];
    let last = free_slice.last()?;
    let mut turn_cost = 0.0;
    for win in free_slice.windows(2) {
        let diff = win[1].yaw - win[0].yaw;
        turn_cost += diff.sin().atan2(diff.cos()).abs();
    }
    let inv_c = if checked > 0 { 1.0 / checked as f64 } else { 0.0 };
    let (has_shadow, shadow_x, shadow_y) = if sh_n > 0 {
        (true, sh_x / sh_n as f64, sh_y / sh_n as f64)
    } else {
        (false, 0.0, 0.0)
    };
    Some(SweptCandidateOut {
        shape,
        k1,
        k2,
        arc_len: last.s,
        verified_free_m,
        occ_ratio: ocl_cnt as f64 * inv_c,
        oof_ratio: oof_cnt as f64 * inv_c,
        min_clear,
        blocked,
        hit_x,
        hit_y,
        has_shadow,
        shadow_x,
        shadow_y,
        goal_x: last.x,
        goal_y: last.y,
        goal_yaw: last.yaw,
        turn_cost,
        hit_s,
        polyline_xy: free_slice.iter().map(|p| [p.x, p.y]).collect(),
        polyline_z: free_slice.iter().map(|p| p.z).collect(),
    })
}

#[allow(clippy::too_many_arguments)]
pub fn sweep_rollouts_4state_core(
    cam: &CameraRef<'_>,
    occ: Option<&OccGridRef<'_>>,
    rx: f64,
    ry: f64,
    yaw: f64,
    ground_z: f64,
    curvatures: &[f64],
    s_curves: &[[f64; 2]],
    external_paths: &[Vec<[f64; 3]>],
    max_range_m: f64,
    step_m: f64,
    half_w: f64,
    hit_tol: f64,
) -> Vec<SweptCandidateOut> {
    let mut out = Vec::with_capacity(curvatures.len() + s_curves.len() + external_paths.len());
    for &k in curvatures {
        let poses = sample_arc_poses(rx, ry, yaw, k, ground_z, max_range_m, step_m);
        if let Some(c) = sweep_single_rollout(SHAPE_ARC, k, 0.0, &poses, cam, occ, half_w, hit_tol) {
            out.push(c);
        }
    }
    for &[k1, k2] in s_curves {
        let poses = sample_scurve_poses(rx, ry, yaw, k1, k2, ground_z, max_range_m, step_m);
        if let Some(c) = sweep_single_rollout(SHAPE_SCURVE, k1, k2, &poses, cam, occ, half_w, hit_tol) {
            out.push(c);
        }
    }
    for ext in external_paths {
        let poses = resample_external_poses(ext, max_range_m, ground_z, step_m);
        if poses.len() >= 2 {
            if let Some(c) = sweep_single_rollout(SHAPE_EXTERNAL, 0.0, 0.0, &poses, cam, occ, half_w, hit_tol) {
                out.push(c);
            }
        }
    }
    out
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (
    depth, k_mat, cam_to_world, robot_xy, robot_yaw, ground_z,
    curvatures, s_curves, external_paths=None,
    max_range_m=3.0, step_m=0.20, body_half_width_m=0.26, hit_tol_m=0.08,
    occ_grid=None, occ_origin_xy=(0.0, 0.0), occ_res_m=0.20
))]
#[allow(clippy::too_many_arguments)]
pub fn sweep_rollouts_4state<'py>(
    py: Python<'py>,
    depth: &Bound<'py, PyAny>,
    k_mat: &Bound<'py, PyAny>,
    cam_to_world: &Bound<'py, PyAny>,
    robot_xy: (f64, f64),
    robot_yaw: f64,
    ground_z: f64,
    curvatures: Vec<f64>,
    s_curves: Vec<(f64, f64)>,
    external_paths: Option<Vec<Vec<[f64; 3]>>>,
    max_range_m: f64,
    step_m: f64,
    body_half_width_m: f64,
    hit_tol_m: f64,
    occ_grid: Option<&Bound<'py, PyAny>>,
    occ_origin_xy: (f64, f64),
    occ_res_m: f64,
) -> PyResult<Vec<Py<PyAny>>> {
    let d_arr = ensure_array(py, depth)?;
    let d_shape: Vec<usize> = d_arr.getattr("shape")?.extract()?;
    if d_shape.len() != 2 {
        return Err(PyValueError::new_err("depth must be a 2D HxW array"));
    }
    let (h, w) = (d_shape[0], d_shape[1]);
    let depth_vec = read_f32_vec(&d_arr)?;

    let k_arr = ensure_array(py, k_mat)?;
    let k_vec = read_f64_vec(&k_arr)?;
    if k_vec.len() != 9 {
        return Err(PyValueError::new_err("k_mat must have 9 elements (3x3)"));
    }

    let t_arr = ensure_array(py, cam_to_world)?;
    let t_vec = read_f64_vec(&t_arr)?;
    if t_vec.len() != 16 {
        return Err(PyValueError::new_err("cam_to_world must have 16 elements (4x4)"));
    }
    let mut t_c2w = [0.0_f64; 16];
    t_c2w.copy_from_slice(&t_vec);

    let occ_owned: Option<(Vec<u8>, usize, usize)> = if let Some(og) = occ_grid {
        let oa = ensure_array(py, og)?;
        let osh: Vec<usize> = oa.getattr("shape")?.extract()?;
        if osh.len() == 2 {
            let vals = crate::py_array::read_u8_vec(&oa)?;
            Some((vals, osh[0], osh[1]))
        } else {
            None
        }
    } else {
        None
    };

    let s_pairs: Vec<[f64; 2]> = s_curves.into_iter().map(|(a, b)| [a, b]).collect();
    let ext_paths = external_paths.unwrap_or_default();
    let cam = CameraRef {
        depth: &depth_vec,
        width: w,
        height: h,
        fx: k_vec[0],
        fy: k_vec[4],
        cx: k_vec[2],
        cy: k_vec[5],
        t_c2w,
    };
    let hw = body_half_width_m.max(0.05);
    let results = py.detach(|| {
        let occ_ref = occ_owned.as_ref().map(|(data, rows, cols)| OccGridRef {
            data,
            rows: *rows,
            cols: *cols,
            origin_x: occ_origin_xy.0,
            origin_y: occ_origin_xy.1,
            res_m: occ_res_m,
        });
        sweep_rollouts_4state_core(
            &cam,
            occ_ref.as_ref(),
            robot_xy.0,
            robot_xy.1,
            robot_yaw,
            ground_z,
            &curvatures,
            &s_pairs,
            &ext_paths,
            max_range_m,
            step_m,
            hw,
            hit_tol_m,
        )
    });

    let mut py_out = Vec::with_capacity(results.len());
    for c in results {
        let d = pyo3::types::PyDict::new(py);
        d.set_item("shape", c.shape)?;
        d.set_item("k1", c.k1)?;
        d.set_item("k2", c.k2)?;
        d.set_item("arc_len", c.arc_len)?;
        d.set_item("verified_free_m", c.verified_free_m)?;
        d.set_item("occ_ratio", c.occ_ratio)?;
        d.set_item("oof_ratio", c.oof_ratio)?;
        d.set_item("min_clear", if c.min_clear.is_finite() { Some(c.min_clear) } else { None })?;
        d.set_item("blocked", c.blocked)?;
        d.set_item("hit_xy", if c.blocked { Some((c.hit_x, c.hit_y)) } else { None })?;
        d.set_item("hit_s", if c.blocked { Some(c.hit_s) } else { None })?;
        d.set_item("shadow_xy", if c.has_shadow { Some((c.shadow_x, c.shadow_y)) } else { None })?;
        d.set_item("goal_xy", (c.goal_x, c.goal_y))?;
        d.set_item("goal_yaw", c.goal_yaw)?;
        d.set_item("turn_cost", c.turn_cost)?;
        d.set_item("polyline_xy", c.polyline_xy)?;
        d.set_item("polyline_z", c.polyline_z)?;
        py_out.push(d.into_any().unbind());
    }
    Ok(py_out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn forward_cam(depth: &[f32], w: usize, h: usize) -> CameraRef<'_> {
        // OpenCV basis looking along +X: right = -Y, down = -Z, fwd = +X.
        let t_c2w = [
            0.0, 0.0, 1.0, 0.0, // x_w
            -1.0, 0.0, 0.0, 0.0, // y_w
            0.0, -1.0, 0.0, 0.50, // z_w
            0.0, 0.0, 0.0, 1.0,
        ];
        CameraRef {
            depth,
            width: w,
            height: h,
            fx: 160.0,
            fy: 160.0,
            cx: (w as f64) * 0.5,
            cy: (h as f64) * 0.5,
            t_c2w,
        }
    }

    #[test]
    fn open_corridor_is_free() {
        let depth = vec![6.0_f32; 320 * 180];
        let cam = forward_cam(&depth, 320, 180);
        let out = sweep_rollouts_4state_core(&cam, None, 0.0, 0.0, 0.0, 0.02, &[0.0], &[], &[], 3.0, 0.20, 0.26, 0.08);
        assert_eq!(out.len(), 1);
        assert!(!out[0].blocked);
        assert!(out[0].occ_ratio < 1e-6);
        assert!(out[0].verified_free_m >= 2.8);
    }

    #[test]
    fn foreground_occluder_marks_shadow_pocket() {
        let mut depth = vec![6.0_f32; 320 * 180];
        // Narrow foreground occluder at d = 0.35 m casts a shadow cone over s >= 0.6 m (lat_d > 0.08 m).
        for y in 40..150 {
            for x in 130..190 {
                depth[y * 320 + x] = 0.35_f32;
            }
        }
        let cam = forward_cam(&depth, 320, 180);
        let out = sweep_rollouts_4state_core(&cam, None, 0.0, 0.0, 0.0, 0.02, &[0.0], &[], &[], 3.0, 0.20, 0.26, 0.08);
        assert!(!out[0].blocked);
        assert!(out[0].occ_ratio > 0.3);
        assert!(out[0].has_shadow);
        assert!(out[0].shadow_x > 0.5 && out[0].shadow_x < 3.1);
    }

    #[test]
    fn obstacle_truncates_rollout() {
        let mut depth = vec![6.0_f32; 320 * 180];
        for y in 40..140 {
            for x in 100..220 {
                depth[y * 320 + x] = 2.0_f32;
            }
        }
        let cam = forward_cam(&depth, 320, 180);
        let out = sweep_rollouts_4state_core(&cam, None, 0.0, 0.0, 0.0, 0.02, &[0.0], &[], &[], 3.0, 0.20, 0.26, 0.08);
        assert!(out[0].blocked);
        assert!(out[0].hit_s >= 1.9 && out[0].hit_s <= 2.1);
        assert!(out[0].arc_len <= 1.75);
    }

    #[test]
    fn occ_grid_blocks_rollout() {
        let depth = vec![6.0_f32; 320 * 180];
        let cam = forward_cam(&depth, 320, 180);
        let mut grid = vec![0_u8; 40 * 40];
        // Occupy cell around (x=1.6, y=0.0) with origin=(-2,-2), res=0.20.
        let gx = ((1.6_f64 + 2.0) / 0.20).floor() as usize;
        let gy = ((0.0_f64 + 2.0) / 0.20).floor() as usize;
        grid[gy * 40 + gx] = 100;
        let occ = OccGridRef { data: &grid, rows: 40, cols: 40, origin_x: -2.0, origin_y: -2.0, res_m: 0.20 };
        let out = sweep_rollouts_4state_core(&cam, Some(&occ), 0.0, 0.0, 0.0, 0.02, &[0.0], &[], &[], 3.0, 0.20, 0.26, 0.08);
        assert!(out[0].blocked);
        assert!(out[0].arc_len < 1.5);
    }
}
