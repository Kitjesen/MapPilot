//! GNSS–LIO Relative Displacement Consistency Adaptive Covariance Inflation.
//!
//! Defends offline pose-graph optimization against sustained urban-canyon and tree-canopy
//! multipath biases where receivers continue reporting overconfident RTK Fixed standard
//! deviations (e.g., `h_std = 2–4 cm` during a sustained `25–30 cm` multipath warp).
//! Isolated outliers are already rejected by GNC Huber/Cauchy kernels, whereas sustained
//! multi-second biases overwhelm sequential LIO rigidity unless their covariance is inflated
//! prior to optimization.
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std` only, zero external crates).

#![forbid(unsafe_code)]

use crate::georef::{wrap_pi, GnssKeyframePrior};
use crate::se3::LtMapOptPose;

/// Configuration for GNSS–LIO relative consistency covariance adaptation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssAdaptiveConfig {
    /// Minimum LIO chord length (m) for pairwise relative displacement checks.
    pub min_window_span_m: f64,
    /// Primary short-range local window half-span along the LIO path (m).
    pub short_half_span_m: f64,
    /// Medium-range local window half-span along the LIO path (m) for sustained plateaus.
    pub medium_half_span_m: f64,
    /// Baseline LIO per-window translation noise floor (m).
    pub lio_noise_floor_m: f64,
    /// Expected LIO relative scale / distance error rate (m per m of path).
    pub lio_rel_drift_rate: f64,
    /// Residual local curvature allowance (rad/m) after global smooth yaw-drift unbending.
    pub lio_residual_curvature_rad_per_m: f64,
    /// Gate multiplier on expected sigma below which priors remain bit-for-bit untouched.
    pub gate_sigma: f64,
    /// Base inflation scale applied to excess residual above `gate_sigma * expected_sigma`.
    pub inflation_scale: f64,
    /// Upper cap on sustained-bias correlation boost (`sqrt(n_bad * bad_frac)`).
    pub max_correlation_boost: f64,
    /// Maximum smooth global LIO yaw-drift rate (rad/m) tested before penalizing global residuals.
    pub max_global_yaw_drift_rad_per_m: f64,
    /// Maximum global IMU gravity tilt (rad) absorbed before checking vertical Z consistency.
    pub max_global_tilt_rad: f64,
    /// Upper clamp on adapted position standard deviation (m) to preserve solver conditioning.
    pub max_sigma_m: f64,
}

impl Default for GnssAdaptiveConfig {
    fn default() -> Self {
        Self {
            min_window_span_m: 3.0,
            short_half_span_m: 12.0,
            medium_half_span_m: 25.0,
            lio_noise_floor_m: 0.015,
            lio_rel_drift_rate: 0.002,
            lio_residual_curvature_rad_per_m: 0.00012,
            gate_sigma: 2.0,
            inflation_scale: 3.0,
            max_correlation_boost: 6.0,
            max_global_yaw_drift_rad_per_m: 0.0006,
            max_global_tilt_rad: 2.5_f64.to_radians(),
            max_sigma_m: 30.0,
        }
    }
}

/// Diagnostic summary returned alongside adapted GNSS priors.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GnssAdaptiveReport {
    /// Total number of input priors.
    pub total_priors: usize,
    /// Number of valid priors evaluated against LIO poses.
    pub evaluated_priors: usize,
    /// Priors whose XY and Z covariances stayed completely untouched.
    pub clean_priors: usize,
    /// Priors whose horizontal XY covariance was inflated.
    pub inflated_xy_priors: usize,
    /// Priors whose vertical Z covariance was inflated.
    pub inflated_z_priors: usize,
    /// Priors inflated on at least one axis (XY or Z).
    pub inflated_any_priors: usize,
    /// Median local relative horizontal residual across evaluated priors (m).
    pub median_rel_residual_xy_m: f64,
    /// 95th-percentile local relative horizontal residual (m).
    pub p95_rel_residual_xy_m: f64,
    /// Median local relative vertical residual after global-tilt removal (m).
    pub median_rel_residual_z_m: f64,
    /// 95th-percentile local relative vertical residual after global-tilt removal (m).
    pub p95_rel_residual_z_m: f64,
    /// Median XY residual relative to smooth-yaw-unbent global LIO trajectory (m).
    pub median_unbent_residual_xy_m: f64,
    /// Estimated smooth global LIO yaw-drift rate (rad/m; `0.0` when rigid LIO fits best).
    pub estimated_yaw_drift_rad_per_m: f64,
    /// Estimated global IMU tilt magnitude absorbed before checking Z consistency (rad).
    pub estimated_tilt_rad: f64,
    /// Median horizontal sigma inflation factor (`sigma_xy_eff / sigma_xy_raw`, `1.0` untouched).
    pub median_inflation_xy: f64,
    /// 95th-percentile horizontal sigma inflation factor.
    pub p95_inflation_xy: f64,
    /// Maximum horizontal sigma inflation factor.
    pub max_inflation_xy: f64,
    /// Median vertical sigma inflation factor (`sigma_z_eff / sigma_z_raw`, `1.0` untouched).
    pub median_inflation_z: f64,
    /// Mission-wide minimum horizontal sigma floor applied when widespread warp was detected (m).
    pub mission_sigma_xy_floor_m: f64,
}

#[derive(Clone, Copy)]
struct Sample {
    orig_idx: usize,
    node: usize,
    lio_xy: [f64; 2],
    lio_z: f64,
    enu_xy: [f64; 2],
    enu_z: f64,
    path_s: f64,
    sigma_xy: f64,
    sigma_z: f64,
}

#[derive(Clone, Copy, Debug)]
struct Rigid2D {
    yaw: f64,
    t: [f64; 2],
}

impl Rigid2D {
    #[inline]
    fn apply(self, p: [f64; 2]) -> [f64; 2] {
        let (s, c) = self.yaw.sin_cos();
        [c * p[0] - s * p[1] + self.t[0], s * p[0] + c * p[1] + self.t[1]]
    }
}

fn sanitize_config(cfg: &GnssAdaptiveConfig) -> GnssAdaptiveConfig {
    let def = GnssAdaptiveConfig::default();
    let pos = |v: f64, fallback: f64| if v.is_finite() && v > 0.0 { v } else { fallback };
    let nonneg = |v: f64, fallback: f64| if v.is_finite() && v >= 0.0 { v } else { fallback };
    let short_half = pos(cfg.short_half_span_m, def.short_half_span_m);
    let med_half = pos(cfg.medium_half_span_m, def.medium_half_span_m).max(short_half);
    GnssAdaptiveConfig {
        min_window_span_m: pos(cfg.min_window_span_m, def.min_window_span_m),
        short_half_span_m: short_half,
        medium_half_span_m: med_half,
        lio_noise_floor_m: nonneg(cfg.lio_noise_floor_m, def.lio_noise_floor_m),
        lio_rel_drift_rate: nonneg(cfg.lio_rel_drift_rate, def.lio_rel_drift_rate),
        lio_residual_curvature_rad_per_m: nonneg(
            cfg.lio_residual_curvature_rad_per_m,
            def.lio_residual_curvature_rad_per_m,
        ),
        gate_sigma: pos(cfg.gate_sigma, def.gate_sigma),
        inflation_scale: nonneg(cfg.inflation_scale, def.inflation_scale),
        max_correlation_boost: pos(cfg.max_correlation_boost, def.max_correlation_boost).max(1.0),
        max_global_yaw_drift_rad_per_m: nonneg(
            cfg.max_global_yaw_drift_rad_per_m,
            def.max_global_yaw_drift_rad_per_m,
        ),
        max_global_tilt_rad: nonneg(cfg.max_global_tilt_rad, def.max_global_tilt_rad)
            .min(15.0_f64.to_radians()),
        max_sigma_m: pos(cfg.max_sigma_m, def.max_sigma_m).max(0.5),
    }
}

fn percentile_sorted(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = (((sorted.len() - 1) as f64) * p.clamp(0.0, 1.0)).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

fn median_of(values: &mut [f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(|a, b| a.total_cmp(b));
    values[values.len() / 2]
}

fn horizontal_span(points: &[[f64; 2]], indices: &[usize], leave_out: Option<usize>) -> f64 {
    let mut cx = 0.0;
    let mut cy = 0.0;
    let mut count = 0usize;
    for &idx in indices {
        if leave_out == Some(idx) {
            continue;
        }
        cx += points[idx][0];
        cy += points[idx][1];
        count += 1;
    }
    if count < 2 {
        return 0.0;
    }
    cx /= count as f64;
    cy /= count as f64;
    let mut max_r2 = 0.0_f64;
    for &idx in indices {
        if leave_out == Some(idx) {
            continue;
        }
        let dx = points[idx][0] - cx;
        let dy = points[idx][1] - cy;
        max_r2 = max_r2.max(dx * dx + dy * dy);
    }
    // Twice the centroid radius bounds diameter within [r, 2r]; good span proxy.
    2.0 * max_r2.sqrt()
}

/// Closed-form 2D Kabsch alignment with 2-stage Cauchy IRLS (equal initial geometric
/// weights so overconfident biased priors cannot dominate consensus).
fn fit_robust_2d_rigid(
    enu_xy: &[[f64; 2]],
    lio_xy: &[[f64; 2]],
    indices: &[usize],
    leave_out: Option<usize>,
    cauchy_delta_m: f64,
) -> Option<Rigid2D> {
    let active: Vec<usize> = indices
        .iter()
        .copied()
        .filter(|&i| leave_out != Some(i))
        .collect();
    if active.len() < 2 || horizontal_span(lio_xy, &active, None) < 2.0 {
        return None;
    }

    let mut weights = vec![1.0_f64; active.len()];
    let mut tf = Rigid2D {
        yaw: 0.0,
        t: [0.0, 0.0],
    };
    let coarse_delta = (cauchy_delta_m * 3.0).max(0.75);

    for iter in 0..7 {
        let w_sum: f64 = weights.iter().sum();
        if !w_sum.is_finite() || w_sum <= 1e-12 {
            return None;
        }
        let (mut ce_x, mut ce_y, mut cl_x, mut cl_y) = (0.0, 0.0, 0.0, 0.0);
        for (&idx, &w) in active.iter().zip(weights.iter()) {
            ce_x += w * enu_xy[idx][0];
            ce_y += w * enu_xy[idx][1];
            cl_x += w * lio_xy[idx][0];
            cl_y += w * lio_xy[idx][1];
        }
        ce_x /= w_sum;
        ce_y /= w_sum;
        cl_x /= w_sum;
        cl_y /= w_sum;

        let mut c_den = 0.0;
        let mut s_num = 0.0;
        for (&idx, &w) in active.iter().zip(weights.iter()) {
            let ex = enu_xy[idx][0] - ce_x;
            let ey = enu_xy[idx][1] - ce_y;
            let lx = lio_xy[idx][0] - cl_x;
            let ly = lio_xy[idx][1] - cl_y;
            c_den += w * (ex * lx + ey * ly);
            s_num += w * (ex * ly - ey * lx);
        }
        if s_num.hypot(c_den) <= 1e-12 {
            return None;
        }
        let yaw = s_num.atan2(c_den);
        let (sy, cy) = yaw.sin_cos();
        tf = Rigid2D {
            yaw: wrap_pi(yaw),
            t: [
                cl_x - (cy * ce_x - sy * ce_y),
                cl_y - (sy * ce_x + cy * ce_y),
            ],
        };

        let delta = if iter < 3 { coarse_delta } else { cauchy_delta_m };
        let inv_d2 = 1.0 / (delta * delta).max(1e-6);
        for (slot, &idx) in weights.iter_mut().zip(active.iter()) {
            let mapped = tf.apply(enu_xy[idx]);
            let r2 = (mapped[0] - lio_xy[idx][0]).powi(2) + (mapped[1] - lio_xy[idx][1]).powi(2);
            *slot = 1.0 / (1.0 + r2 * inv_d2);
        }
    }

    if tf.yaw.is_finite() && tf.t[0].is_finite() && tf.t[1].is_finite() {
        Some(tf)
    } else {
        None
    }
}

/// Unbends the horizontal LIO trajectory by constant yaw-drift rate `kappa` (rad/m)
/// integrated along cumulative arc length `cum_path`.
fn unbend_sample_lio_xy(
    poses: &[LtMapOptPose],
    cum_path: &[f64],
    samples: &[Sample],
    kappa: f64,
) -> Vec<[f64; 2]> {
    if kappa.abs() <= 1e-12 || samples.is_empty() {
        return samples.iter().map(|s| s.lio_xy).collect();
    }
    let min_node = samples.first().map(|s| s.node).unwrap_or(0);
    let max_node = samples.last().map(|s| s.node).unwrap_or(0);
    let s_origin = cum_path[min_node];
    let mut unbent_nodes = vec![[0.0; 2]; max_node - min_node + 1];
    unbent_nodes[0] = [poses[min_node].x, poses[min_node].y];
    for node in (min_node + 1)..=max_node {
        let dx = poses[node].x - poses[node - 1].x;
        let dy = poses[node].y - poses[node - 1].y;
        let s_mid = 0.5 * (cum_path[node - 1] + cum_path[node]) - s_origin;
        let (sn, cs) = (kappa * s_mid).sin_cos();
        let prev = unbent_nodes[node - 1 - min_node];
        unbent_nodes[node - min_node] = [
            prev[0] + cs * dx - sn * dy,
            prev[1] + sn * dx + cs * dy,
        ];
    }
    samples
        .iter()
        .map(|s| unbent_nodes[s.node - min_node])
        .collect()
}

/// Tests whether a smooth constant global LIO yaw-drift rate `kappa` cleanly explains
/// global GNSS–LIO residuals (distinguishing smooth 200 m / 1 km LIO yaw drift from
/// non-smooth urban-canyon multipath warps).
fn estimate_smooth_yaw_drift(
    poses: &[LtMapOptPose],
    cum_path: &[f64],
    samples: &[Sample],
    enu_xy: &[[f64; 2]],
    config: &GnssAdaptiveConfig,
) -> Option<(f64, Vec<[f64; 2]>, Rigid2D, Vec<f64>)> {
    let v = samples.len();
    let all_idx: Vec<usize> = (0..v).collect();
    let raw_lio_xy: Vec<[f64; 2]> = samples.iter().map(|s| s.lio_xy).collect();

    let score_kappa = |kappa: f64| -> Option<(Vec<[f64; 2]>, Rigid2D, Vec<f64>, f64)> {
        let lio_xy = unbend_sample_lio_xy(poses, cum_path, samples, kappa);
        let tf = fit_robust_2d_rigid(enu_xy, &lio_xy, &all_idx, None, 0.30)?;
        let delta2 = 0.30_f64 * 0.30_f64;
        let mut res = Vec::with_capacity(v);
        let mut loss = 0.0;
        for i in 0..v {
            let m = tf.apply(enu_xy[i]);
            let r = (m[0] - lio_xy[i][0]).hypot(m[1] - lio_xy[i][1]);
            res.push(r);
            loss += (1.0 + (r * r) / delta2).ln();
        }
        Some((lio_xy, tf, res, loss))
    };

    let (_, tf0, res0, loss0) = score_kappa(0.0)?;
    let mut sorted0 = res0.clone();
    let med0 = median_of(&mut sorted0);

    let total_path = samples.last()?.path_s - samples.first()?.path_s;
    let kmax = config.max_global_yaw_drift_rad_per_m;
    if total_path < 50.0 || kmax <= 1e-9 || med0 <= 0.05 {
        return Some((0.0, raw_lio_xy, tf0, res0));
    }

    // Coarse 17-point grid + 10 golden-section steps over [-kmax, +kmax].
    const GRID_HALF: isize = 8;
    let step = kmax / (GRID_HALF as f64);
    let mut best_k = 0.0_f64;
    let mut best_loss = loss0;
    for g in -GRID_HALF..=GRID_HALF {
        if g == 0 {
            continue;
        }
        let k = (g as f64) * step;
        if let Some((_, _, _, loss)) = score_kappa(k) {
            if loss < best_loss {
                best_loss = loss;
                best_k = k;
            }
        }
    }

    let mut lo = (best_k - step).max(-kmax);
    let mut hi = (best_k + step).min(kmax);
    let phi = 0.5 * (5.0_f64.sqrt() - 1.0);
    let mut x1 = hi - phi * (hi - lo);
    let mut x2 = lo + phi * (hi - lo);
    let mut f1 = score_kappa(x1).map(|t| t.3).unwrap_or(f64::INFINITY);
    let mut f2 = score_kappa(x2).map(|t| t.3).unwrap_or(f64::INFINITY);
    for _ in 0..10 {
        if f1 < f2 {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - phi * (hi - lo);
            f1 = score_kappa(x1).map(|t| t.3).unwrap_or(f64::INFINITY);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + phi * (hi - lo);
            f2 = score_kappa(x2).map(|t| t.3).unwrap_or(f64::INFINITY);
        }
    }
    let cand_k = 0.5 * (lo + hi);
    let Some((lio_best, tf_best, res_best, _)) = score_kappa(cand_k) else {
        return Some((0.0, raw_lio_xy, tf0, res0));
    };

    let mut sorted_best = res_best.clone();
    sorted_best.sort_by(|a, b| a.total_cmp(b));
    let med_best = percentile_sorted(&sorted_best, 0.50);
    let p75_best = percentile_sorted(&sorted_best, 0.75);

    let mut sigmas: Vec<f64> = samples.iter().map(|s| s.sigma_xy).collect();
    let med_sigma = median_of(&mut sigmas);

    // Accept smooth yaw-drift unbending only when it collapses residuals into a genuinely
    // clean band (preventing constant-curvature overfitting of noisy urban-canyon warps).
    if med_best < 0.55 * med0
        && med_best <= (2.5 * med_sigma).max(0.08)
        && p75_best <= (4.0 * med_sigma).max(0.15)
    {
        Some((cand_k, lio_best, tf_best, res_best))
    } else {
        Some((0.0, raw_lio_xy, tf0, res0))
    }
}

fn window_range(
    samples: &[Sample],
    center: usize,
    half_span_m: f64,
    min_count: usize,
    max_expand_m: f64,
) -> (usize, usize) {
    let n = samples.len();
    let s0 = samples[center].path_s;
    let mut lo = center;
    while lo > 0 && (s0 - samples[lo - 1].path_s) <= half_span_m {
        lo -= 1;
    }
    let mut hi = center;
    while hi + 1 < n && (samples[hi + 1].path_s - s0) <= half_span_m {
        hi += 1;
    }
    while (hi - lo + 1) < min_count {
        let can_left = lo > 0
            && (s0 - samples[lo - 1].path_s) <= max_expand_m
            && ((hi - lo + 1) < 3 || (samples[lo].path_s - samples[lo - 1].path_s) <= 15.0);
        let can_right = hi + 1 < n
            && (samples[hi + 1].path_s - s0) <= max_expand_m
            && ((hi - lo + 1) < 3 || (samples[hi + 1].path_s - samples[hi].path_s) <= 15.0);
        match (can_left, can_right) {
            (true, true) => {
                if (s0 - samples[lo - 1].path_s) <= (samples[hi + 1].path_s - s0) {
                    lo -= 1;
                } else {
                    hi += 1;
                }
            }
            (true, false) => lo -= 1,
            (false, true) => hi += 1,
            (false, false) => break,
        }
    }
    (lo, hi)
}

fn subsample_window(lo: usize, hi: usize, center: usize, max_samples: usize) -> Vec<usize> {
    let count = hi - lo + 1;
    if count <= max_samples {
        return (lo..=hi).collect();
    }
    let stride = ((count + max_samples - 1) / max_samples).max(1);
    let mut out = Vec::with_capacity(max_samples + 2);
    let mut idx = lo;
    while idx <= hi {
        out.push(idx);
        idx += stride;
    }
    if *out.last().unwrap_or(&lo) != hi {
        out.push(hi);
    }
    if !out.contains(&center) {
        out.push(center);
        out.sort_unstable();
    }
    out
}

/// Evaluates local horizontal consistency at sample `u` across window `[lo, hi]`:
/// leave-one-out local 2D rigid residual, rotation-invariant chord-length inconsistency,
/// and local-yaw-aligned relative displacement vector inconsistency.
fn eval_local_window_xy(
    samples: &[Sample],
    enu_xy: &[[f64; 2]],
    lio_xy: &[[f64; 2]],
    u: usize,
    lo: usize,
    hi: usize,
    min_pair_chord_m: f64,
    config: &GnssAdaptiveConfig,
) -> (Option<f64>, f64, f64) {
    let win = subsample_window(lo, hi, u, 32);
    if win.len() < 3 {
        return (None, 0.0, 0.0);
    }

    let leave_out = if win.len() >= 5 { Some(u) } else { None };
    let local_tf = fit_robust_2d_rigid(enu_xy, lio_xy, &win, leave_out, 0.25);

    let span_s = (samples[hi].path_s - samples[lo].path_s).max(0.0);
    let mut win_sigmas: Vec<f64> = win
        .iter()
        .filter(|&&i| i != u)
        .map(|&i| samples[i].sigma_xy)
        .collect();
    let med_win_sigma = if win_sigmas.is_empty() {
        samples[u].sigma_xy
    } else {
        median_of(&mut win_sigmas)
    };

    let mut excess_fit = 0.0_f64;
    let mut rep_res = 0.0_f64;
    if let Some(tf) = local_tf {
        let mapped = tf.apply(enu_xy[u]);
        let r_fit = (mapped[0] - lio_xy[u][0]).hypot(mapped[1] - lio_xy[u][1]);
        let lio_term = config.lio_noise_floor_m
            + config.lio_rel_drift_rate * (0.5 * span_s)
            + (config.lio_residual_curvature_rad_per_m * span_s * span_s) / 16.0;
        let sigma_exp_fit = (samples[u].sigma_xy * samples[u].sigma_xy
            + 0.5 * med_win_sigma * med_win_sigma
            + lio_term * lio_term)
            .sqrt();
        excess_fit = (r_fit - config.gate_sigma * sigma_exp_fit).max(0.0);
        rep_res = r_fit;
    }

    let mut chord_excesses = Vec::with_capacity(win.len());
    let mut vec_excesses = Vec::with_capacity(win.len());
    let mut chord_residuals = Vec::with_capacity(win.len());
    let rot_sc = local_tf.map(|tf| tf.yaw.sin_cos());

    for &v in &win {
        if v == u {
            continue;
        }
        let dlx = lio_xy[v][0] - lio_xy[u][0];
        let dly = lio_xy[v][1] - lio_xy[u][1];
        let l_lio = dlx.hypot(dly);
        if l_lio < min_pair_chord_m {
            continue;
        }
        let dex = enu_xy[v][0] - enu_xy[u][0];
        let dey = enu_xy[v][1] - enu_xy[u][1];
        let l_gnss = dex.hypot(dey);
        let ds = (samples[v].path_s - samples[u].path_s).abs();

        // Rotation-invariant chord-length inconsistency (immune to LIO yaw drift).
        let r_chord = (l_gnss - l_lio).abs();
        let lio_chord = config.lio_noise_floor_m + config.lio_rel_drift_rate * ds;
        let sigma_chord = (samples[u].sigma_xy * samples[u].sigma_xy
            + samples[v].sigma_xy * samples[v].sigma_xy
            + lio_chord * lio_chord)
            .sqrt();
        chord_residuals.push(r_chord);
        chord_excesses.push((r_chord - config.gate_sigma * sigma_chord).max(0.0));

        // Local-yaw-aligned vector inconsistency (catches transverse warps).
        if let Some((sy, cy)) = rot_sc {
            let rx = cy * dex - sy * dey;
            let ry = sy * dex + cy * dey;
            let r_vec = (rx - dlx).hypot(ry - dly);
            let lio_vec =
                lio_chord + (config.lio_residual_curvature_rad_per_m * ds * ds) / 16.0;
            let sigma_vec = (samples[u].sigma_xy * samples[u].sigma_xy
                + samples[v].sigma_xy * samples[v].sigma_xy
                + lio_vec * lio_vec)
                .sqrt();
            vec_excesses.push((r_vec - config.gate_sigma * sigma_vec).max(0.0));
        }
    }

    let med_chord_excess = median_of(&mut chord_excesses);
    let med_vec_excess = median_of(&mut vec_excesses);
    let med_chord_res = median_of(&mut chord_residuals);
    rep_res = rep_res.max(med_chord_res);

    let max_excess = excess_fit.max(med_chord_excess).max(med_vec_excess);
    (local_tf.map(|tf| tf.yaw), max_excess, rep_res)
}

fn solve_3x3(a: &[[f64; 3]; 3], b: &[f64; 3]) -> Option<[f64; 3]> {
    let mut m = [
        [a[0][0], a[0][1], a[0][2], b[0]],
        [a[1][0], a[1][1], a[1][2], b[1]],
        [a[2][0], a[2][1], a[2][2], b[2]],
    ];
    for col in 0..3 {
        let mut piv = col;
        for r in (col + 1)..3 {
            if m[r][col].abs() > m[piv][col].abs() {
                piv = r;
            }
        }
        if !m[piv][col].is_finite() || m[piv][col].abs() < 1e-12 {
            return None;
        }
        if piv != col {
            m.swap(col, piv);
        }
        let diag = m[col][col];
        for r in (col + 1)..3 {
            let f = m[r][col] / diag;
            for c in col..4 {
                m[r][c] -= f * m[col][c];
            }
        }
    }
    let mut x = [0.0; 3];
    for r in (0..3).rev() {
        let mut sum = m[r][3];
        for c in (r + 1)..3 {
            sum -= m[r][c] * x[c];
        }
        let val = sum / m[r][r];
        if !val.is_finite() {
            return None;
        }
        x[r] = val;
    }
    Some(x)
}

/// Fits a bounded global small-tilt plane `enu_z - lio_z ~= c0 + gx*(x-cx) + gy*(y-cy)`
/// so constant geoid offsets and initial IMU gravity tilt (up to `max_tilt_rad`) do not
/// falsely trigger vertical Z covariance inflation.
fn detilt_z_residuals(samples: &[Sample], max_tilt_rad: f64) -> (Vec<f64>, f64) {
    let n = samples.len();
    if n == 0 {
        return (Vec::new(), 0.0);
    }
    let inv_n = 1.0 / (n as f64);
    let cx: f64 = samples.iter().map(|s| s.lio_xy[0]).sum::<f64>() * inv_n;
    let cy: f64 = samples.iter().map(|s| s.lio_xy[1]).sum::<f64>() * inv_n;

    let mut raw_dz: Vec<f64> = samples.iter().map(|s| s.enu_z - s.lio_z).collect();
    let mut c0 = median_of(&mut raw_dz.clone());
    let mut gx = 0.0_f64;
    let mut gy = 0.0_f64;

    if n >= 4 && max_tilt_rad > 1e-6 {
        let mut weights = vec![1.0_f64; n];
        let max_sin = max_tilt_rad.sin();
        for iter in 0..6 {
            let mut ata = [[0.0_f64; 3]; 3];
            let mut atb = [0.0_f64; 3];
            for (i, s) in samples.iter().enumerate() {
                let w = weights[i];
                let row = [1.0, s.lio_xy[0] - cx, s.lio_xy[1] - cy];
                let z = raw_dz[i];
                for r in 0..3 {
                    atb[r] += w * row[r] * z;
                    for c in 0..3 {
                        ata[r][c] += w * row[r] * row[c];
                    }
                }
            }
            // Small slope ridge handles 1D straight trajectories cleanly without singularity.
            ata[0][0] += 1e-9;
            ata[1][1] += 4.0;
            ata[2][2] += 4.0;
            if let Some(sol) = solve_3x3(&ata, &atb) {
                c0 = sol[0];
                gx = sol[1];
                gy = sol[2];
                let g_norm = gx.hypot(gy);
                if g_norm > max_sin && g_norm > 1e-12 {
                    let scale = max_sin / g_norm;
                    gx *= scale;
                    gy *= scale;
                }
            } else {
                break;
            }
            let delta = if iter < 2 { 0.75 } else { 0.25 };
            let inv_d2 = 1.0 / (delta * delta);
            for (i, s) in samples.iter().enumerate() {
                let pred = c0 + gx * (s.lio_xy[0] - cx) + gy * (s.lio_xy[1] - cy);
                let err = raw_dz[i] - pred;
                weights[i] = 1.0 / (1.0 + err * err * inv_d2);
            }
        }
        // Re-center constant offset with robust median after clamping tilt.
        let mut shifted: Vec<f64> = samples
            .iter()
            .enumerate()
            .map(|(i, s)| raw_dz[i] - (gx * (s.lio_xy[0] - cx) + gy * (s.lio_xy[1] - cy)))
            .collect();
        c0 = median_of(&mut shifted);
    }

    for (i, s) in samples.iter().enumerate() {
        raw_dz[i] -= c0 + gx * (s.lio_xy[0] - cx) + gy * (s.lio_xy[1] - cy);
    }
    let est_tilt = gx.hypot(gy).clamp(0.0, 1.0).asin();
    (raw_dz, est_tilt)
}

/// Adapts per-keyframe GNSS position covariances using multi-scale GNSS–LIO relative
/// displacement consistency while keeping clean open-sky RTK priors untouched and
/// preserving long-range smooth LIO yaw-drift and IMU-tilt correction.
pub fn adapt_gnss_priors_by_lio_consistency(
    poses: &[LtMapOptPose],
    priors: &[GnssKeyframePrior],
    config: &GnssAdaptiveConfig,
) -> (Vec<GnssKeyframePrior>, GnssAdaptiveReport) {
    let cfg = sanitize_config(config);
    let mut adapted = priors.to_vec();
    let mut report = GnssAdaptiveReport {
        total_priors: priors.len(),
        median_inflation_xy: 1.0,
        p95_inflation_xy: 1.0,
        max_inflation_xy: 1.0,
        median_inflation_z: 1.0,
        ..GnssAdaptiveReport::default()
    };
    if poses.len() < 2 || priors.is_empty() {
        return (adapted, report);
    }

    // Cumulative 2D horizontal path length along all LIO poses (exact across GNSS outages).
    let mut cum_path = vec![0.0_f64; poses.len()];
    for i in 1..poses.len() {
        let ds = (poses[i].x - poses[i - 1].x).hypot(poses[i].y - poses[i - 1].y);
        cum_path[i] = cum_path[i - 1] + if ds.is_finite() { ds } else { 0.0 };
    }

    let mut samples: Vec<Sample> = Vec::with_capacity(priors.len());
    for (orig_idx, p) in priors.iter().enumerate() {
        if p.node_index >= poses.len()
            || !p.enu_xyz.iter().all(|v| v.is_finite())
            || !p.pos_info.iter().all(|v| v.is_finite())
            || p.pos_info[0] <= 0.0
            || p.pos_info[1] <= 0.0
        {
            continue;
        }
        let pose = poses[p.node_index];
        if !pose.x.is_finite() || !pose.y.is_finite() || !pose.z.is_finite() {
            continue;
        }
        let avg_info_xy = 0.5 * (p.pos_info[0] + p.pos_info[1]);
        let sigma_xy = (1.0 / avg_info_xy).sqrt();
        let sigma_z = if p.pos_info[2] > 0.0 {
            (1.0 / p.pos_info[2]).sqrt()
        } else {
            0.0
        };
        samples.push(Sample {
            orig_idx,
            node: p.node_index,
            lio_xy: [pose.x, pose.y],
            lio_z: pose.z,
            enu_xy: [p.enu_xyz[0], p.enu_xyz[1]],
            enu_z: p.enu_xyz[2],
            path_s: cum_path[p.node_index],
            sigma_xy,
            sigma_z,
        });
    }
    samples.sort_by_key(|s| s.node);
    let v = samples.len();
    report.evaluated_priors = v;
    if v < 4 {
        report.clean_priors = v;
        return (adapted, report);
    }

    let enu_xy: Vec<[f64; 2]> = samples.iter().map(|s| s.enu_xy).collect();
    let Some((est_kappa, unbent_xy, tf_glob, r_unbent_xy)) =
        estimate_smooth_yaw_drift(poses, &cum_path, &samples, &enu_xy, &cfg)
    else {
        report.clean_priors = v;
        return (adapted, report);
    };
    report.estimated_yaw_drift_rad_per_m = est_kappa;

    let inv_v = 1.0 / (v as f64);
    let cent_x: f64 = unbent_xy.iter().map(|p| p[0]).sum::<f64>() * inv_v;
    let cent_y: f64 = unbent_xy.iter().map(|p| p[1]).sum::<f64>() * inv_v;
    let mut r_traj = 0.0_f64;
    let mut d_cent = Vec::with_capacity(v);
    for p in &unbent_xy {
        let d = (p[0] - cent_x).hypot(p[1] - cent_y);
        d_cent.push(d);
        r_traj = r_traj.max(d);
    }

    // Stage 1: multi-scale local relative horizontal consistency + local yaw extraction.
    let mut short_ranges = Vec::with_capacity(v);
    let mut med_ranges = Vec::with_capacity(v);
    let mut local_excess_xy = vec![0.0_f64; v];
    let mut local_rel_res_xy = vec![0.0_f64; v];
    let mut local_yaw: Vec<Option<f64>> = vec![None; v];
    let med_min_chord = (2.0 * cfg.min_window_span_m).max(6.0);

    for u in 0..v {
        let s_rng = window_range(
            &samples,
            u,
            cfg.short_half_span_m,
            5,
            cfg.medium_half_span_m,
        );
        let m_rng = window_range(
            &samples,
            u,
            cfg.medium_half_span_m,
            6,
            cfg.medium_half_span_m * 1.5,
        );
        short_ranges.push(s_rng);
        med_ranges.push(m_rng);

        let (yaw_s, ex_s, rep_s) = eval_local_window_xy(
            &samples,
            &enu_xy,
            &unbent_xy,
            u,
            s_rng.0,
            s_rng.1,
            cfg.min_window_span_m,
            &cfg,
        );
        let (yaw_m, ex_m, _) = if (m_rng.1 - m_rng.0) > (s_rng.1 - s_rng.0) {
            eval_local_window_xy(
                &samples,
                &enu_xy,
                &unbent_xy,
                u,
                m_rng.0,
                m_rng.1,
                med_min_chord,
                &cfg,
            )
        } else {
            (None, 0.0, 0.0)
        };
        local_excess_xy[u] = ex_s.max(ex_m);
        local_rel_res_xy[u] = rep_s;
        local_yaw[u] = yaw_s.or(yaw_m);
    }

    let mut sorted_raw_sigma: Vec<f64> = samples.iter().map(|s| s.sigma_xy).collect();
    let med_raw_sigma_xy = median_of(&mut sorted_raw_sigma);
    let mut sorted_raw_sigma_z: Vec<f64> = samples
        .iter()
        .filter(|s| s.sigma_z > 0.0)
        .map(|s| s.sigma_z)
        .collect();
    let med_raw_sigma_z = median_of(&mut sorted_raw_sigma_z);

    // Stage 2: global non-yaw-explained sustained-bias detection (catches long parallel
    // multipath plateaus without touching real smooth or piecewise LIO yaw drift).
    // Cap per-prior gate sigma near the clean open-sky mission floor so degraded canopy
    // priors never get a wider free pass to contradict LIO.
    let mut excess_xy = vec![0.0_f64; v];
    for u in 0..v {
        let yaw_env = match local_yaw[u] {
            Some(yl) => wrap_pi(yl - tf_glob.yaw).abs() * d_cent[u].max(0.35 * r_traj),
            None => 0.0,
        };
        let r_unexplained = (r_unbent_xy[u] - 1.5 * yaw_env).max(0.0);
        let eff_sxy = if med_raw_sigma_xy > 0.0 {
            samples[u].sigma_xy.min(med_raw_sigma_xy * 1.15)
        } else {
            samples[u].sigma_xy
        };
        let sigma_exp_glob = eff_sxy.hypot(cfg.lio_noise_floor_m + 0.0015 * d_cent[u]);
        let glob_excess = (r_unexplained - cfg.gate_sigma * sigma_exp_glob).max(0.0);
        excess_xy[u] = local_excess_xy[u].max(glob_excess);
    }

    // Prefix sum of XY-inconsistent priors for O(1) correlated-run boost lookup.
    let mut bad_xy_prefix = vec![0usize; v + 1];
    for u in 0..v {
        bad_xy_prefix[u + 1] = bad_xy_prefix[u] + usize::from(excess_xy[u] > 0.0);
    }
    let mission_bad_frac_xy = (bad_xy_prefix[v] as f64) * inv_v;

    let mut sorted_unbent = r_unbent_xy.clone();
    sorted_unbent.sort_by(|a, b| a.total_cmp(b));
    let med_unbent_xy = percentile_sorted(&sorted_unbent, 0.50);
    report.median_unbent_residual_xy_m = med_unbent_xy;

    // Apply a conservative mission-wide XY sigma floor only when widespread multipath
    // shows the receiver's reported h_std is systematically overconfident across the mission.
    let mission_floor_xy = if v >= 10
        && mission_bad_frac_xy >= 0.40
        && med_unbent_xy > cfg.gate_sigma * med_raw_sigma_xy.hypot(cfg.lio_noise_floor_m)
    {
        (cfg.inflation_scale * med_unbent_xy).clamp(0.0, cfg.max_sigma_m)
    } else {
        0.0
    };
    report.mission_sigma_xy_floor_m = mission_floor_xy;

    // Stage 3: vertical Z consistency after removing constant offset and bounded global IMU tilt.
    let (detilted_dz, est_tilt) = detilt_z_residuals(&samples, cfg.max_global_tilt_rad);
    report.estimated_tilt_rad = est_tilt;

    let mut excess_z = vec![0.0_f64; v];
    let mut local_rel_res_z = vec![0.0_f64; v];
    for u in 0..v {
        if samples[u].sigma_z <= 0.0 {
            continue;
        }
        let eff_sz_u = if med_raw_sigma_z > 0.0 {
            samples[u].sigma_z.min(med_raw_sigma_z * 1.15)
        } else {
            samples[u].sigma_z
        };
        let (lo, hi) = short_ranges[u];
        let win = subsample_window(lo, hi, u, 32);
        let mut pair_res = Vec::with_capacity(win.len());
        let mut pair_ex = Vec::with_capacity(win.len());
        for &nb in &win {
            if nb == u || samples[nb].sigma_z <= 0.0 {
                continue;
            }
            let eff_sz_nb = if med_raw_sigma_z > 0.0 {
                samples[nb].sigma_z.min(med_raw_sigma_z * 1.15)
            } else {
                samples[nb].sigma_z
            };
            let ds = (samples[nb].path_s - samples[u].path_s).abs();
            let rz = (detilted_dz[u] - detilted_dz[nb]).abs();
            let lio_z = cfg.lio_noise_floor_m + cfg.lio_rel_drift_rate * ds;
            let sz_exp =
                (eff_sz_u * eff_sz_u + eff_sz_nb * eff_sz_nb + lio_z * lio_z).sqrt();
            pair_res.push(rz);
            pair_ex.push((rz - cfg.gate_sigma * sz_exp).max(0.0));
        }
        let med_pair_res = median_of(&mut pair_res);
        let med_pair_ex = median_of(&mut pair_ex);
        let sz_glob = eff_sz_u.hypot(cfg.lio_noise_floor_m + 0.0008 * d_cent[u]);
        let glob_ex = (detilted_dz[u].abs() - cfg.gate_sigma * sz_glob).max(0.0);
        local_rel_res_z[u] = med_pair_res.max(detilted_dz[u].abs());
        excess_z[u] = med_pair_ex.max(glob_ex);
    }

    // Stage 3.5: isolated short-span canopy/multipath burst detection.
    // Brief GNSS bursts (< 15 m span) separated by > 15 m outages cannot form reliable local
    // yaw chords; if a degraded burst exhibits severe internal Z/XY instability or jumps away
    // from an adjacent cleaner cluster, inflate the entire correlated burst together.
    let mut bad_burst_size = vec![0usize; v];
    if v >= 8 {
        let mut clusters: Vec<(usize, usize)> = Vec::new();
        let mut c_start = 0usize;
        for i in 1..v {
            if samples[i].path_s - samples[i - 1].path_s > 15.0 {
                clusters.push((c_start, i));
                c_start = i;
            }
        }
        clusters.push((c_start, v));

        for (ci, &(c0, c1)) in clusters.iter().enumerate() {
            let m = c1 - c0;
            if m < 2 || m * 4 >= v {
                continue;
            }
            let span_s = (samples[c1 - 1].path_s - samples[c0].path_s).max(0.0);
            if span_s >= 15.0 {
                continue;
            }
            let mut c_sxy: Vec<f64> = (c0..c1).map(|i| samples[i].sigma_xy).collect();
            let mut c_sz: Vec<f64> = (c0..c1)
                .filter(|&i| samples[i].sigma_z > 0.0)
                .map(|i| samples[i].sigma_z)
                .collect();
            let med_c_sxy = median_of(&mut c_sxy);
            let med_c_sz = median_of(&mut c_sz);
            let sigma_degraded = (med_raw_sigma_xy > 0.0 && med_c_sxy > 1.25 * med_raw_sigma_xy)
                || (med_raw_sigma_z > 0.0 && med_c_sz > 1.25 * med_raw_sigma_z);

            let (mut z_min, mut z_max) = (f64::INFINITY, f64::NEG_INFINITY);
            for i in c0..c1 {
                if samples[i].sigma_z > 0.0 {
                    z_min = z_min.min(detilted_dz[i]);
                    z_max = z_max.max(detilted_dz[i]);
                }
            }
            let z_spread = if z_max >= z_min { z_max - z_min } else { 0.0 };
            let z_exp_rng = 3.0
                * med_raw_sigma_z
                    .max(0.02)
                    .hypot(cfg.lio_noise_floor_m + cfg.lio_rel_drift_rate * span_s);
            let z_jitter_ex = (z_spread - z_exp_rng).max(0.0);

            let mut xy_max_ex = 0.0_f64;
            for a in c0..c1 {
                for b in (a + 1)..c1 {
                    let dl = (samples[b].lio_xy[0] - samples[a].lio_xy[0])
                        .hypot(samples[b].lio_xy[1] - samples[a].lio_xy[1]);
                    let dg = (enu_xy[b][0] - enu_xy[a][0]).hypot(enu_xy[b][1] - enu_xy[a][1]);
                    let ds = (samples[b].path_s - samples[a].path_s).abs();
                    let xy_exp = 3.0
                        * (std::f64::consts::SQRT_2 * med_raw_sigma_xy.max(0.015))
                            .hypot(cfg.lio_noise_floor_m + cfg.lio_rel_drift_rate * ds);
                    xy_max_ex = xy_max_ex.max(((dg - dl).abs() - xy_exp).max(0.0));
                }
            }

            // Compare against nearest cleaner neighboring cluster within 60 m path gap.
            let mut cross_xy_ex = 0.0_f64;
            let mut cross_z_ex = 0.0_f64;
            let (s_y, c_y) = tf_glob.yaw.sin_cos();
            let centroid = |a: usize, b: usize| -> ([f64; 2], [f64; 2], f64) {
                let cnt = (b - a) as f64;
                let (mut ex, mut ey, mut lx, mut ly) = (0.0, 0.0, 0.0, 0.0);
                let mut dzs = Vec::with_capacity(b - a);
                for k in a..b {
                    ex += enu_xy[k][0];
                    ey += enu_xy[k][1];
                    lx += unbent_xy[k][0];
                    ly += unbent_xy[k][1];
                    dzs.push(detilted_dz[k]);
                }
                ([ex / cnt, ey / cnt], [lx / cnt, ly / cnt], median_of(&mut dzs))
            };
            let (c_enu, c_lio, c_dz) = centroid(c0, c1);
            for nb_ci in [ci.checked_sub(1), (ci + 1 < clusters.len()).then_some(ci + 1)]
                .into_iter()
                .flatten()
            {
                let (n0, n1) = clusters[nb_ci];
                let gap = if nb_ci < ci {
                    samples[c0].path_s - samples[n1 - 1].path_s
                } else {
                    samples[n0].path_s - samples[c1 - 1].path_s
                };
                if gap > 60.0 {
                    continue;
                }
                let mut nb_sxy: Vec<f64> = (n0..n1).map(|i| samples[i].sigma_xy).collect();
                let nb_cleaner = (n1 - n0) >= 2 * m || median_of(&mut nb_sxy) < 0.85 * med_c_sxy;
                if !nb_cleaner {
                    continue;
                }
                let (sub0, sub1) = if nb_ci < ci {
                    (n1.saturating_sub(10).max(n0), n1)
                } else {
                    (n0, (n0 + 10).min(n1))
                };
                let (n_enu, n_lio, n_dz) = centroid(sub0, sub1);
                let de = [c_enu[0] - n_enu[0], c_enu[1] - n_enu[1]];
                let dl = [c_lio[0] - n_lio[0], c_lio[1] - n_lio[1]];
                let r_de = [c_y * de[0] - s_y * de[1], s_y * de[0] + c_y * de[1]];
                let vec_d = (r_de[0] - dl[0]).hypot(r_de[1] - dl[1]);
                let xy_tol = cfg.gate_sigma
                    * med_raw_sigma_xy
                        .max(0.015)
                        .hypot(cfg.lio_noise_floor_m + 0.004 * gap);
                cross_xy_ex = cross_xy_ex.max((vec_d - xy_tol).max(0.0));

                if med_raw_sigma_z > 0.0 {
                    let dz_d = (c_dz - n_dz).abs();
                    let z_tol = cfg.gate_sigma
                        * med_raw_sigma_z
                            .hypot(cfg.lio_noise_floor_m + 0.003 * gap);
                    cross_z_ex = cross_z_ex.max((dz_d - z_tol).max(0.0));
                }
            }

            let burst_unstable =
                z_jitter_ex > 0.0 || (sigma_degraded && (xy_max_ex > 0.0 || cross_xy_ex > 0.0 || cross_z_ex > 0.0));
            if burst_unstable {
                let burst_xy = xy_max_ex
                    .max(cross_xy_ex)
                    .max(if sigma_degraded { 0.25 } else { 0.0 });
                let burst_z = z_jitter_ex
                    .max(cross_z_ex)
                    .max(if sigma_degraded { 0.25 } else { 0.0 });
                for i in c0..c1 {
                    bad_burst_size[i] = m;
                    excess_xy[i] = excess_xy[i].max(burst_xy);
                    if samples[i].sigma_z > 0.0 {
                        excess_z[i] = excess_z[i].max(burst_z);
                    }
                }
            }
        }
    }

    // Recompute bad-prior prefix sums after Stage 3.5 burst flagging.
    for u in 0..v {
        bad_xy_prefix[u + 1] = bad_xy_prefix[u] + usize::from(excess_xy[u] > 0.0);
    }

    let mut bad_z_prefix = vec![0usize; v + 1];
    for u in 0..v {
        bad_z_prefix[u + 1] = bad_z_prefix[u] + usize::from(excess_z[u] > 0.0);
    }

    // Stage 4: apply per-prior covariance inflation and populate diagnostic statistics.
    let mut infl_xy_vec = Vec::with_capacity(v);
    let mut infl_z_vec = Vec::with_capacity(v);

    for u in 0..v {
        let s = samples[u];
        let (mlo, mhi) = med_ranges[u];
        let win_len = (mhi - mlo + 1).max(1) as f64;

        let mut sigma_xy_eff = s.sigma_xy;
        if excess_xy[u] > 0.0 {
            let n_bad = bad_xy_prefix[mhi + 1] - bad_xy_prefix[mlo];
            let mut corr_boost = if n_bad >= 3 {
                let bad_frac = (n_bad as f64) / win_len;
                ((n_bad as f64) * bad_frac)
                    .sqrt()
                    .clamp(1.0, cfg.max_correlation_boost)
            } else {
                1.0
            };
            if bad_burst_size[u] >= 2 {
                corr_boost = corr_boost
                    .max((bad_burst_size[u] as f64).sqrt().clamp(1.0, cfg.max_correlation_boost));
            }
            let sigma_add = cfg.inflation_scale * excess_xy[u] * corr_boost;
            sigma_xy_eff = s.sigma_xy.hypot(sigma_add).min(cfg.max_sigma_m);
        }
        if mission_floor_xy > sigma_xy_eff {
            sigma_xy_eff = mission_floor_xy;
        }
        let scale_xy = (sigma_xy_eff / s.sigma_xy).max(1.0);
        let xy_inflated = scale_xy > 1.0 + 1e-9;
        if xy_inflated {
            let inv_s2 = 1.0 / (scale_xy * scale_xy);
            adapted[s.orig_idx].pos_info[0] *= inv_s2;
            adapted[s.orig_idx].pos_info[1] *= inv_s2;
            report.inflated_xy_priors += 1;
        }
        infl_xy_vec.push(if xy_inflated { scale_xy } else { 1.0 });

        let mut z_inflated = false;
        let mut scale_z = 1.0_f64;
        if s.sigma_z > 0.0 && excess_z[u] > 0.0 {
            let n_bad_z = bad_z_prefix[mhi + 1] - bad_z_prefix[mlo];
            let mut corr_boost_z = if n_bad_z >= 3 {
                let bad_frac = (n_bad_z as f64) / win_len;
                ((n_bad_z as f64) * bad_frac)
                    .sqrt()
                    .clamp(1.0, cfg.max_correlation_boost)
            } else {
                1.0
            };
            if bad_burst_size[u] >= 2 {
                corr_boost_z = corr_boost_z
                    .max((bad_burst_size[u] as f64).sqrt().clamp(1.0, cfg.max_correlation_boost));
            }
            let sigma_add_z = cfg.inflation_scale * excess_z[u] * corr_boost_z;
            let sigma_z_eff = s.sigma_z.hypot(sigma_add_z).min(cfg.max_sigma_m);
            scale_z = (sigma_z_eff / s.sigma_z).max(1.0);
            if scale_z > 1.0 + 1e-9 {
                adapted[s.orig_idx].pos_info[2] /= scale_z * scale_z;
                report.inflated_z_priors += 1;
                z_inflated = true;
            }
        }
        if s.sigma_z > 0.0 {
            infl_z_vec.push(if z_inflated { scale_z } else { 1.0 });
        }

        if xy_inflated || z_inflated {
            report.inflated_any_priors += 1;
        } else {
            report.clean_priors += 1;
        }
    }

    local_rel_res_xy.sort_by(|a, b| a.total_cmp(b));
    report.median_rel_residual_xy_m = percentile_sorted(&local_rel_res_xy, 0.50);
    report.p95_rel_residual_xy_m = percentile_sorted(&local_rel_res_xy, 0.95);

    local_rel_res_z.sort_by(|a, b| a.total_cmp(b));
    report.median_rel_residual_z_m = percentile_sorted(&local_rel_res_z, 0.50);
    report.p95_rel_residual_z_m = percentile_sorted(&local_rel_res_z, 0.95);

    infl_xy_vec.sort_by(|a, b| a.total_cmp(b));
    report.median_inflation_xy = percentile_sorted(&infl_xy_vec, 0.50);
    report.p95_inflation_xy = percentile_sorted(&infl_xy_vec, 0.95);
    report.max_inflation_xy = *infl_xy_vec.last().unwrap_or(&1.0);

    if !infl_z_vec.is_empty() {
        infl_z_vec.sort_by(|a, b| a.total_cmp(b));
        report.median_inflation_z = percentile_sorted(&infl_z_vec, 0.50);
    }

    (adapted, report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::georef::MapGeoRef;
    use crate::pgo::{
        solve_6dof_gravity_pgo_with_gnss_alignment, solve_gravity_pgo_with_gnss_alignment,
        LtMapOptEdge, LtMapOptPgoConfig, LT_MAP_OPT_KERNEL_L2, LT_MAP_OPT_PGO_OK,
    };
    use crate::se3::{between_poses, compose_pose, pose_with_rpy};

    fn lio_seq_edges(poses: &[LtMapOptPose]) -> Vec<LtMapOptEdge> {
        let mut edges = Vec::with_capacity(poses.len().saturating_sub(1));
        for i in 0..poses.len().saturating_sub(1) {
            let mut info = [0.0_f64; 21];
            info[0] = 100_000.0;
            info[6] = 100_000.0;
            info[11] = 100_000.0;
            info[15] = 1_600.0;
            info[18] = 1_600.0;
            info[20] = 1_600.0;
            edges.push(LtMapOptEdge {
                from_index: i,
                to_index: i + 1,
                pose_from_to: between_poses(poses[i], poses[i + 1]),
                information_upper: info,
                robust_kernel: LT_MAP_OPT_KERNEL_L2,
                _pad: 0,
                robust_delta: 0.0,
            });
        }
        edges
    }

    fn map_to_enu(p: [f64; 3], yaw_enu_to_map: f64, t_enu_to_map: [f64; 3]) -> [f64; 3] {
        let dx = p[0] - t_enu_to_map[0];
        let dy = p[1] - t_enu_to_map[1];
        let dz = p[2] - t_enu_to_map[2];
        let (s, c) = yaw_enu_to_map.sin_cos();
        [c * dx + s * dy, -s * dx + c * dy, dz]
    }

    fn aligned_2d_rmse(est: &[LtMapOptPose], gt: &[LtMapOptPose]) -> f64 {
        let n = est.len();
        let inv_n = 1.0 / (n as f64);
        let ce = [
            est.iter().map(|p| p.x).sum::<f64>() * inv_n,
            est.iter().map(|p| p.y).sum::<f64>() * inv_n,
        ];
        let cg = [
            gt.iter().map(|p| p.x).sum::<f64>() * inv_n,
            gt.iter().map(|p| p.y).sum::<f64>() * inv_n,
        ];
        let (mut c_den, mut s_num) = (0.0, 0.0);
        for (e, g) in est.iter().zip(gt.iter()) {
            let ex = e.x - ce[0];
            let ey = e.y - ce[1];
            let gx = g.x - cg[0];
            let gy = g.y - cg[1];
            c_den += ex * gx + ey * gy;
            s_num += ex * gy - ey * gx;
        }
        let yaw = s_num.atan2(c_den);
        let (sy, cy) = yaw.sin_cos();
        let tx = cg[0] - (cy * ce[0] - sy * ce[1]);
        let ty = cg[1] - (sy * ce[0] + cy * ce[1]);
        let sq: f64 = est
            .iter()
            .zip(gt.iter())
            .map(|(e, g)| {
                let x = cy * e.x - sy * e.y + tx;
                let y = sy * e.x + cy * e.y + ty;
                (x - g.x).powi(2) + (y - g.y).powi(2)
            })
            .sum();
        (sq * inv_n).sqrt()
    }

    // Clean open-sky 2 cm RTK across a 120 m L-shaped path keeps zero inflation on all priors.
    #[test]
    fn clean_open_sky_rtk_zero_inflation() {
        let n = 120usize;
        let yaw_e2m = 0.73_f64;
        let t_e2m = [-8.4, 14.2, -1.5];
        let mut poses = Vec::with_capacity(n);
        let mut priors = Vec::with_capacity(n);
        let mut rng: u64 = 0x51A7_C0DE_1234_5678;
        let mut next_noise = |amp: f64| -> f64 {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let u = ((rng >> 33) as f64) / ((1u64 << 31) as f64) - 0.5;
            u * 2.0 * amp
        };

        for i in 0..n {
            let (x, y) = if i < 60 {
                (i as f64, 0.0)
            } else {
                (60.0, (i - 60) as f64)
            };
            let z = 0.4 * ((i as f64) / 25.0).sin();
            let p = LtMapOptPose { x, y, z, ..Default::default() };
            poses.push(p);

            let mut enu = map_to_enu([x, y, z], yaw_e2m, t_e2m);
            enu[0] += next_noise(0.018);
            enu[1] += next_noise(0.018);
            enu[2] += next_noise(0.030);
            priors.push(GnssKeyframePrior {
                node_index: i,
                enu_xyz: enu,
                pos_info: [2500.0, 2500.0, 625.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            });
        }

        let (adapted, rep) =
            adapt_gnss_priors_by_lio_consistency(&poses, &priors, &GnssAdaptiveConfig::default());
        assert_eq!(rep.evaluated_priors, n);
        assert_eq!(rep.inflated_any_priors, 0, "unexpected inflation: {rep:?}");
        assert_eq!(rep.clean_priors, n);
        assert!((rep.median_inflation_xy - 1.0).abs() < 1e-12);
        assert!((rep.median_inflation_z - 1.0).abs() < 1e-12);
        assert_eq!(adapted, priors);
    }

    // Sustained 28-30 cm urban-canyon multipath warp + systematic 57 cm 3D offset reporting fake
    // 3.4 cm RTK Fixed std (GrandTour failure mode) is inflated so rigid LIO is not bent.
    #[test]
    fn sustained_urban_canyon_multipath_inflated() {
        let n = 160usize;
        let yaw_e2m = -0.45_f64;
        let t_e2m = [5.0, -3.0, 2.0];
        let mut gt = Vec::with_capacity(n);
        for i in 0..n {
            // Closed-style U courtyard path (60 m east, 40 m north, 60 m west).
            let (x, y, yaw) = if i < 60 {
                (i as f64, 0.0, 0.0)
            } else if i < 100 {
                (60.0, (i - 60) as f64, std::f64::consts::FRAC_PI_2)
            } else {
                (60.0 - (i - 100) as f64, 40.0, std::f64::consts::PI)
            };
            gt.push(pose_with_rpy(
                LtMapOptPose { x, y, z: 0.0, ..Default::default() },
                0.0,
                0.0,
                yaw,
            ));
        }

        // Rigid LIO with tiny ~2 cm drift (matching GrandTour pure LIO = 5.5 cm).
        let lio = gt.clone();
        let edges = lio_seq_edges(&lio);

        // CPT7-RT priors: constant [-15.4, -20.1, +49.6] cm offset + sustained 30 cm 2D multipath
        // warp across urban-canyon facades while reporting overconfident h_std = 3.4 cm.
        let mut priors = Vec::with_capacity(n);
        let info_xy_raw = 1.0 / (0.034_f64 * 0.034_f64);
        let info_z_raw = 1.0 / (0.068_f64 * 0.068_f64);
        for i in 0..n {
            let s = i as f64;
            // Sustained canyon plateau (+30 cm lateral on leg 1, wavy +-28 cm warp on legs 2-3).
            let mut warp_x = 0.0;
            let mut warp_y = 0.0;
            if (20..=55).contains(&i) {
                let ramp = if i < 28 {
                    (i - 20) as f64 / 8.0
                } else if i > 47 {
                    (55 - i) as f64 / 8.0
                } else {
                    1.0
                };
                warp_y += 0.30 * ramp;
            }
            if i >= 65 && i <= 145 {
                warp_x += 0.28 * ((s - 65.0) * 0.16).sin();
                warp_y += 0.24 * ((s - 65.0) * 0.11).cos();
            }
            let p_biased = [
                gt[i].x - 0.154 + warp_x,
                gt[i].y - 0.201 + warp_y,
                gt[i].z + 0.496,
            ];
            priors.push(GnssKeyframePrior {
                node_index: i,
                enu_xyz: map_to_enu(p_biased, yaw_e2m, t_e2m),
                pos_info: [info_xy_raw, info_xy_raw, info_z_raw],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            });
        }

        let (adapted, rep) =
            adapt_gnss_priors_by_lio_consistency(&lio, &priors, &GnssAdaptiveConfig::default());
        assert!(
            rep.inflated_xy_priors >= 80,
            "expected sustained canyon multipath to inflate >=80 priors, got {rep:?}"
        );
        assert!(
            rep.median_inflation_xy > 8.0,
            "expected strong XY sigma inflation, got {rep:?}"
        );
        assert_eq!(
            rep.inflated_z_priors, 0,
            "constant +49.6 cm Z offset must not inflate clean Z: {rep:?}"
        );

        let cfg = LtMapOptPgoConfig {
            max_iterations: 80,
            ..Default::default()
        };
        let (raw_solved, _, raw_rep) = solve_gravity_pgo_with_gnss_alignment(
            &lio,
            &lio,
            &edges,
            &priors,
            MapGeoRef::default(),
            2.5,
            &cfg,
        );
        assert_eq!(raw_rep.status, LT_MAP_OPT_PGO_OK);
        let raw_2d = aligned_2d_rmse(&raw_solved, &gt);

        let (adapt_solved, _, adapt_rep) = solve_gravity_pgo_with_gnss_alignment(
            &lio,
            &lio,
            &edges,
            &adapted,
            MapGeoRef::default(),
            2.5,
            &cfg,
        );
        assert_eq!(adapt_rep.status, LT_MAP_OPT_PGO_OK);
        let adapt_2d = aligned_2d_rmse(&adapt_solved, &gt);

        assert!(
            raw_2d > 0.14,
            "test setup should degrade unadapted PGO noticeably, got raw_2d={raw_2d:.4}m"
        );
        assert!(
            adapt_2d < 0.05 && adapt_2d < raw_2d * 0.35,
            "adaptive covariance failed to protect rigid LIO: raw_2d={raw_2d:.4}m adapt_2d={adapt_2d:.4}m rep={rep:?}"
        );
    }

    // Smooth 200 m LIO yaw drift (1.2 deg / 100 m -> ~4.2 m endpoint error, ~0.31 m aligned RMSE)
    // with clean 2 cm RTK must keep GNSS trusted (zero inflation) and fully correct drift in PGO.
    #[test]
    fn smooth_200m_lio_yaw_drift_stays_trusted() {
        let n = 200usize;
        let yaw_e2m = 1.15_f64;
        let t_e2m = [20.0, -15.0, 0.5];
        let gt: Vec<LtMapOptPose> = (0..n)
            .map(|i| LtMapOptPose { x: i as f64, y: 0.0, z: 0.0, ..Default::default() })
            .collect();

        // Inject smooth 1.2 deg / 100 m yaw drift into LIO.
        let dyaw_per_step = (1.2_f64 / 100.0).to_radians();
        let mut drifted = vec![gt[0]];
        for i in 0..(n - 1) {
            let step = pose_with_rpy(
                LtMapOptPose { x: 1.0, ..Default::default() },
                0.0,
                0.0,
                dyaw_per_step,
            );
            drifted.push(compose_pose(drifted[i], step));
        }
        let pre_2d = aligned_2d_rmse(&drifted, &gt);
        assert!(pre_2d > 0.25, "expected real LIO bend, got pre_2d={pre_2d:.3}m");

        let priors: Vec<GnssKeyframePrior> = (0..n)
            .map(|i| GnssKeyframePrior {
                node_index: i,
                enu_xyz: map_to_enu([gt[i].x, gt[i].y, gt[i].z], yaw_e2m, t_e2m),
                pos_info: [2500.0, 2500.0, 625.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            })
            .collect();

        let (adapted, rep) = adapt_gnss_priors_by_lio_consistency(
            &drifted,
            &priors,
            &GnssAdaptiveConfig::default(),
        );
        assert!(
            rep.estimated_yaw_drift_rad_per_m.abs() > 0.00010,
            "expected smooth yaw drift rate estimate, got {rep:?}"
        );
        assert_eq!(
            rep.inflated_any_priors, 0,
            "clean GNSS must not be inflated under smooth LIO drift: {rep:?}"
        );
        assert_eq!(adapted, priors);

        let edges = lio_seq_edges(&drifted);
        let cfg = LtMapOptPgoConfig {
            max_iterations: 80,
            ..Default::default()
        };
        let (solved, _, pgo_rep) = solve_gravity_pgo_with_gnss_alignment(
            &drifted,
            &drifted,
            &edges,
            &adapted,
            MapGeoRef::default(),
            2.5,
            &cfg,
        );
        assert_eq!(pgo_rep.status, LT_MAP_OPT_PGO_OK);
        let post_2d = aligned_2d_rmse(&solved, &gt);
        assert!(
            post_2d < 0.03,
            "clean GNSS should straighten 200 m LIO drift to <3 cm, got {post_2d:.4}m"
        );
    }

    // 6-DoF 0.5 deg initial IMU tilt with clean Z + 20% 4 m vertical multipath spikes must keep
    // clean Z priors untouched while inflating spikes so 6-DoF PGO levels Z cleanly.
    #[test]
    fn imu_tilt_preserved_while_z_multipath_inflated() {
        let n = 80usize;
        let gt: Vec<LtMapOptPose> = (0..n)
            .map(|i| LtMapOptPose { x: i as f64, y: 0.0, z: 0.0, ..Default::default() })
            .collect();
        let r_tilt = pose_with_rpy(LtMapOptPose::identity(), 0.0, -0.50_f64.to_radians(), 0.0);
        let tilted: Vec<LtMapOptPose> = gt.iter().map(|&p| compose_pose(r_tilt, p)).collect();

        let mut priors = Vec::with_capacity(n);
        for i in 0..n {
            let mut z = 0.0;
            if i > 0 && i % 5 == 0 {
                z = 4.0;
            }
            priors.push(GnssKeyframePrior {
                node_index: i,
                enu_xyz: [gt[i].x, gt[i].y, z],
                pos_info: [2500.0, 2500.0, 625.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            });
        }

        let (adapted, rep) = adapt_gnss_priors_by_lio_consistency(
            &tilted,
            &priors,
            &GnssAdaptiveConfig::default(),
        );
        assert!(
            (rep.estimated_tilt_rad - 0.50_f64.to_radians()).abs() < 0.08_f64.to_radians(),
            "expected ~0.5 deg tilt estimate, got {:.3} deg",
            rep.estimated_tilt_rad.to_degrees()
        );
        assert_eq!(rep.inflated_xy_priors, 0);
        // Every 5th node (15 spikes) is inflated in Z; clean 80% remain untouched.
        assert_eq!(rep.inflated_z_priors, 15, "rep={rep:?}");
        assert_eq!(rep.clean_priors, n - 15);

        let edges = lio_seq_edges(&tilted);
        let cfg = LtMapOptPgoConfig {
            max_iterations: 80,
            ..Default::default()
        };
        let (solved, georef, pgo_rep) = solve_6dof_gravity_pgo_with_gnss_alignment(
            &tilted,
            &tilted,
            &edges,
            &adapted,
            MapGeoRef::default(),
            2.0,
            &cfg,
        );
        assert_eq!(pgo_rep.status, LT_MAP_OPT_PGO_OK);
        let z_rmse = (solved
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let enu = georef.map_to_enu_point([p.x, p.y, p.z]);
                (enu[2] - gt[i].z).powi(2)
            })
            .sum::<f64>()
            / (n as f64))
            .sqrt();
        assert!(z_rmse < 0.04, "6-DoF tilt leveling degraded: z_rmse={z_rmse:.4}m");
    }

    // Stadtgarten-style mixed open-sky + localized park-canopy multipath: open-sky anchors
    // keep exact 2 cm precision while canopy priors are selectively inflated.
    #[test]
    fn mixed_open_sky_and_canopy_selective_inflation() {
        let n = 140usize;
        let yaw_e2m = 0.35_f64;
        let t_e2m = [-4.0, 7.0, 1.0];
        let gt: Vec<LtMapOptPose> = (0..n)
            .map(|i| LtMapOptPose { x: i as f64, y: 0.0, z: 0.0, ..Default::default() })
            .collect();
        let mut priors = Vec::with_capacity(n);
        for i in 0..n {
            let mut p = [gt[i].x, gt[i].y, gt[i].z];
            if (55..85).contains(&i) {
                let t = (i - 55) as f64;
                p[0] += 0.25 * (t * 0.25).sin();
                p[1] += 0.30 * (t * std::f64::consts::PI / 30.0).sin();
            }
            priors.push(GnssKeyframePrior {
                node_index: i,
                enu_xyz: map_to_enu(p, yaw_e2m, t_e2m),
                pos_info: [2500.0, 2500.0, 625.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            });
        }

        let (adapted, rep) =
            adapt_gnss_priors_by_lio_consistency(&gt, &priors, &GnssAdaptiveConfig::default());
        assert_eq!(
            rep.mission_sigma_xy_floor_m, 0.0,
            "localized canopy must not trigger mission-wide floor: {rep:?}"
        );
        // Open-sky sections well outside canopy stay bit-for-bit untouched.
        for i in (0..40).chain(100..n) {
            assert_eq!(
                adapted[i].pos_info, priors[i].pos_info,
                "open-sky prior {i} was unexpectedly modified"
            );
        }
        // Canopy center must be strongly inflated.
        let canopy_inflated = (58..82)
            .filter(|&i| adapted[i].pos_info[0] < priors[i].pos_info[0] * 0.1)
            .count();
        assert!(
            canopy_inflated >= 16,
            "expected strong canopy inflation, got {canopy_inflated}/24 (rep={rep:?})"
        );
    }

    // Short post-outage degraded canopy burst with internal Z/XY jitter must be inflated
    // across all correlated priors while an adjacent clean short cluster stays untouched.
    #[test]
    fn isolated_canopy_burst_inflated() {
        let mut poses = Vec::with_capacity(200);
        for i in 0..200usize {
            let x = if i < 165 {
                i as f64
            } else {
                165.0 + (i - 165) as f64 * 0.2
            };
            poses.push(LtMapOptPose {
                x,
                y: 0.0,
                z: 0.0,
                ..Default::default()
            });
        }
        let clean_info = [1.0 / (0.045_f64.powi(2)), 1.0 / (0.045_f64.powi(2)), 1.0 / (0.09_f64.powi(2))];
        let canopy_info = [1.0 / (0.072_f64.powi(2)), 1.0 / (0.072_f64.powi(2)), 1.0 / (0.145_f64.powi(2))];

        let mut priors = Vec::new();
        for i in 0..100usize {
            priors.push(GnssKeyframePrior {
                node_index: i,
                enu_xyz: [poses[i].x, 0.0, 0.0],
                pos_info: clean_info,
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            });
        }
        // Clean short cluster after a 30 m outage (must stay untouched).
        for i in 130..135usize {
            priors.push(GnssKeyframePrior {
                node_index: i,
                enu_xyz: [poses[i].x, 0.01, 0.01],
                pos_info: clean_info,
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            });
        }
        // Degraded short canopy burst 30 m later spanning 1.6 m with internal Z jitter + XY jump.
        let z_jitter = [0.22, 0.19, 0.16, 0.24, 0.28, 0.31, 0.42, 0.56, 0.38];
        for (k, i) in (165..174usize).enumerate() {
            priors.push(GnssKeyframePrior {
                node_index: i,
                enu_xyz: [poses[i].x + 0.32, 0.18, z_jitter[k]],
                pos_info: canopy_info,
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            });
        }

        let (adapted, rep) =
            adapt_gnss_priors_by_lio_consistency(&poses, &priors, &GnssAdaptiveConfig::default());
        for i in 0..100usize {
            assert_eq!(adapted[i].pos_info, priors[i].pos_info, "open-sky {i} modified");
        }
        for i in 100..105usize {
            assert_eq!(adapted[i].pos_info, priors[i].pos_info, "clean short cluster {i} modified");
        }
        for i in 105..114usize {
            assert!(
                adapted[i].pos_info[0] < priors[i].pos_info[0] * 0.05,
                "canopy burst prior {i} XY not strongly inflated: {:?} vs {:?} (rep={rep:?})",
                adapted[i].pos_info,
                priors[i].pos_info
            );
            assert!(
                adapted[i].pos_info[2] < priors[i].pos_info[2] * 0.05,
                "canopy burst prior {i} Z not strongly inflated: {:?} vs {:?} (rep={rep:?})",
                adapted[i].pos_info,
                priors[i].pos_info
            );
        }
    }

    // Degenerate / unsorted / invalid inputs never panic and preserve original ordering.
    #[test]
    fn degenerate_and_unsorted_inputs_safe() {
        let poses: Vec<LtMapOptPose> = (0..10)
            .map(|i| LtMapOptPose { x: i as f64, y: 0.0, z: 0.0, ..Default::default() })
            .collect();
        let priors = vec![
            GnssKeyframePrior {
                node_index: 99,
                enu_xyz: [1.0, 2.0, 3.0],
                pos_info: [100.0, 100.0, 25.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            },
            GnssKeyframePrior {
                node_index: 5,
                enu_xyz: [f64::NAN, 0.0, 0.0],
                pos_info: [100.0, 100.0, 25.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            },
            GnssKeyframePrior {
                node_index: 2,
                enu_xyz: [2.0, 0.0, 0.0],
                pos_info: [100.0, 100.0, 25.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            },
        ];
        let (out, rep) =
            adapt_gnss_priors_by_lio_consistency(&poses, &priors, &GnssAdaptiveConfig::default());
        assert_eq!(out.len(), priors.len());
        assert_eq!(out[0].node_index, 99);
        assert_eq!(out[1].node_index, 5);
        assert_eq!(out[2].node_index, 2);
        assert_eq!(rep.evaluated_priors, 1);
        assert_eq!(rep.clean_priors, 1);
    }
}
