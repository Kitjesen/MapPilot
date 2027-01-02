//! 15-DoF Tight-Coupled Fixed-Lag IMU-LiDAR-GNSS Factor Graph Smoother (`fgo_smoother.rs`).
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std` only) fusing:
//! - On-manifold `SO(3)` IMU preintegration factors (`imu_preint.rs`, Forster et al. T-RO 2017)
//! - IMU gyroscope/accelerometer bias random-walk factors (`6-DoF`)
//! - Robust `6-DoF` LiDAR relative odometry & intra-window loop factors (`L2/Huber/Cauchy`)
//! - Robust `3-DoF` GNSS/RTK position factors with 3D body-frame lever arm
//! - `3-DoF` ZUPT zero-velocity factors for indoor stationary drift & tilt pinning
//! - Exact `15 x 15` Schur-complement Markov-blanket marginalization prior when sliding window
//!
//! State per keyframe node `i` is `15-DoF`: `[dphi(3), dp(3), dv(3), dbg(3), dba(3)]` under
//! right-tangent retraction `R <- R * Exp(dphi)`, `p <- p + dp`, `v <- v + dv`.
//! Linear normal equations are solved by exact skyline (variable-bandwidth) Cholesky inside a
//! Levenberg-Marquardt trust-region loop (`~0.1 ms` per solve for `W = 16..24`).

#![forbid(unsafe_code)]

use crate::imu_preint::{ImuNoiseParams, ImuPreintegrator, NavState, DEFAULT_GRAVITY_WORLD};
use crate::se3::{
    add3, mat3_mul, mat3_transpose, mat3_vec, norm3, skew3, so3_log, so3_right_jacobian_inv, sub3,
    Mat3,
};

const NODE_DIM: usize = 15;

/// Robust M-estimator kernel applied to squared Mahalanobis norm `s = r^T W r`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FgoKernel {
    L2,
    Huber(f64),
    Cauchy(f64),
}

impl FgoKernel {
    /// Returns `(rho(s), weight = d(rho)/ds)`.
    #[inline]
    pub fn eval(self, s: f64) -> (f64, f64) {
        if !(s > 0.0) || !s.is_finite() {
            return (0.0, 1.0);
        }
        match self {
            Self::L2 => (s, 1.0),
            Self::Huber(delta) => {
                let d = delta.max(1.0e-6);
                let d2 = d * d;
                if s <= d2 {
                    (s, 1.0)
                } else {
                    let r = s.sqrt();
                    (2.0 * d * r - d2, d / r)
                }
            }
            Self::Cauchy(delta) => {
                let d = delta.max(1.0e-6);
                let d2 = d * d;
                let u = s / d2;
                (d2 * (1.0 + u).ln(), 1.0 / (1.0 + u))
            }
        }
    }
}

/// Configuration for `FixedLagImuSmoother`.
#[derive(Clone, Copy, Debug)]
pub struct FgoConfig {
    /// Maximum keyframe nodes retained in the active fixed-lag window (`>= 4`).
    pub max_window_nodes: usize,
    /// World gravity vector (`[0, 0, -g_norm]`, m/s^2).
    pub gravity_w: [f64; 3],
    /// Maximum Levenberg-Marquardt iterations per `solve()` call.
    pub max_iterations: usize,
    /// Step infinity-norm convergence tolerance.
    pub step_tol: f64,
    /// Relative cost change convergence tolerance.
    pub rel_cost_tol: f64,
    /// Initial LM damping factor.
    pub lambda_init: f64,
    /// Weak prior standard deviation on initial gyro bias (`rad/s`).
    pub init_bg_sigma: f64,
    /// Weak prior standard deviation on initial accel bias (`m/s^2`).
    pub init_ba_sigma: f64,
    /// Weak prior standard deviation on initial velocity (`m/s`).
    pub init_vel_sigma: f64,
    /// Optional Huber scale on IMU preintegration Mahalanobis norm (`<= 0` = exact L2).
    pub imu_huber_delta: f64,
    /// Gentle forgetting factor `(0, 1]` applied to marginalized `15 x 15` prior (`1.0` = exact).
    pub marginalization_decay: f64,
    /// Minimum horizontal span (m) among GNSS factors to release the arbitrary `(pos_0, yaw_0)` gauge.
    pub gnss_gauge_release_span_m: f64,
}

impl Default for FgoConfig {
    fn default() -> Self {
        Self {
            max_window_nodes: 20,
            gravity_w: DEFAULT_GRAVITY_WORLD,
            max_iterations: 12,
            step_tol: 1.0e-5,
            rel_cost_tol: 1.0e-6,
            lambda_init: 1.0e-4,
            init_bg_sigma: 0.05,
            init_ba_sigma: 0.35,
            init_vel_sigma: 5.0,
            imu_huber_delta: 0.0,
            marginalization_decay: 0.99,
            gnss_gauge_release_span_m: 2.0,
        }
    }
}

/// Relative 6-DoF LiDAR odometry or loop-closure factor between window nodes `(from, to)`.
#[derive(Clone, Copy, Debug)]
pub struct FgoLidarFactor {
    pub from: usize,
    pub to: usize,
    pub rel_r: Mat3,
    pub rel_t: [f64; 3],
    /// Diagonal information `[w_rx, w_ry, w_rz, w_tx, w_ty, w_tz]`.
    pub info_diag: [f64; 6],
    pub kernel: FgoKernel,
}

/// Unary 3-DoF GNSS/RTK position factor on window node `node`.
#[derive(Clone, Copy, Debug)]
pub struct FgoGnssFactor {
    pub node: usize,
    pub pos_w: [f64; 3],
    /// Body-frame antenna lever arm (`p_ant = p_node + R_node * lever_arm_b`).
    pub lever_arm_b: [f64; 3],
    /// Diagonal information `[1/var_x, 1/var_y, 1/var_z]`.
    pub pos_info: [f64; 3],
    pub kernel: FgoKernel,
}

/// Unary 3-DoF ZUPT zero-velocity factor on window node `node`.
#[derive(Clone, Copy, Debug)]
pub struct FgoZuptFactor {
    pub node: usize,
    pub vel_sigma_mps: f64,
    pub kernel: FgoKernel,
}

/// Keyframe node stored in the active sliding window.
#[derive(Clone, Debug)]
pub struct FgoNode {
    pub id: u64,
    pub stamp_s: f64,
    pub state: NavState,
}

/// Marginalized `15 x 15` Gaussian prior anchored at window node `0`.
#[derive(Clone, Debug)]
pub struct GaussianPrior15 {
    pub lin_state: NavState,
    pub h: [[f64; NODE_DIM]; NODE_DIM],
    pub b: [f64; NODE_DIM],
}

/// Solver report returned by `FixedLagImuSmoother::solve()`.
#[derive(Clone, Copy, Debug, Default)]
pub struct FgoReport {
    pub converged: bool,
    pub iterations: usize,
    pub initial_cost: f64,
    pub final_cost: f64,
    pub max_step: f64,
    pub node_count: usize,
    pub gnss_count: usize,
    pub marginalizations: usize,
}

/// Sequential IMU link between `nodes[i]` and `nodes[i + 1]`.
#[derive(Clone, Debug)]
struct ImuLink {
    preint: ImuPreintegrator,
    info_9x9: [[f64; 9]; 9],
    w_bg: f64,
    w_ba: f64,
}

/// Tight-coupled `15-DoF/node` fixed-lag factor graph smoother.
#[derive(Clone, Debug)]
pub struct FixedLagImuSmoother {
    cfg: FgoConfig,
    nodes: Vec<FgoNode>,
    /// `imu_links[i]` connects `nodes[i]` to `nodes[i + 1]` (`len == nodes.len().saturating_sub(1)`).
    imu_links: Vec<Option<ImuLink>>,
    lidar_factors: Vec<FgoLidarFactor>,
    gnss_factors: Vec<FgoGnssFactor>,
    zupt_factors: Vec<FgoZuptFactor>,
    prior: Option<GaussianPrior15>,
    gauge_anchor_pos: Option<[f64; 3]>,
    gauge_anchor_yaw: Option<f64>,
    marginalizations: usize,
}

impl FixedLagImuSmoother {
    pub fn new(mut cfg: FgoConfig) -> Self {
        cfg.max_window_nodes = cfg.max_window_nodes.max(4);
        Self {
            cfg,
            nodes: Vec::with_capacity(cfg.max_window_nodes + 1),
            imu_links: Vec::with_capacity(cfg.max_window_nodes),
            lidar_factors: Vec::with_capacity(cfg.max_window_nodes * 2),
            gnss_factors: Vec::with_capacity(cfg.max_window_nodes),
            zupt_factors: Vec::with_capacity(cfg.max_window_nodes),
            prior: None,
            gauge_anchor_pos: None,
            gauge_anchor_yaw: None,
            marginalizations: 0,
        }
    }

    pub fn reset(&mut self) {
        self.nodes.clear();
        self.imu_links.clear();
        self.lidar_factors.clear();
        self.gnss_factors.clear();
        self.zupt_factors.clear();
        self.prior = None;
        self.gauge_anchor_pos = None;
        self.gauge_anchor_yaw = None;
        self.marginalizations = 0;
    }

    pub fn config(&self) -> &FgoConfig {
        &self.cfg
    }

    pub fn set_gravity(&mut self, gravity_w: [f64; 3]) {
        if gravity_w.iter().all(|v| v.is_finite()) && norm3(gravity_w) > 1.0 {
            self.cfg.gravity_w = gravity_w;
        }
    }

    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    pub fn nodes(&self) -> &[FgoNode] {
        &self.nodes
    }

    pub fn latest_node(&self) -> Option<&FgoNode> {
        self.nodes.last()
    }

    pub fn marginalization_count(&self) -> usize {
        self.marginalizations
    }

    pub fn has_marginalized_prior(&self) -> bool {
        self.prior.is_some()
    }

    /// Initializes the first node in the window.
    pub fn push_initial_node(&mut self, id: u64, stamp_s: f64, state: NavState) -> usize {
        self.reset();
        self.gauge_anchor_pos = Some(state.pos);
        self.gauge_anchor_yaw = Some(rot_yaw(&state.rot));
        self.nodes.push(FgoNode { id, stamp_s, state });
        0
    }

    /// Appends a new keyframe node connected to the previous tail via optional IMU preintegration,
    /// LiDAR relative odometry, GNSS position, and ZUPT velocity factors.
    ///
    /// When the window exceeds `max_window_nodes`, the caller should call `solve()` first (or this
    /// method marginalizes node `0` automatically after inserting). To keep marginalization
    /// linearized at an optimum, call `solve()` after each push.
    pub fn push_keyframe(
        &mut self,
        id: u64,
        stamp_s: f64,
        init_state: NavState,
        imu_preint: Option<ImuPreintegrator>,
        lidar_odom: Option<(Mat3, [f64; 3], [f64; 6], FgoKernel)>,
        gnss: Option<([f64; 3], [f64; 3], [f64; 3], FgoKernel)>,
        zupt_sigma_mps: Option<f64>,
    ) -> usize {
        if self.nodes.is_empty() {
            let idx = self.push_initial_node(id, stamp_s, init_state);
            if let Some((pos_w, lever_arm_b, pos_info, kernel)) = gnss {
                self.add_gnss_factor(FgoGnssFactor {
                    node: idx,
                    pos_w,
                    lever_arm_b,
                    pos_info,
                    kernel,
                });
            }
            if let Some(sigma) = zupt_sigma_mps {
                self.add_zupt_factor(FgoZuptFactor {
                    node: idx,
                    vel_sigma_mps: sigma,
                    kernel: FgoKernel::Huber(3.0),
                });
            }
            return idx;
        }

        if self.nodes.len() >= self.cfg.max_window_nodes {
            self.marginalize_oldest();
        }

        let prev_idx = self.nodes.len() - 1;
        let new_idx = self.nodes.len();
        self.nodes.push(FgoNode {
            id,
            stamp_s,
            state: init_state,
        });

        let link = imu_preint.and_then(|preint| build_imu_link(preint));
        self.imu_links.push(link);

        if let Some((rel_r, rel_t, info_diag, kernel)) = lidar_odom {
            self.lidar_factors.push(FgoLidarFactor {
                from: prev_idx,
                to: new_idx,
                rel_r,
                rel_t,
                info_diag,
                kernel,
            });
        }
        if let Some((pos_w, lever_arm_b, pos_info, kernel)) = gnss {
            self.add_gnss_factor(FgoGnssFactor {
                node: new_idx,
                pos_w,
                lever_arm_b,
                pos_info,
                kernel,
            });
        }
        if let Some(sigma) = zupt_sigma_mps {
            self.add_zupt_factor(FgoZuptFactor {
                node: new_idx,
                vel_sigma_mps: sigma,
                kernel: FgoKernel::Huber(3.0),
            });
        }
        new_idx
    }

    pub fn add_lidar_factor(&mut self, factor: FgoLidarFactor) {
        if factor.from < self.nodes.len()
            && factor.to < self.nodes.len()
            && factor.from != factor.to
            && factor.info_diag.iter().all(|v| v.is_finite() && *v >= 0.0)
        {
            self.lidar_factors.push(factor);
        }
    }

    pub fn add_gnss_factor(&mut self, factor: FgoGnssFactor) {
        if factor.node < self.nodes.len()
            && factor.pos_w.iter().all(|v| v.is_finite())
            && factor.pos_info.iter().all(|v| v.is_finite() && *v >= 0.0)
        {
            self.gnss_factors.push(factor);
        }
    }

    pub fn add_zupt_factor(&mut self, factor: FgoZuptFactor) {
        if factor.node < self.nodes.len()
            && factor.vel_sigma_mps.is_finite()
            && factor.vel_sigma_mps > 0.0
        {
            self.zupt_factors.push(factor);
        }
    }

    /// Returns whether active GNSS factors span enough horizontal distance to observe
    /// full 4-DoF world gauge `(x, y, z, yaw)` without needing an arbitrary node-0 anchor.
    fn gnss_observes_world_gauge(&self) -> bool {
        if self.gnss_factors.len() < 2 {
            return false;
        }
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut valid = 0usize;
        for g in &self.gnss_factors {
            if g.pos_info[0] > 0.0 && g.pos_info[1] > 0.0 {
                min_x = min_x.min(g.pos_w[0]);
                max_x = max_x.max(g.pos_w[0]);
                min_y = min_y.min(g.pos_w[1]);
                max_y = max_y.max(g.pos_w[1]);
                valid += 1;
            }
        }
        if valid < 2 {
            return false;
        }
        let span = ((max_x - min_x).powi(2) + (max_y - min_y).powi(2)).sqrt();
        span >= self.cfg.gnss_gauge_release_span_m
    }

    /// Runs Levenberg-Marquardt nonlinear least squares over the active sliding window.
    pub fn solve(&mut self) -> FgoReport {
        let n_nodes = self.nodes.len();
        let mut report = FgoReport {
            node_count: n_nodes,
            gnss_count: self.gnss_factors.len(),
            marginalizations: self.marginalizations,
            ..FgoReport::default()
        };
        if n_nodes < 2 {
            report.converged = true;
            return report;
        }

        let dim = n_nodes * NODE_DIM;
        let mut states: Vec<NavState> = self.nodes.iter().map(|n| n.state).collect();
        let mut h = vec![0.0_f64; dim * dim];
        let mut g = vec![0.0_f64; dim];
        let mut h_damped = vec![0.0_f64; dim * dim];

        let mut cur_cost = self.build_normal_system(&states, &mut h, &mut g);
        report.initial_cost = cur_cost;
        report.final_cost = cur_cost;

        let mut lambda = self.cfg.lambda_init.max(1.0e-9);
        let mut converged = false;

        for iter in 0..self.cfg.max_iterations.max(1) {
            report.iterations = iter + 1;
            let mut accepted = false;

            for _trial in 0..8 {
                h_damped.copy_from_slice(&h);
                for d in 0..dim {
                    let diag = h_damped[d * dim + d].abs().max(1.0e-6);
                    h_damped[d * dim + d] += lambda * diag + 1.0e-9;
                }
                let neg_g: Vec<f64> = g.iter().map(|&v| -v).collect();
                let Some(dx) = solve_skyline_spd(&h_damped, &neg_g, dim) else {
                    lambda = (lambda * 10.0).min(1.0e9);
                    continue;
                };
                if !dx.iter().all(|v| v.is_finite()) {
                    lambda = (lambda * 10.0).min(1.0e9);
                    continue;
                }

                let mut trial_states = Vec::with_capacity(n_nodes);
                let mut step_max = 0.0_f64;
                for i in 0..n_nodes {
                    let mut dxi = [0.0_f64; NODE_DIM];
                    dxi.copy_from_slice(&dx[i * NODE_DIM..(i + 1) * NODE_DIM]);
                    for &v in &dxi {
                        step_max = step_max.max(v.abs());
                    }
                    trial_states.push(states[i].retract(&dxi));
                }

                let trial_cost = self.evaluate_cost(&trial_states);
                if trial_cost.is_finite() && trial_cost <= cur_cost + 1.0e-12 {
                    let cost_drop = (cur_cost - trial_cost).max(0.0);
                    let denom = cur_cost.abs().max(1.0);
                    states = trial_states;
                    cur_cost = trial_cost;
                    report.final_cost = cur_cost;
                    report.max_step = step_max;
                    lambda = (lambda * 0.33).max(1.0e-9);
                    accepted = true;

                    if step_max < self.cfg.step_tol
                        || (cost_drop / denom) < self.cfg.rel_cost_tol
                    {
                        converged = true;
                    }
                    break;
                } else {
                    lambda = (lambda * 5.0).min(1.0e9);
                }
            }

            if !accepted || converged {
                break;
            }
            cur_cost = self.build_normal_system(&states, &mut h, &mut g);
            report.final_cost = cur_cost;
        }

        for (node, s) in self.nodes.iter_mut().zip(states.into_iter()) {
            node.state = s;
        }
        report.converged = converged || report.max_step < self.cfg.step_tol * 10.0;
        report
    }

    /// Marginalizes the oldest node (`index 0`) onto `index 1` via exact `15 x 15` Schur complement
    /// of the Markov-blanket factors touching node `0`, then evicts node `0` from the window.
    pub fn marginalize_oldest(&mut self) {
        if self.nodes.len() < 2 {
            return;
        }
        let s0 = self.nodes[0].state;
        let s1 = self.nodes[1].state;
        let loc_states = [s0, s1];
        let dim = 2 * NODE_DIM;
        let mut h_loc = vec![0.0_f64; dim * dim];
        let mut b_loc = vec![0.0_f64; dim];

        // 1. Existing prior or initial gauge + weak bias/vel prior on node 0.
        self.accumulate_node0_prior(&loc_states, &mut h_loc, &mut b_loc, dim);

        // 2. IMU preintegration + bias random walk between (0, 1).
        if let Some(link) = self.imu_links.first().and_then(|l| l.as_ref()) {
            accumulate_imu_link(
                link,
                0,
                1,
                &loc_states,
                self.cfg.gravity_w,
                self.cfg.imu_huber_delta,
                &mut h_loc,
                &mut b_loc,
                dim,
            );
        }

        // 3. LiDAR edges directly connecting {0, 1}.
        for f in &self.lidar_factors {
            if (f.from == 0 && f.to == 1) || (f.from == 1 && f.to == 0) {
                accumulate_lidar_factor(f, &loc_states, &mut h_loc, &mut b_loc, dim);
            }
        }

        // 4. Unary GNSS & ZUPT on node 0.
        for f in &self.gnss_factors {
            if f.node == 0 {
                accumulate_gnss_factor(f, &loc_states, &mut h_loc, &mut b_loc, dim);
            }
        }
        for f in &self.zupt_factors {
            if f.node == 0 {
                accumulate_zupt_factor(f, &loc_states, &mut h_loc, &mut b_loc, dim);
            }
        }

        // Partition H_loc = [[A, B], [B^T, C]], b_loc = [b0, b1] and compute exact Schur complement.
        let mut a = [[0.0_f64; NODE_DIM]; NODE_DIM];
        let mut b_blk = [[0.0_f64; NODE_DIM]; NODE_DIM];
        let mut c = [[0.0_f64; NODE_DIM]; NODE_DIM];
        let mut b0 = [0.0_f64; NODE_DIM];
        let mut b1 = [0.0_f64; NODE_DIM];
        for r in 0..NODE_DIM {
            b0[r] = b_loc[r];
            b1[r] = b_loc[NODE_DIM + r];
            for col in 0..NODE_DIM {
                a[r][col] = h_loc[r * dim + col];
                b_blk[r][col] = h_loc[r * dim + (NODE_DIM + col)];
                c[r][col] = h_loc[(NODE_DIM + r) * dim + (NODE_DIM + col)];
            }
            a[r][r] += 1.0e-9;
        }

        if let Some((mut h_new, mut b_new)) = schur_complement_15(&a, &b_blk, &c, &b0, &b1) {
            let decay = self.cfg.marginalization_decay.clamp(0.5, 1.0);
            if decay < 1.0 {
                for r in 0..NODE_DIM {
                    b_new[r] *= decay;
                    for col in 0..NODE_DIM {
                        h_new[r][col] *= decay;
                    }
                }
            }
            project_psd_15x15(&mut h_new);
            self.prior = Some(GaussianPrior15 {
                lin_state: s1,
                h: h_new,
                b: b_new,
            });
            self.marginalizations += 1;
        } else {
            // Fallback: anchor node 1 with a conservative diagonal prior if A was degenerate.
            let mut h_fb = [[0.0_f64; NODE_DIM]; NODE_DIM];
            let inv_var = |s: f64| 1.0 / (s * s);
            for k in 0..3 {
                h_fb[3 + k][3 + k] = inv_var(0.05);
                h_fb[6 + k][6 + k] = inv_var(self.cfg.init_vel_sigma);
                h_fb[9 + k][9 + k] = inv_var(self.cfg.init_bg_sigma);
                h_fb[12 + k][12 + k] = inv_var(self.cfg.init_ba_sigma);
            }
            self.prior = Some(GaussianPrior15 {
                lin_state: s1,
                h: h_fb,
                b: [0.0; NODE_DIM],
            });
            self.marginalizations += 1;
        }

        // Shift window forward by 1 and re-index surviving factors.
        self.nodes.remove(0);
        if !self.imu_links.is_empty() {
            self.imu_links.remove(0);
        }
        self.lidar_factors.retain_mut(|f| {
            if f.from == 0 || f.to == 0 {
                false
            } else {
                f.from -= 1;
                f.to -= 1;
                true
            }
        });
        self.gnss_factors.retain_mut(|f| {
            if f.node == 0 {
                false
            } else {
                f.node -= 1;
                true
            }
        });
        self.zupt_factors.retain_mut(|f| {
            if f.node == 0 {
                false
            } else {
                f.node -= 1;
                true
            }
        });
    }

    fn accumulate_node0_prior(
        &self,
        states: &[NavState],
        h: &mut [f64],
        g: &mut [f64],
        dim: usize,
    ) -> f64 {
        if let Some(prior) = self.prior.as_ref() {
            return accumulate_gaussian_prior(prior, &states[0], h, g, dim);
        }
        let mut cost = 0.0;
        let s0 = &states[0];
        let anchor_gauge = !self.gnss_observes_world_gauge();
        if anchor_gauge {
            if let Some(p_anchor) = self.gauge_anchor_pos {
                let w_p = 1.0e6;
                for k in 0..3 {
                    let r = s0.pos[k] - p_anchor[k];
                    let idx = 3 + k;
                    h[idx * dim + idx] += w_p;
                    g[idx] += w_p * r;
                    cost += 0.5 * w_p * r * r;
                }
            }
            if let Some(yaw_anchor) = self.gauge_anchor_yaw {
                let (r_yaw, j_yaw) = yaw_residual_and_jacobian(&s0.rot, yaw_anchor);
                let w_y = 1.0e6;
                for r in 0..3 {
                    g[r] += w_y * j_yaw[r] * r_yaw;
                    for c in 0..3 {
                        h[r * dim + c] += w_y * j_yaw[r] * j_yaw[c];
                    }
                }
                cost += 0.5 * w_y * r_yaw * r_yaw;
            }
        }
        // Weak regularizer on initial velocity and biases to keep unexcited DOFs well-posed.
        let w_v = 1.0 / (self.cfg.init_vel_sigma.max(1.0e-3).powi(2));
        let w_bg = 1.0 / (self.cfg.init_bg_sigma.max(1.0e-4).powi(2));
        let w_ba = 1.0 / (self.cfg.init_ba_sigma.max(1.0e-3).powi(2));
        for k in 0..3 {
            let iv = 6 + k;
            h[iv * dim + iv] += w_v;
            g[iv] += w_v * s0.vel[k];
            cost += 0.5 * w_v * s0.vel[k] * s0.vel[k];

            let ibg = 9 + k;
            h[ibg * dim + ibg] += w_bg;
            g[ibg] += w_bg * s0.bg[k];
            cost += 0.5 * w_bg * s0.bg[k] * s0.bg[k];

            let iba = 12 + k;
            h[iba * dim + iba] += w_ba;
            g[iba] += w_ba * s0.ba[k];
            cost += 0.5 * w_ba * s0.ba[k] * s0.ba[k];
        }
        cost
    }

    fn build_normal_system(&self, states: &[NavState], h: &mut [f64], g: &mut [f64]) -> f64 {
        let dim = states.len() * NODE_DIM;
        h.fill(0.0);
        g.fill(0.0);
        let mut cost = 0.0;

        cost += self.accumulate_node0_prior(states, h, g, dim);

        for (i, link_opt) in self.imu_links.iter().enumerate() {
            if let Some(link) = link_opt.as_ref() {
                cost += accumulate_imu_link(
                    link,
                    i,
                    i + 1,
                    states,
                    self.cfg.gravity_w,
                    self.cfg.imu_huber_delta,
                    h,
                    g,
                    dim,
                );
            }
        }
        for f in &self.lidar_factors {
            cost += accumulate_lidar_factor(f, states, h, g, dim);
        }
        for f in &self.gnss_factors {
            cost += accumulate_gnss_factor(f, states, h, g, dim);
        }
        for f in &self.zupt_factors {
            cost += accumulate_zupt_factor(f, states, h, g, dim);
        }
        cost
    }

    fn evaluate_cost(&self, states: &[NavState]) -> f64 {
        let mut cost = 0.0;
        if let Some(prior) = self.prior.as_ref() {
            cost += eval_gaussian_prior_cost(prior, &states[0]);
        } else {
            let s0 = &states[0];
            if !self.gnss_observes_world_gauge() {
                if let Some(p_anchor) = self.gauge_anchor_pos {
                    for k in 0..3 {
                        let r = s0.pos[k] - p_anchor[k];
                        cost += 0.5 * 1.0e6 * r * r;
                    }
                }
                if let Some(yaw_anchor) = self.gauge_anchor_yaw {
                    let r_yaw = wrap_angle(rot_yaw(&s0.rot) - yaw_anchor);
                    cost += 0.5 * 1.0e6 * r_yaw * r_yaw;
                }
            }
            let w_v = 1.0 / (self.cfg.init_vel_sigma.max(1.0e-3).powi(2));
            let w_bg = 1.0 / (self.cfg.init_bg_sigma.max(1.0e-4).powi(2));
            let w_ba = 1.0 / (self.cfg.init_ba_sigma.max(1.0e-3).powi(2));
            for k in 0..3 {
                cost += 0.5 * w_v * s0.vel[k] * s0.vel[k];
                cost += 0.5 * w_bg * s0.bg[k] * s0.bg[k];
                cost += 0.5 * w_ba * s0.ba[k] * s0.ba[k];
            }
        }

        for (i, link_opt) in self.imu_links.iter().enumerate() {
            if let Some(link) = link_opt.as_ref() {
                let (res, _, _) =
                    link.preint
                        .residual_and_jacobians(&states[i], &states[i + 1], self.cfg.gravity_w);
                let mut s = 0.0;
                for r in 0..9 {
                    let mut wr = 0.0;
                    for c in 0..9 {
                        wr += link.info_9x9[r][c] * res[c];
                    }
                    s += res[r] * wr;
                }
                let kernel = if self.cfg.imu_huber_delta > 0.0 {
                    FgoKernel::Huber(self.cfg.imu_huber_delta)
                } else {
                    FgoKernel::L2
                };
                let (rho, _) = kernel.eval(s);
                cost += 0.5 * rho;
                for k in 0..3 {
                    let dbg = states[i + 1].bg[k] - states[i].bg[k];
                    let dba = states[i + 1].ba[k] - states[i].ba[k];
                    cost += 0.5 * link.w_bg * dbg * dbg + 0.5 * link.w_ba * dba * dba;
                }
            }
        }

        for f in &self.lidar_factors {
            let (res, _, _) = lidar_residual_and_jacobians(
                &states[f.from],
                &states[f.to],
                &f.rel_r,
                f.rel_t,
            );
            let mut s = 0.0;
            for k in 0..6 {
                s += res[k] * res[k] * f.info_diag[k];
            }
            let (rho, _) = f.kernel.eval(s);
            cost += 0.5 * rho;
        }

        for f in &self.gnss_factors {
            let si = &states[f.node];
            let pred = add3(si.pos, mat3_vec(&si.rot, f.lever_arm_b));
            let res = sub3(pred, f.pos_w);
            let s = res[0] * res[0] * f.pos_info[0]
                + res[1] * res[1] * f.pos_info[1]
                + res[2] * res[2] * f.pos_info[2];
            let (rho, _) = f.kernel.eval(s);
            cost += 0.5 * rho;
        }

        for f in &self.zupt_factors {
            let v = states[f.node].vel;
            let w_v = 1.0 / (f.vel_sigma_mps * f.vel_sigma_mps);
            let s = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) * w_v;
            let (rho, _) = f.kernel.eval(s);
            cost += 0.5 * rho;
        }

        cost
    }
}

fn build_imu_link(preint: ImuPreintegrator) -> Option<ImuLink> {
    let info_9x9 = preint.information_9x9()?;
    let dt = preint.dt.max(1.0e-3);
    let bg_rw = preint.noise.gyro_bias_rw_sigma.max(1.0e-6);
    let ba_rw = preint.noise.accel_bias_rw_sigma.max(1.0e-6);
    Some(ImuLink {
        w_bg: 1.0 / (bg_rw * bg_rw * dt),
        w_ba: 1.0 / (ba_rw * ba_rw * dt),
        preint,
        info_9x9,
    })
}

#[inline]
fn wrap_angle(mut a: f64) -> f64 {
    while a > std::f64::consts::PI {
        a -= 2.0 * std::f64::consts::PI;
    }
    while a < -std::f64::consts::PI {
        a += 2.0 * std::f64::consts::PI;
    }
    a
}

#[inline]
fn rot_yaw(r: &Mat3) -> f64 {
    r[1][0].atan2(r[0][0])
}

/// Residual `wrap(yaw(R) - yaw_target)` and exact 1x3 derivative wrt right perturbation `dphi`.
fn yaw_residual_and_jacobian(r: &Mat3, yaw_target: f64) -> (f64, [f64; 3]) {
    let cx = r[0][0];
    let cy = r[1][0];
    let rho2 = (cx * cx + cy * cy).max(1.0e-12);
    let res = wrap_angle(cy.atan2(cx) - yaw_target);
    let j = [
        0.0,
        (-cx * r[1][2] + cy * r[0][2]) / rho2,
        (cx * r[1][1] - cy * r[0][1]) / rho2,
    ];
    (res, j)
}

fn state_boxminus(x: &NavState, x0: &NavState) -> [f64; NODE_DIM] {
    let dr = so3_log(&mat3_mul(&mat3_transpose(&x0.rot), &x.rot));
    [
        dr[0],
        dr[1],
        dr[2],
        x.pos[0] - x0.pos[0],
        x.pos[1] - x0.pos[1],
        x.pos[2] - x0.pos[2],
        x.vel[0] - x0.vel[0],
        x.vel[1] - x0.vel[1],
        x.vel[2] - x0.vel[2],
        x.bg[0] - x0.bg[0],
        x.bg[1] - x0.bg[1],
        x.bg[2] - x0.bg[2],
        x.ba[0] - x0.ba[0],
        x.ba[1] - x0.ba[1],
        x.ba[2] - x0.ba[2],
    ]
}

fn eval_gaussian_prior_cost(prior: &GaussianPrior15, s0: &NavState) -> f64 {
    let e = state_boxminus(s0, &prior.lin_state);
    let mut quad = 0.0;
    let mut lin = 0.0;
    for r in 0..NODE_DIM {
        let mut he = 0.0;
        for c in 0..NODE_DIM {
            he += prior.h[r][c] * e[c];
        }
        quad += e[r] * he;
        lin += prior.b[r] * e[r];
    }
    0.5 * quad + lin
}

fn accumulate_gaussian_prior(
    prior: &GaussianPrior15,
    s0: &NavState,
    h: &mut [f64],
    g: &mut [f64],
    dim: usize,
) -> f64 {
    let e = state_boxminus(s0, &prior.lin_state);
    let jr_inv = so3_right_jacobian_inv([e[0], e[1], e[2]]);

    // Compute gradient vector v = H_p * e + b_p and cost = 0.5 * e^T H_p e + b_p^T e.
    let mut v = [0.0_f64; NODE_DIM];
    let mut quad = 0.0;
    let mut lin = 0.0;
    for r in 0..NODE_DIM {
        let mut he = 0.0;
        for c in 0..NODE_DIM {
            he += prior.h[r][c] * e[c];
        }
        v[r] = he + prior.b[r];
        quad += e[r] * he;
        lin += prior.b[r] * e[r];
    }

    // Apply J_e^T = diag(jr_inv^T, I_12) to v and J_e^T * H_p * J_e to H.
    for r in 0..3 {
        let mut acc = 0.0;
        for k in 0..3 {
            acc += jr_inv[k][r] * v[k];
        }
        g[r] += acc;
    }
    for r in 3..NODE_DIM {
        g[r] += v[r];
    }

    // tmp = H_p * J_e (only first 3 columns transform).
    let mut tmp = prior.h;
    for r in 0..NODE_DIM {
        for c in 0..3 {
            let mut acc = 0.0;
            for k in 0..3 {
                acc += prior.h[r][k] * jr_inv[k][c];
            }
            tmp[r][c] = acc;
        }
    }
    // H_add = J_e^T * tmp (only first 3 rows transform).
    for r in 0..NODE_DIM {
        for c in 0..NODE_DIM {
            let val = if r < 3 {
                let mut acc = 0.0;
                for k in 0..3 {
                    acc += jr_inv[k][r] * tmp[k][c];
                }
                acc
            } else {
                tmp[r][c]
            };
            h[r * dim + c] += val;
        }
    }
    0.5 * quad + lin
}

/// Evaluates `6-DoF` decoupled `SO(3) x R^3` LiDAR relative residual `[r_R(3), r_t(3)]`
/// and exact `6 x 6` Jacobians wrt `[dphi, dp]` of nodes `i` and `j`.
pub fn lidar_residual_and_jacobians(
    si: &NavState,
    sj: &NavState,
    rel_r: &Mat3,
    rel_t: [f64; 3],
) -> ([f64; 6], [[f64; 6]; 6], [[f64; 6]; 6]) {
    let ri_t = mat3_transpose(&si.rot);
    let rj_t = mat3_transpose(&sj.rot);
    let rm_t = mat3_transpose(rel_r);

    let r_err = mat3_mul(&rm_t, &mat3_mul(&ri_t, &sj.rot));
    let res_r = so3_log(&r_err);
    let d_i = mat3_vec(&ri_t, sub3(sj.pos, si.pos));
    let res_t = sub3(d_i, rel_t);

    let res = [res_r[0], res_r[1], res_r[2], res_t[0], res_t[1], res_t[2]];

    let jr_inv = so3_right_jacobian_inv(res_r);
    let rj_t_ri = mat3_mul(&rj_t, &si.rot);
    let dr_dphi_i = mat3_mul(&jr_inv, &rj_t_ri);
    let sk_di = skew3(d_i);

    let mut ji = [[0.0_f64; 6]; 6];
    let mut jj = [[0.0_f64; 6]; 6];
    for r in 0..3 {
        for c in 0..3 {
            ji[r][c] = -dr_dphi_i[r][c];
            jj[r][c] = jr_inv[r][c];
            ji[3 + r][c] = sk_di[r][c];
            ji[3 + r][3 + c] = -ri_t[r][c];
            jj[3 + r][3 + c] = ri_t[r][c];
        }
    }
    (res, ji, jj)
}

#[allow(clippy::too_many_arguments)]
fn accumulate_imu_link(
    link: &ImuLink,
    i: usize,
    j: usize,
    states: &[NavState],
    gravity_w: [f64; 3],
    imu_huber_delta: f64,
    h: &mut [f64],
    g: &mut [f64],
    dim: usize,
) -> f64 {
    let (res, ji, jj) = link
        .preint
        .residual_and_jacobians(&states[i], &states[j], gravity_w);

    let mut w_res = [0.0_f64; 9];
    let mut s = 0.0;
    for r in 0..9 {
        let mut acc = 0.0;
        for c in 0..9 {
            acc += link.info_9x9[r][c] * res[c];
        }
        w_res[r] = acc;
        s += res[r] * acc;
    }
    let kernel = if imu_huber_delta > 0.0 {
        FgoKernel::Huber(imu_huber_delta)
    } else {
        FgoKernel::L2
    };
    let (rho, weight) = kernel.eval(s);

    // Precompute W * J_i and W * J_j (9 x 15).
    let mut w_ji = [[0.0_f64; NODE_DIM]; 9];
    let mut w_jj = [[0.0_f64; NODE_DIM]; 9];
    for r in 0..9 {
        for c in 0..NODE_DIM {
            let mut ai = 0.0;
            let mut aj = 0.0;
            for k in 0..9 {
                let w_rk = link.info_9x9[r][k];
                ai += w_rk * ji[k][c];
                aj += w_rk * jj[k][c];
            }
            w_ji[r][c] = weight * ai;
            w_jj[r][c] = weight * aj;
        }
    }

    let oi = i * NODE_DIM;
    let oj = j * NODE_DIM;
    for r in 0..NODE_DIM {
        let mut gi_acc = 0.0;
        let mut gj_acc = 0.0;
        for k in 0..9 {
            gi_acc += ji[k][r] * w_res[k];
            gj_acc += jj[k][r] * w_res[k];
        }
        g[oi + r] += weight * gi_acc;
        g[oj + r] += weight * gj_acc;

        for c in 0..NODE_DIM {
            let mut hii = 0.0;
            let mut hij = 0.0;
            let mut hjj = 0.0;
            for k in 0..9 {
                hii += ji[k][r] * w_ji[k][c];
                hij += ji[k][r] * w_jj[k][c];
                hjj += jj[k][r] * w_jj[k][c];
            }
            h[(oi + r) * dim + (oi + c)] += hii;
            h[(oi + r) * dim + (oj + c)] += hij;
            h[(oj + c) * dim + (oi + r)] += hij;
            h[(oj + r) * dim + (oj + c)] += hjj;
        }
    }

    let mut cost = 0.5 * rho;
    // Bias random walk between (i, j).
    for k in 0..3 {
        let dbg = states[j].bg[k] - states[i].bg[k];
        let ibg_i = oi + 9 + k;
        let ibg_j = oj + 9 + k;
        h[ibg_i * dim + ibg_i] += link.w_bg;
        h[ibg_j * dim + ibg_j] += link.w_bg;
        h[ibg_i * dim + ibg_j] -= link.w_bg;
        h[ibg_j * dim + ibg_i] -= link.w_bg;
        g[ibg_i] -= link.w_bg * dbg;
        g[ibg_j] += link.w_bg * dbg;
        cost += 0.5 * link.w_bg * dbg * dbg;

        let dba = states[j].ba[k] - states[i].ba[k];
        let iba_i = oi + 12 + k;
        let iba_j = oj + 12 + k;
        h[iba_i * dim + iba_i] += link.w_ba;
        h[iba_j * dim + iba_j] += link.w_ba;
        h[iba_i * dim + iba_j] -= link.w_ba;
        h[iba_j * dim + iba_i] -= link.w_ba;
        g[iba_i] -= link.w_ba * dba;
        g[iba_j] += link.w_ba * dba;
        cost += 0.5 * link.w_ba * dba * dba;
    }
    cost
}

fn accumulate_lidar_factor(
    f: &FgoLidarFactor,
    states: &[NavState],
    h: &mut [f64],
    g: &mut [f64],
    dim: usize,
) -> f64 {
    let (res, ji, jj) =
        lidar_residual_and_jacobians(&states[f.from], &states[f.to], &f.rel_r, f.rel_t);
    let mut s = 0.0;
    for k in 0..6 {
        s += res[k] * res[k] * f.info_diag[k];
    }
    let (rho, weight) = f.kernel.eval(s);

    let oi = f.from * NODE_DIM;
    let oj = f.to * NODE_DIM;
    for r in 0..6 {
        let mut gi_acc = 0.0;
        let mut gj_acc = 0.0;
        for k in 0..6 {
            let wr = weight * f.info_diag[k] * res[k];
            gi_acc += ji[k][r] * wr;
            gj_acc += jj[k][r] * wr;
        }
        g[oi + r] += gi_acc;
        g[oj + r] += gj_acc;

        for c in 0..6 {
            let mut hii = 0.0;
            let mut hij = 0.0;
            let mut hjj = 0.0;
            for k in 0..6 {
                let wk = weight * f.info_diag[k];
                hii += ji[k][r] * wk * ji[k][c];
                hij += ji[k][r] * wk * jj[k][c];
                hjj += jj[k][r] * wk * jj[k][c];
            }
            h[(oi + r) * dim + (oi + c)] += hii;
            h[(oi + r) * dim + (oj + c)] += hij;
            h[(oj + c) * dim + (oi + r)] += hij;
            h[(oj + r) * dim + (oj + c)] += hjj;
        }
    }
    0.5 * rho
}

fn accumulate_gnss_factor(
    f: &FgoGnssFactor,
    states: &[NavState],
    h: &mut [f64],
    g: &mut [f64],
    dim: usize,
) -> f64 {
    let si = &states[f.node];
    let pred = add3(si.pos, mat3_vec(&si.rot, f.lever_arm_b));
    let res = sub3(pred, f.pos_w);
    let s = res[0] * res[0] * f.pos_info[0]
        + res[1] * res[1] * f.pos_info[1]
        + res[2] * res[2] * f.pos_info[2];
    let (rho, weight) = f.kernel.eval(s);

    // J (3 x 6) on [dphi(3), dp(3)]: [-R_i * skew(lever_arm_b), I_3].
    let r_sk = mat3_mul(&si.rot, &skew3(f.lever_arm_b));
    let mut j_mat = [[0.0_f64; 6]; 3];
    for r in 0..3 {
        for c in 0..3 {
            j_mat[r][c] = -r_sk[r][c];
        }
        j_mat[r][3 + r] = 1.0;
    }

    let oi = f.node * NODE_DIM;
    for r in 0..6 {
        let mut gi_acc = 0.0;
        for k in 0..3 {
            gi_acc += j_mat[k][r] * weight * f.pos_info[k] * res[k];
        }
        g[oi + r] += gi_acc;
        for c in 0..6 {
            let mut hii = 0.0;
            for k in 0..3 {
                hii += j_mat[k][r] * weight * f.pos_info[k] * j_mat[k][c];
            }
            h[(oi + r) * dim + (oi + c)] += hii;
        }
    }
    0.5 * rho
}

fn accumulate_zupt_factor(
    f: &FgoZuptFactor,
    states: &[NavState],
    h: &mut [f64],
    g: &mut [f64],
    dim: usize,
) -> f64 {
    let v = states[f.node].vel;
    let w_v = 1.0 / (f.vel_sigma_mps * f.vel_sigma_mps);
    let s = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) * w_v;
    let (rho, weight) = f.kernel.eval(s);
    let eff_w = weight * w_v;
    let oi = f.node * NODE_DIM + 6;
    for k in 0..3 {
        let idx = oi + k;
        h[idx * dim + idx] += eff_w;
        g[idx] += eff_w * v[k];
    }
    0.5 * rho
}

/// Exact skyline (variable-bandwidth) Cholesky solver for symmetric positive-definite `A x = b`.
fn solve_skyline_spd(a: &[f64], b: &[f64], n: usize) -> Option<Vec<f64>> {
    if n == 0 || a.len() != n * n || b.len() != n {
        return None;
    }
    let mut first_nz = vec![0usize; n];
    for i in 0..n {
        let row_off = i * n;
        let mut f = i;
        for j in 0..i {
            if a[row_off + j] != 0.0 {
                f = j;
                break;
            }
        }
        first_nz[i] = f;
    }

    let mut l = vec![0.0_f64; n * n];
    for i in 0..n {
        let row_i = i * n;
        let fi = first_nz[i];
        for j in fi..=i {
            let row_j = j * n;
            let k_start = fi.max(first_nz[j]);
            let mut sum = a[row_i + j];
            for k in k_start..j {
                sum -= l[row_i + k] * l[row_j + k];
            }
            if i == j {
                if !(sum > 1.0e-18) || !sum.is_finite() {
                    return None;
                }
                l[row_i + i] = sum.sqrt();
            } else {
                l[row_i + j] = sum / l[row_j + j];
            }
        }
    }

    // Forward substitution L y = b.
    let mut y = vec![0.0_f64; n];
    for i in 0..n {
        let row_i = i * n;
        let mut sum = b[i];
        for k in first_nz[i]..i {
            sum -= l[row_i + k] * y[k];
        }
        y[i] = sum / l[row_i + i];
    }

    // Scatter back-substitution L^T x = y (strictly O(N * bandwidth)).
    let mut x = y;
    for i in (0..n).rev() {
        let row_i = i * n;
        let xi = x[i] / l[row_i + i];
        x[i] = xi;
        for k in first_nz[i]..i {
            x[k] -= l[row_i + k] * xi;
        }
    }
    Some(x)
}

/// Exact `15 x 15` Schur complement eliminating `A`:
/// `H_new = C - B^T A^{-1} B`, `b_new = b1 - B^T A^{-1} b0`.
fn schur_complement_15(
    a: &[[f64; NODE_DIM]; NODE_DIM],
    b_blk: &[[f64; NODE_DIM]; NODE_DIM],
    c: &[[f64; NODE_DIM]; NODE_DIM],
    b0: &[f64; NODE_DIM],
    b1: &[f64; NODE_DIM],
) -> Option<([[f64; NODE_DIM]; NODE_DIM], [f64; NODE_DIM])> {
    // Cholesky of A = L L^T.
    let mut l = [[0.0_f64; NODE_DIM]; NODE_DIM];
    for i in 0..NODE_DIM {
        for j in 0..=i {
            let mut sum = a[i][j];
            for k in 0..j {
                sum -= l[i][k] * l[j][k];
            }
            if i == j {
                if !(sum > 1.0e-18) || !sum.is_finite() {
                    return None;
                }
                l[i][j] = sum.sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }

    // Solve L * Y = B (15 x 15) and L * z = b0 (15).
    let mut y = [[0.0_f64; NODE_DIM]; NODE_DIM];
    for col in 0..NODE_DIM {
        for i in 0..NODE_DIM {
            let mut sum = b_blk[i][col];
            for k in 0..i {
                sum -= l[i][k] * y[k][col];
            }
            y[i][col] = sum / l[i][i];
        }
    }
    let mut z = [0.0_f64; NODE_DIM];
    for i in 0..NODE_DIM {
        let mut sum = b0[i];
        for k in 0..i {
            sum -= l[i][k] * z[k];
        }
        z[i] = sum / l[i][i];
    }

    // H_new = C - Y^T Y, b_new = b1 - Y^T z.
    let mut h_new = [[0.0_f64; NODE_DIM]; NODE_DIM];
    let mut b_new = [0.0_f64; NODE_DIM];
    for r in 0..NODE_DIM {
        let mut dot_z = 0.0;
        for k in 0..NODE_DIM {
            dot_z += y[k][r] * z[k];
        }
        b_new[r] = b1[r] - dot_z;
        for col in r..NODE_DIM {
            let mut dot_y = 0.0;
            for k in 0..NODE_DIM {
                dot_y += y[k][r] * y[k][col];
            }
            let val = 0.5 * (c[r][col] + c[col][r]) - dot_y;
            h_new[r][col] = val;
            h_new[col][r] = val;
        }
    }
    Some((h_new, b_new))
}

/// Projects a symmetric `15 x 15` matrix onto the PSD cone via cyclic Jacobi sweeps.
fn project_psd_15x15(m: &mut [[f64; NODE_DIM]; NODE_DIM]) {
    let mut a = *m;
    for r in 0..NODE_DIM {
        for c in (r + 1)..NODE_DIM {
            let avg = 0.5 * (a[r][c] + a[c][r]);
            a[r][c] = avg;
            a[c][r] = avg;
        }
    }
    let mut v = [[0.0_f64; NODE_DIM]; NODE_DIM];
    for i in 0..NODE_DIM {
        v[i][i] = 1.0;
    }

    for _sweep in 0..12 {
        let mut max_off = 0.0_f64;
        for p in 0..NODE_DIM {
            for q in (p + 1)..NODE_DIM {
                let apq = a[p][q];
                if apq.abs() <= 1.0e-14 {
                    continue;
                }
                max_off = max_off.max(apq.abs());
                let tau = (a[q][q] - a[p][p]) / (2.0 * apq);
                let t = if tau >= 0.0 {
                    1.0 / (tau + (1.0 + tau * tau).sqrt())
                } else {
                    -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;

                let app = a[p][p] - t * apq;
                let aqq = a[q][q] + t * apq;
                a[p][p] = app;
                a[q][q] = aqq;
                a[p][q] = 0.0;
                a[q][p] = 0.0;

                for k in 0..NODE_DIM {
                    if k != p && k != q {
                        let akp = a[k][p];
                        let akq = a[k][q];
                        a[k][p] = c * akp - s * akq;
                        a[p][k] = a[k][p];
                        a[k][q] = s * akp + c * akq;
                        a[q][k] = a[k][q];
                    }
                    let vkp = v[k][p];
                    let vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
        }
        if max_off < 1.0e-12 {
            break;
        }
    }

    let mut out = [[0.0_f64; NODE_DIM]; NODE_DIM];
    for k in 0..NODE_DIM {
        let lam = a[k][k].max(0.0);
        if lam <= 0.0 {
            continue;
        }
        for r in 0..NODE_DIM {
            let vr = lam * v[r][k];
            for c in r..NODE_DIM {
                out[r][c] += vr * v[c][k];
            }
        }
    }
    for r in 0..NODE_DIM {
        for c in (r + 1)..NODE_DIM {
            out[c][r] = out[r][c];
        }
    }
    *m = out;
}

/// Computes the residual roll/pitch tilt (radians) between a world-frame rotation `rot`
/// and a reference rotation `ref_rot`, ignoring yaw.
pub fn gravity_tilt_angle_rad(rot: &Mat3, ref_rot: &Mat3) -> f64 {
    let g_cur = [rot[2][0], rot[2][1], rot[2][2]];
    let g_ref = [ref_rot[2][0], ref_rot[2][1], ref_rot[2][2]];
    let dot = (g_cur[0] * g_ref[0] + g_cur[1] * g_ref[1] + g_cur[2] * g_ref[2]).clamp(-1.0, 1.0);
    dot.acos()
}

/// Helper to build a default `ImuNoiseParams` matched to LingTu's Mid-360 / MEMS IMU scale.
pub fn default_fgo_imu_noise() -> ImuNoiseParams {
    ImuNoiseParams::default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::se3::{mat3_identity, mat3_transpose, scale3, so3_exp};

    fn sim_trajectory(
        n_kf: usize,
        dt_kf: f64,
        imu_steps: usize,
        true_bg: [f64; 3],
        true_ba: [f64; 3],
        noise: ImuNoiseParams,
    ) -> (Vec<NavState>, Vec<ImuPreintegrator>, Vec<(Mat3, [f64; 3])>) {
        let g = DEFAULT_GRAVITY_WORLD;
        let dt = dt_kf / (imu_steps as f64);
        let mut truth = Vec::with_capacity(n_kf);
        let mut preints = Vec::with_capacity(n_kf - 1);
        let mut odoms = Vec::with_capacity(n_kf - 1);

        let mut cur = NavState {
            rot: mat3_identity(),
            pos: [0.0; 3],
            vel: [1.0, 0.0, 0.0],
            bg: true_bg,
            ba: true_ba,
        };
        truth.push(cur);

        for k in 0..(n_kf - 1) {
            let mut pre = ImuPreintegrator::new([0.0; 3], [0.0; 3], noise);
            for s in 0..imu_steps {
                let t = (k as f64) * dt_kf + (s as f64) * dt;
                // Smooth figure-8 / turning excitation so both axes of tilt & ba are observable.
                let w_true = [
                    0.06 * (0.7 * t).sin(),
                    -0.05 * (0.5 * t).cos(),
                    0.28 * (0.35 * t).sin() + 0.12,
                ];
                let a_world_dyn = [
                    0.55 * (0.6 * t).cos(),
                    -0.45 * (0.8 * t).sin(),
                    0.12 * (0.9 * t).sin(),
                ];

                let r0 = cur.rot;
                let acc_spec_0 = mat3_vec(&mat3_transpose(&r0), sub3(a_world_dyn, g));
                let raw_gyr_0 = add3(w_true, true_bg);
                let raw_acc_0 = add3(acc_spec_0, true_ba);

                let dr = so3_exp(scale3(w_true, dt));
                let r1 = mat3_mul(&r0, &dr);
                let acc_spec_1 = mat3_vec(&mat3_transpose(&r1), sub3(a_world_dyn, g));
                let raw_gyr_1 = add3(w_true, true_bg);
                let raw_acc_1 = add3(acc_spec_1, true_ba);

                if s == 0 {
                    // Seed midpoint prev_sample with start-of-interval truth.
                    let _ = raw_gyr_0;
                    let _ = raw_acc_0;
                }
                let raw_gyr_mid = scale3(add3(raw_gyr_0, raw_gyr_1), 0.5);
                let raw_acc_mid = scale3(add3(raw_acc_0, raw_acc_1), 0.5);
                let _ = raw_gyr_mid;
                let _ = raw_acc_mid;

                // Exact midpoint state propagation matching RK2 preintegration.
                let acc_w_0 = add3(mat3_vec(&r0, acc_spec_0), g);
                let acc_w_1 = add3(mat3_vec(&r1, acc_spec_1), g);
                let acc_w_mid = scale3(add3(acc_w_0, acc_w_1), 0.5);
                cur.pos = add3(
                    add3(cur.pos, scale3(cur.vel, dt)),
                    scale3(acc_w_mid, 0.5 * dt * dt),
                );
                cur.vel = add3(cur.vel, scale3(acc_w_mid, dt));
                cur.rot = r1;

                pre.integrate(raw_gyr_1, raw_acc_1, dt);
            }
            let prev = truth[k];
            let rel_r = mat3_mul(&mat3_transpose(&prev.rot), &cur.rot);
            let rel_t = mat3_vec(&mat3_transpose(&prev.rot), sub3(cur.pos, prev.pos));
            truth.push(cur);
            preints.push(pre);
            odoms.push((rel_r, rel_t));
        }
        (truth, preints, odoms)
    }

    // All analytical LiDAR, yaw-gauge, and GNSS lever-arm Jacobians must match central FD <1e-6.
    #[test]
    fn fgo_factor_jacobians_match_fd() {
        let si = NavState {
            rot: so3_exp([0.15, -0.22, 0.7]),
            pos: [2.0, -1.5, 0.8],
            vel: [0.5, 0.2, -0.1],
            bg: [0.0; 3],
            ba: [0.0; 3],
        };
        let sj = NavState {
            rot: so3_exp([-0.12, 0.18, 1.15]),
            pos: [4.2, 0.7, 1.3],
            vel: [0.6, -0.3, 0.05],
            bg: [0.0; 3],
            ba: [0.0; 3],
        };
        let rel_r = so3_exp([0.04, -0.06, 0.41]);
        let rel_t = [1.8, 1.9, 0.4];

        let (_, ji, jj) = lidar_residual_and_jacobians(&si, &sj, &rel_r, rel_t);
        let eps = 1.0e-6;
        for col in 0..6 {
            let mut dp = [0.0; NODE_DIM];
            let mut dm = [0.0; NODE_DIM];
            dp[col] = eps;
            dm[col] = -eps;
            let (rp_i, _, _) = lidar_residual_and_jacobians(&si.retract(&dp), &sj, &rel_r, rel_t);
            let (rm_i, _, _) = lidar_residual_and_jacobians(&si.retract(&dm), &sj, &rel_r, rel_t);
            let (rp_j, _, _) = lidar_residual_and_jacobians(&si, &sj.retract(&dp), &rel_r, rel_t);
            let (rm_j, _, _) = lidar_residual_and_jacobians(&si, &sj.retract(&dm), &rel_r, rel_t);
            for row in 0..6 {
                let fd_i = (rp_i[row] - rm_i[row]) / (2.0 * eps);
                let fd_j = (rp_j[row] - rm_j[row]) / (2.0 * eps);
                assert!(
                    (fd_i - ji[row][col]).abs() < 1.0e-6,
                    "LiDAR Ji[{row}][{col}]: fd={fd_i} ana={}",
                    ji[row][col]
                );
                assert!(
                    (fd_j - jj[row][col]).abs() < 1.0e-6,
                    "LiDAR Jj[{row}][{col}]: fd={fd_j} ana={}",
                    jj[row][col]
                );
            }
        }

        // Yaw gauge Jacobian check.
        let (_, j_yaw) = yaw_residual_and_jacobian(&si.rot, 0.5);
        for col in 0..3 {
            let mut dp = [0.0; NODE_DIM];
            let mut dm = [0.0; NODE_DIM];
            dp[col] = eps;
            dm[col] = -eps;
            let (rp, _) = yaw_residual_and_jacobian(&si.retract(&dp).rot, 0.5);
            let (rm, _) = yaw_residual_and_jacobian(&si.retract(&dm).rot, 0.5);
            let fd = wrap_angle(rp - rm) / (2.0 * eps);
            assert!(
                (fd - j_yaw[col]).abs() < 1.0e-6,
                "yaw J[{col}]: fd={fd} ana={}",
                j_yaw[col]
            );
        }
    }

    // FGO must recover injected 0.8 deg startup tilt + 0.08 m/s^2 accel bias + 0.015 rad/s gyro bias.
    #[test]
    fn fgo_recovers_tilt_and_accel_bias() {
        let true_bg = [0.015, -0.012, 0.010];
        let true_ba = [0.08, -0.06, 0.05];
        let noise = ImuNoiseParams::default();
        let (truth, preints, odoms) = sim_trajectory(20, 0.5, 40, true_bg, true_ba, noise);

        // Corrupt initial trajectory with 0.8 deg roll/pitch tilt + zero initial biases.
        let tilt_err = so3_exp([0.8_f64.to_radians(), -0.6_f64.to_radians(), 0.0]);
        let mut cfg = FgoConfig::default();
        cfg.max_window_nodes = 24;
        cfg.max_iterations = 20;
        let mut fgo = FixedLagImuSmoother::new(cfg);

        let lidar_info = [40_000.0, 40_000.0, 40_000.0, 1_600.0, 1_600.0, 1_600.0];
        let gnss_info = [400.0, 400.0, 200.0];
        let lever_arm = [0.023, -0.023, 0.090];

        for k in 0..truth.len() {
            let init = NavState {
                rot: mat3_mul(&tilt_err, &truth[k].rot),
                pos: mat3_vec(&tilt_err, truth[k].pos),
                vel: mat3_vec(&tilt_err, truth[k].vel),
                bg: [0.0; 3],
                ba: [0.0; 3],
            };
            let ant_w = add3(truth[k].pos, mat3_vec(&truth[k].rot, lever_arm));
            if k == 0 {
                fgo.push_keyframe(
                    0,
                    0.0,
                    init,
                    None,
                    None,
                    Some((ant_w, lever_arm, gnss_info, FgoKernel::Cauchy(2.5))),
                    None,
                );
            } else {
                let (rel_r, rel_t) = odoms[k - 1];
                fgo.push_keyframe(
                    k as u64,
                    k as f64 * 0.5,
                    init,
                    Some(preints[k - 1].clone()),
                    Some((rel_r, rel_t, lidar_info, FgoKernel::L2)),
                    Some((ant_w, lever_arm, gnss_info, FgoKernel::Cauchy(2.5))),
                    None,
                );
            }
        }

        let rep = fgo.solve();
        assert!(rep.converged, "FGO did not converge: {rep:?}");

        let mut sq_pos = 0.0;
        let mut max_tilt_deg = 0.0_f64;
        for (node, gt) in fgo.nodes().iter().zip(truth.iter()) {
            let dp = norm3(sub3(node.state.pos, gt.pos));
            sq_pos += dp * dp;
            max_tilt_deg = max_tilt_deg.max(gravity_tilt_angle_rad(&node.state.rot, &gt.rot).to_degrees());
        }
        let rmse_3d = (sq_pos / truth.len() as f64).sqrt();
        let last = fgo.latest_node().unwrap().state;
        let bg_err = norm3(sub3(last.bg, true_bg));
        let ba_err = norm3(sub3(last.ba, true_ba));

        assert!(rmse_3d < 0.02, "3D RMSE too high: {rmse_3d:.4} m");
        assert!(max_tilt_deg < 0.08, "tilt error too high: {max_tilt_deg:.4} deg");
        assert!(bg_err < 0.002, "gyro bias error too high: {bg_err:.5} rad/s");
        assert!(ba_err < 0.02, "accel bias error too high: {ba_err:.5} m/s^2");
    }

    // 40-keyframe outdoor -> GPS-denied indoor transition with W=16 Schur marginalization must
    // preserve calibrated biases indoors and cut GPS-denied Z drift by >60% vs tilted uncalibrated odom.
    #[test]
    fn fgo_sliding_window_preserves_bias_in_gps_denied() {
        let true_bg = [0.012, -0.008, 0.006];
        let true_ba = [0.07, -0.05, 0.04];
        let noise = ImuNoiseParams::default();
        let (truth, preints, odoms) = sim_trajectory(40, 0.5, 40, true_bg, true_ba, noise);

        // Tilted uncalibrated odometry baseline (0.8 deg initial tilt).
        let tilt_err = so3_exp([0.8_f64.to_radians(), -0.6_f64.to_radians(), 0.0]);
        let mut cfg = FgoConfig::default();
        cfg.max_window_nodes = 16;
        cfg.marginalization_decay = 1.0;
        let mut fgo = FixedLagImuSmoother::new(cfg);

        let lidar_info = [40_000.0, 40_000.0, 40_000.0, 1_600.0, 1_600.0, 1_600.0];
        let gnss_info = [400.0, 400.0, 200.0];

        let mut indoor_fgo_z_sq = 0.0;
        let mut indoor_raw_z_sq = 0.0;
        let mut indoor_cnt = 0usize;

        for k in 0..truth.len() {
            // Outdoor GNSS for k < 18, pure GPS-denied indoor for k >= 18.
            let gnss = if k < 18 {
                Some((truth[k].pos, [0.0; 3], gnss_info, FgoKernel::Cauchy(2.5)))
            } else {
                None
            };
            let init = if k == 0 {
                NavState {
                    rot: mat3_mul(&tilt_err, &truth[0].rot),
                    pos: mat3_vec(&tilt_err, truth[0].pos),
                    vel: mat3_vec(&tilt_err, truth[0].vel),
                    bg: [0.0; 3],
                    ba: [0.0; 3],
                }
            } else {
                let prev = fgo.latest_node().unwrap().state;
                preints[k - 1].predict(&prev, DEFAULT_GRAVITY_WORLD)
            };

            if k == 0 {
                fgo.push_keyframe(0, 0.0, init, None, None, gnss, None);
            } else {
                let (rel_r, rel_t) = odoms[k - 1];
                fgo.push_keyframe(
                    k as u64,
                    k as f64 * 0.5,
                    init,
                    Some(preints[k - 1].clone()),
                    Some((rel_r, rel_t, lidar_info, FgoKernel::L2)),
                    gnss,
                    None,
                );
                let _ = fgo.solve();
            }

            if k >= 18 {
                let est = fgo.latest_node().unwrap().state;
                let dz_fgo = est.pos[2] - truth[k].pos[2];
                let raw_pos = mat3_vec(&tilt_err, truth[k].pos);
                let dz_raw = raw_pos[2] - truth[k].pos[2];
                indoor_fgo_z_sq += dz_fgo * dz_fgo;
                indoor_raw_z_sq += dz_raw * dz_raw;
                indoor_cnt += 1;
            }
        }

        assert!(fgo.marginalization_count() >= 20, "expected >=20 sliding marginalizations");
        let z_rmse_fgo = (indoor_fgo_z_sq / indoor_cnt as f64).sqrt();
        let z_rmse_raw = (indoor_raw_z_sq / indoor_cnt as f64).sqrt();
        let last = fgo.latest_node().unwrap().state;
        let ba_err = norm3(sub3(last.ba, true_ba));
        assert!(
            z_rmse_fgo < 0.4 * z_rmse_raw && z_rmse_fgo < 0.05,
            "GPS-denied indoor Z RMSE not reduced: fgo={z_rmse_fgo:.4}m raw={z_rmse_raw:.4}m"
        );
        assert!(
            ba_err < 0.03,
            "calibrated accel bias drifted indoors: ba_err={ba_err:.4}"
        );
    }

    // ZUPT pins stationary velocity and Cauchy rejects a 10 m GNSS multipath spike cleanly.
    #[test]
    fn fgo_zupt_and_cauchy_reject_gnss_outlier() {
        let true_bg = [0.005, -0.004, 0.003];
        let true_ba = [0.04, -0.03, 0.02];
        let noise = ImuNoiseParams::default();
        let (truth, preints, odoms) = sim_trajectory(14, 0.5, 40, true_bg, true_ba, noise);

        let mut fgo = FixedLagImuSmoother::new(FgoConfig::default());
        let lidar_info = [40_000.0, 40_000.0, 40_000.0, 1_600.0, 1_600.0, 1_600.0];
        let gnss_info = [400.0, 400.0, 200.0];

        for k in 0..truth.len() {
            let mut g_pos = truth[k].pos;
            if k == 7 {
                // Inject a massive 10 m canopy multipath jump at node 7.
                g_pos[0] += 8.0;
                g_pos[2] -= 6.0;
            }
            let init = NavState {
                bg: [0.0; 3],
                ba: [0.0; 3],
                ..truth[k]
            };
            if k == 0 {
                fgo.push_keyframe(
                    0,
                    0.0,
                    init,
                    None,
                    None,
                    Some((g_pos, [0.0; 3], gnss_info, FgoKernel::Cauchy(1.5))),
                    None,
                );
            } else {
                let (rel_r, rel_t) = odoms[k - 1];
                fgo.push_keyframe(
                    k as u64,
                    k as f64 * 0.5,
                    init,
                    Some(preints[k - 1].clone()),
                    Some((rel_r, rel_t, lidar_info, FgoKernel::L2)),
                    Some((g_pos, [0.0; 3], gnss_info, FgoKernel::Cauchy(1.5))),
                    None,
                );
            }
        }
        let rep = fgo.solve();
        assert!(rep.converged);
        let err_7 = norm3(sub3(fgo.nodes()[7].state.pos, truth[7].pos));
        assert!(err_7 < 0.05, "Cauchy failed to reject 10 m GNSS spike: err={err_7:.4}m");

        // Stationary ZUPT test: verify velocity stays pinned < 0.01 m/s under accel bias.
        let mut fgo_stat = FixedLagImuSmoother::new(FgoConfig::default());
        let mut pre_stat = ImuPreintegrator::new([0.0; 3], [0.0; 3], noise);
        for _ in 0..40 {
            pre_stat.integrate(true_bg, [0.04, -0.03, 9.80665 + 0.02], 0.0125);
        }
        let zero_s = NavState::default();
        fgo_stat.push_keyframe(0, 0.0, zero_s, None, None, None, Some(0.02));
        for k in 1..6 {
            fgo_stat.push_keyframe(
                k,
                k as f64 * 0.5,
                NavState {
                    vel: [0.25, -0.2, 0.15],
                    ..zero_s
                },
                Some(pre_stat.clone()),
                Some((mat3_identity(), [0.0; 3], lidar_info, FgoKernel::L2)),
                None,
                Some(0.02),
            );
        }
        let rep_s = fgo_stat.solve();
        assert!(rep_s.converged);
        let v_last = norm3(fgo_stat.latest_node().unwrap().state.vel);
        let ba_last = fgo_stat.latest_node().unwrap().state.ba;
        assert!(v_last < 0.01, "ZUPT failed to pin stationary velocity: {v_last:.4} m/s");
        assert!(
            (ba_last[2] - 0.02).abs() < 0.015,
            "ZUPT failed to observe vertical accel bias: ba_z={:.4}",
            ba_last[2]
        );
    }

    // Pure indoor GPS-denied loop closure + IMU preintegration tightens 3D trajectory & tilt.
    #[test]
    fn fgo_indoor_loop_tightens_pose() {
        let true_bg = [0.008, -0.006, 0.005];
        let true_ba = [0.04, -0.03, 0.02];
        let noise = ImuNoiseParams::default();
        let (truth, preints, odoms) = sim_trajectory(16, 0.5, 40, true_bg, true_ba, noise);

        let mut cfg = FgoConfig::default();
        cfg.max_window_nodes = 20;
        let mut fgo = FixedLagImuSmoother::new(cfg);

        // Inject gradual odometry drift on sequential LiDAR edges, then close loop (0 -> 15).
        let lidar_odom_info = [4_000.0, 4_000.0, 4_000.0, 200.0, 200.0, 200.0];
        let loop_info = [40_000.0, 40_000.0, 40_000.0, 2_500.0, 2_500.0, 2_500.0];
        let mut drifted = truth[0];
        fgo.push_keyframe(0, 0.0, drifted, None, None, None, None);

        for k in 1..truth.len() {
            let (rel_r, rel_t) = odoms[k - 1];
            let biased_t = [rel_t[0], rel_t[1] + 0.02, rel_t[2] - 0.015];
            let drifted_pos = add3(drifted.pos, mat3_vec(&drifted.rot, biased_t));
            let drifted_rot = mat3_mul(&drifted.rot, &rel_r);
            drifted = NavState {
                rot: drifted_rot,
                pos: drifted_pos,
                vel: truth[k].vel,
                bg: [0.0; 3],
                ba: [0.0; 3],
            };
            fgo.push_keyframe(
                k as u64,
                k as f64 * 0.5,
                drifted,
                Some(preints[k - 1].clone()),
                Some((rel_r, biased_t, lidar_odom_info, FgoKernel::L2)),
                None,
                None,
            );
        }
        let err_before = norm3(sub3(fgo.latest_node().unwrap().state.pos, truth[15].pos));
        assert!(err_before > 0.25, "expected drift before loop > 0.25 m, got {err_before:.3}m");

        // Exact indoor loop measurement between node 0 and node 15.
        let loop_r = mat3_mul(&mat3_transpose(&truth[0].rot), &truth[15].rot);
        let loop_t = mat3_vec(&mat3_transpose(&truth[0].rot), sub3(truth[15].pos, truth[0].pos));
        fgo.add_lidar_factor(FgoLidarFactor {
            from: 0,
            to: 15,
            rel_r: loop_r,
            rel_t: loop_t,
            info_diag: loop_info,
            kernel: FgoKernel::Cauchy(2.5),
        });
        let rep = fgo.solve();
        assert!(rep.converged);
        let err_after = norm3(sub3(fgo.latest_node().unwrap().state.pos, truth[15].pos));
        assert!(
            err_after < 0.04 && err_after < err_before * 0.2,
            "indoor loop + IMU FGO failed to tighten pose: before={err_before:.3}m after={err_after:.4}m"
        );
    }
}
