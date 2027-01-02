//! Global 45 m 2D max-height ScanContext place recognition and persistent
//! Pairwise Consistency Maximization (PCM) maximum-clique loop verification.
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std` only).
//! References:
//! - Kim & Kim, "Scan Context: Egocentric Spatial Descriptor for Place Recognition
//!   Within 3D Point Cloud Map" (IROS 2018)
//! - Mangelson et al., "Pairwise Consistent Measurement Set Maximization for Robust
//!   Multi-Robot Map Merging" (ICRA 2018)

use crate::se3::{
    between_poses, compose_pose, gravity_body_pose, inverse_pose, norm3, so3_log, LtMapOptPoint,
    LtMapOptPose, RigidTransform, TWO_PI,
};

pub const SC_RINGS: usize = 20;
pub const SC_SECTORS: usize = 60;
pub const SC_CELLS: usize = SC_RINGS * SC_SECTORS;
pub const SC_MAX_RADIUS_M: f64 = 45.0;
pub const SC_MIN_RADIUS_M: f64 = 0.5;
pub const SC_Z_MIN_M: f64 = -3.0;
pub const SC_Z_MAX_M: f64 = 15.0;

#[derive(Clone, Debug)]
pub struct ScanContext {
    /// Flattened `[ring * SC_SECTORS + sector]` storing max shifted height `z - SC_Z_MIN_M` (>0 occupied).
    matrix: [f32; SC_CELLS],
    /// L2-normalized per-ring mean height (strictly 360-deg yaw invariant).
    ring_key: [f32; SC_RINGS],
    /// Per-sector mean height for fast circular shift pre-ranking.
    sector_key: [f32; SC_SECTORS],
    /// Precomputed L2 norm of each column (sector) for fast cosine similarity.
    col_norms: [f32; SC_SECTORS],
    occupied_cells: usize,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ScanContextMatch {
    /// Best column-wise cosine similarity in `[0, 1]`.
    pub similarity: f64,
    /// Relative yaw `theta` such that `R_z(theta) * query_grav ≈ target_grav`.
    pub yaw_rad: f64,
    /// Margin between best yaw mode and strongest non-adjacent yaw mode (>= 3 sectors away).
    pub yaw_margin: f64,
}

impl ScanContext {
    /// Builds a 45 m 2D max-height ScanContext from body-frame points leveled to IMU gravity.
    /// Because the descriptor is origin-centered and gravity-leveled, it is invariant to PGO
    /// updates in `(x, y, z, yaw)` and never needs recomputation after loop closure.
    pub fn from_body_gravity(body_points: &[LtMapOptPoint], gravity_ref: LtMapOptPose) -> Self {
        let tf = RigidTransform::from_pose(gravity_body_pose(gravity_ref));
        let mut matrix = [0.0_f32; SC_CELLS];
        let mut occupied_cells = 0usize;
        let inv_dr = (SC_RINGS as f64) / SC_MAX_RADIUS_M;
        let inv_dtheta = (SC_SECTORS as f64) / TWO_PI;

        for &p in body_points {
            if !p.is_finite() {
                continue;
            }
            let g = tf.apply(p.x as f64, p.y as f64, p.z as f64);
            let r = g[0].hypot(g[1]);
            if r < SC_MIN_RADIUS_M || r >= SC_MAX_RADIUS_M {
                continue;
            }
            if g[2] < SC_Z_MIN_M || g[2] > SC_Z_MAX_M {
                continue;
            }
            let ring = ((r * inv_dr).floor() as usize).min(SC_RINGS - 1);
            let mut theta = g[1].atan2(g[0]);
            if theta < 0.0 {
                theta += TWO_PI;
            }
            let sector = ((theta * inv_dtheta).floor() as usize) % SC_SECTORS;
            // Shift above zero so height 0.0 uniquely means "empty cell".
            let h = (g[2] - SC_Z_MIN_M + 0.1) as f32;
            let idx = ring * SC_SECTORS + sector;
            if matrix[idx] == 0.0 {
                occupied_cells += 1;
            }
            if h > matrix[idx] {
                matrix[idx] = h;
            }
        }

        let mut ring_key = [0.0_f32; SC_RINGS];
        let mut ring_norm_sq = 0.0_f64;
        for r in 0..SC_RINGS {
            let row = &matrix[r * SC_SECTORS..(r + 1) * SC_SECTORS];
            let sum: f32 = row.iter().copied().sum();
            let mean = sum / (SC_SECTORS as f32);
            ring_key[r] = mean;
            ring_norm_sq += (mean as f64) * (mean as f64);
        }
        if ring_norm_sq > 1e-12 {
            let inv = (1.0 / ring_norm_sq.sqrt()) as f32;
            for v in &mut ring_key {
                *v *= inv;
            }
        }

        let mut sector_key = [0.0_f32; SC_SECTORS];
        let mut col_norms = [0.0_f32; SC_SECTORS];
        for s in 0..SC_SECTORS {
            let mut sum = 0.0_f32;
            let mut nsq = 0.0_f32;
            for r in 0..SC_RINGS {
                let v = matrix[r * SC_SECTORS + s];
                sum += v;
                nsq += v * v;
            }
            sector_key[s] = sum / (SC_RINGS as f32);
            col_norms[s] = nsq.sqrt();
        }

        Self {
            matrix,
            ring_key,
            sector_key,
            col_norms,
            occupied_cells,
        }
    }

    #[inline]
    pub fn occupied_cells(&self) -> usize {
        self.occupied_cells
    }

    /// O(1) rotation-invariant RingKey cosine similarity (`20` multiply-adds).
    #[inline]
    pub fn ring_similarity(&self, other: &Self) -> f64 {
        if self.occupied_cells < 16 || other.occupied_cells < 16 {
            return 0.0;
        }
        let mut dot = 0.0_f64;
        for r in 0..SC_RINGS {
            dot += (self.ring_key[r] as f64) * (other.ring_key[r] as f64);
        }
        dot.clamp(0.0, 1.0)
    }

    /// Exact column-wise cosine similarity when `query` sectors are shifted by `+shift`
    /// (`target_sector = (query_sector + shift) % SC_SECTORS`, i.e. `R_z(yaw) * query ≈ target`).
    fn column_cosine_at_shift(&self, query: &Self, shift: usize) -> f64 {
        let mut sim_sum = 0.0_f64;
        let mut valid_cols = 0usize;
        for qs in 0..SC_SECTORS {
            let ts = (qs + shift) % SC_SECTORS;
            let qn = query.col_norms[qs];
            let tn = self.col_norms[ts];
            if qn <= 1e-6 && tn <= 1e-6 {
                continue;
            }
            valid_cols += 1;
            if qn <= 1e-6 || tn <= 1e-6 {
                continue;
            }
            let mut dot = 0.0_f32;
            for r in 0..SC_RINGS {
                dot += self.matrix[r * SC_SECTORS + ts] * query.matrix[r * SC_SECTORS + qs];
            }
            sim_sum += ((dot / (qn * tn)) as f64).clamp(0.0, 1.0);
        }
        if valid_cols < 8 {
            return 0.0;
        }
        sim_sum / (valid_cols as f64)
    }

    /// Matches `query` against `self` (target) across all 360 deg via SectorKey pre-ranking
    /// and exact 2D column-cosine scoring, returning best similarity, yaw, and yaw margin.
    pub fn match_query(&self, query: &Self) -> ScanContextMatch {
        if self.occupied_cells < 16 || query.occupied_cells < 16 {
            return ScanContextMatch::default();
        }
        // Rank all 60 circular shifts via 1D SectorKey correlation (~3,600 ops).
        let mut shift_scores = [(0usize, 0.0_f32); SC_SECTORS];
        for shift in 0..SC_SECTORS {
            let mut acc = 0.0_f32;
            for qs in 0..SC_SECTORS {
                let ts = (qs + shift) % SC_SECTORS;
                acc += self.sector_key[ts] * query.sector_key[qs];
            }
            shift_scores[shift] = (shift, acc);
        }
        shift_scores.sort_by(|a, b| b.1.total_cmp(&a.1));

        // Evaluate exact 2D column cosine on Top-6 distinct shifts + their +/-1 neighbors.
        let mut evaluated = [false; SC_SECTORS];
        let mut scored: [(usize, f64); SC_SECTORS] = [(0, -1.0); SC_SECTORS];
        let mut scored_len = 0usize;
        for &(base_shift, _) in shift_scores.iter().take(6) {
            for delta in [SC_SECTORS - 1, 0, 1] {
                let s = (base_shift + delta) % SC_SECTORS;
                if !evaluated[s] {
                    evaluated[s] = true;
                    let sim = self.column_cosine_at_shift(query, s);
                    scored[scored_len] = (s, sim);
                    scored_len += 1;
                }
            }
        }
        scored[..scored_len].sort_by(|a, b| b.1.total_cmp(&a.1));
        if scored_len == 0 || scored[0].1 <= 0.0 {
            return ScanContextMatch::default();
        }
        let (best_shift, best_sim) = scored[0];
        let mut second_mode_sim = 0.0_f64;
        for &(s, sim) in &scored[1..scored_len] {
            let raw_diff = s.abs_diff(best_shift);
            let circ_diff = raw_diff.min(SC_SECTORS - raw_diff);
            if circ_diff >= 3 {
                second_mode_sim = sim;
                break;
            }
        }
        let raw_yaw = (best_shift as f64) * (TWO_PI / (SC_SECTORS as f64));
        let yaw_rad = raw_yaw.sin().atan2(raw_yaw.cos());
        ScanContextMatch {
            similarity: best_sim,
            yaw_rad,
            yaw_margin: (best_sim - second_mode_sim).max(0.0),
        }
    }
}

// ============================================================================
// Persistent Pairwise Consistency Maximization (PCM) Maximum Clique Verifier
// ============================================================================

const MAX_PCM_HISTORY: usize = 96;

#[derive(Clone, Copy, Debug)]
pub struct PcmCandidate {
    pub current: usize,
    pub previous: usize,
    pub cur_session: u32,
    pub prev_session: u32,
    pub cur_odom: LtMapOptPose,
    pub prev_odom: LtMapOptPose,
    pub measurement: LtMapOptPose,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PcmResult {
    /// Size of the largest mutually consistent SE(3) clique containing the new candidate (>= 1).
    pub clique_size: usize,
    /// Closest consistent supporting candidate for telemetry (`-1` if none).
    pub support_current: i32,
    pub support_previous: i32,
    pub consistency_translation_m: f64,
    pub consistency_rotation_rad: f64,
    /// True if at least one spatially independent earlier observation was compared.
    pub compared: bool,
}

pub struct PcmVerifier {
    history: Vec<PcmCandidate>,
}

impl Default for PcmVerifier {
    fn default() -> Self {
        Self::new()
    }
}

impl PcmVerifier {
    pub fn new() -> Self {
        Self {
            history: Vec::with_capacity(MAX_PCM_HISTORY),
        }
    }

    pub fn clear(&mut self) {
        self.history.clear();
    }

    pub fn len(&self) -> usize {
        self.history.len()
    }

    pub fn is_empty(&self) -> bool {
        self.history.is_empty()
    }

    pub fn has_near_anchor(&self, anchor: usize, half_window: usize) -> bool {
        self.history
            .iter()
            .any(|p| p.previous.abs_diff(anchor) <= half_window)
    }

    /// Evaluates pairwise SE(3) cycle consistency between two loop observations.
    /// Returns `Some((trans_err_m, rot_err_rad))` when spatially separated by >= `confirm_dist_m`.
    fn pairwise_cycle_error(
        a: &PcmCandidate,
        b: &PcmCandidate,
        confirm_dist_m: f64,
    ) -> Option<(f64, f64)> {
        if a.current == b.current
            || a.current == b.previous
            || b.current == a.previous
            || a.cur_session != b.cur_session
            || a.prev_session != b.prev_session
        {
            return None;
        }
        let source_delta = between_poses(a.cur_odom, b.cur_odom);
        if norm3([source_delta.x, source_delta.y, source_delta.z]) < confirm_dist_m {
            return None;
        }
        let target_delta = between_poses(a.prev_odom, b.prev_odom);
        let predicted = compose_pose(
            compose_pose(inverse_pose(source_delta), a.measurement),
            target_delta,
        );
        let cycle = between_poses(predicted, b.measurement);
        let trans = norm3([cycle.x, cycle.y, cycle.z]);
        let rot = norm3(so3_log(&RigidTransform::from_pose(cycle).r));
        if trans.is_finite() && rot.is_finite() {
            Some((trans, rot))
        } else {
            None
        }
    }

    /// Evaluates the maximum mutually consistent SE(3) clique containing `cand`, then records
    /// `cand` in persistent spatial-independent history (never discarded on single accept).
    pub fn evaluate_and_record(
        &mut self,
        cand: PcmCandidate,
        confirm_dist_m: f64,
        consistency_m: f64,
        consistency_rad: f64,
    ) -> PcmResult {
        let mut res = PcmResult {
            clique_size: 1,
            support_current: -1,
            support_previous: -1,
            consistency_translation_m: -1.0,
            consistency_rotation_rad: -1.0,
            compared: false,
        };

        // 1. Collect all historical observations pairwise-consistent with `cand`.
        let mut neighbors: Vec<usize> = Vec::new();
        let mut best_inconsistent_score = f64::INFINITY;
        let mut best_consistent_score = f64::INFINITY;

        for (idx, earlier) in self.history.iter().enumerate() {
            let Some((trans, rot)) = Self::pairwise_cycle_error(earlier, &cand, confirm_dist_m)
            else {
                continue;
            };
            res.compared = true;
            let score = trans + rot;
            if trans <= consistency_m && rot <= consistency_rad {
                neighbors.push(idx);
                if score < best_consistent_score {
                    best_consistent_score = score;
                    res.support_current = earlier.current as i32;
                    res.support_previous = earlier.previous as i32;
                    res.consistency_translation_m = trans;
                    res.consistency_rotation_rad = rot;
                }
            } else if neighbors.is_empty() && score < best_inconsistent_score {
                best_inconsistent_score = score;
                res.consistency_translation_m = trans;
                res.consistency_rotation_rad = rot;
            }
        }

        // 2. Find maximum clique inside `neighbors` using u128-bitmask Bron-Kerbosch.
        // Every vertex in `neighbors` is already adjacent to `cand`, so total clique = 1 + sub_clique.
        if !neighbors.is_empty() {
            let k = neighbors.len().min(64);
            let sub = &neighbors[neighbors.len() - k..];
            let mut adj = [0u64; 64];
            for i in 0..k {
                for j in (i + 1)..k {
                    if let Some((t, r)) = Self::pairwise_cycle_error(
                        &self.history[sub[i]],
                        &self.history[sub[j]],
                        confirm_dist_m,
                    ) {
                        if t <= consistency_m && r <= consistency_rad {
                            adj[i] |= 1u64 << j;
                            adj[j] |= 1u64 << i;
                        }
                    }
                }
            }
            let full_mask: u64 = if k == 64 { u64::MAX } else { (1u64 << k) - 1 };
            let mut best_sub = 1usize;
            bron_kerbosch_max_clique(0, full_mask, &adj, &mut best_sub);
            res.clique_size = 1 + best_sub;
        }

        // 3. Retain spatially independent representatives (do not flood history at one spot).
        let represented = self.history.iter().any(|earlier| {
            earlier.cur_session == cand.cur_session
                && earlier.prev_session == cand.prev_session
                && norm3([
                    earlier.cur_odom.x - cand.cur_odom.x,
                    earlier.cur_odom.y - cand.cur_odom.y,
                    earlier.cur_odom.z - cand.cur_odom.z,
                ]) < confirm_dist_m
                && norm3([
                    earlier.prev_odom.x - cand.prev_odom.x,
                    earlier.prev_odom.y - cand.prev_odom.y,
                    earlier.prev_odom.z - cand.prev_odom.z,
                ]) < confirm_dist_m
        });
        if !represented {
            if self.history.len() >= MAX_PCM_HISTORY {
                self.history.remove(0);
            }
            self.history.push(cand);
        }
        res
    }
}

fn bron_kerbosch_max_clique(cur_size: usize, mut candidates: u64, adj: &[u64; 64], best: &mut usize) {
    let rem = candidates.count_ones() as usize;
    if cur_size + rem <= *best {
        return;
    }
    if candidates == 0 {
        if cur_size > *best {
            *best = cur_size;
        }
        return;
    }
    // Pivot: pick vertex in candidates with max degree inside candidates to prune search tree.
    let mut pivot = 0usize;
    let mut best_deg = 0u32;
    let mut scan = candidates;
    while scan != 0 {
        let v = scan.trailing_zeros() as usize;
        scan &= scan - 1;
        let deg = (adj[v] & candidates).count_ones();
        if deg >= best_deg {
            best_deg = deg;
            pivot = v;
        }
    }
    let mut branch = candidates & !adj[pivot];
    while branch != 0 {
        let v = branch.trailing_zeros() as usize;
        let bit = 1u64 << v;
        branch &= !bit;
        bron_kerbosch_max_clique(cur_size + 1, candidates & adj[v], adj, best);
        candidates &= !bit;
        if cur_size + (candidates.count_ones() as usize) <= *best {
            return;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::se3::{mat3_vec, pose_with_rpy, rot_z};

    fn make_asymmetric_outdoor_scan() -> Vec<LtMapOptPoint> {
        let mut pts = Vec::with_capacity(2000);
        // Far building facades at 28-38 m (outside legacy 25 m descriptor!) + near pillars.
        for i in 0..40 {
            let y = -15.0 + i as f64 * 0.8;
            for iz in 0..10 {
                pts.push(LtMapOptPoint {
                    x: 32.0,
                    y: y as f32,
                    z: (iz as f64 * 1.1) as f32,
                    intensity: 1.0,
                });
            }
        }
        for i in 0..30 {
            let x = -28.0 + i as f64 * 0.9;
            for iz in 0..6 {
                pts.push(LtMapOptPoint {
                    x: x as f32,
                    y: 26.0,
                    z: (iz as f64 * 0.9) as f32,
                    intensity: 1.0,
                });
            }
        }
        // Ground apron + near pillars spanning multiple rings/sectors.
        for ir in 2..16 {
            let r = ir as f64 * 2.2;
            for ia in 0..18 {
                let ang = (ia as f64) * 0.25;
                pts.push(LtMapOptPoint {
                    x: (r * ang.cos()) as f32,
                    y: (r * ang.sin()) as f32,
                    z: 0.0,
                    intensity: 1.0,
                });
            }
        }
        for i in 0..20 {
            let z = i as f64 * 0.35;
            pts.push(LtMapOptPoint {
                x: -8.0,
                y: -14.0,
                z: z as f32,
                intensity: 1.0,
            });
            pts.push(LtMapOptPoint {
                x: 11.0,
                y: -19.0,
                z: (z * 0.6) as f32,
                intensity: 1.0,
            });
        }
        pts
    }

    // 45 m 2D max-height ScanContext must recover 132 deg and -78 deg yaw rotations accurately
    // using far 28-38 m landmarks invisible to legacy 25 m descriptors.
    #[test]
    fn scan_context_recovers_exact_yaw() {
        let target_pts = make_asymmetric_outdoor_scan();
        let target_sc = ScanContext::from_body_gravity(&target_pts, LtMapOptPose::identity());
        assert!(target_sc.occupied_cells() >= 30);

        for &yaw_deg in &[132.0_f64, -78.0_f64, 180.0_f64] {
            let yaw_rad = yaw_deg.to_radians();
            // Rotate target points by -yaw so applying R_z(+yaw) to query recovers target.
            let r_inv = rot_z(-yaw_rad);
            let query_pts: Vec<LtMapOptPoint> = target_pts
                .iter()
                .map(|&p| {
                    let q = mat3_vec(&r_inv, [p.x as f64, p.y as f64, p.z as f64]);
                    LtMapOptPoint {
                        x: q[0] as f32,
                        y: q[1] as f32,
                        z: q[2] as f32,
                        intensity: p.intensity,
                    }
                })
                .collect();
            let query_sc = ScanContext::from_body_gravity(&query_pts, LtMapOptPose::identity());
            let ring_sim = target_sc.ring_similarity(&query_sc);
            assert!(ring_sim > 0.95, "yaw={yaw_deg} ring_sim={ring_sim:.4}");
            let m = target_sc.match_query(&query_sc);
            let err_rad = (m.yaw_rad - yaw_rad).sin().atan2((m.yaw_rad - yaw_rad).cos()).abs();
            assert!(
                m.similarity > 0.90 && m.yaw_margin > 0.05 && err_rad < 7.0_f64.to_radians(),
                "yaw={yaw_deg} m={m:?} err_deg={:.2}",
                err_rad.to_degrees()
            );
        }
    }

    // PCM maximum clique must group 3 consistent viewpoints into clique_size == 3
    // while isolating a 5 m false outlier at clique_size == 1.
    #[test]
    fn pcm_max_clique_isolates_outlier() {
        let mut pcm = PcmVerifier::new();
        let drift = LtMapOptPose {
            x: 6.0,
            y: -2.0,
            z: 0.3,
            ..LtMapOptPose::identity()
        };
        let mut last_clique = 0usize;
        for i in 0..3usize {
            let true_p = LtMapOptPose {
                x: i as f64 * 2.0,
                ..LtMapOptPose::identity()
            };
            let odom_cur = compose_pose(drift, true_p);
            let meas = between_poses(true_p, true_p); // exact identity loop between true revisit
            let res = pcm.evaluate_and_record(
                PcmCandidate {
                    current: 100 + i,
                    previous: i,
                    cur_session: 0,
                    prev_session: 0,
                    cur_odom: odom_cur,
                    prev_odom: true_p,
                    measurement: meas,
                },
                1.0,
                0.4,
                0.1,
            );
            last_clique = res.clique_size;
        }
        assert_eq!(last_clique, 3, "3 consistent viewpoints must form a 3-clique");

        // Inject a bogus corridor alias shifted by +5 m in X: must remain an isolated 1-clique.
        let bad_meas = pose_with_rpy(
            LtMapOptPose {
                x: 5.0,
                y: 0.0,
                z: 0.0,
                ..LtMapOptPose::identity()
            },
            0.0,
            0.0,
            0.0,
        );
        let bad_res = pcm.evaluate_and_record(
            PcmCandidate {
                current: 105,
                previous: 5,
                cur_session: 0,
                prev_session: 0,
                cur_odom: compose_pose(
                    drift,
                    LtMapOptPose {
                        x: 10.0,
                        ..LtMapOptPose::identity()
                    },
                ),
                prev_odom: LtMapOptPose {
                    x: 10.0,
                    ..LtMapOptPose::identity()
                },
                measurement: bad_meas,
            },
            1.0,
            0.4,
            0.1,
        );
        assert_eq!(
            bad_res.clique_size, 1,
            "spurious 5 m alias must not join the true 3-clique"
        );
    }
}
