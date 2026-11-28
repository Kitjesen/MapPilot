#![forbid(unsafe_code)]
//! Quintic polynomial trajectory solver & evaluator (`SCAN` `PolynomialTraj`).
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std`-only):
//! - Closed-form single-segment quintic interpolation matching P/V/A boundaries.
//! - Exact O(N) 2x2 block-tridiagonal Cholesky minimum-jerk (`minSnapTraj`) solver.
//! - Zero-allocation Horner evaluation of position, velocity, and acceleration.

/// A multi-segment 3D quintic polynomial trajectory stored in descending-power
/// coefficient order `[c5, c4, c3, c2, c1, c0]` per axis.
#[derive(Clone, Debug, Default)]
pub struct QuinticPolyTraj {
    pub times: Vec<f64>,
    pub coeffs: Vec<[[f64; 6]; 3]>,
    pub time_sum: f64,
}

impl QuinticPolyTraj {
    pub fn from_segments(times: Vec<f64>, coeffs: Vec<[[f64; 6]; 3]>) -> Self {
        let time_sum = times.iter().copied().sum();
        Self {
            times,
            coeffs,
            time_sum,
        }
    }

    pub fn push_segment(&mut self, coeffs: [[f64; 6]; 3], duration: f64) {
        self.times.push(duration);
        self.coeffs.push(coeffs);
        self.time_sum += duration;
    }

    #[inline]
    fn find_segment(&self, t: f64) -> (usize, f64) {
        let mut local_t = t;
        let mut idx = 0usize;
        while idx + 1 < self.times.len() && self.times[idx] + 1e-4 < local_t {
            local_t -= self.times[idx];
            idx += 1;
        }
        (idx, local_t)
    }

    #[inline]
    pub fn evaluate(&self, t: f64) -> [f64; 3] {
        if self.times.is_empty() {
            return [0.0; 3];
        }
        let (idx, lt) = self.find_segment(t);
        eval_pos_quintic(&self.coeffs[idx], lt)
    }

    #[inline]
    pub fn evaluate_vel(&self, t: f64) -> [f64; 3] {
        if self.times.is_empty() {
            return [0.0; 3];
        }
        let (idx, lt) = self.find_segment(t);
        eval_vel_quintic(&self.coeffs[idx], lt)
    }

    #[inline]
    pub fn evaluate_acc(&self, t: f64) -> [f64; 3] {
        if self.times.is_empty() {
            return [0.0; 3];
        }
        let (idx, lt) = self.find_segment(t);
        eval_acc_quintic(&self.coeffs[idx], lt)
    }
}

#[inline]
pub fn eval_pos_quintic(c: &[[f64; 6]; 3], t: f64) -> [f64; 3] {
    let mut out = [0.0_f64; 3];
    for axis in 0..3 {
        let a = &c[axis];
        let mut p = 0.0_f64;
        for &coeff in a {
            p = p * t + coeff;
        }
        out[axis] = p;
    }
    out
}

#[inline]
pub fn eval_vel_quintic(c: &[[f64; 6]; 3], t: f64) -> [f64; 3] {
    let mut out = [0.0_f64; 3];
    for axis in 0..3 {
        let a = &c[axis];
        let mut v = 0.0_f64;
        for (i, &coeff) in a.iter().enumerate().take(5) {
            let w = (5 - i) as f64;
            v = v * t + w * coeff;
        }
        out[axis] = v;
    }
    out
}

#[inline]
pub fn eval_acc_quintic(c: &[[f64; 6]; 3], t: f64) -> [f64; 3] {
    let mut out = [0.0_f64; 3];
    for axis in 0..3 {
        let a = &c[axis];
        let mut acc = 0.0_f64;
        for (i, &coeff) in a.iter().enumerate().take(4) {
            let deg = 5 - i;
            let w = (deg * (deg - 1)) as f64;
            acc = acc * t + w * coeff;
        }
        out[axis] = acc;
    }
    out
}

/// Closed-form descending-order quintic coefficients `[c5..c0]` for `[x, y, z]`
/// matching `p(0)=p0, p'(0)=v0, p''(0)=a0` and `p(T)=p1, p'(T)=v1, p''(T)=a1`.
#[inline]
pub fn compute_quintic_coeffs(
    p0: [f64; 3],
    v0: [f64; 3],
    a0: [f64; 3],
    p1: [f64; 3],
    v1: [f64; 3],
    a1: [f64; 3],
    duration: f64,
) -> [[f64; 6]; 3] {
    let mut out = [[0.0_f64; 6]; 3];
    if !(duration > 0.0) || !duration.is_finite() {
        for axis in 0..3 {
            out[axis] = [0.0, 0.0, 0.0, 0.5 * a0[axis], v0[axis], p0[axis]];
        }
        return out;
    }

    let t = duration;
    let t2 = t * t;
    let r = 1.0 / t;
    let r2 = r * r;
    let r3 = r2 * r;
    let r4 = r2 * r2;
    let r5 = r4 * r;

    for axis in 0..3 {
        let d0 = (p1[axis] - p0[axis]) - v0[axis] * t - (0.5 * t2) * a0[axis];
        let d1 = ((v1[axis] - v0[axis]) - a0[axis] * t) * t;
        let d2 = (a1[axis] - a0[axis]) * t2;

        let c3 = (10.0 * d0 - 4.0 * d1 + 0.5 * d2) * r3;
        let c4 = (-15.0 * d0 + 7.0 * d1 - d2) * r4;
        let c5 = (6.0 * d0 - 3.0 * d1 + 0.5 * d2) * r5;

        out[axis] = [c5, c4, c3, 0.5 * a0[axis], v0[axis], p0[axis]];
    }
    out
}

pub fn one_segment_traj_gen(
    start_pt: [f64; 3],
    start_vel: [f64; 3],
    start_acc: [f64; 3],
    end_pt: [f64; 3],
    end_vel: [f64; 3],
    end_acc: [f64; 3],
    duration: f64,
) -> QuinticPolyTraj {
    let coeffs = compute_quintic_coeffs(
        start_pt, start_vel, start_acc, end_pt, end_vel, end_acc, duration,
    );
    QuinticPolyTraj::from_segments(vec![duration], vec![coeffs])
}

#[derive(Clone, Copy, Default)]
struct KnotState {
    l00: f64,
    l10: f64,
    l11: f64,
    w00: f64,
    w01: f64,
    w10: f64,
    w11: f64,
    v: [f64; 3],
    a: [f64; 3],
}

/// Exact O(N) 2x2 block-tridiagonal Cholesky solve for the interior `(v, a)`
/// unknowns of the minimum-jerk quintic trajectory objective.
///
/// Writes `seg_num * 18` coefficients into `coeffs_out` (for each segment `k`,
/// `cx[0..6]`, `cy[0..6]`, `cz[0..6]` in descending order).
/// Returns `true` on success, `false` on degenerate/non-positive durations or
/// non-SPD factorization.
pub fn min_snap_traj_into(
    positions: &[[f64; 3]],
    start_vel: [f64; 3],
    end_vel: [f64; 3],
    start_acc: [f64; 3],
    end_acc: [f64; 3],
    times: &[f64],
    coeffs_out: &mut [f64],
) -> bool {
    let seg_num = times.len();
    if seg_num == 0 || positions.len() < seg_num + 1 || coeffs_out.len() < seg_num * 18 {
        return false;
    }
    if seg_num == 1 {
        let c = compute_quintic_coeffs(
            positions[0],
            start_vel,
            start_acc,
            positions[1],
            end_vel,
            end_acc,
            times[0],
        );
        write_segment_coeffs(coeffs_out, 0, &c);
        return true;
    }
    for &t in times {
        if !(t > 0.0) || !t.is_finite() {
            return false;
        }
    }

    let interior = seg_num - 1;
    let mut knots = vec![KnotState::default(); interior];

    let mut r_l = 1.0 / times[0];
    let mut r_l2 = r_l * r_l;
    let mut r_l3 = r_l2 * r_l;
    let mut r_l4 = r_l2 * r_l2;
    let mut dp_l = [
        positions[1][0] - positions[0][0],
        positions[1][1] - positions[0][1],
        positions[1][2] - positions[0][2],
    ];

    for m in 0..interior {
        let r_r = 1.0 / times[m + 1];
        let r_r2 = r_r * r_r;
        let r_r3 = r_r2 * r_r;
        let r_r4 = r_r2 * r_r2;
        let dp_r = [
            positions[m + 2][0] - positions[m + 1][0],
            positions[m + 2][1] - positions[m + 1][1],
            positions[m + 2][2] - positions[m + 1][2],
        ];

        let mut d00 = 192.0 * (r_l3 + r_r3);
        let mut d01 = 36.0 * (r_r2 - r_l2);
        let mut d11 = 9.0 * (r_l + r_r);

        let mut bv = [0.0_f64; 3];
        let mut ba = [0.0_f64; 3];
        for axis in 0..3 {
            bv[axis] = (360.0 * r_l4) * dp_l[axis] + (360.0 * r_r4) * dp_r[axis];
            ba[axis] = (-60.0 * r_l3) * dp_l[axis] + (60.0 * r_r3) * dp_r[axis];
        }

        if m == 0 {
            for axis in 0..3 {
                bv[axis] -= (168.0 * r_l3) * start_vel[axis];
                bv[axis] -= (24.0 * r_l2) * start_acc[axis];
                ba[axis] += (24.0 * r_l2) * start_vel[axis];
                ba[axis] += (3.0 * r_l) * start_acc[axis];
            }
        }
        if m == interior - 1 {
            for axis in 0..3 {
                bv[axis] -= (168.0 * r_r3) * end_vel[axis];
                bv[axis] += (24.0 * r_r2) * end_acc[axis];
                ba[axis] -= (24.0 * r_r2) * end_vel[axis];
                ba[axis] += (3.0 * r_r) * end_acc[axis];
            }
        }

        if m > 0 {
            let prev = knots[m - 1];
            d00 -= prev.w00 * prev.w00 + prev.w10 * prev.w10;
            d01 -= prev.w00 * prev.w01 + prev.w10 * prev.w11;
            d11 -= prev.w01 * prev.w01 + prev.w11 * prev.w11;
            for axis in 0..3 {
                bv[axis] -= prev.w00 * prev.v[axis] + prev.w10 * prev.a[axis];
                ba[axis] -= prev.w01 * prev.v[axis] + prev.w11 * prev.a[axis];
            }
        }

        if !(d00 > 0.0) {
            return false;
        }
        let l00 = d00.sqrt();
        let inv_l00 = 1.0 / l00;
        let l10 = d01 * inv_l00;
        let s11 = d11 - l10 * l10;
        if !(s11 > 0.0) {
            return false;
        }
        let l11 = s11.sqrt();
        let inv_l11 = 1.0 / l11;

        let mut v = [0.0_f64; 3];
        let mut a = [0.0_f64; 3];
        for axis in 0..3 {
            v[axis] = bv[axis] * inv_l00;
            a[axis] = (ba[axis] - l10 * v[axis]) * inv_l11;
        }

        let (w00, w01, w10, w11) = if m + 1 < interior {
            let u00 = 168.0 * r_r3;
            let u01 = -24.0 * r_r2;
            let u10 = 24.0 * r_r2;
            let u11 = -3.0 * r_r;
            let w00 = u00 * inv_l00;
            let w01 = u01 * inv_l00;
            let w10 = (u10 - l10 * w00) * inv_l11;
            let w11 = (u11 - l10 * w01) * inv_l11;
            (w00, w01, w10, w11)
        } else {
            (0.0, 0.0, 0.0, 0.0)
        };

        knots[m] = KnotState {
            l00,
            l10,
            l11,
            w00,
            w01,
            w10,
            w11,
            v,
            a,
        };

        r_l = r_r;
        r_l2 = r_r2;
        r_l3 = r_r3;
        r_l4 = r_r4;
        dp_l = dp_r;
    }

    for m in (0..interior).rev() {
        if m + 1 < interior {
            let next_v = knots[m + 1].v;
            let next_a = knots[m + 1].a;
            let cur = &mut knots[m];
            for axis in 0..3 {
                cur.v[axis] -= cur.w00 * next_v[axis] + cur.w01 * next_a[axis];
                cur.a[axis] -= cur.w10 * next_v[axis] + cur.w11 * next_a[axis];
            }
        }
        let cur = &mut knots[m];
        for axis in 0..3 {
            cur.a[axis] /= cur.l11;
            cur.v[axis] = (cur.v[axis] - cur.l10 * cur.a[axis]) / cur.l00;
        }
    }

    for k in 0..seg_num {
        let p0 = positions[k];
        let p1 = positions[k + 1];
        let v0 = if k == 0 { start_vel } else { knots[k - 1].v };
        let a0 = if k == 0 { start_acc } else { knots[k - 1].a };
        let v1 = if k == seg_num - 1 { end_vel } else { knots[k].v };
        let a1 = if k == seg_num - 1 { end_acc } else { knots[k].a };
        let c = compute_quintic_coeffs(p0, v0, a0, p1, v1, a1, times[k]);
        write_segment_coeffs(coeffs_out, k, &c);
    }

    true
}

pub fn min_snap_traj(
    positions: &[[f64; 3]],
    start_vel: [f64; 3],
    end_vel: [f64; 3],
    start_acc: [f64; 3],
    end_acc: [f64; 3],
    times: &[f64],
) -> Option<QuinticPolyTraj> {
    let seg_num = times.len();
    let mut flat = vec![0.0_f64; seg_num.checked_mul(18)?];
    if !min_snap_traj_into(
        positions, start_vel, end_vel, start_acc, end_acc, times, &mut flat,
    ) {
        return None;
    }
    let mut coeffs = Vec::with_capacity(seg_num);
    for k in 0..seg_num {
        let base = k * 18;
        let mut seg = [[0.0_f64; 6]; 3];
        for axis in 0..3 {
            seg[axis].copy_from_slice(&flat[base + axis * 6..base + (axis + 1) * 6]);
        }
        coeffs.push(seg);
    }
    Some(QuinticPolyTraj::from_segments(times.to_vec(), coeffs))
}

#[inline]
fn write_segment_coeffs(out: &mut [f64], seg_idx: usize, coeffs: &[[f64; 6]; 3]) {
    let base = seg_idx * 18;
    for axis in 0..3 {
        out[base + axis * 6..base + (axis + 1) * 6].copy_from_slice(&coeffs[axis]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
        let dx = a[0] - b[0];
        let dy = a[1] - b[1];
        let dz = a[2] - b[2];
        (dx * dx + dy * dy + dz * dz).sqrt()
    }

    #[test]
    fn quintic_one_segment_matches_boundaries() {
        let p0 = [0.2, -0.3, 0.4];
        let p1 = [1.9, 0.7, 0.9];
        let v0 = [0.3, -0.1, 0.05];
        let v1 = [-0.2, 0.4, -0.02];
        let a0 = [0.1, 0.2, -0.04];
        let a1 = [-0.15, 0.05, 0.03];
        let dur = 1.35;

        let traj = one_segment_traj_gen(p0, v0, a0, p1, v1, a1, dur);
        assert!(dist3(traj.evaluate(0.0), p0) < 1e-12);
        assert!(dist3(traj.evaluate(dur), p1) < 1e-12);
        assert!(dist3(traj.evaluate_vel(0.0), v0) < 1e-12);
        assert!(dist3(traj.evaluate_vel(dur), v1) < 1e-12);
        assert!(dist3(traj.evaluate_acc(0.0), a0) < 1e-11);
        assert!(dist3(traj.evaluate_acc(dur), a1) < 1e-11);
    }

    #[test]
    fn min_snap_tridiagonal_c4_continuity_and_degenerate_rejection() {
        let segs = 20usize;
        let pattern = [0.05, 5.0, 0.12, 2.4, 0.08];
        let mut pts = Vec::with_capacity(segs + 1);
        let mut times = Vec::with_capacity(segs);
        for i in 0..=segs {
            let fi = i as f64;
            pts.push([0.4 * fi, 0.5 * (0.4 * fi).sin(), 0.4 + 0.08 * (0.3 * fi).cos()]);
            if i > 0 {
                times.push(pattern[(i - 1) % pattern.len()]);
            }
        }
        let v0 = [0.1, -0.05, 0.02];
        let v1 = [-0.08, 0.06, -0.01];
        let a0 = [0.03, 0.01, -0.02];
        let a1 = [-0.02, -0.03, 0.01];

        let traj = min_snap_traj(&pts, v0, v1, a0, a1, &times).expect("min_snap");
        assert_eq!(traj.times.len(), segs);

        let eval_deriv = |seg: usize, tau: f64, deriv: usize| -> [f64; 3] {
            let mut out = [0.0; 3];
            for axis in 0..3 {
                let c = &traj.coeffs[seg][axis];
                let mut val = 0.0;
                for i in 0..(6 - deriv) {
                    let deg = 5 - i;
                    let mut mult = 1.0;
                    for d in 0..deriv {
                        mult *= (deg - d) as f64;
                    }
                    val = val * tau + mult * c[i];
                }
                out[axis] = val;
            }
            out
        };

        for k in 0..segs {
            assert!(dist3(eval_deriv(k, 0.0, 0), pts[k]) < 1e-9);
            assert!(dist3(eval_deriv(k, times[k], 0), pts[k + 1]) < 1e-9);
            if k > 0 {
                assert!(dist3(eval_deriv(k - 1, times[k - 1], 1), eval_deriv(k, 0.0, 1)) < 1e-9);
                assert!(dist3(eval_deriv(k - 1, times[k - 1], 2), eval_deriv(k, 0.0, 2)) < 1e-8);
                let jl = eval_deriv(k - 1, times[k - 1], 3);
                let jr = eval_deriv(k, 0.0, 3);
                assert!(dist3(jl, jr) < 1e-7 * (1.0 + dist3(jl, [0.0; 3])));
                let sl = eval_deriv(k - 1, times[k - 1], 4);
                let sr = eval_deriv(k, 0.0, 4);
                assert!(dist3(sl, sr) < 1e-6 * (1.0 + dist3(sl, [0.0; 3])));
            }
        }
        assert!(dist3(eval_deriv(0, 0.0, 1), v0) < 1e-9);
        assert!(dist3(eval_deriv(0, 0.0, 2), a0) < 1e-9);
        assert!(dist3(eval_deriv(segs - 1, times[segs - 1], 1), v1) < 1e-9);
        assert!(dist3(eval_deriv(segs - 1, times[segs - 1], 2), a1) < 1e-8);

        // Degenerate zero duration rejected cleanly
        let mut bad = times.clone();
        bad[3] = 0.0;
        assert!(min_snap_traj(&pts, v0, v1, a0, a1, &bad).is_none());
    }
}
