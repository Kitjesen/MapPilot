//! Zero-dependency (`std`-only) fixed-dimension linear algebra for LiDAR SLAM & ICP.

#[inline]
pub fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn norm_sq3(a: [f64; 3]) -> f64 {
    dot3(a, a)
}

#[inline]
pub fn norm3(a: [f64; 3]) -> f64 {
    norm_sq3(a).sqrt()
}

#[inline]
pub fn is_finite3(a: [f64; 3]) -> bool {
    a[0].is_finite() && a[1].is_finite() && a[2].is_finite()
}

#[inline]
pub fn mat3_vec(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
pub fn transpose3(m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

#[inline]
pub fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

#[inline]
pub fn row_major_to_mat3(raw: &[f64; 9]) -> [[f64; 3]; 3] {
    [
        [raw[0], raw[1], raw[2]],
        [raw[3], raw[4], raw[5]],
        [raw[6], raw[7], raw[8]],
    ]
}

#[inline]
pub fn is_finite_mat3(m: &[[f64; 3]; 3]) -> bool {
    m.iter().all(|row| row.iter().all(|v| v.is_finite()))
}

/// Exact Eigen `QuaternionBase::toRotationMatrix()` for `q = [w, x, y, z]`.
/// Normalizes `q` if non-unit so `q.inverse()` is simply `[w, -x, -y, -z]`.
#[inline]
pub fn quat_wxyz_to_rot(q_wxyz: [f64; 4]) -> Option<[[f64; 3]; 3]> {
    if !q_wxyz.iter().all(|v| v.is_finite()) {
        return None;
    }
    let n2 = q_wxyz[0] * q_wxyz[0]
        + q_wxyz[1] * q_wxyz[1]
        + q_wxyz[2] * q_wxyz[2]
        + q_wxyz[3] * q_wxyz[3];
    if !(n2 > 0.0) || !n2.is_finite() {
        return None;
    }
    // Match Eigen's unit-quaternion `toRotationMatrix()` when already unit,
    // and scale by `2.0 / n2` otherwise (equivalent to normalizing first).
    let s = 2.0 / n2;
    let (w, x, y, z) = (q_wxyz[0], q_wxyz[1], q_wxyz[2], q_wxyz[3]);
    let tx = s * x;
    let ty = s * y;
    let tz = s * z;
    let twx = tx * w;
    let twy = ty * w;
    let twz = tz * w;
    let txx = tx * x;
    let txy = ty * x;
    let txz = tz * x;
    let tyy = ty * y;
    let tyz = tz * y;
    let tzz = tz * z;
    Some([
        [1.0 - (tyy + tzz), txy - twz, txz + twy],
        [txy + twz, 1.0 - (txx + tzz), tyz - twx],
        [txz - twy, tyz + twx, 1.0 - (txx + tyy)],
    ])
}

/// Rutishauser cyclic Jacobi eigensolver for small fixed-size real symmetric matrices.
/// Returns `(eigenvalues, eigenvectors)` with eigenvalues sorted ascending and
/// `eigenvectors[row][col]` holding orthonormal column `col` for `eigenvalues[col]`.
pub fn sym_eigen<const N: usize>(mat: &[[f64; N]; N]) -> Option<([f64; N], [[f64; N]; N])> {
    for row in mat {
        for &val in row {
            if !val.is_finite() {
                return None;
            }
        }
    }
    let mut a = *mat;
    for i in 0..N {
        for j in (i + 1)..N {
            let sym = 0.5 * (a[i][j] + a[j][i]);
            a[i][j] = sym;
            a[j][i] = sym;
        }
    }
    let mut v = [[0.0; N]; N];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }

    const MAX_SWEEPS: usize = 60;
    let mut converged = false;
    for _sweep in 0..MAX_SWEEPS {
        let mut max_off = 0.0_f64;
        let mut max_diag = 0.0_f64;
        for i in 0..N {
            max_diag = max_diag.max(a[i][i].abs());
            for j in (i + 1)..N {
                max_off = max_off.max(a[i][j].abs());
            }
        }
        if max_off == 0.0 || max_off <= 2.0 * f64::EPSILON * max_diag {
            converged = true;
            break;
        }
        for p in 0..N {
            for q in (p + 1)..N {
                let apq = a[p][q];
                if apq == 0.0 {
                    continue;
                }
                let app = a[p][p];
                let aqq = a[q][q];
                let diff = aqq - app;
                let t = if apq.abs() * 1e18 < diff.abs() {
                    apq / diff
                } else {
                    let phi = diff / (2.0 * apq);
                    let denom = phi.abs() + (1.0 + phi * phi).sqrt();
                    if phi < 0.0 {
                        -1.0 / denom
                    } else {
                        1.0 / denom
                    }
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;
                let tau = s / (1.0 + c);
                let h = t * apq;
                a[p][p] = app - h;
                a[q][q] = aqq + h;
                a[p][q] = 0.0;
                a[q][p] = 0.0;
                for r in 0..N {
                    if r != p && r != q {
                        let arp = a[r][p];
                        let arq = a[r][q];
                        a[r][p] = arp - s * (arq + tau * arp);
                        a[p][r] = a[r][p];
                        a[r][q] = arq + s * (arp - tau * arq);
                        a[q][r] = a[r][q];
                    }
                }
                for row in v.iter_mut() {
                    let vrp = row[p];
                    let vrq = row[q];
                    row[p] = vrp - s * (vrq + tau * vrp);
                    row[q] = vrq + s * (vrp - tau * vrq);
                }
            }
        }
    }
    if !converged {
        return None;
    }

    let mut evals = [0.0; N];
    for i in 0..N {
        if !a[i][i].is_finite() {
            return None;
        }
        evals[i] = a[i][i];
    }

    // Insertion sort ascending by eigenvalue, permuting eigenvector columns in lockstep.
    for i in 1..N {
        let key_val = evals[i];
        let mut key_col = [0.0; N];
        for r in 0..N {
            key_col[r] = v[r][i];
        }
        let mut j = i;
        while j > 0 && evals[j - 1] > key_val {
            evals[j] = evals[j - 1];
            for r in 0..N {
                v[r][j] = v[r][j - 1];
            }
            j -= 1;
        }
        evals[j] = key_val;
        for r in 0..N {
            v[r][j] = key_col[r];
        }
    }

    // Canonicalize column signs deterministically (largest-magnitude component positive).
    for col in 0..N {
        let mut best_row = 0;
        let mut best_abs = v[0][col].abs();
        for r in 1..N {
            let abs_val = v[r][col].abs();
            if abs_val > best_abs {
                best_abs = abs_val;
                best_row = r;
            }
        }
        if v[best_row][col] < 0.0 {
            for row in v.iter_mut() {
                row[col] = -row[col];
            }
        }
    }

    Some((evals, v))
}

/// Solve `A x = b` for a 3x3 symmetric positive-definite matrix `A` via `L D L^T`.
pub fn solve_spd_3x3(a: &[[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    if !is_finite_mat3(a) || !is_finite3(b) {
        return None;
    }
    let d0 = a[0][0];
    if !(d0 > 0.0) || !d0.is_finite() {
        return None;
    }
    let l10 = a[1][0] / d0;
    let l20 = a[2][0] / d0;
    let d1 = a[1][1] - l10 * l10 * d0;
    if !(d1 > 0.0) || !d1.is_finite() {
        return None;
    }
    let l21 = (a[2][1] - l20 * l10 * d0) / d1;
    let d2 = a[2][2] - l20 * l20 * d0 - l21 * l21 * d1;
    if !(d2 > 0.0) || !d2.is_finite() {
        return None;
    }

    // Forward substitution: L y = b
    let y0 = b[0];
    let y1 = b[1] - l10 * y0;
    let y2 = b[2] - l20 * y0 - l21 * y1;

    // Diagonal scaling: D z = y
    let z0 = y0 / d0;
    let z1 = y1 / d1;
    let z2 = y2 / d2;

    // Back substitution: L^T x = z
    let x2 = z2;
    let x1 = z1 - l21 * x2;
    let x0 = z0 - l10 * x1 - l20 * x2;
    let out = [x0, x1, x2];
    if is_finite3(out) {
        Some(out)
    } else {
        None
    }
}
