//! Exact 15-axis OBB-vs-AABB separating axis intersection.

use super::{fast_ceil_i64, fast_floor_i64, CONTACT_EPSILON};

/// Oriented 3D box supporting exact 15-axis OBB-vs-AABB SAT intersection.
#[derive(Clone, Copy)]
pub(super) struct Obb3d {
    pub(super) center: [f64; 3],
    pub(super) half: [f64; 3],
    pub(super) ex: [f64; 3],
    pub(super) ey: [f64; 3],
    pub(super) ez: [f64; 3],
    pub(super) aex: [f64; 3],
    pub(super) aey: [f64; 3],
    pub(super) aez: [f64; 3],
    pub(super) world_ext: [f64; 3],
}

impl Obb3d {
    #[inline(always)]
    pub(super) fn new_with_abs(
        center: [f64; 3],
        half: [f64; 3],
        ex: [f64; 3],
        ey: [f64; 3],
        ez: [f64; 3],
        aex: [f64; 3],
        aey: [f64; 3],
        aez: [f64; 3],
    ) -> Self {
        let world_ext = [
            half[0] * aex[0] + half[1] * aey[0] + half[2] * aez[0],
            half[0] * aex[1] + half[1] * aey[1] + half[2] * aez[1],
            half[0] * aex[2] + half[1] * aey[2] + half[2] * aez[2],
        ];
        Self { center, half, ex, ey, ez, aex, aey, aez, world_ext }
    }

    #[inline(always)]
    #[allow(dead_code)]
    pub(super) fn new(center: [f64; 3], half: [f64; 3], ex: [f64; 3], ey: [f64; 3], ez: [f64; 3]) -> Self {
        let aex = [ex[0].abs(), ex[1].abs(), ex[2].abs()];
        let aey = [ey[0].abs(), ey[1].abs(), ey[2].abs()];
        let aez = [ez[0].abs(), ez[1].abs(), ez[2].abs()];
        Self::new_with_abs(center, half, ex, ey, ez, aex, aey, aez)
    }

    #[inline(always)]
    pub(super) fn bounds(&self) -> ([f64; 3], [f64; 3]) {
        (
            [
                self.center[0] - self.world_ext[0],
                self.center[1] - self.world_ext[1],
                self.center[2] - self.world_ext[2],
            ],
            [
                self.center[0] + self.world_ext[0],
                self.center[1] + self.world_ext[1],
                self.center[2] + self.world_ext[2],
            ],
        )
    }

    /// Exact 15-axis 3D OBB-vs-AABB separating axis test (3 world + 3 OBB + 9 edge cross axes).
    #[inline(always)]
    pub(super) fn intersects_aabb(&self, c: [f64; 3], h: [f64; 3]) -> bool {
        let tx = c[0] - self.center[0];
        if tx.abs() > self.world_ext[0] + h[0] + CONTACT_EPSILON {
            return false;
        }
        let ty = c[1] - self.center[1];
        if ty.abs() > self.world_ext[1] + h[1] + CONTACT_EPSILON {
            return false;
        }
        let tz = c[2] - self.center[2];
        if tz.abs() > self.world_ext[2] + h[2] + CONTACT_EPSILON {
            return false;
        }
        if (tx * self.ex[0] + ty * self.ex[1] + tz * self.ex[2]).abs()
            > self.half[0] + h[0] * self.aex[0] + h[1] * self.aex[1] + h[2] * self.aex[2] + CONTACT_EPSILON
        {
            return false;
        }
        if (tx * self.ey[0] + ty * self.ey[1] + tz * self.ey[2]).abs()
            > self.half[1] + h[0] * self.aey[0] + h[1] * self.aey[1] + h[2] * self.aey[2] + CONTACT_EPSILON
        {
            return false;
        }
        if (tx * self.ez[0] + ty * self.ez[1] + tz * self.ez[2]).abs()
            > self.half[2] + h[0] * self.aez[0] + h[1] * self.aez[1] + h[2] * self.aez[2] + CONTACT_EPSILON
        {
            return false;
        }
        // 9 edge cross-product axes: world_i x e_j.
        macro_rules! sep {
            ($proj:expr, $r_obb:expr, $r_aabb:expr) => {
                if ($proj).abs() > ($r_obb) + ($r_aabb) + CONTACT_EPSILON {
                    return false;
                }
            };
        }
        sep!(-ty * self.ex[2] + tz * self.ex[1], self.half[1] * self.aez[0] + self.half[2] * self.aey[0], h[1] * self.aex[2] + h[2] * self.aex[1]);
        sep!(-ty * self.ey[2] + tz * self.ey[1], self.half[0] * self.aez[0] + self.half[2] * self.aex[0], h[1] * self.aey[2] + h[2] * self.aey[1]);
        sep!(-ty * self.ez[2] + tz * self.ez[1], self.half[0] * self.aey[0] + self.half[1] * self.aex[0], h[1] * self.aez[2] + h[2] * self.aez[1]);
        sep!(tx * self.ex[2] - tz * self.ex[0], self.half[1] * self.aez[1] + self.half[2] * self.aey[1], h[0] * self.aex[2] + h[2] * self.aex[0]);
        sep!(tx * self.ey[2] - tz * self.ey[0], self.half[0] * self.aez[1] + self.half[2] * self.aex[1], h[0] * self.aey[2] + h[2] * self.aey[0]);
        sep!(tx * self.ez[2] - tz * self.ez[0], self.half[0] * self.aey[1] + self.half[1] * self.aex[1], h[0] * self.aez[2] + h[2] * self.aez[0]);
        sep!(-tx * self.ex[1] + ty * self.ex[0], self.half[1] * self.aez[2] + self.half[2] * self.aey[2], h[0] * self.aex[1] + h[1] * self.aex[0]);
        sep!(-tx * self.ey[1] + ty * self.ey[0], self.half[0] * self.aez[2] + self.half[2] * self.aex[2], h[0] * self.aey[1] + h[1] * self.aey[0]);
        sep!(-tx * self.ez[1] + ty * self.ez[0], self.half[0] * self.aey[2] + self.half[1] * self.aex[2], h[0] * self.aez[1] + h[1] * self.aez[0]);
        true
    }
}

/// Precomputed per-column 2D XY shadow + analytic Z-interval filter for an `Obb3d`.
///
/// Every rejection uses exact separating axes from `Obb3d::intersects_aabb`, so any
/// voxel where `intersects_aabb` is true is guaranteed to have its Z bit set in `col_z_mask`.
#[derive(Clone, Copy)]
pub(super) struct ObbColFilter {
    cx: f64,
    cy: f64,
    cz: f64,
    wx_lim: f64,
    wy_lim: f64,
    wz_lim: f64,
    ex: [f64; 3],
    ey: [f64; 3],
    ez: [f64; 3],
    r_ex: f64,
    r_ey: f64,
    r_ez: f64,
    inv_ex1: f64,
    inv_ey1: f64,
    inv_ez1: f64,
    inv_ex2: f64,
    inv_ey2: f64,
    inv_ez2: f64,
    r_z_ex: f64,
    r_z_ey: f64,
    r_z_ez: f64,
}

impl ObbColFilter {
    #[inline(always)]
    pub(super) fn from_obb_and_inv(obb: &Obb3d, hr: f64, inv_e1: [f64; 3], inv_e2: [f64; 3]) -> Self {
        Self {
            cx: obb.center[0],
            cy: obb.center[1],
            cz: obb.center[2],
            wx_lim: obb.world_ext[0] + hr + CONTACT_EPSILON,
            wy_lim: obb.world_ext[1] + hr + CONTACT_EPSILON,
            wz_lim: obb.world_ext[2] + hr + CONTACT_EPSILON,
            ex: obb.ex,
            ey: obb.ey,
            ez: obb.ez,
            r_ex: obb.half[0] + hr * (obb.aex[0] + obb.aex[1] + obb.aex[2]) + CONTACT_EPSILON,
            r_ey: obb.half[1] + hr * (obb.aey[0] + obb.aey[1] + obb.aey[2]) + CONTACT_EPSILON,
            r_ez: obb.half[2] + hr * (obb.aez[0] + obb.aez[1] + obb.aez[2]) + CONTACT_EPSILON,
            inv_ex1: inv_e1[0],
            inv_ey1: inv_e1[1],
            inv_ez1: inv_e1[2],
            inv_ex2: inv_e2[0],
            inv_ey2: inv_e2[1],
            inv_ez2: inv_e2[2],
            r_z_ex: obb.half[1] * obb.aez[2]
                + obb.half[2] * obb.aey[2]
                + hr * (obb.aex[1] + obb.aex[0])
                + CONTACT_EPSILON,
            r_z_ey: obb.half[0] * obb.aez[2]
                + obb.half[2] * obb.aex[2]
                + hr * (obb.aey[1] + obb.aey[0])
                + CONTACT_EPSILON,
            r_z_ez: obb.half[0] * obb.aey[2]
                + obb.half[1] * obb.aex[2]
                + hr * (obb.aez[1] + obb.aez[0])
                + CONTACT_EPSILON,
        }
    }

    #[inline(always)]
    pub(super) fn shared_inv(obb: &Obb3d) -> ([f64; 3], [f64; 3]) {
        (
            [
                if obb.aex[1] > 1e-9 { 1.0 / obb.ex[1] } else { 0.0 },
                if obb.aey[1] > 1e-9 { 1.0 / obb.ey[1] } else { 0.0 },
                if obb.aez[1] > 1e-9 { 1.0 / obb.ez[1] } else { 0.0 },
            ],
            [
                if obb.aex[2] > 1e-9 { 1.0 / obb.ex[2] } else { 0.0 },
                if obb.aey[2] > 1e-9 { 1.0 / obb.ey[2] } else { 0.0 },
                if obb.aez[2] > 1e-9 { 1.0 / obb.ez[2] } else { 0.0 },
            ],
        )
    }

    #[inline(always)]
    #[allow(dead_code)]
    pub(super) fn new(obb: &Obb3d, hr: f64) -> Self {
        let (inv_e1, inv_e2) = Self::shared_inv(obb);
        Self::from_obb_and_inv(obb, hr, inv_e1, inv_e2)
    }

    /// Tighten column scan range `[ix0, ix1]` at row `cy` using the 2D XY shadow axes.
    /// Returns `None` when the entire row lies outside the OBB's XY projection.
    #[inline(always)]
    pub(super) fn row_ix_range(
        &self,
        cy: f64,
        aabb_min_x: f64,
        inv_res: f64,
        ix0: usize,
        ix1: usize,
    ) -> Option<(usize, usize)> {
        let ty = cy - self.cy;
        if ty.abs() > self.wy_lim {
            return None;
        }
        let mut tx_lo = -self.wx_lim;
        let mut tx_hi = self.wx_lim;
        for (e0, inv1, r_z) in [
            (self.ex[0], self.inv_ex1, self.r_z_ex),
            (self.ey[0], self.inv_ey1, self.r_z_ey),
            (self.ez[0], self.inv_ez1, self.r_z_ez),
        ] {
            let p = ty * e0;
            if inv1 == 0.0 {
                if p.abs() > r_z {
                    return None;
                }
            } else {
                let a = (p - r_z) * inv1;
                let b = (p + r_z) * inv1;
                let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
                if lo > tx_lo {
                    tx_lo = lo;
                }
                if hi < tx_hi {
                    tx_hi = hi;
                }
                if tx_lo > tx_hi {
                    return None;
                }
            }
        }
        let c_lo = fast_ceil_i64((self.cx + tx_lo - aabb_min_x) * inv_res - 0.5 - 1e-9);
        let c_hi = fast_floor_i64((self.cx + tx_hi - aabb_min_x) * inv_res - 0.5 + 1e-9);
        if c_hi < ix0 as i64 || c_lo > ix1 as i64 || c_lo > c_hi {
            return None;
        }
        Some((c_lo.max(ix0 as i64) as usize, c_hi.min(ix1 as i64) as usize))
    }

    #[inline(always)]
    pub(super) fn col_z_mask(
        &self,
        cx: f64,
        cy: f64,
        aabb_min_z: f64,
        inv_res: f64,
        iz0: usize,
        iz1: usize,
    ) -> u128 {
        let tx = cx - self.cx;
        if tx.abs() > self.wx_lim {
            return 0;
        }
        let ty = cy - self.cy;
        if ty.abs() > self.wy_lim {
            return 0;
        }
        if (-tx * self.ex[1] + ty * self.ex[0]).abs() > self.r_z_ex
            || (-tx * self.ey[1] + ty * self.ey[0]).abs() > self.r_z_ey
            || (-tx * self.ez[1] + ty * self.ez[0]).abs() > self.r_z_ez
        {
            return 0;
        }
        let mut tz_lo = -self.wz_lim;
        let mut tz_hi = self.wz_lim;
        for (e, r, inv_e2) in [
            (self.ex, self.r_ex, self.inv_ex2),
            (self.ey, self.r_ey, self.inv_ey2),
            (self.ez, self.r_ez, self.inv_ez2),
        ] {
            let p = tx * e[0] + ty * e[1];
            if inv_e2 == 0.0 {
                if p.abs() > r {
                    return 0;
                }
            } else {
                let a = (-r - p) * inv_e2;
                let b = (r - p) * inv_e2;
                let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
                if lo > tz_lo {
                    tz_lo = lo;
                }
                if hi < tz_hi {
                    tz_hi = hi;
                }
                if tz_lo > tz_hi {
                    return 0;
                }
            }
        }
        let u_lo = (self.cz + tz_lo - aabb_min_z) * inv_res - 0.5 - 1e-9;
        let u_hi = (self.cz + tz_hi - aabb_min_z) * inv_res - 0.5 + 1e-9;
        let c_lo = fast_ceil_i64(u_lo);
        let c_hi = fast_floor_i64(u_hi);
        if c_hi < iz0 as i64 || c_lo > iz1 as i64 || c_lo > c_hi {
            return 0;
        }
        let lo = c_lo.max(iz0 as i64) as usize;
        let hi = c_hi.min(iz1 as i64) as usize;
        super::z_range_mask_u128(lo, hi)
    }
}
