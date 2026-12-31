//! Exact 15-axis OBB-vs-AABB separating axis intersection.

use super::CONTACT_EPSILON;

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
    pub(super) fn new(center: [f64; 3], half: [f64; 3], ex: [f64; 3], ey: [f64; 3], ez: [f64; 3]) -> Self {
        let aex = [ex[0].abs(), ex[1].abs(), ex[2].abs()];
        let aey = [ey[0].abs(), ey[1].abs(), ey[2].abs()];
        let aez = [ez[0].abs(), ez[1].abs(), ez[2].abs()];
        let world_ext = [
            half[0] * aex[0] + half[1] * aey[0] + half[2] * aez[0],
            half[0] * aex[1] + half[1] * aey[1] + half[2] * aez[1],
            half[0] * aex[2] + half[1] * aey[2] + half[2] * aez[2],
        ];
        Self { center, half, ex, ey, ez, aex, aey, aez, world_ext }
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
