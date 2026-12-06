use super::{EsdfFlatPlane, EsdfZSlice, LocalEsdf3d};

impl LocalEsdf3d {
    pub(super) fn to_grid_point(&self, p: [f64; 3]) -> [f64; 3] {
        if self.gfp_identity {
            return p;
        }
        [
            self.gfp_trans[0] + self.gfp_cos * p[0] - self.gfp_sin * p[1],
            self.gfp_trans[1] + self.gfp_sin * p[0] + self.gfp_cos * p[1],
            self.gfp_trans[2] + p[2],
        ]
    }

    #[inline(always)]
    fn z_interp_params(&self, gz: f64) -> (usize, usize, f32) {
        let fz = ((gz - self.origin_center[2]) as f32) * self.inv_res;
        let lo = self.solved_z_lo;
        let hi = self.solved_z_hi;
        let cz = fz.clamp(lo as f32, hi as f32);
        let z0 = (cz as usize).clamp(lo, hi);
        let z1 = (z0 + 1).min(hi);
        let plane = self.nx * self.ny;
        // Exact bilinear fast-path whenever adjacent layers are bit-identical (typical vertical walls).
        if z0 == z1 || (self.same_as_next_z_mask & (1u32 << z0)) != 0 {
            return (z0 * plane, z0 * plane, 0.0);
        }
        let tz = cz - z0 as f32;
        (z0 * plane, z1 * plane, tz)
    }

    /// Precompute the ESDF vertical slice parameters once per tick for flat-floor rollouts.
    #[inline(always)]
    pub(crate) fn z_slice(&self, z_planning: f64) -> EsdfZSlice {
        let gz = if self.gfp_identity {
            z_planning
        } else {
            self.gfp_trans[2] + z_planning
        };
        let (z0_base, z1_base, tz) = self.z_interp_params(gz);
        EsdfZSlice {
            z0_base,
            z1_base,
            tz,
        }
    }

    /// Return a zero-branch single-plane 2D bilinear view centered on `start_pos` when the grid
    /// frame equals the planning frame and the active Z slice needs no vertical interpolation.
    #[inline]
    pub(crate) fn flat_plane(&self, start_pos: [f64; 3]) -> Option<EsdfFlatPlane<'_>> {
        if !self.valid || !self.gfp_identity {
            return None;
        }
        let (z0_base, z1_base, tz) = self.z_interp_params(start_pos[2]);
        if z0_base != z1_base && tz > 1e-5 {
            return None;
        }
        let plane_len = self.nx * self.ny;
        Some(EsdfFlatPlane {
            plane: &self.dist[z0_base..z0_base + plane_len],
            nx: self.nx,
            max_x_f32: self.max_x_f32,
            max_y_f32: self.max_y_f32,
            max_x_idx: self.nx - 2,
            max_y_idx: self.ny - 2,
            orig_x: ((start_pos[0] - self.origin_center[0]) as f32) * self.inv_res,
            orig_y: ((start_pos[1] - self.origin_center[1]) as f32) * self.inv_res,
            inv_res: self.inv_res,
            max_dist_m: self.max_dist_m,
        })
    }

    #[inline(always)]
    fn distance_grid_xy(
        &self,
        gx: f64,
        gy: f64,
        z0_base: usize,
        z1_base: usize,
        tz: f32,
    ) -> f32 {
        let fx = ((gx - self.origin_center[0]) as f32) * self.inv_res;
        let fy = ((gy - self.origin_center[1]) as f32) * self.inv_res;

        if fx < -1.0 || fy < -1.0 || fx > self.max_x_f32 + 1.0 || fy > self.max_y_f32 + 1.0 {
            return self.max_dist_m;
        }
        let cx = fx.clamp(0.0, self.max_x_f32);
        let cy = fy.clamp(0.0, self.max_y_f32);

        let nx = self.nx;
        let x0 = (cx as usize).min(nx - 2);
        let y0 = (cy as usize).min(self.ny - 2);
        let tx = cx - x0 as f32;
        let ty = cy - y0 as f32;

        // Single slice subrange lets LLVM elide all 4 per-element bounds checks safely.
        let r00 = z0_base + y0 * nx + x0;
        let s0 = &self.dist[r00..r00 + nx + 2];
        let a0 = s0[0] + tx * (s0[1] - s0[0]);
        let a1 = s0[nx] + tx * (s0[nx + 1] - s0[nx]);
        let c0 = a0 + ty * (a1 - a0);

        if z0_base == z1_base || tz <= 1e-5 {
            return c0;
        }
        let r00_1 = z1_base + y0 * nx + x0;
        let s1 = &self.dist[r00_1..r00_1 + nx + 2];
        let b0 = s1[0] + tx * (s1[1] - s1[0]);
        let b1 = s1[nx] + tx * (s1[nx + 1] - s1[nx]);
        let c1 = b0 + ty * (b1 - b0);
        // Horizontal-per-Z ESDF jumps discontinuously across rock-ledge tops and overhang bottoms;
        // cap linear Z interpolation by the nearest slice so an open adjacent slice (`max_dist_m`)
        // cannot average out a zero-distance obstacle inside the current slice and skip voxel checks.
        let lin = c0 + tz * (c1 - c0);
        let c_near = if tz < 0.5 { c0 } else { c1 };
        lin.min(c_near)
    }

    /// Fast flat-floor twin-cylinder distance using precomputed `EsdfZSlice` and offset `(ox, oy)`.
    #[inline(always)]
    pub(crate) fn twin_cylinder_distance_flat(
        &self,
        x: f64,
        y: f64,
        ox: f64,
        oy: f64,
        zs: EsdfZSlice,
    ) -> f32 {
        let (gx, gy, gox, goy) = if self.gfp_identity {
            (x, y, ox, oy)
        } else {
            (
                self.gfp_trans[0] + self.gfp_cos * x - self.gfp_sin * y,
                self.gfp_trans[1] + self.gfp_sin * x + self.gfp_cos * y,
                self.gfp_cos * ox - self.gfp_sin * oy,
                self.gfp_sin * ox + self.gfp_cos * oy,
            )
        };
        let df = self.distance_grid_xy(gx + gox, gy + goy, zs.z0_base, zs.z1_base, zs.tz);
        let dr = self.distance_grid_xy(gx - gox, gy - goy, zs.z0_base, zs.z1_base, zs.tz);
        df.min(dr)
    }

    /// Fast flat-floor single-point distance using precomputed `EsdfZSlice`.
    #[inline(always)]
    pub(crate) fn distance_flat(&self, x: f64, y: f64, zs: EsdfZSlice) -> f32 {
        let (gx, gy) = if self.gfp_identity {
            (x, y)
        } else {
            (
                self.gfp_trans[0] + self.gfp_cos * x - self.gfp_sin * y,
                self.gfp_trans[1] + self.gfp_sin * x + self.gfp_cos * y,
            )
        };
        self.distance_grid_xy(gx, gy, zs.z0_base, zs.z1_base, zs.tz)
    }

    /// Trilinearly interpolated distance in meters from `p` (planning frame) to
    /// the nearest 3D obstacle surface within `[p.z - clearance_below, p.z + clearance_above]`.
    #[inline]
    pub fn distance_m(&self, p: [f64; 3]) -> f32 {
        if !self.valid || !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
            return self.max_dist_m;
        }
        let gp = self.to_grid_point(p);
        let (z0_base, z1_base, tz) = self.z_interp_params(gp[2]);
        self.distance_grid_xy(gp[0], gp[1], z0_base, z1_base, tz)
    }

    /// Trilinearly interpolated distance and spatial gradient `[dx, dy, dz]` in planning frame.
    #[inline]
    pub fn distance_and_grad(&self, p: [f64; 3]) -> (f32, [f32; 3]) {
        if !self.valid || !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
            return (self.max_dist_m, [0.0; 3]);
        }
        let gp = self.to_grid_point(p);
        let fx = ((gp[0] - self.origin_grid[0]) as f32) * self.inv_res - 0.5;
        let fy = ((gp[1] - self.origin_grid[1]) as f32) * self.inv_res - 0.5;
        let fz = ((gp[2] - self.origin_grid[2]) as f32) * self.inv_res - 0.5;

        let max_x = (self.nx - 1) as f32;
        let max_y = (self.ny - 1) as f32;
        if fx < -1.0 || fy < -1.0 || fx > max_x + 1.0 || fy > max_y + 1.0 {
            return (self.max_dist_m, [0.0; 3]);
        }
        let cx = fx.clamp(0.0, max_x);
        let cy = fy.clamp(0.0, max_y);
        let cz = fz.clamp(self.solved_z_lo as f32, self.solved_z_hi as f32);

        let x0 = (cx.floor() as usize).min(self.nx - 1);
        let y0 = (cy.floor() as usize).min(self.ny - 1);
        let z0 = (cz.floor() as usize).clamp(self.solved_z_lo, self.solved_z_hi);
        let x1 = (x0 + 1).min(self.nx - 1);
        let y1 = (y0 + 1).min(self.ny - 1);
        let z1 = (z0 + 1).min(self.solved_z_hi);

        let tx = cx - x0 as f32;
        let ty = cy - y0 as f32;
        let tz = cz - z0 as f32;

        let nx = self.nx;
        let plane = nx * self.ny;
        let z0_base = z0 * plane;
        let z1_base = z1 * plane;

        let c000 = self.dist[z0_base + y0 * nx + x0];
        let c100 = self.dist[z0_base + y0 * nx + x1];
        let c010 = self.dist[z0_base + y1 * nx + x0];
        let c110 = self.dist[z0_base + y1 * nx + x1];
        let c001 = self.dist[z1_base + y0 * nx + x0];
        let c101 = self.dist[z1_base + y0 * nx + x1];
        let c011 = self.dist[z1_base + y1 * nx + x0];
        let c111 = self.dist[z1_base + y1 * nx + x1];

        let c00 = c000 + tx * (c100 - c000);
        let c10 = c010 + tx * (c110 - c010);
        let c01 = c001 + tx * (c101 - c001);
        let c11 = c011 + tx * (c111 - c011);

        let c0 = c00 + ty * (c10 - c00);
        let c1 = c01 + ty * (c11 - c01);
        let dist = c0 + tz * (c1 - c0);

        let d00 = c100 - c000;
        let d10 = c110 - c010;
        let d01 = c101 - c001;
        let d11 = c111 - c011;
        let gx_g = ((d00 + ty * (d10 - d00)) * (1.0 - tz) + (d01 + ty * (d11 - d01)) * tz)
            * self.inv_res;
        let gy_g = ((c10 - c00) * (1.0 - tz) + (c11 - c01) * tz) * self.inv_res;
        let gz_g = (c1 - c0) * self.inv_res;

        if self.gfp_identity {
            (dist, [gx_g, gy_g, gz_g])
        } else {
            let c = self.gfp_cos as f32;
            let s = self.gfp_sin as f32;
            (dist, [c * gx_g + s * gy_g, -s * gx_g + c * gy_g, gz_g])
        }
    }

    /// Minimum obstacle-center distance across both front and rear twin-cylinder centers.
    #[inline]
    pub fn twin_cylinder_distance_m(
        &self,
        center: [f64; 3],
        yaw: f64,
        cylinder_offset: f64,
    ) -> f32 {
        if cylinder_offset <= 1e-6 {
            return self.distance_m(center);
        }
        let (s, c) = yaw.sin_cos();
        self.twin_cylinder_distance_sincos(center, c, s, cylinder_offset)
    }

    #[inline]
    pub(crate) fn twin_cylinder_distance_sincos(
        &self,
        center: [f64; 3],
        cos_yaw: f64,
        sin_yaw: f64,
        cylinder_offset: f64,
    ) -> f32 {
        if !self.valid
            || !center[0].is_finite()
            || !center[1].is_finite()
            || !center[2].is_finite()
        {
            return self.max_dist_m;
        }
        let gp = self.to_grid_point(center);
        let (z0_base, z1_base, tz) = self.z_interp_params(gp[2]);
        if cylinder_offset <= 1e-6 {
            return self.distance_grid_xy(gp[0], gp[1], z0_base, z1_base, tz);
        }
        let ox = cylinder_offset * cos_yaw;
        let oy = cylinder_offset * sin_yaw;
        let (gox, goy) = if self.gfp_identity {
            (ox, oy)
        } else {
            (
                self.gfp_cos * ox - self.gfp_sin * oy,
                self.gfp_sin * ox + self.gfp_cos * oy,
            )
        };
        let df = self.distance_grid_xy(gp[0] + gox, gp[1] + goy, z0_base, z1_base, tz);
        let dr = self.distance_grid_xy(gp[0] - gox, gp[1] - goy, z0_base, z1_base, tz);
        df.min(dr)
    }

    /// Twin-cylinder ESDF distance with front/rear vertical pitch offset `+-z_half_delta`
    /// for sloped ramps and stairs (`z_half_delta == 0.0` reuses the fast flat path).
    #[inline]
    pub(crate) fn twin_cylinder_distance_pitched(
        &self,
        center: [f64; 3],
        cos_yaw: f64,
        sin_yaw: f64,
        cylinder_offset: f64,
        z_half_delta: f64,
    ) -> f32 {
        if z_half_delta.abs() <= 1e-4 {
            return self.twin_cylinder_distance_sincos(center, cos_yaw, sin_yaw, cylinder_offset);
        }
        if !self.valid
            || !center[0].is_finite()
            || !center[1].is_finite()
            || !center[2].is_finite()
        {
            return self.max_dist_m;
        }
        let gp = self.to_grid_point(center);
        if cylinder_offset <= 1e-6 {
            let (z0_base, z1_base, tz) = self.z_interp_params(gp[2]);
            return self.distance_grid_xy(gp[0], gp[1], z0_base, z1_base, tz);
        }
        let ox = cylinder_offset * cos_yaw;
        let oy = cylinder_offset * sin_yaw;
        let (gox, goy) = if self.gfp_identity {
            (ox, oy)
        } else {
            (
                self.gfp_cos * ox - self.gfp_sin * oy,
                self.gfp_sin * ox + self.gfp_cos * oy,
            )
        };
        let (fz0, fz1, ftz) = self.z_interp_params(gp[2] + z_half_delta);
        let (rz0, rz1, rtz) = self.z_interp_params(gp[2] - z_half_delta);
        let df = self.distance_grid_xy(gp[0] + gox, gp[1] + goy, fz0, fz1, ftz);
        let dr = self.distance_grid_xy(gp[0] - gox, gp[1] - goy, rz0, rz1, rtz);
        df.min(dr)
    }
}
