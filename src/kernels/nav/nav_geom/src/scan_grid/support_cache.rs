//! Compact 1st-order Taylor support surface cache and 4x4 obstacle summary.

use super::*;

/// Bit flags on `SupportLayerCell`.
pub const SUP_VALID: u8 = 1 << 0;
pub const SUP_RAW_CENTER: u8 = 1 << 1;
pub const SUP_MULTI_LAYER: u8 = 1 << 2;
pub const SUP_AGREE2: u8 = 1 << 6;
pub const SUP_DESPIKED: u8 = 1 << 7;

/// Compact 8-byte pre-smoothed 1st-order Taylor support patch for one vertical surface layer.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SupportLayerCell {
    /// Smoothed elevation at voxel center relative to `aabb_min[2]`, quantized in 1/256 m (Q8).
    pub z_smooth_q8: i16,
    /// Discrete support voxel Z index (`0..127`) for raw or recovered layer, or `u8::MAX` if empty.
    pub raw_iz: u8,
    /// Bit flags (`SUP_VALID`, `SUP_RAW_CENTER`, `SUP_MULTI_LAYER`, `SUP_AGREE2`, `SUP_DESPIKED`).
    pub flags: u8,
    /// First-order surface slope `dz/dx` at voxel center, quantized in 1/64 m/m (Q6).
    pub gx_q6: i16,
    /// First-order surface slope `dz/dy` at voxel center, quantized in 1/64 m/m (Q6).
    pub gy_q6: i16,
}

const _: () = assert!(std::mem::size_of::<SupportLayerCell>() == 8);

/// Per-frame O(1) multi-layer 3D support + coarse obstacle cache built once per map update.
#[derive(Clone, Debug, Default)]
pub struct SupportSurfaceCache {
    pub sx: usize,
    pub sy: usize,
    pub sz: usize,
    pub bx: usize,
    pub by: usize,
    pub aabb_min_z: f64,
    pub res: f64,
    pub primary: Vec<SupportLayerCell>,
    pub extra_layers: Vec<SupportLayerCell>,
    /// Packed `(start << 7) | (len & 0x7F)` per column when multi-layer columns exist.
    pub extra_spans: Vec<u32>,
    /// Per-column `known_free` Z-bitmasks (`u128`, 1 `popcnt` per vertical air check).
    pub kf_z_cols: Vec<u128>,
    /// 4x4-column coarse Z-OR summary of `obstacle_z_cols` for ~6 ns empty-block early-out.
    pub obs_block4_z: Vec<u128>,
    pub has_kf: bool,
    pub(super) body_profile: Option<BodyProfile3d>,
    pub(super) hit_z_lo: Vec<f32>,
    pub(super) hit_z_hi: Vec<f32>,
}

/// Monomorphized column-bitmask trait allowing single-register `u64` cache rebuilds for
/// `sz <= 64` (all standard 48/56-layer maps) and `u128` for `65..=128`.
pub(super) trait ColMask: Copy + PartialEq + Eq {
    const ZERO: Self;
    fn from_u128(v: u128) -> Self;
    fn bit(iz: usize) -> Self;
    fn is_zero(self) -> bool;
    fn is_single_bit(self) -> bool;
    fn lowest_bit(self) -> Self;
    fn tz(self) -> usize;
    fn bitor(self, o: Self) -> Self;
    fn bitand(self, o: Self) -> Self;
    fn bitxor(self, o: Self) -> Self;
    fn bitnot(self) -> Self;
    fn shl1(self) -> Self;
    fn shr1(self) -> Self;
    fn below_bit(self) -> Self;
    fn closest_bit(self, iz_c: usize) -> Option<usize>;
}

impl ColMask for u64 {
    const ZERO: Self = 0;
    #[inline(always)] fn from_u128(v: u128) -> Self { v as u64 }
    #[inline(always)] fn bit(iz: usize) -> Self { 1u64 << iz }
    #[inline(always)] fn is_zero(self) -> bool { self == 0 }
    #[inline(always)] fn is_single_bit(self) -> bool { self != 0 && (self & (self - 1)) == 0 }
    #[inline(always)] fn lowest_bit(self) -> Self { self & self.wrapping_neg() }
    #[inline(always)] fn tz(self) -> usize { self.trailing_zeros() as usize }
    #[inline(always)] fn bitor(self, o: Self) -> Self { self | o }
    #[inline(always)] fn bitand(self, o: Self) -> Self { self & o }
    #[inline(always)] fn bitxor(self, o: Self) -> Self { self ^ o }
    #[inline(always)] fn bitnot(self) -> Self { !self }
    #[inline(always)] fn shl1(self) -> Self { self << 1 }
    #[inline(always)] fn shr1(self) -> Self { self >> 1 }
    #[inline(always)] fn below_bit(self) -> Self { self - 1 }
    #[inline(always)]
    fn closest_bit(self, iz_c: usize) -> Option<usize> {
        if self == 0 {
            return None;
        }
        if (self & (1u64 << iz_c)) != 0 {
            return Some(iz_c);
        }
        if (self & (self - 1)) == 0 {
            return Some(self.trailing_zeros() as usize);
        }
        let up_mask = if iz_c < 63 { self & (u64::MAX << (iz_c + 1)) } else { 0 };
        let dn_mask = if iz_c > 0 { self & (u64::MAX >> (64 - iz_c)) } else { 0 };
        match (
            (up_mask != 0).then(|| up_mask.trailing_zeros() as usize),
            (dn_mask != 0).then(|| 63 - dn_mask.leading_zeros() as usize),
        ) {
            (Some(u), Some(d)) => Some(if u - iz_c <= iz_c - d { u } else { d }),
            (Some(u), None) => Some(u),
            (None, Some(d)) => Some(d),
            (None, None) => None,
        }
    }
}

impl ColMask for u128 {
    const ZERO: Self = 0;
    #[inline(always)] fn from_u128(v: u128) -> Self { v }
    #[inline(always)] fn bit(iz: usize) -> Self { 1u128 << iz }
    #[inline(always)] fn is_zero(self) -> bool { self == 0 }
    #[inline(always)] fn is_single_bit(self) -> bool { self != 0 && (self & (self - 1)) == 0 }
    #[inline(always)] fn lowest_bit(self) -> Self { self & self.wrapping_neg() }
    #[inline(always)] fn tz(self) -> usize { self.trailing_zeros() as usize }
    #[inline(always)] fn bitor(self, o: Self) -> Self { self | o }
    #[inline(always)] fn bitand(self, o: Self) -> Self { self & o }
    #[inline(always)] fn bitxor(self, o: Self) -> Self { self ^ o }
    #[inline(always)] fn bitnot(self) -> Self { !self }
    #[inline(always)] fn shl1(self) -> Self { self << 1 }
    #[inline(always)] fn shr1(self) -> Self { self >> 1 }
    #[inline(always)] fn below_bit(self) -> Self { self - 1 }
    #[inline(always)]
    fn closest_bit(self, iz_c: usize) -> Option<usize> {
        closest_bit_to(self, iz_c, true)
    }
}

pub(super) struct ComplexCtx<'a, M: ColMask> {
    plane: usize,
    z_rel_q8: &'a [i16; 128],
    compat_mask: &'a [M; 128],
    dz_mask: &'a [M; 128],
    res_q8: f32,
}

#[cold]
#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub(super) fn process_complex_cell<M: ColMask>(
    ctx: &ComplexCtx<'_, M>,
    primary: &mut [SupportLayerCell],
    extra_layers: &mut Vec<SupportLayerCell>,
    extra_spans: &mut Vec<u32>,
    col_layers: &mut [SupportLayerCell; 128],
    col: usize,
    raw: M,
    nb0: M,
    nb1: M,
    nb2: M,
    nb3: M,
    nb5: M,
    nb6: M,
    nb7: M,
    nb8: M,
    nb_or: M,
) {
    const W0_C: f32 = 1.0 / 0.65;
    const W0_1: f32 = 1.0 / 1.65;
    const W0_2: f32 = 1.0 / 2.65;
    const DW_1: f32 = 2.0 * W0_1 * W0_1;
    const DW_2: f32 = 2.0 * W0_2 * W0_2;
    const W0_LUT: [f32; 9] = [W0_2, W0_1, W0_2, W0_1, W0_C, W0_1, W0_2, W0_1, W0_2];
    const DWX_LUT: [f32; 9] = [-DW_2, 0.0, DW_2, -DW_1, 0.0, DW_1, -DW_2, 0.0, DW_2];
    const DWY_LUT: [f32; 9] = [-DW_2, -DW_1, -DW_2, 0.0, 0.0, 0.0, DW_2, DW_1, DW_2];

    let taylor_patch = |nbs: &[M; 9], ref_iz: usize, ref_bit: M| -> (i16, i16, i16) {
        let cmask = ctx.compat_mask[ref_iz];
        let bit_up = ref_bit.shl1();
        let bit_dn = ref_bit.shr1();
        let mut w_sum = 0.0_f32;
        let mut wd_sum = 0.0_f32;
        let mut gx_d = 0.0_f32;
        let mut gx_w = 0.0_f32;
        let mut gy_d = 0.0_f32;
        let mut gy_w = 0.0_f32;
        for k in 0..9 {
            let m = nbs[k].bitand(cmask);
            if m.is_zero() {
                continue;
            }
            let w = W0_LUT[k];
            let dwx = DWX_LUT[k];
            let dwy = DWY_LUT[k];
            w_sum += w;
            gx_w += dwx;
            gy_w += dwy;
            if !m.bitand(ref_bit).is_zero() {
                continue;
            }
            let has_up = !m.bitand(bit_up).is_zero();
            let has_dn = !m.bitand(bit_dn).is_zero();
            if has_up && !has_dn {
                wd_sum += w;
                gx_d += dwx;
                gy_d += dwy;
            } else if has_dn && !has_up {
                wd_sum -= w;
                gx_d -= dwx;
                gy_d -= dwy;
            } else {
                let hz_iz = if m.is_single_bit() {
                    m.tz()
                } else {
                    m.closest_bit(ref_iz).unwrap()
                };
                let dv = (hz_iz as isize - ref_iz as isize) as f32;
                wd_sum += w * dv;
                gx_d += dwx * dv;
                gy_d += dwy * dv;
            }
        }
        if w_sum <= 0.0 {
            return (ctx.z_rel_q8[ref_iz], 0, 0);
        }
        let inv_w = 1.0 / w_sum;
        let dz_v = wd_sum * inv_w;
        let z_q8 = fast_round_i16_f32((ref_iz as f32 + 0.5 + dz_v) * ctx.res_q8);
        let scale_g = inv_w * 64.0;
        let gx_q6 = fast_round_i16_f32((gx_d - dz_v * gx_w) * scale_g);
        let gy_q6 = fast_round_i16_f32((gy_d - dz_v * gy_w) * scale_g);
        (z_q8, gx_q6, gy_q6)
    };

    let nbs = [nb0, nb1, nb2, nb3, raw, nb5, nb6, nb7, nb8];
    let mut n_layers = 0usize;

    // A. Raw center layers (preserve EVERY vertical surface layer in column).
    let mut rem_raw = raw;
    while !rem_raw.is_zero() {
        let bit = rem_raw.lowest_bit();
        let iz = bit.tz();
        rem_raw = rem_raw.bitxor(bit);
        let mut flags = SUP_VALID | SUP_RAW_CENTER;
        let mut despike_iz = None;
        if iz > 0 {
            let lo_mask = ctx.dz_mask[iz].bitand(bit.below_bit());
            if !nb_or.bitand(lo_mask).is_zero() {
                let n_high = u8::from(!nb0.bitand(bit).is_zero())
                    + u8::from(!nb1.bitand(bit).is_zero())
                    + u8::from(!nb2.bitand(bit).is_zero())
                    + u8::from(!nb3.bitand(bit).is_zero())
                    + 1
                    + u8::from(!nb5.bitand(bit).is_zero())
                    + u8::from(!nb6.bitand(bit).is_zero())
                    + u8::from(!nb7.bitand(bit).is_zero())
                    + u8::from(!nb8.bitand(bit).is_zero());
                if n_high <= 2 {
                    let mut low_vals = [u8::MAX; 9];
                    let mut n_low_any = 0usize;
                    for &m in &nbs {
                        if m.bitand(bit).is_zero() {
                            if let Some(liz) = m.bitand(lo_mask).closest_bit(iz) {
                                low_vals[n_low_any] = liz as u8;
                                n_low_any += 1;
                            }
                        }
                    }
                    if n_low_any >= 5 {
                        for a in 0..n_low_any {
                            let cand = low_vals[a];
                            if low_vals[..n_low_any]
                                .iter()
                                .filter(|&&v| v == cand)
                                .count()
                                >= 5
                            {
                                despike_iz = Some(cand as usize);
                                break;
                            }
                        }
                    }
                }
            }
        }
        let (z_q8, gx_q6, gy_q6) = if let Some(low_iz) = despike_iz {
            flags |= SUP_DESPIKED;
            taylor_patch(&nbs, low_iz, M::bit(low_iz))
        } else if nb_or
            .bitand(ctx.compat_mask[iz])
            .bitand(bit.bitnot())
            .is_zero()
        {
            (ctx.z_rel_q8[iz], 0, 0)
        } else {
            taylor_patch(&nbs, iz, bit)
        };
        col_layers[n_layers] = SupportLayerCell {
            z_smooth_q8: z_q8,
            raw_iz: iz as u8,
            flags,
            gx_q6,
            gy_q6,
        };
        n_layers += 1;
    }

    // B. 3x3 tire-patch recovered layers for neighbor surfaces missing in `col`.
    let raw_near = if !raw.is_zero() {
        raw.bitor(raw.shl1()).bitor(raw.shr1())
    } else {
        M::ZERO
    };
    let mut rec_bits = nb_or.bitand(raw_near.bitnot());
    while !rec_bits.is_zero() && n_layers < 128 {
        let bit = rec_bits.lowest_bit();
        let iz_nb = bit.tz();
        rec_bits = rec_bits.bitxor(bit);
        let agree = u8::from(!nb0.bitand(bit).is_zero())
            + u8::from(!nb1.bitand(bit).is_zero())
            + u8::from(!nb2.bitand(bit).is_zero())
            + u8::from(!nb3.bitand(bit).is_zero())
            + u8::from(!nb5.bitand(bit).is_zero())
            + u8::from(!nb6.bitand(bit).is_zero())
            + u8::from(!nb7.bitand(bit).is_zero())
            + u8::from(!nb8.bitand(bit).is_zero());
        let mut flags = SUP_VALID;
        if agree >= 2 {
            flags |= SUP_AGREE2;
        }
        let (z_q8, gx_q6, gy_q6) = if nb_or
            .bitand(ctx.compat_mask[iz_nb])
            .bitand(bit.bitnot())
            .is_zero()
        {
            (ctx.z_rel_q8[iz_nb], 0, 0)
        } else {
            taylor_patch(&nbs, iz_nb, bit)
        };
        col_layers[n_layers] = SupportLayerCell {
            z_smooth_q8: z_q8,
            raw_iz: iz_nb as u8,
            flags,
            gx_q6,
            gy_q6,
        };
        n_layers += 1;
    }

    if n_layers == 0 {
        primary[col] = SupportLayerCell::default();
    } else if n_layers == 1 {
        primary[col] = col_layers[0];
    } else {
        if extra_spans.len() < ctx.plane {
            extra_spans.resize(ctx.plane, 0);
        }
        col_layers[0].flags |= SUP_MULTI_LAYER;
        primary[col] = col_layers[0];
        let start = extra_layers.len();
        let extra_cnt = (n_layers - 1).min(127);
        extra_layers.extend_from_slice(&col_layers[1..1 + extra_cnt]);
        extra_spans[col] = ((start as u32) << 7) | (extra_cnt as u32);
    }
}

impl SupportSurfaceCache {
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn build(
        grid: &ScanGrid,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
        known_free_bits: &[u8],
    ) -> Self {
        let mut cache = Self::new();
        cache.rebuild_into(grid, support_z_cols, obstacle_z_cols, known_free_bits);
        cache
    }

    #[inline(always)]
    pub fn is_valid_for(&self, g: &ScanGrid) -> bool {
        if g.size_x <= 0 || g.size_y <= 0 || g.size_z <= 0 || g.size_z > 128 {
            return false;
        }
        let (Some(profile), Some(d)) = (g.body_profile, g.body_derived) else {
            return false;
        };
        let sx = g.size_x as usize;
        let sy = g.size_y as usize;
        let sz = g.size_z as usize;
        self.sx == sx
            && self.sy == sy
            && self.sz == sz
            && self.primary.len() == sx * sy
            && self.aabb_min_z.to_bits() == g.aabb_min[2].to_bits()
            && self.res.to_bits() == d.res.to_bits()
            && self.body_profile == Some(profile)
    }

    pub fn rebuild_into(
        &mut self,
        grid: &ScanGrid,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
        known_free_bits: &[u8],
    ) {
        let Some((sx, sy, sz, plane, d)) = self.prepare_rebuild(grid, support_z_cols) else {
            return;
        };
        // 1. Transpose known_free bitmap into u128 per-column bitmasks (L1-tiled 8x8 SWAR).
        if known_free_bits.len().saturating_mul(8) >= grid.cell_count {
            build_z_cols_u128(known_free_bits, sx, sy, sz, &mut self.kf_z_cols);
            self.has_kf = self.kf_z_cols.len() == plane;
        } else {
            self.kf_z_cols.clear();
        }
        self.rebuild_layers_from_cols(grid, d, support_z_cols, obstacle_z_cols);
    }

    /// Zero-copy `known_free` column overload avoiding Z-major bitmap transpose when the
    /// caller already holds per-column `u128` `known_free` bitmasks.
    pub fn rebuild_into_with_kf_cols(
        &mut self,
        grid: &ScanGrid,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
        kf_z_cols: &[u128],
    ) {
        let Some((_sx, _sy, _sz, plane, d)) = self.prepare_rebuild(grid, support_z_cols) else {
            return;
        };
        if kf_z_cols.len() >= plane {
            self.kf_z_cols.resize(plane, 0);
            self.kf_z_cols.copy_from_slice(&kf_z_cols[..plane]);
            self.has_kf = true;
        } else {
            self.kf_z_cols.clear();
        }
        self.rebuild_layers_from_cols(grid, d, support_z_cols, obstacle_z_cols);
    }

    fn prepare_rebuild(
        &mut self,
        grid: &ScanGrid,
        support_z_cols: &[u128],
    ) -> Option<(usize, usize, usize, usize, BodyProfileDerived)> {
        self.extra_layers.clear();
        self.extra_spans.clear();
        self.has_kf = false;
        let sx = grid.size_x.max(0) as usize;
        let sy = grid.size_y.max(0) as usize;
        let sz = grid.size_z.max(0) as usize;
        let plane = sx.saturating_mul(sy);
        let (Some(profile), Some(d)) = (grid.body_profile, grid.body_derived) else {
            self.sx = 0;
            self.sy = 0;
            self.sz = 0;
            self.body_profile = None;
            self.primary.clear();
            self.kf_z_cols.clear();
            self.obs_block4_z.clear();
            return None;
        };
        if !grid.valid || plane == 0 || sz == 0 || sz > 128 || support_z_cols.len() < plane {
            self.sx = 0;
            self.sy = 0;
            self.sz = 0;
            self.body_profile = None;
            self.primary.clear();
            self.kf_z_cols.clear();
            self.obs_block4_z.clear();
            return None;
        }
        let bx = sx.div_ceil(4);
        let by = sy.div_ceil(4);
        self.sx = sx;
        self.sy = sy;
        self.sz = sz;
        self.bx = bx;
        self.by = by;
        self.aabb_min_z = grid.aabb_min[2];
        self.res = d.res;
        self.body_profile = Some(profile);
        Some((sx, sy, sz, plane, d))
    }

    fn rebuild_layers_from_cols(
        &mut self,
        grid: &ScanGrid,
        d: BodyProfileDerived,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
    ) {
        if self.sz <= 64 {
            self.rebuild_layers_typed::<u64>(d, support_z_cols, obstacle_z_cols);
        } else {
            self.rebuild_layers_typed::<u128>(d, support_z_cols, obstacle_z_cols);
        }
        if let Some(hb) = grid.hit_bounds() {
            self.refine_with_hit_bounds(grid, hb);
        }
    }

    /// Refine single-layer support patch elevations and slopes from sub-voxel `NavTerrain`
    /// hit bounds in a single O(N) pass so coarse 8 cm voxel centers do not inject phantom pitch.
    pub fn refine_with_hit_bounds(&mut self, grid: &ScanGrid, hb: &NavTerrain) {
        let Some(d) = grid.body_derived else {
            return;
        };
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let plane = sx.saturating_mul(sy);
        if plane == 0 || self.primary.len() != plane || hb.samples().is_empty() {
            return;
        }
        self.hit_z_lo.resize(plane, f32::INFINITY);
        self.hit_z_lo.fill(f32::INFINITY);
        self.hit_z_hi.resize(plane, f32::NEG_INFINITY);
        self.hit_z_hi.fill(f32::NEG_INFINITY);

        let (sx_i, sy_i, sz_i) = (sx as i64, sy as i64, sz as i64);
        let mut any_hit = false;
        let (mut hit_x0, mut hit_x1) = (sx, 0usize);
        let (mut hit_y0, mut hit_y1) = (sy, 0usize);
        const SINGLE_RAW_MASK: u8 = SUP_VALID | SUP_RAW_CENTER | SUP_MULTI_LAYER | SUP_DESPIKED;
        const SINGLE_RAW_VAL: u8 = SUP_VALID | SUP_RAW_CENTER;
        for s in hb.samples() {
            let ix = grid.axes[0].index(s.center.x);
            let iy = grid.axes[1].index(s.center.y);
            let iz = grid.axes[2].index(s.center.z);
            if ix < 0 || ix >= sx_i || iy < 0 || iy >= sy_i || iz < 0 || iz >= sz_i {
                continue;
            }
            let (ux, uy) = (ix as usize, iy as usize);
            let col = uy * sx + ux;
            let cell = self.primary[col];
            if (cell.flags & SINGLE_RAW_MASK) == SINGLE_RAW_VAL && cell.raw_iz as usize == iz as usize {
                let lo = (s.center.z - s.half_size.z) as f32;
                let hi = (s.center.z + s.half_size.z) as f32;
                if lo < self.hit_z_lo[col] {
                    self.hit_z_lo[col] = lo;
                }
                if hi > self.hit_z_hi[col] {
                    self.hit_z_hi[col] = hi;
                }
                hit_x0 = hit_x0.min(ux);
                hit_x1 = hit_x1.max(ux);
                hit_y0 = hit_y0.min(uy);
                hit_y1 = hit_y1.max(uy);
                any_hit = true;
            }
        }
        if !any_hit {
            return;
        }

        const W0_C: f32 = 1.0 / 0.65;
        const W0_1: f32 = 1.0 / 1.65;
        const W0_2: f32 = 1.0 / 2.65;
        const DW_1: f32 = 2.0 * W0_1 * W0_1;
        const DW_2: f32 = 2.0 * W0_2 * W0_2;
        const W0_LUT: [f32; 9] = [W0_2, W0_1, W0_2, W0_1, W0_C, W0_1, W0_2, W0_1, W0_2];
        const DWX_LUT: [f32; 9] = [-DW_2, 0.0, DW_2, -DW_1, 0.0, DW_1, -DW_2, 0.0, DW_2];
        const DWY_LUT: [f32; 9] = [-DW_2, -DW_1, -DW_2, 0.0, 0.0, 0.0, DW_2, DW_1, DW_2];
        const OFF_XY: [(isize, isize); 9] = [
            (-1, -1), (0, -1), (1, -1),
            (-1, 0),  (0, 0),  (1, 0),
            (-1, 1),  (0, 1),  (1, 1),
        ];

        let compat_cells = ((d.compat_dz + 1e-9) * d.inv_res).floor() as usize;
        let aabb_min_z = self.aabb_min_z as f32;
        let inv_res = d.inv_res as f32;
        let res_q8 = (d.res * 256.0) as f32;
        let cell_z_v = |col: usize, iz: usize, hit_lo: &[f32], hit_hi: &[f32]| -> (f32, bool) {
            let lo = hit_lo[col];
            if lo.is_finite() {
                let z_mid = 0.5 * (lo + hit_hi[col]);
                let v_lo = iz as f32;
                let v = ((z_mid - aabb_min_z) * inv_res).clamp(v_lo, v_lo + 1.0);
                (v, true)
            } else {
                (iz as f32 + 0.5, false)
            }
        };

        let y_start = hit_y0.saturating_sub(1);
        let y_end = (hit_y1 + 1).min(sy - 1);
        let x_start = hit_x0.saturating_sub(1);
        let x_end = (hit_x1 + 1).min(sx - 1);
        for iy in y_start..=y_end {
            for ix in x_start..=x_end {
                let col = iy * sx + ix;
                let cell = self.primary[col];
                if (cell.flags & (SUP_VALID | SUP_MULTI_LAYER | SUP_DESPIKED)) != SUP_VALID {
                    continue;
                }
                // Fast skip when neither center nor any 3x3 neighbor received a sub-voxel hit.
                let mut near_hit = self.hit_z_lo[col].is_finite();
                if !near_hit {
                    for &(dx, dy) in &OFF_XY {
                        let nx = ix as isize + dx;
                        let ny = iy as isize + dy;
                        if nx >= 0
                            && nx < sx as isize
                            && ny >= 0
                            && ny < sy as isize
                            && self.hit_z_lo[(ny as usize) * sx + (nx as usize)].is_finite()
                        {
                            near_hit = true;
                            break;
                        }
                    }
                }
                if !near_hit {
                    continue;
                }
                let ref_iz = cell.raw_iz as usize;
                let (ref_v, center_has_hit) = if (cell.flags & SUP_RAW_CENTER) != 0 {
                    cell_z_v(col, ref_iz, &self.hit_z_lo, &self.hit_z_hi)
                } else {
                    (ref_iz as f32 + 0.5, false)
                };
                let mut any_patch_hit = center_has_hit;
                let mut w_sum = 0.0_f32;
                let mut wd_sum = 0.0_f32;
                let mut gx_d = 0.0_f32;
                let mut gx_w = 0.0_f32;
                let mut gy_d = 0.0_f32;
                let mut gy_w = 0.0_f32;
                for k in 0..9 {
                    let (dx, dy) = OFF_XY[k];
                    let nx = ix as isize + dx;
                    let ny = iy as isize + dy;
                    if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                        continue;
                    }
                    let nb_col = (ny as usize) * sx + (nx as usize);
                    let nb = self.primary[nb_col];
                    if (nb.flags & SINGLE_RAW_MASK) != SINGLE_RAW_VAL {
                        continue;
                    }
                    let nb_iz = nb.raw_iz as usize;
                    if nb_iz.abs_diff(ref_iz) > compat_cells {
                        continue;
                    }
                    let (nb_v, nb_hit) = cell_z_v(nb_col, nb_iz, &self.hit_z_lo, &self.hit_z_hi);
                    any_patch_hit |= nb_hit;
                    let w = W0_LUT[k];
                    let dwx = DWX_LUT[k];
                    let dwy = DWY_LUT[k];
                    let dv = nb_v - ref_v;
                    w_sum += w;
                    wd_sum += w * dv;
                    gx_w += dwx;
                    gy_w += dwy;
                    gx_d += dwx * dv;
                    gy_d += dwy * dv;
                }
                if !any_patch_hit || w_sum <= 0.0 {
                    continue;
                }
                let inv_w = 1.0 / w_sum;
                let dz_v = wd_sum * inv_w;
                let z_q8 = fast_round_i16_f32((ref_v + dz_v) * res_q8);
                let scale_g = inv_w * 64.0;
                let gx_q6 = fast_round_i16_f32((gx_d - dz_v * gx_w) * scale_g);
                let gy_q6 = fast_round_i16_f32((gy_d - dz_v * gy_w) * scale_g);
                self.primary[col].z_smooth_q8 = z_q8;
                self.primary[col].gx_q6 = gx_q6;
                self.primary[col].gy_q6 = gy_q6;
            }
        }
    }

    fn rebuild_layers_typed<M: ColMask>(
        &mut self,
        d: BodyProfileDerived,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
    ) {
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let bx = self.bx;
        let by = self.by;
        let plane = sx * sy;

        // 2. Build 4x4-column coarse Z-OR obstacle summary.
        let bplane = bx * by;
        self.obs_block4_z.resize(bplane, 0);
        self.obs_block4_z.fill(0);
        if obstacle_z_cols.len() >= plane {
            for iy in 0..sy {
                let row = &obstacle_z_cols[iy * sx..(iy + 1) * sx];
                let brow = &mut self.obs_block4_z[(iy >> 2) * bx..((iy >> 2) + 1) * bx];
                for ix in 0..sx {
                    brow[ix >> 2] |= row[ix];
                }
            }
        }

        // 3. Precompute per-Z masks and centers once (sz <= 128).
        let mut z_rel_q8 = [0i16; 128];
        let mut compat_mask = [M::ZERO; 128];
        let mut dz_mask = [M::ZERO; 128];
        let compat_cells = ((d.compat_dz + 1e-9) * d.inv_res).floor() as usize;
        let max_dz_cells = ((d.max_dz_m + 1e-9) * d.inv_res).floor() as usize;
        let res_q8 = (d.res * 256.0) as f32;
        for iz in 0..sz {
            let z_rel = (iz as f64 + 0.5) * d.res;
            z_rel_q8[iz] = fast_round_i16(z_rel * 256.0);
            compat_mask[iz] = M::from_u128(z_range_mask_u128(
                iz.saturating_sub(compat_cells),
                (iz + compat_cells).min(sz - 1),
            ));
            dz_mask[iz] = M::from_u128(z_range_mask_u128(
                iz.saturating_sub(max_dz_cells),
                (iz + max_dz_cells).min(sz - 1),
            ));
        }

        // Every cell is written once in the streaming interior + border pass; avoid an extra
        // upfront 148 KB memset of `primary` and skip clearing `extra_spans` (guarded by SUP_MULTI_LAYER).
        let empty_cell = SupportLayerCell::default();
        if self.primary.len() != plane {
            self.primary.resize(plane, empty_cell);
        }
        let mut col_layers = [empty_cell; 128];
        let cctx = ComplexCtx {
            plane,
            z_rel_q8: &z_rel_q8,
            compat_mask: &compat_mask,
            dz_mask: &dz_mask,
            res_q8,
        };
        let primary = &mut self.primary;
        let extra_layers = &mut self.extra_layers;
        let extra_spans = &mut self.extra_spans;

        // Fast interior pass: single-register sliding 3-column window + zero-allocation shortcuts
        // for empty, flat, 1-height recovered hole, and single-bit +-1 sloped ramp columns.
        if sx >= 3 && sy >= 3 {
            for iy in 1..(sy - 1) {
                let row_off = iy * sx;
                let r_prev = &support_z_cols[(iy - 1) * sx..iy * sx];
                let r_cur = &support_z_cols[row_off..row_off + sx];
                let r_next = &support_z_cols[(iy + 1) * sx..(iy + 2) * sx];

                let (mut p0, mut p1) = (M::from_u128(r_prev[0]), M::from_u128(r_prev[1]));
                let (mut c0, mut c1) = (M::from_u128(r_cur[0]), M::from_u128(r_cur[1]));
                let (mut n0, mut n1) = (M::from_u128(r_next[0]), M::from_u128(r_next[1]));
                let mut v0 = p0.bitor(c0).bitor(n0);
                let mut v1 = p1.bitor(c1).bitor(n1);

                for ix in 1..(sx - 1) {
                    let p2 = M::from_u128(r_prev[ix + 1]);
                    let c2 = M::from_u128(r_cur[ix + 1]);
                    let n2 = M::from_u128(r_next[ix + 1]);
                    let v2 = p2.bitor(c2).bitor(n2);
                    let all_or = v0.bitor(v1).bitor(v2);
                    let col = row_off + ix;
                    if all_or.is_zero() {
                        primary[col] = empty_cell;
                    } else if c1.is_single_bit() && all_or == c1 {
                        let iz = c1.tz();
                        primary[col] = SupportLayerCell {
                            z_smooth_q8: z_rel_q8[iz],
                            raw_iz: iz as u8,
                            flags: SUP_VALID | SUP_RAW_CENTER,
                            gx_q6: 0,
                            gy_q6: 0,
                        };
                    } else if c1.is_zero() && all_or.is_single_bit() {
                        let iz_nb = all_or.tz();
                        let agree = u8::from(!p0.is_zero())
                            + u8::from(!p1.is_zero())
                            + u8::from(!p2.is_zero())
                            + u8::from(!c0.is_zero())
                            + u8::from(!c2.is_zero())
                            + u8::from(!n0.is_zero())
                            + u8::from(!n1.is_zero())
                            + u8::from(!n2.is_zero());
                        primary[col] = SupportLayerCell {
                            z_smooth_q8: z_rel_q8[iz_nb],
                            raw_iz: iz_nb as u8,
                            flags: SUP_VALID | if agree >= 2 { SUP_AGREE2 } else { 0 },
                            gx_q6: 0,
                            gy_q6: 0,
                        };
                    } else {
                        let nb_or = v0.bitor(p1).bitor(n1).bitor(v2);
                        process_complex_cell(
                            &cctx,
                            primary,
                            extra_layers,
                            extra_spans,
                            &mut col_layers,
                            col,
                            c1,
                            p0,
                            p1,
                            p2,
                            c0,
                            c2,
                            n0,
                            n1,
                            n2,
                            nb_or,
                        );
                    }
                    p0 = p1;
                    p1 = p2;
                    c0 = c1;
                    c1 = c2;
                    n0 = n1;
                    n1 = n2;
                    v0 = v1;
                    v1 = v2;
                }
            }
        }

        // Border rows/cols (or full grid when sx < 3 || sy < 3).
        let mut handle_border = |ix: usize, iy: usize| {
            let col = iy * sx + ix;
            let raw = M::from_u128(support_z_cols[col]);
            let has_up = iy > 0;
            let has_dn = iy + 1 < sy;
            let has_l = ix > 0;
            let has_r = ix + 1 < sx;
            let nb0 = if has_up && has_l { M::from_u128(support_z_cols[col - sx - 1]) } else { M::ZERO };
            let nb1 = if has_up { M::from_u128(support_z_cols[col - sx]) } else { M::ZERO };
            let nb2 = if has_up && has_r { M::from_u128(support_z_cols[col - sx + 1]) } else { M::ZERO };
            let nb3 = if has_l { M::from_u128(support_z_cols[col - 1]) } else { M::ZERO };
            let nb5 = if has_r { M::from_u128(support_z_cols[col + 1]) } else { M::ZERO };
            let nb6 = if has_dn && has_l { M::from_u128(support_z_cols[col + sx - 1]) } else { M::ZERO };
            let nb7 = if has_dn { M::from_u128(support_z_cols[col + sx]) } else { M::ZERO };
            let nb8 = if has_dn && has_r { M::from_u128(support_z_cols[col + sx + 1]) } else { M::ZERO };
            let nb_or = nb0.bitor(nb1).bitor(nb2).bitor(nb3).bitor(nb5).bitor(nb6).bitor(nb7).bitor(nb8);
            if raw.is_zero() && nb_or.is_zero() {
                primary[col] = empty_cell;
                return;
            }
            if raw.is_single_bit() && nb_or.bitand(raw.bitnot()).is_zero() {
                let iz = raw.tz();
                primary[col] = SupportLayerCell {
                    z_smooth_q8: z_rel_q8[iz],
                    raw_iz: iz as u8,
                    flags: SUP_VALID | SUP_RAW_CENTER,
                    gx_q6: 0,
                    gy_q6: 0,
                };
            } else {
                process_complex_cell(
                    &cctx,
                    primary,
                    extra_layers,
                    extra_spans,
                    &mut col_layers,
                    col,
                    raw,
                    nb0,
                    nb1,
                    nb2,
                    nb3,
                    nb5,
                    nb6,
                    nb7,
                    nb8,
                    nb_or,
                );
            }
        };
        if sx < 3 || sy < 3 {
            for iy in 0..sy {
                for ix in 0..sx {
                    handle_border(ix, iy);
                }
            }
        } else {
            for ix in 0..sx {
                handle_border(ix, 0);
                handle_border(ix, sy - 1);
            }
            for iy in 1..(sy - 1) {
                handle_border(0, iy);
                handle_border(sx - 1, iy);
            }
        }
    }

    #[inline(always)]
    pub(super) fn extra_slice(&self, col: usize) -> &[SupportLayerCell] {
        let span = self.extra_spans[col];
        let start = (span >> 7) as usize;
        let len = (span & 0x7F) as usize;
        &self.extra_layers[start..start + len]
    }
}
