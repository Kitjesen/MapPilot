//! 3D multi-level surface classification separating traversable support (`SUPPORT`)
//! from forbidden obstacle geometry (`FORBIDDEN_OBSTACLE`) on 3D LiDAR voxel maps.
//!
//! Operates in O(cells) with reusable scratch buffers and zero heap allocations
//! after warm-up. Preserves multiple distinct elevations at the same `(x, y)`.

use std::collections::VecDeque;

#[derive(Clone, Copy, Debug)]
pub struct LocalSurfaceConfig {
    pub support_height_m: f64,
    pub headroom_m: f64,
    pub max_step_height_m: f64,
    pub min_tread_depth_m: f64,
    pub max_climb_pitch_rad: f64,
    pub max_occluded_bridge_m: f64,
}

impl Default for LocalSurfaceConfig {
    fn default() -> Self {
        Self {
            support_height_m: 0.39,
            headroom_m: 0.70,
            max_step_height_m: 0.25,
            min_tread_depth_m: 0.20,
            max_climb_pitch_rad: 0.70,
            max_occluded_bridge_m: 0.40,
        }
    }
}

#[derive(Default)]
pub struct LocalSurfaceClassifier {
    meas_cols: Vec<u128>,
    kf_cols: Vec<u128>,
    col_head: Vec<i32>,
    col_sup_head: Vec<i32>,
    sup_z: Vec<u16>,
    sup_bot: Vec<u16>,
    sup_next: Vec<i32>,
    raw_col_head: Vec<i32>,
    raw_z: Vec<u16>,
    raw_bot: Vec<u16>,
    raw_next: Vec<i32>,
    cand_z: Vec<u16>,
    cand_bot: Vec<u16>,
    cand_next: Vec<i32>,
    cand_reached: Vec<u8>,
    wall_rims: Vec<(u16, u16, u16)>,
    bfs_queue: VecDeque<(u16, u16, u32)>,
}

#[inline(always)]
fn set_bit(buf: &mut [u8], lin: usize) {
    buf[lin >> 3] |= 1u8 << (lin & 7);
}

#[inline(always)]
fn test_bit(buf: &[u8], lin: usize) -> bool {
    (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
}

fn pack_columns_u128(bits: &[u8], sx: usize, sy: usize, sz: usize, out: &mut [u128]) {
    let plane = sx * sy;
    out.fill(0);
    if bits.len() * 8 < plane * sz {
        return;
    }
    let full_bytes = plane >> 3;
    let tail_bits = plane & 7;
    for iz in 0..sz.min(128) {
        let z_bit = 1u128 << iz;
        let z_off = iz * plane;
        let z_byte_base = z_off >> 3;
        if (z_off & 7) == 0 {
            let full_qwords = full_bytes >> 3;
            for q_idx in 0..full_qwords {
                let byte_off = z_byte_base + (q_idx << 3);
                if u64::from_ne_bytes(bits[byte_off..byte_off + 8].try_into().unwrap()) == 0 {
                    continue;
                }
                let inner_base = q_idx << 3;
                for sub in 0..8 {
                    let mut byte = bits[byte_off + sub];
                    if byte == 0 {
                        continue;
                    }
                    let col_base = (inner_base + sub) << 3;
                    while byte != 0 {
                        let tz = byte.trailing_zeros() as usize;
                        byte &= byte - 1;
                        out[col_base + tz] |= z_bit;
                    }
                }
            }
            for b_idx in (full_qwords << 3)..full_bytes {
                let mut byte = bits[z_byte_base + b_idx];
                if byte == 0 {
                    continue;
                }
                let col_base = b_idx << 3;
                while byte != 0 {
                    let tz = byte.trailing_zeros() as usize;
                    byte &= byte - 1;
                    out[col_base + tz] |= z_bit;
                }
            }
            if tail_bits > 0 {
                let col_base = full_bytes << 3;
                for t in 0..tail_bits {
                    if test_bit(bits, z_off + col_base + t) {
                        out[col_base + t] |= z_bit;
                    }
                }
            }
        } else {
            for col in 0..plane {
                if test_bit(bits, z_off + col) {
                    out[col] |= z_bit;
                }
            }
        }
    }
}

impl LocalSurfaceClassifier {
    #[allow(clippy::too_many_arguments)]
    pub fn classify(
        &mut self,
        sx: usize,
        sy: usize,
        sz: usize,
        resolution_m: f64,
        aabb_min: [f64; 3],
        measured: &[u8],
        known_free: &[u8],
        robot_pos: [f64; 3],
        cfg: LocalSurfaceConfig,
        support_out: &mut [u8],
        obstacle_out: &mut [u8],
    ) -> bool {
        let plane = sx.saturating_mul(sy);
        let cell_count = plane.saturating_mul(sz);
        let req_bytes = cell_count.div_ceil(8);
        if sx == 0
            || sy == 0
            || sz == 0
            || sz > 128
            || !resolution_m.is_finite()
            || resolution_m <= 0.0
            || measured.len() < req_bytes
            || support_out.len() < req_bytes
            || obstacle_out.len() < req_bytes
        {
            return false;
        }
        support_out[..req_bytes].fill(0);
        obstacle_out[..req_bytes].fill(0);

        let res = resolution_m.max(0.02);
        let headroom_cells = ((cfg.headroom_m / res).ceil() as usize).clamp(2, sz);
        // Bound riser quantization slack to +5 cm metric (0.30 m at 5 cm voxels, 0.32 m at 8 cm)
        // instead of +1 full voxel so 8 cm production voxels do not admit 40 cm vertical drops.
        let max_step_cells = ((cfg.max_step_height_m / res).ceil() as usize).max(1);
        let riser_tol_cells = (((cfg.max_step_height_m + 0.05) / res).ceil() as usize).max(max_step_cells);
        let bridge_cells = ((cfg.max_occluded_bridge_m / res).ceil() as isize).clamp(1, 10);
        let max_tan = (cfg.max_climb_pitch_rad + 0.04).clamp(0.15, 1.30).tan();

        self.meas_cols.resize(plane, 0);
        self.kf_cols.resize(plane, 0);
        self.col_head.resize(plane, -1);
        self.col_head.fill(-1);
        self.col_sup_head.resize(plane, -1);
        self.col_sup_head.fill(-1);
        self.raw_col_head.resize(plane, -1);
        self.raw_col_head.fill(-1);
        self.sup_z.clear();
        self.sup_bot.clear();
        self.sup_next.clear();
        self.raw_z.clear();
        self.raw_bot.clear();
        self.raw_next.clear();
        self.cand_z.clear();
        self.cand_bot.clear();
        self.cand_next.clear();
        self.cand_reached.clear();
        self.wall_rims.clear();
        self.bfs_queue.clear();

        pack_columns_u128(measured, sx, sy, sz, &mut self.meas_cols);
        if known_free.len() >= req_bytes {
            pack_columns_u128(known_free, sx, sy, sz, &mut self.kf_cols);
        } else {
            self.kf_cols.fill(0);
        }

        // Pass 1a: extract all raw surface tops per XY column.
        let all_z_mask: u128 = if sz == 128 {
            u128::MAX
        } else {
            (1u128 << sz) - 1
        };
        let hr_base_mask: u128 = if headroom_cells >= 128 {
            u128::MAX
        } else {
            (1u128 << headroom_cells) - 1
        };
        for iy in 0..sy {
            let row_off = iy * sx;
            for ix in 0..sx {
                let col = row_off + ix;
                let m_col = self.meas_cols[col] & all_z_mask;
                if m_col == 0 {
                    continue;
                }
                let kf_col = self.kf_cols[col] & all_z_mask;
                let mut rem = m_col;
                while rem != 0 {
                    let iz = rem.trailing_zeros() as usize;
                    rem &= rem - 1;
                    let hr_mask = if iz + 1 >= sz {
                        0
                    } else {
                        (hr_base_mask << (iz + 1)) & all_z_mask
                    };
                    if (m_col & hr_mask) != 0 {
                        continue;
                    }
                    // Walk down connected solid/occluded surface; known-free separates stacked decks,
                    // while up to 2 occluded cells bridge sparse LiDAR rings on vertical box faces.
                    let mut bot = iz;
                    while bot > 0 {
                        let prev = bot - 1;
                        let prev_bit = 1u128 << prev;
                        if (m_col & prev_bit) != 0 {
                            bot = prev;
                        } else if prev >= 1
                            && (kf_col & prev_bit) == 0
                            && (m_col & (1u128 << (prev - 1))) != 0
                        {
                            bot = prev - 1;
                        } else if prev >= 2
                            && (kf_col & (prev_bit | (1u128 << (prev - 1)))) == 0
                            && (m_col & (1u128 << (prev - 2))) != 0
                        {
                            bot = prev - 2;
                        } else {
                            break;
                        }
                    }
                    let r_idx = self.raw_z.len();
                    let next_raw = self.raw_col_head[col];
                    self.raw_col_head[col] = r_idx as i32;
                    self.raw_z.push(iz as u16);
                    self.raw_bot.push(bot as u16);
                    self.raw_next.push(next_raw);
                }
            }
        }

        // Pass 1b: separate tall wall/box rims from noisy stair risers backed by a nearby lower tread.
        let nb_r = ((0.16 / res).ceil() as isize).clamp(2, 4);
        let nb_r2 = nb_r * nb_r + 1;
        for iy in 0..sy {
            let iy_i = iy as isize;
            let row_off = iy * sx;
            for ix in 0..sx {
                let ix_i = ix as isize;
                let col = row_off + ix;
                let mut r_cur = self.raw_col_head[col];
                while r_cur >= 0 {
                    let ri = r_cur as usize;
                    let iz = self.raw_z[ri];
                    let bot = self.raw_bot[ri];
                    let span = (iz - bot) as usize;
                    let is_riser_noise = if span <= riser_tol_cells {
                        true
                    } else if span <= riser_tol_cells + 3 {
                        let mut found = false;
                        'nb_scan: for dy in -nb_r..=nb_r {
                            let ny = iy_i + dy;
                            if ny < 0 || ny >= sy as isize {
                                continue;
                            }
                            for dx in -nb_r..=nb_r {
                                if (dx == 0 && dy == 0) || dx * dx + dy * dy > nb_r2 {
                                    continue;
                                }
                                let nx = ix_i + dx;
                                if nx < 0 || nx >= sx as isize {
                                    continue;
                                }
                                let mut n_cur = self.raw_col_head[(ny as usize) * sx + (nx as usize)];
                                while n_cur >= 0 {
                                    let ni = n_cur as usize;
                                    let nz = self.raw_z[ni];
                                    let nbot = self.raw_bot[ni];
                                    if nz < iz
                                        && (nbot as isize - bot as isize).abs() <= 2
                                        && (nz - nbot) <= 4
                                        && (iz - nz) as usize <= riser_tol_cells
                                    {
                                        found = true;
                                        break 'nb_scan;
                                    }
                                    n_cur = self.raw_next[ni];
                                }
                            }
                        }
                        found
                    } else {
                        false
                    };
                    if is_riser_noise {
                        let idx = self.cand_z.len();
                        let next_head = self.col_head[col];
                        self.col_head[col] = idx as i32;
                        self.cand_z.push(iz);
                        self.cand_bot.push(bot);
                        self.cand_next.push(next_head);
                        self.cand_reached.push(0);
                    } else {
                        self.wall_rims.push((ix as u16, iy as u16, iz));
                    }
                    r_cur = self.raw_next[ri];
                }
            }
        }

        // Pass 1c: exclude obstacle/box tops connected to tall wall rims without jumping gaps
        // or evicting stair treads/landings that connect cleanly to adjacent steps.
        if !self.wall_rims.is_empty() {
            let rim_r = ((0.32 / res).ceil() as isize).clamp(2, 8);
            let rim_r2 = rim_r * rim_r;
            let tread_r = ((cfg.min_tread_depth_m + 0.22) / res).ceil().clamp(4.0, 10.0) as isize;
            let mut is_rim_col = vec![false; plane];
            for &(wx, wy, _) in &self.wall_rims {
                is_rim_col[(wy as usize) * sx + (wx as usize)] = true;
            }
            let is_tread_supported = |ix: isize, iy: isize, cz: u16, bot: u16| -> bool {
                if (cz - bot) as usize > riser_tol_cells {
                    return false;
                }
                let czi = cz as isize;
                let mut flat_nb = 0usize;
                for dy in -1_isize..=1 {
                    let ny = iy + dy;
                    if ny < 0 || ny >= sy as isize {
                        continue;
                    }
                    let row = (ny as usize) * sx;
                    for dx in -1_isize..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx = ix + dx;
                        if nx < 0 || nx >= sx as isize {
                            continue;
                        }
                        let mut cur = self.col_head[row + (nx as usize)];
                        while cur >= 0 {
                            let c = cur as usize;
                            let nz = self.cand_z[c];
                            if (nz as isize - czi).abs() <= 1
                                && (nz - self.cand_bot[c]) as usize <= riser_tol_cells
                            {
                                flat_nb += 1;
                                break;
                            }
                            cur = self.cand_next[c];
                        }
                    }
                }
                if flat_nb < 2 {
                    return false;
                }
                let blk_lo = (cz as usize) + max_step_cells + 1;
                let blk_hi = ((cz as usize) + headroom_cells).min(sz - 1);
                let wall_block_mask: u128 = if blk_lo > blk_hi || blk_lo >= 128 {
                    0
                } else {
                    let w = blk_hi - blk_lo + 1;
                    (((1u128 << w) - 1) << blk_lo) & all_z_mask
                };
                // Rays stop on any wall_rim column (box perimeter wall) or headroom obstacle, so
                // enclosed box tops can never reach an external step, while open stair treads,
                // top landings, highest visible steps, and yawed walled flights reach lo or hi.
                const DIRS8: [(isize, isize); 8] = [
                    (1, 0),
                    (-1, 0),
                    (0, 1),
                    (0, -1),
                    (1, 1),
                    (1, -1),
                    (-1, 1),
                    (-1, -1),
                ];
                for &(ax, ay) in &DIRS8 {
                    for k in 1..=tread_r {
                        let nx = ix + ax * k;
                        let ny = iy + ay * k;
                        if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                            break;
                        }
                        let col = (ny as usize) * sx + (nx as usize);
                        if is_rim_col[col] || (self.meas_cols[col] & wall_block_mask) != 0 {
                            break;
                        }
                        let mut cur = self.col_head[col];
                        while cur >= 0 {
                            let c = cur as usize;
                            let nz = self.cand_z[c];
                            if (nz - self.cand_bot[c]) as usize <= riser_tol_cells {
                                let dz = (nz as isize - czi).unsigned_abs();
                                if dz >= 2 && dz <= max_step_cells {
                                    return true;
                                }
                            }
                            cur = self.cand_next[c];
                        }
                    }
                }
                false
            };
            let mut stack = [(0i8, 0i8); 289];
            for &(wx, wy, wz) in &self.wall_rims {
                let wxi = wx as isize;
                let wyi = wy as isize;
                let wzi = wz as isize;
                let mut cur = self.col_head[(wy as usize) * sx + (wx as usize)];
                while cur >= 0 {
                    let c = cur as usize;
                    if (self.cand_z[c] as isize - wzi).abs() <= 1 {
                        self.cand_reached[c] = 2;
                    }
                    cur = self.cand_next[c];
                }
                let mut visited = [0u32; 17];
                visited[8] |= 1u32 << 8;
                let mut sp = 1usize;
                stack[0] = (0, 0);
                while sp > 0 {
                    sp -= 1;
                    let (ox, oy) = stack[sp];
                    for dy in -1_isize..=1 {
                        for dx in -1_isize..=1 {
                            if dx == 0 && dy == 0 {
                                continue;
                            }
                            let nx_off = ox as isize + dx;
                            let ny_off = oy as isize + dy;
                            if nx_off.abs() > rim_r
                                || ny_off.abs() > rim_r
                                || nx_off * nx_off + ny_off * ny_off > rim_r2
                            {
                                continue;
                            }
                            let vi = (ny_off + 8) as usize;
                            let vb = 1u32 << (nx_off + 8);
                            if (visited[vi] & vb) != 0 {
                                continue;
                            }
                            let cx = wxi + nx_off;
                            let cy = wyi + ny_off;
                            if cx < 0 || cx >= sx as isize || cy < 0 || cy >= sy as isize {
                                continue;
                            }
                            let mut should_push = false;
                            let mut ccur = self.col_head[(cy as usize) * sx + (cx as usize)];
                            while ccur >= 0 {
                                let c = ccur as usize;
                                let cz = self.cand_z[c];
                                if (cz as isize - wzi).abs() <= 1 {
                                    if self.cand_reached[c] == 2 {
                                        should_push = true;
                                    } else if !is_tread_supported(cx, cy, cz, self.cand_bot[c]) {
                                        self.cand_reached[c] = 2;
                                        should_push = true;
                                    }
                                }
                                ccur = self.cand_next[c];
                            }
                            if should_push {
                                visited[vi] |= vb;
                                stack[sp] = (nx_off as i8, ny_off as i8);
                                sp += 1;
                            }
                        }
                    }
                }
            }
        }

        // Pass 2: seed BFS at robot's observed footing near expected ground height.
        let rx_f = (robot_pos[0] - aabb_min[0]) / res;
        let ry_f = (robot_pos[1] - aabb_min[1]) / res;
        let rz_exp_m = robot_pos[2] - cfg.support_height_m;
        let rz_exp_f = (rz_exp_m - aabb_min[2]) / res - 0.5;
        let seed_r = ((0.70 / res).ceil() as isize).max(2);
        let seed_tol_cells = ((cfg.max_step_height_m.max(0.24) / res).ceil() as isize).max(3);
        let rx_i = rx_f.floor() as isize;
        let ry_i = ry_f.floor() as isize;
        let rz_i = rz_exp_f.round() as isize;

        let push_seed = |ix: isize, iy: isize, cidx: usize, q: &mut VecDeque<(u16, u16, u32)>, reached: &mut [u8]| {
            if reached[cidx] == 0 {
                reached[cidx] = 1;
                q.push_back((ix as u16, iy as u16, cidx as u32));
            }
        };
        // Reject jittered vertical-wall skirt voxels as ground seeds: any neighbor within 2 cells
        // carrying measured geometry strictly above legal step height (`> max_step_cells`)
        // indicates a vertical wall face rather than an open floor or stair tread.
        let is_wall_skirt = |ix: isize, iy: isize, cz: usize| -> bool {
            let tall_lo = cz + max_step_cells + 1;
            if tall_lo >= sz {
                return false;
            }
            let tall_hi = (cz + headroom_cells).min(sz - 1);
            let width = tall_hi - tall_lo + 1;
            let tall_mask: u128 = if width >= 128 {
                all_z_mask
            } else {
                (((1u128 << width) - 1) << tall_lo) & all_z_mask
            };
            for ny_off in -2_isize..=2 {
                let ny = iy + ny_off;
                if ny < 0 || ny >= sy as isize {
                    continue;
                }
                let n_row = (ny as usize) * sx;
                for nx_off in -2_isize..=2 {
                    if nx_off == 0 && ny_off == 0 {
                        continue;
                    }
                    let nx = ix + nx_off;
                    if nx < 0 || nx >= sx as isize {
                        continue;
                    }
                    if (self.meas_cols[n_row + (nx as usize)] & tall_mask) != 0 {
                        return true;
                    }
                }
            }
            false
        };
        let mut best_seed: Option<(isize, usize)> = None;

        for dy in -seed_r..=seed_r {
            let iy = ry_i + dy;
            if iy < 0 || iy >= sy as isize {
                continue;
            }
            for dx in -seed_r..=seed_r {
                let ix = rx_i + dx;
                if ix < 0 || ix >= sx as isize {
                    continue;
                }
                let col = (iy as usize) * sx + (ix as usize);
                let mut cur = self.col_head[col];
                while cur >= 0 {
                    let c = cur as usize;
                    if self.cand_reached[c] == 0 {
                        let cz = self.cand_z[c] as isize;
                        if (cz - rz_i).abs() <= seed_tol_cells && !is_wall_skirt(ix, iy, cz as usize) {
                            let score = dx * dx + dy * dy + (cz - rz_i).abs() * 2;
                            if best_seed.is_none_or(|b| score < b.0) {
                                best_seed = Some((score, cz as usize));
                            }
                            push_seed(ix, iy, c, &mut self.bfs_queue, &mut self.cand_reached);
                        }
                    }
                    cur = self.cand_next[c];
                }
            }
        }

        // Sparse-scan fallback when directly underfoot has no hits (e.g. pitched stance at ledge).
        if self.bfs_queue.is_empty() {
            let fb_r = ((1.20 / res).ceil() as isize).max(4);
            let mut best: Option<(isize, isize, isize, usize)> = None;
            let min_fb_z = (((rz_exp_m - 0.65) - aabb_min[2]) / res - 0.5).floor() as isize;
            let max_fb_z_m = (rz_exp_m + cfg.max_step_height_m).min(robot_pos[2] - 0.08);
            let max_fb_z = ((max_fb_z_m - aabb_min[2]) / res - 0.5).floor() as isize;
            for dy in -fb_r..=fb_r {
                let iy = ry_i + dy;
                if iy < 0 || iy >= sy as isize {
                    continue;
                }
                for dx in -fb_r..=fb_r {
                    let ix = rx_i + dx;
                    if ix < 0 || ix >= sx as isize {
                        continue;
                    }
                    let col = (iy as usize) * sx + (ix as usize);
                    let mut cur = self.col_head[col];
                    while cur >= 0 {
                        let c = cur as usize;
                        if self.cand_reached[c] == 0 {
                            let cz = self.cand_z[c] as isize;
                            if cz >= min_fb_z
                                && cz <= max_fb_z
                                && !is_wall_skirt(ix, iy, cz as usize)
                            {
                                let score = dx * dx + dy * dy + (cz - rz_i).abs() * 2;
                                if best.is_none_or(|b| score < b.0) {
                                    best = Some((score, ix, iy, c));
                                }
                            }
                        }
                        cur = self.cand_next[c];
                    }
                }
            }
            if let Some((_, ix, iy, c)) = best {
                best_seed = Some((0, self.cand_z[c] as usize));
                push_seed(ix, iy, c, &mut self.bfs_queue, &mut self.cand_reached);
            }
        }

        // Fill underbody LiDAR blind-zone support disc ONLY when real ground seeds exist.
        if !self.bfs_queue.is_empty() {
            let rz_foot = best_seed
                .map(|b| b.1)
                .unwrap_or_else(|| rz_i.clamp(0, sz as isize - 1) as usize);
            let disc_r = ((0.65 / res).ceil() as isize).clamp(2, 14);
            let disc_r2 = disc_r * disc_r;
            // Only skip underbody disc fill if a real surface exists within 2 cells (10 cm)
            // below rz_foot or an obstacle exists above rz_foot; do not let a lower floor 30 cm
            // beneath a floating stair suppress the standing support disc on Steps 2-3.
            let near_lo = rz_foot.saturating_sub(2);
            let near_hi = (rz_foot + headroom_cells).min(sz - 1);
            let near_width = near_hi.saturating_sub(near_lo) + 1;
            let near_foot_mask: u128 = if near_width >= 128 {
                all_z_mask
            } else {
                (((1u128 << near_width) - 1) << near_lo) & all_z_mask
            };
            let under_mask_foot: u128 = if rz_foot >= 2 {
                let lo = rz_foot.saturating_sub(riser_tol_cells.max(6));
                let hi = rz_foot - 2;
                let width = hi - lo + 1;
                (((1u128 << width) - 1) << lo) & all_z_mask
            } else {
                0
            };
            // On open-underside floating stairs or thin elevated decks (where lower-floor air
            // was scanned earlier), real ground seeds already sit over `under_mask_foot` air;
            // only reject disc cells where rays pierced the deck plane itself (e.g. stairwell drop).
            let under_slab_air = under_mask_foot != 0
                && self.bfs_queue.iter().any(|&(sx_u, sy_u, _)| {
                    let sc = (sy_u as usize) * sx + (sx_u as usize);
                    (self.kf_cols[sc] & under_mask_foot) != 0
                });
            let foot_drop_mask: u128 = if under_slab_air {
                (1u128 << rz_foot) & all_z_mask
            } else {
                under_mask_foot
            };
            for dy in -disc_r..=disc_r {
                let iy = ry_i + dy;
                if iy < 0 || iy >= sy as isize {
                    continue;
                }
                for dx in -disc_r..=disc_r {
                    if dx * dx + dy * dy > disc_r2 {
                        continue;
                    }
                    let ix = rx_i + dx;
                    if ix < 0 || ix >= sx as isize {
                        continue;
                    }
                    let col = (iy as usize) * sx + (ix as usize);
                    if (self.meas_cols[col] & near_foot_mask) != 0 {
                        continue;
                    }
                    if foot_drop_mask != 0 && (self.kf_cols[col] & foot_drop_mask) != 0 {
                        continue;
                    }
                    set_bit(support_out, rz_foot * plane + col);
                    let s_idx = self.sup_z.len();
                    let s_next = self.col_sup_head[col];
                    self.col_sup_head[col] = s_idx as i32;
                    self.sup_z.push(rz_foot as u16);
                    self.sup_bot.push(rz_foot as u16);
                    self.sup_next.push(s_next);
                }
            }
        }

        // Pass 3: connected 3D multi-level BFS + occluded uphill tread bridging.
        const DIRS: [(isize, isize); 8] = [
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1),
            (1, 1),
            (1, -1),
            (-1, 1),
            (-1, -1),
        ];
        // Reject standalone >= 15 cm narrow boxes/pillars (<= 0.85 m wide) from being absorbed
        // as stair risers, while keeping <= 10-12 cm curbs/grass, wide platforms, and all real
        // staircases walkable. Checked symmetrically across X/Y against `z2 - low_obs_cells` so
        // 2-hop climbs via mid-wall LiDAR hits (`0 -> 2 -> 4`) cannot flood a box top.
        let low_obs_cells = ((0.13 / res).ceil() as isize).max(2);
        let box_span_cells = ((0.85 / res).ceil() as isize).clamp(6, 20);
        let min_tread_run_cells = ((0.15 / res).ceil() as isize).clamp(2, 4);
        let stair_probe_cells = ((0.55 / res).ceil() as isize).clamp(4, 14);
        let is_isolated_low_box = |col_head: &[i32],
                                   cand_z: &[u16],
                                   cand_next: &[i32],
                                   cand_reached: &[u8],
                                   tx: isize,
                                   ty: isize,
                                   z2: isize|
         -> bool {
            let floor_thr = z2 - low_obs_cells;
            // 1. Sequential-step check FIRST (TGS-Planner rule): any higher step at least
            //    0.15 m away (past a real tread, not a 1-cell vertical box face) within 0.55 m
            //    without dropping back to the floor confirms a real multi-step staircase.
            let min_next_z = z2 + 2;
            let max_next_z = z2 + max_step_cells as isize;
            for &(ax, ay) in &DIRS {
                for k in 1..=stair_probe_cells {
                    let px = tx + ax * k;
                    let py = ty + ay * k;
                    if px < 0 || px >= sx as isize || py < 0 || py >= sy as isize {
                        break;
                    }
                    let mut cur = col_head[(py as usize) * sx + (px as usize)];
                    let mut dropped = false;
                    while cur >= 0 {
                        let c = cur as usize;
                        if cand_reached[c] != 2 {
                            let nz = cand_z[c] as isize;
                            if k >= min_tread_run_cells && nz >= min_next_z && nz <= max_next_z {
                                return false;
                            }
                            if nz <= floor_thr + 1 {
                                dropped = true;
                            }
                        }
                        cur = cand_next[c];
                    }
                    if dropped {
                        break;
                    }
                }
            }
            // 2. Symmetric width check across X and Y: if either axis drops >= low_obs_cells
            //    below z2 on BOTH sides within <= 0.85 m total width, reject as an isolated box.
            let scan_axis_flank = |sx_d: isize, sy_d: isize| -> Option<isize> {
                for k in 1..=box_span_cells {
                    let qx = tx + sx_d * k;
                    let qy = ty + sy_d * k;
                    if qx < 0 || qx >= sx as isize || qy < 0 || qy >= sy as isize {
                        return None;
                    }
                    let mut cur = col_head[(qy as usize) * sx + (qx as usize)];
                    let mut has_elev = false;
                    let mut has_floor = false;
                    while cur >= 0 {
                        let c = cur as usize;
                        if cand_reached[c] != 2 {
                            let nz = cand_z[c] as isize;
                            if nz >= z2 - 1 {
                                has_elev = true;
                            } else if nz <= floor_thr {
                                has_floor = true;
                            }
                        }
                        cur = cand_next[c];
                    }
                    if has_floor && !has_elev {
                        return Some(k - 1);
                    }
                }
                None
            };
            for &(ax, ay) in &[(1_isize, 0_isize), (0, 1)] {
                if let (Some(pos_w), Some(neg_w)) =
                    (scan_axis_flank(ax, ay), scan_axis_flank(-ax, -ay))
                {
                    if pos_w + neg_w + 1 <= box_span_cells {
                        return true;
                    }
                }
            }
            false
        };
        let mut bfs_reached = 0usize;
        while let Some((ux, uy, cidx)) = self.bfs_queue.pop_front() {
            bfs_reached += 1;
            let ix = ux as isize;
            let iy = uy as isize;
            let z1 = self.cand_z[cidx as usize];
            let z1_i = z1 as usize;
            let z1_isize = z1 as isize;
            let u_col = (uy as usize) * sx + (ux as usize);
            let s_idx = self.sup_z.len();
            let s_next = self.col_sup_head[u_col];
            self.col_sup_head[u_col] = s_idx as i32;
            self.sup_z.push(z1);
            self.sup_bot.push(self.cand_bot[cidx as usize]);
            self.sup_next.push(s_next);
            set_bit(support_out, z1_i * plane + u_col);

            let check_hr_mask = if z1_i + 1 >= sz {
                0
            } else {
                (hr_base_mask << (z1_i + 1)) & all_z_mask
            };
            // Headroom strictly above legal step height always stops bridging immediately;
            // voxels within [z1 + 1, z2] are checked per-candidate so occluded risers do not break uphill steps.
            let upper_hr_lo = z1_i + max_step_cells + 1;
            let upper_hr_hi = (z1_i + headroom_cells).min(sz - 1);
            let upper_hr_mask: u128 = if upper_hr_lo > upper_hr_hi || upper_hr_lo >= 128 {
                0
            } else {
                let w = upper_hr_hi - upper_hr_lo + 1;
                (((1u128 << w) - 1) << upper_hr_lo) & all_z_mask
            };
            let sub_air_mask: u128 = if z1_i >= 2 {
                let lo = z1_i.saturating_sub(4);
                let hi = z1_i - 2;
                let w = hi - lo + 1;
                (((1u128 << w) - 1) << lo) & all_z_mask
            } else {
                0
            };
            let riser_air_mask: u128 = if z1_i >= 1 {
                let lo = z1_i.saturating_sub(2);
                let hi = z1_i - 1;
                let w = hi - lo + 1;
                (((1u128 << w) - 1) << lo) & all_z_mask
            } else {
                0
            };
            let u_has_under_air = sub_air_mask != 0 && (self.kf_cols[u_col] & sub_air_mask) != 0;

            for &(dx, dy) in &DIRS {
                let nx = ix + dx;
                let ny = iy + dy;
                if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                    continue;
                }
                let n_col = (ny as usize) * sx + (nx as usize);
                let mut direct_connected = false;
                let mut cur = self.col_head[n_col];
                while cur >= 0 {
                    let nc = cur as usize;
                    if self.cand_reached[nc] != 2 {
                        let z2 = self.cand_z[nc];
                        let bot2 = self.cand_bot[nc];
                        let dz = z2 as isize - z1_isize;
                        if dz.unsigned_abs() <= max_step_cells {
                            // A stair riser from z1 up to z2 never exceeds riser_tol_cells above z1.
                            let local_rise = z2.saturating_sub(bot2.max(z1.saturating_sub(1))) as usize;
                            let isolated_box = dz >= 1
                                && is_isolated_low_box(
                                    &self.col_head,
                                    &self.cand_z,
                                    &self.cand_next,
                                    &self.cand_reached,
                                    nx,
                                    ny,
                                    z2 as isize,
                                );
                            if !isolated_box && (dz <= 1 || local_rise <= riser_tol_cells) {
                                direct_connected = true;
                                if self.cand_reached[nc] == 0 {
                                    self.cand_reached[nc] = 1;
                                    self.bfs_queue.push_back((nx as u16, ny as u16, nc as u32));
                                }
                            }
                        }
                    }
                    cur = self.cand_next[nc];
                }

                // Bridge occluded gaps when immediate neighbor has no candidate:
                // 1) flat tread/floor ring gaps up to `max_occluded_bridge_m` (<= 0.36 m, |dz| <= 1)
                // 2) uphill/downhill stair riser shadows never crossing known_free
                if direct_connected || bridge_cells < 2 {
                    continue;
                }
                let flat_bridge_m = cfg.max_occluded_bridge_m.min(0.36) + 1e-6;
                let dir_step_len = if dx != 0 && dy != 0 { std::f64::consts::SQRT_2 * res } else { res };
                let mut flat_up_sub_air_blocked = false;
                let mut riser_air_blocked = false;
                let mut cum_kf_cols: u128 = 0;
                let mut cum_meas_m: u128 = 0;
                for k in 2..=bridge_cells {
                    let tx = ix + dx * k;
                    let ty = iy + dy * k;
                    if tx < 0 || tx >= sx as isize || ty < 0 || ty >= sy as isize {
                        break;
                    }
                    // Verify intermediate column `k - 1` has no headroom obstacle above the
                    // legal step band; descending rays are checked strictly below target `z2`.
                    let mx = (ix + dx * (k - 1)) as usize;
                    let my = (iy + dy * (k - 1)) as usize;
                    let m_col = my * sx + mx;
                    let m_meas = self.meas_cols[m_col];
                    if (m_meas & upper_hr_mask) != 0 {
                        break;
                    }
                    cum_meas_m |= m_meas;
                    let flat_hr_ok = (cum_meas_m & check_hr_mask) == 0;
                    let m_kf = self.kf_cols[m_col];
                    cum_kf_cols |= m_kf;
                    if sub_air_mask != 0 && (m_kf & sub_air_mask) != 0 {
                        flat_up_sub_air_blocked = true;
                    }
                    if riser_air_mask != 0 && (m_kf & riser_air_mask) != 0 {
                        riser_air_blocked = true;
                    }
                    let t_col = (ty as usize) * sx + (tx as usize);
                    let t_kf = self.kf_cols[t_col];
                    let plane_pierced = (cum_kf_cols & (1u128 << z1_i)) != 0;
                    let mut bridged = false;
                    let mut bridged_up_or_flat = false;
                    let mut min_bridged_z: Option<usize> = None;
                    let mut bridge_top_z = z1_i;
                    let mut bridge_bot_z = z1_i;
                    let mut t_cur = self.col_head[t_col];
                    let span_xy = (k as f64) * dir_step_len;
                    while t_cur >= 0 {
                        let nc = t_cur as usize;
                        if self.cand_reached[nc] != 2 {
                            let z2 = self.cand_z[nc];
                            let bot2 = self.cand_bot[nc];
                            let dz = z2 as isize - z1_isize;
                            let below_tread_mask: u128 = if z2 >= 2 {
                                let lo = (z2 as usize).saturating_sub(4);
                                let hi = (z2 as usize) - 2;
                                let w = hi - lo + 1;
                                (((1u128 << w) - 1) << lo) & all_z_mask
                            } else {
                                0
                            };
                            // Open-underside floating stairs / thin elevated decks already have
                            // `known_free` room air beneath their own solid treads (`u_col` or
                            // `t_col`); distinguish real openings by rays piercing the tread/riser
                            // plane itself while preserving exact solid-earth trench/cliff checks.
                            let slab_over_air = u_has_under_air
                                || (below_tread_mask != 0 && (t_kf & below_tread_mask) != 0);
                            let flat_air_ok = if slab_over_air {
                                !plane_pierced
                            } else {
                                !flat_up_sub_air_blocked
                            };
                            let flat_speckle = flat_hr_ok
                                && flat_air_ok
                                && span_xy <= flat_bridge_m
                                && dz.abs() <= 1;
                            // On open-underside floating stairs, lower-floor rays can fill room
                            // air all the way up under the upper tread's soffit (`[z1, z2 - 1]`)
                            // without ever piercing the solid upper tread plane itself (`z2` for
                            // uphill, `z1` for downhill); real missing-tread openings seen from
                            // above pierce that upper plane. On solid stairs, keep `sub_air_mask`
                            // unconditional while requiring `plane_pierced` for single-cell `z1 - 1`
                            // grazing rays behind a riser lip.
                            let z2_i = z2 as usize;
                            let z2_hr_mask = if z2_i + 1 >= sz || z2_i + 1 >= 128 {
                                0
                            } else {
                                (hr_base_mask << (z2_i + 1)) & all_z_mask
                            };
                            let uphill_hr_ok = (cum_meas_m & z2_hr_mask) == 0;
                            let uphill_air_ok = if slab_over_air {
                                (cum_kf_cols & (1u128 << z2_i)) == 0
                            } else {
                                !flat_up_sub_air_blocked && !(plane_pierced && riser_air_blocked)
                            };
                            let uphill_riser = uphill_hr_ok
                                && uphill_air_ok
                                && dz > 0
                                && (dz as usize) <= max_step_cells
                                && ((dz as f64) * res <= (span_xy + cfg.min_tread_depth_m) * max_tan)
                                && (z2.saturating_sub(bot2.max(z1.saturating_sub(1))) as usize)
                                    <= riser_tol_cells
                                && !(dz >= 1
                                    && is_isolated_low_box(
                                        &self.col_head,
                                        &self.cand_z,
                                        &self.cand_next,
                                        &self.cand_reached,
                                        tx,
                                        ty,
                                        z2 as isize,
                                    ));
                            // On solid descending stairs, steep downward rays from nose-mounted
                            // LiDAR pass through open air above z2; only known_free strictly below
                            // z2 indicates a real drop-off. On floating descending stairs, rays to
                            // z2 cross z1 naturally, so test whether z2 itself was pierced.
                            let downhill_below_z2_mask: u128 = if z2_i >= 1 {
                                let lo = z2_i.saturating_sub(4);
                                let hi = z2_i - 1;
                                let w = hi - lo + 1;
                                (((1u128 << w) - 1) << lo) & all_z_mask
                            } else {
                                0
                            };
                            let downhill_air_below = if slab_over_air {
                                (cum_kf_cols & (1u128 << z2_i)) != 0
                            } else {
                                downhill_below_z2_mask != 0
                                    && (cum_kf_cols & downhill_below_z2_mask) != 0
                            };
                            let downhill_riser = flat_hr_ok
                                && !downhill_air_below
                                && dz < 0
                                && ((-dz) as usize) <= max_step_cells
                                && (((-dz) as f64) * res <= (span_xy + cfg.min_tread_depth_m) * max_tan);
                            if flat_speckle || uphill_riser || downhill_riser {
                                bridged = true;
                                if dz >= 0 {
                                    bridged_up_or_flat = true;
                                    bridge_top_z = bridge_top_z.max(z2_i);
                                } else {
                                    min_bridged_z = Some(
                                        min_bridged_z.map_or(z2_i, |p| p.min(z2_i)),
                                    );
                                    bridge_bot_z = bridge_bot_z.min(z2_i);
                                }
                                if self.cand_reached[nc] == 0 {
                                    self.cand_reached[nc] = 1;
                                    self.bfs_queue.push_back((tx as u16, ty as u16, nc as u32));
                                }
                            }
                        }
                        t_cur = self.cand_next[nc];
                    }
                    if bridged {
                        // Fill occluded intermediate tread cells so 4-wheel support stays continuous,
                        // and register bridged riser columns in col_sup_head so Pass 4 does not
                        // dump their riser voxels into obstacle_bits.
                        let fill_z = if bridged_up_or_flat {
                            z1_i
                        } else {
                            min_bridged_z.unwrap_or(z1_i)
                        };
                        let sup_top = bridge_top_z.max(fill_z) as u16;
                        let sup_bot = bridge_bot_z.min(fill_z) as u16;
                        for m in 1..k {
                            let fx = (ix + dx * m) as usize;
                            let fy = (iy + dy * m) as usize;
                            let f_col = fy * sx + fx;
                            set_bit(support_out, fill_z * plane + f_col);
                            let s_idx = self.sup_z.len();
                            let s_next = self.col_sup_head[f_col];
                            self.col_sup_head[f_col] = s_idx as i32;
                            self.sup_z.push(sup_top);
                            self.sup_bot.push(sup_bot);
                            self.sup_next.push(s_next);
                        }
                        break;
                    }
                }
            }
        }
        let min_support_cells = ((0.04 / (res * res)).ceil() as usize).clamp(4, 16);
        if bfs_reached < min_support_cells {
            support_out[..req_bytes].fill(0);
            obstacle_out[..req_bytes].fill(0);
            return false;
        }

        // Pass 4: every measured voxel not accounted for as a reached support tread/riser
        // is marked in `obstacle_out`.
        for col in 0..plane {
            let m_col = self.meas_cols[col] & all_z_mask;
            if m_col == 0 {
                continue;
            }
            // Build bitmask of Z slices covered by reached support (tread + riser + bounded subsurface noise).
            let mut walkable_mask = 0u128;
            let mut s_cur = self.col_sup_head[col];
            while s_cur >= 0 {
                let si = s_cur as usize;
                let zs = self.sup_z[si] as usize;
                let mut lo = zs.saturating_sub(riser_tol_cells).min(self.sup_bot[si] as usize);
                let sub_lo = zs.saturating_sub(riser_tol_cells + 2);
                if sub_lo < lo {
                    let gap_w = lo - sub_lo;
                    let gap_mask = (((1u128 << gap_w) - 1) << sub_lo) & all_z_mask;
                    if (self.kf_cols[col] & gap_mask) == 0 {
                        lo = sub_lo;
                    }
                }
                let width = zs - lo + 1;
                let span_mask = if width >= 128 {
                    u128::MAX
                } else {
                    ((1u128 << width) - 1) << lo
                };
                walkable_mask |= span_mask;
                s_cur = self.sup_next[si];
            }
            let mut obs_col = m_col & !walkable_mask;
            while obs_col != 0 {
                let iz = obs_col.trailing_zeros() as usize;
                obs_col &= obs_col - 1;
                set_bit(obstacle_out, iz * plane + col);
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mark_voxel(buf: &mut [u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) {
        let idx = (z * sy + y) * sx + x;
        buf[idx >> 3] |= 1u8 << (idx & 7);
    }

    fn has_voxel(buf: &[u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) -> bool {
        let idx = (z * sy + y) * sx + x;
        (buf[idx >> 3] & (1u8 << (idx & 7))) != 0
    }

    #[test]
    fn clears_24x28_occluded_stairs() {
        let (sx, sy, sz, res) = (100usize, 40usize, 50usize, 0.05);
        let aabb_min = [-1.0, -1.0, 0.0];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 6..92 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_top = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
            };
            let iz_top = (z_top / res).round().clamp(0.0, (sz - 1) as f64) as usize;
            // Omit first cell behind riser to mimic LiDAR tread occlusion shadow.
            let shadowed = x >= 0.80 && ((x - 0.80) % 0.28) < 0.06;
            if shadowed {
                continue;
            }
            for iy in 4..36 {
                mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        for _ in 0..2 {
            clf.classify(
                sx,
                sy,
                sz,
                res,
                aabb_min,
                &meas,
                &kf,
                [0.0, 0.0, 0.437],
                cfg,
                &mut sup,
                &mut obs,
            );
        }

        let top_ix = ((2.90 - aabb_min[0]) / res) as usize;
        let top_iy = ((0.0 - aabb_min[1]) / res) as usize;
        let top_iz = (1.92 / res).round() as usize;
        assert!(
            has_voxel(&sup, sx, sy, top_ix, top_iy, top_iz),
            "24x28 occluded stair top must remain connected in support"
        );
        for (i, &b) in obs.iter().enumerate() {
            assert_eq!(b, 0, "clean stairs produced unexpected obstacle byte at {i}");
        }
    }

    #[test]
    fn blocks_box_walls_and_top_on_stairs() {
        for (step_h, step_w, bx_lo, bx_hi, bz_lo, bz_hi) in [
            (0.16, 0.28, 1.30, 1.70, 0.48, 0.98),
            (0.24, 0.32, 1.40, 1.80, 0.72, 1.22),
        ] {
            let (sx, sy, sz, res) = (100usize, 60usize, 50usize, 0.05);
            let aabb_min = [-1.0, -1.5, 0.0];
            let bytes = (sx * sy * sz + 7) / 8;
            let mut meas = vec![0u8; bytes];
            let kf = vec![0u8; bytes];
            let mut sup = vec![0u8; bytes];
            let mut obs = vec![0u8; bytes];

            for ix in 6..92 {
                let x = aabb_min[0] + (ix as f64 + 0.5) * res;
                let z_top = if x < 0.80 {
                    0.0
                } else {
                    (((x - 0.80) / step_w).floor() + 1.0) * step_h
                };
                let iz_top = (z_top / res).round().clamp(0.0, (sz - 1) as f64) as usize;
                for iy in 4..56 {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
                }
            }
            let x0 = ((bx_lo - aabb_min[0]) / res).round() as usize;
            let x1 = ((bx_hi - aabb_min[0]) / res).round() as usize;
            let y0 = ((-0.30 - aabb_min[1]) / res).round() as usize;
            let y1 = ((0.30 - aabb_min[1]) / res).round() as usize;
            let z0 = (bz_lo / res).round() as usize;
            let z1 = (bz_hi / res).round() as usize;
            for ix in x0..=x1 {
                for iy in y0..=y1 {
                    let is_wall = ix == x0 || ix == x1 || iy == y0 || iy == y1;
                    for iz in z0..=z1 {
                        // Mimic vertical ring gaps on walls while filling the solid box top.
                        if iz == z1 || (is_wall && (iz - z0) % 2 == 0) {
                            mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                        }
                    }
                }
            }

            let mut clf = LocalSurfaceClassifier::default();
            clf.classify(
                sx,
                sy,
                sz,
                res,
                aabb_min,
                &meas,
                &kf,
                [0.0, 0.0, 0.437],
                LocalSurfaceConfig::default(),
                &mut sup,
                &mut obs,
            );

            let cx = (x0 + x1) / 2;
            let cy = (y0 + y1) / 2;
            assert!(
                has_voxel(&obs, sx, sy, cx, cy, z1) && !has_voxel(&sup, sx, sy, cx, cy, z1),
                "box top ({step_h}x{step_w}) must be FORBIDDEN_OBSTACLE and excluded from support"
            );
            assert!(
                has_voxel(&obs, sx, sy, x0, cy, z0 + 4),
                "box front wall must be FORBIDDEN_OBSTACLE"
            );
            let flank_iy = ((0.95 - aabb_min[1]) / res) as usize;
            let stair_ix = x0;
            let sx_world = aabb_min[0] + (stair_ix as f64 + 0.5) * res;
            let sz_top = ((((sx_world - 0.80) / step_w).floor() + 1.0) * step_h / res).round() as usize;
            assert!(
                has_voxel(&sup, sx, sy, stair_ix, flank_iy, sz_top)
                    && !has_voxel(&obs, sx, sy, stair_ix, flank_iy, sz_top),
                "flanking stair tread must stay traversable support"
            );
        }
    }

    #[test]
    fn blocks_high_curb_and_overhang() {
        let (sx, sy, sz, res) = (60usize, 30usize, 30usize, 0.05);
        let aabb_min = [-1.0, -0.75, -0.10];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 0..sx {
            for iy in 0..sy {
                mark_voxel(&mut meas, sx, sy, ix, iy, 2); // z = 0.025
            }
        }
        // 0.30 m curb starting at x = 1.0 (ix = 40), rising 6 cells (iz = 2..=8).
        let curb_ix = ((1.0 - aabb_min[0]) / res) as usize;
        for iy in 5..25 {
            for iz in 2..=8 {
                mark_voxel(&mut meas, sx, sy, curb_ix, iy, iz);
            }
        }
        // Overhead lintel 0.35 m above floor at x = -0.45 (ix = 11, iz = 9).
        let ov_ix = ((-0.45 - aabb_min[0]) / res) as usize;
        let ov_iy = 15usize;
        mark_voxel(&mut meas, sx, sy, ov_ix, ov_iy, 9);

        let mut clf = LocalSurfaceClassifier::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, 0.46],
            LocalSurfaceConfig::default(),
            &mut sup,
            &mut obs,
        );
        assert!(has_voxel(&obs, sx, sy, curb_ix, 15, 8), "30 cm curb must be obstacle");
        assert!(has_voxel(&obs, sx, sy, ov_ix, ov_iy, 9), "low overhang must be obstacle");
    }

    #[test]
    fn preserves_multi_level_decks() {
        let (sx, sy, sz, res) = (80usize, 50usize, 48usize, 0.05);
        let aabb_min = [-1.0, -1.25, 0.0];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 5..55 {
            for iy in 5..22 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 2);
                mark_voxel(&mut meas, sx, sy, ix, iy, 32);
                for kz in 10..24 {
                    mark_voxel(&mut kf, sx, sy, ix, iy, kz);
                }
            }
        }
        for ix in 55..70 {
            for iy in 5..22 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 32);
            }
        }
        for ix in 5..15 {
            for iy in 22..37 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 2);
            }
        }
        for ix in 5..70 {
            for iy in 37..42 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 2);
            }
        }
        for step in 0..=15 {
            let iy = 22 + step;
            let iz = 32 - step * 2;
            for ix in 55..70 {
                mark_voxel(&mut meas, sx, sy, ix, iy, iz);
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.25, -0.65, 0.562],
            LocalSurfaceConfig::default(),
            &mut sup,
            &mut obs,
        );
        assert!(
            has_voxel(&sup, sx, sy, 25, 12, 2) && has_voxel(&sup, sx, sy, 25, 12, 32),
            "both stacked decks at same (x, y) must stay simultaneously in support_out"
        );
    }

    #[test]
    fn cliff_dropoff_blocks_standing_disc_and_bridge() {
        let (sx, sy, sz, res) = (50usize, 40usize, 30usize, 0.05);
        let aabb_min = [-1.0, -1.0, 0.0];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        let edge_ix = ((0.15 - aabb_min[0]) / res) as usize;
        for ix in 4..=edge_ix {
            for iy in 6..34 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 10); // floor at z = 0.525
            }
        }
        // Confirmed air past the cliff edge below rz_foot - 1 (iz = 2..=8).
        for ix in (edge_ix + 1)..46 {
            for iy in 6..34 {
                for iz in 2..=8 {
                    mark_voxel(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, 0.962],
            LocalSurfaceConfig::default(),
            &mut sup,
            &mut obs,
        );
        let beyond_ix = ((0.30 - aabb_min[0]) / res) as usize;
        let cy = ((-aabb_min[1]) / res) as usize;
        assert!(
            !has_voxel(&sup, sx, sy, beyond_ix, cy, 10),
            "confirmed known_free drop-off inside standing disc must NOT receive synthetic support"
        );
    }

    #[test]
    fn clears_noisy_24x28_stairs_blocks_box() {
        let (sx, sy, sz, res) = (100usize, 70usize, 60usize, 0.05);
        let aabb_min = [-1.0, -1.75, -0.50];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 6..92 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_top = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
            };
            let z_lo = ((z_top - 0.12 - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            let z_hi = ((z_top + 0.06 - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            let stair_rel = x - 0.80;
            let step_idx = if stair_rel >= 0.0 {
                (stair_rel / 0.28).floor() as isize
            } else {
                -1
            };
            let near_riser = (-0.06..=0.06).contains(&(stair_rel - (step_idx.max(0) as f64) * 0.28));
            for iy in 6..64 {
                for iz in z_lo..=z_hi {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                }
                // Fill noisy 8-cell riser connecting previous lower tread into this tread.
                if near_riser && step_idx >= 0 {
                    let prev_top = (step_idx as f64) * 0.24;
                    let r_lo = ((prev_top - 0.12 - aabb_min[2]) / res)
                        .floor()
                        .clamp(0.0, (sz - 1) as f64) as usize;
                    for iz in r_lo..=z_hi {
                        mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        // Stray subsurface noise 7 cells beneath Step 1 top without known_free separating them.
        let s1_ix = ((0.95 - aabb_min[0]) / res) as usize;
        let sub_iz = ((-0.05 - aabb_min[2]) / res) as usize;
        let flank_iy = ((0.80 - aabb_min[1]) / res) as usize;
        mark_voxel(&mut meas, sx, sy, s1_ix, flank_iy, sub_iz);

        // 0.50 m tall box on Step 2 (z = 0.48..0.98) blocking the stair centerline.
        let bx0 = ((1.08 - aabb_min[0]) / res).round() as usize;
        let bx1 = ((1.36 - aabb_min[0]) / res).round() as usize;
        let by0 = ((-0.30 - aabb_min[1]) / res).round() as usize;
        let by1 = ((0.30 - aabb_min[1]) / res).round() as usize;
        let bz0 = ((0.48 - aabb_min[2]) / res).round() as usize;
        let bz1 = ((0.98 - aabb_min[2]) / res).round() as usize;
        for ix in bx0..=bx1 {
            for iy in by0..=by1 {
                for iz in bz0..=bz1 {
                    if ix == bx0 || ix == bx1 || iy == by0 || iy == by1 || iz == bz1 {
                        mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                    }
                }
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, 0.437],
            LocalSurfaceConfig::default(),
            &mut sup,
            &mut obs,
        );

        let s3_ix = ((1.50 - aabb_min[0]) / res) as usize;
        let s3_top_iz = ((0.72 + 0.06 - aabb_min[2]) / res).floor() as usize;
        assert!(
            has_voxel(&sup, sx, sy, s3_ix, flank_iy, s3_top_iz)
                || has_voxel(&sup, sx, sy, s3_ix, flank_iy, s3_top_iz - 1),
            "flanking noisy 24x28 stair tread up to Step 3 must remain in support_out"
        );
        for ix in 6..92 {
            for iz in 0..sz {
                assert!(
                    !has_voxel(&obs, sx, sy, ix, flank_iy, iz),
                    "flanking noisy 24x28 stair must produce zero obstacle voxels (hit ix={ix} iz={iz})"
                );
            }
        }
        let box_cy = (by0 + by1) / 2;
        assert!(
            has_voxel(&obs, sx, sy, (bx0 + bx1) / 2, box_cy, bz1)
                && !has_voxel(&sup, sx, sy, (bx0 + bx1) / 2, box_cy, bz1),
            "box top on Step 2 must be obstacle and excluded from support"
        );
        assert!(
            has_voxel(&obs, sx, sy, bx0, box_cy, bz0 + 4),
            "box front wall on Step 2 must remain FORBIDDEN_OBSTACLE"
        );
    }

    #[test]
    fn bridges_occluded_downhill_tread() {
        let (sx, sy, sz, res) = (80usize, 40usize, 50usize, 0.05_f64);
        let aabb_min: [f64; 3] = [-1.0, -1.0, -0.20];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // 24x28 stair treads with a 2-cell riser shadow behind Step 4 (x in [1.54, 1.64)).
        // Place robot >0.65 m past the lip so Pass 2's underbody disc does not mask Pass 3 bridging.
        let s3_iz = ((0.72 - aabb_min[2]) / res).round() as usize;
        let s4_iz = ((0.96 - aabb_min[2]) / res).round() as usize;
        for ix in 20..76 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let (step_iz, keep) = if x < 1.36 {
                (((0.48 - aabb_min[2]) / res).round() as usize, true)
            } else if x < 1.64 {
                (s3_iz, x < 1.54)
            } else {
                (s4_iz, true)
            };
            if !keep {
                continue;
            }
            for iy in 6..34 {
                mark_voxel(&mut meas, sx, sy, ix, iy, step_iz);
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [2.35, 0.0, 0.96 + cfg.support_height_m],
            cfg,
            &mut sup,
            &mut obs,
        );

        let cy = ((-aabb_min[1]) / res) as usize;
        let s3_ix = ((1.45 - aabb_min[0]) / res) as usize;
        let gap_ix = ((1.57 - aabb_min[0]) / res) as usize;
        assert!(
            has_voxel(&sup, sx, sy, s3_ix, cy, s3_iz),
            "2-cell shadowed lower tread behind climbing robot must stay in support"
        );
        assert!(
            has_voxel(&sup, sx, sy, gap_ix, cy, s3_iz) && !has_voxel(&sup, sx, sy, gap_ix, cy, s4_iz),
            "shadowed downhill gap must fill at lower tread height, not upper lip"
        );
        let s3_lo = ((1.36 - aabb_min[0]) / res) as usize;
        let s3_hi = ((1.64 - aabb_min[0]) / res) as usize;
        for ix in s3_lo..s3_hi {
            for iz in 0..sz {
                assert!(
                    !has_voxel(&obs, sx, sy, ix, cy, iz),
                    "shadowed lower stair tread must produce zero obstacle voxels (ix={ix} iz={iz})"
                );
            }
        }

        // Confirmed known_free strictly below the lower tread (real cliff/overhang void)
        // blocks downhill bridging, whereas open air above s3_iz in front of the riser does not.
        let kf_ix = ((1.61 - aabb_min[0]) / res) as usize;
        for iy in 6..34 {
            mark_voxel(&mut kf, sx, sy, kf_ix, iy, s3_iz - 1);
            mark_voxel(&mut kf, sx, sy, kf_ix, iy, s3_iz - 2);
        }
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [2.35, 0.0, 0.96 + cfg.support_height_m],
            cfg,
            &mut sup,
            &mut obs,
        );
        assert!(
            !has_voxel(&sup, sx, sy, s3_ix, cy, s3_iz),
            "confirmed air below lip must prevent downhill bridging"
        );
    }

    // Live descending-stair LiDAR rays cross open air above the lip grazing line `z1 - m`
    // while observing the lower tread; that air must not block downhill stair bridging.
    #[test]
    fn bridges_descending_stair_with_live_lidar_rays() {
        let (sx, sy, sz, res) = (80usize, 40usize, 50usize, 0.05_f64);
        let aabb_min: [f64; 3] = [-1.0, -1.0, -0.20];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        let s3_iz = ((0.76 - aabb_min[2]) / res).round() as usize;
        let s4_iz = ((0.96 - aabb_min[2]) / res).round() as usize;
        for ix in 20..76 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let (step_iz, keep) = if x < 1.54 {
                (s3_iz, true)
            } else if x < 1.69 {
                (s3_iz, false)
            } else {
                (s4_iz, true)
            };
            if !keep {
                continue;
            }
            for iy in 6..34 {
                mark_voxel(&mut meas, sx, sy, ix, iy, step_iz);
            }
        }
        // Mark known_free along steep descending nose-LiDAR rays (> 45 deg down) above s3_iz.
        let lip_ix = ((1.69 - aabb_min[0]) / res).ceil() as usize;
        for iy in 6..34 {
            mark_voxel(&mut kf, sx, sy, lip_ix - 1, iy, s4_iz - 1);
            mark_voxel(&mut kf, sx, sy, lip_ix - 1, iy, s4_iz - 2);
            mark_voxel(&mut kf, sx, sy, lip_ix - 2, iy, s4_iz - 1);
            mark_voxel(&mut kf, sx, sy, lip_ix - 2, iy, s4_iz - 2);
            mark_voxel(&mut kf, sx, sy, lip_ix - 2, iy, s4_iz - 3);
            mark_voxel(&mut kf, sx, sy, lip_ix - 3, iy, s4_iz - 2);
            mark_voxel(&mut kf, sx, sy, lip_ix - 3, iy, s4_iz - 3);
        }

        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [2.40, 0.0, 0.96 + cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        let cy = ((-aabb_min[1]) / res) as usize;
        let s3_ix = ((1.45 - aabb_min[0]) / res) as usize;
        assert!(
            has_voxel(&sup, sx, sy, s3_ix, cy, s3_iz),
            "descending stair tread observed through live LiDAR air must reach support"
        );
        assert!(
            !has_voxel(&obs, sx, sy, s3_ix, cy, s3_iz),
            "descending stair tread must not be dumped into obstacle_bits"
        );
    }

    // Sparse flat LiDAR rings (0.25 m apart at 5 cm voxels) stay connected as floor support
    // instead of becoming obstacle voxels, while confirmed known_free underneath still blocks.
    #[test]
    fn bridges_sparse_floor_rings() {
        let (sx, sy, sz, res) = (80usize, 40usize, 24usize, 0.05_f64);
        let aabb_min = [-0.5, -1.0, -0.30];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let fz = ((0.0 - aabb_min[2]) / res).round() as usize;

        for ix in (0..sx).step_by(5) {
            for iy in (2..sy - 2).step_by(5) {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz);
            }
        }
        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        let far_ix = 50usize; // x = 2.0 m, well outside the 0.65 m underbody seed disc
        let cy = 22usize;
        assert!(has_voxel(&sup, sx, sy, far_ix, cy, fz), "sparse 0.25 m floor ring must reach support");
        assert!(obs.iter().all(|&b| b == 0), "sparse flat floor must emit zero obstacle voxels");

        // Confirmed known_free trench below floor level stops flat ring bridging across the trench.
        for iy in 0..sy {
            for iz in (fz - 4)..=(fz - 2) {
                mark_voxel(&mut kf, sx, sy, 32, iy, iz);
            }
        }
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        assert!(
            !has_voxel(&sup, sx, sy, far_ix, cy, fz),
            "known_free trench below floor must stop flat bridging"
        );
    }

    // Open-underside floating stairs and thin elevated decks over previously scanned lower-floor
    // known_free must bridge 1-cell riser/ring shadows without turning upper treads into obstacles,
    // while plane-piercing stairwell openings on the elevated deck remain blocked.
    #[test]
    fn floating_stair_and_deck_over_air() {
        let (sx, sy, sz, res) = (80usize, 40usize, 50usize, 0.05_f64);
        let aabb_min = [-0.5, -1.0, -0.10];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        let z_ix = |z: f64| ((z - aabb_min[2]) / res).round() as usize;
        let f1_iz = z_ix(0.0);
        let s4_iz = z_ix(0.45);
        let s5_iz = z_ix(0.56);
        // Scanned Floor 1 + open room air beneath floating Steps 4 and 5.
        for ix in 10..70 {
            for iy in 6..34 {
                mark_voxel(&mut meas, sx, sy, ix, iy, f1_iz);
                for iz in (f1_iz + 1)..s4_iz {
                    mark_voxel(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        // Floating Step 4 (ix 12..=36) and Step 5 (ix 38..=56) with 1-cell riser shadow at ix=37,
        // placed >0.65 m ahead of robot_pos (ix=18.5) so Pass 2's disc does not mask Pass 3.
        for iy in 8..32 {
            for ix in 12..=36 {
                mark_voxel(&mut meas, sx, sy, ix, iy, s4_iz);
            }
            for ix in 38..=56 {
                mark_voxel(&mut meas, sx, sy, ix, iy, s5_iz);
            }
        }
        // Horizontal Floor 1 rays underneath Step 5's soffit fill `[s4_iz, s5_iz - 1]` in the
        // riser shadow column ix=37 without piercing Step 5's solid tread `s5_iz`.
        for iy in 8..32 {
            for iz in s4_iz..s5_iz {
                mark_voxel(&mut kf, sx, sy, 37, iy, iz);
            }
        }
        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        let robot_pos = [aabb_min[0] + 18.5 * res, 0.0, 0.45 + cfg.support_height_m];
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, robot_pos, cfg, &mut sup, &mut obs,
        ));
        let cy = 20usize;
        assert!(
            has_voxel(&sup, sx, sy, 42, cy, s5_iz),
            "floating Step 5 over scanned Floor 1 under-soffit air must bridge into support"
        );
        assert!(
            !has_voxel(&obs, sx, sy, 42, cy, s5_iz),
            "floating Step 5 must not be dumped into obstacle_bits"
        );

        // Plane-piercing stairwell opening at ix=37 (rays pierce Step 5's plane s5_iz) must block!
        for iy in 8..32 {
            mark_voxel(&mut kf, sx, sy, 37, iy, s5_iz);
        }
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, robot_pos, cfg, &mut sup, &mut obs,
        ));
        assert!(
            !has_voxel(&sup, sx, sy, 42, cy, s5_iz),
            "plane-piercing opening between elevated slabs must stay blocked"
        );
    }

    // Stair treads flanked by side-wall rims at tread height stay walkable support, while
    // occluded uphill treads tolerate riser-height voxels and single-cell grazing air.
    #[test]
    fn keeps_walled_treads_and_uphill_riser_noise() {
        let (sx, sy, sz, res) = (100usize, 50usize, 50usize, 0.05_f64);
        let aabb_min = [-1.0, -1.25, 0.0];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 6..92 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_top = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.20
            };
            let iz_top = (z_top / res).round().clamp(0.0, (sz - 1) as f64) as usize;
            let step_idx = if x >= 0.80 { ((x - 0.80) / 0.28).floor() as usize } else { 0 };
            let shadowed = x >= 0.80 && ((x - 0.80) % 0.28) < 0.06;
            for iy in 14..36 {
                if !shadowed {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
                }
            }
            // Side cheek-wall rims at iy=13 and iy=36 flush with each tread's height.
            if x >= 0.80 && step_idx <= 4 {
                for iz in 0..=iz_top {
                    mark_voxel(&mut meas, sx, sy, ix, 13, iz);
                    mark_voxel(&mut meas, sx, sy, ix, 36, iz);
                }
            }
        }
        // Tall riser-face column (wall_rim, not a candidate) plus single-cell grazing known_free
        // at z1-1 before Step 3 (x=1.36) forces Pass 3 bridging past gap_ix.
        let gap_ix = ((1.36 - aabb_min[0]) / res).floor() as usize;
        let s2_iz = (0.40_f64 / res).round() as usize;
        for iy in 14..36 {
            for iz in 0..=(s2_iz + 2) {
                mark_voxel(&mut meas, sx, sy, gap_ix, iy, iz);
            }
            mark_voxel(&mut kf, sx, sy, gap_ix, iy, s2_iz - 1);
        }

        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        let s2_ix = ((1.20 - aabb_min[0]) / res) as usize;
        let s4_ix = ((1.80 - aabb_min[0]) / res) as usize;
        let s4_iz = (0.80_f64 / res).round() as usize;
        assert!(
            has_voxel(&sup, sx, sy, s2_ix, 14, s2_iz) && !has_voxel(&obs, sx, sy, s2_ix, 14, s2_iz),
            "tread cell right next to flush side wall rim must stay walkable"
        );
        assert!(
            has_voxel(&obs, sx, sy, s2_ix, 13, s2_iz) && !has_voxel(&sup, sx, sy, s2_ix, 13, s2_iz),
            "side wall rim itself must remain obstacle"
        );
        assert!(
            has_voxel(&sup, sx, sy, s4_ix, 25, s4_iz),
            "uphill tread behind riser voxel and z1-1 grazing ray must stay connected"
        );
        assert!(
            !has_voxel(&obs, sx, sy, gap_ix, 25, s2_iz + 1)
                && !has_voxel(&obs, sx, sy, gap_ix, 25, s2_iz + 2),
            "bridged stair riser voxels must not be dumped into obstacle_bits"
        );

        // Real overhang above z2 blocks bridging across the gap column.
        for iy in 14..36 {
            mark_voxel(&mut meas, sx, sy, gap_ix, iy, s2_iz + 8);
        }
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        assert!(
            !has_voxel(&sup, sx, sy, s4_ix, 25, s4_iz),
            "genuine overhang above z2 must still block uphill bridging"
        );
    }
}
