//! Pure safe Rust rolling voxel terrain analysis core replacing
//! `src/nav/cpp/include/nav_kernel/terrain_core.hpp`.
//!
//! 1. Rolling voxel grid around vehicle (`shift_grid`)
//! 2. Stack incoming scans into voxels & downsample + time decay (`filter_voxels`)
//! 3. Local median + two-pass least-squares ground plane fit (`estimate_ground`)
//! 4. Reachable-ground connectivity BFS + ceiling filtering (`compute_connectivity`)
//! 5. Dynamic obstacle FOV evidence + height-above-ground cloud generation (`generate_result`).

use std::cmp::Ordering;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct TerrainParams {
    pub scan_voxel_size: f64,
    pub terrain_voxel_size: f64,
    pub terrain_voxel_half_width: i32,
    pub max_points_per_voxel: usize,
    pub max_stored_points: usize,
    pub decay_time: f64,
    pub no_decay_dis: f64,
    pub clearing_dis: f64,
    pub consider_drop: bool,
    pub check_terrain_connectivity: bool,
    pub terrain_under_vehicle: f64,
    pub terrain_connection_height: f64,
    pub ceiling_filtering_height: f64,
    pub terrain_connectivity_radius_cells: i32,
    pub ground_seed_search_radius_cells: i32,
    pub max_ground_seed_error: f64,
    pub clear_dy_obs: bool,
    pub min_dy_obs_dis: f64,
    pub min_dy_obs_angle: f64,
    pub min_dy_obs_rel_z: f64,
    pub abs_dy_obs_rel_z_thre: f64,
    pub min_dy_obs_vfov: f64,
    pub max_dy_obs_vfov: f64,
    pub min_dy_obs_point_num: i32,
    pub obstacle_height_thre: f64,
    pub no_data_obstacle: bool,
    pub no_data_block_skip_num: i32,
    pub min_block_point_num: i32,
    pub vehicle_height: f64,
    pub voxel_point_update_thre: i32,
    pub voxel_time_update_thre: f64,
    pub min_rel_z: f64,
    pub max_rel_z: f64,
    pub dis_ratio_z: f64,
    pub planar_voxel_size: f64,
    pub planar_voxel_half_width: i32,
}

impl Default for TerrainParams {
    fn default() -> Self {
        Self {
            scan_voxel_size: 0.05,
            terrain_voxel_size: 1.0,
            terrain_voxel_half_width: 10,
            max_points_per_voxel: 512,
            max_stored_points: 0,
            decay_time: 2.0,
            no_decay_dis: 4.0,
            clearing_dis: 8.0,
            consider_drop: false,
            check_terrain_connectivity: false,
            terrain_under_vehicle: -0.75,
            terrain_connection_height: 0.50,
            ceiling_filtering_height: 2.00,
            terrain_connectivity_radius_cells: 2,
            ground_seed_search_radius_cells: 10,
            max_ground_seed_error: 1.00,
            clear_dy_obs: false,
            min_dy_obs_dis: 0.3,
            min_dy_obs_angle: 0.0,
            min_dy_obs_rel_z: -0.5,
            abs_dy_obs_rel_z_thre: 0.2,
            min_dy_obs_vfov: -16.0,
            max_dy_obs_vfov: 16.0,
            min_dy_obs_point_num: 1,
            obstacle_height_thre: 0.2,
            no_data_obstacle: false,
            no_data_block_skip_num: 0,
            min_block_point_num: 10,
            vehicle_height: 1.5,
            voxel_point_update_thre: 100,
            voxel_time_update_thre: 2.0,
            min_rel_z: -1.5,
            max_rel_z: 0.2,
            dis_ratio_z: 0.2,
            planar_voxel_size: 0.2,
            planar_voxel_half_width: 25,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct TerrainResult {
    /// Flat `[x, y, z, height_above_ground, ...]`
    pub terrain_points: Vec<f32>,
    pub n_points: usize,
    pub elevation_map: Vec<f32>,
    /// `0` unobserved/disconnected, `1` connected support, `-1` ceiling.
    pub connectivity_map: Vec<i8>,
    pub connected_cells: usize,
    pub ceiling_cells: usize,
    pub map_width: usize,
    pub map_origin_x: f32,
    pub map_origin_y: f32,
    pub map_resolution: f32,
}

#[derive(Clone, Copy, Debug)]
struct Point4 {
    x: f32,
    y: f32,
    z: f32,
    t: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct CompactEntry {
    kx: i32,
    ky: i32,
    kz: i32,
    idx: u32,
}

#[derive(Clone, Copy, Debug)]
struct CellEntry {
    ix: usize,
    iy: usize,
    x: f32,
    y: f32,
    z: f32,
}

#[derive(Clone, Copy, Debug)]
struct NeighborSample {
    x: f64,
    y: f64,
    z: f64,
}

pub struct TerrainAnalysisCore {
    p: TerrainParams,
    terrain_voxel_width: usize,
    terrain_voxel_num: usize,
    planar_voxel_width: usize,
    planar_voxel_num: usize,
    terrain_voxel_cloud: Vec<Vec<Point4>>,
    terrain_voxel_update_num: Vec<i32>,
    terrain_voxel_update_time: Vec<f64>,
    shift_x: i32,
    shift_y: i32,
    planar_elev: Vec<f32>,
    planar_grad_x: Vec<f32>,
    planar_grad_y: Vec<f32>,
    planar_observed: Vec<u8>,
    planar_edge: Vec<i32>,
    planar_dy_obs: Vec<i32>,
    planar_conn: Vec<i8>,
    planar_point_count: Vec<i32>,
    padded_cell_count: Vec<i32>,
    cell_offsets: Vec<usize>,
    cell_write_pos: Vec<usize>,
    flat_cell_points: Vec<[f32; 3]>,
    cell_entries: Vec<CellEntry>,
    median_scratch: Vec<f32>,
    bfs_queue: Vec<usize>,
    cropped: Vec<Point4>,
    vx: f64,
    vy: f64,
    vz: f64,
    vrecx: f64,
    vrecy: f64,
    no_data_inited: u8,
    dyaw_c: f32,
    dyaw_s: f32,
    dpitch_c: f32,
    dpitch_s: f32,
    droll_c: f32,
    droll_s: f32,
    system_inited: bool,
    system_init_time: f64,
}

#[inline]
fn voxel_index(coord: f64, origin: f64, size: f64, half_width: i32) -> i32 {
    (((coord - origin + 0.5 * size) / size).floor() as i32) + half_width
}

#[allow(clippy::too_many_arguments)]
fn fit_cell_ground_plane(
    pts: &[[f32; 3]],
    center_x: f64,
    center_y: f64,
    cell_elev: f64,
    height_thre: f64,
    neighbors: &[NeighborSample],
) -> Option<(f32, f32)> {
    let mut mx = 0.0;
    let mut my = 0.0;
    let mut mz = 0.0;
    let mut count = 0usize;
    for p in pts {
        let pz = p[2] as f64;
        if (pz - cell_elev).abs() > height_thre {
            continue;
        }
        mx += (p[0] as f64) - center_x;
        my += (p[1] as f64) - center_y;
        mz += pz;
        count += 1;
    }
    for n in neighbors {
        mx += n.x;
        my += n.y;
        mz += n.z;
        count += 1;
    }
    if count < 3 {
        return None;
    }
    let dc = count as f64;
    mx /= dc;
    my /= dc;
    mz /= dc;

    let (mut xx, mut yy, mut xy, mut xz, mut yz) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for p in pts {
        let pz = p[2] as f64;
        if (pz - cell_elev).abs() > height_thre {
            continue;
        }
        let x = ((p[0] as f64) - center_x) - mx;
        let y = ((p[1] as f64) - center_y) - my;
        let z = pz - mz;
        xx += x * x;
        yy += y * y;
        xy += x * y;
        xz += x * z;
        yz += y * z;
    }
    for n in neighbors {
        let x = n.x - mx;
        let y = n.y - my;
        let z = n.z - mz;
        xx += x * x;
        yy += y * y;
        xy += x * y;
        xz += x * z;
        yz += y * z;
    }
    let det = xx * yy - xy * xy;
    if det < 1e-9 {
        return None;
    }
    let gx = (xz * yy - yz * xy) / det;
    let gy = (yz * xx - xz * xy) / det;
    let gz = mz - gx * mx - gy * my;
    if !gx.is_finite() || !gy.is_finite() || !gz.is_finite() {
        return None;
    }
    Some((gx as f32, gy as f32))
}

impl TerrainAnalysisCore {
    pub fn new(params: TerrainParams) -> Self {
        let tv_w = (2 * params.terrain_voxel_half_width.max(1) + 1) as usize;
        let tv_n = tv_w * tv_w;
        let pv_w = (2 * params.planar_voxel_half_width.max(1) + 1) as usize;
        let pv_n = pv_w * pv_w;
        Self {
            p: params,
            terrain_voxel_width: tv_w,
            terrain_voxel_num: tv_n,
            planar_voxel_width: pv_w,
            planar_voxel_num: pv_n,
            terrain_voxel_cloud: vec![Vec::new(); tv_n],
            terrain_voxel_update_num: vec![0; tv_n],
            terrain_voxel_update_time: vec![0.0; tv_n],
            shift_x: 0,
            shift_y: 0,
            planar_elev: vec![0.0; pv_n],
            planar_grad_x: vec![0.0; pv_n],
            planar_grad_y: vec![0.0; pv_n],
            planar_observed: vec![0; pv_n],
            planar_edge: vec![0; pv_n],
            planar_dy_obs: vec![0; pv_n],
            planar_conn: vec![0; pv_n],
            planar_point_count: vec![0; pv_n],
            padded_cell_count: vec![0; (pv_w + 2) * (pv_w + 2)],
            cell_offsets: vec![0; pv_n + 1],
            cell_write_pos: vec![0; pv_n],
            flat_cell_points: Vec::new(),
            cell_entries: Vec::new(),
            median_scratch: Vec::new(),
            bfs_queue: Vec::new(),
            cropped: Vec::new(),
            vx: 0.0,
            vy: 0.0,
            vz: 0.0,
            vrecx: 0.0,
            vrecy: 0.0,
            no_data_inited: 0,
            dyaw_c: 1.0,
            dyaw_s: 0.0,
            dpitch_c: 1.0,
            dpitch_s: 0.0,
            droll_c: 1.0,
            droll_s: 0.0,
            system_inited: false,
            system_init_time: 0.0,
        }
    }

    pub fn params(&self) -> &TerrainParams {
        &self.p
    }

    pub fn stored_point_count(&self) -> usize {
        self.terrain_voxel_cloud.iter().map(Vec::len).sum()
    }

    pub fn clear(&mut self) {
        for v in &mut self.terrain_voxel_cloud {
            v.clear();
        }
        self.terrain_voxel_update_num.fill(0);
        self.terrain_voxel_update_time.fill(0.0);
        self.no_data_inited = 0;
        self.system_inited = false;
        self.shift_x = 0;
        self.shift_y = 0;
    }

    pub fn update_vehicle(&mut self, x: f64, y: f64, z: f64, roll: f64, pitch: f64, yaw: f64) {
        self.vx = x;
        self.vy = y;
        self.vz = z;
        let (sr, cr) = roll.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sy, cy) = yaw.sin_cos();
        self.dyaw_c = cy as f32;
        self.dyaw_s = sy as f32;
        self.dpitch_c = cp as f32;
        self.dpitch_s = sp as f32;
        self.droll_c = cr as f32;
        self.droll_s = sr as f32;
        if self.no_data_inited == 0 {
            self.vrecx = x;
            self.vrecy = y;
            self.no_data_inited = 1;
        }
        if self.no_data_inited == 1 && (x - self.vrecx).hypot(y - self.vrecy) >= self.p.no_decay_dis {
            self.no_data_inited = 2;
        }
    }

    /// Process flat `[x, y, z, intensity, ...]` cloud at monotonic `timestamp`.
    pub fn process(&mut self, cloud_xyzi: &[f32], timestamp: f64) -> TerrainResult {
        if !self.system_inited {
            self.system_init_time = timestamp;
            self.shift_x = (self.vx / self.p.terrain_voxel_size).round() as i32;
            self.shift_y = (self.vy / self.p.terrain_voxel_size).round() as i32;
            self.system_inited = true;
        }
        let rel_time = timestamp - self.system_init_time;
        let f_rel = rel_time as f32;

        self.cropped.clear();
        let (fvx, fvy, fvz) = (self.vx as f32, self.vy as f32, self.vz as f32);
        let max_dis = (self.p.terrain_voxel_size * (self.p.terrain_voxel_half_width + 1) as f64) as f32;
        let max_dis_sq = max_dis * max_dis;
        let min_rel_z = self.p.min_rel_z as f32;
        let max_rel_z = self.p.max_rel_z as f32;
        let dis_ratio = self.p.dis_ratio_z as f32;

        for chunk in cloud_xyzi.chunks_exact(4) {
            let (px, py, pz) = (chunk[0], chunk[1], chunk[2]);
            let (rx, ry) = (px - fvx, py - fvy);
            let dis_sq = rx * rx + ry * ry;
            if dis_sq >= max_dis_sq {
                continue;
            }
            let relz = pz - fvz;
            let margin = if dis_ratio == 0.0 { 0.0 } else { dis_ratio * dis_sq.sqrt() };
            if relz > min_rel_z - margin && relz < max_rel_z + margin {
                self.cropped.push(Point4 { x: px, y: py, z: pz, t: f_rel });
            }
        }

        self.shift_grid();

        let cen_x = self.p.terrain_voxel_size * (self.shift_x as f64);
        let cen_y = self.p.terrain_voxel_size * (self.shift_y as f64);
        let w = self.terrain_voxel_width as i32;
        for &pt in &self.cropped {
            let ix = voxel_index(pt.x as f64, cen_x, self.p.terrain_voxel_size, self.p.terrain_voxel_half_width);
            let iy = voxel_index(pt.y as f64, cen_y, self.p.terrain_voxel_size, self.p.terrain_voxel_half_width);
            if ix >= 0 && ix < w && iy >= 0 && iy < w {
                let idx = (ix as usize) * self.terrain_voxel_width + (iy as usize);
                self.terrain_voxel_cloud[idx].push(pt);
                self.terrain_voxel_update_num[idx] += 1;
            }
        }

        self.filter_voxels(rel_time);
        self.estimate_ground();
        self.generate_result()
    }

    fn shift_grid(&mut self) {
        let mut cen_x = self.p.terrain_voxel_size * (self.shift_x as f64);
        let mut cen_y = self.p.terrain_voxel_size * (self.shift_y as f64);
        let w = self.terrain_voxel_width;

        while self.vx - cen_x < -self.p.terrain_voxel_size {
            for iy in 0..w {
                let mut tmp = std::mem::take(&mut self.terrain_voxel_cloud[w * (w - 1) + iy]);
                for ix in (1..w).rev() {
                    let dst = w * ix + iy;
                    let src = w * (ix - 1) + iy;
                    self.terrain_voxel_cloud[dst] = std::mem::take(&mut self.terrain_voxel_cloud[src]);
                    self.terrain_voxel_update_num[dst] = self.terrain_voxel_update_num[src];
                    self.terrain_voxel_update_time[dst] = self.terrain_voxel_update_time[src];
                }
                tmp.clear();
                self.terrain_voxel_cloud[iy] = tmp;
                self.terrain_voxel_update_num[iy] = 0;
                self.terrain_voxel_update_time[iy] = 0.0;
            }
            self.shift_x -= 1;
            cen_x = self.p.terrain_voxel_size * (self.shift_x as f64);
        }
        while self.vx - cen_x > self.p.terrain_voxel_size {
            for iy in 0..w {
                let mut tmp = std::mem::take(&mut self.terrain_voxel_cloud[iy]);
                for ix in 0..(w - 1) {
                    let dst = w * ix + iy;
                    let src = w * (ix + 1) + iy;
                    self.terrain_voxel_cloud[dst] = std::mem::take(&mut self.terrain_voxel_cloud[src]);
                    self.terrain_voxel_update_num[dst] = self.terrain_voxel_update_num[src];
                    self.terrain_voxel_update_time[dst] = self.terrain_voxel_update_time[src];
                }
                tmp.clear();
                let edge = w * (w - 1) + iy;
                self.terrain_voxel_cloud[edge] = tmp;
                self.terrain_voxel_update_num[edge] = 0;
                self.terrain_voxel_update_time[edge] = 0.0;
            }
            self.shift_x += 1;
            cen_x = self.p.terrain_voxel_size * (self.shift_x as f64);
        }
        while self.vy - cen_y < -self.p.terrain_voxel_size {
            for ix in 0..w {
                let mut tmp = std::mem::take(&mut self.terrain_voxel_cloud[w * ix + (w - 1)]);
                for iy in (1..w).rev() {
                    let dst = w * ix + iy;
                    let src = w * ix + (iy - 1);
                    self.terrain_voxel_cloud[dst] = std::mem::take(&mut self.terrain_voxel_cloud[src]);
                    self.terrain_voxel_update_num[dst] = self.terrain_voxel_update_num[src];
                    self.terrain_voxel_update_time[dst] = self.terrain_voxel_update_time[src];
                }
                tmp.clear();
                let edge = w * ix;
                self.terrain_voxel_cloud[edge] = tmp;
                self.terrain_voxel_update_num[edge] = 0;
                self.terrain_voxel_update_time[edge] = 0.0;
            }
            self.shift_y -= 1;
            cen_y = self.p.terrain_voxel_size * (self.shift_y as f64);
        }
        while self.vy - cen_y > self.p.terrain_voxel_size {
            for ix in 0..w {
                let mut tmp = std::mem::take(&mut self.terrain_voxel_cloud[w * ix]);
                for iy in 0..(w - 1) {
                    let dst = w * ix + iy;
                    let src = w * ix + (iy + 1);
                    self.terrain_voxel_cloud[dst] = std::mem::take(&mut self.terrain_voxel_cloud[src]);
                    self.terrain_voxel_update_num[dst] = self.terrain_voxel_update_num[src];
                    self.terrain_voxel_update_time[dst] = self.terrain_voxel_update_time[src];
                }
                tmp.clear();
                let edge = w * ix + (w - 1);
                self.terrain_voxel_cloud[edge] = tmp;
                self.terrain_voxel_update_num[edge] = 0;
                self.terrain_voxel_update_time[edge] = 0.0;
            }
            self.shift_y += 1;
            cen_y = self.p.terrain_voxel_size * (self.shift_y as f64);
        }
    }

    fn compact_points(
        scan_voxel_size: f64,
        points: &mut Vec<Point4>,
        limit: usize,
        bounded: bool,
        scratch: &mut Vec<CompactEntry>,
        out: &mut Vec<Point4>,
    ) {
        if points.is_empty() {
            return;
        }
        if bounded && limit == 0 {
            points.clear();
            return;
        }
        let mut leaf = scan_voxel_size.max(0.01);
        let mut prev_size = usize::MAX;
        loop {
            let inv = 1.0 / leaf;
            scratch.clear();
            scratch.reserve(points.len());
            for (i, pt) in points.iter().enumerate() {
                scratch.push(CompactEntry {
                    kx: ((pt.x as f64) * inv).floor() as i32,
                    ky: ((pt.y as f64) * inv).floor() as i32,
                    kz: ((pt.z as f64) * inv).floor() as i32,
                    idx: i as u32,
                });
            }
            scratch.sort_unstable();
            let mut unique_count = 1usize;
            for i in 1..scratch.len() {
                let (a, b) = (scratch[i - 1], scratch[i]);
                if a.kx != b.kx || a.ky != b.ky || a.kz != b.kz {
                    unique_count += 1;
                }
            }
            if !bounded || unique_count <= limit {
                out.clear();
                out.reserve(unique_count);
                let mut run_start = 0usize;
                while run_start < scratch.len() {
                    let first = scratch[run_start];
                    let mut best = points[first.idx as usize];
                    let mut i = run_start + 1;
                    while i < scratch.len()
                        && scratch[i].kx == first.kx
                        && scratch[i].ky == first.ky
                        && scratch[i].kz == first.kz
                    {
                        let pt = points[scratch[i].idx as usize];
                        let higher = pt.z > best.z + 1e-4;
                        let same_h = (pt.z - best.z).abs() <= 1e-4;
                        if higher || (same_h && pt.t > best.t) {
                            best = pt;
                        }
                        i += 1;
                    }
                    out.push(best);
                    run_start = i;
                }
                std::mem::swap(points, out);
                return;
            }
            let ratio = ((unique_count as f64) / (limit as f64)).cbrt();
            leaf *= if unique_count >= prev_size { 2.0 } else { ratio.max(1.15) };
            prev_size = unique_count;
        }
    }

    fn filter_voxels(&mut self, rel_time: f64) {
        let (fvx, fvy, fvz) = (self.vx as f32, self.vy as f32, self.vz as f32);
        let no_decay_sq = (self.p.no_decay_dis * self.p.no_decay_dis) as f32;
        let decay_time = self.p.decay_time as f32;
        let f_rel = rel_time as f32;
        let min_rel_z = self.p.min_rel_z as f32;
        let max_rel_z = self.p.max_rel_z as f32;
        let dis_ratio = self.p.dis_ratio_z as f32;
        let pt_thre = self.p.voxel_point_update_thre;
        let time_thre = self.p.voxel_time_update_thre;
        let max_per = self.p.max_points_per_voxel;
        let scan_vs = self.p.scan_voxel_size;

        let mut filtered = Vec::new();
        let mut scratch = Vec::new();
        let mut out = Vec::new();

        for idx in 0..self.terrain_voxel_num {
            let vc = &mut self.terrain_voxel_cloud[idx];
            let over = max_per > 0 && vc.len() > max_per;
            if !over
                && self.terrain_voxel_update_num[idx] < pt_thre
                && rel_time - self.terrain_voxel_update_time[idx] < time_thre
            {
                continue;
            }
            filtered.clear();
            filtered.reserve(vc.len());
            for &pt in vc.iter() {
                let (dx, dy) = (pt.x - fvx, pt.y - fvy);
                let dis_sq = dx * dx + dy * dy;
                if f_rel - pt.t >= decay_time && dis_sq >= no_decay_sq {
                    continue;
                }
                let relz = pt.z - fvz;
                let margin = if dis_ratio == 0.0 { 0.0 } else { dis_ratio * dis_sq.sqrt() };
                if relz > min_rel_z - margin && relz < max_rel_z + margin {
                    filtered.push(pt);
                }
            }
            Self::compact_points(scan_vs, &mut filtered, max_per, max_per > 0, &mut scratch, &mut out);
            vc.clear();
            vc.extend_from_slice(&filtered);
            self.terrain_voxel_update_num[idx] = 0;
            self.terrain_voxel_update_time[idx] = rel_time;
        }
        self.enforce_global_point_limit();
    }

    fn enforce_global_point_limit(&mut self) {
        let limit = self.p.max_stored_points;
        if limit == 0 {
            return;
        }
        let total = self.stored_point_count();
        if total <= limit {
            return;
        }
        let w = self.terrain_voxel_width as i32;
        let hw = self.p.terrain_voxel_half_width;
        let mut active: Vec<usize> = (0..self.terrain_voxel_num)
            .filter(|&i| !self.terrain_voxel_cloud[i].is_empty())
            .collect();
        active.sort_unstable_by_key(|&i| {
            let ax = (i as i32) / w - hw;
            let ay = (i as i32) % w - hw;
            (ax * ax + ay * ay, i)
        });
        let mut targets = vec![0usize; self.terrain_voxel_num];
        if limit < active.len() {
            for &idx in active.iter().take(limit) {
                targets[idx] = 1;
            }
        } else {
            let mut rem = limit - active.len();
            let extra_total = total - active.len();
            for &idx in &active {
                targets[idx] = 1;
                if extra_total > 0 {
                    let cap = self.terrain_voxel_cloud[idx].len() - 1;
                    let extra = cap.saturating_mul(rem) / extra_total;
                    targets[idx] += cap.min(extra);
                }
            }
            let assigned: usize = active.iter().map(|&i| targets[i]).sum();
            rem = limit.saturating_sub(assigned);
            for &idx in &active {
                if rem == 0 {
                    break;
                }
                if targets[idx] < self.terrain_voxel_cloud[idx].len() {
                    targets[idx] += 1;
                    rem -= 1;
                }
            }
        }
        let mut scratch = Vec::new();
        let mut out = Vec::new();
        for &idx in &active {
            Self::compact_points(
                self.p.scan_voxel_size,
                &mut self.terrain_voxel_cloud[idx],
                targets[idx],
                true,
                &mut scratch,
                &mut out,
            );
        }
    }

    fn accumulate_dy_obs(&mut self, pt: Point4, voxel_idx: usize) {
        let dx = pt.x - (self.vx as f32);
        let dy = pt.y - (self.vy as f32);
        let dz = pt.z - (self.vz as f32);
        let dis = (dx * dx + dy * dy).sqrt();
        if dis > self.p.min_dy_obs_dis as f32 {
            let angle = (dz - self.p.min_dy_obs_rel_z as f32).atan2(dis.max(1e-6)) * (180.0 / PI as f32);
            if angle <= self.p.min_dy_obs_angle as f32 {
                return;
            }
            let x2 = dx * self.dyaw_c + dy * self.dyaw_s;
            let y2 = -dx * self.dyaw_s + dy * self.dyaw_c;
            let z2 = dz;
            let x3 = x2 * self.dpitch_c - z2 * self.dpitch_s;
            let y3 = y2;
            let z3 = x2 * self.dpitch_s + z2 * self.dpitch_c;
            let y4 = y3 * self.droll_c + z3 * self.droll_s;
            let z4 = -y3 * self.droll_s + z3 * self.droll_c;
            let dis4 = (x3 * x3 + y4 * y4).sqrt();
            let angle4 = z4.atan2(dis4.max(1e-6)) * (180.0 / PI as f32);
            if (angle4 > self.p.min_dy_obs_vfov as f32 && angle4 < self.p.max_dy_obs_vfov as f32)
                || z4.abs() < self.p.abs_dy_obs_rel_z_thre as f32
            {
                self.planar_dy_obs[voxel_idx] += 1;
            }
        } else {
            self.planar_dy_obs[voxel_idx] += self.p.min_dy_obs_point_num;
        }
    }

    fn estimate_ground(&mut self) {
        let pw = self.planar_voxel_width;
        let padded_w = pw + 2;
        self.planar_elev.fill(f32::NAN);
        self.planar_grad_x.fill(0.0);
        self.planar_grad_y.fill(0.0);
        self.planar_observed.fill(0);
        if self.p.clear_dy_obs {
            self.planar_dy_obs.fill(0);
        }
        self.padded_cell_count.fill(0);
        self.cell_entries.clear();

        let hw = self.p.terrain_voxel_half_width;
        let planar_span = ((self.p.planar_voxel_size * self.p.planar_voxel_half_width as f64)
            / self.p.terrain_voxel_size.max(0.1))
        .ceil() as i32
            + 1;
        let ix_min = (hw - planar_span).max(0) as usize;
        let ix_max = (hw + planar_span).min(self.terrain_voxel_width as i32 - 1) as usize;
        let fvz = self.vz as f32;
        let pwi = pw as i32;

        for vx_idx in ix_min..=ix_max {
            for vy_idx in ix_min..=ix_max {
                let v_idx = self.terrain_voxel_width * vx_idx + vy_idx;
                let n = self.terrain_voxel_cloud[v_idx].len();
                for k in 0..n {
                    let pt = self.terrain_voxel_cloud[v_idx][k];
                    let relz = (pt.z - fvz) as f64;
                    if relz <= self.p.min_rel_z || relz >= self.p.max_rel_z {
                        continue;
                    }
                    let ix = voxel_index(pt.x as f64, self.vx, self.p.planar_voxel_size, self.p.planar_voxel_half_width);
                    let iy = voxel_index(pt.y as f64, self.vy, self.p.planar_voxel_size, self.p.planar_voxel_half_width);
                    if ix >= -1 && ix <= pwi && iy >= -1 && iy <= pwi {
                        self.padded_cell_count[((ix + 1) as usize) * padded_w + ((iy + 1) as usize)] += 1;
                    }
                    if ix >= 0 && ix < pwi && iy >= 0 && iy < pwi {
                        let (uix, uiy) = (ix as usize, iy as usize);
                        let index = pw * uix + uiy;
                        self.planar_observed[index] = 1;
                        self.cell_entries.push(CellEntry { ix: uix, iy: uiy, x: pt.x, y: pt.y, z: pt.z });
                        if self.p.clear_dy_obs {
                            self.accumulate_dy_obs(pt, index);
                        }
                    }
                }
            }
        }

        let mut offset = 0usize;
        for nx in 0..pw {
            let (r0, r1, r2) = (nx * padded_w, (nx + 1) * padded_w, (nx + 2) * padded_w);
            let row_base = pw * nx;
            for ny in 0..pw {
                let idx = row_base + ny;
                self.cell_offsets[idx] = offset;
                self.cell_write_pos[idx] = offset;
                offset += self.padded_cell_count[r1 + ny + 1] as usize;
                self.planar_point_count[idx] = self.padded_cell_count[r0 + ny]
                    + self.padded_cell_count[r0 + ny + 1]
                    + self.padded_cell_count[r0 + ny + 2]
                    + self.padded_cell_count[r1 + ny]
                    + self.padded_cell_count[r1 + ny + 1]
                    + self.padded_cell_count[r1 + ny + 2]
                    + self.padded_cell_count[r2 + ny]
                    + self.padded_cell_count[r2 + ny + 1]
                    + self.padded_cell_count[r2 + ny + 2];
            }
        }
        self.cell_offsets[self.planar_voxel_num] = offset;
        self.flat_cell_points.resize(offset, [0.0; 3]);
        for e in &self.cell_entries {
            let idx = pw * e.ix + e.iy;
            let pos = self.cell_write_pos[idx];
            self.flat_cell_points[pos] = [e.x, e.y, e.z];
            self.cell_write_pos[idx] = pos + 1;
        }

        if self.p.clear_dy_obs {
            for &pt in &self.cropped {
                let ix = voxel_index(pt.x as f64, self.vx, self.p.planar_voxel_size, self.p.planar_voxel_half_width);
                let iy = voxel_index(pt.y as f64, self.vy, self.p.planar_voxel_size, self.p.planar_voxel_half_width);
                if ix < 0 || ix >= pwi || iy < 0 || iy >= pwi {
                    continue;
                }
                let dx = pt.x - self.vx as f32;
                let dy = pt.y - self.vy as f32;
                let dz = pt.z - self.vz as f32;
                let dis = (dx * dx + dy * dy).sqrt();
                let angle = (dz - self.p.min_dy_obs_rel_z as f32).atan2(dis.max(1e-6)) * (180.0 / PI as f32);
                if angle > self.p.min_dy_obs_angle as f32 {
                    self.planar_dy_obs[pw * (ix as usize) + (iy as usize)] = 0;
                }
            }
        }

        // Estimate ground from the lowest coherent surface band so overhead lintels,
        // overhangs, or upper-floor returns within max_rel_z never pull ground up.
        let band = (self.p.obstacle_height_thre as f32).max(0.15);
        for i in 0..self.planar_voxel_num {
            if self.planar_observed[i] != 0 {
                let (b, e) = (self.cell_offsets[i], self.cell_offsets[i + 1]);
                self.median_scratch.clear();
                for k in b..e {
                    self.median_scratch.push(self.flat_cell_points[k][2]);
                }
                self.median_scratch
                    .sort_unstable_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));
                let anchor_idx = if self.median_scratch.len() >= 5 {
                    self.median_scratch.len() / 10
                } else {
                    0
                };
                let z_anchor = self.median_scratch[anchor_idx];
                let z_hi = z_anchor + band;
                let end = self
                    .median_scratch
                    .partition_point(|&z| z <= z_hi)
                    .max(anchor_idx + 1);
                let slice = &self.median_scratch[anchor_idx..end];
                let mid = slice.len() / 2;
                self.planar_elev[i] = if slice.len() % 2 == 1 {
                    slice[mid]
                } else {
                    0.5 * (slice[mid - 1] + slice[mid])
                };
            }
        }

        // Collect plane-fit failures separately so neighbor lookups read an immutable snapshot.
        self.bfs_queue.clear();
        let mut neighbors = [NeighborSample { x: 0.0, y: 0.0, z: 0.0 }; 8];
        for index in 0..self.planar_voxel_num {
            if self.planar_observed[index] == 0 || !self.planar_elev[index].is_finite() {
                continue;
            }
            let cx = (index / pw) as i32;
            let cy = (index % pw) as i32;
            let center_x = self.vx + ((cx - self.p.planar_voxel_half_width) as f64) * self.p.planar_voxel_size;
            let center_y = self.vy + ((cy - self.p.planar_voxel_half_width) as f64) * self.p.planar_voxel_size;
            let mut n_cnt = 0usize;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let (nx, ny) = (cx + dx, cy + dy);
                    if nx < 0 || nx >= pwi || ny < 0 || ny >= pwi {
                        continue;
                    }
                    let nb = pw * (nx as usize) + (ny as usize);
                    if self.planar_observed[nb] == 0 || !self.planar_elev[nb].is_finite() {
                        continue;
                    }
                    neighbors[n_cnt] = NeighborSample {
                        x: (dx as f64) * self.p.planar_voxel_size,
                        y: (dy as f64) * self.p.planar_voxel_size,
                        z: self.planar_elev[nb] as f64,
                    };
                    n_cnt += 1;
                }
            }
            let pts = &self.flat_cell_points[self.cell_offsets[index]..self.cell_offsets[index + 1]];
            if let Some((gx, gy)) = fit_cell_ground_plane(
                pts,
                center_x,
                center_y,
                self.planar_elev[index] as f64,
                self.p.obstacle_height_thre,
                &neighbors[..n_cnt],
            ) {
                self.planar_grad_x[index] = gx;
                self.planar_grad_y[index] = gy;
            } else {
                // Match CMU terrain_analysis: keep quantile planar_elev with zero slope on
                // sparse/collinear outer rings instead of wiping the cell to NaN obstacle.
                self.planar_grad_x[index] = 0.0;
                self.planar_grad_y[index] = 0.0;
            }
        }
        self.compute_connectivity();
    }

    #[inline]
    fn has_ground_support(&self, index: usize) -> bool {
        self.planar_observed[index] != 0 && self.planar_elev[index].is_finite()
    }

    fn compute_connectivity(&mut self) {
        self.planar_conn.fill(0);
        if !self.p.check_terrain_connectivity {
            for i in 0..self.planar_voxel_num {
                if self.has_ground_support(i) {
                    self.planar_conn[i] = 1;
                }
            }
            return;
        }
        let pw = self.planar_voxel_width;
        let pwi = pw as i32;
        let half = self.p.planar_voxel_half_width;
        let expected_ground = (self.vz + self.p.terrain_under_vehicle) as f32;
        let seed_r = self.p.ground_seed_search_radius_cells.max(0);
        let mut seed: Option<usize> = None;
        let mut seed_err = f32::INFINITY;
        for dx in -seed_r..=seed_r {
            for dy in -seed_r..=seed_r {
                let (x, y) = (half + dx, half + dy);
                if x < 0 || x >= pwi || y < 0 || y >= pwi {
                    continue;
                }
                let idx = pw * (x as usize) + (y as usize);
                if !self.has_ground_support(idx) {
                    continue;
                }
                let err = (self.planar_elev[idx] - expected_ground).abs();
                if err < seed_err {
                    seed_err = err;
                    seed = Some(idx);
                }
            }
        }
        let Some(seed_idx) = seed.filter(|_| seed_err <= self.p.max_ground_seed_error as f32) else {
            return;
        };

        let radius = self.p.terrain_connectivity_radius_cells.max(1);
        let r_sq = radius * radius;
        let max_step = self.p.terrain_connection_height.max(0.0) as f32;
        self.bfs_queue.clear();
        self.planar_conn[seed_idx] = 1;
        self.bfs_queue.push(seed_idx);
        let mut head = 0usize;
        while head < self.bfs_queue.len() {
            let cur = self.bfs_queue[head];
            head += 1;
            let cx = (cur / pw) as i32;
            let cy = (cur % pw) as i32;
            for dx in -radius..=radius {
                for dy in -radius..=radius {
                    if (dx == 0 && dy == 0) || dx * dx + dy * dy > r_sq {
                        continue;
                    }
                    let (nx, ny) = (cx + dx, cy + dy);
                    if nx < 0 || nx >= pwi || ny < 0 || ny >= pwi {
                        continue;
                    }
                    let next = pw * (nx as usize) + (ny as usize);
                    if self.planar_conn[next] != 0 || !self.has_ground_support(next) {
                        continue;
                    }
                    if (self.planar_elev[cur] - self.planar_elev[next]).abs() <= max_step {
                        self.planar_conn[next] = 1;
                        self.bfs_queue.push(next);
                    }
                }
            }
        }

        let ceil_step = self.p.terrain_connection_height.max(self.p.ceiling_filtering_height) as f32;
        for idx in 0..self.planar_voxel_num {
            if self.planar_conn[idx] != 0 || !self.has_ground_support(idx) {
                continue;
            }
            let cx = (idx / pw) as i32;
            let cy = (idx % pw) as i32;
            let mut nearest = f32::INFINITY;
            for dx in -radius..=radius {
                for dy in -radius..=radius {
                    if dx * dx + dy * dy > r_sq {
                        continue;
                    }
                    let (nx, ny) = (cx + dx, cy + dy);
                    if nx < 0 || nx >= pwi || ny < 0 || ny >= pwi {
                        continue;
                    }
                    let nb = pw * (nx as usize) + (ny as usize);
                    if self.planar_conn[nb] == 1 {
                        nearest = nearest.min((self.planar_elev[idx] - self.planar_elev[nb]).abs());
                    }
                }
            }
            if nearest.is_finite() && nearest >= ceil_step {
                self.planar_conn[idx] = -1;
            }
        }
    }

    fn generate_result(&mut self) -> TerrainResult {
        let pw = self.planar_voxel_width;
        let mut res = TerrainResult {
            terrain_points: Vec::with_capacity(self.cell_entries.len() * 4),
            n_points: 0,
            elevation_map: self.planar_elev.clone(),
            connectivity_map: self.planar_conn.clone(),
            connected_cells: 0,
            ceiling_cells: 0,
            map_width: pw,
            map_origin_x: self.vx as f32,
            map_origin_y: self.vy as f32,
            map_resolution: self.p.planar_voxel_size as f32,
        };
        if self.p.check_terrain_connectivity {
            for i in 0..self.planar_voxel_num {
                if self.planar_conn[i] == 1 {
                    if self.has_ground_support(i) {
                        res.connected_cells += 1;
                    }
                } else {
                    res.elevation_map[i] = f32::NAN;
                    if self.planar_conn[i] < 0 {
                        res.ceiling_cells += 1;
                    }
                }
            }
        }
        for e in &self.cell_entries {
            let vidx = pw * e.ix + e.iy;
            let unsupported = !self.has_ground_support(vidx);
            if !unsupported && self.p.check_terrain_connectivity && self.planar_conn[vidx] != 1 {
                continue;
            }
            if self.p.clear_dy_obs && self.planar_dy_obs[vidx] >= self.p.min_dy_obs_point_num {
                continue;
            }
            let dis_z = if unsupported {
                let h = e.z - (self.vz + self.p.terrain_under_vehicle) as f32;
                if self.p.check_terrain_connectivity && (h as f64) >= self.p.ceiling_filtering_height {
                    continue;
                }
                (self.p.obstacle_height_thre as f32).max(h.min(self.p.vehicle_height as f32))
            } else {
                let center_x = self.vx + ((e.ix as i32 - self.p.planar_voxel_half_width) as f64) * self.p.planar_voxel_size;
                let center_y = self.vy + ((e.iy as i32 - self.p.planar_voxel_half_width) as f64) * self.p.planar_voxel_size;
                let ground_z = self.planar_elev[vidx]
                    + self.planar_grad_x[vidx] * ((e.x as f64 - center_x) as f32)
                    + self.planar_grad_y[vidx] * ((e.y as f64 - center_y) as f32);
                let mut dz = e.z - ground_z;
                if (-0.04..0.0).contains(&dz) {
                    dz = 0.0;
                }
                if self.p.consider_drop {
                    dz = dz.abs();
                }
                dz
            };
            if dis_z >= 0.0
                && (unsupported || (dis_z as f64) < self.p.vehicle_height)
                && self.planar_point_count[vidx] >= self.p.min_block_point_num
            {
                res.terrain_points.extend_from_slice(&[e.x, e.y, e.z, dis_z]);
                res.n_points += 1;
            }
        }
        self.append_no_data_obstacles(&mut res);
        res
    }

    fn append_no_data_obstacles(&mut self, res: &mut TerrainResult) {
        if !self.p.no_data_obstacle || self.no_data_inited != 2 {
            return;
        }
        self.planar_edge.fill(0);
        let pw = self.planar_voxel_width;
        let pwi = pw as i32;
        for i in 0..self.planar_voxel_num {
            if self.planar_point_count[i] < self.p.min_block_point_num {
                self.planar_edge[i] = 1;
            }
        }
        for _ in 0..self.p.no_data_block_skip_num {
            for i in 0..self.planar_voxel_num {
                if self.planar_edge[i] < 1 {
                    continue;
                }
                let ix = (i / pw) as i32;
                let iy = (i % pw) as i32;
                let mut is_edge = false;
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        let (nx, ny) = (ix + dx, iy + dy);
                        if nx >= 0
                            && nx < pwi
                            && ny >= 0
                            && ny < pwi
                            && self.planar_edge[pw * (nx as usize) + (ny as usize)] < self.planar_edge[i]
                        {
                            is_edge = true;
                        }
                    }
                }
                if !is_edge {
                    self.planar_edge[i] += 1;
                }
            }
        }
        let z = self.vz as f32;
        let h = self.p.vehicle_height as f32;
        let d = (self.p.planar_voxel_size * 0.25) as f32;
        for i in 0..self.planar_voxel_num {
            if self.planar_edge[i] <= self.p.no_data_block_skip_num {
                continue;
            }
            let ix = (i / pw) as i32;
            let iy = (i % pw) as i32;
            let cx = (self.p.planar_voxel_size * ((ix - self.p.planar_voxel_half_width) as f64) + self.vx) as f32;
            let cy = (self.p.planar_voxel_size * ((iy - self.p.planar_voxel_half_width) as f64) + self.vy) as f32;
            for (px, py) in [(cx - d, cy - d), (cx + d, cy - d), (cx + d, cy + d), (cx - d, cy + d)] {
                res.terrain_points.extend_from_slice(&[px, py, z, h]);
                res.n_points += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flat_ground_and_obstacle_pillar_height() {
        let mut core = TerrainAnalysisCore::new(TerrainParams {
            min_block_point_num: 3,
            min_rel_z: -2.0,
            max_rel_z: 2.0,
            ..Default::default()
        });
        core.update_vehicle(0.0, 0.0, 0.5, 0.0, 0.0, 0.0);
        let mut pts = Vec::new();
        // Flat floor z=0.0 across [-2, 2]
        for ix in -10..=10 {
            for iy in -10..=10 {
                pts.extend_from_slice(&[ix as f32 * 0.15, iy as f32 * 0.15, 0.0, 0.0]);
            }
        }
        // 4 floor samples + 2 obstacle returns in cell (1.0, 0.0) so cell median stays on ground.
        for dx in [-0.04_f32, -0.02, 0.02, 0.04] {
            pts.extend_from_slice(&[1.0 + dx, 0.0, 0.0, 0.0]);
        }
        pts.extend_from_slice(&[1.0, 0.0, 0.6, 0.0]);
        pts.extend_from_slice(&[1.01, 0.01, 0.62, 0.0]);
        let res = core.process(&pts, 1.0);
        assert!(res.n_points > 50);
        let max_h = res
            .terrain_points
            .chunks_exact(4)
            .map(|c| c[3])
            .fold(0.0_f32, f32::max);
        assert!(max_h > 0.5, "expected obstacle height > 0.5m, got {max_h}");
    }

    // Overhang returns dominating a column must not pull ground up, and radius > 5m must not truncate.
    #[test]
    fn overhang_and_large_radius_coverage() {
        let mut core = TerrainAnalysisCore::new(TerrainParams {
            terrain_voxel_half_width: 7,
            planar_voxel_half_width: 35,
            planar_voxel_size: 0.2,
            min_block_point_num: 3,
            min_rel_z: -1.5,
            max_rel_z: 1.8,
            ..Default::default()
        });
        core.update_vehicle(0.0, 0.0, 0.45, 0.0, 0.0, 0.0);
        let mut pts = Vec::new();
        // Flat floor from x=-1..7, y=-1..1 at z=0.0
        for ix in -5..=46 {
            for iy in -5..=5 {
                pts.extend_from_slice(&[ix as f32 * 0.15, iy as f32 * 0.15, 0.0, 0.0]);
            }
        }
        // Dense doorway lintel at x=1.0, z=1.45 (outnumbering floor hits in the cell).
        for k in 0..12 {
            pts.extend_from_slice(&[1.0 + (k % 3) as f32 * 0.02, (k / 3) as f32 * 0.02, 1.45, 0.0]);
        }
        // Curb obstacle at x=6.2 m (beyond old +-5 m hardcoded window).
        for k in 0..6 {
            pts.extend_from_slice(&[6.2 + (k % 2) as f32 * 0.02, (k / 2) as f32 * 0.02, 0.45, 0.0]);
        }
        let res = core.process(&pts, 1.0);
        let lintel_h = res
            .terrain_points
            .chunks_exact(4)
            .filter(|c| (c[0] - 1.0).abs() < 0.15 && c[1].abs() < 0.15 && c[2] > 1.2)
            .map(|c| c[3])
            .fold(0.0_f32, f32::max);
        assert!(lintel_h > 1.0, "overhang collapsed ground: lintel_h={lintel_h}");
        let far_h = res
            .terrain_points
            .chunks_exact(4)
            .filter(|c| (c[0] - 6.2).abs() < 0.15 && c[1].abs() < 0.15 && c[2] > 0.3)
            .map(|c| c[3])
            .fold(0.0_f32, f32::max);
        assert!(far_h > 0.35, "outer radius > 5.5m was truncated: far_h={far_h}");
    }
}
