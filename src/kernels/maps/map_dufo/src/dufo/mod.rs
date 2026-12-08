#![forbid(unsafe_code)]

//! Pure-Rust DUFOMap dynamic-point cleaning kernel (`prune`).

mod bitblock;
mod pcd_io;
mod pipeline;
mod raycast;
mod types;

#[cfg(test)]
mod tests;

use lingtu_map_io::common::{fast_map_with_capacity, FastHashMap, MapError, MapResult};

use self::bitblock::*;
use self::raycast::*;
use self::types::*;

pub use self::pcd_io::{partition_pcd, read_pcd_xyzi, write_pcd_xyzi};
pub use self::pipeline::{clean_static_map, write_cleaned_map};
pub use self::types::{
    to_coord, to_coord_axis, to_key, to_key_axis, CleanStaticOptions, CleanStaticResult,
    LtMapDufoCleanStats, LtMapDufoConfig, LtMapDufoPointXyzi, LtMapDufoPose, PoseTransform,
    SaveMapOptions, DUFO_DEFAULT_INFLATE_HITS_DIST_M, DUFO_DEFAULT_INFLATE_UNKNOWN,
    DUFO_DEFAULT_MIN_RANGE_M, DUFO_DEPTH_LEVELS, DUFO_HALF_MAX_VALUE, DUFO_MAX_KEY_VALUE,
};

// ============================================================================
// Per-Scan Scratch & DUFOMap Accumulator
// ============================================================================

struct ScanScratch {
    codes: Vec<u64>,
    goal_rays: Vec<([f32; 3], [f32; 3], f32)>,
    hits: FastHashMap<u64, BitBlock>,
    misses: FastHashMap<u64, BitBlock>,
    pool: BlockPool,
}

impl ScanScratch {
    fn new() -> Self {
        Self {
            codes: Vec::new(),
            goal_rays: Vec::new(),
            hits: fast_map_with_capacity(128),
            misses: fast_map_with_capacity(128),
            pool: BlockPool::new(),
        }
    }

    fn integrate_single_scan(
        &mut self,
        cfg: &ValidatedConfig,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
        seen_free: &mut FastHashMap<u64, BitBlock>,
    ) -> MapResult<()> {
        let xform = PoseTransform::from_pose(pose);
        let origin = xform.apply_xyz(sensor_origin[0], sensor_origin[1], sensor_origin[2]);
        if !origin[0].is_finite() || !origin[1].is_finite() || !origin[2].is_finite() {
            return Err(MapError::invalid_arg(
                "transformed sensor origin is non-finite",
            ));
        }
        if scan.is_empty() {
            return Ok(());
        }

        let origin_key = to_key(cfg.resolution_m, origin[0], origin[1], origin[2])?;
        let origin_coord = [
            to_coord_axis(origin_key[0], cfg.resolution_m),
            to_coord_axis(origin_key[1], cfg.resolution_m),
            to_coord_axis(origin_key[2], cfg.resolution_m),
        ];
        let origin_border = [
            origin_coord[0] - origin[0],
            origin_coord[1] - origin[1],
            origin_coord[2] - origin[2],
        ];

        let min_range_sq = cfg.min_range_m * cfg.min_range_m;
        self.codes.clear();
        self.codes.reserve(scan.len());
        for pt in scan {
            let world = xform.apply_xyz(pt.x, pt.y, pt.z);
            if !world[0].is_finite() || !world[1].is_finite() || !world[2].is_finite() {
                return Err(MapError::invalid_arg("transformed scan point is non-finite"));
            }
            let dx = world[0] - origin[0];
            let dy = world[1] - origin[1];
            let dz = world[2] - origin[2];
            if dx * dx + dy * dy + dz * dz >= min_range_sq {
                let kx = to_key_axis(world[0], cfg.resolution_m)?;
                let ky = to_key_axis(world[1], cfg.resolution_m)?;
                let kz = to_key_axis(world[2], cfg.resolution_m)?;
                self.codes.push(pack_voxel_key(kx, ky, kz));
            }
        }
        if self.codes.is_empty() {
            return Ok(());
        }

        self.codes.sort_unstable();
        self.codes.dedup();

        self.goal_rays.clear();
        self.goal_rays.reserve(self.codes.len());
        for &code in &self.codes {
            let (kx, ky, kz) = unpack_voxel_key(code);
            let goal = [
                to_coord_axis(kx, cfg.resolution_m),
                to_coord_axis(ky, cfg.resolution_m),
                to_coord_axis(kz, cfg.resolution_m),
            ];
            let dx = goal[0] - origin[0];
            let dy = goal[1] - origin[1];
            let dz = goal[2] - origin[2];
            let distance = (dx * dx + dy * dy + dz * dz).sqrt();
            if distance > 0.0_f32 && distance.is_finite() {
                let inv_d = 1.0_f32 / distance;
                self.goal_rays
                    .push((goal, [dx * inv_d, dy * inv_d, dz * inv_d], distance));
            }
        }

        self.pool.recycle_map(&mut self.hits);
        self.pool.recycle_map(&mut self.misses);

        let grid_size = cfg.resolution_m as f32;

        // Pass 1: Inflate hits along `[goal - dir * inflate_hits_dist, goal]`.
        for &(goal, dir, distance) in &self.goal_rays {
            if cfg.min_range_m > distance {
                continue;
            }
            let hit_origin = [
                goal[0] - dir[0] * cfg.inflate_hits_dist_m,
                goal[1] - dir[1] * cfg.inflate_hits_dist_m,
                goal[2] - dir[2] * cfg.inflate_hits_dist_m,
            ];
            let hk = [
                to_key_axis_unchecked(hit_origin[0], cfg.resolution_m),
                to_key_axis_unchecked(hit_origin[1], cfg.resolution_m),
                to_key_axis_unchecked(hit_origin[2], cfg.resolution_m),
            ];
            let hborder = [
                to_coord_axis(hk[0], cfg.resolution_m) - hit_origin[0],
                to_coord_axis(hk[1], cfg.resolution_m) - hit_origin[1],
                to_coord_axis(hk[2], cfg.resolution_m) - hit_origin[2],
            ];
            cast_hit_ray(
                &mut self.hits,
                &mut self.pool,
                hit_origin,
                goal,
                hk,
                hborder,
                dir,
                grid_size,
            );
        }

        // Pass 2: Cast free-space rays from sensor origin toward each voxel goal.
        for &(_, dir, distance) in &self.goal_rays {
            cast_miss_ray(
                &mut self.misses,
                &mut self.pool,
                &self.hits,
                dir,
                distance,
                origin_key,
                origin_border,
                grid_size,
                cfg.max_distance,
                cfg.compensate_inflate_unknown,
                cfg.ray_passthrough_hits,
            );
        }

        // Pass 3: Erode free-space grids and accumulate into persistent `seen_free`.
        accumulate_eroded_misses(
            cfg.inflate_unknown,
            &self.misses,
            &self.hits,
            seen_free,
            &mut self.pool,
        );
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
struct ValidatedConfig {
    resolution_m: f64,
    max_distance: f32,
    min_range_m: f32,
    inflate_hits_dist_m: f32,
    inflate_unknown: u32,
    compensate_inflate_unknown: u32,
    ray_passthrough_hits: bool,
    num_threads: usize,
}

impl ValidatedConfig {
    fn from_raw(cfg: &LtMapDufoConfig) -> MapResult<Self> {
        if !cfg.resolution_m.is_finite() || cfg.resolution_m <= 0.0 {
            return Err(MapError::invalid_arg(
                "voxel resolution must be finite and positive",
            ));
        }
        if !cfg.max_range_m.is_finite()
            || (cfg.max_range_m <= 0.0_f32 && cfg.max_range_m != -1.0_f32)
        {
            return Err(MapError::invalid_arg(
                "max_range_m must be positive or -1",
            ));
        }
        if !cfg.min_range_m.is_finite() || cfg.min_range_m < 0.0_f32 {
            return Err(MapError::invalid_arg(
                "min_range_m must be finite and non-negative",
            ));
        }
        if !cfg.inflate_hits_dist_m.is_finite() || cfg.inflate_hits_dist_m < 0.0_f32 {
            return Err(MapError::invalid_arg(
                "inflate_hits_dist_m must be finite and non-negative",
            ));
        }
        let max_distance = if cfg.max_range_m > 0.0_f32 {
            cfg.max_range_m
        } else {
            f32::MAX
        };
        let compensate_inflate_unknown = if cfg.inflate_unknown_compensation != 0 {
            cfg.inflate_unknown
        } else {
            0
        };
        Ok(Self {
            resolution_m: cfg.resolution_m,
            max_distance,
            min_range_m: cfg.min_range_m,
            inflate_hits_dist_m: cfg.inflate_hits_dist_m,
            inflate_unknown: cfg.inflate_unknown,
            compensate_inflate_unknown,
            ray_passthrough_hits: cfg.ray_passthrough_hits != 0,
            num_threads: resolve_thread_count(cfg.num_threads as usize),
        })
    }
}

fn resolve_thread_count(requested: usize) -> usize {
    if requested > 0 {
        return requested.clamp(1, 32);
    }
    let avail = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4);
    avail.clamp(2, 12)
}

pub struct DufoMap {
    cfg: ValidatedConfig,
    seen_free: FastHashMap<u64, BitBlock>,
    scratch: ScanScratch,
}

impl DufoMap {
    pub fn new(config: LtMapDufoConfig) -> MapResult<Self> {
        let cfg = ValidatedConfig::from_raw(&config)?;
        Ok(Self {
            cfg,
            seen_free: fast_map_with_capacity(256),
            scratch: ScanScratch::new(),
        })
    }

    pub fn with_resolution(resolution_m: f64, max_range_m: f32) -> MapResult<Self> {
        let cfg = LtMapDufoConfig {
            resolution_m,
            max_range_m: if max_range_m > 0.0_f32 {
                max_range_m
            } else {
                -1.0_f32
            },
            ..LtMapDufoConfig::default()
        };
        Self::new(cfg)
    }

    pub fn reset(&mut self) {
        self.seen_free.clear();
        self.scratch.pool.recycle_map(&mut self.scratch.hits);
        self.scratch.pool.recycle_map(&mut self.scratch.misses);
    }

    pub fn observe(
        &mut self,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
    ) -> MapResult<()> {
        if self.cfg.num_threads <= 1 || scan.len() < 4096 {
            return self.scratch.integrate_single_scan(
                &self.cfg,
                scan,
                pose,
                sensor_origin,
                &mut self.seen_free,
            );
        }
        self.observe_parallel_single_scan(scan, pose, sensor_origin)
    }

    fn observe_parallel_single_scan(
        &mut self,
        scan: &[LtMapDufoPointXyzi],
        pose: &LtMapDufoPose,
        sensor_origin: [f32; 3],
    ) -> MapResult<()> {
        let cfg = self.cfg;
        let xform = PoseTransform::from_pose(pose);
        let origin = xform.apply_xyz(sensor_origin[0], sensor_origin[1], sensor_origin[2]);
        if !origin[0].is_finite() || !origin[1].is_finite() || !origin[2].is_finite() {
            return Err(MapError::invalid_arg(
                "transformed sensor origin is non-finite",
            ));
        }
        let origin_key = to_key(cfg.resolution_m, origin[0], origin[1], origin[2])?;
        let origin_coord = [
            to_coord_axis(origin_key[0], cfg.resolution_m),
            to_coord_axis(origin_key[1], cfg.resolution_m),
            to_coord_axis(origin_key[2], cfg.resolution_m),
        ];
        let origin_border = [
            origin_coord[0] - origin[0],
            origin_coord[1] - origin[1],
            origin_coord[2] - origin[2],
        ];

        let min_range_sq = cfg.min_range_m * cfg.min_range_m;
        self.scratch.codes.clear();
        self.scratch.codes.reserve(scan.len());
        for pt in scan {
            let world = xform.apply_xyz(pt.x, pt.y, pt.z);
            if !world[0].is_finite() || !world[1].is_finite() || !world[2].is_finite() {
                return Err(MapError::invalid_arg("transformed scan point is non-finite"));
            }
            let dx = world[0] - origin[0];
            let dy = world[1] - origin[1];
            let dz = world[2] - origin[2];
            if dx * dx + dy * dy + dz * dz >= min_range_sq {
                let kx = to_key_axis(world[0], cfg.resolution_m)?;
                let ky = to_key_axis(world[1], cfg.resolution_m)?;
                let kz = to_key_axis(world[2], cfg.resolution_m)?;
                self.scratch.codes.push(pack_voxel_key(kx, ky, kz));
            }
        }
        if self.scratch.codes.is_empty() {
            return Ok(());
        }
        self.scratch.codes.sort_unstable();
        self.scratch.codes.dedup();
        self.scratch.goal_rays.clear();
        self.scratch.goal_rays.reserve(self.scratch.codes.len());
        for &code in &self.scratch.codes {
            let (kx, ky, kz) = unpack_voxel_key(code);
            let goal = [
                to_coord_axis(kx, cfg.resolution_m),
                to_coord_axis(ky, cfg.resolution_m),
                to_coord_axis(kz, cfg.resolution_m),
            ];
            let dx = goal[0] - origin[0];
            let dy = goal[1] - origin[1];
            let dz = goal[2] - origin[2];
            let distance = (dx * dx + dy * dy + dz * dz).sqrt();
            if distance > 0.0_f32 && distance.is_finite() {
                let inv_d = 1.0_f32 / distance;
                self.scratch
                    .goal_rays
                    .push((goal, [dx * inv_d, dy * inv_d, dz * inv_d], distance));
            }
        }

        let goal_rays = &self.scratch.goal_rays;
        if goal_rays.is_empty() {
            return Ok(());
        }
        let threads = cfg.num_threads.min(goal_rays.len().div_ceil(1024)).max(1);
        let chunk_size = goal_rays.len().div_ceil(threads);
        let grid_size = cfg.resolution_m as f32;

        // Parallel Pass 1: build hit grids per chunk, then merge.
        let mut hits = fast_map_with_capacity::<u64, BitBlock>(128);
        let partial_hits: Vec<FastHashMap<u64, BitBlock>> = std::thread::scope(|scope| {
            let handles: Vec<_> = goal_rays
                .chunks(chunk_size)
                .map(|chunk| {
                    scope.spawn(move || {
                        let mut local_hits = fast_map_with_capacity::<u64, BitBlock>(64);
                        let mut local_pool = BlockPool::new();
                        for &(goal, dir, distance) in chunk {
                            if cfg.min_range_m > distance {
                                continue;
                            }
                            let hit_origin = [
                                goal[0] - dir[0] * cfg.inflate_hits_dist_m,
                                goal[1] - dir[1] * cfg.inflate_hits_dist_m,
                                goal[2] - dir[2] * cfg.inflate_hits_dist_m,
                            ];
                            let hk = [
                                to_key_axis_unchecked(hit_origin[0], cfg.resolution_m),
                                to_key_axis_unchecked(hit_origin[1], cfg.resolution_m),
                                to_key_axis_unchecked(hit_origin[2], cfg.resolution_m),
                            ];
                            let hborder = [
                                to_coord_axis(hk[0], cfg.resolution_m) - hit_origin[0],
                                to_coord_axis(hk[1], cfg.resolution_m) - hit_origin[1],
                                to_coord_axis(hk[2], cfg.resolution_m) - hit_origin[2],
                            ];
                            cast_hit_ray(
                                &mut local_hits,
                                &mut local_pool,
                                hit_origin,
                                goal,
                                hk,
                                hborder,
                                dir,
                                grid_size,
                            );
                        }
                        local_hits
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        for part in partial_hits {
            merge_block_maps(&mut hits, part);
        }

        // Parallel Pass 2: cast miss rays against immutable `hits`.
        let hits_ref = &hits;
        let mut misses = fast_map_with_capacity::<u64, BitBlock>(128);
        let partial_misses: Vec<FastHashMap<u64, BitBlock>> = std::thread::scope(|scope| {
            let handles: Vec<_> = goal_rays
                .chunks(chunk_size)
                .map(|chunk| {
                    scope.spawn(move || {
                        let mut local_misses = fast_map_with_capacity::<u64, BitBlock>(64);
                        let mut local_pool = BlockPool::new();
                        for &(_, dir, distance) in chunk {
                            cast_miss_ray(
                                &mut local_misses,
                                &mut local_pool,
                                hits_ref,
                                dir,
                                distance,
                                origin_key,
                                origin_border,
                                grid_size,
                                cfg.max_distance,
                                cfg.compensate_inflate_unknown,
                                cfg.ray_passthrough_hits,
                            );
                        }
                        local_misses
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        for part in partial_misses {
            merge_block_maps(&mut misses, part);
        }

        accumulate_eroded_misses(
            cfg.inflate_unknown,
            &misses,
            &hits,
            &mut self.seen_free,
            &mut self.scratch.pool,
        );
        Ok(())
    }

    #[inline]
    pub fn seen_free(&self, x: f32, y: f32, z: f32) -> bool {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return false;
        }
        let Ok(kx) = to_key_axis(x, self.cfg.resolution_m) else {
            return false;
        };
        let Ok(ky) = to_key_axis(y, self.cfg.resolution_m) else {
            return false;
        };
        let Ok(kz) = to_key_axis(z, self.cfg.resolution_m) else {
            return false;
        };
        let bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
        self.seen_free
            .get(&bkey)
            .is_some_and(|blk| blk.test(kx, ky, kz))
    }

    pub fn fill_remove_mask(
        &self,
        source: &[LtMapDufoPointXyzi],
        mask_out: &mut [u8],
    ) -> MapResult<()> {
        if source.len() != mask_out.len() {
            return Err(MapError::invalid_arg(
                "remove_mask buffer length must match source point count",
            ));
        }
        fill_remove_mask_from_grid(
            &self.seen_free,
            self.cfg.resolution_m,
            self.cfg.num_threads,
            source,
            mask_out,
        );
        Ok(())
    }

    pub fn remove_mask(&self, source: &[LtMapDufoPointXyzi]) -> Vec<u8> {
        let mut mask = vec![0u8; source.len()];
        fill_remove_mask_from_grid(
            &self.seen_free,
            self.cfg.resolution_m,
            self.cfg.num_threads,
            source,
            &mut mask,
        );
        mask
    }
}

fn fill_remove_mask_slice(
    seen_free: &FastHashMap<u64, BitBlock>,
    resolution_m: f64,
    source: &[LtMapDufoPointXyzi],
    mask_out: &mut [u8],
) {
    let mut cached_bkey = u64::MAX;
    let mut cached_blk: Option<&BitBlock> = None;

    for (pt, out) in source.iter().zip(mask_out.iter_mut()) {
        if !pt.x.is_finite() || !pt.y.is_finite() || !pt.z.is_finite() {
            *out = 0;
            continue;
        }
        let Ok(kx) = to_key_axis(pt.x, resolution_m) else {
            *out = 0;
            continue;
        };
        let Ok(ky) = to_key_axis(pt.y, resolution_m) else {
            *out = 0;
            continue;
        };
        let Ok(kz) = to_key_axis(pt.z, resolution_m) else {
            *out = 0;
            continue;
        };
        let bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
        if bkey != cached_bkey {
            cached_bkey = bkey;
            cached_blk = seen_free.get(&bkey);
        }
        *out = match cached_blk {
            Some(blk) if blk.test(kx, ky, kz) => 1,
            _ => 0,
        };
    }
}

fn fill_remove_mask_from_grid(
    seen_free: &FastHashMap<u64, BitBlock>,
    resolution_m: f64,
    num_threads: usize,
    source: &[LtMapDufoPointXyzi],
    mask_out: &mut [u8],
) {
    if source.is_empty() {
        return;
    }
    if seen_free.is_empty() {
        mask_out.fill(0);
        return;
    }
    if num_threads <= 1 || source.len() < 16_384 {
        fill_remove_mask_slice(seen_free, resolution_m, source, mask_out);
        return;
    }
    let threads = num_threads.min(source.len().div_ceil(16_384)).max(1);
    let chunk_size = source.len().div_ceil(threads);
    std::thread::scope(|scope| {
        for (src_chunk, dst_chunk) in source
            .chunks(chunk_size)
            .zip(mask_out.chunks_mut(chunk_size))
        {
            scope.spawn(move || {
                fill_remove_mask_slice(seen_free, resolution_m, src_chunk, dst_chunk);
            });
        }
    });
}
