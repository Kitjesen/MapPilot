//! Incremental 3D map facade (`IkdMap`) delegating directly to the probabilistic
//! `VoxelMap` (`#![forbid(unsafe_code)]`, `std`-only).

#![forbid(unsafe_code)]

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

use crate::deskew::LtSlamPoint;
use crate::voxel_map::{VoxelMap, VoxelMapConfig};

/// Deterministic non-cryptographic 64-bit FxHash mixer for integer keys (`std`-only).
#[derive(Default)]
pub(crate) struct FastKeyHasher {
    state: u64,
}

impl FastKeyHasher {
    const K: u64 = 0x517cc1b727220a95;

    #[inline(always)]
    fn mix_word(&mut self, w: u64) {
        self.state = (self.state.rotate_left(5) ^ w).wrapping_mul(Self::K);
    }
}

impl Hasher for FastKeyHasher {
    #[inline]
    fn write(&mut self, mut bytes: &[u8]) {
        while bytes.len() >= 8 {
            let w = u64::from_ne_bytes(bytes[..8].try_into().unwrap());
            self.mix_word(w);
            bytes = &bytes[8..];
        }
        if bytes.len() >= 4 {
            let w = u32::from_ne_bytes(bytes[..4].try_into().unwrap());
            self.mix_word(w as u64);
            bytes = &bytes[4..];
        }
        for &b in bytes {
            self.mix_word(b as u64);
        }
    }

    #[inline(always)]
    fn write_i32(&mut self, i: i32) {
        self.mix_word(i as u32 as u64);
    }

    #[inline(always)]
    fn write_u32(&mut self, i: u32) {
        self.mix_word(i as u64);
    }

    #[inline(always)]
    fn write_i64(&mut self, i: i64) {
        self.mix_word(i as u64);
    }

    #[inline(always)]
    fn write_u64(&mut self, i: u64) {
        self.mix_word(i);
    }

    #[inline(always)]
    fn write_usize(&mut self, i: usize) {
        self.mix_word(i as u64);
    }

    #[inline(always)]
    fn finish(&self) -> u64 {
        let h = self.state ^ (self.state >> 27);
        h.wrapping_mul(0x94D0_49BB_1331_11EB) ^ (h >> 31)
    }
}

pub(crate) type FastHashMap<K, V> = HashMap<K, V, BuildHasherDefault<FastKeyHasher>>;
pub(crate) type RootKey = [i64; 3];

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIkdMapConfig {
    pub knn: i32,
    pub _pad0: i32,
    pub default_map_resolution: f64,
    pub voxel_half_extent_ratio: f64,
    pub local_map_cube_len: f64,
    pub local_map_detect_range: f64,
    pub local_map_move_threshold: f64,
    pub local_map_move_scale: f64,
    pub max_map_points: usize,
}

impl Default for LtSlamIkdMapConfig {
    fn default() -> Self {
        Self {
            knn: 5,
            _pad0: 0,
            default_map_resolution: 0.5,
            voxel_half_extent_ratio: 0.5,
            local_map_cube_len: 1500.0,
            local_map_detect_range: 200.0,
            local_map_move_threshold: 1.5,
            local_map_move_scale: 0.9,
            max_map_points: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamIkdMapAddResult {
    pub submitted_count: usize,
    pub need_downsample_count: usize,
    pub no_need_downsample_count: usize,
    pub pruned_count: usize,
    pub was_initial_build: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamHybridMapPoint {
    pub position: [f64; 3],
    /// Row-major 3x3 world-frame point covariance.
    pub covariance: [f64; 9],
}

/// Thin incremental 3D map wrapper delegating all storage and plane queries to `VoxelMap`.
pub struct IkdMap {
    config: LtSlamIkdMapConfig,
    initialized: bool,
    voxel_map: VoxelMap,
}

impl IkdMap {
    pub fn new(config: LtSlamIkdMapConfig) -> Option<Self> {
        if !config.default_map_resolution.is_finite()
            || !config.voxel_half_extent_ratio.is_finite()
            || !config.local_map_cube_len.is_finite()
            || !config.local_map_detect_range.is_finite()
            || !config.local_map_move_threshold.is_finite()
            || !config.local_map_move_scale.is_finite()
        {
            return None;
        }
        let mut vm_cfg = VoxelMapConfig::default();
        if config.local_map_cube_len > 0.0 {
            vm_cfg.map_range_m = 0.5 * config.local_map_cube_len;
        }
        if config.max_map_points > 0 {
            vm_cfg.max_map_points = config.max_map_points;
        }
        let voxel_map = VoxelMap::new(vm_cfg).ok()?;
        Some(Self {
            config,
            initialized: false,
            voxel_map,
        })
    }

    pub fn init(&mut self, map_resolution: f64) -> bool {
        if !map_resolution.is_finite() {
            return false;
        }
        self.initialized = true;
        true
    }

    pub fn enable_voxel_map(&mut self, mut cfg: VoxelMapConfig) -> Result<(), &'static str> {
        if !(cfg.map_range_m > 0.0) && self.config.local_map_cube_len > 0.0 {
            cfg.map_range_m = 0.5 * self.config.local_map_cube_len;
        }
        if cfg.max_map_points == 0 && self.config.max_map_points > 0 {
            cfg.max_map_points = self.config.max_map_points;
        }
        self.voxel_map = VoxelMap::new(cfg)?;
        Ok(())
    }

    #[inline]
    pub(crate) fn voxel_map(&self) -> &VoxelMap {
        &self.voxel_map
    }

    #[inline]
    pub fn is_voxel_map_enabled(&self) -> bool {
        true
    }

    pub fn reset(&mut self) {
        self.voxel_map.reset();
    }

    #[inline]
    pub fn valid_num(&self) -> usize {
        self.voxel_map.valid_num()
    }

    #[inline]
    pub fn snapshot_into(&self, out_buf: &mut [LtSlamPoint]) -> usize {
        self.voxel_map.snapshot_into(out_buf)
    }

    #[inline]
    pub fn plane_cache_root_count(&self) -> usize {
        self.voxel_map.root_count()
    }

    /// Inserts world-frame points and their optional row-major 3x3 covariances
    /// (`None` means zero covariance for every point).
    pub fn add(
        &mut self,
        points: &[LtSlamPoint],
        covs_row_major: Option<&[f64]>,
    ) -> Result<LtSlamIkdMapAddResult, &'static str> {
        if points.is_empty() {
            return Ok(LtSlamIkdMapAddResult::default());
        }
        if let Some(covs) = covs_row_major {
            if covs.len() != points.len() * 9 {
                return Err("map covariance count must equal point count");
            }
        }
        if !self.initialized {
            return Ok(LtSlamIkdMapAddResult::default());
        }
        let was_initial = self.voxel_map.root_count() == 0;
        let submitted_count = self.voxel_map.add(points, covs_row_major)?;
        Ok(LtSlamIkdMapAddResult {
            submitted_count,
            need_downsample_count: 0,
            no_need_downsample_count: 0,
            pruned_count: 0,
            was_initial_build: u8::from(was_initial),
            _pad: [0; 7],
        })
    }

    /// Prunes voxel roots outside `map_range_m` of `current_pos`.
    pub fn remove_far(&mut self, current_pos: [f64; 3]) -> usize {
        if !self.initialized {
            return 0;
        }
        self.voxel_map.remove_far(current_pos)
    }
}
