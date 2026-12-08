//! Pure safe Rust voxel dynamic obstacle filter replacing
//! `src/nav/cpp/include/nav_kernel/dynamic_clear_core.hpp`.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

const PACK_BIAS: i64 = 1 << 20;
const PACK_MIN: i32 = -(1 << 20);
const PACK_MAX: i32 = (1 << 20) - 1;

#[derive(Default)]
struct FxHasher(u64);

impl Hasher for FxHasher {
    #[inline(always)]
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0.rotate_left(5) ^ (b as u64)).wrapping_mul(0x517cc1b727220a95);
        }
    }

    #[inline(always)]
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x517cc1b727220a95);
    }

    #[inline(always)]
    fn write_i32(&mut self, v: i32) {
        self.0 = (self.0.rotate_left(5) ^ (v as u32 as u64)).wrapping_mul(0x517cc1b727220a95);
    }

    #[inline(always)]
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }
}

type FastHashMap<K, V> = HashMap<K, V, BuildHasherDefault<FxHasher>>;

#[inline(always)]
fn try_pack_voxel_key(x: i32, y: i32, z: i32) -> Option<u64> {
    if (PACK_MIN..=PACK_MAX).contains(&x)
        && (PACK_MIN..=PACK_MAX).contains(&y)
        && (PACK_MIN..=PACK_MAX).contains(&z)
    {
        let cx = (x as i64 + PACK_BIAS) as u64;
        let cy = (y as i64 + PACK_BIAS) as u64;
        let cz = (z as i64 + PACK_BIAS) as u64;
        Some((cx << 42) | (cy << 21) | cz)
    } else {
        None
    }
}

#[derive(Clone, Copy, Debug)]
pub struct DynamicClearParams {
    pub enabled: bool,
    pub voxel_size: f64,
    pub weak_ttl_s: f64,
    pub static_ttl_s: f64,
    pub static_min_hits: u32,
    pub static_min_frames: u32,
    pub raycast_clearing: bool,
    pub raycast_clear_min_frames: u32,
    pub raycast_max_range: f64,
    pub max_ray_count: usize,
}

impl Default for DynamicClearParams {
    fn default() -> Self {
        Self {
            enabled: true,
            voxel_size: 0.20,
            weak_ttl_s: 0.80,
            static_ttl_s: 3.0,
            static_min_hits: 3,
            static_min_frames: 2,
            raycast_clearing: true,
            raycast_clear_min_frames: 2,
            raycast_max_range: 6.0,
            max_ray_count: 512,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DynamicClearStats {
    pub input_points: usize,
    pub kept_points: usize,
    pub dynamic_points: usize,
    pub ray_cleared_points: usize,
    pub current_points: usize,
    pub evidence_voxels: usize,
    pub free_voxels: usize,
    pub raycast_rays: usize,
    pub raycast_voxels: usize,
}

#[derive(Clone, Debug, Default)]
pub struct DynamicClearResult {
    pub kept_xyzi: Vec<f32>,
    pub dynamic_xyzi: Vec<f32>,
    pub stats: DynamicClearStats,
}

const WINDOW_SX: i32 = 96;
const WINDOW_SY: i32 = 96;
const WINDOW_SZ: i32 = 32;
const WINDOW_STRIDE_Z: usize = (WINDOW_SX as usize) * (WINDOW_SY as usize);
const WINDOW_WORDS: usize = (WINDOW_STRIDE_Z * (WINDOW_SZ as usize)).div_ceil(64);

#[derive(Clone, Copy, Debug)]
struct Evidence {
    last_seen_s: f64,
    last_cleared_s: f64,
    last_hit_frame: u32,
    last_free_frame: u32,
    hits: u32,
    frames: u32,
    free_hits: u32,
    free_frames: u32,
}

impl Default for Evidence {
    fn default() -> Self {
        Self {
            last_seen_s: f64::NEG_INFINITY,
            last_cleared_s: f64::NEG_INFINITY,
            last_hit_frame: 0,
            last_free_frame: 0,
            hits: 0,
            frames: 0,
            free_hits: 0,
            free_frames: 0,
        }
    }
}

pub struct DynamicClearCore {
    p: DynamicClearParams,
    evidence: FastHashMap<u64, Evidence>,
    // Exact fallback for world coordinates outside the 21-bit packed range (+-2^20 voxels).
    overflow: FastHashMap<(i32, i32, i32), Evidence>,
    endpoints: Vec<[f32; 3]>,
    // L1/L2-hot 36 KB local 3D bitsets centered on the frame anchor eliminate ~85-95% of
    // HashMap probes for duplicate-voxel points, ray-hit checks, and current-frame rolling hits.
    hit_bits: Vec<u64>,
    free_bits: Vec<u64>,
    win_origin: [i32; 3],
    win_active: bool,
    frame_id: u32,
}

impl DynamicClearCore {
    pub fn new(params: DynamicClearParams) -> Self {
        Self {
            p: params,
            evidence: FastHashMap::default(),
            overflow: FastHashMap::default(),
            endpoints: Vec::new(),
            hit_bits: vec![0u64; WINDOW_WORDS],
            free_bits: vec![0u64; WINDOW_WORDS],
            win_origin: [0; 3],
            win_active: false,
            frame_id: 0,
        }
    }

    pub fn reset(&mut self) {
        self.evidence.clear();
        self.overflow.clear();
        self.endpoints.clear();
        self.win_active = false;
        self.frame_id = 0;
    }

    #[inline(always)]
    fn fast_floor_i32(x: f64) -> i32 {
        let i = x as i32;
        i - i32::from(x < i as f64)
    }

    #[inline(always)]
    fn voxel_coords(x: f32, y: f32, z: f32, inv: f64) -> (i32, i32, i32) {
        (
            Self::fast_floor_i32((x as f64) * inv),
            Self::fast_floor_i32((y as f64) * inv),
            Self::fast_floor_i32((z as f64) * inv),
        )
    }

    #[inline(always)]
    fn window_bit(win_origin: [i32; 3], vx: i32, vy: i32, vz: i32) -> Option<usize> {
        let lx = vx.wrapping_sub(win_origin[0]);
        let ly = vy.wrapping_sub(win_origin[1]);
        let lz = vz.wrapping_sub(win_origin[2]);
        if (lx as u32) < (WINDOW_SX as u32)
            && (ly as u32) < (WINDOW_SY as u32)
            && (lz as u32) < (WINDOW_SZ as u32)
        {
            Some(
                (lz as usize) * WINDOW_STRIDE_Z
                    + (ly as usize) * (WINDOW_SX as usize)
                    + (lx as usize),
            )
        } else {
            None
        }
    }

    pub fn filter(
        &mut self,
        rolling_xyzi: &[f32],
        current_xyz: &[f32],
        origin: Option<[f64; 3]>,
        stamp_s: f64,
    ) -> DynamicClearResult {
        let mut res = DynamicClearResult::default();
        res.stats.input_points = rolling_xyzi.len() / 4;
        res.stats.current_points = current_xyz.len() / 3;
        if !self.p.enabled || !self.p.voxel_size.is_finite() || !(self.p.voxel_size > 0.0) {
            res.kept_xyzi = rolling_xyzi.to_vec();
            res.stats.kept_points = res.stats.input_points;
            res.stats.evidence_voxels = self.evidence.len() + self.overflow.len();
            return res;
        }

        let inv_voxel = 1.0 / self.p.voxel_size;
        self.frame_id = self.frame_id.wrapping_add(1);
        if self.frame_id == 0 {
            for ev in self.evidence.values_mut() {
                ev.last_hit_frame = 0;
                ev.last_free_frame = 0;
            }
            for ev in self.overflow.values_mut() {
                ev.last_hit_frame = 0;
                ev.last_free_frame = 0;
            }
            self.frame_id = 1;
        }
        let cur_frame = self.frame_id;
        self.ingest_current(current_xyz, origin, stamp_s, cur_frame, inv_voxel, &mut res.stats);

        res.kept_xyzi.reserve(rolling_xyzi.len());
        res.dynamic_xyzi.reserve(rolling_xyzi.len() / 2);
        let win_active = self.win_active;
        let win_origin = self.win_origin;
        let mut prev_v = (i32::MIN, i32::MIN, i32::MIN);
        let mut prev_keep = false;
        let mut prev_ray_cleared = false;
        for chunk in rolling_xyzi.chunks_exact(4) {
            let (x, y, z, intensity) = (chunk[0], chunk[1], chunk[2], chunk[3]);
            let (vx, vy, vz) = Self::voxel_coords(x, y, z, inv_voxel);
            if (vx, vy, vz) == prev_v {
                if prev_keep {
                    res.kept_xyzi.extend_from_slice(&[x, y, z, intensity]);
                } else {
                    res.dynamic_xyzi
                        .extend_from_slice(&[x, y, z, -intensity.abs().max(0.1)]);
                    if prev_ray_cleared {
                        res.stats.ray_cleared_points += 1;
                    }
                }
                continue;
            }
            if win_active {
                if let Some(bit) = Self::window_bit(win_origin, vx, vy, vz) {
                    if (self.hit_bits[bit >> 6] & (1u64 << (bit & 63))) != 0 {
                        prev_v = (vx, vy, vz);
                        prev_keep = true;
                        prev_ray_cleared = false;
                        res.kept_xyzi.extend_from_slice(&[x, y, z, intensity]);
                        continue;
                    }
                }
            }
            let mut ray_cleared = false;
            let ev_opt = match try_pack_voxel_key(vx, vy, vz) {
                Some(key) => self.evidence.get(&key),
                None => self.overflow.get(&(vx, vy, vz)),
            };
            let keep = ev_opt
                .is_some_and(|ev| self.should_keep(ev, stamp_s, cur_frame, &mut ray_cleared));
            prev_v = (vx, vy, vz);
            prev_keep = keep;
            prev_ray_cleared = ray_cleared;
            if keep {
                res.kept_xyzi.extend_from_slice(&[x, y, z, intensity]);
            } else {
                res.dynamic_xyzi
                    .extend_from_slice(&[x, y, z, -intensity.abs().max(0.1)]);
                if ray_cleared {
                    res.stats.ray_cleared_points += 1;
                }
            }
        }

        let max_age = self.p.weak_ttl_s.max(self.p.static_ttl_s);
        let mut free_voxels = 0usize;
        self.evidence.retain(|_, ev| {
            let last = ev.last_seen_s.max(ev.last_cleared_s);
            let keep = stamp_s - last <= max_age;
            if keep && ev.free_hits > 0 {
                free_voxels += 1;
            }
            keep
        });
        if !self.overflow.is_empty() {
            self.overflow.retain(|_, ev| {
                let last = ev.last_seen_s.max(ev.last_cleared_s);
                let keep = stamp_s - last <= max_age;
                if keep && ev.free_hits > 0 {
                    free_voxels += 1;
                }
                keep
            });
        }

        res.stats.kept_points = res.kept_xyzi.len() / 4;
        res.stats.dynamic_points = res.dynamic_xyzi.len() / 4;
        res.stats.evidence_voxels = self.evidence.len() + self.overflow.len();
        res.stats.free_voxels = free_voxels;
        res
    }

    fn ingest_current(
        &mut self,
        current_xyz: &[f32],
        origin: Option<[f64; 3]>,
        stamp_s: f64,
        cur_frame: u32,
        inv_voxel: f64,
        stats: &mut DynamicClearStats,
    ) {
        let n = current_xyz.len() / 3;
        self.endpoints.clear();
        if self.endpoints.capacity() < n {
            self.endpoints.reserve(n - self.endpoints.len());
        }

        let anchor = origin.or_else(|| {
            current_xyz
                .chunks_exact(3)
                .find(|c| c[0].is_finite() && c[1].is_finite() && c[2].is_finite())
                .map(|c| [c[0] as f64, c[1] as f64, c[2] as f64])
        });
        if let Some(a) = anchor {
            let ax = (a[0] * inv_voxel).floor() as i32;
            let ay = (a[1] * inv_voxel).floor() as i32;
            let az = (a[2] * inv_voxel).floor() as i32;
            self.win_origin = [ax - WINDOW_SX / 2, ay - WINDOW_SY / 2, az - WINDOW_SZ / 2];
            self.win_active = true;
            self.hit_bits.fill(0);
        } else {
            self.win_active = false;
        }
        let win_active = self.win_active;
        let win_origin = self.win_origin;

        for chunk in current_xyz.chunks_exact(3) {
            let (x, y, z) = (chunk[0], chunk[1], chunk[2]);
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            let (vx, vy, vz) = Self::voxel_coords(x, y, z, inv_voxel);
            if win_active {
                if let Some(bit) = Self::window_bit(win_origin, vx, vy, vz) {
                    let w = &mut self.hit_bits[bit >> 6];
                    let m = 1u64 << (bit & 63);
                    if (*w & m) != 0 {
                        continue;
                    }
                    *w |= m;
                }
            }
            let ev = match try_pack_voxel_key(vx, vy, vz) {
                Some(key) => self.evidence.entry(key).or_default(),
                None => self.overflow.entry((vx, vy, vz)).or_default(),
            };
            if ev.last_hit_frame == cur_frame {
                continue;
            }
            self.endpoints.push([x, y, z]);
            ev.hits += 1;
            ev.last_hit_frame = cur_frame;
            ev.frames += 1;
            ev.free_hits = 0;
            ev.free_frames = 0;
            ev.last_seen_s = stamp_s;
        }

        let Some(orig) = origin else {
            return;
        };
        if !self.p.raycast_clearing || self.endpoints.is_empty() || self.p.max_ray_count == 0 {
            return;
        }
        if win_active {
            self.free_bits.fill(0);
        }
        let stride = if self.endpoints.len() > self.p.max_ray_count {
            ((self.endpoints.len() as f64) / (self.p.max_ray_count as f64)).ceil() as usize
        } else {
            1
        };
        let step = (self.p.voxel_size * 0.5).max(0.05);
        for ep in self.endpoints.iter().step_by(stride.max(1)) {
            let (dx, dy, dz) = (
                ep[0] as f64 - orig[0],
                ep[1] as f64 - orig[1],
                ep[2] as f64 - orig[2],
            );
            let range = (dx * dx + dy * dy + dz * dz).sqrt();
            if !(range > self.p.voxel_size) || !range.is_finite() {
                continue;
            }
            let max_r = if self.p.raycast_max_range > 0.0 {
                range.min(self.p.raycast_max_range)
            } else {
                range
            };
            let stop = max_r.min(range - self.p.voxel_size).max(0.0);
            let steps = (stop / step).floor() as usize;
            let step_over_range = step / range;
            let mut prev_coords = (i32::MIN, i32::MIN, i32::MIN);
            for i in 1..=steps {
                let t = (i as f64) * step_over_range;
                let (vx, vy, vz) = Self::voxel_coords(
                    (orig[0] + dx * t) as f32,
                    (orig[1] + dy * t) as f32,
                    (orig[2] + dz * t) as f32,
                    inv_voxel,
                );
                if (vx, vy, vz) == prev_coords {
                    continue;
                }
                prev_coords = (vx, vy, vz);
                if win_active {
                    if let Some(bit) = Self::window_bit(win_origin, vx, vy, vz) {
                        let wi = bit >> 6;
                        let m = 1u64 << (bit & 63);
                        if (self.hit_bits[wi] & m) != 0 {
                            break;
                        }
                        if (self.free_bits[wi] & m) != 0 {
                            continue;
                        }
                        self.free_bits[wi] |= m;
                        let ev = match try_pack_voxel_key(vx, vy, vz) {
                            Some(key) => self.evidence.entry(key).or_default(),
                            None => self.overflow.entry((vx, vy, vz)).or_default(),
                        };
                        ev.last_free_frame = cur_frame;
                        ev.free_hits += 1;
                        ev.free_frames += 1;
                        ev.last_cleared_s = stamp_s;
                        stats.raycast_voxels += 1;
                        continue;
                    }
                }
                let ev = match try_pack_voxel_key(vx, vy, vz) {
                    Some(key) => self.evidence.entry(key).or_default(),
                    None => self.overflow.entry((vx, vy, vz)).or_default(),
                };
                if ev.last_hit_frame == cur_frame {
                    break;
                }
                if ev.last_free_frame != cur_frame {
                    ev.last_free_frame = cur_frame;
                    ev.free_hits += 1;
                    ev.free_frames += 1;
                    ev.last_cleared_s = stamp_s;
                    stats.raycast_voxels += 1;
                }
            }
            stats.raycast_rays += 1;
        }
    }

    fn should_keep(&self, ev: &Evidence, stamp_s: f64, cur_frame: u32, ray_cleared: &mut bool) -> bool {
        *ray_cleared = false;
        if ev.last_hit_frame == cur_frame {
            return true;
        }
        if ev.last_cleared_s > ev.last_seen_s && ev.free_frames >= self.p.raycast_clear_min_frames {
            *ray_cleared = true;
            return false;
        }
        let age = stamp_s - ev.last_seen_s;
        if age <= self.p.weak_ttl_s {
            return true;
        }
        let is_static = ev.hits >= self.p.static_min_hits && ev.frames >= self.p.static_min_frames;
        is_static && age <= self.p.static_ttl_s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raycast_clears_transient_dynamic_obstacle() {
        let mut dc = DynamicClearCore::new(DynamicClearParams::default());
        let obstacle = [2.0_f32, 0.0, 0.5, 0.5];
        // Frame 1: obstacle observed at 2m.
        let r1 = dc.filter(&obstacle, &[2.0, 0.0, 0.5], Some([0.0, 0.0, 0.5]), 1.0);
        assert_eq!(r1.stats.kept_points, 1);
        // Frame 2 & 3: obstacle gone, ray passes through 2m to wall at 4m.
        let _ = dc.filter(&obstacle, &[4.0, 0.0, 0.5], Some([0.0, 0.0, 0.5]), 1.1);
        let r3 = dc.filter(&obstacle, &[4.0, 0.0, 0.5], Some([0.0, 0.0, 0.5]), 1.2);
        assert_eq!(r3.stats.kept_points, 0);
        assert_eq!(r3.stats.ray_cleared_points, 1);
    }

    // Large world coordinates outside +-2^20 voxels must not alias via key clamping.
    #[test]
    fn large_world_coords_do_not_alias() {
        let mut dc = DynamicClearCore::new(DynamicClearParams::default());
        let r = dc.filter(&[210_001.0, 0.0, 0.0, 1.0], &[210_000.0, 0.0, 0.0], None, 1.0);
        assert_eq!(r.stats.kept_points, 0);
        assert_eq!(r.stats.dynamic_points, 1);
    }
}
