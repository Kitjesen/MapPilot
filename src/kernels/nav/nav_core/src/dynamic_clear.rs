//! Pure safe Rust voxel dynamic obstacle filter replacing
//! `src/nav/cpp/include/nav_kernel/dynamic_clear_core.hpp`.

use std::collections::{HashMap, HashSet};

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

#[derive(Clone, Copy, Debug, Default)]
struct Evidence {
    hits: u32,
    frames: u32,
    last_hit_frame: u64,
    free_hits: u32,
    free_frames: u32,
    last_free_frame: u64,
    last_seen_s: f64,
    last_cleared_s: f64,
}

pub struct DynamicClearCore {
    p: DynamicClearParams,
    evidence: HashMap<(i32, i32, i32), Evidence>,
    frame_id: u64,
}

impl DynamicClearCore {
    pub fn new(params: DynamicClearParams) -> Self {
        Self {
            p: params,
            evidence: HashMap::new(),
            frame_id: 0,
        }
    }

    pub fn reset(&mut self) {
        self.evidence.clear();
        self.frame_id = 0;
    }

    #[inline]
    fn voxel_key(&self, x: f32, y: f32, z: f32) -> (i32, i32, i32) {
        let inv = 1.0 / self.p.voxel_size;
        (
            ((x as f64) * inv).floor() as i32,
            ((y as f64) * inv).floor() as i32,
            ((z as f64) * inv).floor() as i32,
        )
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
            res.stats.evidence_voxels = self.evidence.len();
            return res;
        }

        self.frame_id += 1;
        let cur_frame = self.frame_id;
        self.ingest_current(current_xyz, origin, stamp_s, cur_frame, &mut res.stats);

        res.kept_xyzi.reserve(rolling_xyzi.len());
        res.dynamic_xyzi.reserve(rolling_xyzi.len() / 2);
        for chunk in rolling_xyzi.chunks_exact(4) {
            let (x, y, z, intensity) = (chunk[0], chunk[1], chunk[2], chunk[3]);
            let key = self.voxel_key(x, y, z);
            let mut ray_cleared = false;
            let keep = self
                .evidence
                .get(&key)
                .map_or(false, |ev| self.should_keep(ev, stamp_s, cur_frame, &mut ray_cleared));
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
        self.evidence.retain(|_, ev| {
            let last = ev.last_seen_s.max(ev.last_cleared_s);
            stamp_s - last <= max_age
        });

        res.stats.kept_points = res.kept_xyzi.len() / 4;
        res.stats.dynamic_points = res.dynamic_xyzi.len() / 4;
        res.stats.evidence_voxels = self.evidence.len();
        res.stats.free_voxels = self.evidence.values().filter(|ev| ev.free_hits > 0).count();
        res
    }

    fn ingest_current(
        &mut self,
        current_xyz: &[f32],
        origin: Option<[f64; 3]>,
        stamp_s: f64,
        cur_frame: u64,
        stats: &mut DynamicClearStats,
    ) {
        let n = current_xyz.len() / 3;
        let mut hit_keys = HashSet::with_capacity(n);
        let mut endpoints = Vec::with_capacity(n);
        for chunk in current_xyz.chunks_exact(3) {
            let (x, y, z) = (chunk[0], chunk[1], chunk[2]);
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            let key = self.voxel_key(x, y, z);
            if !hit_keys.insert(key) {
                continue;
            }
            endpoints.push([x, y, z]);
            let ev = self.evidence.entry(key).or_insert(Evidence {
                last_seen_s: f64::NEG_INFINITY,
                last_cleared_s: f64::NEG_INFINITY,
                ..Default::default()
            });
            ev.hits += 1;
            if ev.last_hit_frame != cur_frame {
                ev.last_hit_frame = cur_frame;
                ev.frames += 1;
                ev.free_hits = 0;
                ev.free_frames = 0;
            }
            ev.last_seen_s = stamp_s;
        }

        let Some(orig) = origin else {
            return;
        };
        if !self.p.raycast_clearing || endpoints.is_empty() || self.p.max_ray_count == 0 {
            return;
        }
        let stride = if endpoints.len() > self.p.max_ray_count {
            ((endpoints.len() as f64) / (self.p.max_ray_count as f64)).ceil() as usize
        } else {
            1
        };
        let mut free_keys = HashSet::with_capacity(self.p.max_ray_count.min(endpoints.len()) * 16);
        let step = (self.p.voxel_size * 0.5).max(0.05);
        for ep in endpoints.iter().step_by(stride.max(1)) {
            let (dx, dy, dz) = (ep[0] as f64 - orig[0], ep[1] as f64 - orig[1], ep[2] as f64 - orig[2]);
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
            for i in 1..=steps {
                let t = ((i as f64) * step) / range;
                let key = self.voxel_key(
                    (orig[0] + dx * t) as f32,
                    (orig[1] + dy * t) as f32,
                    (orig[2] + dz * t) as f32,
                );
                if hit_keys.contains(&key) {
                    break;
                }
                free_keys.insert(key);
            }
            stats.raycast_rays += 1;
        }
        stats.raycast_voxels = free_keys.len();
        for key in free_keys {
            if hit_keys.contains(&key) {
                continue;
            }
            let ev = self.evidence.entry(key).or_insert(Evidence {
                last_seen_s: f64::NEG_INFINITY,
                last_cleared_s: f64::NEG_INFINITY,
                ..Default::default()
            });
            ev.free_hits += 1;
            if ev.last_free_frame != cur_frame {
                ev.last_free_frame = cur_frame;
                ev.free_frames += 1;
            }
            ev.last_cleared_s = stamp_s;
        }
    }

    fn should_keep(&self, ev: &Evidence, stamp_s: f64, cur_frame: u64, ray_cleared: &mut bool) -> bool {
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
}
