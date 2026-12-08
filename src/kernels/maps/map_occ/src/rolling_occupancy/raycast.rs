//! 3D Amanatides-Woo DDA free-ray traversal and persistent worker pool.

use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;

use super::types::CellCoord;
use super::RollingOccupancyGrid;

#[derive(Clone, Copy)]
pub(super) struct RayJob {
    pub(super) hit_x: f64,
    pub(super) hit_y: f64,
    pub(super) hit_z: f64,
    pub(super) start_x: f64,
    pub(super) start_y: f64,
    pub(super) start_z: f64,
    pub(super) endpoint: CellCoord,}

pub(super) struct OccRayBatch {
    pub(super) jobs: Vec<RayJob>,
    pub(super) ep_bits: Vec<u64>,
    pub(super) ep_summary: Vec<u64>,
    pub(super) chunk_size: usize,
    pub(super) n_words: usize,
    pub(super) size_x: i32,
    pub(super) size_y: i32,
    pub(super) size_z: i32,
    pub(super) ring_x: i32,
    pub(super) ring_y: i32,
    pub(super) ring_z: i32,
    pub(super) map_min_x: i64,
    pub(super) map_min_y: i64,
    pub(super) map_min_z: i64,
    pub(super) res: f64,
    pub(super) max_steps: usize,
    pub(super) sensor_x: f64,
    pub(super) sensor_y: f64,
    pub(super) sensor_z: f64,
    pub(super) sc: CellCoord,
    pub(super) sensor_p: usize,}

struct OccRayWorkerOut {
    free_bits: Vec<u64>,
    dirty_words: Vec<u32>,
    ep_hits: Vec<u32>,
}

#[inline(always)]
fn flush_ray_word_worker(
    wi: usize,
    bits: u64,
    ep_summary: &[u64],
    ep_bits: &[u64],
    fb: &mut [u64],
    dirty: &mut Vec<u32>,
    eh: &mut Vec<u32>,
) {
    if (ep_summary[wi >> 6] & (1u64 << (wi & 63))) == 0 {
        let prev = fb[wi];
        if (prev & bits) != bits {
            if prev == 0 {
                dirty.push(wi as u32);
            }
            fb[wi] = prev | bits;
        }
        return;
    }
    let ep_w = ep_bits[wi];
    let free_m = bits & !ep_w;
    if free_m != 0 {
        let prev = fb[wi];
        if (prev & free_m) != free_m {
            if prev == 0 {
                dirty.push(wi as u32);
            }
            fb[wi] = prev | free_m;
        }
    }
    let mut ep_m = bits & ep_w;
    if ep_m != 0 {
        let base = (wi << 6) as u32;
        while ep_m != 0 {
            eh.push(base + ep_m.trailing_zeros());
            ep_m &= ep_m - 1;
        }
    }
}

#[inline(always)]
pub(super) fn flush_ray_word_main(
    wi: usize,
    bits: u64,
    ep_summary: &[u64],
    ep_bits: &[u64],
    fb: &mut [u64],
    ray_total: &mut [u32],
) {
    if (ep_summary[wi >> 6] & (1u64 << (wi & 63))) == 0 {
        let prev = fb[wi];
        if (prev & bits) != bits {
            fb[wi] = prev | bits;
        }
        return;
    }
    let ep_w = ep_bits[wi];
    let free_m = bits & !ep_w;
    if free_m != 0 {
        let prev = fb[wi];
        if (prev & free_m) != free_m {
            fb[wi] = prev | free_m;
        }
    }
    let mut ep_m = bits & ep_w;
    if ep_m != 0 {
        let base = wi << 6;
        while ep_m != 0 {
            ray_total[base + ep_m.trailing_zeros() as usize] += 1;
            ep_m &= ep_m - 1;
        }
    }
}

struct OccRayPoolState {
    gen: u64,
    shutdown: bool,
    active_workers: usize,
    remaining: usize,
    batch: Option<Arc<OccRayBatch>>,
}

struct OccRayPoolShared {
    state: Mutex<OccRayPoolState>,
    cv_work: Condvar,
    cv_done: Condvar,
    outputs: Vec<Mutex<OccRayWorkerOut>>,
}

/// Safe (`#![forbid(unsafe_code)]`) persistent worker pool for large-frame rolling
/// occupancy ray tracing (`Drop`-joined, zero per-frame OS thread spawns or copies).
pub(super) struct OccRayPool {
    pub(super) num_workers: usize,
    shared: Arc<OccRayPoolShared>,
    handles: Vec<JoinHandle<()>>,
}

impl OccRayPool {
    pub(super) fn new(num_workers: usize) -> Self {
        let mut outputs = Vec::with_capacity(num_workers);
        for _ in 0..num_workers {
            outputs.push(Mutex::new(OccRayWorkerOut {
                free_bits: Vec::new(),
                dirty_words: Vec::with_capacity(2048),
                ep_hits: Vec::new(),
            }));
        }
        let shared = Arc::new(OccRayPoolShared {
            state: Mutex::new(OccRayPoolState {
                gen: 0,
                shutdown: false,
                active_workers: 0,
                remaining: 0,
                batch: None,
            }),
            cv_work: Condvar::new(),
            cv_done: Condvar::new(),
            outputs,
        });
        let mut handles = Vec::with_capacity(num_workers);
        for id in 0..num_workers {
            let s = Arc::clone(&shared);
            handles.push(std::thread::spawn(move || {
                let mut seen_gen = 0u64;
                loop {
                    let batch = {
                        let mut st = s.state.lock().unwrap();
                        while st.gen == seen_gen && !st.shutdown {
                            st = s.cv_work.wait(st).unwrap();
                        }
                        if st.shutdown {
                            return;
                        }
                        seen_gen = st.gen;
                        if id < st.active_workers {
                            st.batch.clone()
                        } else {
                            None
                        }
                    };
                    if let Some(b) = batch {
                        let start = (id + 1) * b.chunk_size;
                        let end = (start + b.chunk_size).min(b.jobs.len());
                        {
                            let mut out = s.outputs[id].lock().unwrap();
                            if out.free_bits.len() < b.n_words {
                                out.free_bits.resize(b.n_words, 0);
                            }
                            out.ep_hits.clear();
                            if start < end {
                                let ep_bits = b.ep_bits.as_slice();
                                let ep_summary = b.ep_summary.as_slice();
                                let out_ref = &mut *out;
                                let fb = &mut out_ref.free_bits[..b.n_words];
                                let dirty = &mut out_ref.dirty_words;
                                let eh = &mut out_ref.ep_hits;
                                for job in &b.jobs[start..end] {
                                    let mut cur_wi = usize::MAX;
                                    let mut cur_bits = 0u64;
                                    RollingOccupancyGrid::trace_ray_free(
                                        b.size_x, b.size_y, b.size_z, b.ring_x, b.ring_y, b.ring_z,
                                        b.map_min_x, b.map_min_y, b.map_min_z, b.res, b.max_steps,
                                        b.sensor_x, b.sensor_y, b.sensor_z, b.sc, b.sensor_p,
                                        job.hit_x, job.hit_y, job.hit_z, job.start_x, job.start_y,
                                        job.start_z, job.endpoint,
                                        |physical| {
                                            let wi = physical >> 6;
                                            let bit = 1u64 << (physical & 63);
                                            if wi != cur_wi {
                                                if cur_wi != usize::MAX {
                                                    flush_ray_word_worker(
                                                        cur_wi, cur_bits, ep_summary, ep_bits, fb,
                                                        dirty, eh,
                                                    );
                                                }
                                                cur_wi = wi;
                                                cur_bits = bit;
                                            } else {
                                                cur_bits |= bit;
                                            }
                                        },
                                    );
                                    if cur_wi != usize::MAX {
                                        flush_ray_word_worker(
                                            cur_wi, cur_bits, ep_summary, ep_bits, fb, dirty, eh,
                                        );
                                    }
                                }
                            }
                        }
                        drop(b);
                        let mut st = s.state.lock().unwrap();
                        st.remaining -= 1;
                        if st.remaining == 0 {
                            st.batch = None;
                            s.cv_done.notify_one();
                        }
                    }
                }
            }));
        }
        Self {
            num_workers,
            shared,
            handles,
        }
    }

    pub(super) fn run(
        &self,
        batch: OccRayBatch,
        active_workers: usize,
        main_free: &mut [u64],
        ray_total: &mut [u32],
    ) -> (Vec<RayJob>, Vec<u64>, Vec<u64>) {
        let active = active_workers.min(self.num_workers);
        let arc = Arc::new(batch);
        {
            let mut st = self.shared.state.lock().unwrap();
            st.batch = Some(Arc::clone(&arc));
            st.active_workers = active;
            st.remaining = active;
            st.gen = st.gen.wrapping_add(1);
            self.shared.cv_work.notify_all();
        }
        let end0 = arc.chunk_size.min(arc.jobs.len());
        let ep_bits = arc.ep_bits.as_slice();
        let ep_summary = arc.ep_summary.as_slice();
        for job in &arc.jobs[..end0] {
            let mut cur_wi = usize::MAX;
            let mut cur_bits = 0u64;
            RollingOccupancyGrid::trace_ray_free(
                arc.size_x, arc.size_y, arc.size_z, arc.ring_x, arc.ring_y, arc.ring_z,
                arc.map_min_x, arc.map_min_y, arc.map_min_z, arc.res, arc.max_steps,
                arc.sensor_x, arc.sensor_y, arc.sensor_z, arc.sc, arc.sensor_p,
                job.hit_x, job.hit_y, job.hit_z, job.start_x, job.start_y, job.start_z,
                job.endpoint,
                |physical| {
                    let wi = physical >> 6;
                    let bit = 1u64 << (physical & 63);
                    if wi != cur_wi {
                        if cur_wi != usize::MAX {
                            flush_ray_word_main(
                                cur_wi, cur_bits, ep_summary, ep_bits, main_free, ray_total,
                            );
                        }
                        cur_wi = wi;
                        cur_bits = bit;
                    } else {
                        cur_bits |= bit;
                    }
                },
            );
            if cur_wi != usize::MAX {
                flush_ray_word_main(cur_wi, cur_bits, ep_summary, ep_bits, main_free, ray_total);
            }
        }
        {
            let mut st = self.shared.state.lock().unwrap();
            while st.remaining > 0 {
                st = self.shared.cv_done.wait(st).unwrap();
            }
        }
        for id in 0..active {
            let mut out = self.shared.outputs[id].lock().unwrap();
            let out_ref = &mut *out;
            for &wi_u32 in &out_ref.dirty_words {
                let wi = wi_u32 as usize;
                main_free[wi] |= out_ref.free_bits[wi];
                out_ref.free_bits[wi] = 0;
            }
            out_ref.dirty_words.clear();
            for &p in &out_ref.ep_hits {
                ray_total[p as usize] += 1;
            }
        }
        let owned = Arc::try_unwrap(arc)
            .ok()
            .expect("all rolling occupancy ray workers drop batch Arc before completion");
        (owned.jobs, owned.ep_bits, owned.ep_summary)
    }
}

impl Drop for OccRayPool {
    fn drop(&mut self) {
        {
            let mut st = self.shared.state.lock().unwrap();
            st.shutdown = true;
            self.shared.cv_work.notify_all();
        }
        for h in self.handles.drain(..) {
            let _ = h.join();
        }
    }
}

impl RollingOccupancyGrid {
    #[allow(clippy::too_many_arguments)]
    #[inline]
    pub(super) fn trace_ray_free<F: FnMut(usize)>(
        size_x: i32,
        size_y: i32,
        size_z: i32,
        ring_x: i32,
        ring_y: i32,
        ring_z: i32,
        map_min_x: i64,
        map_min_y: i64,
        map_min_z: i64,
        res: f64,
        max_steps: usize,
        origin_x_m: f64,
        origin_y_m: f64,
        origin_z_m: f64,
        sensor: CellCoord,
        sensor_p: usize,
        end_x_m: f64,
        end_y_m: f64,
        end_z_m: f64,
        start_x: f64,
        start_y: f64,
        start_z: f64,
        endpoint: CellCoord,
        mut callback: F,
    ) {
        if endpoint == sensor {
            return;
        }
        let size_x_u = size_x as usize;
        let size_y_u = size_y as usize;
        let plane = size_x_u * size_y_u;
        let mut px = endpoint.x + ring_x;
        if px >= size_x {
            px -= size_x;
        }
        let mut py = endpoint.y + ring_y;
        if py >= size_y {
            py -= size_y;
        }
        let mut pz = endpoint.z + ring_z;
        if pz >= size_z {
            pz -= size_z;
        }

        // Anchor fractional start offsets to the exact global cell selected by `world_to_cell_fast`
        // so `/ res` and `* (1/res)` never disagree on the starting cell boundary.
        let dx = (origin_x_m - end_x_m) / res;
        let dy = (origin_y_m - end_y_m) / res;
        let dz = (origin_z_m - end_z_m) / res;
        let cell_x = (map_min_x + endpoint.x as i64) as f64;
        let cell_y = (map_min_y + endpoint.y as i64) as f64;
        let cell_z = (map_min_z + endpoint.z as i64) as f64;

        let step_x = if dx > 0.0 { 1 } else if dx < 0.0 { -1 } else { 0 };
        let step_y = if dy > 0.0 { 1 } else if dy < 0.0 { -1 } else { 0 };
        let step_z = if dz > 0.0 { 1 } else if dz < 0.0 { -1 } else { 0 };

        let mut rem_x = (sensor.x - endpoint.x).abs();
        let mut rem_y = (sensor.y - endpoint.y).abs();
        let mut rem_z = (sensor.z - endpoint.z).abs();

        let (t_delta_x, mut t_max_x) = if rem_x > 0 && step_x > 0 {
            let inv = 1.0 / dx;
            (inv, (cell_x + 1.0 - start_x).clamp(0.0, 1.0) * inv)
        } else if rem_x > 0 && step_x < 0 {
            let inv = -1.0 / dx;
            (inv, (start_x - cell_x).clamp(0.0, 1.0) * inv)
        } else {
            (f64::INFINITY, f64::INFINITY)
        };
        let (t_delta_y, mut t_max_y) = if rem_y > 0 && step_y > 0 {
            let inv = 1.0 / dy;
            (inv, (cell_y + 1.0 - start_y).clamp(0.0, 1.0) * inv)
        } else if rem_y > 0 && step_y < 0 {
            let inv = -1.0 / dy;
            (inv, (start_y - cell_y).clamp(0.0, 1.0) * inv)
        } else {
            (f64::INFINITY, f64::INFINITY)
        };
        let (t_delta_z, mut t_max_z) = if rem_z > 0 && step_z > 0 {
            let inv = 1.0 / dz;
            (inv, (cell_z + 1.0 - start_z).clamp(0.0, 1.0) * inv)
        } else if rem_z > 0 && step_z < 0 {
            let inv = -1.0 / dz;
            (inv, (start_z - cell_z).clamp(0.0, 1.0) * inv)
        } else {
            (f64::INFINITY, f64::INFINITY)
        };

        // Fast path when the entire segment from endpoint to sensor stays inside physical [0, size)
        // without crossing a ring boundary: exact f64 DDA with incremental `p` and zero wraps.
        let no_wrap = (if step_x >= 0 { px + rem_x < size_x } else { px >= rem_x })
            && (if step_y >= 0 { py + rem_y < size_y } else { py >= rem_y })
            && (if step_z >= 0 { pz + rem_z < size_z } else { pz >= rem_z });

        if no_wrap {
            let mut p = ((pz as usize) * size_y_u + (py as usize)) * size_x_u + (px as usize);
            let dp_x = step_x as isize;
            let dp_y = (step_y as isize) * (size_x_u as isize);
            let dp_z = (step_z as isize) * (plane as isize);
            let limit = ((rem_x + rem_y + rem_z) as usize).min(max_steps);
            if limit == 0 {
                return;
            }
            // Peel step 0 (endpoint itself is skipped by callback).
            {
                let crossing = t_max_x.min(t_max_y).min(t_max_z);
                let thresh = crossing + 4.0 * f64::EPSILON * crossing.max(1.0);
                if t_max_x <= thresh {
                    p = p.wrapping_add_signed(dp_x);
                    rem_x -= 1;
                    t_max_x = if rem_x == 0 { f64::INFINITY } else { t_max_x + t_delta_x };
                }
                if t_max_y <= thresh {
                    p = p.wrapping_add_signed(dp_y);
                    rem_y -= 1;
                    t_max_y = if rem_y == 0 { f64::INFINITY } else { t_max_y + t_delta_y };
                }
                if t_max_z <= thresh {
                    p = p.wrapping_add_signed(dp_z);
                    rem_z -= 1;
                    t_max_z = if rem_z == 0 { f64::INFINITY } else { t_max_z + t_delta_z };
                }
            }
            for _ in 1..=limit {
                if p == sensor_p {
                    break;
                }
                callback(p);
                let crossing = t_max_x.min(t_max_y).min(t_max_z);
                let thresh = crossing + 4.0 * f64::EPSILON * crossing.max(1.0);
                if t_max_x <= thresh {
                    p = p.wrapping_add_signed(dp_x);
                    rem_x -= 1;
                    t_max_x = if rem_x == 0 { f64::INFINITY } else { t_max_x + t_delta_x };
                }
                if t_max_y <= thresh {
                    p = p.wrapping_add_signed(dp_y);
                    rem_y -= 1;
                    t_max_y = if rem_y == 0 { f64::INFINITY } else { t_max_y + t_delta_y };
                }
                if t_max_z <= thresh {
                    p = p.wrapping_add_signed(dp_z);
                    rem_z -= 1;
                    t_max_z = if rem_z == 0 { f64::INFINITY } else { t_max_z + t_delta_z };
                }
            }
            return;
        }

        let mut p = ((pz as usize) * size_y_u + (py as usize)) * size_x_u + (px as usize);
        let plane_minus_sx = plane - size_x_u;
        let z_wrap = (size_z as usize - 1) * plane;
        let limit = ((rem_x + rem_y + rem_z) as usize).min(max_steps);
        for visited in 0..=limit {
            if p == sensor_p {
                break;
            }
            if visited > 0 {
                callback(p);
            }
            let crossing = t_max_x.min(t_max_y).min(t_max_z);
            let thresh = crossing + 4.0 * f64::EPSILON * crossing.max(1.0);
            if t_max_x <= thresh {
                if step_x > 0 {
                    if px + 1 == size_x {
                        px = 0;
                        p -= size_x_u - 1;
                    } else {
                        px += 1;
                        p += 1;
                    }
                } else if px == 0 {
                    px = size_x - 1;
                    p += size_x_u - 1;
                } else {
                    px -= 1;
                    p -= 1;
                }
                rem_x -= 1;
                t_max_x = if rem_x == 0 {
                    f64::INFINITY
                } else {
                    t_max_x + t_delta_x
                };
            }
            if t_max_y <= thresh {
                if step_y > 0 {
                    if py + 1 == size_y {
                        py = 0;
                        p -= plane_minus_sx;
                    } else {
                        py += 1;
                        p += size_x_u;
                    }
                } else if py == 0 {
                    py = size_y - 1;
                    p += plane_minus_sx;
                } else {
                    py -= 1;
                    p -= size_x_u;
                }
                rem_y -= 1;
                t_max_y = if rem_y == 0 {
                    f64::INFINITY
                } else {
                    t_max_y + t_delta_y
                };
            }
            if t_max_z <= thresh {
                if step_z > 0 {
                    if pz + 1 == size_z {
                        pz = 0;
                        p -= z_wrap;
                    } else {
                        pz += 1;
                        p += plane;
                    }
                } else if pz == 0 {
                    pz = size_z - 1;
                    p += z_wrap;
                } else {
                    pz -= 1;
                    p -= plane;
                }
                rem_z -= 1;
                t_max_z = if rem_z == 0 {
                    f64::INFINITY
                } else {
                    t_max_z + t_delta_z
                };
            }
        }
    }
}
