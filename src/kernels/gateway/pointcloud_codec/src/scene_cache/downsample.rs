use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;

use super::hash_tables::FlatKeySet;
use super::{fib_hash_u128, VOXEL_KEY_BIAS};

pub(super) fn voxel_downsample_u128_f32_into(pts: &[[f32; 3]], v_f32: f32, max_keep: usize, out: &mut Vec<usize>) -> bool {
    out.clear();
    let cap = (pts.len().saturating_mul(2)).next_power_of_two().max(64);
    let shift = 64 - cap.trailing_zeros();
    let mask = cap - 1;
    let mut table = vec![u128::MAX; cap];

    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / v_f32) as i32 as u32 as u128;
        let ky = (pt[1] / v_f32) as i32 as u32 as u128;
        let kz = (pt[2] / v_f32) as i32 as u32 as u128;
        let key = (kx << 64) | (ky << 32) | kz;
        let mut slot = fib_hash_u128(key, shift) & mask;
        loop {
            let cur = table[slot];
            if cur == u128::MAX {
                if out.len() >= max_keep {
                    return false;
                }
                table[slot] = key;
                out.push(i);
                break;
            }
            if cur == key {
                break;
            }
            slot = (slot + 1) & mask;
        }
    }
    true
}

pub(super) const BITSET_VOXEL_LIMIT: u64 = 8_388_608; // 1 MiB dense 3D bitset cap
pub(super) const XY_BITMAP_LIMIT: u64 = 262_144; // 32 KiB L1-hot dense 2D XY bitmap cap
pub(super) const VOX_BITMAP_LIMIT: u64 = 2_097_152; // 256 KiB L2-hot dense 3D frame bitmap cap

pub(super) struct ReusableBitset {
    pub(super) words: Vec<u64>,
}

impl ReusableBitset {
    pub(super) fn new() -> Self {
        Self { words: Vec::new() }
    }

    #[inline]
    pub(super) fn clear_for_bits(&mut self, num_bits: usize) {
        let need = num_bits.div_ceil(64);
        if self.words.len() < need {
            self.words.resize(need, 0);
        }
        self.words[..need].fill(0);
    }

    #[inline(always)]
    pub(super) fn test_and_set(&mut self, bit: usize) -> bool {
        let wi = bit >> 6;
        let m = 1u64 << (bit & 63);
        let w = self.words[wi];
        if (w & m) != 0 {
            false
        } else {
            self.words[wi] = w | m;
            true
        }
    }

    #[inline(always)]
    pub(super) fn test(&self, bit: usize) -> bool {
        (self.words[bit >> 6] & (1u64 << (bit & 63))) != 0
    }

    #[inline(always)]
    pub(super) fn set(&mut self, bit: usize) {
        self.words[bit >> 6] |= 1u64 << (bit & 63);
    }
}

pub(super) fn scan_bounds_f32(pts: &[[f32; 3]]) -> Option<[f32; 6]> {
    let mut min_x = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    let mut min_z = f32::INFINITY;
    let mut max_z = f32::NEG_INFINITY;
    for pt in pts {
        let x = pt[0];
        let y = pt[1];
        let z = pt[2];
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return None;
        }
        if x < min_x { min_x = x; }
        if x > max_x { max_x = x; }
        if y < min_y { min_y = y; }
        if y > max_y { max_y = y; }
        if z < min_z { min_z = z; }
        if z > max_z { max_z = z; }
    }
    if min_x.is_finite()
        && max_x.is_finite()
        && min_y.is_finite()
        && max_y.is_finite()
        && min_z.is_finite()
        && max_z.is_finite()
    {
        Some([min_x, max_x, min_y, max_y, min_z, max_z])
    } else {
        None
    }
}

pub(super) fn voxel_downsample_capped_f32_with_bounds(
    pts: &[[f32; 3]],
    voxel: f64,
    max_keep: usize,
    bounds: Option<[f32; 6]>,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out: &mut Vec<usize>,
) -> bool {
    out.clear();
    if pts.is_empty() {
        return true;
    }
    let v_f32 = voxel as f32;
    const MIN_C: i32 = -(VOXEL_KEY_BIAS as i32);
    const MAX_C: i32 = (VOXEL_KEY_BIAS as i32) - 1;

    if v_f32 > 0.0 && v_f32.is_finite() {
        if let Some([min_x, max_x, min_y, max_y, min_z, max_z]) = bounds {
            let kx_lo = (min_x / v_f32) as i64;
            let kx_hi = (max_x / v_f32) as i64;
            let ky_lo = (min_y / v_f32) as i64;
            let ky_hi = (max_y / v_f32) as i64;
            let kz_lo = (min_z / v_f32) as i64;
            let kz_hi = (max_z / v_f32) as i64;
            if kx_lo >= MIN_C as i64
                && kx_hi <= MAX_C as i64
                && ky_lo >= MIN_C as i64
                && ky_hi <= MAX_C as i64
                && kz_lo >= MIN_C as i64
                && kz_hi <= MAX_C as i64
            {
                let dx = (kx_hi - kx_lo + 1) as u64;
                let dy = (ky_hi - ky_lo + 1) as u64;
                let dz = (kz_hi - kz_lo + 1) as u64;
                let total = dx.saturating_mul(dy).saturating_mul(dz);
                if total > 0 && total <= BITSET_VOXEL_LIMIT {
                    bits.clear_for_bits(total as usize);
                    out.reserve(pts.len().min(max_keep).saturating_sub(out.capacity()));
                    let ox = kx_lo as i32;
                    let oy = ky_lo as i32;
                    let oz = kz_lo as i32;
                    let dx_u = dx as usize;
                    let dz_u = dz as usize;
                    // 64-point tiled bit-index calculation decouples SIMD float quantization from
                    // bitset probes, maximizing out-of-order L3 memory-level parallelism; Z-minor
                    // packing keeps vertical walls/pillars in a single cache line.
                    const TILE: usize = 64;
                    let mut bit_buf = [0usize; TILE];
                    let mut base = 0usize;
                    while base < pts.len() {
                        let end = (base + TILE).min(pts.len());
                        let n = end - base;
                        for (dst, pt) in bit_buf[..n].iter_mut().zip(&pts[base..end]) {
                            let lx = ((pt[0] / v_f32) as i32 - ox) as usize;
                            let ly = ((pt[1] / v_f32) as i32 - oy) as usize;
                            let lz = ((pt[2] / v_f32) as i32 - oz) as usize;
                            *dst = (ly * dx_u + lx) * dz_u + lz;
                        }
                        for (k, &bit) in bit_buf[..n].iter().enumerate() {
                            if bits.test_and_set(bit) {
                                if out.len() >= max_keep {
                                    return false;
                                }
                                out.push(base + k);
                            }
                        }
                        base = end;
                    }
                    return true;
                }
            }
        }
    }

    set.reset_for_len(pts.len());
    out.reserve(pts.len().min(max_keep).saturating_sub(out.capacity()));
    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / v_f32) as i32;
        let ky = (pt[1] / v_f32) as i32;
        let kz = (pt[2] / v_f32) as i32;
        if !(MIN_C..=MAX_C).contains(&kx)
            || !(MIN_C..=MAX_C).contains(&ky)
            || !(MIN_C..=MAX_C).contains(&kz)
        {
            return voxel_downsample_u128_f32_into(pts, v_f32, max_keep, out);
        }
        let key = ((kx as i64 + VOXEL_KEY_BIAS) << 42)
            | ((ky as i64 + VOXEL_KEY_BIAS) << 21)
            | (kz as i64 + VOXEL_KEY_BIAS);
        if set.insert_no_grow(key) {
            if out.len() >= max_keep {
                return false;
            }
            out.push(i);
        }
    }
    true
}

pub(super) fn voxel_downsample_capped_f32(
    pts: &[[f32; 3]],
    voxel: f64,
    max_keep: usize,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out: &mut Vec<usize>,
) -> bool {
    let bounds = if pts.is_empty() {
        None
    } else {
        scan_bounds_f32(pts)
    };
    voxel_downsample_capped_f32_with_bounds(pts, voxel, max_keep, bounds, set, bits, out)
}

pub(super) fn voxel_downsample_u128_f64(pts: &[[f64; 3]], voxel: f64) -> Vec<usize> {
    let cap = (pts.len().saturating_mul(2)).next_power_of_two().max(64);
    let shift = 64 - cap.trailing_zeros();
    let mask = cap - 1;
    let mut table = vec![u128::MAX; cap];
    let mut indices = Vec::with_capacity(pts.len().min(cap));

    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / voxel) as i32 as u32 as u128;
        let ky = (pt[1] / voxel) as i32 as u32 as u128;
        let kz = (pt[2] / voxel) as i32 as u32 as u128;
        let key = (kx << 64) | (ky << 32) | kz;
        let mut slot = fib_hash_u128(key, shift) & mask;
        loop {
            let cur = table[slot];
            if cur == u128::MAX {
                table[slot] = key;
                indices.push(i);
                break;
            }
            if cur == key {
                break;
            }
            slot = (slot + 1) & mask;
        }
    }
    indices
}

pub(super) fn voxel_downsample_with_set_f64(
    pts: &[[f64; 3]],
    voxel: f64,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
) -> Vec<usize> {
    if pts.is_empty() {
        return Vec::new();
    }
    const MIN_C: i32 = -(VOXEL_KEY_BIAS as i32);
    const MAX_C: i32 = (VOXEL_KEY_BIAS as i32) - 1;

    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut all_finite = voxel > 0.0 && voxel.is_finite();
    if all_finite {
        for pt in pts {
            let x = pt[0];
            let y = pt[1];
            let z = pt[2];
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                all_finite = false;
                break;
            }
            if x < min_x { min_x = x; }
            if x > max_x { max_x = x; }
            if y < min_y { min_y = y; }
            if y > max_y { max_y = y; }
            if z < min_z { min_z = z; }
            if z > max_z { max_z = z; }
        }
    }
    let bounds_ok = all_finite
        && min_x.is_finite()
        && max_x.is_finite()
        && min_y.is_finite()
        && max_y.is_finite()
        && min_z.is_finite()
        && max_z.is_finite();
    if bounds_ok {
        let kx_lo = (min_x / voxel) as i64;
        let kx_hi = (max_x / voxel) as i64;
        let ky_lo = (min_y / voxel) as i64;
        let ky_hi = (max_y / voxel) as i64;
        let kz_lo = (min_z / voxel) as i64;
        let kz_hi = (max_z / voxel) as i64;
        if kx_lo >= MIN_C as i64
            && kx_hi <= MAX_C as i64
            && ky_lo >= MIN_C as i64
            && ky_hi <= MAX_C as i64
            && kz_lo >= MIN_C as i64
            && kz_hi <= MAX_C as i64
        {
            let dx = (kx_hi - kx_lo + 1) as u64;
            let dy = (ky_hi - ky_lo + 1) as u64;
            let dz = (kz_hi - kz_lo + 1) as u64;
            let total = dx.saturating_mul(dy).saturating_mul(dz);
            if total > 0 && total <= BITSET_VOXEL_LIMIT {
                bits.clear_for_bits(total as usize);
                let mut indices = Vec::with_capacity(pts.len());
                let ox = kx_lo as i32;
                let oy = ky_lo as i32;
                let oz = kz_lo as i32;
                let dx_u = dx as usize;
                let dz_u = dz as usize;
                const TILE: usize = 64;
                let mut bit_buf = [0usize; TILE];
                let mut base = 0usize;
                while base < pts.len() {
                    let end = (base + TILE).min(pts.len());
                    let n = end - base;
                    for (dst, pt) in bit_buf[..n].iter_mut().zip(&pts[base..end]) {
                        let lx = ((pt[0] / voxel) as i32 - ox) as usize;
                        let ly = ((pt[1] / voxel) as i32 - oy) as usize;
                        let lz = ((pt[2] / voxel) as i32 - oz) as usize;
                        *dst = (ly * dx_u + lx) * dz_u + lz;
                    }
                    for (k, &bit) in bit_buf[..n].iter().enumerate() {
                        if bits.test_and_set(bit) {
                            indices.push(base + k);
                        }
                    }
                    base = end;
                }
                return indices;
            }
        }
    }

    set.reset_for_len(pts.len());
    let mut indices = Vec::with_capacity(pts.len());
    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / voxel) as i32;
        let ky = (pt[1] / voxel) as i32;
        let kz = (pt[2] / voxel) as i32;
        if !(MIN_C..=MAX_C).contains(&kx)
            || !(MIN_C..=MAX_C).contains(&ky)
            || !(MIN_C..=MAX_C).contains(&kz)
        {
            return voxel_downsample_u128_f64(pts, voxel);
        }
        let key = ((kx as i64 + VOXEL_KEY_BIAS) << 42)
            | ((ky as i64 + VOXEL_KEY_BIAS) << 21)
            | (kz as i64 + VOXEL_KEY_BIAS);
        if set.insert_no_grow(key) {
            indices.push(i);
        }
    }
    indices
}

std::thread_local! {
    static TLS_DOWNSAMPLE_SCRATCH: std::cell::RefCell<(FlatKeySet, ReusableBitset)> =
        std::cell::RefCell::new((FlatKeySet::new(), ReusableBitset::new()));
}

pub fn voxel_downsample_f32(pts: &[[f32; 3]], voxel: f64) -> Vec<usize> {
    if pts.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(pts.len());
    TLS_DOWNSAMPLE_SCRATCH.with(|cell| {
        if let Ok(mut guard) = cell.try_borrow_mut() {
            let (set, bits) = &mut *guard;
            voxel_downsample_capped_f32(pts, voxel, usize::MAX, set, bits, &mut out);
        } else {
            let mut tmp_set = FlatKeySet::new();
            let mut tmp_bits = ReusableBitset::new();
            voxel_downsample_capped_f32(pts, voxel, usize::MAX, &mut tmp_set, &mut tmp_bits, &mut out);
        }
    });
    out
}

pub fn voxel_downsample_f64(pts: &[[f64; 3]], voxel: f64) -> Vec<usize> {
    if pts.is_empty() {
        return Vec::new();
    }
    TLS_DOWNSAMPLE_SCRATCH.with(|cell| {
        if let Ok(mut guard) = cell.try_borrow_mut() {
            let (set, bits) = &mut *guard;
            voxel_downsample_with_set_f64(pts, voxel, set, bits)
        } else {
            let mut tmp_set = FlatKeySet::new();
            let mut tmp_bits = ReusableBitset::new();
            voxel_downsample_with_set_f64(pts, voxel, &mut tmp_set, &mut tmp_bits)
        }
    })
}

#[cfg(test)]
pub(super) fn limit_indices_into(
    pts: &[[f32; 3]],
    voxel_size: f64,
    max_points: usize,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out_idx: &mut Vec<usize>,
) {
    limit_indices_with_pool(pts, voxel_size, max_points, set, bits, out_idx, None);
}

pub(super) struct SpecBatch {
    pub(super) pts: Vec<[f32; 3]>,
    pub(super) bounds: Option<[f32; 6]>,
    pub(super) voxels: [f64; 4],
    pub(super) base_attempt: usize,
    pub(super) n_attempts: usize,
    pub(super) max_points: usize,
    pub(super) best_pass: AtomicUsize,
}

pub(super) struct SpecWorkerOut {
    pub(super) passed: bool,
    pub(super) attempt: usize,
    pub(super) out: Vec<usize>,
}

pub(super) struct SpecPoolState {
    pub(super) gen: u64,
    pub(super) shutdown: bool,
    pub(super) active_workers: usize,
    pub(super) remaining: usize,
    pub(super) batch: Option<Arc<SpecBatch>>,
}

pub(super) struct SpecPoolShared {
    pub(super) state: Mutex<SpecPoolState>,
    pub(super) cv_work: Condvar,
    pub(super) cv_done: Condvar,
    pub(super) outputs: Vec<Mutex<SpecWorkerOut>>,
}

/// Persistent `Drop`-joined worker pool evaluating speculative `limit_indices_into`
/// voxel-scale attempts in parallel and returning the lowest passing attempt (bit-exact).
pub(super) struct SpecDownsamplePool {
    pub(super) num_workers: usize,
    pub(super) shared: Arc<SpecPoolShared>,
    pub(super) handles: Vec<JoinHandle<()>>,
}

impl SpecDownsamplePool {
    pub(super) fn new(num_workers: usize) -> Self {
        let mut outputs = Vec::with_capacity(num_workers);
        for _ in 0..num_workers {
            outputs.push(Mutex::new(SpecWorkerOut {
                passed: false,
                attempt: usize::MAX,
                out: Vec::new(),
            }));
        }
        let shared = Arc::new(SpecPoolShared {
            state: Mutex::new(SpecPoolState {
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
                let mut local_set = FlatKeySet::new();
                let mut local_bits = ReusableBitset::new();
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
                        let slot = id + 1;
                        let attempt = b.base_attempt + slot;
                        let mut out = s.outputs[id].lock().unwrap();
                        out.passed = false;
                        out.attempt = attempt;
                        if slot < b.n_attempts
                            && attempt < b.best_pass.load(Ordering::Relaxed)
                        {
                            let cap = if attempt < 6 { b.max_points } else { usize::MAX };
                            let ok = voxel_downsample_capped_f32_with_bounds_cancel(
                                &b.pts,
                                b.voxels[slot],
                                cap,
                                b.bounds,
                                &mut local_set,
                                &mut local_bits,
                                &mut out.out,
                                Some((&b.best_pass, attempt)),
                            );
                            if ok && (attempt == 6 || out.out.len() <= b.max_points) {
                                out.passed = true;
                                b.best_pass.fetch_min(attempt, Ordering::Release);
                            }
                        }
                        drop(out);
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

    #[allow(clippy::too_many_arguments)]
    pub(super) fn run_wave(
        &self,
        pts_vec: Vec<[f32; 3]>,
        bounds: Option<[f32; 6]>,
        voxels: [f64; 4],
        base_attempt: usize,
        n_attempts: usize,
        max_points: usize,
        set: &mut FlatKeySet,
        bits: &mut ReusableBitset,
        out_idx: &mut Vec<usize>,
    ) -> (bool, Vec<[f32; 3]>) {
        let active = (n_attempts.saturating_sub(1)).min(self.num_workers);
        let batch = Arc::new(SpecBatch {
            pts: pts_vec,
            bounds,
            voxels,
            base_attempt,
            n_attempts,
            max_points,
            best_pass: AtomicUsize::new(usize::MAX),
        });
        {
            let mut st = self.shared.state.lock().unwrap();
            st.batch = Some(Arc::clone(&batch));
            st.active_workers = active;
            st.remaining = active;
            st.gen = st.gen.wrapping_add(1);
            self.shared.cv_work.notify_all();
        }
        let cap0 = if base_attempt < 6 {
            max_points
        } else {
            usize::MAX
        };
        let ok0 = voxel_downsample_capped_f32_with_bounds_cancel(
            &batch.pts,
            voxels[0],
            cap0,
            bounds,
            set,
            bits,
            out_idx,
            None,
        ) && (base_attempt == 6 || out_idx.len() <= max_points);
        if ok0 {
            batch.best_pass.fetch_min(base_attempt, Ordering::Release);
        }
        {
            let mut st = self.shared.state.lock().unwrap();
            while st.remaining > 0 {
                st = self.shared.cv_done.wait(st).unwrap();
            }
        }
        let mut passed = ok0;
        if !passed {
            for id in 0..active {
                let mut wout = self.shared.outputs[id].lock().unwrap();
                if wout.passed {
                    std::mem::swap(out_idx, &mut wout.out);
                    passed = true;
                    break;
                }
            }
        }
        let owned = Arc::try_unwrap(batch)
            .ok()
            .expect("all spec downsample workers drop batch Arc before completion");
        (passed, owned.pts)
    }
}

impl Drop for SpecDownsamplePool {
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

#[allow(clippy::too_many_arguments)]
pub(super) fn voxel_downsample_capped_f32_with_bounds_cancel(
    pts: &[[f32; 3]],
    voxel: f64,
    max_keep: usize,
    bounds: Option<[f32; 6]>,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out: &mut Vec<usize>,
    cancel: Option<(&AtomicUsize, usize)>,
) -> bool {
    let Some((best_pass, my_attempt)) = cancel else {
        return voxel_downsample_capped_f32_with_bounds(pts, voxel, max_keep, bounds, set, bits, out);
    };
    out.clear();
    if pts.is_empty() {
        return true;
    }
    let v_f32 = voxel as f32;
    const MIN_C: i32 = -(VOXEL_KEY_BIAS as i32);
    const MAX_C: i32 = (VOXEL_KEY_BIAS as i32) - 1;
    if v_f32 > 0.0 && v_f32.is_finite() {
        if let Some([min_x, max_x, min_y, max_y, min_z, max_z]) = bounds {
            let kx_lo = (min_x / v_f32) as i64;
            let kx_hi = (max_x / v_f32) as i64;
            let ky_lo = (min_y / v_f32) as i64;
            let ky_hi = (max_y / v_f32) as i64;
            let kz_lo = (min_z / v_f32) as i64;
            let kz_hi = (max_z / v_f32) as i64;
            if kx_lo >= MIN_C as i64
                && kx_hi <= MAX_C as i64
                && ky_lo >= MIN_C as i64
                && ky_hi <= MAX_C as i64
                && kz_lo >= MIN_C as i64
                && kz_hi <= MAX_C as i64
            {
                let dx = (kx_hi - kx_lo + 1) as u64;
                let dy = (ky_hi - ky_lo + 1) as u64;
                let dz = (kz_hi - kz_lo + 1) as u64;
                let total = dx.saturating_mul(dy).saturating_mul(dz);
                if total > 0 && total <= BITSET_VOXEL_LIMIT {
                    bits.clear_for_bits(total as usize);
                    out.reserve(pts.len().min(max_keep).saturating_sub(out.capacity()));
                    let ox = kx_lo as i32;
                    let oy = ky_lo as i32;
                    let oz = kz_lo as i32;
                    let dx_u = dx as usize;
                    let dz_u = dz as usize;
                    const TILE: usize = 64;
                    let mut bit_buf = [0usize; TILE];
                    let mut base = 0usize;
                    let mut tile_idx = 0usize;
                    while base < pts.len() {
                        if (tile_idx & 7) == 0 && best_pass.load(Ordering::Relaxed) < my_attempt {
                            return false;
                        }
                        tile_idx += 1;
                        let end = (base + TILE).min(pts.len());
                        let n = end - base;
                        for (dst, pt) in bit_buf[..n].iter_mut().zip(&pts[base..end]) {
                            let lx = ((pt[0] / v_f32) as i32 - ox) as usize;
                            let ly = ((pt[1] / v_f32) as i32 - oy) as usize;
                            let lz = ((pt[2] / v_f32) as i32 - oz) as usize;
                            *dst = (ly * dx_u + lx) * dz_u + lz;
                        }
                        for (k, &bit) in bit_buf[..n].iter().enumerate() {
                            if bits.test_and_set(bit) {
                                if out.len() >= max_keep {
                                    return false;
                                }
                                out.push(base + k);
                            }
                        }
                        base = end;
                    }
                    return true;
                }
            }
        }
    }
    voxel_downsample_capped_f32_with_bounds(pts, voxel, max_keep, bounds, set, bits, out)
}

pub(super) fn limit_indices_owned_with_pool(
    pts: &mut Vec<[f32; 3]>,
    voxel_size: f64,
    max_points: usize,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out_idx: &mut Vec<usize>,
    pool_slot: &mut Option<SpecDownsamplePool>,
) {
    let scale = ((pts.len() as f64) / (max_points as f64))
        .powf(1.0 / 3.0)
        .max(1.0);
    let voxel = voxel_size * scale;
    let bounds = scan_bounds_f32(pts);

    if pts.len() >= 16_384 {
        let cores = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1);
        if cores >= 4 {
            let pool = pool_slot.get_or_insert_with(|| SpecDownsamplePool::new(3));
            let mut v = voxel;
            let mut v_all = [0.0f64; 7];
            for item in &mut v_all {
                *item = v;
                v *= 1.25;
            }
            // Zero-copy move of owned `pts` Vec into worker batch and back.
            let taken = std::mem::take(pts);
            let (ok1, returned) = pool.run_wave(
                taken,
                bounds,
                [v_all[0], v_all[1], v_all[2], v_all[3]],
                0,
                4,
                max_points,
                set,
                bits,
                out_idx,
            );
            if ok1 {
                *pts = returned;
                return;
            }
            let (ok2, returned2) = pool.run_wave(
                returned,
                bounds,
                [v_all[4], v_all[5], v_all[6], v_all[6]],
                4,
                3,
                max_points,
                set,
                bits,
                out_idx,
            );
            *pts = returned2;
            if ok2 {
                if out_idx.len() > max_points {
                    let len = out_idx.len();
                    if max_points == 1 {
                        out_idx.truncate(1);
                        return;
                    }
                    let step = ((len - 1) as f64) / ((max_points - 1) as f64);
                    for i in 0..(max_points - 1) {
                        let src = ((i as f64) * step) as usize;
                        out_idx[i] = out_idx[src];
                    }
                    out_idx[max_points - 1] = out_idx[len - 1];
                    out_idx.truncate(max_points);
                }
                return;
            }
        }
    }
    limit_indices_with_pool(pts, voxel_size, max_points, set, bits, out_idx, None);
}

pub(super) fn limit_indices_with_pool(
    pts: &[[f32; 3]],
    voxel_size: f64,
    max_points: usize,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out_idx: &mut Vec<usize>,
    _pool_slot: Option<&mut Option<SpecDownsamplePool>>,
) {
    let scale = ((pts.len() as f64) / (max_points as f64))
        .powf(1.0 / 3.0)
        .max(1.0);
    let mut voxel = voxel_size * scale;
    let bounds = scan_bounds_f32(pts);

    // Early-abort attempts 0..6 once unique count exceeds max_points; attempt 6 collects all for linspace.
    for attempt in 0..7 {
        let cap = if attempt < 6 { max_points } else { usize::MAX };
        if voxel_downsample_capped_f32_with_bounds(pts, voxel, cap, bounds, set, bits, out_idx)
            && out_idx.len() <= max_points
        {
            return;
        }
        if attempt < 6 {
            voxel *= 1.25;
        }
    }
    if out_idx.len() > max_points {
        let len = out_idx.len();
        if max_points == 1 {
            out_idx.truncate(1);
            return;
        }
        let step = ((len - 1) as f64) / ((max_points - 1) as f64);
        for i in 0..(max_points - 1) {
            let src = ((i as f64) * step) as usize;
            out_idx[i] = out_idx[src];
        }
        out_idx[max_points - 1] = out_idx[len - 1];
        out_idx.truncate(max_points);
    }
}
