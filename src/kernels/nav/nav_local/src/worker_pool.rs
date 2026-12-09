//! Bounded persistent `std`-only scoped worker pool for `lingtu_nav_core`.
//!
//! Designed for embedded multi-core ARM64 (Sunrise S100P 6-core, Orin NX 8-core)
//! and x86-64 hosts with zero external crate dependencies and zero per-frame OS
//! thread spawn overhead. All `unsafe` scoped-borrow plumbing is isolated inside
//! this module so domain kernels keep `#[forbid(unsafe_code)]`.

use std::hint;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr::NonNull;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Condvar, Mutex, OnceLock};
use std::thread::{self, JoinHandle};

const MAX_DEFAULT_THREADS: usize = 4;
const MAX_CONFIGURED_THREADS: usize = 8;
// Bounded adaptive hybrid spin: keeps back-to-back per-frame phases fast when idle,
// and drops immediately to low-spin (`64/128`) on either in-process `run_lock` contention
// or external OS preemption (when the calling thread sleeps on `done_cv`).
const WORKER_SPIN_FAST: u32 = 512;
const MAIN_SPIN_FAST: u32 = 1_024;
const WORKER_SPIN_CONTENDED: u32 = 64;
const MAIN_SPIN_CONTENDED: u32 = 128;
const CONTENTION_DECAY_STEPS: u32 = 64;

struct JobDesc {
    data: *const (),
    call: unsafe fn(*const (), usize),
    num_tasks: usize,
    next_task: AtomicUsize,
    panicked: AtomicBool,
}

unsafe impl Sync for JobDesc {}
unsafe impl Send for JobDesc {}

struct NavPool {
    total_threads: usize,
    num_workers: AtomicUsize,
    run_lock: Mutex<()>,
    job_ptr: AtomicUsize,
    generation: AtomicU64,
    done_workers: AtomicUsize,
    sleeping_workers: AtomicUsize,
    main_sleeping: AtomicBool,
    contention_decay: AtomicU32,
    sleep_mu: Mutex<()>,
    work_cv: Condvar,
    done_mu: Mutex<()>,
    done_cv: Condvar,
}

struct PoolHolder {
    inner: Box<NavPool>,
    _workers: Vec<JoinHandle<()>>,
}

unsafe impl Sync for PoolHolder {}

static NAV_POOL: OnceLock<PoolHolder> = OnceLock::new();

fn resolve_thread_count() -> usize {
    let hw = thread::available_parallelism().map_or(1, |n| n.get());
    if let Ok(raw) = std::env::var("LINGTU_NAV_THREADS") {
        if let Ok(n) = raw.trim().parse::<usize>() {
            return n.clamp(1, MAX_CONFIGURED_THREADS.min(hw.max(1)));
        }
    }
    // Cap default workers to half the physical cores (floor 2 when hw >= 2, cap 4):
    // 6-core S100P -> 3 threads, 8-core Orin NX -> 4 threads, leaving headroom for SLAM/driver.
    if hw <= 1 {
        1
    } else {
        (hw / 2).clamp(2, MAX_DEFAULT_THREADS).min(hw)
    }
}

fn pool() -> &'static NavPool {
    let holder = NAV_POOL.get_or_init(|| {
        let total_threads = resolve_thread_count();
        let inner = Box::new(NavPool {
            total_threads,
            num_workers: AtomicUsize::new(0),
            run_lock: Mutex::new(()),
            job_ptr: AtomicUsize::new(0),
            generation: AtomicU64::new(0),
            done_workers: AtomicUsize::new(0),
            sleeping_workers: AtomicUsize::new(0),
            main_sleeping: AtomicBool::new(false),
            contention_decay: AtomicU32::new(0),
            sleep_mu: Mutex::new(()),
            work_cv: Condvar::new(),
            done_mu: Mutex::new(()),
            done_cv: Condvar::new(),
        });
        let raw: *const NavPool = &*inner;
        let addr = raw as usize;
        let mut workers = Vec::with_capacity(total_threads.saturating_sub(1));
        for wid in 0..total_threads.saturating_sub(1) {
            if let Ok(handle) = thread::Builder::new()
                .name(format!("lt_nav_w{wid}"))
                .spawn(move || {
                    // SAFETY: `inner` lives in a `'static` `OnceLock<PoolHolder>` Box,
                    // so its heap address stays valid for the process lifetime.
                    let pool_ref = unsafe { &*(addr as *const NavPool) };
                    worker_main(pool_ref);
                })
            {
                workers.push(handle);
            }
        }
        inner.num_workers.store(workers.len(), Ordering::Release);
        PoolHolder {
            inner,
            _workers: workers,
        }
    });
    &holder.inner
}

#[inline]
pub(crate) fn worker_threads() -> usize {
    let p = pool();
    1 + p.num_workers.load(Ordering::Relaxed)
}

#[inline]
pub(crate) fn is_uncontended() -> bool {
    pool().contention_decay.load(Ordering::Relaxed) == 0
}

fn run_job_loop(job: &JobDesc) {
    loop {
        let idx = job.next_task.fetch_add(1, Ordering::Relaxed);
        if idx >= job.num_tasks {
            break;
        }
        let res = catch_unwind(AssertUnwindSafe(|| unsafe {
            (job.call)(job.data, idx);
        }));
        if res.is_err() {
            job.panicked.store(true, Ordering::Release);
        }
    }
}

fn worker_main(pool_ref: &NavPool) {
    let mut seen_gen = 0_u64;
    loop {
        let mut gen = pool_ref.generation.load(Ordering::Acquire);
        if gen == seen_gen {
            let spin_limit = if pool_ref.contention_decay.load(Ordering::Relaxed) == 0 {
                WORKER_SPIN_FAST
            } else {
                WORKER_SPIN_CONTENDED
            };
            for _ in 0..spin_limit {
                hint::spin_loop();
                gen = pool_ref.generation.load(Ordering::Acquire);
                if gen != seen_gen {
                    break;
                }
            }
        }
        if gen == seen_gen {
            let mut guard = pool_ref.sleep_mu.lock().unwrap_or_else(|e| e.into_inner());
            pool_ref.sleeping_workers.fetch_add(1, Ordering::SeqCst);
            loop {
                gen = pool_ref.generation.load(Ordering::SeqCst);
                if gen != seen_gen {
                    break;
                }
                guard = pool_ref
                    .work_cv
                    .wait(guard)
                    .unwrap_or_else(|e| e.into_inner());
            }
            pool_ref.sleeping_workers.fetch_sub(1, Ordering::Relaxed);
        }
        seen_gen = gen;

        // SAFETY: `generation` Release/Acquire publishes `job_ptr`, and the dispatcher
        // keeps `JobDesc` on its stack until all `num_workers` increment `done_workers`.
        let ptr = pool_ref.job_ptr.load(Ordering::Relaxed) as *const JobDesc;
        let job_ref = unsafe { &*NonNull::new_unchecked(ptr as *mut JobDesc).as_ptr() };
        run_job_loop(job_ref);

        let w = pool_ref.num_workers.load(Ordering::Acquire);
        let prev = pool_ref.done_workers.fetch_add(1, Ordering::SeqCst);
        if prev + 1 == w && pool_ref.main_sleeping.load(Ordering::SeqCst) {
            let _guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
            pool_ref.done_cv.notify_one();
        }
    }
}

unsafe fn trampoline<F: Fn(usize) + Sync>(data: *const (), idx: usize) {
    let func = unsafe { &*(data as *const F) };
    func(idx);
}

fn dispatch_tasks<F: Fn(usize) + Sync>(num_tasks: usize, task_fn: F) {
    if num_tasks <= 1 {
        if num_tasks == 1 {
            task_fn(0);
        }
        return;
    }
    let pool_ref = pool();
    let num_workers = pool_ref.num_workers.load(Ordering::Acquire);
    if num_workers == 0 || pool_ref.total_threads <= 1 {
        for idx in 0..num_tasks {
            task_fn(idx);
        }
        return;
    }
    // Nested or concurrent calls degrade cleanly to sequential execution without deadlock.
    let Ok(_run_guard) = pool_ref.run_lock.try_lock() else {
        pool_ref
            .contention_decay
            .store(CONTENTION_DECAY_STEPS, Ordering::Relaxed);
        for idx in 0..num_tasks {
            task_fn(idx);
        }
        return;
    };
    let decay = pool_ref.contention_decay.load(Ordering::Relaxed);
    if decay > 0 {
        pool_ref.contention_decay.store(decay - 1, Ordering::Relaxed);
    }

    let job = JobDesc {
        data: (&task_fn as *const F) as *const (),
        call: trampoline::<F>,
        num_tasks,
        next_task: AtomicUsize::new(0),
        panicked: AtomicBool::new(false),
    };

    pool_ref
        .job_ptr
        .store((&job as *const JobDesc) as usize, Ordering::Relaxed);
    pool_ref.done_workers.store(0, Ordering::Relaxed);
    let next_gen = pool_ref.generation.load(Ordering::Relaxed).wrapping_add(1);
    pool_ref.generation.store(next_gen, Ordering::SeqCst);
    if pool_ref.sleeping_workers.load(Ordering::SeqCst) > 0 {
        let _guard = pool_ref.sleep_mu.lock().unwrap_or_else(|e| e.into_inner());
        pool_ref.work_cv.notify_all();
    }

    // Calling thread participates in work stealing alongside woken workers.
    run_job_loop(&job);

    // Wait for every worker to leave `run_job_loop` before dropping stack-resident `job`.
    let mut done = pool_ref.done_workers.load(Ordering::Acquire);
    if done < num_workers {
        let spin_limit = if pool_ref.contention_decay.load(Ordering::Relaxed) == 0 {
            MAIN_SPIN_FAST
        } else {
            MAIN_SPIN_CONTENDED
        };
        for _ in 0..spin_limit {
            hint::spin_loop();
            done = pool_ref.done_workers.load(Ordering::Acquire);
            if done == num_workers {
                break;
            }
        }
    }
    if done < num_workers {
        // Worker stalled past spin budget (external daemon preemption on shared cores):
        // drop spin immediately so sibling daemons (slamd/mapd/driver) are not starved.
        pool_ref
            .contention_decay
            .store(CONTENTION_DECAY_STEPS, Ordering::Relaxed);
        let mut guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
        pool_ref.main_sleeping.store(true, Ordering::SeqCst);
        while pool_ref.done_workers.load(Ordering::SeqCst) < num_workers {
            guard = pool_ref
                .done_cv
                .wait(guard)
                .unwrap_or_else(|e| e.into_inner());
        }
        pool_ref.main_sleeping.store(false, Ordering::Relaxed);
    }

    if job.panicked.load(Ordering::Acquire) {
        panic!("nav worker_pool task panicked");
    }
}

struct SyncMutPtr<T>(*mut T);

impl<T> Clone for SyncMutPtr<T> {
    #[inline]
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for SyncMutPtr<T> {}

unsafe impl<T: Send> Send for SyncMutPtr<T> {}
unsafe impl<T: Send> Sync for SyncMutPtr<T> {}

impl<T> SyncMutPtr<T> {
    #[inline]
    #[allow(clippy::mut_from_ref)]
    unsafe fn slice_mut(&self, start: usize, end: usize) -> &mut [T] {
        unsafe { std::slice::from_raw_parts_mut(self.0.add(start), end - start) }
    }
}

/// Bitwise-OR `lanes[1..]` into `lanes[0]` and zero `lanes[1..]` across active units in
/// `[start_u..end_u)` (each unit has `unit` `u64` words) in one parallel pass.
pub(crate) fn parallel_merge_clear_lanes(
    lanes: &mut [Vec<u64>],
    unit: usize,
    start_u: usize,
    end_u: usize,
    active_mask: &[u64],
) {
    let n_lanes = lanes.len();
    if n_lanes <= 1 || unit == 0 || start_u >= end_u {
        return;
    }
    let req_words = end_u * unit;
    assert!(n_lanes <= MAX_CONFIGURED_THREADS);
    for lane in lanes.iter() {
        assert!(lane.len() >= req_words, "lane buffer shorter than merge range");
    }

    let total_units = end_u - start_u;
    let total_threads = pool().total_threads;
    if total_units <= 2 || total_threads <= 1 {
        let (first, rest) = lanes.split_at_mut(1);
        let primary = &mut first[0];
        for u in start_u..end_u {
            if (active_mask[u >> 6] & (1u64 << (u & 63))) == 0 {
                continue;
            }
            let base = u * unit;
            let dst = &mut primary[base..base + unit];
            for other in rest.iter_mut() {
                let src = &mut other[base..base + unit];
                for (d, s) in dst.iter_mut().zip(src.iter_mut()) {
                    *d |= *s;
                    *s = 0;
                }
            }
        }
        return;
    }

    let mut ptrs = [SyncMutPtr(std::ptr::null_mut::<u64>()); MAX_CONFIGURED_THREADS];
    for (i, lane) in lanes.iter_mut().enumerate() {
        ptrs[i] = SyncMutPtr(lane.as_mut_ptr());
    }
    let target_tasks = (total_threads * 4).min(total_units).max(1);
    let chunk_u = total_units.div_ceil(target_tasks);
    let num_tasks = total_units.div_ceil(chunk_u);
    dispatch_tasks(num_tasks, |task_idx| {
        let u0 = start_u + task_idx * chunk_u;
        let u1 = (u0 + chunk_u).min(end_u);
        for u in u0..u1 {
            if (active_mask[u >> 6] & (1u64 << (u & 63))) == 0 {
                continue;
            }
            let base = u * unit;
            // SAFETY: Each task owns disjoint `[u0..u1)` unit slices across distinct lane Vecs.
            let dst = unsafe { ptrs[0].slice_mut(base, base + unit) };
            for lane_ptr in &ptrs[1..n_lanes] {
                let src = unsafe { lane_ptr.slice_mut(base, base + unit) };
                for (d, s) in dst.iter_mut().zip(src.iter_mut()) {
                    *d |= *s;
                    *s = 0;
                }
            }
        }
    });
}

/// Partition `slice` into disjoint mutable sub-slices of at least `min_chunk` items
/// (aligned to `align` elements) and execute `f(start, sub_slice)` in parallel.
pub(crate) fn parallel_for_chunks_mut<T, F>(
    slice: &mut [T],
    unit: usize,
    min_units: usize,
    f: F,
) where
    T: Send,
    F: Fn(usize, &mut [T]) + Sync,
{
    let u = unit.max(1);
    assert_eq!(slice.len() % u, 0, "slice length must be a multiple of unit");
    let total_units = slice.len() / u;
    let min_u = min_units.max(1);
    let total_threads = pool().total_threads;
    if total_units == 0 {
        return;
    }
    if total_units <= min_u || total_threads <= 1 {
        f(0, slice);
        return;
    }
    let max_chunks = total_units.div_ceil(min_u);
    let target_tasks = (total_threads * 4).min(max_chunks).max(1);
    let chunk_u = total_units.div_ceil(target_tasks).max(min_u);
    let num_tasks = total_units.div_ceil(chunk_u);
    if num_tasks <= 1 {
        f(0, slice);
        return;
    }

    let base = SyncMutPtr(slice.as_mut_ptr());
    dispatch_tasks(num_tasks, |task_idx| {
        let start_u = task_idx * chunk_u;
        let end_u = (start_u + chunk_u).min(total_units);
        // SAFETY: Disjoint `[start_u*u..end_u*u)` slices joined before return.
        let sub = unsafe { base.slice_mut(start_u * u, end_u * u) };
        f(start_u, sub);
    });
}

/// Partition three aligned mutable slices over `total_units` (optional empty slice `b`
/// when `unit_b == 0`) into disjoint chunks and execute `f(start_u, end_u, a_sub, b_sub, c_sub)`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn parallel_for_chunks_mut3<A, B, C, F>(
    total_units: usize,
    a: &mut [A],
    unit_a: usize,
    b: &mut [B],
    unit_b: usize,
    c: &mut [C],
    unit_c: usize,
    min_units: usize,
    f: F,
) where
    A: Send,
    B: Send,
    C: Send,
    F: Fn(usize, usize, &mut [A], &mut [B], &mut [C]) + Sync,
{
    if total_units == 0 {
        return;
    }
    assert_eq!(a.len(), total_units * unit_a);
    assert!(unit_b == 0 || b.len() == total_units * unit_b);
    assert_eq!(c.len(), total_units * unit_c);

    let min_u = min_units.max(1);
    let total_threads = pool().total_threads;
    if total_units <= min_u || total_threads <= 1 {
        f(0, total_units, a, b, c);
        return;
    }
    let max_chunks = total_units.div_ceil(min_u);
    let target_tasks = (total_threads * 4).min(max_chunks).max(1);
    let chunk_u = total_units.div_ceil(target_tasks).max(min_u);
    let num_tasks = total_units.div_ceil(chunk_u);
    if num_tasks <= 1 {
        f(0, total_units, a, b, c);
        return;
    }

    let base_a = SyncMutPtr(a.as_mut_ptr());
    let base_b = SyncMutPtr(b.as_mut_ptr());
    let base_c = SyncMutPtr(c.as_mut_ptr());
    dispatch_tasks(num_tasks, |task_idx| {
        let start_u = task_idx * chunk_u;
        let end_u = (start_u + chunk_u).min(total_units);
        // SAFETY: Disjoint unit ranges `[start_u..end_u)` across `a`, `b`, `c`, joined before return.
        let sub_a = unsafe { base_a.slice_mut(start_u * unit_a, end_u * unit_a) };
        let sub_b = if unit_b == 0 {
            &mut []
        } else {
            unsafe { base_b.slice_mut(start_u * unit_b, end_u * unit_b) }
        };
        let sub_c = unsafe { base_c.slice_mut(start_u * unit_c, end_u * unit_c) };
        f(start_u, end_u, sub_a, sub_b, sub_c);
    });
}

/// Partition four aligned mutable slices over `total_units` into disjoint chunks and
/// execute `f(start_u, end_u, a_sub, b_sub, c_sub, d_sub)`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn parallel_for_chunks_mut4<A, B, C, D, F>(
    total_units: usize,
    a: &mut [A],
    unit_a: usize,
    b: &mut [B],
    unit_b: usize,
    c: &mut [C],
    unit_c: usize,
    d: &mut [D],
    unit_d: usize,
    min_units: usize,
    f: F,
) where
    A: Send,
    B: Send,
    C: Send,
    D: Send,
    F: Fn(usize, usize, &mut [A], &mut [B], &mut [C], &mut [D]) + Sync,
{
    if total_units == 0 {
        return;
    }
    assert_eq!(a.len(), total_units * unit_a);
    assert_eq!(b.len(), total_units * unit_b);
    assert_eq!(c.len(), total_units * unit_c);
    assert_eq!(d.len(), total_units * unit_d);

    let min_u = min_units.max(1);
    let total_threads = pool().total_threads;
    if total_units <= min_u || total_threads <= 1 {
        f(0, total_units, a, b, c, d);
        return;
    }
    let max_chunks = total_units.div_ceil(min_u);
    let target_tasks = (total_threads * 4).min(max_chunks).max(1);
    let chunk_u = total_units.div_ceil(target_tasks).max(min_u);
    let num_tasks = total_units.div_ceil(chunk_u);
    if num_tasks <= 1 {
        f(0, total_units, a, b, c, d);
        return;
    }

    let base_a = SyncMutPtr(a.as_mut_ptr());
    let base_b = SyncMutPtr(b.as_mut_ptr());
    let base_c = SyncMutPtr(c.as_mut_ptr());
    let base_d = SyncMutPtr(d.as_mut_ptr());
    dispatch_tasks(num_tasks, |task_idx| {
        let start_u = task_idx * chunk_u;
        let end_u = (start_u + chunk_u).min(total_units);
        // SAFETY: Disjoint unit ranges `[start_u..end_u)` across `a..d`, joined before return.
        let sub_a = unsafe { base_a.slice_mut(start_u * unit_a, end_u * unit_a) };
        let sub_b = unsafe { base_b.slice_mut(start_u * unit_b, end_u * unit_b) };
        let sub_c = unsafe { base_c.slice_mut(start_u * unit_c, end_u * unit_c) };
        let sub_d = unsafe { base_d.slice_mut(start_u * unit_d, end_u * unit_d) };
        f(start_u, end_u, sub_a, sub_b, sub_c, sub_d);
    });
}

/// Dispatch one task per element of `lanes` (e.g. thread-private scratch masks) with zero sharing.
pub(crate) fn parallel_for_lanes<T, F>(lanes: &mut [T], f: F)
where
    T: Send,
    F: Fn(usize, usize, &mut T) + Sync,
{
    let n = lanes.len();
    if n == 0 {
        return;
    }
    if n == 1 || pool().total_threads <= 1 {
        for (i, lane) in lanes.iter_mut().enumerate() {
            f(i, n, lane);
        }
        return;
    }
    let base = SyncMutPtr(lanes.as_mut_ptr());
    dispatch_tasks(n, |lane_idx| {
        // SAFETY: Each `lane_idx in 0..n` accesses a strictly disjoint element of `lanes`.
        let sub = unsafe { base.slice_mut(lane_idx, lane_idx + 1) };
        f(lane_idx, n, &mut sub[0]);
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parallel_index_chunks_nested_and_panic_recovery() {
        let mut out = vec![0usize; 2048];
        parallel_for_chunks_mut(&mut out, 1, 64, |start, sub| {
            for (i, slot) in sub.iter_mut().enumerate() {
                *slot = (start + i) * 3 + 7;
            }
        });
        for (i, &v) in out.iter().enumerate() {
            assert_eq!(v, i * 3 + 7);
        }

        // Nested dispatch degrades cleanly to sequential without deadlock.
        let mut outer = vec![0usize; 512];
        parallel_for_chunks_mut(&mut outer, 1, 64, |start, sub| {
            parallel_for_chunks_mut(sub, 1, 16, |inner_start, inner| {
                for (j, slot) in inner.iter_mut().enumerate() {
                    *slot = start + inner_start + j + 1;
                }
            });
        });
        for (i, &v) in outer.iter().enumerate() {
            assert_eq!(v, i + 1);
        }

        // Verify merge-and-clear lanes across active slices.
        let mut lanes = vec![vec![0u64; 32], vec![0u64; 32], vec![0u64; 32]];
        parallel_for_lanes(&mut lanes, |lane_idx, _, buf| {
            for u in 0..8 {
                buf[u * 4] = 1u64 << lane_idx;
            }
        });
        let active = [0b1010_0101u64];
        parallel_merge_clear_lanes(&mut lanes, 4, 0, 8, &active);
        for u in 0..8 {
            let is_active = ((active[0] >> u) & 1) != 0;
            assert_eq!(lanes[0][u * 4], if is_active { 0b111 } else { 0b001 });
            assert_eq!(lanes[1][u * 4], if is_active { 0 } else { 0b010 });
            assert_eq!(lanes[2][u * 4], if is_active { 0 } else { 0b100 });
        }

        // Panic in a worker propagates cleanly and pool remains usable afterwards.
        let mut panic_buf = vec![0usize; 1024];
        let panicked = catch_unwind(AssertUnwindSafe(|| {
            parallel_for_chunks_mut(&mut panic_buf, 1, 64, |start, _| {
                if start == 0 {
                    panic!("synthetic worker panic");
                }
            });
        }));
        assert!(panicked.is_err());

        let mut after = vec![0usize; 512];
        parallel_for_chunks_mut(&mut after, 1, 64, |start, sub| {
            for (i, slot) in sub.iter_mut().enumerate() {
                *slot = start + i;
            }
        });
        assert_eq!(after[511], 511);
    }
}
