//! Bounded persistent `std`-only scoped worker pool for `lingtu_nav_local`.
//!
//! All `unsafe` scoped-borrow plumbing is isolated inside this module so domain
//! kernels keep `#[forbid(unsafe_code)]`.

use std::hint;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr::NonNull;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Condvar, Mutex, OnceLock};
use std::thread::{self, JoinHandle};

const MAX_DEFAULT_THREADS: usize = 4;
const MAX_CONFIGURED_THREADS: usize = 8;
const WORKER_SPIN_FAST: u32 = 2_048;
const MAIN_SPIN_FAST: u32 = 4_096;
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
    if hw <= 1 { 1 } else { (hw / 2).clamp(2, MAX_DEFAULT_THREADS).min(hw) }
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
        let addr = (&*inner as *const NavPool) as usize;
        let mut workers = Vec::with_capacity(total_threads.saturating_sub(1));
        for wid in 0..total_threads.saturating_sub(1) {
            if let Ok(handle) = thread::Builder::new()
                .name(format!("lt_nav_w{wid}"))
                .spawn(move || {
                    // SAFETY: `inner` lives in a `'static` `OnceLock<PoolHolder>` Box.
                    worker_main(unsafe { &*(addr as *const NavPool) });
                })
            {
                workers.push(handle);
            }
        }
        inner.num_workers.store(workers.len(), Ordering::Release);
        PoolHolder { inner, _workers: workers }
    });
    &holder.inner
}

#[inline]
pub fn worker_threads() -> usize {
    1 + pool().num_workers.load(Ordering::Relaxed)
}

#[inline]
pub fn is_uncontended() -> bool {
    let p = pool();
    let d = p.contention_decay.load(Ordering::Relaxed);
    if d == 0 {
        return true;
    }
    if p.run_lock.try_lock().is_ok() {
        let _ = p
            .contention_decay
            .compare_exchange(d, d - 1, Ordering::Relaxed, Ordering::Relaxed);
    }
    false
}

fn run_job_loop(job: &JobDesc) {
    loop {
        let idx = job.next_task.fetch_add(1, Ordering::Relaxed);
        if idx >= job.num_tasks {
            break;
        }
        if catch_unwind(AssertUnwindSafe(|| unsafe { (job.call)(job.data, idx) })).is_err() {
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
                guard = pool_ref.work_cv.wait(guard).unwrap_or_else(|e| e.into_inner());
            }
            pool_ref.sleeping_workers.fetch_sub(1, Ordering::Relaxed);
        }
        seen_gen = gen;

        // SAFETY: `generation` Release/Acquire publishes `job_ptr` while `JobDesc` is live on caller stack.
        let ptr = pool_ref.job_ptr.load(Ordering::Relaxed) as *const JobDesc;
        run_job_loop(unsafe { &*NonNull::new_unchecked(ptr as *mut JobDesc).as_ptr() });

        let w = pool_ref.num_workers.load(Ordering::Acquire);
        if pool_ref.done_workers.fetch_add(1, Ordering::SeqCst) + 1 == w
            && pool_ref.main_sleeping.load(Ordering::SeqCst)
        {
            let _guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
            pool_ref.done_cv.notify_one();
        }
    }
}

unsafe fn trampoline<F: Fn(usize) + Sync>(data: *const (), idx: usize) {
    unsafe { (&*(data as *const F))(idx) };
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
        (0..num_tasks).for_each(task_fn);
        return;
    }
    // Nested or concurrent calls degrade cleanly to sequential execution without deadlock.
    let Ok(_run_guard) = pool_ref.run_lock.try_lock() else {
        pool_ref.contention_decay.store(CONTENTION_DECAY_STEPS, Ordering::Relaxed);
        (0..num_tasks).for_each(task_fn);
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
    pool_ref.job_ptr.store((&job as *const JobDesc) as usize, Ordering::Relaxed);
    pool_ref.done_workers.store(0, Ordering::Relaxed);
    let next_gen = pool_ref.generation.load(Ordering::Relaxed).wrapping_add(1);
    pool_ref.generation.store(next_gen, Ordering::SeqCst);
    if pool_ref.sleeping_workers.load(Ordering::SeqCst) > 0 {
        let _guard = pool_ref.sleep_mu.lock().unwrap_or_else(|e| e.into_inner());
        pool_ref.work_cv.notify_all();
    }

    run_job_loop(&job);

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
        let mut guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
        pool_ref.main_sleeping.store(true, Ordering::SeqCst);
        while pool_ref.done_workers.load(Ordering::SeqCst) < num_workers {
            guard = pool_ref.done_cv.wait(guard).unwrap_or_else(|e| e.into_inner());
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
    fn clone(&self) -> Self { *self }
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

fn compute_chunks(total_units: usize, min_units: usize) -> Option<(usize, usize)> {
    let min_u = min_units.max(1);
    let total_threads = pool().total_threads;
    if total_units <= min_u || total_threads <= 1 {
        return None;
    }
    let target_tasks = (total_threads * 4).min(total_units.div_ceil(min_u)).max(1);
    let chunk_u = total_units.div_ceil(target_tasks).max(min_u);
    let num_tasks = total_units.div_ceil(chunk_u);
    (num_tasks > 1).then_some((chunk_u, num_tasks))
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
    let Some((chunk_u, num_tasks)) = compute_chunks(total_units, 1) else {
        let (first, rest) = lanes.split_at_mut(1);
        let primary = &mut first[0];
        for u in start_u..end_u {
            if (active_mask[u >> 6] & (1u64 << (u & 63))) == 0 {
                continue;
            }
            let base = u * unit;
            let dst = &mut primary[base..base + unit];
            for other in rest.iter_mut() {
                for (d, s) in dst.iter_mut().zip(other[base..base + unit].iter_mut()) {
                    *d |= *s;
                    *s = 0;
                }
            }
        }
        return;
    };

    let mut ptrs = [SyncMutPtr(std::ptr::null_mut::<u64>()); MAX_CONFIGURED_THREADS];
    for (i, lane) in lanes.iter_mut().enumerate() {
        ptrs[i] = SyncMutPtr(lane.as_mut_ptr());
    }
    dispatch_tasks(num_tasks, |task_idx| {
        let u0 = start_u + task_idx * chunk_u;
        let u1 = (u0 + chunk_u).min(end_u);
        for u in u0..u1 {
            if (active_mask[u >> 6] & (1u64 << (u & 63))) == 0 {
                continue;
            }
            let base = u * unit;
            // SAFETY: Each task owns disjoint `[u0..u1)` slices across distinct lane Vecs.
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

/// Partition `slice` into disjoint mutable sub-slices aligned to `unit` elements.
pub fn parallel_for_chunks_mut<T, F>(slice: &mut [T], unit: usize, min_units: usize, f: F)
where
    T: Send,
    F: Fn(usize, &mut [T]) + Sync,
{
    let u = unit.max(1);
    assert_eq!(slice.len() % u, 0, "slice length must be a multiple of unit");
    let total_units = slice.len() / u;
    if total_units == 0 {
        return;
    }
    let Some((chunk_u, num_tasks)) = compute_chunks(total_units, min_units) else {
        f(0, slice);
        return;
    };
    let base = SyncMutPtr(slice.as_mut_ptr());
    dispatch_tasks(num_tasks, |task_idx| {
        let start_u = task_idx * chunk_u;
        let end_u = (start_u + chunk_u).min(total_units);
        // SAFETY: Disjoint `[start_u*u..end_u*u)` slices joined before return.
        f(start_u, unsafe { base.slice_mut(start_u * u, end_u * u) });
    });
}

/// Dispatch one task per element of `lanes` with zero sharing.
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
