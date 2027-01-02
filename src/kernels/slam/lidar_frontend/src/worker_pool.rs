//! Persistent `std`-only scoped worker pool for `lidar_frontend`.
//!
//! Replaces per-scan `std::thread::scope` OS thread creation/destruction while
//! keeping stack-borrowed slices safe (`unsafe` slice/trampoline details are
//! isolated strictly inside this module).

use std::hint;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr::NonNull;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Condvar, Mutex, OnceLock};
use std::thread::{self, JoinHandle};

const MAX_DEFAULT_THREADS: usize = 4;
const MAX_POOL_THREADS: usize = 6;
// Short adaptive hybrid spin: keep back-to-back per-scan barriers sub-microsecond
// without burning cores or blocking on late/sleeping workers.
const WORKER_SPIN_FAST: u32 = 512;
const MAIN_SPIN_FAST: u32 = 1_024;
const WORKER_SPIN_CONTENDED: u32 = 32;
const MAIN_SPIN_CONTENDED: u32 = 64;
const CONTENTION_DECAY_STEPS: u32 = 64;

const ACTIVE_MASK: u64 = 0xFFFF;
const EPOCH_STEP: u64 = 1u64 << 16;

#[repr(align(64))]
struct CachePadded<T>(T);

struct JobDesc {
    data: *const (),
    call: unsafe fn(*const (), usize),
    num_tasks: usize,
    next_task: AtomicUsize,
    remaining: AtomicUsize,
    panicked: AtomicBool,
}

unsafe impl Sync for JobDesc {}
unsafe impl Send for JobDesc {}

struct StaticPool {
    total_threads: usize,
    run_lock: Mutex<()>,
    job_ptr: AtomicUsize,
    /// Packed `(epoch << 16) | active_workers`:
    /// - odd `epoch`: job is open (`job_ptr` valid; workers may CAS `active += 1`)
    /// - even `epoch`: job is closed (no new workers may join; main waits only for `active == 0`)
    state: CachePadded<AtomicU64>,
    sleeping_workers: CachePadded<AtomicUsize>,
    main_sleeping: CachePadded<AtomicBool>,
    contention_decay: AtomicU32,
    sleep_mu: Mutex<()>,
    work_cv: Condvar,
    done_mu: Mutex<()>,
    done_cv: Condvar,
}

struct PoolHolder {
    inner: Box<StaticPool>,
    _workers: Vec<JoinHandle<()>>,
}

unsafe impl Sync for PoolHolder {}

static POOL: OnceLock<PoolHolder> = OnceLock::new();

fn pool() -> &'static StaticPool {
    let holder = POOL.get_or_init(|| {
        let hw = thread::available_parallelism()
            .map_or(1, |n| n.get())
            .max(1);
        // Cap default threads to half the physical cores on 6-8 core embedded boards
        // so SLAM coexists cleanly with navd/mapd/driver; larger hosts keep up to
        // `MAX_POOL_THREADS`, and explicit `LINGTU_SLAM_THREADS` always takes precedence.
        let total_threads = std::env::var("LINGTU_SLAM_THREADS")
            .ok()
            .and_then(|s| s.trim().parse::<usize>().ok())
            .map(|n| n.clamp(1, hw.min(MAX_POOL_THREADS)))
            .unwrap_or_else(|| {
                if hw <= 1 {
                    1
                } else if hw <= 8 {
                    (hw / 2).clamp(2, MAX_DEFAULT_THREADS).min(hw)
                } else {
                    hw.clamp(1, MAX_POOL_THREADS)
                }
            });
        let inner = Box::new(StaticPool {
            total_threads,
            run_lock: Mutex::new(()),
            job_ptr: AtomicUsize::new(0),
            state: CachePadded(AtomicU64::new(0)),
            sleeping_workers: CachePadded(AtomicUsize::new(0)),
            main_sleeping: CachePadded(AtomicBool::new(false)),
            contention_decay: AtomicU32::new(0),
            sleep_mu: Mutex::new(()),
            work_cv: Condvar::new(),
            done_mu: Mutex::new(()),
            done_cv: Condvar::new(),
        });
        let raw: *const StaticPool = &*inner;
        let mut workers = Vec::with_capacity(total_threads.saturating_sub(1));
        // SAFETY: `inner` is heap-allocated inside `Box` stored in a static `OnceLock`,
        // so its address remains valid and immutable for the entire process lifetime.
        let addr = raw as usize;
        for wid in 0..total_threads.saturating_sub(1) {
            if let Ok(handle) = thread::Builder::new()
                .name(format!("lt_slam_w{wid}"))
                .spawn(move || {
                    let pool_ref = unsafe { &*(addr as *const StaticPool) };
                    worker_main(pool_ref);
                })
            {
                workers.push(handle);
            }
        }
        PoolHolder {
            inner,
            _workers: workers,
        }
    });
    &holder.inner
}

fn run_job_loop(pool_ref: &StaticPool, job: &JobDesc) {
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
        if job.remaining.fetch_sub(1, Ordering::SeqCst) == 1
            && pool_ref.main_sleeping.0.load(Ordering::SeqCst)
        {
            let _guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
            pool_ref.done_cv.notify_one();
        }
    }
}

#[inline]
fn try_join_open_epoch(pool_ref: &StaticPool, seen_epoch: u64) -> Option<u64> {
    let mut s = pool_ref.state.0.load(Ordering::Acquire);
    loop {
        let ep = s >> 16;
        if (ep & 1) == 0 || ep == seen_epoch {
            return None;
        }
        match pool_ref.state.0.compare_exchange_weak(
            s,
            s + 1,
            Ordering::Acquire,
            Ordering::Relaxed,
        ) {
            Ok(_) => return Some(ep),
            Err(actual) => s = actual,
        }
    }
}

fn worker_main(pool_ref: &StaticPool) {
    let mut seen_epoch = 0_u64;
    loop {
        let mut joined = try_join_open_epoch(pool_ref, seen_epoch);
        if joined.is_none() {
            let spin_limit = if pool_ref.contention_decay.load(Ordering::Relaxed) == 0 {
                WORKER_SPIN_FAST
            } else {
                WORKER_SPIN_CONTENDED
            };
            for _ in 0..spin_limit {
                hint::spin_loop();
                joined = try_join_open_epoch(pool_ref, seen_epoch);
                if joined.is_some() {
                    break;
                }
            }
        }
        if joined.is_none() {
            let mut guard = pool_ref.sleep_mu.lock().unwrap_or_else(|e| e.into_inner());
            pool_ref.sleeping_workers.0.fetch_add(1, Ordering::SeqCst);
            loop {
                if let Some(ep) = try_join_open_epoch(pool_ref, seen_epoch) {
                    joined = Some(ep);
                    break;
                }
                guard = pool_ref
                    .work_cv
                    .wait(guard)
                    .unwrap_or_else(|e| e.into_inner());
            }
            pool_ref.sleeping_workers.0.fetch_sub(1, Ordering::Relaxed);
        }
        let ep = joined.unwrap();
        seen_epoch = ep;

        // SAFETY: `try_join_open_epoch` incremented `active_workers` while `ep` was odd,
        // and the dispatcher keeps `JobDesc` on its stack until `ep` closes and `active == 0`.
        let ptr = pool_ref.job_ptr.load(Ordering::Relaxed) as *const JobDesc;
        let job_ref = unsafe { &*NonNull::new_unchecked(ptr as *mut JobDesc).as_ptr() };
        run_job_loop(pool_ref, job_ref);

        let prev = pool_ref.state.0.fetch_sub(1, Ordering::SeqCst);
        if (prev & ACTIVE_MASK) == 1 && pool_ref.main_sleeping.0.load(Ordering::SeqCst) {
            let _guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
            pool_ref.done_cv.notify_one();
        }
    }
}

unsafe fn trampoline<F: Fn(usize) + Sync>(data: *const (), idx: usize) {
    let func = unsafe { &*(data as *const F) };
    func(idx);
}

fn dispatch_or_fallback<F: Fn(usize) + Sync>(num_tasks: usize, task_fn: F) {
    if num_tasks <= 1 {
        if num_tasks == 1 {
            task_fn(0);
        }
        return;
    }
    let pool_ref = pool();
    if pool_ref.total_threads <= 1 {
        for idx in 0..num_tasks {
            task_fn(idx);
        }
        return;
    }
    // Nested calls (e.g. inside a worker or concurrent test caller) degrade cleanly
    // to sequential execution without risking pool deadlock.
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
        remaining: AtomicUsize::new(num_tasks),
        panicked: AtomicBool::new(false),
    };

    pool_ref
        .job_ptr
        .store((&job as *const JobDesc) as usize, Ordering::Relaxed);
    // Open an odd epoch (`active == 0` is guaranteed because `run_lock` serializes callers).
    let prev_even = pool_ref.state.0.load(Ordering::Relaxed);
    let open_state = prev_even.wrapping_add(EPOCH_STEP);
    pool_ref.state.0.store(open_state, Ordering::SeqCst);
    if pool_ref.sleeping_workers.0.load(Ordering::SeqCst) > 0 {
        let _guard = pool_ref.sleep_mu.lock().unwrap_or_else(|e| e.into_inner());
        pool_ref.work_cv.notify_all();
    }

    run_job_loop(pool_ref, &job);

    let spin_limit = if pool_ref.contention_decay.load(Ordering::Relaxed) == 0 {
        MAIN_SPIN_FAST
    } else {
        MAIN_SPIN_CONTENDED
    };
    // Wait for all tasks to complete; idle/late workers that haven't woken up are NOT waited on.
    if job.remaining.load(Ordering::Acquire) > 0 {
        for _ in 0..spin_limit {
            hint::spin_loop();
            if job.remaining.load(Ordering::Acquire) == 0 {
                break;
            }
        }
        if job.remaining.load(Ordering::Acquire) > 0 {
            let mut guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
            pool_ref.main_sleeping.0.store(true, Ordering::SeqCst);
            while job.remaining.load(Ordering::SeqCst) > 0 {
                guard = pool_ref
                    .done_cv
                    .wait(guard)
                    .unwrap_or_else(|e| e.into_inner());
            }
            pool_ref.main_sleeping.0.store(false, Ordering::Relaxed);
        }
    }

    // Close the epoch (odd -> even) so no new worker can read `job_ptr`, then wait only for
    // workers that already joined this epoch to exit `run_job_loop`.
    let closed_prev = pool_ref.state.0.fetch_add(EPOCH_STEP, Ordering::SeqCst);
    if (closed_prev & ACTIVE_MASK) != 0 {
        for _ in 0..spin_limit {
            hint::spin_loop();
            if (pool_ref.state.0.load(Ordering::Acquire) & ACTIVE_MASK) == 0 {
                break;
            }
        }
        if (pool_ref.state.0.load(Ordering::Acquire) & ACTIVE_MASK) != 0 {
            let mut guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
            pool_ref.main_sleeping.0.store(true, Ordering::SeqCst);
            while (pool_ref.state.0.load(Ordering::SeqCst) & ACTIVE_MASK) != 0 {
                guard = pool_ref
                    .done_cv
                    .wait(guard)
                    .unwrap_or_else(|e| e.into_inner());
            }
            pool_ref.main_sleeping.0.store(false, Ordering::Relaxed);
        }
    }

    if job.panicked.load(Ordering::Acquire) {
        panic!("worker_pool task panicked");
    }
}

struct SyncMutPtr<T>(*mut T);

unsafe impl<T: Send> Send for SyncMutPtr<T> {}
unsafe impl<T: Send> Sync for SyncMutPtr<T> {}

impl<T> SyncMutPtr<T> {
    #[inline]
    #[allow(clippy::mut_from_ref)]
    unsafe fn slice_mut(&self, start: usize, end: usize) -> &mut [T] {
        unsafe { std::slice::from_raw_parts_mut(self.0.add(start), end - start) }
    }
}

pub(crate) fn parallel_for_chunks<T, F>(slice: &mut [T], min_chunk_len: usize, f: F)
where
    T: Send,
    F: Fn(usize, &mut [T]) + Sync,
{
    let len = slice.len();
    let min_c = min_chunk_len.max(1);
    if len <= min_c {
        f(0, slice);
        return;
    }
    let total_threads = pool().total_threads;
    if total_threads <= 1 {
        f(0, slice);
        return;
    }
    let max_chunks = (len + min_c - 1) / min_c;
    let target_tasks = (total_threads * 4).min(max_chunks).max(1);
    let chunk = ((len + target_tasks - 1) / target_tasks).max(min_c);
    let num_tasks = (len + chunk - 1) / chunk;
    if num_tasks <= 1 {
        f(0, slice);
        return;
    }

    let base = SyncMutPtr(slice.as_mut_ptr());
    dispatch_or_fallback(num_tasks, |task_idx| {
        let start = task_idx * chunk;
        let end = (start + chunk).min(len);
        // SAFETY: `task_idx in 0..num_tasks` covers strictly disjoint `[start..end)`
        // subranges of `slice`, and `dispatch_or_fallback` joins all workers before returning.
        let sub = unsafe { base.slice_mut(start, end) };
        f(start, sub);
    });
}

pub(crate) fn parallel_for_chunks_aligned<T, F>(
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
    if total_units <= min_u {
        f(0, slice);
        return;
    }
    let total_threads = pool().total_threads;
    if total_threads <= 1 {
        f(0, slice);
        return;
    }
    let max_chunks = (total_units + min_u - 1) / min_u;
    let target_tasks = (total_threads * 2).min(max_chunks).max(1);
    let chunk_u = ((total_units + target_tasks - 1) / target_tasks).max(min_u);
    let num_tasks = (total_units + chunk_u - 1) / chunk_u;
    if num_tasks <= 1 {
        f(0, slice);
        return;
    }

    let base = SyncMutPtr(slice.as_mut_ptr());
    dispatch_or_fallback(num_tasks, |task_idx| {
        let start_u = task_idx * chunk_u;
        let end_u = (start_u + chunk_u).min(total_units);
        // SAFETY: Disjoint `[start_u*u..end_u*u)` slices joined before return.
        let sub = unsafe { base.slice_mut(start_u * u, end_u * u) };
        f(start_u, sub);
    });
}

#[cfg(test)]
pub(crate) fn parallel_for_chunks2<A, B, F>(a: &mut [A], b: &mut [B], min_chunk_len: usize, f: F)
where
    A: Send,
    B: Send,
    F: Fn(usize, &mut [A], &mut [B]) + Sync,
{
    assert_eq!(a.len(), b.len(), "parallel_for_chunks2 length mismatch");
    let len = a.len();
    let min_c = min_chunk_len.max(1);
    if len <= min_c {
        f(0, a, b);
        return;
    }
    let total_threads = pool().total_threads;
    if total_threads <= 1 {
        f(0, a, b);
        return;
    }
    let max_chunks = (len + min_c - 1) / min_c;
    let target_tasks = (total_threads * 4).min(max_chunks).max(1);
    let chunk = ((len + target_tasks - 1) / target_tasks).max(min_c);
    let num_tasks = (len + chunk - 1) / chunk;
    if num_tasks <= 1 {
        f(0, a, b);
        return;
    }

    let base_a = SyncMutPtr(a.as_mut_ptr());
    let base_b = SyncMutPtr(b.as_mut_ptr());
    dispatch_or_fallback(num_tasks, |task_idx| {
        let start = task_idx * chunk;
        let end = (start + chunk).min(len);
        // SAFETY: Each `task_idx` accesses disjoint `[start..end)` ranges of `a` and `b`,
        // and all tasks join before `parallel_for_chunks2` returns.
        let sub_a = unsafe { base_a.slice_mut(start, end) };
        let sub_b = unsafe { base_b.slice_mut(start, end) };
        f(start, sub_a, sub_b);
    });
}

pub(crate) fn parallel_for_chunks3<A, B, C, F>(
    a: &mut [A],
    b: &mut [B],
    c: &mut [C],
    min_chunk_len: usize,
    f: F,
) where
    A: Send,
    B: Send,
    C: Send,
    F: Fn(usize, &mut [A], &mut [B], &mut [C]) + Sync,
{
    assert_eq!(a.len(), b.len(), "parallel_for_chunks3 length mismatch a/b");
    assert_eq!(a.len(), c.len(), "parallel_for_chunks3 length mismatch a/c");
    let len = a.len();
    let min_c = min_chunk_len.max(1);
    if len <= min_c {
        f(0, a, b, c);
        return;
    }
    let total_threads = pool().total_threads;
    if total_threads <= 1 {
        f(0, a, b, c);
        return;
    }
    let max_chunks = (len + min_c - 1) / min_c;
    let target_tasks = (total_threads * 2).min(max_chunks).max(1);
    let chunk = ((len + target_tasks - 1) / target_tasks).max(min_c);
    let num_tasks = (len + chunk - 1) / chunk;
    if num_tasks <= 1 {
        f(0, a, b, c);
        return;
    }

    let base_a = SyncMutPtr(a.as_mut_ptr());
    let base_b = SyncMutPtr(b.as_mut_ptr());
    let base_c = SyncMutPtr(c.as_mut_ptr());
    dispatch_or_fallback(num_tasks, |task_idx| {
        let start = task_idx * chunk;
        let end = (start + chunk).min(len);
        // SAFETY: Disjoint `[start..end)` subranges joined before return.
        let sub_a = unsafe { base_a.slice_mut(start, end) };
        let sub_b = unsafe { base_b.slice_mut(start, end) };
        let sub_c = unsafe { base_c.slice_mut(start, end) };
        f(start, sub_a, sub_b, sub_c);
    });
}
