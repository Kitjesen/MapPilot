//! Persistent `std`-only scoped worker pool for `lidar_frontend`.
//!
//! Replaces per-scan `std::thread::scope` OS thread creation/destruction while
//! keeping stack-borrowed slices safe (`unsafe` slice/trampoline details are
//! isolated strictly inside this module).

use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr::NonNull;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Condvar, Mutex, OnceLock};
use std::thread::{self, JoinHandle};

const MAX_POOL_THREADS: usize = 6;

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

#[derive(Clone, Copy)]
struct JobPtr(NonNull<JobDesc>);

unsafe impl Send for JobPtr {}
unsafe impl Sync for JobPtr {}

struct PoolState {
    generation: u64,
    job: Option<JobPtr>,
    active_workers: usize,
}

struct StaticPool {
    total_threads: usize,
    run_lock: Mutex<()>,
    state_mu: Mutex<PoolState>,
    state_cv: Condvar,
    workers_done_cv: Condvar,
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
        let total_threads = std::env::var("LINGTU_SLAM_THREADS")
            .ok()
            .and_then(|s| s.trim().parse::<usize>().ok())
            .map(|n| n.clamp(1, hw.min(MAX_POOL_THREADS)))
            .unwrap_or_else(|| hw.clamp(1, MAX_POOL_THREADS));
        let inner = Box::new(StaticPool {
            total_threads,
            run_lock: Mutex::new(()),
            state_mu: Mutex::new(PoolState {
                generation: 0,
                job: None,
                active_workers: 0,
            }),
            state_cv: Condvar::new(),
            workers_done_cv: Condvar::new(),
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
        if job.remaining.fetch_sub(1, Ordering::AcqRel) == 1 {
            let _done_guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
            pool_ref.done_cv.notify_one();
        }
    }
}

fn worker_main(pool_ref: &StaticPool) {
    let mut seen_gen = 0_u64;
    let mut state_guard = pool_ref.state_mu.lock().unwrap_or_else(|e| e.into_inner());
    loop {
        while state_guard.job.is_none() || state_guard.generation == seen_gen {
            state_guard = pool_ref
                .state_cv
                .wait(state_guard)
                .unwrap_or_else(|e| e.into_inner());
        }
        seen_gen = state_guard.generation;
        let job_ptr = state_guard.job.expect("checked is_some").0;
        state_guard.active_workers += 1;
        drop(state_guard);

        // SAFETY: Caller keeps `JobDesc` alive on its stack until `state.job` is cleared
        // AND `state.active_workers` reaches zero.
        let job_ref = unsafe { job_ptr.as_ref() };
        run_job_loop(pool_ref, job_ref);

        state_guard = pool_ref.state_mu.lock().unwrap_or_else(|e| e.into_inner());
        state_guard.active_workers -= 1;
        if state_guard.active_workers == 0 {
            pool_ref.workers_done_cv.notify_one();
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
        for idx in 0..num_tasks {
            task_fn(idx);
        }
        return;
    };

    let job = JobDesc {
        data: (&task_fn as *const F) as *const (),
        call: trampoline::<F>,
        num_tasks,
        next_task: AtomicUsize::new(0),
        remaining: AtomicUsize::new(num_tasks),
        panicked: AtomicBool::new(false),
    };
    let job_ptr = JobPtr(NonNull::from(&job));

    {
        let mut state_guard = pool_ref.state_mu.lock().unwrap_or_else(|e| e.into_inner());
        state_guard.generation = state_guard.generation.wrapping_add(1);
        state_guard.job = Some(job_ptr);
        pool_ref.state_cv.notify_all();
    }

    run_job_loop(pool_ref, &job);

    {
        let mut done_guard = pool_ref.done_mu.lock().unwrap_or_else(|e| e.into_inner());
        while job.remaining.load(Ordering::Acquire) > 0 {
            done_guard = pool_ref
                .done_cv
                .wait(done_guard)
                .unwrap_or_else(|e| e.into_inner());
        }
    }

    {
        let mut state_guard = pool_ref.state_mu.lock().unwrap_or_else(|e| e.into_inner());
        state_guard.job = None;
        while state_guard.active_workers > 0 {
            state_guard = pool_ref
                .workers_done_cv
                .wait(state_guard)
                .unwrap_or_else(|e| e.into_inner());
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
    let target_tasks = (total_threads * 2).min(max_chunks).max(1);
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
    let target_tasks = (total_threads * 2).min(max_chunks).max(1);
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
