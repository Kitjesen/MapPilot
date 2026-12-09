//! Lightweight process memory (RSS) and Zenoh SHM publisher telemetry helpers.
//!
//! Zero external crate dependencies; safe `/proc/self/status` parsing on Linux
//! and standard Win32 `K32GetProcessMemoryInfo` on Windows.

use crate::session::PublisherStats;

/// Returns current process Resident Set Size (RSS / working set) in bytes, if supported.
pub fn process_rss_bytes() -> Option<u64> {
    #[cfg(target_os = "linux")]
    {
        let status = std::fs::read_to_string("/proc/self/status").ok()?;
        for line in status.lines() {
            if let Some(rest) = line.strip_prefix("VmRSS:") {
                let kb = rest.split_whitespace().next()?.parse::<u64>().ok()?;
                return Some(kb.saturating_mul(1024));
            }
        }
        None
    }

    #[cfg(windows)]
    {
        #[repr(C)]
        #[allow(non_snake_case)]
        struct ProcessMemoryCounters {
            cb: u32,
            PageFaultCount: u32,
            PeakWorkingSetSize: usize,
            WorkingSetSize: usize,
            QuotaPeakPagedPoolUsage: usize,
            QuotaPagedPoolUsage: usize,
            QuotaPeakNonPagedPoolUsage: usize,
            QuotaNonPagedPoolUsage: usize,
            PagefileUsage: usize,
            PeakPagefileUsage: usize,
        }

        extern "system" {
            fn GetCurrentProcess() -> isize;
            fn K32GetProcessMemoryInfo(
                process: isize,
                ppsmem_counters: *mut ProcessMemoryCounters,
                cb: u32,
            ) -> i32;
        }

        let mut counters = ProcessMemoryCounters {
            cb: std::mem::size_of::<ProcessMemoryCounters>() as u32,
            PageFaultCount: 0,
            PeakWorkingSetSize: 0,
            WorkingSetSize: 0,
            QuotaPeakPagedPoolUsage: 0,
            QuotaPagedPoolUsage: 0,
            QuotaPeakNonPagedPoolUsage: 0,
            QuotaNonPagedPoolUsage: 0,
            PagefileUsage: 0,
            PeakPagefileUsage: 0,
        };
        let ok = unsafe {
            K32GetProcessMemoryInfo(GetCurrentProcess(), &mut counters, counters.cb)
        };
        if ok != 0 {
            Some(counters.WorkingSetSize as u64)
        } else {
            None
        }
    }

    #[cfg(not(any(target_os = "linux", windows)))]
    {
        None
    }
}

/// Aggregates `PublisherStats` across multiple publishers within a daemon.
pub fn sum_publisher_stats(items: &[PublisherStats]) -> PublisherStats {
    let mut total = PublisherStats::default();
    for s in items {
        total.published = total.published.saturating_add(s.published);
        total.shm_published = total.shm_published.saturating_add(s.shm_published);
        total.heap_fallback = total.heap_fallback.saturating_add(s.heap_fallback);
        total.shm_alloc_failed = total.shm_alloc_failed.saturating_add(s.shm_alloc_failed);
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn process_rss_reports_nonzero_on_supported_os() {
        #[cfg(any(target_os = "linux", windows))]
        {
            let rss = process_rss_bytes().expect("RSS should be readable on Linux/Windows");
            assert!(rss > 1024 * 64, "unexpectedly tiny RSS: {rss}");
        }
    }

    #[test]
    fn sum_publisher_stats_accumulates_all_fields() {
        let a = PublisherStats {
            published: 10,
            shm_published: 8,
            heap_fallback: 2,
            shm_alloc_failed: 1,
        };
        let b = PublisherStats {
            published: 5,
            shm_published: 4,
            heap_fallback: 1,
            shm_alloc_failed: 2,
        };
        let total = sum_publisher_stats(&[a, b]);
        assert_eq!(total.published, 15);
        assert_eq!(total.shm_published, 12);
        assert_eq!(total.heap_fallback, 3);
        assert_eq!(total.shm_alloc_failed, 3);
    }
}
