//! Read-only `LTCSHM01` POSIX shared-memory ring reader for camera/depth frames.
//!
//! Matches `src/kernels/media/camera_rt/src/shm.rs` and `src/runtime/transport/camera_shm.py`
//! byte-for-byte without pulling C++ video encoder build dependencies into navigation/perception crates.

use std::mem::{offset_of, size_of};
use std::ptr::{self, addr_of};
use std::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};

pub const SHM_MAGIC: [u8; 8] = *b"LTCSHM01";
pub const SHM_SCHEMA_VERSION: u16 = 1;
pub const STREAM_KIND_DEPTH: u16 = 3;
pub const DEFAULT_MAX_FUTURE_SKEW_NS: u64 = 1_000_000_000;

#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct SharedHeader {
    pub magic: [u8; 8],
    pub schema_version: u16,
    pub header_size: u16,
    pub slot_header_size: u16,
    pub slot_count: u16,
    pub slot_capacity: u32,
    pub active_slot: u32,
    pub flags: u32,
    pub reserved0: u32,
    pub published_sequence: u64,
    pub created_timestamp_ns: u64,
    pub writer_heartbeat_ns: u64,
    pub source_generation: u64,
}

#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct SlotHeader {
    pub guard_begin: u64,
    pub sequence: u64,
    pub timestamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub payload_size: u32,
    pub payload_capacity: u32,
    pub payload_crc32: u32,
    pub flags: u32,
    pub reserved0: u32,
    pub stream_kind: u16,
    pub encoding_size: u16,
    pub schema_version: u16,
    pub header_size: u16,
    pub encoding: [u8; 16],
    pub frame_id: [u8; 64],
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale: f64,
    pub dist_k1: f64,
    pub dist_k2: f64,
    pub dist_p1: f64,
    pub dist_p2: f64,
    pub dist_k3: f64,
    pub reserved1: [u8; 24],
    pub guard_end: u64,
}

const _: () = {
    assert!(size_of::<SharedHeader>() == 64);
    assert!(size_of::<SlotHeader>() == 256);
    assert!(offset_of!(SharedHeader, published_sequence) == 32);
    assert!(offset_of!(SharedHeader, source_generation) == 56);
    assert!(offset_of!(SlotHeader, encoding) == 64);
    assert!(offset_of!(SlotHeader, frame_id) == 80);
    assert!(offset_of!(SlotHeader, guard_end) == 248);
};

pub fn validate_shm_name(name: &str) -> Result<(), String> {
    let bytes = name.as_bytes();
    if bytes.len() < 2
        || bytes[0] != b'/'
        || bytes[1..].contains(&b'/')
        || bytes.contains(&0)
    {
        return Err("depth POSIX SHM name must have exactly one leading slash".to_owned());
    }
    Ok(())
}

pub fn ring_byte_size(slot_count: u32, slot_capacity: u32) -> Option<usize> {
    let slot_size = size_of::<SlotHeader>().checked_add(slot_capacity as usize)?;
    let slots = (slot_count as usize).checked_mul(slot_size)?;
    size_of::<SharedHeader>().checked_add(slots)
}

fn valid_shared_header(header: &SharedHeader) -> bool {
    header.magic == SHM_MAGIC
        && header.schema_version == SHM_SCHEMA_VERSION
        && header.header_size == size_of::<SharedHeader>() as u16
        && header.slot_header_size == size_of::<SlotHeader>() as u16
        && header.slot_count >= 2
        && header.slot_capacity > 0
        && header.active_slot < header.slot_count as u32
}

// Slot capacity is an arbitrary byte count, so later slots' atomic fields can be unaligned.
#[inline]
unsafe fn atomic_load_u64(ptr: *const u64) -> u64 {
    if (ptr as usize).is_multiple_of(std::mem::align_of::<AtomicU64>()) {
        (*(ptr as *const AtomicU64)).load(Ordering::Acquire)
    } else {
        let v = ptr::read_unaligned(ptr);
        fence(Ordering::Acquire);
        v
    }
}

#[inline]
unsafe fn atomic_load_u32(ptr: *const u32) -> u32 {
    if (ptr as usize).is_multiple_of(std::mem::align_of::<AtomicU32>()) {
        (*(ptr as *const AtomicU32)).load(Ordering::Acquire)
    } else {
        let v = ptr::read_unaligned(ptr);
        fence(Ordering::Acquire);
        v
    }
}

pub struct CameraShmFrame {
    pub sequence: u64,
    pub source_generation: u64,
    pub slot: SlotHeader,
    pub encoding: String,
    pub payload: Vec<u8>,
}

/// Borrowed view of a validated `LTCSHM01` frame backed by `RingFrameReaderCore`'s scratch buffer.
pub struct CameraShmFrameRef<'a> {
    pub sequence: u64,
    pub source_generation: u64,
    pub slot: &'a SlotHeader,
    pub encoding: &'a str,
    pub payload: &'a [u8],
}

#[derive(Default)]
pub struct RingFrameReaderCore {
    last_generation: u64,
    last_sequence: u64,
    scratch: Vec<u8>,
}

impl RingFrameReaderCore {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn scratch_capacity(&self) -> usize {
        self.scratch.capacity()
    }

    /// Read the newest unseen frame of `expected_stream_kind` from a mapped `LTCSHM01` region.
    ///
    /// # Safety
    /// `base` must be readable for `mapping_size` bytes.
    pub unsafe fn read_latest(
        &mut self,
        base: *const u8,
        mapping_size: usize,
        expected_stream_kind: u16,
        now_ns: u64,
        max_age_ns: u64,
        accept_layout: impl FnOnce(&str, &SlotHeader) -> bool,
    ) -> Option<CameraShmFrame> {
        self.read_latest_with(
            base,
            mapping_size,
            expected_stream_kind,
            now_ns,
            max_age_ns,
            DEFAULT_MAX_FUTURE_SKEW_NS,
            accept_layout,
            |frame| {
                Some(CameraShmFrame {
                    sequence: frame.sequence,
                    source_generation: frame.source_generation,
                    slot: *frame.slot,
                    encoding: frame.encoding.to_owned(),
                    payload: frame.payload.to_vec(),
                })
            },
        )
    }

    /// Read the newest unseen frame into the internal reusable scratch buffer and decode it
    /// without allocating a per-frame payload `Vec`.
    ///
    /// `decode` runs only after the post-copy seqlock check succeeds; returning `None` leaves
    /// `last_generation` and `last_sequence` unchanged.
    ///
    /// # Safety
    /// `base` must be readable for `mapping_size` bytes.
    #[allow(clippy::too_many_arguments)]
    pub unsafe fn read_latest_with<T>(
        &mut self,
        base: *const u8,
        mapping_size: usize,
        expected_stream_kind: u16,
        now_ns: u64,
        max_age_ns: u64,
        max_future_skew_ns: u64,
        accept_layout: impl FnOnce(&str, &SlotHeader) -> bool,
        decode: impl FnOnce(CameraShmFrameRef<'_>) -> Option<T>,
    ) -> Option<T> {
        if base.is_null() || mapping_size < size_of::<SharedHeader>() {
            return None;
        }
        let header_ptr = base as *const SharedHeader;
        let source_generation = atomic_load_u64(addr_of!((*header_ptr).source_generation));
        let published_sequence = atomic_load_u64(addr_of!((*header_ptr).published_sequence));
        let active_slot = atomic_load_u32(addr_of!((*header_ptr).active_slot));
        fence(Ordering::Acquire);
        let mut snapshot = ptr::read_unaligned(header_ptr);
        snapshot.source_generation = source_generation;
        snapshot.published_sequence = published_sequence;
        snapshot.active_slot = active_slot;
        if !valid_shared_header(&snapshot) {
            return None;
        }
        let expected_size = ring_byte_size(snapshot.slot_count as u32, snapshot.slot_capacity)?;
        if mapping_size < expected_size || snapshot.published_sequence == 0 {
            return None;
        }
        if snapshot.source_generation == self.last_generation
            && snapshot.published_sequence <= self.last_sequence
        {
            return None;
        }

        let sequence = snapshot.published_sequence;
        if sequence > u64::MAX / 2 {
            return None;
        }
        let slot_size = size_of::<SlotHeader>() + snapshot.slot_capacity as usize;
        let slot_index = ((sequence - 1) % snapshot.slot_count as u64) as usize;
        let slot_offset = size_of::<SharedHeader>() + slot_index * slot_size;
        let slot_ptr = base.add(slot_offset) as *const SlotHeader;

        let expected_guard = sequence * 2;
        let begin_guard = atomic_load_u64(addr_of!((*slot_ptr).guard_begin));
        fence(Ordering::Acquire);
        let mut slot = std::mem::zeroed::<SlotHeader>();
        let body_start = offset_of!(SlotHeader, sequence);
        let body_len = offset_of!(SlotHeader, guard_end) - body_start;
        ptr::copy_nonoverlapping(
            (slot_ptr as *const u8).add(body_start),
            (&mut slot as *mut SlotHeader as *mut u8).add(body_start),
            body_len,
        );
        fence(Ordering::Acquire);
        let end_guard = atomic_load_u64(addr_of!((*slot_ptr).guard_end));
        if begin_guard != expected_guard
            || end_guard != expected_guard
            || (begin_guard & 1) != 0
            || slot.sequence != sequence
            || slot.schema_version != SHM_SCHEMA_VERSION
            || slot.header_size != size_of::<SlotHeader>() as u16
            || slot.stream_kind != expected_stream_kind
            || slot.payload_capacity != snapshot.slot_capacity
            || slot.payload_size > snapshot.slot_capacity
        {
            return None;
        }

        let enc_len = slot.encoding_size as usize;
        if enc_len == 0 || enc_len >= slot.encoding.len() || slot.encoding[enc_len] != 0 {
            return None;
        }
        let encoding = std::str::from_utf8(&slot.encoding[..enc_len]).ok()?;
        if !accept_layout(encoding, &slot) {
            return None;
        }
        if slot.timestamp_ns == 0
            || slot.timestamp_ns > now_ns.saturating_add(max_future_skew_ns)
            || (max_age_ns != 0 && now_ns.saturating_sub(slot.timestamp_ns) > max_age_ns)
        {
            return None;
        }

        let payload_len = slot.payload_size as usize;
        let payload_ptr = base.add(slot_offset + size_of::<SlotHeader>());
        self.scratch.resize(payload_len, 0);
        if payload_len > 0 {
            ptr::copy_nonoverlapping(payload_ptr, self.scratch.as_mut_ptr(), payload_len);
        }
        fence(Ordering::Acquire);

        let final_begin = atomic_load_u64(addr_of!((*slot_ptr).guard_begin));
        let final_end = atomic_load_u64(addr_of!((*slot_ptr).guard_end));
        let final_gen = atomic_load_u64(addr_of!((*header_ptr).source_generation));
        let final_hdr = ptr::read_unaligned(header_ptr);
        if final_begin != expected_guard
            || final_end != expected_guard
            || final_gen != snapshot.source_generation
            || final_hdr.magic != SHM_MAGIC
            || final_hdr.schema_version != SHM_SCHEMA_VERSION
            || final_hdr.header_size != size_of::<SharedHeader>() as u16
            || final_hdr.slot_header_size != size_of::<SlotHeader>() as u16
            || final_hdr.slot_count != snapshot.slot_count
            || final_hdr.slot_capacity != snapshot.slot_capacity
        {
            return None;
        }

        let decoded = decode(CameraShmFrameRef {
            sequence,
            source_generation: snapshot.source_generation,
            slot: &slot,
            encoding,
            payload: &self.scratch,
        })?;
        self.last_generation = snapshot.source_generation;
        self.last_sequence = sequence;
        Some(decoded)
    }
}

#[cfg(unix)]
mod unix_shm {
    use super::*;
    use std::ffi::CString;
    use std::mem::MaybeUninit;
    use std::time::{Duration, Instant};

    const STAT_RECHECK_INTERVAL: Duration = Duration::from_millis(500);

    pub struct CameraShmReader {
        name: CString,
        shm_path: CString,
        mapping: *mut libc::c_void,
        mapping_size: usize,
        mapped_dev: libc::dev_t,
        mapped_ino: libc::ino_t,
        mapped_generation: u64,
        last_stat_at: Option<Instant>,
        last_fresh_at: Option<Instant>,
        core: RingFrameReaderCore,
    }

    unsafe impl Send for CameraShmReader {}

    impl CameraShmReader {
        pub fn new(name: &str) -> Result<Self, String> {
            validate_shm_name(name)?;
            let c_name = CString::new(name).map_err(|_| "invalid depth SHM name".to_owned())?;
            let shm_path = CString::new(format!("/dev/shm{name}"))
                .map_err(|_| "invalid depth SHM path".to_owned())?;
            Ok(Self {
                name: c_name,
                shm_path,
                mapping: ptr::null_mut(),
                mapping_size: 0,
                mapped_dev: 0,
                mapped_ino: 0,
                mapped_generation: 0,
                last_stat_at: None,
                last_fresh_at: None,
                core: RingFrameReaderCore::new(),
            })
        }

        pub fn read_latest(
            &mut self,
            expected_stream_kind: u16,
            now_ns: u64,
            max_age_ns: u64,
            accept_layout: impl FnOnce(&str, &SlotHeader) -> bool,
        ) -> Option<CameraShmFrame> {
            self.read_latest_with(
                expected_stream_kind,
                now_ns,
                max_age_ns,
                DEFAULT_MAX_FUTURE_SKEW_NS,
                accept_layout,
                |frame| {
                    Some(CameraShmFrame {
                        sequence: frame.sequence,
                        source_generation: frame.source_generation,
                        slot: *frame.slot,
                        encoding: frame.encoding.to_owned(),
                        payload: frame.payload.to_vec(),
                    })
                },
            )
        }

        #[allow(clippy::too_many_arguments)]
        pub fn read_latest_with<T>(
            &mut self,
            expected_stream_kind: u16,
            now_ns: u64,
            max_age_ns: u64,
            max_future_skew_ns: u64,
            accept_layout: impl FnOnce(&str, &SlotHeader) -> bool,
            decode: impl FnOnce(CameraShmFrameRef<'_>) -> Option<T>,
        ) -> Option<T> {
            if !self.ensure_mapped() {
                return None;
            }
            let mut decoded_gen = None;
            let sample = unsafe {
                self.core.read_latest_with(
                    self.mapping.cast(),
                    self.mapping_size,
                    expected_stream_kind,
                    now_ns,
                    max_age_ns,
                    max_future_skew_ns,
                    accept_layout,
                    |frame| {
                        let source_gen = frame.source_generation;
                        let out = decode(frame)?;
                        decoded_gen = Some(source_gen);
                        Some(out)
                    },
                )
            };
            if let Some(source_gen) = decoded_gen {
                self.mapped_generation = source_gen;
                self.last_fresh_at = Some(Instant::now());
            }
            sample
        }

        fn ensure_mapped(&mut self) -> bool {
            if !self.mapping.is_null() {
                let cur_gen = unsafe {
                    let header_ptr = self.mapping.cast::<SharedHeader>();
                    atomic_load_u64(addr_of!((*header_ptr).source_generation))
                };
                let stat_recent = self
                    .last_stat_at
                    .is_some_and(|t| t.elapsed() < STAT_RECHECK_INTERVAL);
                let gen_fresh = cur_gen == self.mapped_generation
                    && self
                        .last_fresh_at
                        .is_some_and(|t| t.elapsed() < STAT_RECHECK_INTERVAL);
                if stat_recent && gen_fresh {
                    return true;
                }
            }
            let mut st = MaybeUninit::<libc::stat>::zeroed();
            if unsafe { libc::stat(self.shm_path.as_ptr(), st.as_mut_ptr()) } != 0 {
                self.close_mapping();
                return false;
            }
            let st = unsafe { st.assume_init() };
            if st.st_size < size_of::<SharedHeader>() as libc::off_t {
                self.close_mapping();
                return false;
            }
            let file_size = st.st_size as usize;
            let now = Instant::now();
            if !self.mapping.is_null()
                && self.mapped_dev == st.st_dev
                && self.mapped_ino == st.st_ino
                && self.mapping_size == file_size
            {
                self.last_stat_at = Some(now);
                return true;
            }
            self.close_mapping();
            let fd =
                unsafe { libc::shm_open(self.name.as_ptr(), libc::O_RDONLY | libc::O_CLOEXEC, 0) };
            if fd < 0 {
                return false;
            }
            let mut fd_st = MaybeUninit::<libc::stat>::zeroed();
            let ok = unsafe { libc::fstat(fd, fd_st.as_mut_ptr()) } == 0;
            let fd_st = unsafe { fd_st.assume_init() };
            if !ok || fd_st.st_size < size_of::<SharedHeader>() as libc::off_t {
                unsafe { libc::close(fd) };
                return false;
            }
            let map_size = fd_st.st_size as usize;
            let mapped = unsafe {
                libc::mmap(
                    ptr::null_mut(),
                    map_size,
                    libc::PROT_READ,
                    libc::MAP_SHARED,
                    fd,
                    0,
                )
            };
            unsafe { libc::close(fd) };
            if mapped == libc::MAP_FAILED {
                return false;
            }
            self.mapping = mapped;
            self.mapping_size = map_size;
            self.mapped_dev = fd_st.st_dev;
            self.mapped_ino = fd_st.st_ino;
            self.mapped_generation = 0;
            self.last_stat_at = Some(now);
            self.last_fresh_at = None;
            true
        }

        fn close_mapping(&mut self) {
            if !self.mapping.is_null() {
                unsafe {
                    libc::munmap(self.mapping, self.mapping_size);
                }
                self.mapping = ptr::null_mut();
                self.mapping_size = 0;
                self.mapped_dev = 0;
                self.mapped_ino = 0;
                self.mapped_generation = 0;
                self.last_stat_at = None;
                self.last_fresh_at = None;
            }
        }
    }

    impl Drop for CameraShmReader {
        fn drop(&mut self) {
            self.close_mapping();
        }
    }
}

#[cfg(not(unix))]
mod non_unix_shm {
    use super::*;

    pub struct CameraShmReader;

    impl CameraShmReader {
        pub fn new(name: &str) -> Result<Self, String> {
            validate_shm_name(name)?;
            Ok(Self)
        }

        pub fn read_latest(
            &mut self,
            _expected_stream_kind: u16,
            _now_ns: u64,
            _max_age_ns: u64,
            _accept_layout: impl FnOnce(&str, &SlotHeader) -> bool,
        ) -> Option<CameraShmFrame> {
            None
        }

        #[allow(clippy::too_many_arguments)]
        pub fn read_latest_with<T>(
            &mut self,
            _expected_stream_kind: u16,
            _now_ns: u64,
            _max_age_ns: u64,
            _max_future_skew_ns: u64,
            _accept_layout: impl FnOnce(&str, &SlotHeader) -> bool,
            _decode: impl FnOnce(CameraShmFrameRef<'_>) -> Option<T>,
        ) -> Option<T> {
            None
        }
    }
}

#[cfg(not(unix))]
pub use non_unix_shm::CameraShmReader;
#[cfg(unix)]
pub use unix_shm::CameraShmReader;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ring_reader_roundtrip_and_torn_guard() {
        assert!(validate_shm_name("/lt_cam_depth").is_ok());
        assert!(validate_shm_name("no_slash").is_err());
        assert!(validate_shm_name("/a/b").is_err());

        #[repr(align(64))]
        struct Buf([u8; 1024]);
        let mut buf = Buf([0; 1024]);
        let slot_cap = 32u32;
        let len = ring_byte_size(2, slot_cap).unwrap();
        let base = buf.0.as_mut_ptr();
        let hdr = base as *mut SharedHeader;
        unsafe {
            ptr::write_unaligned(
                hdr,
                SharedHeader {
                    magic: SHM_MAGIC,
                    schema_version: SHM_SCHEMA_VERSION,
                    header_size: size_of::<SharedHeader>() as u16,
                    slot_header_size: size_of::<SlotHeader>() as u16,
                    slot_count: 2,
                    slot_capacity: slot_cap,
                    active_slot: 0,
                    flags: 0,
                    reserved0: 0,
                    published_sequence: 0,
                    created_timestamp_ns: 1,
                    writer_heartbeat_ns: 1,
                    source_generation: 7,
                },
            );
        }
        let payload = [0xE8u8, 0x03].repeat(12); // 4x3 uint16
        let write_slot = |seq: u64, ts_ns: u64, torn: bool| unsafe {
            let slot_size = size_of::<SlotHeader>() + slot_cap as usize;
            let idx = ((seq - 1) % 2) as usize;
            let slot_base = base.add(size_of::<SharedHeader>() + idx * slot_size);
            let mut enc = [0u8; 16];
            enc[..5].copy_from_slice(b"16UC1");
            let token = seq * 2;
            ptr::write_unaligned(
                slot_base as *mut SlotHeader,
                SlotHeader {
                    guard_begin: if torn { token + 1 } else { token },
                    sequence: seq,
                    timestamp_ns: ts_ns,
                    width: 4,
                    height: 3,
                    stride: 8,
                    payload_size: payload.len() as u32,
                    payload_capacity: slot_cap,
                    payload_crc32: 0,
                    flags: 0,
                    reserved0: 0,
                    stream_kind: STREAM_KIND_DEPTH,
                    encoding_size: 5,
                    schema_version: SHM_SCHEMA_VERSION,
                    header_size: size_of::<SlotHeader>() as u16,
                    encoding: enc,
                    frame_id: [0u8; 64],
                    fx: 615.0,
                    fy: 615.0,
                    cx: 320.0,
                    cy: 240.0,
                    depth_scale: 0.001,
                    dist_k1: 0.0,
                    dist_k2: 0.0,
                    dist_p1: 0.0,
                    dist_p2: 0.0,
                    dist_k3: 0.0,
                    reserved1: [0u8; 24],
                    guard_end: if torn { 0 } else { token },
                },
            );
            ptr::copy_nonoverlapping(
                payload.as_ptr(),
                slot_base.add(size_of::<SlotHeader>()),
                payload.len(),
            );
            fence(Ordering::Release);
            (*(addr_of!((*hdr).active_slot) as *const AtomicU32))
                .store(idx as u32, Ordering::Release);
            (*(addr_of!((*hdr).published_sequence) as *const AtomicU64))
                .store(seq, Ordering::Release);
        };

        let mut reader = RingFrameReaderCore::new();
        write_slot(1, 10_000_000, true);
        assert!(
            unsafe {
                reader.read_latest(base, len, STREAM_KIND_DEPTH, 11_000_000, 1_000_000_000, |_, _| true)
            }
            .is_none()
        );
        write_slot(2, 12_000_000, false);
        let f = unsafe {
            reader.read_latest(base, len, STREAM_KIND_DEPTH, 15_000_000, 1_000_000_000, |_, _| true)
        }
        .unwrap();
        assert_eq!((f.source_generation, f.sequence, f.encoding.as_str()), (7, 2, "16UC1"));
        assert_eq!(f.payload, payload);
        assert!(
            unsafe {
                reader.read_latest(base, len, STREAM_KIND_DEPTH, 16_000_000, 1_000_000_000, |_, _| true)
            }
            .is_none()
        );

        // Strict future skew (0) rejects future timestamps without advancing sequence;
        // default read_latest keeps 1 s future tolerance for nav_sensors.
        write_slot(3, 20_000_000, false);
        let cap_before = reader.scratch_capacity();
        assert!(cap_before >= payload.len());
        assert!(
            unsafe {
                reader.read_latest_with(
                    base,
                    len,
                    STREAM_KIND_DEPTH,
                    19_999_999,
                    1_000_000_000,
                    0,
                    |_, _| true,
                    |fr| Some(fr.sequence),
                )
            }
            .is_none()
        );
        let seq = unsafe {
            reader.read_latest_with(
                base,
                len,
                STREAM_KIND_DEPTH,
                20_000_000,
                1_000_000_000,
                0,
                |_, _| true,
                |fr| Some((fr.sequence, fr.payload.len())),
            )
        }
        .unwrap();
        assert_eq!(seq, (3, payload.len()));
        assert_eq!(reader.scratch_capacity(), cap_before);

        write_slot(4, 30_000_000, false);
        let skewed = unsafe {
            reader.read_latest(base, len, STREAM_KIND_DEPTH, 29_500_000, 1_000_000_000, |_, _| true)
        }
        .unwrap();
        assert_eq!(skewed.sequence, 4);
    }
}
