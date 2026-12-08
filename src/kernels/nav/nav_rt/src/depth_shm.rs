//! Self-contained read-only `LTCSHM01` POSIX shared-memory reader for depth frames.
//!
//! Matches `src/kernels/media/camera_rt/src/shm.rs` and `src/runtime/transport/camera_shm.py`
//! byte-for-byte without pulling C++ video encoder build dependencies into `lingtu_nav_rt`.

use std::mem::{offset_of, size_of};
use std::ptr::{self, addr_of};
use std::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};

use crate::depth_supplement::{DepthFrame, DepthIntrinsics};

pub const SHM_MAGIC: [u8; 8] = *b"LTCSHM01";
pub const SHM_SCHEMA_VERSION: u16 = 1;
pub const STREAM_KIND_DEPTH: u16 = 3;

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

fn valid_depth_layout(encoding: &str, slot: &SlotHeader) -> bool {
    let bpp = match encoding {
        "16UC1" | "mono16" => 2usize,
        "32FC1" => 4usize,
        _ => return false,
    };
    let Some(min_stride) = (slot.width as usize).checked_mul(bpp) else {
        return false;
    };
    slot.width >= 3
        && slot.height >= 3
        && (slot.stride as usize) >= min_stride
        && (slot.stride as usize).checked_mul(slot.height as usize) == Some(slot.payload_size as usize)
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

#[derive(Default)]
pub struct RingDepthReaderCore {
    last_generation: u64,
    last_sequence: u64,
}

impl RingDepthReaderCore {
    pub fn new() -> Self {
        Self::default()
    }

    /// Read the newest unseen depth frame from a mapped `LTCSHM01` region if consistent.
    ///
    /// # Safety
    /// `base` must be readable for `mapping_size` bytes.
    pub unsafe fn read_latest(
        &mut self,
        base: *const u8,
        mapping_size: usize,
        now_ns: u64,
        max_age_ns: u64,
    ) -> Option<DepthFrame> {
        if mapping_size < size_of::<SharedHeader>() {
            return None;
        }
        let header_ptr = base as *const SharedHeader;
        let mut snapshot = ptr::read_unaligned(header_ptr);
        snapshot.published_sequence = atomic_load_u64(addr_of!((*header_ptr).published_sequence));
        snapshot.source_generation = atomic_load_u64(addr_of!((*header_ptr).source_generation));
        snapshot.active_slot = atomic_load_u32(addr_of!((*header_ptr).active_slot));
        if !valid_shared_header(&snapshot) {
            return None;
        }
        let expected_size = ring_byte_size(snapshot.slot_count as u32, snapshot.slot_capacity)?;
        if mapping_size != expected_size
            || snapshot.source_generation == 0
            || snapshot.published_sequence == 0
        {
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
        let mut slot = std::mem::zeroed::<SlotHeader>();
        let body_start = offset_of!(SlotHeader, sequence);
        let body_len = offset_of!(SlotHeader, guard_end) - body_start;
        ptr::copy_nonoverlapping(
            (slot_ptr as *const u8).add(body_start),
            (&mut slot as *mut SlotHeader as *mut u8).add(body_start),
            body_len,
        );
        let end_guard = atomic_load_u64(addr_of!((*slot_ptr).guard_end));
        if begin_guard != expected_guard
            || end_guard != expected_guard
            || (begin_guard & 1) != 0
            || slot.sequence != sequence
            || slot.schema_version != SHM_SCHEMA_VERSION
            || slot.header_size != size_of::<SlotHeader>() as u16
            || slot.stream_kind != STREAM_KIND_DEPTH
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
        if !valid_depth_layout(encoding, &slot) {
            return None;
        }
        if slot.timestamp_ns == 0
            || (max_age_ns != 0 && now_ns.saturating_sub(slot.timestamp_ns) > max_age_ns)
            || slot.timestamp_ns > now_ns.saturating_add(1_000_000_000)
        {
            return None;
        }

        let payload_len = slot.payload_size as usize;
        let payload_ptr = base.add(slot_offset + size_of::<SlotHeader>());
        let mut payload = vec![0u8; payload_len];
        if payload_len > 0 {
            ptr::copy_nonoverlapping(payload_ptr, payload.as_mut_ptr(), payload_len);
        }
        fence(Ordering::Acquire);

        let final_begin = atomic_load_u64(addr_of!((*slot_ptr).guard_begin));
        let final_end = atomic_load_u64(addr_of!((*slot_ptr).guard_end));
        let final_gen = atomic_load_u64(addr_of!((*header_ptr).source_generation));
        let final_hdr = ptr::read_unaligned(header_ptr);
        if final_begin != expected_guard
            || final_end != expected_guard
            || final_gen != snapshot.source_generation
            || final_hdr.slot_count != snapshot.slot_count
            || final_hdr.slot_capacity != snapshot.slot_capacity
        {
            return None;
        }

        self.last_generation = snapshot.source_generation;
        self.last_sequence = sequence;
        let inline_intrinsics = if slot.fx.is_finite()
            && slot.fy.is_finite()
            && slot.cx.is_finite()
            && slot.cy.is_finite()
            && slot.fx > 1.0
            && slot.fy > 1.0
        {
            Some(DepthIntrinsics {
                width: slot.width,
                height: slot.height,
                fx: slot.fx,
                fy: slot.fy,
                cx: slot.cx,
                cy: slot.cy,
                depth_scale: if slot.depth_scale.is_finite() && slot.depth_scale > 0.0 {
                    slot.depth_scale
                } else {
                    0.0
                },
            })
        } else {
            None
        };

        Some(DepthFrame {
            stamp_s: (slot.timestamp_ns as f64) * 1e-9,
            width: slot.width,
            height: slot.height,
            step: slot.stride as usize,
            encoding: encoding.to_owned(),
            data: payload,
            source: "shm",
            inline_intrinsics,
        })
    }
}

#[cfg(unix)]
mod unix_shm {
    use super::*;
    use std::ffi::CString;
    use std::io;
    use std::mem::MaybeUninit;

    pub struct DepthShmReader {
        name: CString,
        shm_path: CString,
        mapping: *mut libc::c_void,
        mapping_size: usize,
        mapped_dev: libc::dev_t,
        mapped_ino: libc::ino_t,
        core: RingDepthReaderCore,
    }

    impl DepthShmReader {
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
                core: RingDepthReaderCore::new(),
            })
        }

        pub fn read_latest(&mut self, now_ns: u64, max_age_ns: u64) -> Option<DepthFrame> {
            if !self.ensure_mapped() {
                return None;
            }
            unsafe {
                self.core
                    .read_latest(self.mapping as *const u8, self.mapping_size, now_ns, max_age_ns)
            }
        }

        fn ensure_mapped(&mut self) -> bool {
            let mut st = MaybeUninit::<libc::stat>::zeroed();
            if unsafe { libc::stat(self.shm_path.as_ptr(), st.as_mut_ptr()) } != 0 {
                let err = io::Error::last_os_error();
                if err.raw_os_error() == Some(libc::ENOENT) {
                    self.close_mapping();
                    return false;
                }
                self.close_mapping();
                return false;
            }
            let st = unsafe { st.assume_init() };
            if st.st_size < size_of::<SharedHeader>() as libc::off_t {
                self.close_mapping();
                return false;
            }
            let file_size = st.st_size as usize;
            if !self.mapping.is_null()
                && self.mapped_dev == st.st_dev
                && self.mapped_ino == st.st_ino
                && self.mapping_size == file_size
            {
                return true;
            }

            self.close_mapping();
            let fd =
                unsafe { libc::shm_open(self.name.as_ptr(), libc::O_RDONLY | libc::O_CLOEXEC, 0) };
            if fd < 0 {
                return false;
            }
            let mut fd_st = MaybeUninit::<libc::stat>::zeroed();
            if unsafe { libc::fstat(fd, fd_st.as_mut_ptr()) } != 0 {
                unsafe { libc::close(fd) };
                return false;
            }
            let fd_st = unsafe { fd_st.assume_init() };
            if fd_st.st_size < size_of::<SharedHeader>() as libc::off_t {
                unsafe { libc::close(fd) };
                return false;
            }
            let map_size = fd_st.st_size as usize;
            let mapped = unsafe {
                libc::mmap(ptr::null_mut(), map_size, libc::PROT_READ, libc::MAP_SHARED, fd, 0)
            };
            unsafe { libc::close(fd) };
            if mapped == libc::MAP_FAILED {
                return false;
            }
            self.mapping = mapped;
            self.mapping_size = map_size;
            self.mapped_dev = fd_st.st_dev;
            self.mapped_ino = fd_st.st_ino;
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
            }
        }
    }

    impl Drop for DepthShmReader {
        fn drop(&mut self) {
            self.close_mapping();
        }
    }
}

#[cfg(not(unix))]
mod non_unix_shm {
    use super::*;

    pub struct DepthShmReader;

    impl DepthShmReader {
        pub fn new(name: &str) -> Result<Self, String> {
            validate_shm_name(name)?;
            Ok(Self)
        }

        pub fn read_latest(&mut self, _now_ns: u64, _max_age_ns: u64) -> Option<DepthFrame> {
            None
        }
    }
}

#[cfg(unix)]
pub use unix_shm::DepthShmReader;
#[cfg(not(unix))]
pub use non_unix_shm::DepthShmReader;

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use std::ffi::CString;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn now_ns() -> u64 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0)
    }

    struct TempShm {
        name: CString,
        ptr: *mut u8,
        len: usize,
    }

    impl TempShm {
        fn create(name: &str, slot_count: u32, slot_capacity: u32, gen: u64) -> Self {
            let len = ring_byte_size(slot_count, slot_capacity).unwrap();
            let c_name = CString::new(name).unwrap();
            unsafe {
                libc::shm_unlink(c_name.as_ptr());
                let fd = libc::shm_open(
                    c_name.as_ptr(),
                    libc::O_CREAT | libc::O_RDWR,
                    0o600 as libc::mode_t,
                );
                assert!(fd >= 0);
                assert_eq!(libc::ftruncate(fd, len as libc::off_t), 0);
                let map = libc::mmap(
                    ptr::null_mut(),
                    len,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    fd,
                    0,
                );
                libc::close(fd);
                assert_ne!(map, libc::MAP_FAILED);
                let base = map as *mut u8;
                ptr::write_bytes(base, 0, len);
                let hdr = base as *mut SharedHeader;
                ptr::write_unaligned(
                    hdr,
                    SharedHeader {
                        magic: SHM_MAGIC,
                        schema_version: SHM_SCHEMA_VERSION,
                        header_size: size_of::<SharedHeader>() as u16,
                        slot_header_size: size_of::<SlotHeader>() as u16,
                        slot_count: slot_count as u16,
                        slot_capacity,
                        active_slot: 0,
                        flags: 0,
                        reserved0: 0,
                        published_sequence: 0,
                        created_timestamp_ns: now_ns(),
                        writer_heartbeat_ns: now_ns(),
                        source_generation: gen,
                    },
                );
                Self {
                    name: c_name,
                    ptr: base,
                    len,
                }
            }
        }

        fn write_depth(&self, seq: u64, ts_ns: u64, w: u32, h: u32, payload: &[u8], torn: bool) {
            unsafe {
                let hdr = self.ptr as *mut SharedHeader;
                let snap = ptr::read_unaligned(hdr);
                let slot_size = size_of::<SlotHeader>() + snap.slot_capacity as usize;
                let idx = ((seq - 1) % snap.slot_count as u64) as usize;
                let slot_base = self.ptr.add(size_of::<SharedHeader>() + idx * slot_size);
                let slot_ptr = slot_base as *mut SlotHeader;
                let mut enc = [0u8; 16];
                enc[..5].copy_from_slice(b"16UC1");
                let mut fid = [0u8; 64];
                fid[..12].copy_from_slice(b"camera_depth");
                let token = seq * 2;
                let s = SlotHeader {
                    guard_begin: if torn { seq * 2 + 1 } else { token },
                    sequence: seq,
                    timestamp_ns: ts_ns,
                    width: w,
                    height: h,
                    stride: w * 2,
                    payload_size: payload.len() as u32,
                    payload_capacity: snap.slot_capacity,
                    payload_crc32: 0,
                    flags: 0,
                    reserved0: 0,
                    stream_kind: STREAM_KIND_DEPTH,
                    encoding_size: 5,
                    schema_version: SHM_SCHEMA_VERSION,
                    header_size: size_of::<SlotHeader>() as u16,
                    encoding: enc,
                    frame_id: fid,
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
                };
                ptr::write_unaligned(slot_ptr, s);
                ptr::copy_nonoverlapping(
                    payload.as_ptr(),
                    slot_base.add(size_of::<SlotHeader>()),
                    payload.len(),
                );
                fence(Ordering::Release);
                (*(ptr::addr_of!((*hdr).active_slot) as *const AtomicU32))
                    .store(idx as u32, Ordering::Release);
                (*(ptr::addr_of!((*hdr).published_sequence) as *const AtomicU64))
                    .store(seq, Ordering::Release);
            }
        }
    }

    impl Drop for TempShm {
        fn drop(&mut self) {
            unsafe {
                libc::munmap(self.ptr as *mut libc::c_void, self.len);
                libc::shm_unlink(self.name.as_ptr());
            }
        }
    }

    #[test]
    fn depth_shm_roundtrip() {
        let shm_name = format!("/lt_depth_test_{}", std::process::id());
        let writer = TempShm::create(&shm_name, 2, 4096, 11);
        let mut reader = DepthShmReader::new(&shm_name).unwrap();
        let ts = now_ns();
        let payload = vec![0xE8, 0x03].repeat(12); // 4x3 uint16 (1000 mm = 1.0 m)
        writer.write_depth(1, ts, 4, 3, &payload, true);
        assert!(reader.read_latest(ts + 1_000_000, 1_000_000_000).is_none());

        writer.write_depth(2, ts + 2_000_000, 4, 3, &payload, false);
        let frame = reader
            .read_latest(ts + 5_000_000, 1_000_000_000)
            .expect("valid depth frame");
        assert_eq!(frame.width, 4);
        assert_eq!(frame.height, 3);
        assert_eq!(frame.encoding, "16UC1");
        assert_eq!(frame.source, "shm");
        assert_eq!(frame.data, payload);
        let intr = frame.inline_intrinsics.expect("inline intrinsics");
        assert!((intr.fx - 615.0).abs() < 1e-6);
        assert!((intr.depth_scale - 0.001).abs() < 1e-9);
        assert!(reader.read_latest(ts + 6_000_000, 1_000_000_000).is_none());
    }
}
