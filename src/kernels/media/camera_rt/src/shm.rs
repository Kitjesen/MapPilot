//! Versioned `LTCSHM01` POSIX shared-memory camera frame ring (writer + color reader).
//!
//! Layout matches `src/runtime/transport/camera_shm.py` and
//! `src/kernels/recording/recording_cli/src/camera_linux.rs` byte-for-byte.

use std::mem::{offset_of, size_of};
use std::ptr::{self, addr_of, addr_of_mut};
use std::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

pub const SHM_MAGIC: [u8; 8] = *b"LTCSHM01";
pub const SHM_SCHEMA_VERSION: u16 = 1;
pub const DEFAULT_SLOT_COUNT: u32 = 2;
pub const DEFAULT_SLOT_CAPACITY: u32 = 8 * 1024 * 1024;
pub const FLAG_UPRIGHT: u32 = 1 << 0;

#[repr(u16)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamKind {
    Info = 1,
    Color = 2,
    Depth = 3,
}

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

#[derive(Debug, Clone)]
pub struct FrameMetadata<'a> {
    pub stream_kind: StreamKind,
    pub timestamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub encoding: &'a str,
    pub frame_id: &'a str,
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
    pub flags: u32,
}

impl Default for FrameMetadata<'static> {
    fn default() -> Self {
        Self {
            stream_kind: StreamKind::Color,
            timestamp_ns: 0,
            width: 0,
            height: 0,
            stride: 0,
            encoding: "",
            frame_id: "",
            fx: 0.0,
            fy: 0.0,
            cx: 0.0,
            cy: 0.0,
            depth_scale: 0.001,
            dist_k1: 0.0,
            dist_k2: 0.0,
            dist_p1: 0.0,
            dist_p2: 0.0,
            dist_k3: 0.0,
            flags: 0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct WriterConfig {
    pub name: String,
    pub slot_count: u32,
    pub slot_capacity: u32,
    pub permissions: u32,
    pub unlink_on_destroy: bool,
    pub source_generation: u64,
}

impl Default for WriterConfig {
    fn default() -> Self {
        Self {
            name: String::new(),
            slot_count: DEFAULT_SLOT_COUNT,
            slot_capacity: DEFAULT_SLOT_CAPACITY,
            permissions: 0o660,
            unlink_on_destroy: false,
            source_generation: 0,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct ColorFrame {
    pub source_generation: u64,
    pub sequence: u64,
    pub timestamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub flags: u32,
    pub encoding: String,
    pub frame_id: String,
    pub payload: Vec<u8>,
}

impl ColorFrame {
    pub fn upright(&self) -> bool {
        (self.flags & FLAG_UPRIGHT) != 0
    }
}

pub fn unix_time_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

pub fn validate_shm_name(name: &str) -> Result<(), String> {
    let bytes = name.as_bytes();
    if bytes.len() < 2
        || bytes[0] != b'/'
        || bytes[1..].contains(&b'/')
        || bytes.contains(&0)
    {
        return Err("camera POSIX SHM name must have exactly one leading slash".to_owned());
    }
    Ok(())
}

pub fn validate_writer_config(cfg: &WriterConfig) -> Result<usize, String> {
    validate_shm_name(&cfg.name)?;
    if cfg.slot_count < 2 || cfg.slot_count > u16::MAX as u32 {
        return Err("camera SHM slot_count must be in [2, 65535]".to_owned());
    }
    if cfg.slot_capacity == 0 {
        return Err("camera SHM slot_capacity must be positive".to_owned());
    }
    ring_byte_size(cfg.slot_count, cfg.slot_capacity)
        .ok_or_else(|| "camera SHM mapping size overflow".to_owned())
}

pub fn ring_byte_size(slot_count: u32, slot_capacity: u32) -> Option<usize> {
    let slot_size = size_of::<SlotHeader>().checked_add(slot_capacity as usize)?;
    let slots = (slot_count as usize).checked_mul(slot_size)?;
    size_of::<SharedHeader>().checked_add(slots)
}

fn bytes_per_pixel(encoding: &str) -> u32 {
    match encoding {
        "rgb8" | "bgr8" => 3,
        "rgba8" | "32FC1" => 4,
        "16UC1" => 2,
        "mono8" | "8UC1" => 1,
        _ => 0,
    }
}

pub fn validate_frame(
    metadata: &FrameMetadata<'_>,
    payload_size: usize,
    slot_capacity: u32,
) -> Result<(), String> {
    if metadata.encoding.len() > 15 || metadata.frame_id.len() > 63 {
        return Err("camera SHM encoding or frame_id is too long".to_owned());
    }
    if payload_size > slot_capacity as usize || payload_size > u32::MAX as usize {
        return Err("camera SHM payload exceeds slot capacity".to_owned());
    }
    if metadata.stream_kind == StreamKind::Info {
        if metadata.width == 0 || metadata.height == 0 || metadata.stride != 0 || payload_size != 0
        {
            return Err("camera info SHM frame geometry is invalid".to_owned());
        }
        return Ok(());
    }
    if metadata.encoding == "nv12" {
        let valid = metadata.width > 0
            && metadata.height > 0
            && (metadata.width & 1) == 0
            && (metadata.height & 1) == 0
            && metadata.stride >= metadata.width
            && (metadata.stride as usize)
                .checked_mul(metadata.height as usize + (metadata.height / 2) as usize)
                == Some(payload_size);
        if !valid {
            return Err("camera NV12 SHM layout or stride is invalid".to_owned());
        }
        return Ok(());
    }
    if metadata.width == 0
        || metadata.height == 0
        || metadata.stride == 0
        || (metadata.stride as usize).checked_mul(metadata.height as usize) != Some(payload_size)
    {
        return Err("camera image SHM payload must equal stride * height".to_owned());
    }
    let bpp = bytes_per_pixel(metadata.encoding);
    if bpp == 0
        || metadata
            .width
            .checked_mul(bpp)
            .map(|min| metadata.stride < min)
            .unwrap_or(true)
    {
        return Err("camera image SHM encoding or stride is invalid".to_owned());
    }
    Ok(())
}

fn valid_color_layout(encoding: &str, slot: &SlotHeader) -> bool {
    if slot.width == 0 || slot.height == 0 || slot.stride == 0 {
        return false;
    }
    if encoding == "nv12" {
        if (slot.width & 1) != 0 || (slot.height & 1) != 0 || slot.stride < slot.width {
            return false;
        }
        let total_rows = slot.height as usize + (slot.height / 2) as usize;
        return (slot.stride as usize).checked_mul(total_rows) == Some(slot.payload_size as usize);
    }
    if encoding != "rgb8" && encoding != "bgr8" {
        return false;
    }
    slot.width
        .checked_mul(3)
        .map(|min| slot.stride >= min)
        .unwrap_or(false)
        && (slot.stride as usize).checked_mul(slot.height as usize)
            == Some(slot.payload_size as usize)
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

fn copy_fixed<const N: usize>(src: &str) -> [u8; N] {
    let mut dst = [0u8; N];
    let bytes = src.as_bytes();
    let len = bytes.len().min(N - 1);
    dst[..len].copy_from_slice(&bytes[..len]);
    dst
}

#[inline]
unsafe fn atomic_store_u64(ptr: *mut u64, value: u64) {
    if (ptr as usize) % std::mem::align_of::<AtomicU64>() == 0 {
        (*(ptr as *const AtomicU64)).store(value, Ordering::Release);
    } else {
        fence(Ordering::Release);
        ptr::write_unaligned(ptr, value);
    }
}

#[inline]
unsafe fn atomic_store_u32(ptr: *mut u32, value: u32) {
    if (ptr as usize) % std::mem::align_of::<AtomicU32>() == 0 {
        (*(ptr as *const AtomicU32)).store(value, Ordering::Release);
    } else {
        fence(Ordering::Release);
        ptr::write_unaligned(ptr, value);
    }
}

#[inline]
unsafe fn atomic_load_u64(ptr: *const u64) -> u64 {
    if (ptr as usize) % std::mem::align_of::<AtomicU64>() == 0 {
        (*(ptr as *const AtomicU64)).load(Ordering::Acquire)
    } else {
        let v = ptr::read_unaligned(ptr);
        fence(Ordering::Acquire);
        v
    }
}

#[inline]
unsafe fn atomic_load_u32(ptr: *const u32) -> u32 {
    if (ptr as usize) % std::mem::align_of::<AtomicU32>() == 0 {
        (*(ptr as *const AtomicU32)).load(Ordering::Acquire)
    } else {
        let v = ptr::read_unaligned(ptr);
        fence(Ordering::Acquire);
        v
    }
}

/// Core seqlock writer operating over a mapped (or in-memory) `LTCSHM01` byte region.
pub struct RingWriterCore {
    slot_count: u32,
    slot_capacity: u32,
    source_generation: u64,
    last_sequence: u64,
}

impl RingWriterCore {
    /// Initialize or reuse the superblock header inside `region` (exact C++ `FrameWriter::open` semantics).
    ///
    /// # Safety
    /// `base` must point to a valid read/write allocation of at least `len` bytes matching
    /// `ring_byte_size(slot_count, slot_capacity)`.
    pub unsafe fn init(
        base: *mut u8,
        len: usize,
        slot_count: u32,
        slot_capacity: u32,
        source_generation: u64,
    ) -> Result<Self, String> {
        let expected = ring_byte_size(slot_count, slot_capacity)
            .ok_or_else(|| "camera SHM mapping size overflow".to_owned())?;
        if len < expected {
            return Err("camera SHM region smaller than declared ring".to_owned());
        }
        let header_ptr = base as *mut SharedHeader;
        let existing = ptr::read_unaligned(header_ptr);
        let compatible = existing.magic == SHM_MAGIC
            && existing.schema_version == SHM_SCHEMA_VERSION
            && existing.header_size == size_of::<SharedHeader>() as u16
            && existing.slot_header_size == size_of::<SlotHeader>() as u16
            && existing.slot_count as u32 == slot_count
            && existing.slot_capacity == slot_capacity;
        let created_ts = if compatible && existing.created_timestamp_ns > 0 {
            existing.created_timestamp_ns
        } else {
            unix_time_ns()
        };
        if !compatible {
            ptr::write_bytes(base, 0, expected);
            let fresh = SharedHeader {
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
                created_timestamp_ns: created_ts,
                writer_heartbeat_ns: 0,
                source_generation: 0,
            };
            ptr::write_unaligned(header_ptr, fresh);
        }
        atomic_store_u64(addr_of_mut!((*header_ptr).published_sequence), 0);
        atomic_store_u32(addr_of_mut!((*header_ptr).active_slot), 0);
        atomic_store_u64(addr_of_mut!((*header_ptr).writer_heartbeat_ns), unix_time_ns());
        atomic_store_u64(addr_of_mut!((*header_ptr).source_generation), source_generation);
        Ok(Self {
            slot_count,
            slot_capacity,
            source_generation,
            last_sequence: 0,
        })
    }

    /// Validate and atomically commit one frame into the next ring slot.
    ///
    /// # Safety
    /// `base` must remain valid for the entire initialized ring size.
    pub unsafe fn publish(
        &mut self,
        base: *mut u8,
        metadata: &FrameMetadata<'_>,
        payload: &[u8],
    ) -> Result<u64, String> {
        validate_frame(metadata, payload.len(), self.slot_capacity)?;
        if self.last_sequence >= (u64::MAX - 1) / 2 {
            return Err("camera SHM sequence exhausted".to_owned());
        }
        let sequence = self.last_sequence + 1;
        let slot_index = ((sequence - 1) % self.slot_count as u64) as u32;
        let slot_stride = size_of::<SlotHeader>() + self.slot_capacity as usize;
        let slot_base = base.add(size_of::<SharedHeader>() + slot_index as usize * slot_stride);
        let slot_ptr = slot_base as *mut SlotHeader;
        let payload_dst = slot_base.add(size_of::<SlotHeader>());

        let dirty_token = sequence * 2 + 1;
        let committed_token = sequence * 2;

        atomic_store_u64(addr_of_mut!((*slot_ptr).guard_begin), dirty_token);
        atomic_store_u64(addr_of_mut!((*slot_ptr).guard_end), 0);
        // Prevent ARM64/weakly-ordered CPUs from reordering body/payload writes before dirty_token.
        fence(Ordering::SeqCst);

        let slot = SlotHeader {
            guard_begin: dirty_token,
            sequence,
            timestamp_ns: if metadata.timestamp_ns == 0 {
                unix_time_ns()
            } else {
                metadata.timestamp_ns
            },
            width: metadata.width,
            height: metadata.height,
            stride: metadata.stride,
            payload_size: payload.len() as u32,
            payload_capacity: self.slot_capacity,
            payload_crc32: 0,
            flags: metadata.flags,
            reserved0: 0,
            stream_kind: metadata.stream_kind as u16,
            encoding_size: metadata.encoding.len() as u16,
            schema_version: SHM_SCHEMA_VERSION,
            header_size: size_of::<SlotHeader>() as u16,
            encoding: copy_fixed::<16>(metadata.encoding),
            frame_id: copy_fixed::<64>(metadata.frame_id),
            fx: metadata.fx,
            fy: metadata.fy,
            cx: metadata.cx,
            cy: metadata.cy,
            depth_scale: metadata.depth_scale,
            dist_k1: metadata.dist_k1,
            dist_k2: metadata.dist_k2,
            dist_p1: metadata.dist_p1,
            dist_p2: metadata.dist_p2,
            dist_k3: metadata.dist_k3,
            reserved1: [0u8; 24],
            guard_end: 0,
        };
        // Copy only the body between guard_begin and guard_end so concurrent readers never
        // observe non-atomic writes to the seqlock guard fields.
        let body_start = offset_of!(SlotHeader, sequence);
        let body_len = offset_of!(SlotHeader, guard_end) - body_start;
        ptr::copy_nonoverlapping(
            (&slot as *const SlotHeader as *const u8).add(body_start),
            slot_base.add(body_start),
            body_len,
        );
        if !payload.is_empty() {
            ptr::copy_nonoverlapping(payload.as_ptr(), payload_dst, payload.len());
        }

        fence(Ordering::Release);
        atomic_store_u64(addr_of_mut!((*slot_ptr).guard_end), committed_token);
        atomic_store_u64(addr_of_mut!((*slot_ptr).guard_begin), committed_token);

        let header_ptr = base as *mut SharedHeader;
        atomic_store_u64(addr_of_mut!((*header_ptr).writer_heartbeat_ns), unix_time_ns());
        atomic_store_u32(addr_of_mut!((*header_ptr).active_slot), slot_index);
        atomic_store_u64(addr_of_mut!((*header_ptr).published_sequence), sequence);
        self.last_sequence = sequence;
        Ok(sequence)
    }

    pub fn last_sequence(&self) -> u64 {
        self.last_sequence
    }

    pub fn source_generation(&self) -> u64 {
        self.source_generation
    }
}

/// Core seqlock color reader operating over a mapped (or in-memory) `LTCSHM01` byte region.
#[derive(Default)]
pub struct RingColorReaderCore {
    last_generation: u64,
    last_sequence: u64,
}

impl RingColorReaderCore {
    pub fn new() -> Self {
        Self::default()
    }

    /// Read the newest unseen color frame if consistent and within `max_age_ns`.
    ///
    /// # Safety
    /// `base` must be readable for `mapping_size` bytes.
    pub unsafe fn read_latest(
        &mut self,
        base: *const u8,
        mapping_size: usize,
        out: &mut ColorFrame,
        now_ns: u64,
        max_age_ns: u64,
    ) -> bool {
        if mapping_size < size_of::<SharedHeader>() {
            return false;
        }
        let header_ptr = base as *const SharedHeader;
        let mut snapshot = ptr::read_unaligned(header_ptr);
        snapshot.published_sequence = atomic_load_u64(addr_of!((*header_ptr).published_sequence));
        snapshot.source_generation = atomic_load_u64(addr_of!((*header_ptr).source_generation));
        snapshot.active_slot = atomic_load_u32(addr_of!((*header_ptr).active_slot));
        if !valid_shared_header(&snapshot) {
            return false;
        }
        let Some(expected_size) = ring_byte_size(snapshot.slot_count as u32, snapshot.slot_capacity)
        else {
            return false;
        };
        if mapping_size != expected_size
            || snapshot.source_generation == 0
            || snapshot.published_sequence == 0
        {
            return false;
        }
        if snapshot.source_generation == self.last_generation
            && snapshot.published_sequence <= self.last_sequence
        {
            return false;
        }

        let sequence = snapshot.published_sequence;
        if sequence > u64::MAX / 2 {
            return false;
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
            || slot.stream_kind != StreamKind::Color as u16
            || slot.payload_capacity != snapshot.slot_capacity
            || slot.payload_size > snapshot.slot_capacity
        {
            return false;
        }

        let enc_len = slot.encoding_size as usize;
        if enc_len == 0 || enc_len >= slot.encoding.len() || slot.encoding[enc_len] != 0 {
            return false;
        }
        let Ok(encoding) = std::str::from_utf8(&slot.encoding[..enc_len]) else {
            return false;
        };
        if !valid_color_layout(encoding, &slot) {
            return false;
        }
        let Some(fid_end) = slot.frame_id.iter().position(|&b| b == 0) else {
            return false;
        };
        let Ok(frame_id) = std::str::from_utf8(&slot.frame_id[..fid_end]) else {
            return false;
        };
        if slot.timestamp_ns == 0
            || now_ns < slot.timestamp_ns
            || (max_age_ns != 0 && now_ns - slot.timestamp_ns > max_age_ns)
        {
            return false;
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
            return false;
        }

        out.source_generation = snapshot.source_generation;
        out.sequence = sequence;
        out.timestamp_ns = slot.timestamp_ns;
        out.width = slot.width;
        out.height = slot.height;
        out.stride = slot.stride;
        out.flags = slot.flags;
        out.encoding = encoding.to_owned();
        out.frame_id = frame_id.to_owned();
        out.payload = payload;
        self.last_generation = snapshot.source_generation;
        self.last_sequence = sequence;
        true
    }
}

#[cfg(unix)]
mod unix_shm {
    use super::*;
    use std::ffi::CString;
    use std::io;
    use std::mem::MaybeUninit;

    fn sys_err(prefix: &str, op: &str, err: io::Error) -> String {
        format!("{prefix} {op} failed: {err}")
    }

    pub struct FrameWriter {
        config: WriterConfig,
        fd: libc::c_int,
        mapping: *mut libc::c_void,
        mapping_size: usize,
        core: RingWriterCore,
    }

    impl FrameWriter {
        pub fn open(config: WriterConfig) -> Result<Self, String> {
            let expected_size = validate_writer_config(&config)?;
            let c_name = CString::new(config.name.as_str())
                .map_err(|_| "camera POSIX SHM name contains NUL".to_owned())?;
            let fd = unsafe {
                libc::shm_open(
                    c_name.as_ptr(),
                    libc::O_CREAT | libc::O_RDWR,
                    config.permissions as libc::mode_t,
                )
            };
            if fd < 0 {
                return Err(sys_err("camera SHM", "shm_open", io::Error::last_os_error()));
            }
            if unsafe { libc::ftruncate(fd, expected_size as libc::off_t) } != 0 {
                let err = io::Error::last_os_error();
                unsafe { libc::close(fd) };
                return Err(sys_err("camera SHM", "ftruncate", err));
            }
            let mapping = unsafe {
                libc::mmap(
                    ptr::null_mut(),
                    expected_size,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    fd,
                    0,
                )
            };
            if mapping == libc::MAP_FAILED {
                let err = io::Error::last_os_error();
                unsafe { libc::close(fd) };
                return Err(sys_err("camera SHM", "mmap", err));
            }
            let core = unsafe {
                RingWriterCore::init(
                    mapping as *mut u8,
                    expected_size,
                    config.slot_count,
                    config.slot_capacity,
                    config.source_generation,
                )
            };
            let core = match core {
                Ok(c) => c,
                Err(e) => {
                    unsafe {
                        libc::munmap(mapping, expected_size);
                        libc::close(fd);
                    }
                    return Err(e);
                }
            };
            Ok(Self {
                config,
                fd,
                mapping,
                mapping_size: expected_size,
                core,
            })
        }

        pub fn publish(&mut self, metadata: &FrameMetadata<'_>, payload: &[u8]) -> Result<u64, String> {
            unsafe { self.core.publish(self.mapping as *mut u8, metadata, payload) }
        }

        pub fn last_sequence(&self) -> u64 {
            self.core.last_sequence()
        }

        pub fn source_generation(&self) -> u64 {
            self.core.source_generation()
        }

        pub fn name(&self) -> &str {
            &self.config.name
        }
    }

    impl Drop for FrameWriter {
        fn drop(&mut self) {
            if !self.mapping.is_null() {
                unsafe {
                    libc::munmap(self.mapping, self.mapping_size);
                }
                self.mapping = ptr::null_mut();
                self.mapping_size = 0;
            }
            if self.fd >= 0 {
                unsafe {
                    libc::close(self.fd);
                }
                self.fd = -1;
            }
            if self.config.unlink_on_destroy && !self.config.name.is_empty() {
                if let Ok(c_name) = CString::new(self.config.name.as_str()) {
                    unsafe {
                        libc::shm_unlink(c_name.as_ptr());
                    }
                }
            }
        }
    }

    pub struct ColorReader {
        name: CString,
        shm_path: CString,
        mapping: *mut libc::c_void,
        mapping_size: usize,
        mapped_dev: libc::dev_t,
        mapped_ino: libc::ino_t,
        core: RingColorReaderCore,
    }

    impl ColorReader {
        pub fn new(name: &str) -> Result<Self, String> {
            validate_shm_name(name)?;
            let c_name = CString::new(name).map_err(|_| "invalid SHM name".to_owned())?;
            let shm_path =
                CString::new(format!("/dev/shm{name}")).map_err(|_| "invalid SHM path".to_owned())?;
            Ok(Self {
                name: c_name,
                shm_path,
                mapping: ptr::null_mut(),
                mapping_size: 0,
                mapped_dev: 0,
                mapped_ino: 0,
                core: RingColorReaderCore::new(),
            })
        }

        pub fn read_latest(
            &mut self,
            out: &mut ColorFrame,
            now_ns: u64,
            max_age_ns: u64,
        ) -> Result<bool, String> {
            if !self.ensure_mapped()? {
                return Ok(false);
            }
            Ok(unsafe {
                self.core
                    .read_latest(self.mapping as *const u8, self.mapping_size, out, now_ns, max_age_ns)
            })
        }

        fn ensure_mapped(&mut self) -> Result<bool, String> {
            let mut st = MaybeUninit::<libc::stat>::zeroed();
            if unsafe { libc::stat(self.shm_path.as_ptr(), st.as_mut_ptr()) } != 0 {
                let err = io::Error::last_os_error();
                if err.raw_os_error() == Some(libc::ENOENT) {
                    self.close_mapping();
                    return Ok(false);
                }
                return Err(sys_err("camera SHM reader", "stat", err));
            }
            let st = unsafe { st.assume_init() };
            if st.st_size < size_of::<SharedHeader>() as libc::off_t {
                self.close_mapping();
                return Ok(false);
            }
            let file_size = st.st_size as usize;
            if !self.mapping.is_null()
                && self.mapped_dev == st.st_dev
                && self.mapped_ino == st.st_ino
                && self.mapping_size == file_size
            {
                return Ok(true);
            }

            self.close_mapping();
            let fd = unsafe { libc::shm_open(self.name.as_ptr(), libc::O_RDONLY | libc::O_CLOEXEC, 0) };
            if fd < 0 {
                let err = io::Error::last_os_error();
                if err.raw_os_error() == Some(libc::ENOENT) {
                    return Ok(false);
                }
                return Err(sys_err("camera SHM reader", "shm_open", err));
            }
            let mut fd_st = MaybeUninit::<libc::stat>::zeroed();
            if unsafe { libc::fstat(fd, fd_st.as_mut_ptr()) } != 0 {
                let err = io::Error::last_os_error();
                unsafe { libc::close(fd) };
                return Err(sys_err("camera SHM reader", "fstat", err));
            }
            let fd_st = unsafe { fd_st.assume_init() };
            if fd_st.st_size < size_of::<SharedHeader>() as libc::off_t {
                unsafe { libc::close(fd) };
                return Ok(false);
            }
            let map_size = fd_st.st_size as usize;
            let mapped = unsafe {
                libc::mmap(ptr::null_mut(), map_size, libc::PROT_READ, libc::MAP_SHARED, fd, 0)
            };
            let map_err = io::Error::last_os_error();
            unsafe { libc::close(fd) };
            if mapped == libc::MAP_FAILED {
                return Err(sys_err("camera SHM reader", "mmap", map_err));
            }
            self.mapping = mapped;
            self.mapping_size = map_size;
            self.mapped_dev = fd_st.st_dev;
            self.mapped_ino = fd_st.st_ino;
            Ok(true)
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

    impl Drop for ColorReader {
        fn drop(&mut self) {
            self.close_mapping();
        }
    }
}

#[cfg(not(unix))]
mod non_unix_shm {
    use super::*;

    pub struct FrameWriter {
        config: WriterConfig,
    }

    impl FrameWriter {
        pub fn open(config: WriterConfig) -> Result<Self, String> {
            let _ = validate_writer_config(&config)?;
            Err("POSIX camera SHM writer requires Linux/Unix".to_owned())
        }

        pub fn publish(&mut self, _metadata: &FrameMetadata<'_>, _payload: &[u8]) -> Result<u64, String> {
            Err("POSIX camera SHM writer requires Linux/Unix".to_owned())
        }

        pub fn last_sequence(&self) -> u64 {
            0
        }

        pub fn source_generation(&self) -> u64 {
            self.config.source_generation
        }

        pub fn name(&self) -> &str {
            &self.config.name
        }
    }

    pub struct ColorReader;

    impl ColorReader {
        pub fn new(name: &str) -> Result<Self, String> {
            validate_shm_name(name)?;
            Err("POSIX camera SHM reader requires Linux/Unix".to_owned())
        }

        pub fn read_latest(
            &mut self,
            _out: &mut ColorFrame,
            _now_ns: u64,
            _max_age_ns: u64,
        ) -> Result<bool, String> {
            Err("POSIX camera SHM reader requires Linux/Unix".to_owned())
        }
    }
}

#[cfg(unix)]
pub use unix_shm::{ColorReader, FrameWriter};
#[cfg(not(unix))]
pub use non_unix_shm::{ColorReader, FrameWriter};
