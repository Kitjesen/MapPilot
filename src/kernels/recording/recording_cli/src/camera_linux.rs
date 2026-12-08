//! Linux POSIX shared-memory color camera frame source and external FFmpeg MKV encoder.
//!
//! Pure-Rust replacement for `src/native/recording/src/camera_linux.cpp` that matches
//! `src/drivers/real/camera/native/shm_frame_ring.hpp` byte-for-byte.

use std::ffi::CString;
use std::fs;
use std::io;
use std::mem::{offset_of, size_of, MaybeUninit};
use std::os::unix::io::AsRawFd;
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, ExitStatus, Stdio};
use std::ptr::{self, addr_of, addr_of_mut};
use std::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use lingtu_recording_core_rs::camera_recording::{
    CameraFrame, CameraFrameSource, CameraSegmentEncoder, CameraStreamDescription,
};
use lingtu_recording_core_rs::path_util::{RecError, RecResult};

pub const SHM_MAGIC: [u8; 8] = *b"LTCSHM01";
pub const SHM_SCHEMA_VERSION: u16 = 1;
pub const STREAM_KIND_INFO: u16 = 1;
pub const STREAM_KIND_COLOR: u16 = 2;
pub const STREAM_KIND_DEPTH: u16 = 3;
pub const DEFAULT_SHM_NAME: &str = "/lingtu_camera_color";
pub const DEFAULT_CODEC: &str = "libx264";
pub const DEFAULT_FFMPEG: &str = "ffmpeg";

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

struct ColorFrameLayout {
    pixel_format: &'static str,
    visible_row_bytes: usize,
    row_count: usize,
    expected_payload_bytes: usize,
}

fn color_frame_layout(
    encoding: &str,
    width: u32,
    height: u32,
    stride: u32,
) -> Option<ColorFrameLayout> {
    if width == 0 || height == 0 {
        return None;
    }
    let (pixel_format, visible_row_bytes, row_count) = match encoding {
        "rgb8" => ("rgb24", (width as usize).checked_mul(3)?, height as usize),
        "bgr8" => ("bgr24", (width as usize).checked_mul(3)?, height as usize),
        "nv12" => {
            if width % 2 != 0 || height % 2 != 0 {
                return None;
            }
            let h = height as usize;
            ("nv12", width as usize, h.checked_add(h / 2)?)
        }
        _ => return None,
    };
    if (stride as usize) < visible_row_bytes {
        return None;
    }
    let expected_payload_bytes = (stride as usize).checked_mul(row_count)?;
    Some(ColorFrameLayout {
        pixel_format,
        visible_row_bytes,
        row_count,
        expected_payload_bytes,
    })
}

fn system_error(operation: &str, err: io::Error) -> RecError {
    RecError::runtime(format!("{operation} failed: {err}"))
}

fn errno_error(operation: &str, code: i32) -> RecError {
    system_error(operation, io::Error::from_raw_os_error(code))
}

fn validate_shm_name(name: &str) -> RecResult<CString> {
    let bytes = name.as_bytes();
    if bytes.len() < 2
        || bytes[0] != b'/'
        || bytes[1..].contains(&b'/')
        || bytes.contains(&0)
    {
        return Err(RecError::invalid_arg(
            "camera POSIX SHM name must have exactly one leading slash",
        ));
    }
    CString::new(name).map_err(|_| {
        RecError::invalid_arg("camera POSIX SHM name must have exactly one leading slash")
    })
}

fn mapping_size(header: &SharedHeader) -> RecResult<usize> {
    if header.magic != SHM_MAGIC {
        return Err(RecError::runtime("camera SHM magic is not LTCSHM01"));
    }
    if header.schema_version != SHM_SCHEMA_VERSION
        || header.header_size != size_of::<SharedHeader>() as u16
        || header.slot_header_size != size_of::<SlotHeader>() as u16
    {
        return Err(RecError::runtime(
            "camera SHM schema or layout is incompatible",
        ));
    }
    if header.slot_count < 2 || header.slot_capacity == 0 {
        return Err(RecError::runtime("camera SHM slot layout is invalid"));
    }
    let slot_size = size_of::<SlotHeader>()
        .checked_add(header.slot_capacity as usize)
        .ok_or_else(|| RecError::runtime("camera SHM mapping size overflows size_t"))?;
    let slots_bytes = (header.slot_count as usize)
        .checked_mul(slot_size)
        .ok_or_else(|| RecError::runtime("camera SHM mapping size overflows size_t"))?;
    size_of::<SharedHeader>()
        .checked_add(slots_bytes)
        .ok_or_else(|| RecError::runtime("camera SHM mapping size overflows size_t"))
}

fn fixed_string(data: &[u8], field: &str) -> RecResult<String> {
    let end = data
        .iter()
        .position(|&b| b == 0)
        .ok_or_else(|| RecError::runtime(format!("camera SHM {field} is not terminated")))?;
    std::str::from_utf8(&data[..end])
        .map(str::to_owned)
        .map_err(|_| RecError::runtime(format!("camera SHM {field} is not valid UTF-8")))
}

fn unix_time_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

#[inline]
unsafe fn atomic_load_u64(ptr: *const u64) -> u64 {
    (*(ptr as *const AtomicU64)).load(Ordering::Acquire)
}

#[inline]
unsafe fn atomic_load_u32(ptr: *const u32) -> u32 {
    (*(ptr as *const AtomicU32)).load(Ordering::Acquire)
}

#[inline]
unsafe fn atomic_store_u64(ptr: *mut u64, value: u64) {
    (*(ptr as *const AtomicU64)).store(value, Ordering::Release);
}

#[inline]
unsafe fn atomic_store_u32(ptr: *mut u32, value: u32) {
    (*(ptr as *const AtomicU32)).store(value, Ordering::Release);
}

pub struct PosixShmCameraSourceOptions {
    pub name: String,
    pub poll_interval: Duration,
    pub max_frames: u64,
    pub stop_requested: Option<Box<dyn Fn() -> bool>>,
}

impl Default for PosixShmCameraSourceOptions {
    fn default() -> Self {
        Self {
            name: DEFAULT_SHM_NAME.to_owned(),
            poll_interval: Duration::from_millis(2),
            max_frames: 0,
            stop_requested: None,
        }
    }
}

pub struct PosixShmCameraFrameSource {
    options: PosixShmCameraSourceOptions,
    fd: libc::c_int,
    mapping: *mut libc::c_void,
    expected_size: usize,
    slot_count: u16,
    slot_capacity: u32,
    last_generation: u64,
    last_sequence: u64,
    session_sequence_offset: u64,
    last_emitted_sequence: u64,
    delivered_frames: u64,
}

impl PosixShmCameraFrameSource {
    pub fn open(options: PosixShmCameraSourceOptions) -> RecResult<Self> {
        let c_name = validate_shm_name(&options.name)?;
        let fd = unsafe { libc::shm_open(c_name.as_ptr(), libc::O_RDONLY | libc::O_CLOEXEC, 0) };
        if fd < 0 {
            return Err(system_error(
                &format!("opening camera SHM {}", options.name),
                io::Error::last_os_error(),
            ));
        }

        let mut disk_header = MaybeUninit::<SharedHeader>::zeroed();
        let bytes = unsafe {
            libc::pread(
                fd,
                disk_header.as_mut_ptr() as *mut libc::c_void,
                size_of::<SharedHeader>(),
                0,
            )
        };
        if bytes != size_of::<SharedHeader>() as libc::ssize_t {
            let err = if bytes < 0 {
                io::Error::last_os_error()
            } else {
                io::Error::from_raw_os_error(libc::EIO)
            };
            unsafe { libc::close(fd) };
            return Err(system_error("reading camera SHM header", err));
        }
        let disk_header = unsafe { disk_header.assume_init() };
        let expected_size = match mapping_size(&disk_header) {
            Ok(sz) => sz,
            Err(err) => {
                unsafe { libc::close(fd) };
                return Err(err);
            }
        };

        let mut info = MaybeUninit::<libc::stat>::zeroed();
        if unsafe { libc::fstat(fd, info.as_mut_ptr()) } != 0 {
            let err = io::Error::last_os_error();
            unsafe { libc::close(fd) };
            return Err(system_error("stat camera SHM", err));
        }
        let info = unsafe { info.assume_init() };
        if info.st_size < 0 || (info.st_size as u64) != (expected_size as u64) {
            unsafe { libc::close(fd) };
            return Err(RecError::runtime(
                "camera SHM file size does not match its declared layout",
            ));
        }

        let mapping = unsafe {
            libc::mmap(
                ptr::null_mut(),
                expected_size,
                libc::PROT_READ,
                libc::MAP_SHARED,
                fd,
                0,
            )
        };
        if mapping == libc::MAP_FAILED {
            let err = io::Error::last_os_error();
            unsafe { libc::close(fd) };
            return Err(system_error("mapping camera SHM", err));
        }

        let header = unsafe { ptr::read_unaligned(mapping as *const SharedHeader) };
        let mapped_size = match mapping_size(&header) {
            Ok(sz) => sz,
            Err(err) => {
                unsafe {
                    libc::munmap(mapping, expected_size);
                    libc::close(fd);
                }
                return Err(err);
            }
        };
        if mapped_size != expected_size
            || header.slot_count != disk_header.slot_count
            || header.slot_capacity != disk_header.slot_capacity
        {
            unsafe {
                libc::munmap(mapping, expected_size);
                libc::close(fd);
            }
            return Err(RecError::runtime(
                "camera SHM layout changed while it was opened",
            ));
        }

        Ok(Self {
            options,
            fd,
            mapping,
            expected_size,
            slot_count: header.slot_count,
            slot_capacity: header.slot_capacity,
            last_generation: header.source_generation,
            last_sequence: 0,
            session_sequence_offset: 0,
            last_emitted_sequence: 0,
            delivered_frames: 0,
        })
    }

    fn stopped(&self) -> bool {
        (self.options.max_frames != 0 && self.delivered_frames >= self.options.max_frames)
            || self
                .options
                .stop_requested
                .as_ref()
                .map_or(false, |cb| cb())
    }

    fn header_ptr(&self) -> *const SharedHeader {
        self.mapping as *const SharedHeader
    }

    fn slot_header_ptr(&self, index: u32) -> *const SlotHeader {
        let base = unsafe { (self.mapping as *const u8).add(size_of::<SharedHeader>()) };
        let stride = size_of::<SlotHeader>() + self.slot_capacity as usize;
        unsafe { base.add((index as usize) * stride) as *const SlotHeader }
    }

    fn slot_payload_ptr(slot: *const SlotHeader) -> *const u8 {
        unsafe { (slot as *const u8).add(size_of::<SlotHeader>()) }
    }

    pub fn try_read(&mut self) -> RecResult<Option<CameraFrame>> {
        let header_ptr = self.header_ptr();
        let header_snap = unsafe { ptr::read_unaligned(header_ptr) };
        if header_snap.magic != SHM_MAGIC
            || header_snap.schema_version != SHM_SCHEMA_VERSION
            || header_snap.header_size != size_of::<SharedHeader>() as u16
            || header_snap.slot_header_size != size_of::<SlotHeader>() as u16
            || header_snap.slot_count != self.slot_count
            || header_snap.slot_capacity != self.slot_capacity
        {
            return Err(RecError::runtime(
                "camera SHM layout changed while recording",
            ));
        }

        let generation = unsafe { atomic_load_u64(addr_of!((*header_ptr).source_generation)) };
        let published = unsafe { atomic_load_u64(addr_of!((*header_ptr).published_sequence)) };
        if generation != self.last_generation {
            self.last_generation = generation;
            self.last_sequence = 0;
            self.session_sequence_offset = self.last_emitted_sequence;
        }
        if published == 0 || published == self.last_sequence {
            return Ok(None);
        }
        if published < self.last_sequence {
            // Producer restarted in-place and reset its ring sequence; keep emitted sequence monotonic.
            self.last_sequence = 0;
            self.session_sequence_offset = self.last_emitted_sequence;
        }
        let active_slot = unsafe { atomic_load_u32(addr_of!((*header_ptr).active_slot)) };
        if active_slot >= u32::from(self.slot_count) {
            return Err(RecError::runtime("camera SHM active slot is out of range"));
        }

        let slot_count_u64 = u64::from(self.slot_count);
        let oldest_available = if published > slot_count_u64 {
            published - slot_count_u64 + 1
        } else {
            1
        };
        let mut target_sequence = if self.last_sequence == 0 {
            published
        } else {
            self.last_sequence + 1
        };
        if target_sequence < oldest_available {
            target_sequence = oldest_available;
        }
        let index = ((target_sequence - 1) % slot_count_u64) as u32;
        let slot = self.slot_header_ptr(index);
        let first_guard = unsafe { atomic_load_u64(addr_of!((*slot).guard_begin)) };
        if first_guard == 0 || (first_guard & 1) != 0 {
            return Ok(None);
        }

        let snapshot = unsafe { ptr::read_unaligned(slot) };
        if snapshot.payload_capacity != self.slot_capacity
            || snapshot.payload_size > self.slot_capacity
        {
            fence(Ordering::Acquire);
            let end_guard = unsafe { atomic_load_u64(addr_of!((*slot).guard_end)) };
            let final_guard = unsafe { atomic_load_u64(addr_of!((*slot).guard_begin)) };
            if first_guard != end_guard
                || end_guard != final_guard
                || snapshot.guard_begin != first_guard
                || snapshot.guard_end != first_guard
            {
                return Ok(None);
            }
            return Err(RecError::runtime(
                "camera SHM slot payload layout is invalid",
            ));
        }

        let payload_len = snapshot.payload_size as usize;
        let mut payload = vec![0u8; payload_len];
        if payload_len > 0 {
            unsafe {
                ptr::copy_nonoverlapping(Self::slot_payload_ptr(slot), payload.as_mut_ptr(), payload_len);
            }
        }
        fence(Ordering::Acquire);
        let end_guard = unsafe { atomic_load_u64(addr_of!((*slot).guard_end)) };
        let final_guard = unsafe { atomic_load_u64(addr_of!((*slot).guard_begin)) };
        if first_guard != end_guard
            || end_guard != final_guard
            || snapshot.guard_begin != first_guard
            || snapshot.guard_end != first_guard
        {
            return Ok(None);
        }
        if snapshot.sequence != target_sequence
            || snapshot.sequence == 0
            || snapshot.sequence > u64::MAX / 2
            || first_guard != snapshot.sequence * 2
        {
            return Ok(None);
        }
        if snapshot.schema_version != SHM_SCHEMA_VERSION
            || snapshot.header_size != size_of::<SlotHeader>() as u16
            || snapshot.stream_kind != STREAM_KIND_COLOR
        {
            return Err(RecError::runtime(
                "camera SHM slot schema or stream kind is invalid",
            ));
        }
        let enc_len = snapshot.encoding_size as usize;
        if enc_len == 0 || enc_len >= snapshot.encoding.len() || snapshot.encoding[enc_len] != 0 {
            return Err(RecError::runtime("camera SHM encoding field is invalid"));
        }
        let encoding = std::str::from_utf8(&snapshot.encoding[..enc_len])
            .map_err(|_| RecError::runtime("camera SHM encoding field is invalid"))?
            .to_owned();
        if encoding != "rgb8" && encoding != "bgr8" && encoding != "nv12" {
            return Err(RecError::runtime(
                "camera recorder accepts only rgb8, bgr8, or nv12 SHM frames",
            ));
        }
        let frame_id = fixed_string(&snapshot.frame_id, "frame_id")?;
        let layout = color_frame_layout(&encoding, snapshot.width, snapshot.height, snapshot.stride);
        if snapshot.timestamp_ns == 0
            || layout.map_or(true, |l| l.expected_payload_bytes != payload_len)
        {
            return Err(RecError::runtime("camera SHM color geometry is invalid"));
        }

        self.last_sequence = snapshot.sequence;
        let emitted_sequence = self.session_sequence_offset.saturating_add(snapshot.sequence);
        self.last_emitted_sequence = emitted_sequence;
        self.delivered_frames += 1;
        Ok(Some(CameraFrame {
            sequence: emitted_sequence,
            timestamp_ns: snapshot.timestamp_ns,
            width: snapshot.width,
            height: snapshot.height,
            stride: snapshot.stride,
            encoding,
            frame_id,
            fx: snapshot.fx,
            fy: snapshot.fy,
            cx: snapshot.cx,
            cy: snapshot.cy,
            depth_scale: snapshot.depth_scale,
            dist_k1: snapshot.dist_k1,
            dist_k2: snapshot.dist_k2,
            dist_p1: snapshot.dist_p1,
            dist_p2: snapshot.dist_p2,
            dist_k3: snapshot.dist_k3,
            payload,
        }))
    }
}

impl Drop for PosixShmCameraFrameSource {
    fn drop(&mut self) {
        if !self.mapping.is_null() {
            unsafe {
                libc::munmap(self.mapping, self.expected_size);
            }
            self.mapping = ptr::null_mut();
            self.expected_size = 0;
        }
        if self.fd >= 0 {
            unsafe {
                libc::close(self.fd);
            }
            self.fd = -1;
        }
    }
}

impl CameraFrameSource for PosixShmCameraFrameSource {
    fn next_frame(&mut self) -> RecResult<Option<CameraFrame>> {
        while !self.stopped() {
            if let Some(frame) = self.try_read()? {
                return Ok(Some(frame));
            }
            thread::sleep(self.options.poll_interval);
        }
        Ok(None)
    }
}

// ---------------------------------------------------------------------------
// POSIX SHM FrameWriter (byte-for-byte mirror of shm_frame_ring.hpp)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
pub struct PosixShmWriterConfig {
    pub name: String,
    pub slot_count: u16,
    pub slot_capacity: u32,
    pub permissions: u32,
    pub unlink_on_destroy: bool,
    pub source_generation: u64,
}

impl Default for PosixShmWriterConfig {
    fn default() -> Self {
        Self {
            name: DEFAULT_SHM_NAME.to_owned(),
            slot_count: 2,
            slot_capacity: 8 * 1024 * 1024,
            permissions: 0o660,
            unlink_on_destroy: false,
            source_generation: 0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct PosixShmFrameMetadata {
    pub stream_kind: u16,
    pub timestamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub encoding: String,
    pub frame_id: String,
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
}

impl Default for PosixShmFrameMetadata {
    fn default() -> Self {
        Self {
            stream_kind: STREAM_KIND_COLOR,
            timestamp_ns: 0,
            width: 0,
            height: 0,
            stride: 0,
            encoding: String::new(),
            frame_id: String::new(),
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
        }
    }
}

pub struct PosixShmFrameWriter {
    config: PosixShmWriterConfig,
    c_name: CString,
    fd: libc::c_int,
    mapping: *mut libc::c_void,
    mapping_size: usize,
    last_sequence: u64,
}

impl PosixShmFrameWriter {
    pub fn open(config: PosixShmWriterConfig) -> RecResult<Self> {
        let c_name = validate_shm_name(&config.name)?;
        if config.slot_count < 2 {
            return Err(RecError::invalid_arg(
                "camera SHM slot_count must be in [2, 65535]",
            ));
        }
        if config.slot_capacity == 0 {
            return Err(RecError::invalid_arg(
                "camera SHM slot_capacity must be positive",
            ));
        }
        let expected_size = size_of::<SharedHeader>()
            .checked_add(
                (config.slot_count as usize)
                    .checked_mul(size_of::<SlotHeader>() + config.slot_capacity as usize)
                    .ok_or_else(|| RecError::runtime("camera SHM mapping size overflows size_t"))?,
            )
            .ok_or_else(|| RecError::runtime("camera SHM mapping size overflows size_t"))?;

        let fd = unsafe {
            libc::shm_open(
                c_name.as_ptr(),
                libc::O_CREAT | libc::O_RDWR | libc::O_CLOEXEC,
                config.permissions as libc::mode_t,
            )
        };
        if fd < 0 {
            return Err(system_error("camera SHM shm_open", io::Error::last_os_error()));
        }
        if unsafe { libc::ftruncate(fd, expected_size as libc::off_t) } != 0 {
            let err = io::Error::last_os_error();
            unsafe { libc::close(fd) };
            if config.unlink_on_destroy {
                unsafe { libc::shm_unlink(c_name.as_ptr()) };
            }
            return Err(system_error("camera SHM ftruncate", err));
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
            if config.unlink_on_destroy {
                unsafe { libc::shm_unlink(c_name.as_ptr()) };
            }
            return Err(system_error("camera SHM mmap", err));
        }

        let header = mapping as *mut SharedHeader;
        unsafe {
            let existing = ptr::read_unaligned(header);
            let compatible = existing.magic == SHM_MAGIC
                && existing.schema_version == SHM_SCHEMA_VERSION
                && existing.header_size == size_of::<SharedHeader>() as u16
                && existing.slot_header_size == size_of::<SlotHeader>() as u16
                && existing.slot_count == config.slot_count
                && existing.slot_capacity == config.slot_capacity;
            let created_ns = if compatible && existing.created_timestamp_ns > 0 {
                existing.created_timestamp_ns
            } else {
                unix_time_ns()
            };
            if !compatible {
                ptr::write_bytes(mapping as *mut u8, 0, expected_size);
                (*header).magic = SHM_MAGIC;
                (*header).schema_version = SHM_SCHEMA_VERSION;
                (*header).header_size = size_of::<SharedHeader>() as u16;
                (*header).slot_header_size = size_of::<SlotHeader>() as u16;
                (*header).slot_count = config.slot_count;
                (*header).slot_capacity = config.slot_capacity;
                (*header).created_timestamp_ns = created_ns;
            }
            atomic_store_u64(addr_of_mut!((*header).published_sequence), 0);
            atomic_store_u32(addr_of_mut!((*header).active_slot), 0);
            atomic_store_u64(addr_of_mut!((*header).writer_heartbeat_ns), unix_time_ns());
            atomic_store_u64(
                addr_of_mut!((*header).source_generation),
                config.source_generation,
            );
        }

        Ok(Self {
            config,
            c_name,
            fd,
            mapping,
            mapping_size: expected_size,
            last_sequence: 0,
        })
    }

    pub fn publish(&mut self, metadata: &PosixShmFrameMetadata, payload: &[u8]) -> RecResult<u64> {
        if metadata.encoding.len() > 15 || metadata.frame_id.len() > 63 {
            return Err(RecError::invalid_arg(
                "camera SHM encoding or frame_id is too long",
            ));
        }
        if payload.len() > self.config.slot_capacity as usize {
            return Err(RecError::invalid_arg(
                "camera SHM payload exceeds slot capacity",
            ));
        }
        let sequence = self.last_sequence + 1;
        let slot_index = ((sequence - 1) % u64::from(self.config.slot_count)) as u32;
        let stride = size_of::<SlotHeader>() + self.config.slot_capacity as usize;
        let slot_base = unsafe {
            (self.mapping as *mut u8)
                .add(size_of::<SharedHeader>())
                .add((slot_index as usize) * stride)
        };
        let slot = slot_base as *mut SlotHeader;
        let dest = unsafe { slot_base.add(size_of::<SlotHeader>()) };
        let dirty_token = sequence * 2 + 1;
        let committed_token = sequence * 2;
        let header = self.mapping as *mut SharedHeader;

        let mut encoding_buf = [0u8; 16];
        encoding_buf[..metadata.encoding.len()].copy_from_slice(metadata.encoding.as_bytes());
        let mut frame_id_buf = [0u8; 64];
        frame_id_buf[..metadata.frame_id.len()].copy_from_slice(metadata.frame_id.as_bytes());

        unsafe {
            atomic_store_u64(addr_of_mut!((*slot).guard_begin), dirty_token);
            atomic_store_u64(addr_of_mut!((*slot).guard_end), 0);
            fence(Ordering::SeqCst);
            (*slot).sequence = sequence;
            (*slot).timestamp_ns = if metadata.timestamp_ns == 0 {
                unix_time_ns()
            } else {
                metadata.timestamp_ns
            };
            (*slot).width = metadata.width;
            (*slot).height = metadata.height;
            (*slot).stride = metadata.stride;
            (*slot).payload_size = payload.len() as u32;
            (*slot).payload_capacity = self.config.slot_capacity;
            (*slot).payload_crc32 = 0;
            (*slot).flags = 0;
            (*slot).reserved0 = 0;
            (*slot).stream_kind = metadata.stream_kind;
            (*slot).encoding_size = metadata.encoding.len() as u16;
            (*slot).schema_version = SHM_SCHEMA_VERSION;
            (*slot).header_size = size_of::<SlotHeader>() as u16;
            (*slot).encoding = encoding_buf;
            (*slot).frame_id = frame_id_buf;
            (*slot).fx = metadata.fx;
            (*slot).fy = metadata.fy;
            (*slot).cx = metadata.cx;
            (*slot).cy = metadata.cy;
            (*slot).depth_scale = metadata.depth_scale;
            (*slot).dist_k1 = metadata.dist_k1;
            (*slot).dist_k2 = metadata.dist_k2;
            (*slot).dist_p1 = metadata.dist_p1;
            (*slot).dist_p2 = metadata.dist_p2;
            (*slot).dist_k3 = metadata.dist_k3;
            (*slot).reserved1 = [0u8; 24];
            if !payload.is_empty() {
                ptr::copy_nonoverlapping(payload.as_ptr(), dest, payload.len());
            }
            fence(Ordering::Release);
            atomic_store_u64(addr_of_mut!((*slot).guard_end), committed_token);
            atomic_store_u64(addr_of_mut!((*slot).guard_begin), committed_token);
            atomic_store_u64(addr_of_mut!((*header).writer_heartbeat_ns), unix_time_ns());
            atomic_store_u32(addr_of_mut!((*header).active_slot), slot_index);
            atomic_store_u64(addr_of_mut!((*header).published_sequence), sequence);
        }
        self.last_sequence = sequence;
        Ok(sequence)
    }
}

impl Drop for PosixShmFrameWriter {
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
        if self.config.unlink_on_destroy {
            unsafe {
                libc::shm_unlink(self.c_name.as_ptr());
            }
        }
    }
}

// ---------------------------------------------------------------------------
// External FFmpeg MKV segment encoder (argv + stdin pipe, own process group)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
pub struct FfmpegSegmentEncoderOptions {
    /// `libx264` is the supported generic software baseline. It remains an external
    /// FFmpeg runtime choice rather than a linked or accelerator-specific dependency.
    pub executable: String,
    pub codec: String,
}

impl Default for FfmpegSegmentEncoderOptions {
    fn default() -> Self {
        Self {
            executable: DEFAULT_FFMPEG.to_owned(),
            codec: DEFAULT_CODEC.to_owned(),
        }
    }
}

fn format_exit_status(status: ExitStatus) -> String {
    if let Some(code) = status.code() {
        return format!("exit code {code}");
    }
    if let Some(sig) = status.signal() {
        return format!("signal {sig}");
    }
    "unknown status".to_owned()
}

fn write_blocking_sigpipe(fd: libc::c_int, data: &[u8]) -> Result<usize, i32> {
    unsafe {
        let mut blocked = MaybeUninit::<libc::sigset_t>::zeroed();
        let mut previous = MaybeUninit::<libc::sigset_t>::zeroed();
        libc::sigemptyset(blocked.as_mut_ptr());
        libc::sigaddset(blocked.as_mut_ptr(), libc::SIGPIPE);
        let mask_err =
            libc::pthread_sigmask(libc::SIG_BLOCK, blocked.as_ptr(), previous.as_mut_ptr());
        if mask_err != 0 {
            return Err(mask_err);
        }

        let mut pending = MaybeUninit::<libc::sigset_t>::zeroed();
        let pipe_was_pending = libc::sigpending(pending.as_mut_ptr()) == 0
            && libc::sigismember(pending.as_ptr(), libc::SIGPIPE) == 1;

        let mut result: libc::ssize_t;
        let mut write_err: i32;
        loop {
            result = libc::write(fd, data.as_ptr() as *const libc::c_void, data.len());
            write_err = io::Error::last_os_error().raw_os_error().unwrap_or(0);
            if !(result < 0 && write_err == libc::EINTR) {
                break;
            }
        }

        if result < 0 && write_err == libc::EPIPE && !pipe_was_pending {
            let no_wait = libc::timespec {
                tv_sec: 0,
                tv_nsec: 0,
            };
            while libc::sigtimedwait(blocked.as_ptr(), ptr::null_mut(), &no_wait) < 0
                && io::Error::last_os_error().raw_os_error() == Some(libc::EINTR)
            {}
        }

        let restore_err =
            libc::pthread_sigmask(libc::SIG_SETMASK, previous.as_ptr(), ptr::null_mut());
        if result < 0 {
            return Err(write_err);
        }
        if restore_err != 0 {
            return Err(restore_err);
        }
        Ok(result as usize)
    }
}

fn write_all_no_sigpipe(fd: libc::c_int, mut data: &[u8]) -> RecResult<()> {
    while !data.is_empty() {
        match write_blocking_sigpipe(fd, data) {
            Ok(0) => {
                return Err(RecError::runtime(
                    "writing raw camera frame to FFmpeg made no progress",
                ));
            }
            Ok(count) => data = &data[count..],
            Err(code) => return Err(errno_error("writing raw camera frame to FFmpeg", code)),
        }
    }
    Ok(())
}

fn create_preflight_dir() -> RecResult<PathBuf> {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let base = std::env::temp_dir();
    let pid = std::process::id();
    for _ in 0..64 {
        let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
        let candidate = base.join(format!(
            "lingtu-camera-encoder-{pid}-{}-{seq}",
            unix_time_ns()
        ));
        match fs::create_dir(&candidate) {
            Ok(()) => return Ok(candidate),
            Err(err) if err.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(err) => {
                return Err(system_error(
                    "creating FFmpeg camera encoder preflight directory",
                    err,
                ));
            }
        }
    }
    Err(RecError::runtime(
        "creating FFmpeg camera encoder preflight directory failed",
    ))
}

pub struct FfmpegSegmentEncoder {
    options: FfmpegSegmentEncoderOptions,
    child: Option<Child>,
    stdin: Option<ChildStdin>,
    stream: Option<CameraStreamDescription>,
}

impl FfmpegSegmentEncoder {
    pub fn new(options: FfmpegSegmentEncoderOptions) -> RecResult<Self> {
        if options.executable.is_empty()
            || options.codec.is_empty()
            || options.executable.contains('\0')
            || options.codec.contains('\0')
        {
            return Err(RecError::invalid_arg(
                "FFmpeg executable and codec must not be empty",
            ));
        }
        Ok(Self {
            options,
            child: None,
            stdin: None,
            stream: None,
        })
    }

    fn check_running(&mut self) -> RecResult<()> {
        let Some(child) = self.child.as_mut() else {
            return Err(RecError::logic("FFmpeg camera segment is not open"));
        };
        match child.try_wait() {
            Ok(None) => Ok(()),
            Ok(Some(status)) => {
                self.child = None;
                self.stdin = None;
                self.stream = None;
                Err(RecError::runtime(format!(
                    "FFmpeg camera encoder exited early with {}",
                    format_exit_status(status)
                )))
            }
            Err(err) => Err(system_error("checking FFmpeg camera encoder", err)),
        }
    }

    /// Checks the configured executable/codec/pixel-format/container combination
    /// before a camera SHM ring is opened for a recording session.
    pub fn verify(&mut self) -> RecResult<()> {
        if self.child.is_some() || self.stdin.is_some() {
            return Err(RecError::logic(
                "cannot verify an open FFmpeg camera encoder",
            ));
        }
        let probe_dir = create_preflight_dir()?;
        let output = probe_dir.join("probe.mkv.tmp");
        let probe_stream = CameraStreamDescription {
            width: 16,
            height: 16,
            stride: 16 * 3,
            encoding: "bgr8".to_owned(),
            frame_id: String::new(),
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
            nominal_fps: 30.0,
        };
        let probe_frame = CameraFrame {
            sequence: 1,
            timestamp_ns: 1,
            width: probe_stream.width,
            height: probe_stream.height,
            stride: probe_stream.stride,
            encoding: probe_stream.encoding.clone(),
            payload: vec![0u8; (probe_stream.stride as usize) * (probe_stream.height as usize)],
            ..CameraFrame::default()
        };

        let result = (|| -> RecResult<()> {
            self.begin(&output, &probe_stream)?;
            self.write(&probe_frame)?;
            self.finish()?;
            let ok = fs::metadata(&output)
                .map(|m| m.is_file() && m.len() > 0)
                .unwrap_or(false);
            if !ok {
                return Err(RecError::runtime(
                    "FFmpeg camera encoder preflight produced no MKV output",
                ));
            }
            Ok(())
        })();

        if let Err(err) = result {
            self.abort();
            let _ = fs::remove_dir_all(&probe_dir);
            return Err(RecError::runtime(format!(
                "FFmpeg camera encoder preflight failed for executable '{}' and codec '{}': {}",
                self.options.executable,
                self.options.codec,
                err.message()
            )));
        }
        let _ = fs::remove_dir_all(&probe_dir);
        Ok(())
    }
}

impl Drop for FfmpegSegmentEncoder {
    fn drop(&mut self) {
        self.abort();
    }
}

impl CameraSegmentEncoder for FfmpegSegmentEncoder {
    fn codec(&self) -> String {
        self.options.codec.clone()
    }

    fn container_extension(&self) -> String {
        ".mkv".to_owned()
    }

    fn begin(&mut self, path: &Path, input_stream: &CameraStreamDescription) -> RecResult<()> {
        if self.child.is_some() || self.stdin.is_some() {
            return Err(RecError::logic("FFmpeg camera segment is already open"));
        }
        if path.as_os_str().is_empty()
            || input_stream.width == 0
            || input_stream.height == 0
            || !matches!(input_stream.encoding.as_str(), "rgb8" | "bgr8" | "nv12")
            || !input_stream.nominal_fps.is_finite()
            || input_stream.nominal_fps <= 0.0
        {
            return Err(RecError::invalid_arg(
                "FFmpeg camera stream description is invalid",
            ));
        }
        if input_stream.width % 2 != 0 || input_stream.height % 2 != 0 {
            return Err(RecError::invalid_arg(
                "FFmpeg camera encoder uses yuv420p and requires even frame dimensions",
            ));
        }
        let Some(layout) = color_frame_layout(
            &input_stream.encoding,
            input_stream.width,
            input_stream.height,
            input_stream.stride,
        ) else {
            return Err(RecError::invalid_arg(
                "FFmpeg camera stream description is invalid",
            ));
        };
        if path.exists() {
            return Err(RecError::runtime(format!(
                "FFmpeg camera output already exists: {}",
                path.display()
            )));
        }

        let pixel_format = layout.pixel_format;
        let video_size = format!("{}x{}", input_stream.width, input_stream.height);
        // Rust f64 formatting is always C-locale dot-decimal invariant.
        let fps = format!("{}", input_stream.nominal_fps);
        let mut args: Vec<String> = vec![
            "-hide_banner".into(),
            "-loglevel".into(),
            "error".into(),
            "-nostdin".into(),
            "-n".into(),
            "-f".into(),
            "rawvideo".into(),
            "-pixel_format".into(),
            pixel_format.into(),
            "-video_size".into(),
            video_size,
            "-framerate".into(),
            fps,
            "-i".into(),
            "pipe:0".into(),
            "-an".into(),
            "-c:v".into(),
            self.options.codec.clone(),
        ];
        if self.options.codec == "libx264" {
            args.push("-preset".into());
            args.push("ultrafast".into());
            args.push("-tune".into());
            args.push("zerolatency".into());
        }
        args.push("-pix_fmt".into());
        args.push("yuv420p".into());
        args.push("-f".into());
        args.push("matroska".into());
        args.push(path.to_string_lossy().into_owned());

        let mut cmd = Command::new(&self.options.executable);
        cmd.args(&args)
            .stdin(Stdio::piped())
            .stdout(Stdio::inherit())
            .stderr(Stdio::inherit());
        // Place FFmpeg in its own process group so a recorder process-group
        // SIGTERM does not kill FFmpeg before the active MKV finishes flushing.
        unsafe {
            cmd.pre_exec(|| {
                if libc::setpgid(0, 0) != 0 {
                    return Err(io::Error::last_os_error());
                }
                Ok(())
            });
        }

        let mut child = cmd
            .spawn()
            .map_err(|err| system_error("executing FFmpeg camera encoder", err))?;
        let stdin = child.stdin.take().ok_or_else(|| {
            let _ = child.kill();
            let _ = child.wait();
            RecError::runtime("creating FFmpeg stdin pipe failed")
        })?;

        self.child = Some(child);
        self.stdin = Some(stdin);
        self.stream = Some(input_stream.clone());
        Ok(())
    }

    fn write(&mut self, frame: &CameraFrame) -> RecResult<()> {
        self.check_running()?;
        let Some(stream) = self.stream.as_ref() else {
            return Err(RecError::logic("FFmpeg camera segment is not open"));
        };
        let layout = color_frame_layout(&frame.encoding, frame.width, frame.height, frame.stride);
        if frame.width != stream.width
            || frame.height != stream.height
            || frame.stride != stream.stride
            || frame.encoding != stream.encoding
            || layout.as_ref().map_or(true, |l| l.expected_payload_bytes != frame.payload.len())
        {
            return Err(RecError::runtime(
                "camera frame does not match the open FFmpeg stream",
            ));
        }
        let layout = layout.unwrap();
        let Some(stdin) = self.stdin.as_ref() else {
            return Err(RecError::logic("FFmpeg camera segment is not open"));
        };
        let raw_fd = stdin.as_raw_fd();
        let write_result = if frame.stride as usize == layout.visible_row_bytes {
            write_all_no_sigpipe(raw_fd, &frame.payload)
        } else {
            (0..layout.row_count).try_for_each(|row| {
                let start = row * (frame.stride as usize);
                write_all_no_sigpipe(raw_fd, &frame.payload[start..start + layout.visible_row_bytes])
            })
        };
        if let Err(err) = write_result {
            self.abort();
            return Err(err);
        }
        Ok(())
    }

    fn finish(&mut self) -> RecResult<()> {
        if self.child.is_none() || self.stdin.is_none() {
            return Err(RecError::logic("FFmpeg camera segment is not open"));
        }
        // Close stdin first so FFmpeg receives EOF and flushes the MKV trailer.
        drop(self.stdin.take());
        let mut child = self.child.take().unwrap();
        self.stream = None;
        let status = child
            .wait()
            .map_err(|err| system_error("waiting for FFmpeg camera encoder", err))?;
        if !status.success() {
            return Err(RecError::runtime(format!(
                "FFmpeg camera encoder failed with {}",
                format_exit_status(status)
            )));
        }
        Ok(())
    }

    fn abort(&mut self) {
        drop(self.stdin.take());
        self.stream = None;
        let Some(mut child) = self.child.take() else {
            return;
        };
        let pid = child.id() as libc::pid_t;
        unsafe {
            libc::kill(pid, libc::SIGTERM);
        }
        for _ in 0..100 {
            match child.try_wait() {
                Ok(Some(_)) | Err(_) => return,
                Ok(None) => thread::sleep(Duration::from_millis(10)),
            }
        }
        let _ = child.kill();
        let _ = child.wait();
    }
}
