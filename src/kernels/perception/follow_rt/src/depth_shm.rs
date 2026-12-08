//! Read-only `LTCSHM01` POSIX shared-memory reader for aligned depth frames.

use lingtu_follow_core::{CameraIntrinsics, DepthBuffer};

pub struct DepthFrameSample {
    pub sequence: u64,
    pub source_generation: u64,
    pub buffer: DepthBuffer,
    pub intrinsics: Option<CameraIntrinsics>,
}

#[cfg(any(unix, test))]
pub(crate) mod ring {
    use super::*;
    use crate::intake::decode_depth;
    use lingtu_camera_rt::shm::{
        SharedHeader, SlotHeader, StreamKind, SHM_MAGIC, SHM_SCHEMA_VERSION,
    };
    use std::mem::size_of;
    use std::ptr::{self, addr_of};
    use std::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};

    // Slot capacity is a byte count, so a later slot's guards can be unaligned.
    unsafe fn atomic_load_u64(ptr: *const u64) -> u64 {
        let atomic = ptr.cast::<AtomicU64>();
        if atomic.is_aligned() {
            (*atomic).load(Ordering::Acquire)
        } else {
            let value = ptr.read_unaligned();
            fence(Ordering::Acquire);
            value
        }
    }

    #[derive(Default)]
    pub(crate) struct DepthRing {
        last_generation: u64,
        last_sequence: u64,
    }

    impl DepthRing {
        /// Read from a live SHM region or an in-memory ring with the same layout.
        ///
        /// # Safety
        /// The superblock must be aligned and `base` must be readable for `len` bytes.
        pub(crate) unsafe fn read_latest(
            &mut self,
            base: *const u8,
            len: usize,
            now_ns: u64,
            max_age_ns: u64,
        ) -> Option<DepthFrameSample> {
            if base.is_null() || len < size_of::<SharedHeader>() {
                return None;
            }
            let header_ptr = base as *const SharedHeader;
            let source_generation = atomic_load_u64(addr_of!((*header_ptr).source_generation));
            let published_sequence = atomic_load_u64(addr_of!((*header_ptr).published_sequence));
            let active_slot =
                (*addr_of!((*header_ptr).active_slot).cast::<AtomicU32>()).load(Ordering::Acquire);
            fence(Ordering::Acquire);
            let hdr = ptr::read_unaligned(header_ptr);
            if hdr.magic != SHM_MAGIC
                || hdr.schema_version != SHM_SCHEMA_VERSION
                || hdr.header_size != size_of::<SharedHeader>() as u16
                || hdr.slot_header_size != size_of::<SlotHeader>() as u16
                || hdr.slot_count == 0
                || published_sequence == 0
                || active_slot >= hdr.slot_count as u32
            {
                return None;
            }
            if source_generation == self.last_generation && published_sequence <= self.last_sequence
            {
                return None;
            }
            let slot_stride = size_of::<SlotHeader>().checked_add(hdr.slot_capacity as usize)?;
            let expected_size = size_of::<SharedHeader>()
                .checked_add((hdr.slot_count as usize).checked_mul(slot_stride)?)?;
            if len < expected_size {
                return None;
            }

            let slot_idx = ((published_sequence - 1) % (hdr.slot_count as u64)) as usize;
            let slot_offset = size_of::<SharedHeader>() + slot_idx * slot_stride;
            let slot_ptr = base.add(slot_offset) as *const SlotHeader;
            let begin = atomic_load_u64(addr_of!((*slot_ptr).guard_begin));
            fence(Ordering::Acquire);
            let slot = ptr::read_unaligned(slot_ptr);
            fence(Ordering::Acquire);
            let end = atomic_load_u64(addr_of!((*slot_ptr).guard_end));
            let expected_guard = published_sequence.saturating_mul(2);
            if begin != expected_guard
                || end != expected_guard
                || (begin & 1) != 0
                || slot.sequence != published_sequence
                || slot.stream_kind != StreamKind::Depth as u16
                || slot.payload_size > hdr.slot_capacity
            {
                return None;
            }
            if slot.timestamp_ns == 0
                || (max_age_ns != 0 && now_ns.saturating_sub(slot.timestamp_ns) > max_age_ns)
            {
                return None;
            }
            let enc_len = slot.encoding_size as usize;
            if enc_len == 0 || enc_len >= slot.encoding.len() {
                return None;
            }
            let encoding = std::str::from_utf8(&slot.encoding[..enc_len]).ok()?;
            let payload_ptr = base.add(slot_offset + size_of::<SlotHeader>());
            let mut payload = vec![0u8; slot.payload_size as usize];
            ptr::copy_nonoverlapping(payload_ptr, payload.as_mut_ptr(), payload.len());
            fence(Ordering::Acquire);
            if atomic_load_u64(addr_of!((*slot_ptr).guard_begin)) != expected_guard
                || atomic_load_u64(addr_of!((*slot_ptr).guard_end)) != expected_guard
                || atomic_load_u64(addr_of!((*header_ptr).source_generation)) != source_generation
            {
                return None;
            }

            let buffer = decode_depth(
                &payload,
                encoding,
                slot.width,
                slot.height,
                slot.stride,
                slot.timestamp_ns as f64 * 1e-9,
                slot.depth_scale,
            )?;
            self.last_generation = source_generation;
            self.last_sequence = published_sequence;

            let intrinsics = (slot.fx.is_finite()
                && slot.fy.is_finite()
                && slot.cx.is_finite()
                && slot.cy.is_finite()
                && slot.fx > 1.0
                && slot.fy > 1.0)
                .then_some(CameraIntrinsics {
                    width: slot.width,
                    height: slot.height,
                    fx: slot.fx,
                    fy: slot.fy,
                    cx: slot.cx,
                    cy: slot.cy,
                    depth_scale: buffer.scale_m,
                    dist: [
                        slot.dist_k1,
                        slot.dist_k2,
                        slot.dist_p1,
                        slot.dist_p2,
                        slot.dist_k3,
                    ],
                });

            Some(DepthFrameSample {
                sequence: published_sequence,
                source_generation,
                buffer,
                intrinsics,
            })
        }
    }
}

#[cfg(unix)]
mod unix_shm {
    use super::*;
    use lingtu_camera_rt::shm::SharedHeader;
    use std::ffi::CString;
    use std::mem::{size_of, MaybeUninit};
    use std::ptr;

    pub struct DepthShmReader {
        name: CString,
        shm_path: CString,
        mapping: *mut libc::c_void,
        mapping_size: usize,
        mapped_dev: libc::dev_t,
        mapped_ino: libc::ino_t,
        ring: ring::DepthRing,
    }

    unsafe impl Send for DepthShmReader {}

    impl DepthShmReader {
        pub fn new(name: &str) -> Result<Self, String> {
            let bytes = name.as_bytes();
            if bytes.len() < 2
                || bytes[0] != b'/'
                || bytes[1..].contains(&b'/')
                || bytes.contains(&0)
            {
                return Err("depth POSIX SHM name must have exactly one leading slash".to_owned());
            }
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
                ring: ring::DepthRing::default(),
            })
        }

        pub fn read_latest(&mut self, now_ns: u64, max_age_ns: u64) -> Option<DepthFrameSample> {
            if !self.ensure_mapped() {
                return None;
            }
            unsafe {
                self.ring
                    .read_latest(self.mapping.cast(), self.mapping_size, now_ns, max_age_ns)
            }
        }

        fn ensure_mapped(&mut self) -> bool {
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

    /// Non-Unix stub for `DepthShmReader`.
    pub struct DepthShmReader;

    impl DepthShmReader {
        pub fn new(_name: &str) -> Result<Self, String> {
            Err("depth POSIX SHM requires Unix".to_owned())
        }

        pub fn read_latest(&mut self, _now_ns: u64, _max_age_ns: u64) -> Option<DepthFrameSample> {
            None
        }
    }
}

#[cfg(unix)]
pub use unix_shm::DepthShmReader;

#[cfg(not(unix))]
pub use non_unix_shm::DepthShmReader;
