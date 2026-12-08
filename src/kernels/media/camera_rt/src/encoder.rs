//! H.264 NV12 encoder abstraction (Linux C++ FFI backend + cross-platform synthetic backend)
//! and SHM frame preparation helpers.

use crate::shm::ColorFrame;
use crate::transform::{packed_color_to_nv12, rotate_nv12};

#[derive(Debug, Clone, Default)]
pub struct H264AccessUnit {
    pub annexb: Vec<u8>,
    pub is_keyframe: bool,
}

/// Detect whether an Annex-B bitstream buffer contains an IDR NAL unit (type 5).
pub fn annexb_contains_idr(data: &[u8]) -> bool {
    if data.len() < 4 {
        return false;
    }
    let mut i = 0usize;
    while i + 3 < data.len() {
        if data[i] == 0 && data[i + 1] == 0 {
            let sc = if data[i + 2] == 1 {
                3
            } else if i + 4 < data.len() && data[i + 2] == 0 && data[i + 3] == 1 {
                4
            } else {
                0
            };
            if sc > 0 && i + sc < data.len() {
                if (data[i + sc] & 0x1f) == 5 {
                    return true;
                }
                i += sc + 1;
                continue;
            }
        }
        i += 1;
    }
    false
}

pub fn normalize_backend_name(raw: &str) -> String {
    let lowered = raw.to_ascii_lowercase();
    match lowered.as_str() {
        "" | "auto" => "auto".to_owned(),
        "hobot" | "hobot_h264" | "hb_mm_mc" | "hobot_mediacodec" => "hobot".to_owned(),
        "v4l2" | "v4l2_h264" | "v4l2h264enc" | "nvv4l2h264enc" => "v4l2".to_owned(),
        "x264" | "x264enc" | "libx264" => "x264".to_owned(),
        "synthetic" => "synthetic".to_owned(),
        _ => lowered,
    }
}

/// Convert or repack one SHM `ColorFrame` into tightly packed upright NV12 ready for H.264 encoding.
pub fn prepare_nv12_frame<'a>(
    frame: &'a ColorFrame,
    fallback_rotate_deg: i32,
    packed_scratch: &'a mut Vec<u8>,
    nv12_scratch: &'a mut Vec<u8>,
) -> Result<(&'a [u8], u32, u32, i32), String> {
    if frame.width == 0 || frame.height == 0 || (frame.width & 1) != 0 || (frame.height & 1) != 0 {
        return Err("H264 encoder requires positive even frame dimensions".to_owned());
    }
    let applied_rotate_deg = if frame.upright() {
        0
    } else {
        fallback_rotate_deg
    };

    if frame.encoding == "nv12" {
        let expected_rows = frame.height as usize * 3 / 2;
        if frame.stride < frame.width
            || frame.payload.len() < frame.stride as usize * expected_rows
        {
            return Err("truncated NV12 SHM frame payload".to_owned());
        }
        let tight_nv12: &[u8] = if frame.stride != frame.width {
            let w = frame.width as usize;
            let stride = frame.stride as usize;
            packed_scratch.resize(w * expected_rows, 0);
            for row in 0..expected_rows {
                let dst = &mut packed_scratch[row * w..(row + 1) * w];
                let src = &frame.payload[row * stride..row * stride + w];
                dst.copy_from_slice(src);
            }
            packed_scratch.as_slice()
        } else {
            &frame.payload[..frame.width as usize * expected_rows]
        };
        if applied_rotate_deg == 0 {
            return Ok((tight_nv12, frame.width, frame.height, 0));
        }
        let (out_w, out_h) = rotate_nv12(
            tight_nv12,
            frame.width,
            frame.height,
            applied_rotate_deg,
            nv12_scratch,
        )?;
        return Ok((nv12_scratch.as_slice(), out_w, out_h, applied_rotate_deg));
    }

    if frame.encoding == "rgb8" || frame.encoding == "bgr8" {
        let tight_stride = frame.width * 3;
        if frame.stride < tight_stride
            || frame.payload.len() < frame.stride as usize * frame.height as usize
        {
            return Err("truncated packed color SHM frame payload".to_owned());
        }
        let tight_rgb: &[u8] = if frame.stride != tight_stride {
            let ts = tight_stride as usize;
            let stride = frame.stride as usize;
            packed_scratch.resize(ts * frame.height as usize, 0);
            for row in 0..frame.height as usize {
                let dst = &mut packed_scratch[row * ts..(row + 1) * ts];
                let src = &frame.payload[row * stride..row * stride + ts];
                dst.copy_from_slice(src);
            }
            packed_scratch.as_slice()
        } else {
            &frame.payload[..tight_stride as usize * frame.height as usize]
        };
        let (out_w, out_h) = packed_color_to_nv12(
            tight_rgb,
            frame.width,
            frame.height,
            frame.encoding == "bgr8",
            applied_rotate_deg,
            nv12_scratch,
        )?;
        return Ok((nv12_scratch.as_slice(), out_w, out_h, applied_rotate_deg));
    }

    Err(format!("unsupported SHM color encoding: {}", frame.encoding))
}

/// Pure-Rust synthetic H.264 Annex-B encoder matching the C++ test fixture byte-for-byte.
pub struct SyntheticEncoder {
    width: u32,
    height: u32,
    bitrate_kbps: u32,
    frame_index: u64,
}

impl Default for SyntheticEncoder {
    fn default() -> Self {
        Self {
            width: 0,
            height: 0,
            bitrate_kbps: 2000,
            frame_index: 0,
        }
    }
}

impl SyntheticEncoder {
    pub fn name(&self) -> &str {
        "synthetic"
    }

    pub fn open(&mut self, width: u32, height: u32, _fps: u32, bitrate_kbps: u32) -> bool {
        if width == 0 || height == 0 || (width & 1) != 0 || (height & 1) != 0 {
            return false;
        }
        self.width = width;
        self.height = height;
        self.bitrate_kbps = bitrate_kbps;
        self.frame_index = 0;
        true
    }

    pub fn close(&mut self) {
        self.width = 0;
        self.height = 0;
    }

    pub fn set_bitrate_kbps(&mut self, bitrate_kbps: u32) -> bool {
        self.bitrate_kbps = bitrate_kbps.clamp(200, 20_000);
        true
    }

    pub fn encode_nv12(
        &mut self,
        nv12: &[u8],
        width: u32,
        height: u32,
        _pts_us: u64,
        force_keyframe: bool,
        out: &mut H264AccessUnit,
    ) -> bool {
        let needed = (width as usize) * (height as usize) * 3 / 2;
        if nv12.len() < needed || width != self.width || height != self.height || width == 0 {
            return false;
        }
        let idr = force_keyframe || (self.frame_index % 30 == 0);
        self.frame_index += 1;
        out.annexb.clear();
        if idr {
            const SPS_PPS_IDR: [u8; 31] = [
                0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0xe0, 0x1f, 0xda, 0x02, 0x80, 0xf6, 0x40,
                0x00, 0x00, 0x00, 0x01, 0x68, 0xce, 0x3c, 0x80,
                0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x21, 0xaa, 0xbb,
            ];
            out.annexb.extend_from_slice(&SPS_PPS_IDR);
            out.annexb.push(nv12[0]);
        } else {
            const SLICE: [u8; 7] = [0x00, 0x00, 0x00, 0x01, 0x41, 0x9a, 0x01];
            out.annexb.extend_from_slice(&SLICE);
            out.annexb.push(nv12[0]);
        }
        out.is_keyframe = idr;
        true
    }
}

#[cfg(target_os = "linux")]
mod linux_backend {
    use super::*;
    use std::ffi::{CStr, CString};
    use std::os::raw::{c_char, c_int};
    use std::ptr;

    #[repr(C)]
    struct LtVideoEnc {
        _private: [u8; 0],
    }

    extern "C" {
        fn lt_video_enc_create(
            requested: *const c_char,
            err_buf: *mut c_char,
            err_cap: usize,
        ) -> *mut LtVideoEnc;
        fn lt_video_enc_destroy(enc: *mut LtVideoEnc);
        fn lt_video_enc_name(enc: *const LtVideoEnc) -> *const c_char;
        fn lt_video_enc_open(
            enc: *mut LtVideoEnc,
            width: u32,
            height: u32,
            fps: u32,
            bitrate_kbps: u32,
        ) -> c_int;
        fn lt_video_enc_close(enc: *mut LtVideoEnc);
        fn lt_video_enc_set_bitrate(enc: *mut LtVideoEnc, bitrate_kbps: u32) -> c_int;
        fn lt_video_enc_encode_nv12(
            enc: *mut LtVideoEnc,
            nv12: *const u8,
            width: u32,
            height: u32,
            pts_us: u64,
            force_keyframe: c_int,
            out_data: *mut *const u8,
            out_len: *mut usize,
            out_is_keyframe: *mut c_int,
        ) -> c_int;
    }

    pub struct VideoEncoder {
        raw: *mut LtVideoEnc,
        name: String,
    }

    impl VideoEncoder {
        pub fn create(requested: &str) -> Result<Self, String> {
            let c_req = CString::new(requested)
                .map_err(|_| "encoder name contains NUL byte".to_owned())?;
            let mut err_buf = [0u8; 512];
            let raw = unsafe {
                lt_video_enc_create(c_req.as_ptr(), err_buf.as_mut_ptr() as *mut c_char, err_buf.len())
            };
            if raw.is_null() {
                let end = err_buf.iter().position(|&b| b == 0).unwrap_or(err_buf.len());
                let msg = String::from_utf8_lossy(&err_buf[..end]).into_owned();
                return Err(if msg.is_empty() {
                    format!("failed to create video encoder backend '{requested}'")
                } else {
                    msg
                });
            }
            let name = unsafe {
                let p = lt_video_enc_name(raw);
                if p.is_null() {
                    String::new()
                } else {
                    CStr::from_ptr(p).to_string_lossy().into_owned()
                }
            };
            Ok(Self { raw, name })
        }

        pub fn open_with_fallback(
            requested: &str,
            width: u32,
            height: u32,
            fps: u32,
            bitrate_kbps: u32,
        ) -> Result<Self, String> {
            let mut backend = Self::create(requested)?;
            if backend.open(width, height, fps, bitrate_kbps) {
                return Ok(backend);
            }
            if requested == "auto" && backend.name() != "x264" {
                eprintln!(
                    "lingtu_video_enc: backend {} failed to open {width}x{height}, falling back to x264",
                    backend.name()
                );
                let mut fallback = Self::create("x264")?;
                if fallback.open(width, height, fps, bitrate_kbps) {
                    return Ok(fallback);
                }
            }
            Err(format!(
                "failed to open video encoder backend '{}'",
                backend.name()
            ))
        }

        pub fn name(&self) -> &str {
            &self.name
        }

        pub fn open(&mut self, width: u32, height: u32, fps: u32, bitrate_kbps: u32) -> bool {
            unsafe { lt_video_enc_open(self.raw, width, height, fps, bitrate_kbps) != 0 }
        }

        pub fn close(&mut self) {
            unsafe { lt_video_enc_close(self.raw) };
        }

        pub fn set_bitrate_kbps(&mut self, bitrate_kbps: u32) -> bool {
            unsafe { lt_video_enc_set_bitrate(self.raw, bitrate_kbps) != 0 }
        }

        pub fn encode_nv12(
            &mut self,
            nv12: &[u8],
            width: u32,
            height: u32,
            pts_us: u64,
            force_keyframe: bool,
            out: &mut H264AccessUnit,
        ) -> bool {
            let needed = (width as usize) * (height as usize) * 3 / 2;
            if nv12.len() < needed {
                return false;
            }
            let mut out_ptr: *const u8 = ptr::null();
            let mut out_len: usize = 0;
            let mut is_kf: c_int = 0;
            let ok = unsafe {
                lt_video_enc_encode_nv12(
                    self.raw,
                    nv12.as_ptr(),
                    width,
                    height,
                    pts_us,
                    c_int::from(force_keyframe),
                    &mut out_ptr,
                    &mut out_len,
                    &mut is_kf,
                ) != 0
            };
            if !ok || out_ptr.is_null() || out_len == 0 {
                out.annexb.clear();
                out.is_keyframe = false;
                return false;
            }
            out.annexb.clear();
            let slice = unsafe { std::slice::from_raw_parts(out_ptr, out_len) };
            out.annexb.extend_from_slice(slice);
            out.is_keyframe = is_kf != 0;
            true
        }
    }

    impl Drop for VideoEncoder {
        fn drop(&mut self) {
            if !self.raw.is_null() {
                unsafe { lt_video_enc_destroy(self.raw) };
                self.raw = ptr::null_mut();
            }
        }
    }
}

#[cfg(not(target_os = "linux"))]
mod non_linux_backend {
    use super::*;

    pub struct VideoEncoder {
        inner: SyntheticEncoder,
    }

    impl VideoEncoder {
        pub fn create(requested: &str) -> Result<Self, String> {
            match normalize_backend_name(requested).as_str() {
                "synthetic" => Ok(Self {
                    inner: SyntheticEncoder::default(),
                }),
                "hobot" | "v4l2" | "x264" | "auto" => Err(format!(
                    "video encoder backend '{requested}' is only available on Linux"
                )),
                _ => Err(format!("unsupported video encoder backend: {requested}")),
            }
        }

        pub fn open_with_fallback(
            requested: &str,
            width: u32,
            height: u32,
            fps: u32,
            bitrate_kbps: u32,
        ) -> Result<Self, String> {
            let mut backend = Self::create(requested)?;
            if backend.open(width, height, fps, bitrate_kbps) {
                return Ok(backend);
            }
            Err(format!(
                "failed to open video encoder backend '{}'",
                backend.name()
            ))
        }

        pub fn name(&self) -> &str {
            self.inner.name()
        }

        pub fn open(&mut self, width: u32, height: u32, fps: u32, bitrate_kbps: u32) -> bool {
            self.inner.open(width, height, fps, bitrate_kbps)
        }

        pub fn close(&mut self) {
            self.inner.close();
        }

        pub fn set_bitrate_kbps(&mut self, bitrate_kbps: u32) -> bool {
            self.inner.set_bitrate_kbps(bitrate_kbps)
        }

        pub fn encode_nv12(
            &mut self,
            nv12: &[u8],
            width: u32,
            height: u32,
            pts_us: u64,
            force_keyframe: bool,
            out: &mut H264AccessUnit,
        ) -> bool {
            self.inner
                .encode_nv12(nv12, width, height, pts_us, force_keyframe, out)
        }
    }
}

#[cfg(target_os = "linux")]
pub use linux_backend::VideoEncoder;
#[cfg(not(target_os = "linux"))]
pub use non_linux_backend::VideoEncoder;
