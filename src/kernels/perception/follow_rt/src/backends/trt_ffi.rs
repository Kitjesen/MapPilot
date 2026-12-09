//! TensorRT C ABI (`dlopen`) wrappers for YOLO person detection and DINOv2 appearance encoding.

use std::path::Path;

use lingtu_follow_core::{Detection2D, ImageBgr};

use super::{AppearanceBackend, BoxFuture, DetectorBackend};

#[cfg(any(unix, test))]
const YOLO_INPUT_SIDE: usize = 640;

#[cfg(any(unix, test))]
pub(crate) fn prepare_yolo_input(bgr: &ImageBgr) -> Result<(Vec<f32>, f64, usize, usize), String> {
    if !bgr.is_valid() {
        return Err("invalid BGR image buffer".to_owned());
    }
    lingtu_follow_core::codec::letterbox_bgr_to_nchw_f32(
        &bgr.data,
        bgr.height as usize,
        bgr.width as usize,
        YOLO_INPUT_SIDE,
        114,
    )
    .map_err(str::to_owned)
}

#[cfg(unix)]
mod unix_ffi {
    use super::*;
    use std::ffi::{c_void, CString};
    use std::path::PathBuf;

    use lingtu_follow_core::byte_track::decode_yolo_person;
    use lingtu_follow_core::codec::preprocess_dino_crop;
    use parking_lot::Mutex;

    const YOLO_OUTPUT_LEN: usize = 5 * 8400;
    const DINO_INPUT_SIDE: usize = 336;
    const DINO_OUTPUT_LEN: usize = 384;

    type YoloCreateFn = unsafe extern "C" fn(*const libc::c_char) -> *mut c_void;
    type YoloInferFn = unsafe extern "C" fn(*mut c_void, *const f32, *mut f32) -> libc::c_int;
    type YoloDestroyFn = unsafe extern "C" fn(*mut c_void);

    type DinoCreateFn = unsafe extern "C" fn(*const libc::c_char) -> *mut c_void;
    type DinoEncodeFn = unsafe extern "C" fn(*mut c_void, *const f32, *mut f32) -> libc::c_int;
    type DinoDestroyFn = unsafe extern "C" fn(*mut c_void);

    struct LoadedLibrary {
        handle: *mut c_void,
    }

    impl LoadedLibrary {
        fn open(path: &Path) -> Result<Self, String> {
            let c_path = CString::new(path.to_string_lossy().as_bytes())
                .map_err(|_| "invalid shared library path".to_owned())?;
            let handle = unsafe { libc::dlopen(c_path.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
            if handle.is_null() {
                let err = unsafe {
                    let msg = libc::dlerror();
                    if msg.is_null() {
                        "dlopen failed".to_owned()
                    } else {
                        std::ffi::CStr::from_ptr(msg).to_string_lossy().into_owned()
                    }
                };
                return Err(format!("dlopen({}) failed: {err}", path.display()));
            }
            Ok(Self { handle })
        }

        unsafe fn symbol<T: Copy>(&self, name: &[u8]) -> Result<T, String> {
            let sym = libc::dlsym(self.handle, name.as_ptr() as *const libc::c_char);
            if sym.is_null() {
                let name_str = std::str::from_utf8(name).unwrap_or("symbol");
                return Err(format!("dlsym({name_str}) returned null"));
            }
            Ok(std::mem::transmute_copy(&sym))
        }
    }

    impl Drop for LoadedLibrary {
        fn drop(&mut self) {
            if !self.handle.is_null() {
                unsafe {
                    libc::dlclose(self.handle);
                }
                self.handle = std::ptr::null_mut();
            }
        }
    }

    struct YoloState {
        _lib: LoadedLibrary,
        handle: *mut c_void,
        infer: YoloInferFn,
        destroy: YoloDestroyFn,
    }

    unsafe impl Send for YoloState {}

    impl Drop for YoloState {
        fn drop(&mut self) {
            if !self.handle.is_null() {
                unsafe {
                    (self.destroy)(self.handle);
                }
                self.handle = std::ptr::null_mut();
            }
        }
    }

    /// Jetson TensorRT YOLO person detector loaded dynamically from `liblingtu_yolo_trt.so`.
    pub struct TrtYoloBackend {
        inner: Mutex<YoloState>,
        nms_iou: f64,
        max_detections: usize,
    }

    impl TrtYoloBackend {
        pub fn load(so_path: impl AsRef<Path>, engine_path: impl AsRef<Path>) -> Result<Self, String> {
            let so_path = so_path.as_ref();
            let engine_path = engine_path.as_ref();
            if !so_path.exists() {
                return Err(format!("YOLO TensorRT shared library not found: {}", so_path.display()));
            }
            if !engine_path.exists() {
                return Err(format!("YOLO TensorRT engine not found: {}", engine_path.display()));
            }
            let lib = LoadedLibrary::open(so_path)?;
            let (create, infer, destroy): (YoloCreateFn, YoloInferFn, YoloDestroyFn) = unsafe {
                (
                    lib.symbol(b"yolo_create\0")?,
                    lib.symbol(b"yolo_infer\0")?,
                    lib.symbol(b"yolo_destroy\0")?,
                )
            };
            let c_engine = CString::new(engine_path.to_string_lossy().as_bytes())
                .map_err(|_| "invalid YOLO engine path".to_owned())?;
            let handle = unsafe { create(c_engine.as_ptr()) };
            if handle.is_null() {
                return Err(format!("yolo_create({}) returned null", engine_path.display()));
            }
            Ok(Self {
                inner: Mutex::new(YoloState {
                    _lib: lib,
                    handle,
                    infer,
                    destroy,
                }),
                nms_iou: 0.45,
                max_detections: 64,
            })
        }

        pub fn infer_sync(&self, bgr: &ImageBgr, confidence: f32) -> Result<Vec<Detection2D>, String> {
            let (input, ratio, pad_w, pad_h) = prepare_yolo_input(bgr)?;
            let mut output = vec![0.0_f32; YOLO_OUTPUT_LEN];
            let rc = {
                let guard = self.inner.lock();
                unsafe { (guard.infer)(guard.handle, input.as_ptr(), output.as_mut_ptr()) }
            };
            if rc != 0 {
                return Err(format!("yolo_infer failed with code {rc}"));
            }
            Ok(decode_yolo_person(
                &output,
                bgr.width,
                bgr.height,
                ratio,
                pad_w as i32,
                pad_h as i32,
                confidence,
                self.nms_iou,
                0,
                self.max_detections,
            ))
        }

        pub fn default_so_path(engine_path: &Path) -> PathBuf {
            if let Ok(p) = std::env::var("LINGTU_YOLO_TRT_LIB") {
                if !p.trim().is_empty() {
                    return PathBuf::from(p);
                }
            }
            engine_path
                .parent()
                .map(|d| d.join("liblingtu_yolo_trt.so"))
                .filter(|p| p.exists())
                .unwrap_or_else(|| PathBuf::from("liblingtu_yolo_trt.so"))
        }
    }

    impl DetectorBackend for TrtYoloBackend {
        fn ready(&self) -> bool {
            true
        }

        fn detect<'a>(
            &'a self,
            bgr: &'a ImageBgr,
            _prompt: &'a str,
            confidence: f32,
            _source_ts: f64,
            _stream_id: &'a str,
            _source_generation: u64,
        ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>> {
            let res = self.infer_sync(bgr, confidence);
            Box::pin(async move { res })
        }
    }

    struct DinoState {
        _lib: LoadedLibrary,
        handle: *mut c_void,
        encode: DinoEncodeFn,
        destroy: DinoDestroyFn,
    }

    unsafe impl Send for DinoState {}

    impl Drop for DinoState {
        fn drop(&mut self) {
            if !self.handle.is_null() {
                unsafe {
                    (self.destroy)(self.handle);
                }
                self.handle = std::ptr::null_mut();
            }
        }
    }

    /// Jetson TensorRT DINOv2 encoder loaded dynamically from `liblingtu_dino_trt.so`.
    pub struct TrtDinoBackend {
        inner: Mutex<DinoState>,
    }

    impl TrtDinoBackend {
        pub fn load(so_path: impl AsRef<Path>, engine_path: impl AsRef<Path>) -> Result<Self, String> {
            let so_path = so_path.as_ref();
            let engine_path = engine_path.as_ref();
            if !so_path.exists() {
                return Err(format!("DINO TensorRT shared library not found: {}", so_path.display()));
            }
            if !engine_path.exists() {
                return Err(format!("DINO TensorRT engine not found: {}", engine_path.display()));
            }
            let lib = LoadedLibrary::open(so_path)?;
            let (create, encode, destroy): (DinoCreateFn, DinoEncodeFn, DinoDestroyFn) = unsafe {
                (
                    lib.symbol(b"dino_create\0")?,
                    lib.symbol(b"dino_encode\0")?,
                    lib.symbol(b"dino_destroy\0")?,
                )
            };
            let c_engine = CString::new(engine_path.to_string_lossy().as_bytes())
                .map_err(|_| "invalid DINO engine path".to_owned())?;
            let handle = unsafe { create(c_engine.as_ptr()) };
            if handle.is_null() {
                return Err(format!("dino_create({}) returned null", engine_path.display()));
            }
            Ok(Self {
                inner: Mutex::new(DinoState {
                    _lib: lib,
                    handle,
                    encode,
                    destroy,
                }),
            })
        }

        pub fn encode_batch_sync(&self, crops: &[ImageBgr]) -> Result<Vec<Vec<f32>>, String> {
            let mut out = Vec::with_capacity(crops.len());
            for crop in crops {
                let input = preprocess_dino_crop(crop, DINO_INPUT_SIDE)?;
                let mut desc = vec![0.0_f32; DINO_OUTPUT_LEN];
                let rc = {
                    let guard = self.inner.lock();
                    unsafe { (guard.encode)(guard.handle, input.as_ptr(), desc.as_mut_ptr()) }
                };
                if rc != 0 {
                    return Err(format!("dino_encode failed with code {rc}"));
                }
                out.push(desc);
            }
            Ok(out)
        }

        pub fn default_so_path(engine_path: &Path) -> PathBuf {
            if let Ok(p) = std::env::var("LINGTU_DINO_TRT_LIB") {
                if !p.trim().is_empty() {
                    return PathBuf::from(p);
                }
            }
            engine_path
                .parent()
                .map(|d| d.join("liblingtu_dino_trt.so"))
                .filter(|p| p.exists())
                .unwrap_or_else(|| PathBuf::from("liblingtu_dino_trt.so"))
        }
    }

    impl AppearanceBackend for TrtDinoBackend {
        fn has_dino(&self) -> bool {
            true
        }

        fn encode_dino<'a>(
            &'a self,
            crops_bgr: &'a [ImageBgr],
        ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
            let res = self.encode_batch_sync(crops_bgr);
            Box::pin(async move { res })
        }
    }
}

#[cfg(not(unix))]
mod non_unix_ffi {
    use super::*;
    use std::path::PathBuf;

    /// Non-Unix stub for `TrtYoloBackend` so portable workspace builds & tests pass on Windows.
    pub struct TrtYoloBackend;

    impl TrtYoloBackend {
        pub fn load(_so_path: impl AsRef<Path>, _engine_path: impl AsRef<Path>) -> Result<Self, String> {
            Err("TensorRT FFI requires Unix".to_owned())
        }

        pub fn default_so_path(engine_path: &Path) -> PathBuf {
            engine_path.with_file_name("liblingtu_yolo_trt.so")
        }
    }

    impl DetectorBackend for TrtYoloBackend {
        fn ready(&self) -> bool {
            false
        }

        fn detect<'a>(
            &'a self,
            _bgr: &'a ImageBgr,
            _prompt: &'a str,
            _confidence: f32,
            _source_ts: f64,
            _stream_id: &'a str,
            _source_generation: u64,
        ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>> {
            Box::pin(async { Err("TensorRT FFI requires Unix".to_owned()) })
        }
    }

    /// Non-Unix stub for `TrtDinoBackend`.
    pub struct TrtDinoBackend;

    impl TrtDinoBackend {
        pub fn load(_so_path: impl AsRef<Path>, _engine_path: impl AsRef<Path>) -> Result<Self, String> {
            Err("TensorRT FFI requires Unix".to_owned())
        }

        pub fn default_so_path(engine_path: &Path) -> PathBuf {
            engine_path.with_file_name("liblingtu_dino_trt.so")
        }
    }

    impl AppearanceBackend for TrtDinoBackend {
        fn encode_dino<'a>(
            &'a self,
            _crops_bgr: &'a [ImageBgr],
        ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
            Box::pin(async { Err("TensorRT FFI requires Unix".to_owned()) })
        }
    }
}

#[cfg(unix)]
pub use unix_ffi::{TrtDinoBackend, TrtYoloBackend};

#[cfg(not(unix))]
pub use non_unix_ffi::{TrtDinoBackend, TrtYoloBackend};
