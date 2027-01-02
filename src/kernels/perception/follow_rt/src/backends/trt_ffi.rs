//! TensorRT C ABI (`dlopen`) wrappers for YOLO person detection and DINOv2 appearance encoding.

use std::path::Path;

use lingtu_follow_core::{Detection2D, ImageBgr};

use super::{AppearanceBackend, BoxFuture, DetectorBackend};

#[cfg(any(unix, test))]
const YOLO_INPUT_SIDE: usize = 640;

#[cfg(test)]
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
    use std::sync::Arc;

    use lingtu_follow_core::byte_track::decode_yolo_person;
    use lingtu_follow_core::codec::{DinoPreprocessScratch, YoloLetterboxScratch};
    use lingtu_follow_core::BBox2D;
    use parking_lot::Mutex;

    const YOLO_INPUT_LEN: usize = 3 * YOLO_INPUT_SIDE * YOLO_INPUT_SIDE;
    const YOLO_OUTPUT_LEN: usize = 5 * 8400;
    const YOLO_MIN_BOX_SIZE_PX: i32 = 12;
    const DEFAULT_DINO_INPUT_SIDE: u32 = 336;
    const DINO_OUTPUT_LEN: usize = 384;

    type YoloCreateFn = unsafe extern "C" fn(*const libc::c_char) -> *mut c_void;
    type YoloInferFn = unsafe extern "C" fn(*mut c_void, *const f32, *mut f32) -> libc::c_int;
    type YoloInputBufferFn = unsafe extern "C" fn(*mut c_void) -> *mut f32;
    type YoloDestroyFn = unsafe extern "C" fn(*mut c_void);

    type DinoCreateFn = unsafe extern "C" fn(*const libc::c_char) -> *mut c_void;
    type DinoEncodeFn = unsafe extern "C" fn(*mut c_void, *const f32, *mut f32) -> libc::c_int;
    type DinoEncodeBatchFn =
        unsafe extern "C" fn(*mut c_void, *const f32, libc::c_int, *mut f32) -> libc::c_int;
    type DinoQueryIntFn = unsafe extern "C" fn(*mut c_void) -> libc::c_int;
    type DinoInputBufferFn = unsafe extern "C" fn(*mut c_void) -> *mut f32;
    type DinoDestroyFn = unsafe extern "C" fn(*mut c_void);

    struct LoadedLibrary {
        handle: *mut c_void,
    }

    impl LoadedLibrary {
        fn open(path: &Path) -> Result<Self, String> {
            let c_path = CString::new(path.to_string_lossy().as_bytes())
                .map_err(|_| "invalid shared library path".to_owned())?;
            let handle =
                unsafe { libc::dlopen(c_path.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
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

        unsafe fn optional_symbol<T: Copy>(&self, name: &[u8]) -> Option<T> {
            let sym = libc::dlsym(self.handle, name.as_ptr() as *const libc::c_char);
            (!sym.is_null()).then(|| std::mem::transmute_copy(&sym))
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
        pinned_input: *mut f32,
        scratch: YoloLetterboxScratch,
        output: Vec<f32>,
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

    fn infer_yolo_locked(
        state: &mut YoloState,
        bgr: &ImageBgr,
        confidence: f32,
        nms_iou: f64,
        max_detections: usize,
    ) -> Result<Vec<Detection2D>, String> {
        if !bgr.is_valid() {
            return Err("invalid BGR image buffer".to_owned());
        }
        let (input_ptr, scale, pad_w, pad_h) = if !state.pinned_input.is_null() {
            // Write letterbox straight into CUDA pinned staging buffer (skips 4.9 MB memcpy).
            let dst = unsafe { std::slice::from_raw_parts_mut(state.pinned_input, YOLO_INPUT_LEN) };
            let (s, pw, ph) = state
                .scratch
                .letterbox_into_slice(bgr, YOLO_INPUT_SIDE as u32, dst)
                .ok_or_else(|| "invalid BGR image buffer".to_owned())?;
            (state.pinned_input as *const f32, s, pw, ph)
        } else {
            let (input, s, pw, ph) = state
                .scratch
                .letterbox_into(bgr, YOLO_INPUT_SIDE as u32);
            if input.is_empty() {
                return Err("invalid BGR image buffer".to_owned());
            }
            (input.as_ptr(), s, pw, ph)
        };
        let rc = unsafe { (state.infer)(state.handle, input_ptr, state.output.as_mut_ptr()) };
        if rc != 0 {
            return Err(format!("yolo_infer failed with code {rc}"));
        }
        Ok(decode_yolo_person(
            &state.output,
            bgr.width,
            bgr.height,
            scale as f64,
            pad_w as i32,
            pad_h as i32,
            confidence,
            nms_iou,
            YOLO_MIN_BOX_SIZE_PX,
            max_detections,
        ))
    }

    /// Jetson TensorRT YOLO person detector loaded dynamically from `liblingtu_yolo_trt.so`.
    pub struct TrtYoloBackend {
        inner: Arc<Mutex<YoloState>>,
        nms_iou: f64,
        max_detections: usize,
    }

    impl TrtYoloBackend {
        pub fn load(
            so_path: impl AsRef<Path>,
            engine_path: impl AsRef<Path>,
        ) -> Result<Self, String> {
            let so_path = so_path.as_ref();
            let engine_path = engine_path.as_ref();
            if !so_path.exists() {
                return Err(format!(
                    "YOLO TensorRT shared library not found: {}",
                    so_path.display()
                ));
            }
            if !engine_path.exists() {
                return Err(format!(
                    "YOLO TensorRT engine not found: {}",
                    engine_path.display()
                ));
            }
            let lib = LoadedLibrary::open(so_path)?;
            let (create, infer, destroy, input_buf_fn): (
                YoloCreateFn,
                YoloInferFn,
                YoloDestroyFn,
                Option<YoloInputBufferFn>,
            ) = unsafe {
                (
                    lib.symbol(b"yolo_create\0")?,
                    lib.symbol(b"yolo_infer\0")?,
                    lib.symbol(b"yolo_destroy\0")?,
                    lib.optional_symbol(b"yolo_input_buffer\0"),
                )
            };
            let c_engine = CString::new(engine_path.to_string_lossy().as_bytes())
                .map_err(|_| "invalid YOLO engine path".to_owned())?;
            let handle = unsafe { create(c_engine.as_ptr()) };
            if handle.is_null() {
                return Err(format!("yolo_create({}) returned null", engine_path.display()));
            }
            let pinned_input = input_buf_fn
                .map(|f| unsafe { f(handle) })
                .unwrap_or(std::ptr::null_mut());
            Ok(Self {
                inner: Arc::new(Mutex::new(YoloState {
                    _lib: lib,
                    handle,
                    infer,
                    destroy,
                    pinned_input,
                    scratch: YoloLetterboxScratch::new(),
                    output: vec![0.0_f32; YOLO_OUTPUT_LEN],
                })),
                nms_iou: 0.45,
                max_detections: 64,
            })
        }

        pub fn infer_sync(
            &self,
            bgr: &ImageBgr,
            confidence: f32,
        ) -> Result<Vec<Detection2D>, String> {
            let mut guard = self.inner.lock();
            infer_yolo_locked(&mut guard, bgr, confidence, self.nms_iou, self.max_detections)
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
            let bgr_arc = Arc::new(bgr.clone());
            self.detect_arc(bgr_arc, _prompt, confidence, _source_ts, _stream_id, _source_generation)
        }

        fn detect_arc<'a>(
            &'a self,
            bgr: Arc<ImageBgr>,
            _prompt: &'a str,
            confidence: f32,
            _source_ts: f64,
            _stream_id: &'a str,
            _source_generation: u64,
        ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>> {
            let inner = Arc::clone(&self.inner);
            let nms_iou = self.nms_iou;
            let max_detections = self.max_detections;
            Box::pin(async move {
                tokio::task::spawn_blocking(move || {
                    let mut guard = inner.lock();
                    infer_yolo_locked(&mut guard, &bgr, confidence, nms_iou, max_detections)
                })
                .await
                .map_err(|e| format!("yolo_infer_join_error:{e}"))?
            })
        }
    }

    struct DinoState {
        _lib: LoadedLibrary,
        handle: *mut c_void,
        encode: DinoEncodeFn,
        encode_batch: Option<DinoEncodeBatchFn>,
        destroy: DinoDestroyFn,
        input_size: u32,
        max_batch: usize,
        pinned_input: *mut f32,
        scratch: DinoPreprocessScratch,
        batch_input: Vec<f32>,
        batch_output: Vec<f32>,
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

    fn run_dino_batch_locked(
        state: &mut DinoState,
        n: usize,
        use_pinned: bool,
    ) -> Result<Vec<Vec<f32>>, String> {
        let per_item = 3 * (state.input_size as usize) * (state.input_size as usize);
        state.batch_output.resize(n * DINO_OUTPUT_LEN, 0.0);
        if let Some(batch_fn) = state.encode_batch {
            let in_ptr = if use_pinned {
                state.pinned_input as *const f32
            } else {
                state.batch_input.as_ptr()
            };
            let rc = unsafe {
                batch_fn(
                    state.handle,
                    in_ptr,
                    n as libc::c_int,
                    state.batch_output.as_mut_ptr(),
                )
            };
            if rc != 0 {
                return Err(format!("dino_encode_batch failed with code {rc}"));
            }
        } else {
            for idx in 0..n {
                let in_ptr = if use_pinned {
                    unsafe { state.pinned_input.add(idx * per_item) as *const f32 }
                } else {
                    state.batch_input[idx * per_item..].as_ptr()
                };
                let out_ptr = state.batch_output[idx * DINO_OUTPUT_LEN..].as_mut_ptr();
                let rc = unsafe { (state.encode)(state.handle, in_ptr, out_ptr) };
                if rc != 0 {
                    return Err(format!("dino_encode failed with code {rc}"));
                }
            }
        }
        Ok(state
            .batch_output
            .chunks_exact(DINO_OUTPUT_LEN)
            .take(n)
            .map(|c| c.to_vec())
            .collect())
    }

    fn encode_dino_rois_locked(
        state: &mut DinoState,
        frame: &ImageBgr,
        bboxes: &[BBox2D],
    ) -> Result<Vec<Vec<f32>>, String> {
        if bboxes.is_empty() {
            return Ok(Vec::new());
        }
        if !frame.is_valid() {
            return Err("invalid BGR frame for DINO preprocessing".to_owned());
        }
        let n = bboxes.len();
        let side = state.input_size;
        let per_item = 3 * (side as usize) * (side as usize);
        let use_pinned = !state.pinned_input.is_null() && n <= state.max_batch;
        if use_pinned {
            let dst_all = unsafe { std::slice::from_raw_parts_mut(state.pinned_input, n * per_item) };
            for (idx, &bbox) in bboxes.iter().enumerate() {
                let slot = &mut dst_all[idx * per_item..(idx + 1) * per_item];
                if !state.scratch.preprocess_into_slice(frame, bbox, side, slot) {
                    return Err("invalid BGR ROI for DINO preprocessing".to_owned());
                }
            }
        } else {
            state.batch_input.resize(n * per_item, 0.0);
            for (idx, &bbox) in bboxes.iter().enumerate() {
                let slot = &mut state.batch_input[idx * per_item..(idx + 1) * per_item];
                if !state.scratch.preprocess_into_slice(frame, bbox, side, slot) {
                    return Err("invalid BGR ROI for DINO preprocessing".to_owned());
                }
            }
        }
        run_dino_batch_locked(state, n, use_pinned)
    }

    fn encode_dino_locked(
        state: &mut DinoState,
        crops: &[ImageBgr],
    ) -> Result<Vec<Vec<f32>>, String> {
        if crops.is_empty() {
            return Ok(Vec::new());
        }
        let n = crops.len();
        let side = state.input_size;
        let per_item = 3 * (side as usize) * (side as usize);
        let use_pinned = !state.pinned_input.is_null() && n <= state.max_batch;
        if use_pinned {
            let dst_all = unsafe { std::slice::from_raw_parts_mut(state.pinned_input, n * per_item) };
            for (idx, crop) in crops.iter().enumerate() {
                if !crop.is_valid() {
                    return Err("invalid BGR crop for DINO preprocessing".to_owned());
                }
                let full_bbox = [0.0, 0.0, crop.width as f32, crop.height as f32];
                let slot = &mut dst_all[idx * per_item..(idx + 1) * per_item];
                if !state.scratch.preprocess_into_slice(crop, full_bbox, side, slot) {
                    return Err("invalid BGR crop for DINO preprocessing".to_owned());
                }
            }
        } else {
            state.batch_input.resize(n * per_item, 0.0);
            for (idx, crop) in crops.iter().enumerate() {
                if !crop.is_valid() {
                    return Err("invalid BGR crop for DINO preprocessing".to_owned());
                }
                let full_bbox = [0.0, 0.0, crop.width as f32, crop.height as f32];
                let slot = &mut state.batch_input[idx * per_item..(idx + 1) * per_item];
                if !state.scratch.preprocess_into_slice(crop, full_bbox, side, slot) {
                    return Err("invalid BGR crop for DINO preprocessing".to_owned());
                }
            }
        }
        run_dino_batch_locked(state, n, use_pinned)
    }

    /// Jetson TensorRT DINOv2 encoder loaded dynamically from `liblingtu_dino_trt.so`.
    pub struct TrtDinoBackend {
        inner: Arc<Mutex<DinoState>>,
    }

    impl TrtDinoBackend {
        pub fn load(
            so_path: impl AsRef<Path>,
            engine_path: impl AsRef<Path>,
        ) -> Result<Self, String> {
            let so_path = so_path.as_ref();
            let engine_path = engine_path.as_ref();
            if !so_path.exists() {
                return Err(format!(
                    "DINO TensorRT shared library not found: {}",
                    so_path.display()
                ));
            }
            if !engine_path.exists() {
                return Err(format!(
                    "DINO TensorRT engine not found: {}",
                    engine_path.display()
                ));
            }
            let lib = LoadedLibrary::open(so_path)?;
            let (create, encode, destroy, encode_batch, input_size_fn, max_batch_fn, input_buf_fn): (
                DinoCreateFn,
                DinoEncodeFn,
                DinoDestroyFn,
                Option<DinoEncodeBatchFn>,
                Option<DinoQueryIntFn>,
                Option<DinoQueryIntFn>,
                Option<DinoInputBufferFn>,
            ) = unsafe {
                (
                    lib.symbol(b"dino_create\0")?,
                    lib.symbol(b"dino_encode\0")?,
                    lib.symbol(b"dino_destroy\0")?,
                    lib.optional_symbol(b"dino_encode_batch\0"),
                    lib.optional_symbol(b"dino_input_size\0"),
                    lib.optional_symbol(b"dino_max_batch\0"),
                    lib.optional_symbol(b"dino_input_buffer\0"),
                )
            };
            let c_engine = CString::new(engine_path.to_string_lossy().as_bytes())
                .map_err(|_| "invalid DINO engine path".to_owned())?;
            let handle = unsafe { create(c_engine.as_ptr()) };
            if handle.is_null() {
                return Err(format!("dino_create({}) returned null", engine_path.display()));
            }
            let queried_side = input_size_fn.map(|f| unsafe { f(handle) }).unwrap_or(0);
            let input_size = if queried_side > 0 {
                queried_side as u32
            } else {
                DEFAULT_DINO_INPUT_SIDE
            };
            let queried_batch = max_batch_fn.map(|f| unsafe { f(handle) }).unwrap_or(1);
            let max_batch = queried_batch.max(1) as usize;
            let pinned_input = input_buf_fn
                .map(|f| unsafe { f(handle) })
                .unwrap_or(std::ptr::null_mut());
            tracing::info!(
                "loaded DINO TensorRT engine {} (input={}x{}, max_batch={}, pinned_input={})",
                engine_path.display(),
                input_size,
                input_size,
                max_batch,
                !pinned_input.is_null(),
            );
            Ok(Self {
                inner: Arc::new(Mutex::new(DinoState {
                    _lib: lib,
                    handle,
                    encode,
                    encode_batch,
                    destroy,
                    input_size,
                    max_batch,
                    pinned_input,
                    scratch: DinoPreprocessScratch::new(),
                    batch_input: Vec::new(),
                    batch_output: Vec::new(),
                })),
            })
        }

        pub fn encode_batch_sync(&self, crops: &[ImageBgr]) -> Result<Vec<Vec<f32>>, String> {
            let mut guard = self.inner.lock();
            encode_dino_locked(&mut guard, crops)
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
            if crops_bgr.is_empty() {
                return Box::pin(async { Ok(Vec::new()) });
            }
            let inner = Arc::clone(&self.inner);
            let crops_owned = crops_bgr.to_vec();
            Box::pin(async move {
                tokio::task::spawn_blocking(move || {
                    let mut guard = inner.lock();
                    encode_dino_locked(&mut guard, &crops_owned)
                })
                .await
                .map_err(|e| format!("dino_encode_join_error:{e}"))?
            })
        }

        fn encode_dino_rois<'a>(
            &'a self,
            frame: Arc<ImageBgr>,
            bboxes: Vec<BBox2D>,
        ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
            if bboxes.is_empty() {
                return Box::pin(async { Ok(Vec::new()) });
            }
            let inner = Arc::clone(&self.inner);
            Box::pin(async move {
                tokio::task::spawn_blocking(move || {
                    let mut guard = inner.lock();
                    encode_dino_rois_locked(&mut guard, &frame, &bboxes)
                })
                .await
                .map_err(|e| format!("dino_encode_join_error:{e}"))?
            })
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
        pub fn load(
            _so_path: impl AsRef<Path>,
            _engine_path: impl AsRef<Path>,
        ) -> Result<Self, String> {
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
        pub fn load(
            _so_path: impl AsRef<Path>,
            _engine_path: impl AsRef<Path>,
        ) -> Result<Self, String> {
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
