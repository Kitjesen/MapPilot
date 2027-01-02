//! Pluggable detector, appearance encoder, and VLM backends for `lingtu_follow_rt`.

pub mod doso_gateway;
pub mod mock;
pub mod remote_http;
pub mod trt_ffi;

use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;

use lingtu_follow_core::{BBox2D, Detection2D, ImageBgr};
use serde_json::Value;

pub use doso_gateway::DosoGatewayVlmBackend;
pub use mock::{MockAppearanceBackend, MockDetectorBackend, MockVlmBackend};
pub use remote_http::{OpenAiVlmBackend, RemoteVisionBackend};
pub use trt_ffi::{TrtDinoBackend, TrtYoloBackend};

pub type BoxFuture<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

#[derive(Debug, Clone, Copy, Default)]
pub struct BackendCapabilities {
    pub detector_ready: bool,
    pub has_clip: bool,
    pub has_vlm: bool,
    pub has_dino: bool,
}

/// 2D person detector backend (`YOLO TRT`, remote `/observe`, or deterministic mock).
pub trait DetectorBackend: Send + Sync {
    fn ready(&self) -> bool;

    fn has_internal_tracker(&self) -> bool {
        false
    }

    fn detect<'a>(
        &'a self,
        bgr: &'a ImageBgr,
        prompt: &'a str,
        confidence: f32,
        source_ts: f64,
        stream_id: &'a str,
        source_generation: u64,
    ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>>;

    /// Zero-copy detection taking a shared `Arc<ImageBgr>` so blocking FFI / JPEG workers
    /// avoid cloning the full BGR frame. Defaults to forwarding to `detect`.
    fn detect_arc<'a>(
        &'a self,
        bgr: Arc<ImageBgr>,
        prompt: &'a str,
        confidence: f32,
        source_ts: f64,
        stream_id: &'a str,
        source_generation: u64,
    ) -> BoxFuture<'a, Result<Vec<Detection2D>, String>> {
        Box::pin(async move {
            self.detect(&bgr, prompt, confidence, source_ts, stream_id, source_generation)
                .await
        })
    }
}

/// Appearance embedding backend for DINO re-ID (384-d) and optional CLIP scoring.
pub trait AppearanceBackend: Send + Sync {
    fn has_dino(&self) -> bool {
        false
    }

    fn has_clip(&self) -> bool {
        false
    }

    fn encode_dino<'a>(
        &'a self,
        crops_bgr: &'a [ImageBgr],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>>;

    /// Zero-crop batched DINO encoding directly from a shared full frame and ROI boxes.
    /// Defaults to cropping and delegating to `encode_dino`.
    fn encode_dino_rois<'a>(
        &'a self,
        frame: Arc<ImageBgr>,
        bboxes: Vec<BBox2D>,
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        Box::pin(async move {
            let crops: Vec<ImageBgr> = bboxes
                .into_iter()
                .filter_map(|b| lingtu_follow_core::codec::crop_bgr(&frame, b.map(f64::from), 10))
                .collect();
            if crops.is_empty() {
                return Ok(Vec::new());
            }
            self.encode_dino(&crops).await
        })
    }

    fn encode_clip_images<'a>(
        &'a self,
        _crops_bgr: &'a [ImageBgr],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        Box::pin(async { Err("clip_image_unsupported".to_owned()) })
    }

    fn encode_clip_text<'a>(
        &'a self,
        _texts: &'a [String],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        Box::pin(async { Err("clip_text_unsupported".to_owned()) })
    }
}

/// Asynchronous Vision-Language Model client for selection, review, and re-ID verification.
pub trait VlmBackend: Send + Sync {
    fn is_available(&self) -> bool;

    fn chat<'a>(
        &'a self,
        messages: Value,
        temperature: f64,
    ) -> BoxFuture<'a, Result<String, String>>;
}
