//! Deterministic offline mock backends for `lingtu_follow_rt` tests.

use std::collections::VecDeque;

use lingtu_follow_core::{Detection2D, ImageBgr};
use parking_lot::Mutex;
use serde_json::Value;

use super::{AppearanceBackend, BoxFuture, DetectorBackend, VlmBackend};

/// Deterministic offline 2D detector queue/static response.
pub struct MockDetectorBackend {
    ready: bool,
    detections: Mutex<Vec<Detection2D>>,
}

impl MockDetectorBackend {
    pub fn new(ready: bool, detections: Vec<Detection2D>) -> Self {
        Self {
            ready,
            detections: Mutex::new(detections),
        }
    }

    pub fn set_detections(&self, detections: Vec<Detection2D>) {
        *self.detections.lock() = detections;
    }
}

impl DetectorBackend for MockDetectorBackend {
    fn ready(&self) -> bool {
        self.ready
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
        let out = self.detections.lock().clone();
        Box::pin(async move { Ok(out) })
    }
}

/// Deterministic offline DINO/CLIP feature encoder.
pub struct MockAppearanceBackend {
    dino_dim: usize,
    clip_dim: usize,
    dino_ready: bool,
    clip_ready: bool,
}

impl MockAppearanceBackend {
    pub fn new(dino_ready: bool, clip_ready: bool) -> Self {
        Self {
            dino_dim: 384,
            clip_dim: 512,
            dino_ready,
            clip_ready,
        }
    }
}

impl AppearanceBackend for MockAppearanceBackend {
    fn has_dino(&self) -> bool {
        self.dino_ready
    }

    fn has_clip(&self) -> bool {
        self.clip_ready
    }

    fn encode_dino<'a>(
        &'a self,
        crops_bgr: &'a [ImageBgr],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        let enabled = self.dino_ready;
        let dim = self.dino_dim;
        let n = crops_bgr.len();
        Box::pin(async move {
            if !enabled {
                return Err("mock_dino_disabled".to_owned());
            }
            let mut out = Vec::with_capacity(n);
            for (idx, crop) in crops_bgr.iter().enumerate() {
                let mut v = vec![0.0_f32; dim];
                let mean = if crop.data.is_empty() {
                    1.0
                } else {
                    (crop.data[0] as f32).max(1.0)
                };
                v[idx % dim] = mean;
                v[(idx + 1) % dim] = 0.25;
                out.push(v);
            }
            Ok(out)
        })
    }

    fn encode_clip_images<'a>(
        &'a self,
        crops_bgr: &'a [ImageBgr],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        let enabled = self.clip_ready;
        let dim = self.clip_dim;
        let n = crops_bgr.len();
        Box::pin(async move {
            if !enabled {
                return Err("mock_clip_disabled".to_owned());
            }
            let mut out = Vec::with_capacity(n);
            for idx in 0..n {
                let mut v = vec![0.0_f32; dim];
                v[idx % dim] = 1.0;
                out.push(v);
            }
            Ok(out)
        })
    }

    fn encode_clip_text<'a>(
        &'a self,
        texts: &'a [String],
    ) -> BoxFuture<'a, Result<Vec<Vec<f32>>, String>> {
        let enabled = self.clip_ready;
        let dim = self.clip_dim;
        let n = texts.len();
        Box::pin(async move {
            if !enabled {
                return Err("mock_clip_disabled".to_owned());
            }
            let mut v = vec![0.0_f32; dim];
            v[0] = 1.0;
            Ok(vec![v; n])
        })
    }
}

/// Deterministic offline VLM client returning queued responses or a default string.
pub struct MockVlmBackend {
    available: bool,
    responses: Mutex<VecDeque<Result<String, String>>>,
    default_reply: String,
    calls: Mutex<Vec<Value>>,
}

impl MockVlmBackend {
    pub fn new(available: bool, default_reply: impl Into<String>) -> Self {
        Self {
            available,
            responses: Mutex::new(VecDeque::new()),
            default_reply: default_reply.into(),
            calls: Mutex::new(Vec::new()),
        }
    }

    pub fn push_reply(&self, reply: Result<String, String>) {
        self.responses.lock().push_back(reply);
    }

    pub fn recorded_calls(&self) -> Vec<Value> {
        self.calls.lock().clone()
    }
}

impl VlmBackend for MockVlmBackend {
    fn is_available(&self) -> bool {
        self.available
    }

    fn chat<'a>(
        &'a self,
        messages: Value,
        _temperature: f64,
    ) -> BoxFuture<'a, Result<String, String>> {
        self.calls.lock().push(messages);
        let available = self.available;
        let next = self.responses.lock().pop_front();
        let fallback = self.default_reply.clone();
        Box::pin(async move {
            if !available {
                return Err("vlm_unavailable".to_owned());
            }
            next.unwrap_or(Ok(fallback))
        })
    }
}
