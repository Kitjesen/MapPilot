use std::collections::{BTreeMap, VecDeque};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use lingtu_map_core_rs::terrain_semantics::{encode_reset, TerrainSample};
use serde_json::json;

use crate::backends::{rescore_mask, SegMask, SurfaceSegmenter, VlmPriorClient};
use crate::png_codec::RgbImage;
use crate::policy::{PreferenceStore, PreferenceUpdate};
use crate::project::{
    project_lidar_ground, project_rgbd_with_ground_fill, CameraModel, ProjectionConfig,
    RigidTransform,
};

const MAX_CACHED_KEYFRAMES: usize = 8;

#[derive(Clone, Debug)]
pub struct SyncedFrame {
    pub rgb: RgbImage,
    pub depth_m: Vec<f32>,
    pub camera: CameraModel,
    pub map_from_camera: RigidTransform,
    pub body_z: f64,
    pub stamp_ns: i64,
    pub lidar_ground_xyz: Vec<[f32; 3]>,
}

#[derive(Clone)]
struct CachedKeyframe {
    frame: SyncedFrame,
    mask: SegMask,
}

#[derive(Clone, Debug)]
pub struct PreferenceCommandReply {
    pub reset_packet: Vec<u8>,
    pub rescored_samples: Vec<TerrainSample>,
    pub rejected_unsafe: Vec<String>,
    pub status_json: serde_json::Value,
}

#[derive(Default)]
struct VlmWakeSlot {
    pending: Option<(RgbImage, String, u64)>,
    shutdown: bool,
}

#[derive(Default)]
struct RuntimeStats {
    frames_processed: u64,
    samples_published: u64,
    rescore_runs: u64,
    last_frame_ts_ns: i64,
    last_seg_infer_ms: f64,
    last_argmax_pct: BTreeMap<String, f32>,
    last_error: String,
    vlm_inflight: bool,
    last_vlm_attempt: Option<Instant>,
}

pub struct SurfacePipeline {
    prefs: Arc<Mutex<PreferenceStore>>,
    segmenter: Arc<dyn SurfaceSegmenter>,
    vlm: Arc<dyn VlmPriorClient>,
    proj_cfg: ProjectionConfig,
    vlm_refresh_interval: Duration,
    cache: Mutex<VecDeque<CachedKeyframe>>,
    stats: Arc<Mutex<RuntimeStats>>,
    vlm_slot: Arc<(Mutex<VlmWakeSlot>, Condvar)>,
    worker: Option<JoinHandle<()>>,
    running: Arc<AtomicBool>,
}

impl SurfacePipeline {
    pub fn new(
        prefs: PreferenceStore,
        segmenter: Arc<dyn SurfaceSegmenter>,
        vlm: Arc<dyn VlmPriorClient>,
        proj_cfg: ProjectionConfig,
        vlm_refresh_interval: Duration,
    ) -> Self {
        let prefs = Arc::new(Mutex::new(prefs));
        let stats = Arc::new(Mutex::new(RuntimeStats::default()));
        let vlm_slot = Arc::new((Mutex::new(VlmWakeSlot::default()), Condvar::new()));
        let running = Arc::new(AtomicBool::new(true));

        let prefs_bg = Arc::clone(&prefs);
        let stats_bg = Arc::clone(&stats);
        let slot_bg = Arc::clone(&vlm_slot);
        let vlm_bg = Arc::clone(&vlm);
        let running_bg = Arc::clone(&running);

        let worker = thread::Builder::new()
            .name("surface-vlm-worker".to_owned())
            .spawn(move || {
                let (lock, cv) = &*slot_bg;
                while running_bg.load(Ordering::Relaxed) {
                    let job = {
                        let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
                        while guard.pending.is_none() && !guard.shutdown {
                            guard = cv.wait(guard).unwrap_or_else(|e| e.into_inner());
                        }
                        if guard.shutdown {
                            return;
                        }
                        guard.pending.take()
                    };
                    let Some((rgb, note, epoch)) = job else {
                        continue;
                    };
                    match vlm_bg.analyze(&rgb, &note) {
                        Ok(res) => {
                            let mut p = prefs_bg.lock().unwrap_or_else(|e| e.into_inner());
                            p.update_vlm_base(res.description, res.labels, res.latency_ms, epoch);
                        }
                        Err(err) => {
                            let mut p = prefs_bg.lock().unwrap_or_else(|e| e.into_inner());
                            let _ = p.take_force_vlm_refresh();
                            let mut st = stats_bg.lock().unwrap_or_else(|e| e.into_inner());
                            st.last_error = format!("VLM refresh: {err}");
                        }
                    }
                    let mut st = stats_bg.lock().unwrap_or_else(|e| e.into_inner());
                    st.vlm_inflight = false;
                }
            })
            .ok();

        Self {
            prefs,
            segmenter,
            vlm,
            proj_cfg,
            vlm_refresh_interval,
            cache: Mutex::new(VecDeque::with_capacity(MAX_CACHED_KEYFRAMES)),
            stats,
            vlm_slot,
            worker,
            running,
        }
    }

    fn maybe_trigger_vlm(&self, rgb: &RgbImage) {
        if !self.vlm.configured() {
            return;
        }
        let now = Instant::now();
        let (should_run, note, epoch) = {
            let p = self.prefs.lock().unwrap_or_else(|e| e.into_inner());
            let mut st = self.stats.lock().unwrap_or_else(|e| e.into_inner());
            if st.vlm_inflight {
                return;
            }
            let elapsed = st
                .last_vlm_attempt
                .is_none_or(|prev| !self.vlm_refresh_interval.is_zero() && now.duration_since(prev) >= self.vlm_refresh_interval);
            let need = !p.has_vlm_base() || p.force_vlm_refresh_pending() || elapsed;
            if !need {
                return;
            }
            st.vlm_inflight = true;
            st.last_vlm_attempt = Some(now);
            (true, p.instruction().to_owned(), p.epoch())
        };
        if should_run {
            let (lock, cv) = &*self.vlm_slot;
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            guard.pending = Some((rgb.clone(), note, epoch));
            cv.notify_one();
        }
    }

    /// Fast-path frame processing: triggers background VLM without blocking, segments RGB, projects
    /// RGB-D + water ground-plane fill + LiDAR points, and caches the keyframe for instant re-scoring.
    pub fn process_frame(&self, frame: SyncedFrame) -> Result<Vec<TerrainSample>, String> {
        self.maybe_trigger_vlm(&frame.rgb);

        let active_labels = {
            let p = self.prefs.lock().unwrap_or_else(|e| e.into_inner());
            p.active_labels()
        };
        let mask = match self.segmenter.segment(&frame.rgb, &active_labels) {
            Ok(m) => m,
            Err(err) => {
                let mut st = self.stats.lock().unwrap_or_else(|e| e.into_inner());
                st.last_error = err.clone();
                return Err(err);
            }
        };

        let samples = self.project_with_mask(&frame, &mask.risk, &mask.steppable, &mask.preferred)?;
        {
            let mut st = self.stats.lock().unwrap_or_else(|e| e.into_inner());
            st.frames_processed = st.frames_processed.saturating_add(1);
            st.samples_published = st.samples_published.saturating_add(samples.len() as u64);
            st.last_frame_ts_ns = frame.stamp_ns;
            st.last_seg_infer_ms = mask.infer_ms;
            st.last_argmax_pct = mask.argmax_pct.clone();
            st.last_error.clear();
        }
        {
            let mut cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
            if cache.len() >= MAX_CACHED_KEYFRAMES {
                cache.pop_front();
            }
            cache.push_back(CachedKeyframe { frame, mask });
        }
        Ok(samples)
    }

    fn project_with_mask(
        &self,
        frame: &SyncedFrame,
        risk: &[u8],
        steppable: &[u8],
        preferred: &[u8],
    ) -> Result<Vec<TerrainSample>, String> {
        let mut out = project_rgbd_with_ground_fill(
            risk,
            steppable,
            preferred,
            &frame.depth_m,
            &frame.camera,
            &frame.map_from_camera,
            frame.body_z,
            &self.proj_cfg,
        )?;
        let lidar = project_lidar_ground(
            &frame.lidar_ground_xyz,
            risk,
            steppable,
            preferred,
            &frame.depth_m,
            &frame.camera,
            &frame.map_from_camera,
            frame.body_z,
            &self.proj_cfg,
        )?;
        out.extend(lidar);
        Ok(out)
    }

    /// Updates operator preferences, triggers VLM if instruction changed, and immediately re-scores
    /// all cached recent keyframes so existing hazards/preferences update without waiting for new motion.
    pub fn apply_preferences(
        &self,
        update: PreferenceUpdate,
        now_ns: i64,
    ) -> Result<PreferenceCommandReply, String> {
        let out = {
            let mut p = self.prefs.lock().unwrap_or_else(|e| e.into_inner());
            p.apply_update(update)?
        };
        let active_labels = &out.snapshot.labels;

        let mut rescored_samples = Vec::new();
        let mut latest_rgb = None;
        {
            let mut cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(last) = cache.back() {
                latest_rgb = Some(last.frame.rgb.clone());
            }
            for item in cache.iter_mut() {
                let (r, s, pref) = rescore_mask(&item.mask, active_labels);
                item.mask.risk = r;
                item.mask.steppable = s;
                item.mask.preferred = pref;
                if let Ok(mut pts) = self.project_with_mask(
                    &item.frame,
                    &item.mask.risk,
                    &item.mask.steppable,
                    &item.mask.preferred,
                ) {
                    rescored_samples.append(&mut pts);
                }
            }
        }

        if out.changed_instruction {
            if let Some(rgb) = latest_rgb {
                self.maybe_trigger_vlm(&rgb);
            }
        }

        {
            let mut st = self.stats.lock().unwrap_or_else(|e| e.into_inner());
            st.rescore_runs = st.rescore_runs.saturating_add(1);
            st.samples_published = st.samples_published.saturating_add(rescored_samples.len() as u64);
        }

        let mut status = self.status_json();
        if let Some(obj) = status.as_object_mut() {
            obj.insert("rejected_unsafe".to_owned(), json!(out.rejected_unsafe));
            obj.insert("rescored_samples".to_owned(), json!(rescored_samples.len()));
        }
        Ok(PreferenceCommandReply {
            reset_packet: encode_reset(now_ns),
            rescored_samples,
            rejected_unsafe: out.rejected_unsafe,
            status_json: status,
        })
    }

    pub fn record_runtime_error(&self, err: impl Into<String>) {
        let mut st = self.stats.lock().unwrap_or_else(|e| e.into_inner());
        st.last_error = err.into();
    }

    pub fn status_json(&self) -> serde_json::Value {
        let snap = {
            let p = self.prefs.lock().unwrap_or_else(|e| e.into_inner());
            p.snapshot()
        };
        let st = self.stats.lock().unwrap_or_else(|e| e.into_inner());
        let cached = self.cache.lock().unwrap_or_else(|e| e.into_inner()).len();
        json!({
            "ok": true,
            "available": true,
            "runtime": "rust",
            "active": !snap.labels.is_empty(),
            "description": snap.description,
            "labels": snap.labels,
            "overrides": snap.overrides,
            "instruction": snap.instruction,
            "vlm_calls": snap.vlm_calls,
            "last_vlm_latency_ms": snap.last_vlm_latency_ms,
            "vlm_configured": self.vlm.configured(),
            "vlm_inflight": st.vlm_inflight,
            "segmenter_endpoint": self.segmenter.endpoint_label(),
            "frames_processed": st.frames_processed,
            "samples_published": st.samples_published,
            "rescore_runs": st.rescore_runs,
            "cached_keyframes": cached,
            "last_frame_ts_ns": st.last_frame_ts_ns,
            "last_seg_infer_ms": st.last_seg_infer_ms,
            "last_argmax_pct": st.last_argmax_pct,
            "last_error": st.last_error,
        })
    }
}

impl Drop for SurfacePipeline {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        {
            let (lock, cv) = &*self.vlm_slot;
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            guard.shutdown = true;
            cv.notify_all();
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backends::VlmPriorResult;
    use crate::policy::SurfaceRule;

    struct SlowVlm;
    impl VlmPriorClient for SlowVlm {
        fn configured(&self) -> bool {
            true
        }
        fn analyze(&self, _rgb: &RgbImage, _extra_prompt: &str) -> Result<VlmPriorResult, String> {
            thread::sleep(Duration::from_millis(80));
            let mut labels = BTreeMap::new();
            labels.insert(
                "grass".into(),
                SurfaceRule {
                    risk: 0.25,
                    steppable: 1.0,
                    preferred_area: 0.0,
                },
            );
            labels.insert(
                "dirt_path".into(),
                SurfaceRule {
                    risk: 0.0,
                    steppable: 1.0,
                    preferred_area: 1.0,
                },
            );
            Ok(VlmPriorResult {
                description: "path beside grass".into(),
                labels,
                latency_ms: 80.0,
            })
        }
    }

    struct FastMockSeg;
    impl SurfaceSegmenter for FastMockSeg {
        fn endpoint_label(&self) -> String {
            "mock://seg".into()
        }
        fn segment(&self, rgb: &RgbImage, _labels: &BTreeMap<String, SurfaceRule>) -> Result<SegMask, String> {
            let n = (rgb.width as usize) * (rgb.height as usize);
            Ok(SegMask {
                width: rgb.width,
                height: rgb.height,
                vocab: vec!["grass".into(), "dirt path".into()],
                argmax: vec![0; n],
                risk: vec![64; n],
                steppable: vec![255; n],
                preferred: vec![0; n],
                argmax_pct: [("grass".into(), 100.0)].into(),
                infer_ms: 1.0,
            })
        }
    }

    #[test]
    fn fast_path_never_blocks_on_slow_vlm_and_rescore_updates_cached_frames() {
        let pipe = SurfacePipeline::new(
            PreferenceStore::new(None),
            Arc::new(FastMockSeg),
            Arc::new(SlowVlm),
            ProjectionConfig {
                stride: 2,
                ..Default::default()
            },
            Duration::from_secs(60),
        );

        let frame = SyncedFrame {
            rgb: RgbImage::new(8, 8, vec![100; 192]).unwrap(),
            depth_m: vec![2.0; 64],
            camera: CameraModel {
                fx: 100.0,
                fy: 100.0,
                cx: 4.0,
                cy: 4.0,
                width: 8,
                height: 8,
            },
            map_from_camera: RigidTransform {
                rot: [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
                trans: [0.0, 0.0, 0.2],
            },
            body_z: 0.2,
            stamp_ns: 1_000_000,
            lidar_ground_xyz: Vec::new(),
        };

        let t0 = Instant::now();
        let samples = pipe.process_frame(frame).unwrap();
        assert!(t0.elapsed() < Duration::from_millis(50), "fast path blocked on 80ms VLM!");
        assert!(!samples.is_empty());
        assert!(samples.iter().all(|s| s.risk == 64));

        // Changing operator preference re-scores cached keyframe immediately with reset packet.
        let reply = pipe
            .apply_preferences(
                PreferenceUpdate {
                    avoid: vec!["grass".into()],
                    ..Default::default()
                },
                2_000_000,
            )
            .unwrap();
        assert_eq!(
            lingtu_map_core_rs::terrain_semantics::decode_reset(&reply.reset_packet),
            Some(2_000_000)
        );
        assert!(!reply.rescored_samples.is_empty());
        assert!(reply.rescored_samples.iter().all(|s| s.risk == 255 && s.steppable == 0));

        // Slow VLM finishes asynchronously without hanging or failing.
        thread::sleep(Duration::from_millis(120));
        let status = pipe.status_json();
        assert_eq!(status["vlm_calls"], 1);
    }
}
