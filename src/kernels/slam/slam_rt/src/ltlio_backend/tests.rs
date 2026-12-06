use std::sync::Arc;
use std::time::Instant;

use crate::map_chunks::ChunkPoint;
use crate::native_relocalizer::GlobalLocalizer;
use crate::online_loop::OnlineMappingConfig;
use crate::types::{PointXyzit, Pose3d, RelocalizationSearch, SlamBackend, SlamMode, SlamState};

use super::*;
use std::sync::Barrier;

// Verify 1-2 transient rejections while tracking hold Tracking; >=3 degrade and >=5 lose tracking.
#[test]
fn rejection_hysteresis_filters_single_frame_spikes() {
    assert_eq!(rejected_scan_state(SlamState::Tracking, 1), SlamState::Tracking);
    assert_eq!(rejected_scan_state(SlamState::Tracking, 2), SlamState::Tracking);
    assert_eq!(rejected_scan_state(SlamState::Tracking, 3), SlamState::Degraded);
    assert_eq!(rejected_scan_state(SlamState::Tracking, 4), SlamState::Degraded);
    assert_eq!(rejected_scan_state(SlamState::Tracking, 5), SlamState::Lost);
    // Non-tracking states (e.g. recovering from Degraded/Lost) cannot mask rejections as Tracking.
    assert_eq!(rejected_scan_state(SlamState::Degraded, 1), SlamState::Degraded);
    assert_eq!(rejected_scan_state(SlamState::Lost, 1), SlamState::Degraded);
    assert_eq!(rejected_scan_state(SlamState::Localizing, 1), SlamState::Degraded);
}

// Verify odometry_only frontend reset restores identity map_odom_tf instead of clearing TF.
#[test]
fn odometry_reset_restores_identity_tf() {
    let mut backend = LtlioBackend::new();
    assert!(backend.configure(&SlamConfig::default()).ok);
    let dyn_backend: &mut dyn SlamBackend = &mut backend;
    assert!(dyn_backend.start_odometry().ok);
    assert!(backend.odometry_only);
    assert_eq!(backend.outputs().mode, "odometry");

    backend.reset_frontend_keeping_map();
    let after = backend.outputs();
    assert_eq!(after.mode, "odometry");
    let tf = after.map_odom_tf.expect("odometry reset must keep identity TF");
    assert_eq!(tf.pose, Pose3d::default());

    // Localization reset must still clear map_odom_tf until relocalized.
    backend.odometry_only = false;
    backend.mode = SlamMode::Localization;
    backend.reset_frontend_keeping_map();
    assert!(backend.outputs().map_odom_tf.is_none());
}

// Verify reset clears relocalization progress state and restore_mapping_loaded starts elapsed timer.
#[test]
fn reloc_progress_reset_and_restore() {
    let mut backend = LtlioBackend::new();
    assert!(backend.configure(&SlamConfig::default()).ok);

    backend.reloc_attempt = 4;
    backend
        .reloc_progress
        .set(crate::native_relocalizer::RELOC_PHASE_GLOBAL_SEARCH, 500);
    backend.localizing_since = Some(Instant::now() - std::time::Duration::from_secs(5));
    assert!(backend.reset().ok);
    assert_eq!(backend.reloc_attempt, 0);
    assert!(backend.localizing_since.is_none());
    assert_eq!(backend.reloc_progress.snapshot().0, "waiting_scan");

    let dir = std::env::temp_dir().join(format!(
        "lingtu-ltlio-restore-progress-{}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("create temp dir");
    let mut ol = OnlineLoopBackend::new(OnlineMappingConfig::default()).expect("online loop");
    let sparse = vec![PointXyzit {
        x: 1.0,
        y: 0.5,
        z: 0.2,
        intensity: 1.0,
        offset_time_ns: 0,
        line: 0,
        tag: 0,
    }];
    ol.append_keyframe(1.0, &Pose3d::default(), None, &sparse, false)
        .expect("append keyframe");
    ol.write_archive(&dir, &[], [0.0; 3])
        .expect("write archive");
    let map_pcd = dir.join("map.pcd");
    let restore_st = backend.restore_mapping_loaded(map_pcd.to_str().unwrap());
    assert!(restore_st.ok, "restore_mapping_loaded failed: {}", restore_st.message);
    assert!(backend.localizing_since.is_some());
    std::thread::sleep(std::time::Duration::from_millis(15));
    let progress = backend.outputs().relocalization_progress;
    assert!(progress.active);
    assert_eq!(progress.phase, "waiting_scan");
    assert_eq!(progress.attempt, 1);
    assert!(progress.elapsed_s > 0.0);
    let _ = fs::remove_dir_all(&dir);
}

// Verify worker phase written during async global relocalization is not clobbered by spawn-time reset.
#[test]
fn async_reloc_keeps_worker_phase() {
    use crate::native_relocalizer::GlobalLocalizationResult;

    struct BarrierLocalizer {
        entered: Arc<Barrier>,
        release: Arc<Barrier>,
    }

    impl GlobalLocalizer for BarrierLocalizer {
        fn available(&self) -> bool {
            true
        }
        fn set_map(&mut self, _: &[ChunkPoint]) -> Result<(), String> {
            Ok(())
        }
        fn has_map(&self) -> bool {
            true
        }
        fn localize(&self, _: &[ChunkPoint], _: &[f64; 9]) -> GlobalLocalizationResult {
            self.entered.wait();
            self.release.wait();
            GlobalLocalizationResult {
                success: false,
                message: "mock_done".to_owned(),
                ..GlobalLocalizationResult::default()
            }
        }
    }

    let dir = std::env::temp_dir().join(format!(
        "lingtu-ltlio-async-progress-{}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("create temp dir");
    let map_pcd = dir.join("map.pcd");
    fs::write(
        &map_pcd,
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 4\nDATA ascii\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n",
    )
    .expect("write pcd");

    let entered = Arc::new(Barrier::new(2));
    let release = Arc::new(Barrier::new(2));
    let mut backend = LtlioBackend::with_global_localizer(Box::new(BarrierLocalizer {
        entered: Arc::clone(&entered),
        release: Arc::clone(&release),
    }));
    assert!(backend.configure(&SlamConfig::default()).ok);
    assert!(backend.load_map(map_pcd.to_str().unwrap()).ok);
    backend.outputs.odometry_odom_body = Some(Pose3d::default());
    backend.latest_registered_body = vec![ChunkPoint {
        x: 1.0,
        y: 0.0,
        z: 0.0,
        intensity: 1.0,
    }];

    let st = backend.start_relocalize_async(None, RelocalizationSearch::Global);
    assert!(st.ok, "start_relocalize_async failed: {}", st.message);
    entered.wait();
    let snap = backend.outputs().relocalization_progress;
    assert!(snap.active);
    assert_eq!(snap.phase, "global_search");
    assert_eq!(snap.attempt, 1);
    release.wait();
    backend.cancel_relocalize_async();
    let _ = fs::remove_dir_all(&dir);
}
