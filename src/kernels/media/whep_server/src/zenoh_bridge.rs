//! Zenoh H.264 stream + video control bridge for `lingtu_whep`.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};
use tokio::sync::mpsc;

use crate::hub::{VideoControlEvent, VideoFrameInput};

pub struct ZenohHandles {
    rx_thread: Option<thread::JoinHandle<()>>,
    tx_thread: Option<thread::JoinHandle<()>>,
}

impl ZenohHandles {
    pub fn join(mut self) {
        if let Some(h) = self.rx_thread.take() {
            let _ = h.join();
        }
        if let Some(h) = self.tx_thread.take() {
            let _ = h.join();
        }
    }
}

pub fn start_zenoh_bridge(
    domain_id: i32,
    stop: Arc<AtomicBool>,
    frame_tx: mpsc::Sender<VideoFrameInput>,
    mut control_rx: mpsc::Receiver<VideoControlEvent>,
) -> Result<ZenohHandles, String> {
    let session = Arc::new(BusSession::open(domain_id, None)?);
    let sub: TypedSubscriber<msg::EncodedVideoFrame> = session.declare_typed_subscriber(
        topics::CAMERA_H264.wire_key,
        topics::CAMERA_H264.qos,
    )?;
    let pub_ctrl: TypedPublisher<msg::VideoControlCommand> = session.declare_typed_publisher(
        topics::CAMERA_VIDEO_CONTROL.wire_key,
        topics::CAMERA_VIDEO_CONTROL.qos,
    )?;

    let stop_rx = Arc::clone(&stop);
    let rx_thread = thread::Builder::new()
        .name("whep-zenoh-rx".to_owned())
        .spawn(move || {
            while !stop_rx.load(Ordering::Relaxed) {
                match sub.wait_take(Duration::from_millis(50)) {
                    Ok(Some((frame, _recv_ns))) => {
                        let input = VideoFrameInput {
                            width: frame.width,
                            height: frame.height,
                            sequence: frame.sequence,
                            generation: frame.generation,
                            pts_us: frame.pts_us,
                            is_keyframe: frame.is_keyframe,
                            bitrate_kbps: frame.bitrate_kbps,
                            encoder: frame.encoder,
                            data: frame.data,
                        };
                        if frame_tx.blocking_send(input).is_err() {
                            break;
                        }
                    }
                    Ok(None) => {}
                    Err(err) => {
                        eprintln!("lingtu_whep: H264 decode error: {err}");
                    }
                }
            }
            drop(sub);
        })
        .map_err(|e| format!("spawn zenoh rx thread failed: {e}"))?;

    let stop_tx = Arc::clone(&stop);
    let tx_thread = thread::Builder::new()
        .name("whep-zenoh-tx".to_owned())
        .spawn(move || {
            let _session_keepalive = session;
            while let Some(cmd) = control_rx.blocking_recv() {
                if stop_tx.load(Ordering::Relaxed) {
                    break;
                }
                let wire = msg::VideoControlCommand {
                    header: msg::Header {
                        stamp: now_msg_time(),
                        frame_id: "whep_server".to_owned(),
                    },
                    force_keyframe: cmd.force_keyframe,
                    target_bitrate_kbps: cmd.target_bitrate_kbps,
                    target_fps: 0,
                    reason: cmd.reason,
                };
                if let Err(err) = pub_ctrl.publish(&wire) {
                    eprintln!("lingtu_whep: publish video control failed: {err}");
                }
            }
            drop(pub_ctrl);
        })
        .map_err(|e| format!("spawn zenoh tx thread failed: {e}"))?;

    Ok(ZenohHandles {
        rx_thread: Some(rx_thread),
        tx_thread: Some(tx_thread),
    })
}

fn now_msg_time() -> msg::Time {
    let dur = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    msg::Time {
        sec: dur.as_secs() as i32,
        nanosec: dur.subsec_nanos(),
    }
}
