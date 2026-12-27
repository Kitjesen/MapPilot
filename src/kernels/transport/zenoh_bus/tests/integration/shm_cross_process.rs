//! Cross-process SHM stress test for `lingtu_zenoh_bus`.
//!
//! Spawns a real child OS process using the test binary itself and exchanges 40 consecutive
//! 24 KiB payloads bidirectionally with default SHM enabled:
//! - Parent -> Child via `publish_bytes` (Zenoh `transport_optimization` implicit SHM)
//! - Child -> Parent via `publish_in_place` (explicit shared `ShmProvider` SHM)
//!
//! Under Linux's default 64 MiB `RLIMIT_MEMLOCK`, this directly guards against oversized or
//! duplicate SHM pools failing `mlock()` with `ENOMEM` on peer segment attachment after frame #1.

use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use lingtu_zenoh_bus::{BusSession, QosProfile};

const CHILD_ROLE_ENV: &str = "LINGTU_SHM_XPROC_CHILD";
const MESH_CHILD_ID_ENV: &str = "LINGTU_MESH_XPROC_PUB_ID";
const STREAM_DOMAIN: i32 = 184;
const FALLBACK_DOMAIN: i32 = 185;
const MESH_DOMAIN: i32 = 186;
const FRAME_COUNT: u32 = 40;
const PAYLOAD_BYTES: usize = 24 * 1024;
const KEY_P2C: &str = "rt/test/shm_xproc_p2c";
const KEY_C2P: &str = "rt/test/shm_xproc_c2p";
const KEY_MESH_PUB: &str = "rt/test/mesh_fanin";

struct ChildGuard(Child);

impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn wait_until(timeout: Duration, mut pred: impl FnMut() -> bool) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if pred() {
            return true;
        }
        thread::sleep(Duration::from_millis(15));
    }
    pred()
}

fn fill_payload(buf: &mut [u8], seq: u32, tag: u8) {
    buf[..4].copy_from_slice(&seq.to_le_bytes());
    let fill = tag.wrapping_add(seq as u8);
    for (idx, byte) in buf[4..].iter_mut().enumerate() {
        *byte = fill.wrapping_add((idx & 0xFF) as u8);
    }
}

fn verify_payload(buf: &[u8], expected_seq: u32, tag: u8) {
    assert_eq!(buf.len(), PAYLOAD_BYTES, "unexpected payload length for seq={expected_seq}");
    let got_seq = u32::from_le_bytes(buf[..4].try_into().unwrap());
    assert_eq!(got_seq, expected_seq, "out-of-order or corrupt frame sequence");
    let fill = tag.wrapping_add(expected_seq as u8);
    assert_eq!(buf[4], fill);
    let last_idx = PAYLOAD_BYTES - 5;
    assert_eq!(buf[PAYLOAD_BYTES - 1], fill.wrapping_add((last_idx & 0xFF) as u8));
}

fn run_child_peer() {
    let sess = BusSession::open(STREAM_DOMAIN, None).expect("child BusSession::open");
    let sub = sess
        .declare_subscriber(KEY_P2C, QosProfile::LidarPointcloud)
        .expect("child subscriber");
    let pub_ = sess
        .declare_publisher(KEY_C2P, QosProfile::LidarPointcloud)
        .expect("child publisher");

    assert!(
        wait_until(Duration::from_secs(5), || {
            sub.matched_publishers() >= 1 && pub_.matched_subscribers() >= 1
        }),
        "child did not match parent peer"
    );

    for seq in 0..FRAME_COUNT {
        let sample = sub
            .wait_take(Duration::from_secs(3))
            .unwrap_or_else(|| panic!("child stalled waiting for parent frame {seq}/{FRAME_COUNT}"));
        verify_payload(&sample.as_bytes(), seq, 0x31);

        let used_shm = pub_
            .publish_in_place(PAYLOAD_BYTES, u64::from(seq) + 1, |slot| {
                fill_payload(slot, seq, 0x7A);
            })
            .unwrap_or_else(|e| panic!("child publish_in_place failed at frame {seq}: {e}"));
        if sess.shm_enabled() {
            assert!(
                used_shm,
                "expected explicit SHM publish on child frame {seq}"
            );
        }
    }
}

#[test]
fn cross_process_shm_stream_no_stall() {
    if std::env::var_os(CHILD_ROLE_ENV).is_some() {
        run_child_peer();
        return;
    }

    let exe = std::env::current_exe().expect("current test binary path");
    let mut child = ChildGuard(
        Command::new(exe)
            .args([
                "--exact",
                "shm_cross_process::cross_process_shm_stream_no_stall",
                "--nocapture",
            ])
            .env(CHILD_ROLE_ENV, "1")
            .env_remove("LINGTU_ZENOH_DISABLE_SHM")
            .stdin(Stdio::null())
            .stdout(Stdio::inherit())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn SHM cross-process child"),
    );

    let sess = BusSession::open(STREAM_DOMAIN, None).expect("parent BusSession::open");
    let pub_ = sess
        .declare_publisher(KEY_P2C, QosProfile::LidarPointcloud)
        .expect("parent publisher");
    let sub = sess
        .declare_subscriber(KEY_C2P, QosProfile::LidarPointcloud)
        .expect("parent subscriber");

    assert!(
        wait_until(Duration::from_secs(5), || {
            pub_.matched_subscribers() >= 1 && sub.matched_publishers() >= 1
        }),
        "parent did not match child peer"
    );
    // Allow Zenoh subscription routing propagation after liveliness match.
    thread::sleep(Duration::from_millis(50));

    let mut tx_buf = vec![0u8; PAYLOAD_BYTES];
    for seq in 0..FRAME_COUNT {
        fill_payload(&mut tx_buf, seq, 0x31);
        pub_.publish_bytes(&tx_buf)
            .unwrap_or_else(|e| panic!("parent publish_bytes failed at frame {seq}: {e}"));

        let reply = sub
            .wait_take(Duration::from_secs(3))
            .unwrap_or_else(|| panic!("parent stalled waiting for child reply frame {seq}/{FRAME_COUNT}"));
        assert_eq!(reply.source_ns, u64::from(seq) + 1);
        verify_payload(&reply.as_bytes(), seq, 0x7A);
    }

    let status = child.0.wait().expect("wait child");
    assert!(status.success(), "child peer failed with status {status}");
}

// Verify payloads larger than the SHM pool fall back to standard ZBytes without stalling SHM.
#[test]
fn oversized_payload_heap_fallback() {
    let s1 = BusSession::open(FALLBACK_DOMAIN, None).expect("open pub session");
    let s2 = BusSession::open(FALLBACK_DOMAIN, None).expect("open sub session");

    let sub = s2
        .declare_subscriber("rt/test/shm_fallback", QosProfile::MapCloud)
        .expect("fallback subscriber");
    let pub_ = s1
        .declare_publisher("rt/test/shm_fallback", QosProfile::MapCloud)
        .expect("fallback publisher");
    assert!(wait_until(Duration::from_secs(3), || {
        pub_.matched_subscribers() >= 1
    }));
    thread::sleep(Duration::from_millis(40));

    let pool_bytes = s1.connectivity().shm_pool_bytes;
    let big_len = pool_bytes + 1024 * 1024;
    let used_shm = pub_
        .publish_in_place(big_len, 777, |slot| {
            slot[0] = 0xAB;
            slot[big_len / 2] = 0xCD;
            slot[big_len - 1] = 0xEF;
        })
        .expect("oversized publish_in_place must fall back to ZBytes");
    assert!(
        !used_shm,
        "{big_len}-byte payload should exceed {pool_bytes}-byte SHM pool and fall back"
    );

    let rx_big = sub
        .wait_take(Duration::from_secs(5))
        .expect("expected oversized fallback payload");
    assert_eq!(rx_big.source_ns, 777);
    {
        let payload = rx_big.as_bytes();
        assert_eq!(payload.len(), big_len);
        assert_eq!(payload[0], 0xAB);
        assert_eq!(payload[big_len / 2], 0xCD);
        assert_eq!(payload[big_len - 1], 0xEF);
    }

    // Confirm normal SHM allocation continues cleanly right after an oversized fallback.
    let small_len = 32 * 1024;
    let used_shm_after = pub_
        .publish_in_place(small_len, 888, |slot| {
            slot.fill(0x5A);
        })
        .expect("subsequent 32 KiB publish_in_place");
    if s1.shm_enabled() {
        assert!(used_shm_after, "expected SHM allocation after fallback");
    }
    let rx_small = sub
        .wait_take(Duration::from_secs(3))
        .expect("expected subsequent SHM payload");
    assert_eq!(rx_small.source_ns, 888);
    {
        let payload = rx_small.as_bytes();
        assert_eq!(payload.len(), small_len);
        assert_eq!(payload[0], 0x5A);
        assert_eq!(payload[small_len - 1], 0x5A);
    }
}

// Guards against Windows SO_REUSEADDR port collision when multiple peer processes open
// BusSession simultaneously on the same domain (as in MuJoCo stage-1 startup).
#[test]
fn concurrent_process_seed_mesh() {
    if let Ok(pub_id_str) = std::env::var(MESH_CHILD_ID_ENV) {
        let pub_id: u8 = pub_id_str.parse().expect("pub_id");
        let sess = BusSession::open(MESH_DOMAIN, None).expect("mesh child BusSession::open");
        let pub_ = sess
            .declare_publisher(KEY_MESH_PUB, QosProfile::SensorStream)
            .expect("mesh child publisher");
        let payload = [pub_id, 0xAA, 0x55, pub_id ^ 0xFF];
        let deadline = Instant::now() + Duration::from_secs(8);
        while Instant::now() < deadline {
            let _ = pub_.publish_bytes(&payload);
            if pub_.matched_subscribers() >= 1 {
                for _ in 0..8 {
                    let _ = pub_.publish_bytes(&payload);
                    thread::sleep(Duration::from_millis(25));
                }
                return;
            }
            thread::sleep(Duration::from_millis(25));
        }
        panic!("mesh child {pub_id} never matched subscriber");
    }

    let exe = std::env::current_exe().expect("current test binary path");
    let mut children = Vec::new();
    for pub_id in 0u8..4 {
        children.push(ChildGuard(
            Command::new(&exe)
                .args([
                    "--exact",
                    "shm_cross_process::concurrent_process_seed_mesh",
                    "--nocapture",
                ])
                .env(MESH_CHILD_ID_ENV, pub_id.to_string())
                .stdin(Stdio::null())
                .stdout(Stdio::inherit())
                .stderr(Stdio::inherit())
                .spawn()
                .expect("spawn concurrent mesh publisher"),
        ));
    }

    let sess = BusSession::open(MESH_DOMAIN, None).expect("mesh parent BusSession::open");
    let sub = sess
        .declare_subscriber(KEY_MESH_PUB, QosProfile::SensorStream)
        .expect("mesh parent subscriber");

    let mut seen = [false; 4];
    let deadline = Instant::now() + Duration::from_secs(10);
    while Instant::now() < deadline && !seen.iter().all(|&s| s) {
        if let Some(sample) = sub.wait_take(Duration::from_millis(100)) {
            let payload = sample.as_bytes();
            if payload.len() == 4 && payload[1] == 0xAA {
                let id = payload[0] as usize;
                if id < seen.len() {
                    seen[id] = true;
                }
            }
        }
    }
    assert!(
        seen.iter().all(|&s| s),
        "expected samples from all 4 concurrent publishers, got {seen:?}"
    );
    for child in &mut children {
        let status = child.0.wait().expect("wait mesh child");
        assert!(status.success(), "mesh child exited with {status}");
    }
}

const TYPED_CHILD_ENV: &str = "LINGTU_SHM_TYPED_CHILD";
const CRASH_CHILD_GEN_ENV: &str = "LINGTU_CRASH_CHILD_GEN";
const TYPED_DOMAIN: i32 = 187;
const CRASH_DOMAIN: i32 = 188;

#[test]
fn typed_shm_zero_copy_stats() {
    use lingtu_zenoh_bus::generated::messages::{
        FinalVelocityCommand, Header, PointCloud2, PointField, Time,
    };

    if std::env::var_os(TYPED_CHILD_ENV).is_some() {
        let sess = BusSession::open(TYPED_DOMAIN, None).expect("typed child session");
        let sub = sess
            .declare_typed_subscriber::<PointCloud2>(
                "rt/test/typed_cloud",
                QosProfile::LidarPointcloud,
            )
            .expect("typed child sub");
        let ack_pub = sess
            .declare_typed_publisher::<FinalVelocityCommand>(
                "rt/test/typed_ack",
                QosProfile::ControlCommand,
            )
            .expect("typed child ack pub");
        assert!(wait_until(Duration::from_secs(5), || {
            sub.matched_publishers() >= 1 && ack_pub.matched_subscribers() >= 1
        }));
        for seq in 0u64..5 {
            let (msg, _) = sub
                .wait_take(Duration::from_secs(5))
                .expect("decode")
                .expect("expected PointCloud2 frame");
            assert_eq!(msg.data.len(), 240 * 1024);
            assert_eq!(msg.width, seq as u32 + 1);
        }
        let st = sub.stats();
        if sess.shm_enabled() {
            assert!(
                st.shm_received >= 5,
                "expected >=5 SHM-received typed frames, got {:?}",
                st
            );
        }
        assert_eq!(st.dropped, 0);
        let ack = FinalVelocityCommand {
            output_seq: st.shm_received,
            ..FinalVelocityCommand::default()
        };
        ack_pub.publish(&ack).expect("publish ack");
        thread::sleep(Duration::from_millis(50));
        return;
    }

    let exe = std::env::current_exe().expect("current test binary path");
    let mut child = ChildGuard(
        Command::new(exe)
            .args([
                "--exact",
                "shm_cross_process::typed_shm_zero_copy_stats",
                "--nocapture",
            ])
            .env(TYPED_CHILD_ENV, "1")
            .env_remove("LINGTU_ZENOH_DISABLE_SHM")
            .stdin(Stdio::null())
            .stdout(Stdio::inherit())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn typed child"),
    );

    let sess = BusSession::open(TYPED_DOMAIN, None).expect("typed parent session");
    let pub_ = sess
        .declare_typed_publisher::<PointCloud2>(
            "rt/test/typed_cloud",
            QosProfile::LidarPointcloud,
        )
        .expect("typed parent pub");
    let ack_sub = sess
        .declare_typed_subscriber::<FinalVelocityCommand>(
            "rt/test/typed_ack",
            QosProfile::ControlCommand,
        )
        .expect("typed parent ack sub");
    assert!(wait_until(Duration::from_secs(5), || {
        pub_.matched_subscribers() >= 1 && ack_sub.matched_publishers() >= 1
    }));
    thread::sleep(Duration::from_millis(50));

    for seq in 0u64..5 {
        let msg = PointCloud2 {
            header: Header {
                stamp: Time {
                    sec: 1,
                    nanosec: seq as u32,
                },
                frame_id: "lidar".into(),
            },
            height: 1,
            width: seq as u32 + 1,
            fields: vec![PointField {
                name: "x".into(),
                offset: 0,
                datatype: 7,
                count: 1,
            }],
            is_bigendian: false,
            point_step: 12,
            row_step: 240 * 1024,
            data: vec![0x42; 240 * 1024],
            is_dense: true,
        };
        pub_.publish(&msg).expect("publish PointCloud2");
        thread::sleep(Duration::from_millis(20));
    }

    let (ack, _) = ack_sub
        .wait_take(Duration::from_secs(5))
        .expect("ack decode")
        .expect("expected child SHM ack");
    let pst = pub_.stats();
    if sess.shm_enabled() {
        assert!(pst.shm_published >= 5, "expected >=5 explicit SHM publishes: {:?}", pst);
        assert!(ack.output_seq >= 5, "child did not observe SHM delivery");
    }
    let status = child.0.wait().expect("wait typed child");
    assert!(status.success(), "typed child exited with {status}");
}

#[test]
fn crash_recovery_rebinds_slot_and_resumes_transient_local() {
    use lingtu_zenoh_bus::generated::messages::{DriverControlState, FinalVelocityCommand};

    if let Ok(gen_val) = std::env::var(CRASH_CHILD_GEN_ENV) {
        let sess = BusSession::open(CRASH_DOMAIN, None).expect("crash child session");
        let state_pub = sess
            .declare_typed_publisher::<DriverControlState>(
                "rt/test/crash_state",
                QosProfile::SystemStatus,
            )
            .expect("crash child state pub");
        let live_pub = sess
            .declare_typed_publisher::<FinalVelocityCommand>(
                "rt/test/crash_live",
                QosProfile::SensorStream,
            )
            .expect("crash child live pub");
        let done_sub = sess
            .declare_subscriber("rt/test/crash_done", QosProfile::ControlCommand)
            .expect("crash done sub");

        let state = DriverControlState {
            fsm: format!("GEN{gen_val}"),
            connected: true,
            ready: true,
            ..DriverControlState::default()
        };
        state_pub.publish(&state).expect("publish crash state");

        let base_seq: u64 = if gen_val == "1" { 100 } else { 200 };
        let deadline = Instant::now() + Duration::from_secs(15);
        let mut seq = base_seq;
        while Instant::now() < deadline {
            if let Some(_) = done_sub.take() {
                return;
            }
            let cmd = FinalVelocityCommand {
                output_seq: seq,
                ..FinalVelocityCommand::default()
            };
            let _ = live_pub.publish(&cmd);
            seq += 1;
            thread::sleep(Duration::from_millis(25));
        }
        return;
    }

    let exe = std::env::current_exe().expect("current test binary path");
    let sess = BusSession::open(CRASH_DOMAIN, None).expect("crash parent session");
    let state_sub = sess
        .declare_typed_subscriber::<DriverControlState>(
            "rt/test/crash_state",
            QosProfile::SystemStatus,
        )
        .expect("crash parent state sub");
    let live_sub = sess
        .declare_typed_subscriber::<FinalVelocityCommand>(
            "rt/test/crash_live",
            QosProfile::SensorStream,
        )
        .expect("crash parent live sub");
    let done_pub = sess
        .declare_publisher("rt/test/crash_done", QosProfile::ControlCommand)
        .expect("crash parent done pub");

    let mut child1 = ChildGuard(
        Command::new(&exe)
            .args([
                "--exact",
                "shm_cross_process::crash_recovery_rebinds_slot_and_resumes_transient_local",
                "--nocapture",
            ])
            .env(CRASH_CHILD_GEN_ENV, "1")
            .stdin(Stdio::null())
            .stdout(Stdio::inherit())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn crash child gen 1"),
    );

    let mut seen_gen1_state = false;
    assert!(
        wait_until(Duration::from_secs(6), || {
            if let Ok(Some((st, _))) = state_sub.take() {
                if st.fsm == "GEN1" {
                    seen_gen1_state = true;
                }
            }
            seen_gen1_state && state_sub.matched_publishers() == 1
        }),
        "parent did not receive GEN1 state and liveliness"
    );
    assert!(
        wait_until(Duration::from_secs(4), || {
            matches!(live_sub.take(), Ok(Some((m, _))) if m.output_seq >= 100)
        }),
        "parent did not receive GEN1 live samples"
    );

    // Force-kill gen 1 abruptly without graceful drop/undeclare.
    let _ = child1.0.kill();
    let _ = child1.0.wait();
    assert!(
        wait_until(Duration::from_secs(6), || state_sub.matched_publishers() == 0),
        "liveliness did not drop to 0 after child1 SIGKILL"
    );
    while matches!(live_sub.take(), Ok(Some(_))) {}
    while matches!(state_sub.take(), Ok(Some(_))) {}

    let mut child2 = ChildGuard(
        Command::new(&exe)
            .args([
                "--exact",
                "shm_cross_process::crash_recovery_rebinds_slot_and_resumes_transient_local",
                "--nocapture",
            ])
            .env(CRASH_CHILD_GEN_ENV, "2")
            .stdin(Stdio::null())
            .stdout(Stdio::inherit())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn crash child gen 2"),
    );

    let mut seen_gen2_state = false;
    let mut seen_gen2_live = false;
    assert!(
        wait_until(Duration::from_secs(8), || {
            while let Ok(Some((st, _))) = state_sub.take() {
                if st.fsm == "GEN2" {
                    seen_gen2_state = true;
                }
            }
            while let Ok(Some((m, _))) = live_sub.take() {
                if m.output_seq >= 200 {
                    seen_gen2_live = true;
                }
            }
            seen_gen2_state && seen_gen2_live && state_sub.matched_publishers() == 1
        }),
        "parent failed to recover after kill -9 (gen2_state={seen_gen2_state}, gen2_live={seen_gen2_live}, pubs={})",
        state_sub.matched_publishers()
    );

    let _ = done_pub.publish_bytes(b"done");
    let status2 = child2.0.wait().expect("wait crash child gen 2");
    assert!(status2.success(), "crash child gen 2 exited with {status2}");
}
