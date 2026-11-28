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
        verify_payload(&sample.payload, seq, 0x31);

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
                "cross_process_shm_stream_no_stall",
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
        verify_payload(&reply.payload, seq, 0x7A);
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

    let big_len = 5 * 1024 * 1024;
    let used_shm = pub_
        .publish_in_place(big_len, 777, |slot| {
            slot[0] = 0xAB;
            slot[big_len / 2] = 0xCD;
            slot[big_len - 1] = 0xEF;
        })
        .expect("oversized publish_in_place must fall back to ZBytes");
    assert!(!used_shm, "5 MiB payload should exceed 4 MiB SHM pool and fall back");

    let rx_big = sub
        .wait_take(Duration::from_secs(5))
        .expect("expected oversized fallback payload");
    assert_eq!(rx_big.source_ns, 777);
    assert_eq!(rx_big.payload.len(), big_len);
    assert_eq!(rx_big.payload[0], 0xAB);
    assert_eq!(rx_big.payload[big_len / 2], 0xCD);
    assert_eq!(rx_big.payload[big_len - 1], 0xEF);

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
    assert_eq!(rx_small.payload.len(), small_len);
    assert_eq!(rx_small.payload[0], 0x5A);
    assert_eq!(rx_small.payload[small_len - 1], 0x5A);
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
                    "concurrent_process_seed_mesh",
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
            if sample.payload.len() == 4 && sample.payload[1] == 0xAA {
                let id = sample.payload[0] as usize;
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
