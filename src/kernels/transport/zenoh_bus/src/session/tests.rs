use super::*;
use crate::qos::QosProfile;
use zenoh::Wait;

#[test]
fn shm_pool_scales_with_memlock_limit() {
    assert_eq!(shm_pool_for_memlock(Some(64 * 1024)), None);
    assert_eq!(shm_pool_for_memlock(Some(4 * 1024 * 1024)), None);
    assert_eq!(shm_pool_for_memlock(Some(8 * 1024 * 1024)), Some(1024 * 1024));
    assert_eq!(shm_pool_for_memlock(Some(32 * 1024 * 1024)), Some(2 * 1024 * 1024));
    assert_eq!(
        shm_pool_for_memlock(Some(64 * 1024 * 1024)),
        Some(SHM_DEFAULT_POOL_BYTES)
    );
    assert_eq!(
        shm_pool_for_memlock(Some(256 * 1024 * 1024)),
        Some(SHM_LARGE_POOL_BYTES)
    );
    assert_eq!(
        shm_pool_for_memlock(Some(u64::MAX)),
        Some(SHM_LARGE_POOL_BYTES)
    );
    assert_eq!(shm_pool_for_memlock(None), Some(SHM_LARGE_POOL_BYTES));
}

#[cfg(target_os = "linux")]
#[test]
fn parses_proc_limits_memlock() {
    let sample = "\
Limit                     Soft Limit           Hard Limit           Units
Max locked memory         67108864             67108864             bytes
";
    assert_eq!(parse_linux_memlock_limit(sample), Some(67_108_864));

    let unlim = "Max locked memory         unlimited            unlimited            bytes\n";
    assert_eq!(parse_linux_memlock_limit(unlim), Some(u64::MAX));
}

// Verifies a local seed-ring session with extra UDP listener exchanges both Reliable
// control messages and BestEffort RealTime samples with a direct remote peer and
// accepts a fresh client reconnect on the same UDP port.
#[test]
fn remote_udp_peer_roundtrip_and_reconnect() {
    let probe = std::net::UdpSocket::bind("127.0.0.1:0").expect("bind ephemeral udp port");
    let port = probe.local_addr().expect("udp local addr").port();
    drop(probe);

    let domain = 197;
    let udp_locator = format!("udp/127.0.0.1:{port}");
    let mut server_cfg = BusSession::default_config(None).expect("default config");
    BusSession::insert_endpoint_list(
        &mut server_cfg,
        "listen/endpoints",
        &[udp_locator.clone()],
        "test udp listen",
    )
    .expect("insert udp listen");
    let server_session = zenoh::open(server_cfg).wait().expect("open udp server");
    let server = BusSession {
        domain_id: domain,
        session: server_session,
        shm_enabled: false,
        shm_pool_bytes: 0,
        shm_provider: Arc::new(OnceLock::new()),
        _seed_lease: None,
    };

    let ctrl_sub = server
        .declare_subscriber("rt/test/op/ctrl", QosProfile::OperatorMotionControl)
        .expect("ctrl sub");
    let sample_sub = server
        .declare_subscriber("rt/test/op/sample", QosProfile::OperatorMotionSample)
        .expect("sample sub");
    let ack_pub = server
        .declare_publisher("rt/test/op/ack", QosProfile::OperatorMotionAck)
        .expect("ack pub");

    for attempt in 0..2u8 {
        let client =
            BusSession::open_remote(domain, &[udp_locator.clone()]).expect("open remote");
        let ctrl_pub = client
            .declare_publisher("rt/test/op/ctrl", QosProfile::OperatorMotionControl)
            .expect("ctrl pub");
        let sample_pub = client
            .declare_publisher("rt/test/op/sample", QosProfile::OperatorMotionSample)
            .expect("sample pub");
        let ack_sub = client
            .declare_subscriber("rt/test/op/ack", QosProfile::OperatorMotionAck)
            .expect("ack sub");

        let deadline = std::time::Instant::now() + Duration::from_secs(3);
        let mut got_ctrl = false;
        while std::time::Instant::now() < deadline {
            let _ = ctrl_pub.publish_owned(vec![attempt, 1, 2, 3], 0);
            if let Some(pkt) = ctrl_sub.wait_take(Duration::from_millis(40)) {
                if pkt.as_bytes().as_ref() == [attempt, 1, 2, 3] {
                    got_ctrl = true;
                    break;
                }
            }
        }
        assert!(got_ctrl, "attempt {attempt}: UDP control message not received");

        let mut got_ack = false;
        while std::time::Instant::now() < deadline {
            let _ = ack_pub.publish_owned(vec![attempt, 9], 0);
            if let Some(pkt) = ack_sub.wait_take(Duration::from_millis(40)) {
                if pkt.as_bytes().as_ref() == [attempt, 9] {
                    got_ack = true;
                    break;
                }
            }
        }
        assert!(got_ack, "attempt {attempt}: UDP ack message not received");

        let mut got_sample = false;
        while std::time::Instant::now() < deadline {
            let _ = sample_pub.publish_owned(vec![attempt, 7, 7], 0);
            if let Some(pkt) = sample_sub.wait_take(Duration::from_millis(40)) {
                if pkt.as_bytes().as_ref() == [attempt, 7, 7] {
                    got_sample = true;
                    break;
                }
            }
        }
        assert!(got_sample, "attempt {attempt}: UDP best-effort sample not received");
        drop(client);
        std::thread::sleep(Duration::from_millis(50));
    }
}
