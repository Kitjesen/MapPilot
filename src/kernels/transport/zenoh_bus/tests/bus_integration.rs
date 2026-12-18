use std::thread;
use std::time::{Duration, Instant};

use lingtu_zenoh_bus::generated::messages::{
    DriverControlState, ExternalCommand, ExternalJointCommand, FinalVelocityCommand, Header,
    MapActivationOperation, MapActivationRequest, MapArtifactIdentity, MapCollisionHitBounds,
    MapCollisionLayer, MapIdentity, MapObservation, Odometry, Point, PointCloud2, PointField,
    PoseWithCovariance, Quaternion, Time, Transform, Twist, TwistWithCovariance, Vector3,
};
use lingtu_zenoh_bus::generated::topics;
use lingtu_zenoh_bus::{BusSession, CdrDecode, CdrEncode, QosProfile};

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

#[test]
fn cdr_roundtrip_complex_messages() {
    let vel = FinalVelocityCommand {
        host_boot_id: "host-abc".into(),
        producer_boot_id: "navd-123".into(),
        output_seq: 42,
        source_boottime_ns: 1_234_567_890,
        source_wall_ns: 1_700_000_000_000_000_000,
        twist: Twist {
            linear: Vector3 {
                x: 0.75,
                y: -0.25,
                z: 0.0,
            },
            angular: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.5,
            },
        },
    };
    let bytes = vel.encode_cdr();
    assert_eq!(&bytes[..4], &[0x00, 0x01, 0x00, 0x00]);
    let decoded = FinalVelocityCommand::decode_cdr(&bytes).unwrap();
    assert_eq!(decoded, vel);

    let act = MapActivationRequest {
        request_id: "req-1".into(),
        operation: MapActivationOperation::MapActivationStage,
        target: MapIdentity {
            present: true,
            map_id: "room903".into(),
            content_epoch: 17,
            frame_id: "map".into(),
            artifacts: vec![MapArtifactIdentity {
                r#type: "pcd".into(),
                uri: "/maps/room903/map.pcd".into(),
            }],
        },
        previous: MapIdentity::default(),
        caller: "mode_controller".into(),
        reason: "switch_to_nav".into(),
    };
    assert_eq!(
        MapActivationRequest::decode_cdr(&act.encode_cdr()).unwrap(),
        act
    );

    let mut odom = Odometry {
        header: Header {
            stamp: Time {
                sec: 123,
                nanosec: 456_789,
            },
            frame_id: "map".into(),
        },
        child_frame_id: "base_link".into(),
        pose: PoseWithCovariance::default(),
        twist: TwistWithCovariance::default(),
    };
    odom.pose.pose.position = Point {
        x: 1.5,
        y: -2.25,
        z: 0.35,
    };
    odom.pose.pose.orientation = Quaternion {
        x: 0.0,
        y: 0.0,
        z: 0.7071,
        w: 0.7071,
    };
    odom.pose.covariance[0] = 0.01;
    odom.pose.covariance[35] = 0.02;
    assert_eq!(Odometry::decode_cdr(&odom.encode_cdr()).unwrap(), odom);

    let mut ext = ExternalCommand {
        host_boot_id: "h1".into(),
        session_id: "s1".into(),
        frame_sequence: 9,
        source_boottime_ns: 999,
        input_window: 3,
        heartbeat: true,
        joints: Default::default(),
    };
    ext.joints[5] = ExternalJointCommand {
        q: 0.1,
        dq: 0.2,
        kp: 40.0,
        kd: 1.5,
        tau: -0.3,
    };
    assert_eq!(ExternalCommand::decode_cdr(&ext.encode_cdr()).unwrap(), ext);

    let coll = MapCollisionLayer {
        header: Header {
            stamp: Time { sec: 5, nanosec: 1 },
            frame_id: "map".into(),
        },
        reset_epoch: 2,
        observation_sequence: 11,
        generation: 7,
        live: true,
        resolution: 0.05,
        size_x: 100,
        size_y: 100,
        size_z: 40,
        aabb_min: Point {
            x: -2.5,
            y: -2.5,
            z: -0.5,
        },
        aabb_max: Point {
            x: 2.5,
            y: 2.5,
            z: 1.5,
        },
        complete: true,
        inflated_occupied_bits: vec![0xAA; 1024],
        measured_occupied_bits: vec![0x55; 1024],
        known_free_bits: vec![0x0F; 1024],
        hit_bounds: vec![MapCollisionHitBounds {
            cell_index: 99,
            minimum: Point {
                x: 0.1,
                y: 0.2,
                z: 0.3,
            },
            maximum: Point {
                x: 0.15,
                y: 0.25,
                z: 0.35,
            },
        }],
    };
    assert_eq!(
        MapCollisionLayer::decode_cdr(&coll.encode_cdr()).unwrap(),
        coll
    );
}

#[test]
fn pub_sub_liveliness_and_domain_isolation() {
    let s_pub = BusSession::open(171, None).expect("open pub session");
    let s_sub = BusSession::open(171, None).expect("open sub session");
    let s_other = BusSession::open(172, None).expect("open isolated domain session");

    let sub = s_sub
        .declare_typed_subscriber::<FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            QosProfile::FinalVelocityCommand,
        )
        .unwrap();
    let sub_other = s_other
        .declare_typed_subscriber::<FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            QosProfile::FinalVelocityCommand,
        )
        .unwrap();

    {
        let pub_vel = s_pub
            .declare_typed_publisher::<FinalVelocityCommand>(
                topics::CMD_VEL.wire_key,
                QosProfile::FinalVelocityCommand,
            )
            .unwrap();

        assert!(
            wait_until(Duration::from_secs(3), || {
                sub.matched_publishers() >= 1 && pub_vel.matched_subscribers() >= 1
            }),
            "subscriber and publisher did not detect mutual liveliness"
        );
        assert_eq!(sub_other.matched_publishers(), 0);

        let cmd = FinalVelocityCommand {
            host_boot_id: "boot-1".into(),
            producer_boot_id: "navd-1".into(),
            output_seq: 7,
            source_boottime_ns: 123_456,
            source_wall_ns: 789_012,
            twist: Twist {
                linear: Vector3 {
                    x: 0.4,
                    y: 0.0,
                    z: 0.0,
                },
                angular: Vector3 {
                    x: 0.0,
                    y: 0.0,
                    z: -0.2,
                },
            },
        };
        pub_vel.publish(&cmd).unwrap();

        let (got, recv_ns) = sub
            .wait_take(Duration::from_secs(3))
            .unwrap()
            .expect("expected FinalVelocityCommand sample");
        assert!(recv_ns > 0);
        assert_eq!(got, cmd);
        assert!(sub_other.take().unwrap().is_none());
    }

    assert!(
        wait_until(Duration::from_secs(3), || sub.matched_publishers() == 0),
        "liveliness should drop to 0 after publisher drop"
    );
}

#[test]
fn shm_large_pointcloud_and_transient_local_and_queryable() {
    let s1 = BusSession::open(173, None).unwrap();
    let s2 = BusSession::open(173, None).unwrap();

    // 1. Large payload (~256 KiB) over SHM-preferred MapCloud profile.
    let sub_obs = s2
        .declare_typed_subscriber::<MapObservation>(
            topics::MAP_OBSERVATION.wire_key,
            QosProfile::MapCloud,
        )
        .unwrap();
    let pub_obs = s1
        .declare_typed_publisher::<MapObservation>(
            topics::MAP_OBSERVATION.wire_key,
            QosProfile::MapCloud,
        )
        .unwrap();
    assert!(wait_until(Duration::from_secs(3), || {
        pub_obs.matched_subscribers() >= 1
    }));

    let obs = MapObservation {
        header: Header {
            stamp: Time {
                sec: 100,
                nanosec: 500,
            },
            frame_id: "map".into(),
        },
        observation_sequence: 12,
        reset_epoch: 1,
        reference_map_id: String::new(),
        reference_map_content_epoch: 0,
        sensor_frame: "lidar".into(),
        map_sensor: Transform {
            translation: Vector3 {
                x: 1.0,
                y: 2.0,
                z: 0.5,
            },
            rotation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 1.0,
            },
        },
        sensor_origin: Vector3 {
            x: 1.0,
            y: 2.0,
            z: 0.5,
        },
        scan: PointCloud2 {
            header: Header {
                stamp: Time {
                    sec: 100,
                    nanosec: 500,
                },
                frame_id: "map".into(),
            },
            height: 1,
            width: 20_000,
            fields: vec![PointField {
                name: "x".into(),
                offset: 0,
                datatype: 7,
                count: 1,
            }],
            is_bigendian: false,
            point_step: 12,
            row_step: 240_000,
            data: vec![0x3C; 240_000],
            is_dense: true,
        },
        pose_confidence: 0.98,
        localization_quality: 0.95,
        pose_state: "tracking".into(),
        pose_reason: "ok".into(),
    };
    pub_obs.publish(&obs).unwrap();
    let (got_obs, _) = sub_obs
        .wait_take(Duration::from_secs(3))
        .unwrap()
        .expect("expected large MapObservation");
    assert_eq!(got_obs.scan.data.len(), 240_000);
    assert_eq!(got_obs.observation_sequence, 12);

    // 2. TRANSIENT_LOCAL late-joiner delivery.
    let pub_state = s1
        .declare_typed_publisher::<DriverControlState>(
            topics::DRIVER_CONTROL_STATE.wire_key,
            QosProfile::SystemStatus,
        )
        .unwrap();
    let st = DriverControlState {
        header: Header {
            stamp: Time { sec: 10, nanosec: 0 },
            frame_id: "base_link".into(),
        },
        connected: true,
        ready: true,
        motors_enabled: true,
        critical_fault: false,
        control_assured: true,
        lease_valid: true,
        lease_remaining_ms: 250,
        accepted_sequence: 99,
        zero_output: true,
        fsm: "STAND".into(),
        owner: "navd".into(),
        owner_id: "navd-1".into(),
        reason: "ok".into(),
        ..DriverControlState::default()
    };
    pub_state.publish(&st).unwrap();
    thread::sleep(Duration::from_millis(50));

    let late_sub = s2
        .declare_typed_subscriber::<DriverControlState>(
            topics::DRIVER_CONTROL_STATE.wire_key,
            QosProfile::SystemStatus,
        )
        .unwrap();
    let (got_st, _) = late_sub
        .wait_take(Duration::from_secs(3))
        .unwrap()
        .expect("late-joining TRANSIENT_LOCAL subscriber must receive cached state");
    assert_eq!(got_st, st);

    // 3. Queryable / Get RPC.
    let _q = s1
        .declare_queryable("rpc/mapd/ping", |_key, req| {
            let mut resp = b"pong:".to_vec();
            resp.extend_from_slice(req);
            Ok(resp)
        })
        .unwrap();
    thread::sleep(Duration::from_millis(50));
    let reply = s2
        .get("rpc/mapd/ping", b"hello", 3000)
        .unwrap()
        .expect("expected queryable reply");
    assert_eq!(reply, b"pong:hello");

    // 4. Explicit ShmProvider in-place zero-copy write (128 KiB payload).
    let raw_pub = s1
        .declare_publisher("rt/test/shm_inplace", QosProfile::LidarPointcloud)
        .unwrap();
    let raw_sub = s2
        .declare_subscriber("rt/test/shm_inplace", QosProfile::LidarPointcloud)
        .unwrap();
    assert!(wait_until(Duration::from_secs(3), || {
        raw_pub.matched_subscribers() >= 1
    }));
    let payload_len = 128 * 1024;
    let used_shm = raw_pub
        .publish_in_place(payload_len, 4242, |slot| {
            for (idx, byte) in slot.iter_mut().enumerate() {
                *byte = ((idx * 7) % 251) as u8;
            }
        })
        .unwrap();
    assert!(used_shm, "expected explicit ShmProvider allocation for 128 KiB payload");
    let rx = raw_sub
        .wait_take(Duration::from_secs(3))
        .expect("expected in-place SHM sample");
    assert_eq!(rx.source_ns, 4242);
    let payload = rx.as_bytes();
    assert_eq!(payload.len(), payload_len);
    assert_eq!(payload[12345], ((12345 * 7) % 251) as u8);
}

#[test]
fn subscriber_drop_counter_tracks_overflow() {
    let s1 = BusSession::open(174, None).expect("open pub session");
    let s2 = BusSession::open(174, None).expect("open sub session");

    let sub = s2
        .declare_subscriber("rt/test/drop_counter", QosProfile::ControlCommand)
        .expect("drop subscriber");
    let pub_ = s1
        .declare_publisher("rt/test/drop_counter", QosProfile::ControlCommand)
        .expect("drop publisher");
    assert!(wait_until(Duration::from_secs(3), || {
        pub_.matched_subscribers() >= 1 && sub.matched_publishers() >= 1
    }));
    thread::sleep(Duration::from_millis(40));

    for idx in 0..10u8 {
        pub_.publish_bytes(&[idx; 64]).expect("publish burst frame");
    }
    assert!(
        wait_until(Duration::from_secs(3), || sub.stats().received >= 10),
        "expected subscriber to receive 10 frames, got {:?}",
        sub.stats()
    );
    let stats = sub.stats();
    assert_eq!(sub.pending(), 1);
    assert!(
        stats.dropped >= 9,
        "expected >= 9 ring-buffer drops for history=1, got {:?}",
        stats
    );
}

#[test]
fn publisher_matching_status_tracks_plain_and_transient_local_subs() {
    let s1 = BusSession::open(175, None).expect("open pub session");
    let s2 = BusSession::open(175, None).expect("open sub session");

    let plain_pub = s1
        .declare_typed_publisher::<FinalVelocityCommand>(
            "rt/test/match_plain",
            QosProfile::FinalVelocityCommand,
        )
        .unwrap();
    assert!(!plain_pub.has_matching_subscribers());
    let plain_sub = s2
        .declare_typed_subscriber::<FinalVelocityCommand>(
            "rt/test/match_plain",
            QosProfile::FinalVelocityCommand,
        )
        .unwrap();
    assert!(wait_until(Duration::from_secs(3), || {
        plain_pub.has_matching_subscribers() && plain_pub.matched_subscribers() == 1
    }));
    drop(plain_sub);
    assert!(wait_until(Duration::from_secs(3), || {
        !plain_pub.has_matching_subscribers() && plain_pub.matched_subscribers() == 0
    }));

    let tl_pub = s1
        .declare_typed_publisher::<DriverControlState>(
            "rt/test/match_tl",
            QosProfile::SystemStatus,
        )
        .unwrap();
    assert!(!tl_pub.has_matching_subscribers());
    let tl_sub = s2
        .declare_typed_subscriber::<DriverControlState>(
            "rt/test/match_tl",
            QosProfile::SystemStatus,
        )
        .unwrap();
    assert!(wait_until(Duration::from_secs(3), || {
        tl_pub.has_matching_subscribers()
    }));
    drop(tl_sub);
    assert!(wait_until(Duration::from_secs(3), || {
        !tl_pub.has_matching_subscribers()
    }));
}

#[test]
fn querier_rpc_matching_and_connectivity_info() {
    let s1 = BusSession::open(176, None).expect("open server session");
    let s2 = BusSession::open(176, None).expect("open client session");

    let querier = s2.declare_querier("rpc/test/q_ping", 3000).unwrap();
    assert!(!querier.has_matching_queryables());

    let _q = s1
        .declare_queryable("rpc/test/q_ping", |_key, req| {
            let mut resp = b"pong:".to_vec();
            resp.extend_from_slice(req);
            Ok(resp)
        })
        .unwrap();

    assert!(wait_until(Duration::from_secs(3), || {
        querier.has_matching_queryables()
    }));
    assert_eq!(
        querier.get(b"abc").unwrap().as_deref(),
        Some(b"pong:abc".as_slice())
    );

    let info = s2.connectivity();
    assert!(!info.zid.is_empty());
    assert!(info.transport_count >= 1);
    assert!(!info.links.is_empty());
}

#[test]
fn typed_subscriber_take_latest_skips_stale_samples() {
    let s1 = BusSession::open(177, None).expect("open pub session");
    let s2 = BusSession::open(177, None).expect("open sub session");

    let pub_vel = s1
        .declare_typed_publisher::<FinalVelocityCommand>(
            "rt/test/take_latest_vel",
            QosProfile::CommandRequest,
        )
        .unwrap();
    let sub_vel = s2
        .declare_typed_subscriber::<FinalVelocityCommand>(
            "rt/test/take_latest_vel",
            QosProfile::CommandRequest,
        )
        .unwrap();

    assert!(wait_until(Duration::from_secs(3), || {
        pub_vel.has_matching_subscribers() && sub_vel.matched_publishers() >= 1
    }));

    for seq in 1..=5u64 {
        let cmd = FinalVelocityCommand {
            output_seq: seq,
            ..Default::default()
        };
        pub_vel.publish(&cmd).unwrap();
    }

    assert!(wait_until(Duration::from_secs(3), || {
        sub_vel.stats().received >= 5
    }));

    let (latest, _, drained) = sub_vel
        .take_latest()
        .expect("decode newest")
        .expect("five samples queued");
    assert_eq!(latest.output_seq, 5);
    assert_eq!(drained, 5);
    assert!(sub_vel.take_latest().expect("empty take_latest").is_none());
}
