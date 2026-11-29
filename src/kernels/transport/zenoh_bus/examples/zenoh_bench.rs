//! Cross-process Zenoh transport latency, throughput, and soak benchmark.
//!
//! Spawns real child OS processes via `LINGTU_BENCH_ROLE` so every measurement
//! traverses real OS IPC (Unix domain sockets / TCP loopback / Zenoh SHM),
//! never an in-process shortcut.

use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::messages::{
    DriverControlState, FinalVelocityCommand, Header, Imu, PointCloud2, PointField, Text, Time,
    Twist, Vector3,
};
use lingtu_zenoh_bus::{BusSession, CdrDecode, PublisherStats, QosProfile, SubscriberStats};

const ROLE_ENV: &str = "LINGTU_BENCH_ROLE";
const DOMAIN_ENV: &str = "LINGTU_BENCH_DOMAIN";
const GEN_ENV: &str = "LINGTU_BENCH_GEN";
const SECS_ENV: &str = "LINGTU_BENCH_SECS";

const MODE_SMALL: &str = "bench_small_128b";
const MODE_CLOUD: &str = "bench_cloud_240k";
const MODE_MAP: &str = "bench_map_2m";
const MODE_SOAK_STEADY: &str = "soak_steady_pub";
const MODE_SOAK_CMD: &str = "soak_cmd_pub";

const KEY_SMALL_PING: &str = "rt/bench/small_ping";
const KEY_SMALL_PONG: &str = "rt/bench/small_pong";
const KEY_CLOUD_PING: &str = "rt/bench/cloud_ping";
const KEY_CLOUD_PONG: &str = "rt/bench/cloud_pong";
const KEY_MAP_PING: &str = "rt/bench/map_ping";
const KEY_MAP_PONG: &str = "rt/bench/map_pong";

const KEY_SOAK_IMU: &str = "rt/soak/imu";
const KEY_SOAK_CMD: &str = "rt/soak/cmd_vel";
const KEY_SOAK_CMD_STATE: &str = "rt/soak/cmd_state";
const KEY_SOAK_CLOUD: &str = "rt/soak/cloud";
const KEY_SOAK_MAP: &str = "rt/soak/map";
const KEY_SOAK_STOP: &str = "rt/soak/stop";
const KEY_SOAK_STEADY_REPORT: &str = "rt/soak/steady_report";

struct ChildGuard(Child);

impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

#[derive(Debug, Clone)]
struct BenchConfig {
    mode: String,
    json_out: Option<PathBuf>,
    soak_secs: u64,
    domain_base: i32,
}

fn parse_args() -> BenchConfig {
    let mut cfg = BenchConfig {
        mode: "latency".to_owned(),
        json_out: None,
        soak_secs: 60,
        domain_base: 210,
    };
    let args: Vec<String> = env::args().collect();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--mode" if i + 1 < args.len() => {
                cfg.mode = args[i + 1].clone();
                i += 2;
            }
            "--json-out" if i + 1 < args.len() => {
                cfg.json_out = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--soak-secs" if i + 1 < args.len() => {
                cfg.soak_secs = args[i + 1].parse().unwrap_or(60);
                i += 2;
            }
            "--domain-base" if i + 1 < args.len() => {
                cfg.domain_base = args[i + 1].parse().unwrap_or(210);
                i += 2;
            }
            other => {
                eprintln!("unknown argument: {other}");
                std::process::exit(2);
            }
        }
    }
    cfg
}

fn now_unix_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

fn read_process_rss_kb() -> Option<u64> {
    #[cfg(target_os = "linux")]
    {
        let status = fs::read_to_string("/proc/self/status").ok()?;
        for line in status.lines() {
            if let Some(rest) = line.strip_prefix("VmRSS:") {
                return rest.split_whitespace().next()?.parse::<u64>().ok();
            }
        }
        None
    }
    #[cfg(target_os = "windows")]
    {
        let pid_filter = format!("PID eq {}", std::process::id());
        let out = Command::new("tasklist")
            .args(["/FI", &pid_filter, "/FO", "CSV", "/NH"])
            .output()
            .ok()?;
        let text = String::from_utf8_lossy(&out.stdout);
        let line = text.lines().next()?.trim();
        let last_quoted = line.rsplit('"').nth(1)?;
        let digits: String = last_quoted.chars().filter(|c| c.is_ascii_digit()).collect();
        digits.parse::<u64>().ok()
    }
    #[cfg(not(any(target_os = "linux", target_os = "windows")))]
    {
        None
    }
}

fn wait_until(timeout: Duration, mut pred: impl FnMut() -> bool) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if pred() {
            return true;
        }
        thread::sleep(Duration::from_millis(10));
    }
    pred()
}

fn make_cmd(seq: u64) -> FinalVelocityCommand {
    FinalVelocityCommand {
        host_boot_id: "bench-host-0001".to_owned(),
        producer_boot_id: "bench-navd-0001".to_owned(),
        output_seq: seq,
        source_boottime_ns: 1_000_000 + seq,
        source_wall_ns: 1_700_000_000_000_000_000 + seq,
        twist: Twist {
            linear: Vector3 {
                x: 0.5,
                y: -0.1,
                z: 0.0,
            },
            angular: Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.25,
            },
        },
    }
}

fn make_imu(seq: u64) -> Imu {
    Imu {
        header: Header {
            stamp: Time {
                sec: (seq / 200) as i32,
                nanosec: ((seq % 200) * 5_000_000) as u32,
            },
            frame_id: "imu_link".to_owned(),
        },
        angular_velocity: Vector3 {
            x: 0.01,
            y: -0.02,
            z: 0.15,
        },
        linear_acceleration: Vector3 {
            x: 0.0,
            y: 0.0,
            z: 9.81,
        },
        ..Imu::default()
    }
}

fn make_cloud(seq: u64, payload_bytes: usize) -> PointCloud2 {
    let mut data = vec![0x5Au8; payload_bytes];
    if data.len() >= 8 {
        data[..8].copy_from_slice(&seq.to_le_bytes());
        data[payload_bytes - 1] = (seq & 0xFF) as u8;
    }
    let width = (payload_bytes / 12) as u32;
    PointCloud2 {
        header: Header {
            stamp: Time {
                sec: 100 + seq as i32,
                nanosec: (seq * 1000) as u32,
            },
            frame_id: "map".to_owned(),
        },
        height: 1,
        width,
        fields: vec![
            PointField {
                name: "x".to_owned(),
                offset: 0,
                datatype: 7,
                count: 1,
            },
            PointField {
                name: "y".to_owned(),
                offset: 4,
                datatype: 7,
                count: 1,
            },
            PointField {
                name: "z".to_owned(),
                offset: 8,
                datatype: 7,
                count: 1,
            },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: width * 12,
        data,
        is_dense: true,
    }
}

struct LatencyStats {
    name: &'static str,
    samples: usize,
    payload_bytes: usize,
    p50_us: f64,
    p95_us: f64,
    p99_us: f64,
    max_us: f64,
    msg_per_sec: f64,
    throughput_mb_s: f64,
    pub_stats: PublisherStats,
    sub_stats: SubscriberStats,
}

fn summarize_rtt(
    name: &'static str,
    mut one_way_ns: Vec<u64>,
    payload_bytes: usize,
    total_elapsed: Duration,
    pub_stats: PublisherStats,
    sub_stats: SubscriberStats,
) -> LatencyStats {
    one_way_ns.sort_unstable();
    let n = one_way_ns.len().max(1);
    let pct = |num: usize, den: usize| -> f64 {
        let idx = ((n - 1) * num) / den;
        one_way_ns[idx] as f64 / 1000.0
    };
    let secs = total_elapsed.as_secs_f64().max(1e-9);
    let total_one_way_msgs = (one_way_ns.len() * 2) as f64;
    let total_mb = (total_one_way_msgs * payload_bytes as f64) / (1024.0 * 1024.0);
    LatencyStats {
        name,
        samples: one_way_ns.len(),
        payload_bytes,
        p50_us: pct(50, 100),
        p95_us: pct(95, 100),
        p99_us: pct(99, 100),
        max_us: (*one_way_ns.last().unwrap_or(&0)) as f64 / 1000.0,
        msg_per_sec: total_one_way_msgs / secs,
        throughput_mb_s: total_mb / secs,
        pub_stats,
        sub_stats,
    }
}

fn spawn_child(role: &str, domain: i32, gen_id: u64, secs: u64) -> ChildGuard {
    let exe = env::current_exe().expect("current benchmark binary");
    ChildGuard(
        Command::new(exe)
            .env(ROLE_ENV, role)
            .env(DOMAIN_ENV, domain.to_string())
            .env(GEN_ENV, gen_id.to_string())
            .env(SECS_ENV, secs.to_string())
            .stdin(Stdio::null())
            .stdout(Stdio::inherit())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn child benchmark peer"),
    )
}

fn run_small_echo(domain: i32, total_iters: u64) {
    let sess = BusSession::open(domain, None).expect("child open session");
    let sub = sess
        .declare_typed_subscriber::<FinalVelocityCommand>(
            KEY_SMALL_PING,
            QosProfile::FinalVelocityCommand,
        )
        .expect("child sub");
    let pub_ = sess
        .declare_typed_publisher::<FinalVelocityCommand>(
            KEY_SMALL_PONG,
            QosProfile::FinalVelocityCommand,
        )
        .expect("child pub");
    assert!(
        wait_until(Duration::from_secs(5), || {
            sub.matched_publishers() >= 1 && pub_.matched_subscribers() >= 1
        }),
        "child small match timeout"
    );
    for _ in 0..total_iters {
        let (msg, _) = sub
            .wait_take(Duration::from_secs(5))
            .expect("child small wait_take")
            .expect("child small sample missing");
        pub_.publish(&msg).expect("child small reply");
    }
}

fn run_cloud_echo(
    domain: i32,
    ping_key: &str,
    pong_key: &str,
    qos: QosProfile,
    total_iters: u64,
) {
    let sess = BusSession::open(domain, None).expect("child open session");
    let sub = sess
        .declare_typed_subscriber::<PointCloud2>(ping_key, qos)
        .expect("child cloud sub");
    let pub_ = sess
        .declare_typed_publisher::<PointCloud2>(pong_key, qos)
        .expect("child cloud pub");
    assert!(
        wait_until(Duration::from_secs(5), || {
            sub.matched_publishers() >= 1 && pub_.matched_subscribers() >= 1
        }),
        "child cloud match timeout"
    );
    for _ in 0..total_iters {
        let (msg, _) = sub
            .wait_take(Duration::from_secs(10))
            .expect("child cloud wait_take")
            .expect("child cloud sample missing");
        pub_.publish(&msg).expect("child cloud reply");
    }
}

fn run_soak_steady_pub(domain: i32, max_secs: u64) {
    let rss_start_kb = read_process_rss_kb().unwrap_or(0);
    let sess = Arc::new(BusSession::open(domain, None).expect("soak steady session"));
    let stop_sub = sess
        .declare_subscriber(KEY_SOAK_STOP, QosProfile::ControlCommand)
        .expect("soak stop sub");
    let report_pub = sess
        .declare_typed_publisher::<Text>(KEY_SOAK_STEADY_REPORT, QosProfile::CommandAck)
        .expect("soak steady report pub");

    let imu_pub = Arc::new(
        sess.declare_typed_publisher::<Imu>(KEY_SOAK_IMU, QosProfile::SensorStream)
            .expect("soak imu pub"),
    );
    let cloud_pub = Arc::new(
        sess.declare_typed_publisher::<PointCloud2>(KEY_SOAK_CLOUD, QosProfile::LidarPointcloud)
            .expect("soak cloud pub"),
    );
    let map_pub = Arc::new(
        sess.declare_typed_publisher::<PointCloud2>(KEY_SOAK_MAP, QosProfile::MapCloud)
            .expect("soak map pub"),
    );

    assert!(wait_until(Duration::from_secs(8), || {
        imu_pub.matched_subscribers() >= 1
            && cloud_pub.matched_subscribers() >= 1
            && map_pub.matched_subscribers() >= 1
    }));

    let stop_flag = Arc::new(AtomicBool::new(false));
    let deadline = Instant::now() + Duration::from_secs(max_secs + 15);

    let stop_imu = Arc::clone(&stop_flag);
    let imu_p = Arc::clone(&imu_pub);
    let h_imu = thread::spawn(move || {
        let mut seq = 0u64;
        let mut msg = make_imu(0);
        let period = Duration::from_millis(5);
        let mut next = Instant::now();
        while !stop_imu.load(Ordering::Relaxed) && Instant::now() < deadline {
            msg.header.stamp.nanosec = (seq & 0xFFFF_FFFF) as u32;
            let _ = imu_p.publish_with_timestamp(&msg, now_unix_ns());
            seq += 1;
            next += period;
            let now = Instant::now();
            if next > now {
                thread::sleep(next - now);
            } else {
                next = now;
            }
        }
    });

    let stop_cloud = Arc::clone(&stop_flag);
    let cloud_p = Arc::clone(&cloud_pub);
    let h_cloud = thread::spawn(move || {
        let mut seq = 0u64;
        let mut msg = make_cloud(0, 240 * 1024);
        let period = Duration::from_millis(50);
        let mut next = Instant::now();
        while !stop_cloud.load(Ordering::Relaxed) && Instant::now() < deadline {
            msg.width = (seq as u32) + 1;
            let _ = cloud_p.publish_with_timestamp(&msg, now_unix_ns());
            seq += 1;
            next += period;
            let now = Instant::now();
            if next > now {
                thread::sleep(next - now);
            } else {
                next = now;
            }
        }
    });

    let stop_map = Arc::clone(&stop_flag);
    let map_p = Arc::clone(&map_pub);
    let h_map = thread::spawn(move || {
        let mut seq = 0u64;
        let mut msg = make_cloud(0, 1024 * 1024);
        let period = Duration::from_millis(500);
        let mut next = Instant::now();
        while !stop_map.load(Ordering::Relaxed) && Instant::now() < deadline {
            msg.width = (seq as u32) + 1;
            let _ = map_p.publish_with_timestamp(&msg, now_unix_ns());
            seq += 1;
            next += period;
            let now = Instant::now();
            if next > now {
                thread::sleep(next - now);
            } else {
                next = now;
            }
        }
    });

    while Instant::now() < deadline {
        if stop_sub.wait_take(Duration::from_millis(100)).is_some() {
            break;
        }
    }
    stop_flag.store(true, Ordering::Relaxed);
    let _ = h_imu.join();
    let _ = h_cloud.join();
    let _ = h_map.join();

    let rss_end_kb = read_process_rss_kb().unwrap_or(0);
    let is = imu_pub.stats();
    let cs = cloud_pub.stats();
    let ms = map_pub.stats();
    let summary = format!(
        "{{\"rss_start_kb\":{},\"rss_end_kb\":{},\"imu_published\":{},\"cloud_shm_published\":{},\"cloud_heap_fallback\":{},\"cloud_shm_alloc_failed\":{},\"map_shm_published\":{},\"map_heap_fallback\":{},\"map_shm_alloc_failed\":{}}}",
        rss_start_kb,
        rss_end_kb,
        is.published,
        cs.shm_published,
        cs.heap_fallback,
        cs.shm_alloc_failed,
        ms.shm_published,
        ms.heap_fallback,
        ms.shm_alloc_failed,
    );
    let _ = report_pub.publish(&Text { data: summary });
    thread::sleep(Duration::from_millis(100));
}

fn run_soak_cmd_pub(domain: i32, gen_id: u64, max_secs: u64) {
    let sess = BusSession::open(domain, None).expect("soak cmd session");
    let state_pub = sess
        .declare_typed_publisher::<DriverControlState>(KEY_SOAK_CMD_STATE, QosProfile::SystemStatus)
        .expect("soak cmd state pub");
    let cmd_pub = sess
        .declare_typed_publisher::<FinalVelocityCommand>(
            KEY_SOAK_CMD,
            QosProfile::FinalVelocityCommand,
        )
        .expect("soak cmd pub");
    let stop_sub = sess
        .declare_subscriber(KEY_SOAK_STOP, QosProfile::ControlCommand)
        .expect("soak cmd stop sub");

    let _ = state_pub.publish(&DriverControlState {
        fsm: format!("SOAK_GEN{gen_id}"),
        connected: true,
        ready: true,
        ..DriverControlState::default()
    });

    let deadline = Instant::now() + Duration::from_secs(max_secs + 15);
    let mut seq = gen_id * 1_000_000;
    let period = Duration::from_millis(20);
    let mut next = Instant::now();
    let mut msg = make_cmd(seq);
    while Instant::now() < deadline {
        if stop_sub.take().is_some() {
            break;
        }
        msg.output_seq = seq;
        let _ = cmd_pub.publish_with_timestamp(&msg, now_unix_ns());
        seq += 1;
        next += period;
        let now = Instant::now();
        if next > now {
            thread::sleep(next - now);
        } else {
            next = now;
        }
    }
}

fn bench_small(domain: i32) -> (LatencyStats, bool) {
    let warmup = 50u64;
    let count = 1000u64;
    let mut child = spawn_child(MODE_SMALL, domain, 1, 30);

    let sess = BusSession::open(domain, None).expect("parent open session");
    let shm_enabled = sess.shm_enabled();
    let pub_ = sess
        .declare_typed_publisher::<FinalVelocityCommand>(
            KEY_SMALL_PING,
            QosProfile::FinalVelocityCommand,
        )
        .expect("parent small pub");
    let sub = sess
        .declare_typed_subscriber::<FinalVelocityCommand>(
            KEY_SMALL_PONG,
            QosProfile::FinalVelocityCommand,
        )
        .expect("parent small sub");
    assert!(
        wait_until(Duration::from_secs(5), || {
            pub_.matched_subscribers() >= 1 && sub.matched_publishers() >= 1
        }),
        "parent small match timeout"
    );
    thread::sleep(Duration::from_millis(40));

    let sample_msg = make_cmd(0);
    let wire_bytes = lingtu_zenoh_bus::CdrEncode::encode_cdr(&sample_msg).len();
    for seq in 0..warmup {
        let msg = make_cmd(seq);
        pub_.publish(&msg).expect("warmup publish");
        let (got, _) = sub
            .wait_take(Duration::from_secs(5))
            .expect("warmup wait")
            .expect("warmup sample");
        assert_eq!(got.output_seq, seq);
    }

    let mut one_way_ns = Vec::with_capacity(count as usize);
    let batch_start = Instant::now();
    for seq in warmup..(warmup + count) {
        let msg = make_cmd(seq);
        let t0 = Instant::now();
        pub_.publish(&msg).expect("bench publish");
        let (got, _) = sub
            .wait_take(Duration::from_secs(5))
            .expect("bench wait")
            .expect("bench sample");
        let rtt = t0.elapsed();
        assert_eq!(got.output_seq, seq);
        one_way_ns.push((rtt.as_nanos() / 2) as u64);
    }
    let total_elapsed = batch_start.elapsed();
    let pstats = pub_.stats();
    let sstats = sub.stats();
    let status = child.0.wait().expect("wait small child");
    assert!(status.success(), "small echo child failed: {status}");
    (
        summarize_rtt("small_128b", one_way_ns, wire_bytes, total_elapsed, pstats, sstats),
        shm_enabled,
    )
}

#[allow(clippy::too_many_arguments)]
fn bench_cloud(
    name: &'static str,
    role: &str,
    domain: i32,
    ping_key: &str,
    pong_key: &str,
    qos: QosProfile,
    payload_bytes: usize,
    warmup: u64,
    count: u64,
) -> LatencyStats {
    let mut child = spawn_child(role, domain, 1, 30);

    let sess = BusSession::open(domain, None).expect("parent open session");
    let pub_ = sess
        .declare_typed_publisher::<PointCloud2>(ping_key, qos)
        .expect("parent cloud pub");
    let sub = sess
        .declare_typed_subscriber::<PointCloud2>(pong_key, qos)
        .expect("parent cloud sub");
    assert!(
        wait_until(Duration::from_secs(5), || {
            pub_.matched_subscribers() >= 1 && sub.matched_publishers() >= 1
        }),
        "parent cloud match timeout"
    );
    thread::sleep(Duration::from_millis(40));

    let msg = make_cloud(0, payload_bytes);
    for _ in 0..warmup {
        pub_.publish(&msg).expect("warmup cloud publish");
        let (got, _) = sub
            .wait_take(Duration::from_secs(10))
            .expect("warmup cloud wait")
            .expect("warmup cloud sample");
        assert_eq!(got.data.len(), payload_bytes);
    }

    let mut one_way_ns = Vec::with_capacity(count as usize);
    let batch_start = Instant::now();
    for _ in 0..count {
        let t0 = Instant::now();
        pub_.publish(&msg).expect("bench cloud publish");
        let (got, _) = sub
            .wait_take(Duration::from_secs(10))
            .expect("bench cloud wait")
            .expect("bench cloud sample");
        let rtt = t0.elapsed();
        assert_eq!(got.data.len(), payload_bytes);
        one_way_ns.push((rtt.as_nanos() / 2) as u64);
    }
    let total_elapsed = batch_start.elapsed();
    let pstats = pub_.stats();
    let sstats = sub.stats();
    let status = child.0.wait().expect("wait cloud child");
    assert!(status.success(), "cloud echo child failed: {status}");
    summarize_rtt(name, one_way_ns, payload_bytes, total_elapsed, pstats, sstats)
}

fn pct_us(lat_ns: &mut [u64], num: usize, den: usize) -> f64 {
    if lat_ns.is_empty() {
        return 0.0;
    }
    lat_ns.sort_unstable();
    let idx = ((lat_ns.len() - 1) * num) / den;
    lat_ns[idx] as f64 / 1000.0
}

fn run_soak(cfg: &BenchConfig) -> String {
    let domain = cfg.domain_base + 5;
    let secs = cfg.soak_secs.max(4);
    let rss_start_kb = read_process_rss_kb().unwrap_or(0);

    let sess = BusSession::open(domain, None).expect("soak parent session");
    let shm_enabled = sess.shm_enabled();
    let imu_sub = sess
        .declare_subscriber(KEY_SOAK_IMU, QosProfile::SensorStream)
        .expect("imu sub");
    let cmd_sub = sess
        .declare_subscriber(KEY_SOAK_CMD, QosProfile::FinalVelocityCommand)
        .expect("cmd sub");
    let cmd_state_sub = sess
        .declare_typed_subscriber::<DriverControlState>(KEY_SOAK_CMD_STATE, QosProfile::SystemStatus)
        .expect("cmd state sub");
    let cloud_sub = sess
        .declare_subscriber(KEY_SOAK_CLOUD, QosProfile::LidarPointcloud)
        .expect("cloud sub");
    let map_sub = sess
        .declare_subscriber(KEY_SOAK_MAP, QosProfile::MapCloud)
        .expect("map sub");
    let stop_pub = sess
        .declare_publisher(KEY_SOAK_STOP, QosProfile::ControlCommand)
        .expect("stop pub");
    let steady_report_sub = sess
        .declare_typed_subscriber::<Text>(KEY_SOAK_STEADY_REPORT, QosProfile::CommandAck)
        .expect("steady report sub");

    let mut steady_child = spawn_child(MODE_SOAK_STEADY, domain, 1, secs);
    let mut cmd_child = Some(spawn_child(MODE_SOAK_CMD, domain, 1, secs));

    assert!(
        wait_until(Duration::from_secs(10), || {
            imu_sub.matched_publishers() >= 1
                && cmd_sub.matched_publishers() >= 1
                && cloud_sub.matched_publishers() >= 1
                && map_sub.matched_publishers() >= 1
        }),
        "soak subscribers did not match all publishers"
    );

    let mut imu_lat = Vec::with_capacity((secs * 220) as usize);
    let mut cmd_lat = Vec::with_capacity((secs * 60) as usize);
    let mut cloud_lat = Vec::with_capacity((secs * 25) as usize);
    let mut map_lat = Vec::with_capacity((secs * 3) as usize);
    let mut seen_gen1 = false;
    let mut seen_gen2_state = false;
    let mut seen_gen2_cmd = false;
    let mut crashed = false;
    let mut crash_instant: Option<Instant> = None;
    let mut recovery_ms: Option<f64> = None;

    let start = Instant::now();
    let crash_at = Duration::from_secs(secs / 2);
    let total_dur = Duration::from_secs(secs);

    while start.elapsed() < total_dur {
        while let Some(s) = imu_sub.take() {
            let msg = Imu::decode_cdr(&s.as_bytes()).expect("decode soak imu");
            let _ = msg.header.stamp.sec;
            if s.source_ns > 0 && s.recv_ns >= s.source_ns {
                imu_lat.push(s.recv_ns - s.source_ns);
            }
        }
        while let Some(s) = cmd_sub.take() {
            let msg = FinalVelocityCommand::decode_cdr(&s.as_bytes()).expect("decode soak cmd");
            if msg.output_seq < 2_000_000 {
                seen_gen1 = true;
            } else {
                seen_gen2_cmd = true;
            }
            if s.source_ns > 0 && s.recv_ns >= s.source_ns {
                cmd_lat.push(s.recv_ns - s.source_ns);
            }
        }
        while let Ok(Some((st, _))) = cmd_state_sub.take() {
            if st.fsm == "SOAK_GEN2" {
                seen_gen2_state = true;
            }
        }
        while let Some(s) = cloud_sub.take() {
            let msg = PointCloud2::decode_cdr(&s.as_bytes()).expect("decode soak cloud");
            assert_eq!(msg.data.len(), 240 * 1024);
            if s.source_ns > 0 && s.recv_ns >= s.source_ns {
                cloud_lat.push(s.recv_ns - s.source_ns);
            }
        }
        while let Some(s) = map_sub.take() {
            let msg = PointCloud2::decode_cdr(&s.as_bytes()).expect("decode soak map");
            assert_eq!(msg.data.len(), 1024 * 1024);
            if s.source_ns > 0 && s.recv_ns >= s.source_ns {
                map_lat.push(s.recv_ns - s.source_ns);
            }
        }

        if !crashed && start.elapsed() >= crash_at {
            crashed = true;
            let mut old = cmd_child.take().expect("cmd gen1 missing");
            let _ = old.0.kill();
            let _ = old.0.wait();
            assert!(
                wait_until(Duration::from_secs(5), || cmd_state_sub.matched_publishers() == 0),
                "cmd state liveliness did not drop to 0 after kill"
            );
            while let Some(_) = cmd_sub.take() {}
            while let Ok(Some(_)) = cmd_state_sub.take() {}
            crash_instant = Some(Instant::now());
            cmd_child = Some(spawn_child(MODE_SOAK_CMD, domain, 2, secs));
        }

        if recovery_ms.is_none() && seen_gen2_state && seen_gen2_cmd {
            if let Some(t_crash) = crash_instant {
                recovery_ms = Some(t_crash.elapsed().as_secs_f64() * 1000.0);
            }
        }

        thread::sleep(Duration::from_millis(1));
    }

    let _ = stop_pub.publish_bytes(b"stop");
    let steady_report = steady_report_sub
        .wait_take(Duration::from_secs(8))
        .ok()
        .flatten()
        .map(|(t, _)| t.data)
        .unwrap_or_else(|| "{}".to_owned());
    let status_steady = steady_child.0.wait().expect("wait steady pub");
    assert!(status_steady.success(), "steady pub failed: {status_steady}");
    if let Some(mut child2) = cmd_child.take() {
        let status_cmd = child2.0.wait().expect("wait cmd gen2");
        assert!(status_cmd.success(), "cmd gen2 failed: {status_cmd}");
    }

    let rss_end_kb = read_process_rss_kb().unwrap_or(0);
    let imu_st = imu_sub.stats();
    let cmd_st = cmd_sub.stats();
    let cloud_st = cloud_sub.stats();
    let map_st = map_sub.stats();

    assert!(seen_gen1, "soak did not observe GEN1 cmd_vel");
    assert!(
        seen_gen2_state && seen_gen2_cmd,
        "soak failed crash recovery (gen2_state={seen_gen2_state}, gen2_cmd={seen_gen2_cmd})"
    );
    if shm_enabled {
        assert!(cloud_st.shm_received > 0, "soak cloud never used SHM");
        assert!(map_st.shm_received > 0, "soak map never used SHM");
    }

    let os = env::consts::OS;
    let transport_env =
        env::var("LINGTU_ZENOH_LOCAL_TRANSPORT").unwrap_or_else(|_| "default".to_owned());
    format!(
        "{{\n\
  \"os\": \"{os}\",\n\
  \"local_transport_env\": \"{transport_env}\",\n\
  \"shm_enabled\": {shm_enabled},\n\
  \"soak_secs\": {secs},\n\
  \"parent_rss_start_kb\": {rss_start_kb},\n\
  \"parent_rss_end_kb\": {rss_end_kb},\n\
  \"parent_rss_delta_kb\": {rss_delta},\n\
  \"crash_recovery\": {{\"gen1_ok\": {seen_gen1}, \"gen2_state_ok\": {seen_gen2_state}, \"gen2_cmd_ok\": {seen_gen2_cmd}, \"recovery_ms\": {rec_ms:.2}}},\n\
  \"steady_publisher\": {steady_report},\n\
  \"streams\": {{\n\
    \"imu_200hz\": {{\"received\": {ir}, \"dropped\": {id}, \"shm_received\": {is}, \"net_received\": {in_}, \"p50_us\": {ip50:.2}, \"p99_us\": {ip99:.2}}},\n\
    \"cmd_50hz\": {{\"received\": {cr}, \"dropped\": {cd}, \"shm_received\": {cs}, \"net_received\": {cn}, \"p50_us\": {cp50:.2}, \"p99_us\": {cp99:.2}}},\n\
    \"cloud_240k_20hz\": {{\"received\": {qr}, \"dropped\": {qd}, \"shm_received\": {qs}, \"net_received\": {qn}, \"p50_us\": {qp50:.2}, \"p99_us\": {qp99:.2}}},\n\
    \"map_1m_2hz\": {{\"received\": {mr}, \"dropped\": {md}, \"shm_received\": {ms}, \"net_received\": {mn}, \"p50_us\": {mp50:.2}, \"p99_us\": {mp99:.2}}}\n\
  }}\n\
}}\n",
        rss_delta = rss_end_kb as i64 - rss_start_kb as i64,
        rec_ms = recovery_ms.unwrap_or(-1.0),
        ir = imu_st.received,
        id = imu_st.dropped,
        is = imu_st.shm_received,
        in_ = imu_st.net_received,
        ip50 = pct_us(&mut imu_lat, 50, 100),
        ip99 = pct_us(&mut imu_lat, 99, 100),
        cr = cmd_st.received,
        cd = cmd_st.dropped,
        cs = cmd_st.shm_received,
        cn = cmd_st.net_received,
        cp50 = pct_us(&mut cmd_lat, 50, 100),
        cp99 = pct_us(&mut cmd_lat, 99, 100),
        qr = cloud_st.received,
        qd = cloud_st.dropped,
        qs = cloud_st.shm_received,
        qn = cloud_st.net_received,
        qp50 = pct_us(&mut cloud_lat, 50, 100),
        qp99 = pct_us(&mut cloud_lat, 99, 100),
        mr = map_st.received,
        md = map_st.dropped,
        ms = map_st.shm_received,
        mn = map_st.net_received,
        mp50 = pct_us(&mut map_lat, 50, 100),
        mp99 = pct_us(&mut map_lat, 99, 100),
    )
}

fn main() {
    if let Ok(role) = env::var(ROLE_ENV) {
        let domain: i32 = env::var(DOMAIN_ENV)
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(210);
        let gen_id: u64 = env::var(GEN_ENV)
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(1);
        let secs: u64 = env::var(SECS_ENV)
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(60);
        match role.as_str() {
            MODE_SMALL => run_small_echo(domain, 1050),
            MODE_CLOUD => run_cloud_echo(
                domain,
                KEY_CLOUD_PING,
                KEY_CLOUD_PONG,
                QosProfile::LidarPointcloud,
                210,
            ),
            MODE_MAP => run_cloud_echo(
                domain,
                KEY_MAP_PING,
                KEY_MAP_PONG,
                QosProfile::MapCloud,
                55,
            ),
            MODE_SOAK_STEADY => run_soak_steady_pub(domain, secs),
            MODE_SOAK_CMD => run_soak_cmd_pub(domain, gen_id, secs),
            other => panic!("unknown child role: {other}"),
        }
        return;
    }

    let cfg = parse_args();
    let report = match cfg.mode.as_str() {
        "latency" => {
            let (small, shm_enabled) = bench_small(cfg.domain_base);
            let cloud = bench_cloud(
                "cloud_240k",
                MODE_CLOUD,
                cfg.domain_base + 1,
                KEY_CLOUD_PING,
                KEY_CLOUD_PONG,
                QosProfile::LidarPointcloud,
                240 * 1024,
                10,
                200,
            );
            let map = bench_cloud(
                "map_2m",
                MODE_MAP,
                cfg.domain_base + 2,
                KEY_MAP_PING,
                KEY_MAP_PONG,
                QosProfile::MapCloud,
                2 * 1024 * 1024,
                5,
                50,
            );

            let os = env::consts::OS;
            let transport_env = env::var("LINGTU_ZENOH_LOCAL_TRANSPORT")
                .unwrap_or_else(|_| "default".to_owned());

            let mut cases_json = String::new();
            for (idx, st) in [&small, &cloud, &map].iter().enumerate() {
                if idx > 0 {
                    cases_json.push(',');
                }
                cases_json.push_str(&format!(
                    "\n    \"{name}\": {{\"samples\": {samples}, \"payload_bytes\": {pb}, \"p50_us\": {p50:.2}, \"p95_us\": {p95:.2}, \"p99_us\": {p99:.2}, \"max_us\": {max:.2}, \"msg_per_sec\": {mps:.1}, \"throughput_mb_s\": {mbps:.2}, \"shm_published\": {shm_p}, \"heap_fallback\": {heap_f}, \"shm_alloc_failed\": {shm_fail}, \"shm_received\": {shm_r}, \"net_received\": {net_r}, \"dropped\": {drop_n}}}",
                    name = st.name,
                    samples = st.samples,
                    pb = st.payload_bytes,
                    p50 = st.p50_us,
                    p95 = st.p95_us,
                    p99 = st.p99_us,
                    max = st.max_us,
                    mps = st.msg_per_sec,
                    mbps = st.throughput_mb_s,
                    shm_p = st.pub_stats.shm_published,
                    heap_f = st.pub_stats.heap_fallback,
                    shm_fail = st.pub_stats.shm_alloc_failed,
                    shm_r = st.sub_stats.shm_received,
                    net_r = st.sub_stats.net_received,
                    drop_n = st.sub_stats.dropped,
                ));
            }

            format!(
                "{{\n  \"os\": \"{os}\",\n  \"local_transport_env\": \"{transport_env}\",\n  \"shm_enabled\": {shm_enabled},\n  \"cases\": {{{cases_json}\n  }}\n}}\n"
            )
        }
        "soak" => run_soak(&cfg),
        other => {
            eprintln!("unknown mode '{other}'");
            std::process::exit(2);
        }
    };

    println!("{report}");
    if let Some(path) = cfg.json_out {
        if let Some(parent) = path.parent() {
            let _ = fs::create_dir_all(parent);
        }
        fs::write(&path, report).expect("write json report");
    }
}
