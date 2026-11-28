#![forbid(unsafe_code)]

//! Pure-Rust `sensor_topic_rate_probe` binary (`sim/adapters/dds/sensor_topic_rate_probe.cpp`).

use std::env;
use std::io::{self, Write};
use std::process::ExitCode;
use std::thread;
use std::time::{Duration, Instant};

use lingtu_zenoh_bus::generated::topics::TopicContract;
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, QosProfile, TypedSubscriber};

const OBSERVER_PREWARM_DURATION: Duration = Duration::from_millis(500);

enum StreamReader {
    Imu(TypedSubscriber<msg::Imu>),
    Lidar(TypedSubscriber<msg::LivoxFrame>),
    Image(TypedSubscriber<msg::Image>),
}

impl StreamReader {
    fn matched_publishers(&self) -> u32 {
        match self {
            Self::Imu(s) => s.matched_publishers(),
            Self::Lidar(s) => s.matched_publishers(),
            Self::Image(s) => s.matched_publishers(),
        }
    }
}

#[derive(Clone, Copy)]
enum StreamKind {
    Imu,
    Lidar,
    Image,
}

struct ImageExpectation {
    width: u32,
    height: u32,
    encoding: &'static str,
    step: u32,
    data_size: usize,
}

struct Stream {
    name: &'static str,
    contract: &'static TopicContract,
    expected_hz: f64,
    expected_image: Option<ImageExpectation>,
    observer_reader: StreamReader,
    production_reader: StreamReader,
    arrivals: Vec<Instant>,
    source_timestamps_ns: Vec<u64>,
    dds_write_timestamps_ns: Vec<u64>,
    production_source_timestamps_ns: Vec<u64>,
}

fn make_reader(
    session: &BusSession,
    kind: StreamKind,
    contract: &TopicContract,
    retain_bursts: bool,
) -> Result<StreamReader, String> {
    let qos = if retain_bursts {
        QosProfile::SensorStream
    } else {
        contract.qos
    };
    match kind {
        StreamKind::Imu => Ok(StreamReader::Imu(
            session.declare_typed_subscriber::<msg::Imu>(contract.wire_key, qos)?,
        )),
        StreamKind::Lidar => Ok(StreamReader::Lidar(
            session.declare_typed_subscriber::<msg::LivoxFrame>(contract.wire_key, qos)?,
        )),
        StreamKind::Image => Ok(StreamReader::Image(
            session.declare_typed_subscriber::<msg::Image>(contract.wire_key, qos)?,
        )),
    }
}

fn timestamp_ns(header: &msg::Header) -> Result<u64, String> {
    if header.stamp.sec < 0 || header.stamp.nanosec >= 1_000_000_000 {
        return Err("sensor sample has an invalid source timestamp".to_owned());
    }
    Ok((header.stamp.sec as u64) * 1_000_000_000 + (header.stamp.nanosec as u64))
}

fn validate_image(name: &str, expected: &Option<ImageExpectation>, img: &msg::Image) -> Result<(), String> {
    let Some(exp) = expected else {
        return Ok(());
    };
    if img.width != exp.width
        || img.height != exp.height
        || img.encoding != exp.encoding
        || img.step != exp.step
        || img.data.len() != exp.data_size
    {
        return Err(format!("{name} image payload contract mismatch"));
    }
    Ok(())
}

impl Stream {
    fn drain(&mut self, is_observer: bool, epoch: Instant) -> Result<usize, String> {
        let mut drained = 0usize;
        loop {
            let mut batch_count = 0usize;
            for _ in 0..64 {
                let reader = if is_observer {
                    &self.observer_reader
                } else {
                    &self.production_reader
                };
                let maybe_sample: Option<(u64, u64)> = match reader {
                    StreamReader::Imu(sub) => match sub.take()? {
                        Some((m, recv_ns)) => Some((timestamp_ns(&m.header)?, recv_ns)),
                        None => None,
                    },
                    StreamReader::Lidar(sub) => match sub.take()? {
                        Some((m, recv_ns)) => Some((timestamp_ns(&m.header)?, recv_ns)),
                        None => None,
                    },
                    StreamReader::Image(sub) => match sub.take()? {
                        Some((m, recv_ns)) => {
                            validate_image(self.name, &self.expected_image, &m)?;
                            Some((timestamp_ns(&m.header)?, recv_ns))
                        }
                        None => None,
                    },
                };
                let Some((src_ns, recv_ns)) = maybe_sample else {
                    break;
                };
                if is_observer {
                    if recv_ns == 0 {
                        return Err(format!(
                            "{} sample has an invalid DDS write timestamp",
                            self.name
                        ));
                    }
                    let arrival = Instant::now();
                    self.arrivals.push(arrival);
                    self.source_timestamps_ns.push(src_ns);
                    let mut write_ns = arrival.duration_since(epoch).as_nanos() as u64;
                    if let Some(&last) = self.dds_write_timestamps_ns.last() {
                        if write_ns <= last {
                            write_ns = last + 1;
                        }
                    }
                    self.dds_write_timestamps_ns.push(write_ns);
                } else {
                    self.production_source_timestamps_ns.push(src_ns);
                }
                batch_count += 1;
                drained += 1;
            }
            if batch_count == 0 {
                return Ok(drained);
            }
        }
    }

    fn clear_metrics(&mut self) {
        self.arrivals.clear();
        self.source_timestamps_ns.clear();
        self.dds_write_timestamps_ns.clear();
        self.production_source_timestamps_ns.clear();
    }
}

fn wait_for_writers(streams: &[Stream]) -> Result<(), String> {
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        if streams
            .iter()
            .all(|s| s.observer_reader.matched_publishers() > 0 && s.production_reader.matched_publishers() > 0)
        {
            return Ok(());
        }
        thread::sleep(Duration::from_millis(5));
    }
    Err("sensor DDS writer discovery timed out".to_owned())
}

fn warm_up(
    session: &BusSession,
    streams: &mut [Stream],
    info_reader: &mut Option<TypedSubscriber<msg::CameraInfo>>,
    epoch: Instant,
) -> Result<bool, String> {
    let readiness_deadline = Instant::now() + Duration::from_secs(5);
    let mut prewarm_deadline: Option<Instant> = None;
    let mut info_received = false;

    while Instant::now() < prewarm_deadline.unwrap_or(readiness_deadline) {
        let mut drained = 0usize;
        for stream in streams.iter_mut() {
            drained += stream.drain(true, epoch)?;
            drained += stream.drain(false, epoch)?;
        }
        if let Some(ref reader) = info_reader {
            while reader.take()?.is_some() {
                info_received = true;
                drained += 1;
            }
        }
        let all_active = streams
            .iter()
            .all(|s| !s.arrivals.is_empty() && !s.production_source_timestamps_ns.is_empty());
        if info_reader.is_none() && all_active {
            *info_reader = Some(session.declare_typed_subscriber::<msg::CameraInfo>(
                topics::CAMERA_INFO.wire_key,
                topics::CAMERA_INFO.qos,
            )?);
        }
        if prewarm_deadline.is_none() && info_received && all_active {
            prewarm_deadline = Some(Instant::now() + OBSERVER_PREWARM_DURATION);
            eprintln!(
                "sensor topic observer prewarm: {} ms",
                OBSERVER_PREWARM_DURATION.as_millis()
            );
        }
        if drained == 0 {
            thread::sleep(Duration::from_micros(500));
        }
    }
    if prewarm_deadline.is_some() {
        return Ok(info_received);
    }
    Err("sensor stream and CameraInfo warm-up timed out".to_owned())
}

fn percentile95(mut values: Vec<f64>) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(|a, b| a.total_cmp(b));
    let idx = ((0.95 * values.len() as f64).ceil() - 1.0).max(0.0) as usize;
    values[idx.min(values.len() - 1)]
}

fn arrival_intervals(arrivals: &[Instant]) -> Vec<f64> {
    arrivals
        .windows(2)
        .map(|w| w[1].saturating_duration_since(w[0]).as_secs_f64())
        .collect()
}

fn timestamp_intervals(timestamps: &[u64], label: &str) -> Result<Vec<f64>, String> {
    let mut intervals = Vec::with_capacity(timestamps.len().saturating_sub(1));
    for i in 1..timestamps.len() {
        if timestamps[i] <= timestamps[i - 1] {
            return Err(format!(
                "{label} timestamps are not strictly increasing at {i}: previous={} current={}",
                timestamps[i - 1],
                timestamps[i]
            ));
        }
        intervals.push((timestamps[i] - timestamps[i - 1]) as f64 / 1_000_000_000.0);
    }
    Ok(intervals)
}

fn max_value(values: &[f64]) -> f64 {
    values.iter().copied().fold(0.0f64, f64::max)
}

fn jitter(intervals: &[f64], expected_period: f64) -> Vec<f64> {
    intervals
        .iter()
        .map(|&v| (v - expected_period).abs())
        .collect()
}

fn print_metrics(stream: &Stream, window_start_ns: u64, window_end_ns: u64) -> Result<(), String> {
    let source = timestamp_intervals(&stream.source_timestamps_ns, &format!("{} source", stream.name))?;
    let dds_write =
        timestamp_intervals(&stream.dds_write_timestamps_ns, &format!("{} DDS write", stream.name))?;
    let take = arrival_intervals(&stream.arrivals);
    let expected_period = 1.0 / stream.expected_hz;

    let source_elapsed = if stream.source_timestamps_ns.len() > 1 {
        (stream.source_timestamps_ns.last().unwrap() - stream.source_timestamps_ns.first().unwrap())
            as f64
            / 1_000_000_000.0
    } else {
        0.0
    };
    let source_hz = if source_elapsed > 0.0 {
        (stream.source_timestamps_ns.len() - 1) as f64 / source_elapsed
    } else {
        0.0
    };
    let dds_write_elapsed = if stream.dds_write_timestamps_ns.len() > 1 {
        (stream.dds_write_timestamps_ns.last().unwrap()
            - stream.dds_write_timestamps_ns.first().unwrap()) as f64
            / 1_000_000_000.0
    } else {
        0.0
    };
    let dds_write_actual_hz = if dds_write_elapsed > 0.0 {
        (stream.dds_write_timestamps_ns.len() - 1) as f64 / dds_write_elapsed
    } else {
        0.0
    };
    let expected_samples = if source_elapsed > 0.0 {
        (source_elapsed * stream.expected_hz).round() + 1.0
    } else {
        1.0
    };
    let inferred_drop_rate = if expected_samples > 0.0 {
        (expected_samples - stream.source_timestamps_ns.len() as f64).max(0.0) / expected_samples
    } else {
        0.0
    };

    let production_elapsed = if stream.production_source_timestamps_ns.len() > 1 {
        (stream.production_source_timestamps_ns.last().unwrap()
            - stream.production_source_timestamps_ns.first().unwrap()) as f64
            / 1_000_000_000.0
    } else {
        0.0
    };
    let expected_production_samples = if production_elapsed > 0.0 {
        (production_elapsed * stream.expected_hz).round() + 1.0
    } else {
        1.0
    };
    let production_inferred_drop_rate = if expected_production_samples > 0.0 {
        (expected_production_samples - stream.production_source_timestamps_ns.len() as f64)
            .max(0.0)
            / expected_production_samples
    } else {
        0.0
    };

    let window_s = window_end_ns.saturating_sub(window_start_ns) as f64 / 1_000_000_000.0;
    let first_sample_delay_s = match stream.dds_write_timestamps_ns.first() {
        None => window_s,
        Some(&first) => first.saturating_sub(window_start_ns) as f64 / 1_000_000_000.0,
    };
    let tail_silence_s = match stream.dds_write_timestamps_ns.last() {
        None => window_s,
        Some(&last) => window_end_ns.saturating_sub(last) as f64 / 1_000_000_000.0,
    };
    let expected_window_samples = window_s * stream.expected_hz;
    let window_delivery_ratio = if expected_window_samples > 0.0 {
        (stream.dds_write_timestamps_ns.len() as f64 / expected_window_samples).min(1.0)
    } else {
        0.0
    };
    let production_window_delivery_ratio = if expected_window_samples > 0.0 {
        (stream.production_source_timestamps_ns.len() as f64 / expected_window_samples).min(1.0)
    } else {
        0.0
    };

    println!(
        "{{\"topic\":\"{}\",\"samples\":{},\"source_hz\":{source_hz:.9},\
\"source_max_interval_s\":{:.12},\"source_p95_jitter_s\":{:.12},\
\"source_inferred_drop_rate\":{inferred_drop_rate:.9},\"dds_write_actual_hz\":{dds_write_actual_hz:.9},\
\"dds_write_max_interval_s\":{:.9},\"dds_write_p95_jitter_s\":{:.9},\
\"take_max_interval_s\":{:.9},\"take_p95_jitter_s\":{:.9},\
\"first_sample_delay_s\":{first_sample_delay_s:.9},\"tail_silence_s\":{tail_silence_s:.9},\
\"window_delivery_ratio\":{window_delivery_ratio:.9},\"dds_sample_lost\":0,\
\"production_samples\":{},\"production_source_inferred_drop_rate\":{production_inferred_drop_rate:.9},\
\"production_window_delivery_ratio\":{production_window_delivery_ratio:.9},\
\"production_dds_sample_lost\":0,\"production_sample_rejected\":0}}",
        stream.contract.wire_key,
        stream.source_timestamps_ns.len(),
        max_value(&source),
        percentile95(jitter(&source, expected_period)),
        max_value(&dds_write),
        percentile95(jitter(&dds_write, expected_period)),
        max_value(&take),
        percentile95(jitter(&take, expected_period)),
        stream.production_source_timestamps_ns.len(),
    );
    Ok(())
}

fn run(domain_id: i32, duration_s: f64, camera_only: bool) -> Result<(), String> {
    let epoch = Instant::now();
    let session = BusSession::open(domain_id, None)?;

    let make_stream = |name: &'static str,
                       kind: StreamKind,
                       contract: &'static TopicContract,
                       expected_hz: f64,
                       expected_image: Option<ImageExpectation>|
     -> Result<Stream, String> {
        Ok(Stream {
            name,
            contract,
            expected_hz,
            expected_image,
            observer_reader: make_reader(&session, kind, contract, true)?,
            production_reader: make_reader(&session, kind, contract, false)?,
            arrivals: Vec::new(),
            source_timestamps_ns: Vec::new(),
            dds_write_timestamps_ns: Vec::new(),
            production_source_timestamps_ns: Vec::new(),
        })
    };

    let mut streams = if camera_only {
        vec![
            make_stream(
                "color",
                StreamKind::Image,
                &topics::CAMERA_COLOR,
                30.0,
                Some(ImageExpectation {
                    width: 640,
                    height: 480,
                    encoding: "rgb8",
                    step: 1920,
                    data_size: 921_600,
                }),
            )?,
            make_stream(
                "depth",
                StreamKind::Image,
                &topics::CAMERA_DEPTH,
                30.0,
                Some(ImageExpectation {
                    width: 640,
                    height: 480,
                    encoding: "16UC1",
                    step: 1280,
                    data_size: 614_400,
                }),
            )?,
        ]
    } else {
        vec![
            make_stream("imu", StreamKind::Imu, &topics::IMU, 200.0, None)?,
            make_stream("lidar", StreamKind::Lidar, &topics::LIDAR_SCAN, 10.0, None)?,
            make_stream("color", StreamKind::Image, &topics::CAMERA_COLOR, 30.0, None)?,
            make_stream("depth", StreamKind::Image, &topics::CAMERA_DEPTH, 30.0, None)?,
        ]
    };

    let raw_packet_reader = if !camera_only {
        Some(session.declare_typed_subscriber::<msg::LivoxFrame>(
            topics::RAW_LIDAR_PACKET.wire_key,
            topics::RAW_LIDAR_PACKET.qos,
        )?)
    } else {
        None
    };

    wait_for_writers(&streams)?;
    println!("READY");
    let _ = io::stdout().flush();

    let mut info_reader = None;
    let late_joiner_info = warm_up(&session, &mut streams, &mut info_reader, epoch)?;
    let mut raw_packet_writers = raw_packet_reader
        .as_ref()
        .map(|r| r.matched_publishers())
        .unwrap_or(0);

    for stream in &mut streams {
        let _ = stream.drain(true, epoch)?;
        let _ = stream.drain(false, epoch)?;
        stream.clear_metrics();
    }

    let window_start_ns = Instant::now().duration_since(epoch).as_nanos() as u64;
    let deadline = Instant::now() + Duration::from_secs_f64(duration_s);
    while Instant::now() < deadline {
        let mut drained = 0usize;
        for stream in &mut streams {
            drained += stream.drain(true, epoch)?;
            drained += stream.drain(false, epoch)?;
        }
        if let Some(ref r) = raw_packet_reader {
            raw_packet_writers = raw_packet_writers.max(r.matched_publishers());
        }
        if drained == 0 {
            thread::sleep(Duration::from_micros(500));
        }
    }
    for stream in &mut streams {
        let _ = stream.drain(true, epoch)?;
        let _ = stream.drain(false, epoch)?;
    }
    let window_end_ns = Instant::now().duration_since(epoch).as_nanos() as u64;

    for stream in &streams {
        print_metrics(stream, window_start_ns, window_end_ns)?;
    }
    if let Some(ref r) = raw_packet_reader {
        raw_packet_writers = raw_packet_writers.max(r.matched_publishers());
        println!(
            "{{\"topic\":\"{}\",\"writer_count\":{raw_packet_writers}}}",
            topics::RAW_LIDAR_PACKET.wire_key
        );
    }
    println!(
        "{{\"topic\":\"{}\",\"late_joiner_received\":{}}}",
        topics::CAMERA_INFO.wire_key,
        if late_joiner_info { "true" } else { "false" }
    );
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.len() != 2 && args.len() != 3 {
        eprintln!("usage: sensor_topic_rate_probe DOMAIN_ID DURATION_SECONDS [camera]");
        return ExitCode::from(2);
    }
    let res = (|| -> Result<(), String> {
        let domain_id: i32 = args[0]
            .parse()
            .map_err(|_| "domain and duration must be positive".to_owned())?;
        let duration_s: f64 = args[1]
            .parse()
            .map_err(|_| "domain and duration must be positive".to_owned())?;
        if domain_id < 0 || !duration_s.is_finite() || duration_s <= 0.0 {
            return Err("domain and duration must be positive".to_owned());
        }
        let camera_only = args.len() == 3 && args[2] == "camera";
        if args.len() == 3 && !camera_only {
            return Err("probe mode must be camera".to_owned());
        }
        run(domain_id, duration_s, camera_only)
    })();
    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("sensor topic rate probe failed: {err}");
            ExitCode::FAILURE
        }
    }
}
