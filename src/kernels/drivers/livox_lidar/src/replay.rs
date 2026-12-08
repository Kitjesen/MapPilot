#![forbid(unsafe_code)]

//! Stdin `LTU1` record validation and timestamp-paced replay matching `main.cpp`.

use std::io::{self, Read};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use crate::clock::{ReplayDeadlineRestamper, StreamExitState};
use crate::driver::StreamSink;
use crate::wire::{
    ImuSample, LidarPoint, OdomPrior, RecordHeader, IMU_SAMPLE_BYTES, LEGACY_ODOM_PRIOR_BYTES,
    MAX_REPLAY_PAYLOAD_BYTES, ODOM_PRIOR_BYTES, POINT_BYTES, RECORD_CLOUD, RECORD_HEADER_BYTES,
    RECORD_IMU, RECORD_ODOM_PRIOR, RECORD_REGISTERED_CLOUD,
};

#[derive(Debug, Clone, Copy)]
pub struct ReplayOptions {
    pub replay_rate: f64,
    pub validate_only: bool,
    pub restamp_records: bool,
    pub navigation_fixture: bool,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ReplaySummary {
    pub cloud_records: u64,
    pub imu_records: u64,
    pub odom_records: u64,
    pub registered_cloud_records: u64,
    pub exit_code: i32,
}

enum ReadExactStatus {
    Ok,
    CleanEof,
    Truncated,
}

fn read_exact_or_clean_eof<R: Read>(reader: &mut R, buf: &mut [u8]) -> ReadExactStatus {
    let mut total = 0usize;
    while total < buf.len() {
        match reader.read(&mut buf[total..]) {
            Ok(0) => {
                return if total == 0 {
                    ReadExactStatus::CleanEof
                } else {
                    ReadExactStatus::Truncated
                };
            }
            Ok(n) => total += n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(_) => return ReadExactStatus::Truncated,
        }
    }
    ReadExactStatus::Ok
}

fn read_exact_payload<R: Read>(reader: &mut R, buf: &mut [u8]) -> bool {
    matches!(read_exact_or_clean_eof(reader, buf), ReadExactStatus::Ok)
}

pub fn run_stdin_records<R: Read>(
    reader: &mut R,
    sink: Option<&dyn StreamSink>,
    exit_state: &Arc<StreamExitState>,
    opts: ReplayOptions,
) -> ReplaySummary {
    let mut first_timestamp_ns: Option<u64> = None;
    let mut restamper = ReplayDeadlineRestamper::new();
    let mut replay_start_instant = Instant::now();
    let mut replay_start_steady_ns = 0u64;
    let mut summary = ReplaySummary::default();

    let finish = |summary: &mut ReplaySummary, code: i32| {
        summary.exit_code = code;
        eprintln!(
            "stdin records: clouds={} imu={} odom={} registered_clouds={} mode={}",
            summary.cloud_records,
            summary.imu_records,
            summary.odom_records,
            summary.registered_cloud_records,
            if opts.validate_only { "validate" } else { "replay" }
        );
        *summary
    };

    while !exit_state.quit_requested() {
        let mut hdr_buf = [0u8; RECORD_HEADER_BYTES];
        match read_exact_or_clean_eof(reader, &mut hdr_buf) {
            ReadExactStatus::Ok => {}
            ReadExactStatus::CleanEof => return finish(&mut summary, 0),
            ReadExactStatus::Truncated => return finish(&mut summary, 1),
        }
        let header = match RecordHeader::decode_le(&hdr_buf) {
            Ok(h) => h,
            Err(msg) => {
                eprintln!("{msg}");
                return finish(&mut summary, 2);
            }
        };
        if header.payload_bytes > MAX_REPLAY_PAYLOAD_BYTES {
            eprintln!("stdin record payload exceeds safety limit");
            return finish(&mut summary, 2);
        }

        let first_ts = *first_timestamp_ns.get_or_insert_with(|| {
            replay_start_instant = Instant::now();
            replay_start_steady_ns = restamper.steady_now_ns();
            header.timestamp_ns
        });

        let relative_ns = header.timestamp_ns.saturating_sub(first_ts);
        let timeline_rate = if opts.replay_rate > 0.0 {
            opts.replay_rate
        } else {
            1.0
        };
        let scaled_relative_ns = (relative_ns as f64) / timeline_rate;
        if !scaled_relative_ns.is_finite() || scaled_relative_ns > i64::MAX as f64 {
            eprintln!("stdin record replay timeline overflows steady clock");
            return finish(&mut summary, 2);
        }
        let target_offset_ns = scaled_relative_ns as u64;
        let target_instant = replay_start_instant + Duration::from_nanos(target_offset_ns);
        let target_steady_ns = replay_start_steady_ns.saturating_add(target_offset_ns);

        if opts.replay_rate > 0.0 && !opts.navigation_fixture {
            sleep_until_or_quit(target_instant, exit_state);
            if exit_state.quit_requested() {
                return finish(&mut summary, 0);
            }
        }

        let output_ts = if !opts.restamp_records || opts.navigation_fixture {
            header.timestamp_ns
        } else {
            restamper.stamp_ns(header.timestamp_ns, target_steady_ns)
        };

        match header.record_type {
            RECORD_CLOUD => {
                let expected = (header.count as u64).saturating_mul(POINT_BYTES as u64);
                if header.payload_bytes as u64 != expected {
                    eprintln!("stdin cloud payload size mismatch");
                    return finish(&mut summary, 2);
                }
                let mut raw = vec![0u8; header.payload_bytes as usize];
                if !raw.is_empty() && !read_exact_payload(reader, &mut raw) {
                    eprintln!("stdin cloud payload truncated");
                    return finish(&mut summary, 1);
                }
                let points = decode_points(&raw);
                summary.cloud_records += 1;
                if !opts.validate_only {
                    if let Some(s) = sink {
                        if !s.emit_cloud(0, output_ts, &points) {
                            return finish(&mut summary, 1);
                        }
                    }
                }
            }
            RECORD_IMU => {
                if header.count != 1 || header.payload_bytes as usize != IMU_SAMPLE_BYTES {
                    eprintln!("stdin imu payload size mismatch");
                    return finish(&mut summary, 2);
                }
                let mut raw = [0u8; IMU_SAMPLE_BYTES];
                if !read_exact_payload(reader, &mut raw) {
                    eprintln!("stdin imu payload truncated");
                    return finish(&mut summary, 1);
                }
                let imu = ImuSample::decode_le(&raw).unwrap();
                summary.imu_records += 1;
                if !opts.validate_only {
                    if let Some(s) = sink {
                        if !s.emit_imu(output_ts, &imu) {
                            return finish(&mut summary, 1);
                        }
                    }
                }
            }
            RECORD_ODOM_PRIOR => {
                let len = header.payload_bytes as usize;
                if header.count != 1 || (len != ODOM_PRIOR_BYTES && len != LEGACY_ODOM_PRIOR_BYTES)
                {
                    eprintln!("stdin odom prior payload size mismatch");
                    return finish(&mut summary, 2);
                }
                let mut raw = vec![0u8; len];
                if !read_exact_payload(reader, &mut raw) {
                    eprintln!("stdin odom prior payload truncated");
                    return finish(&mut summary, 1);
                }
                let prior = OdomPrior::decode_le(&raw).unwrap();
                if !prior.angular_velocity_valid() {
                    eprintln!("stdin odom prior angular velocity is invalid");
                    return finish(&mut summary, 2);
                }
                summary.odom_records += 1;
                if !opts.validate_only {
                    if let Some(s) = sink {
                        if !s.emit_odom_prior(output_ts, &prior) {
                            return finish(&mut summary, 1);
                        }
                    }
                }
            }
            RECORD_REGISTERED_CLOUD => {
                let expected = (header.count as u64).saturating_mul(POINT_BYTES as u64);
                if header.payload_bytes as u64 != expected {
                    eprintln!("stdin registered cloud payload size mismatch");
                    return finish(&mut summary, 2);
                }
                let mut raw = vec![0u8; header.payload_bytes as usize];
                if !raw.is_empty() && !read_exact_payload(reader, &mut raw) {
                    eprintln!("stdin registered cloud payload truncated");
                    return finish(&mut summary, 1);
                }
                let points = decode_points(&raw);
                summary.registered_cloud_records += 1;
                if !opts.validate_only && !opts.navigation_fixture {
                    eprintln!("stdin registered cloud requires --navigation-fixture");
                    return finish(&mut summary, 2);
                }
                if !opts.validate_only {
                    if let Some(s) = sink {
                        if !s.emit_registered_cloud(output_ts, &points) {
                            return finish(&mut summary, 1);
                        }
                    }
                }
            }
            unknown => {
                eprintln!("stdin record has unknown type: {unknown}");
                return finish(&mut summary, 2);
            }
        }
    }

    finish(&mut summary, 0)
}

fn decode_points(raw: &[u8]) -> Vec<LidarPoint> {
    raw.chunks_exact(POINT_BYTES)
        .filter_map(LidarPoint::decode_le)
        .collect()
}

fn sleep_until_or_quit(deadline: Instant, exit_state: &StreamExitState) {
    while !exit_state.quit_requested() {
        let now = Instant::now();
        if now >= deadline {
            break;
        }
        let rem = deadline - now;
        thread::sleep(rem.min(Duration::from_millis(25)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn validate_stdin_records_cloud_imu_and_legacy_odom() {
        let mut bytes = Vec::new();
        let pt = LidarPoint {
            x: 1.0,
            y: 2.0,
            z: 3.0,
            intensity: 50.0,
            offset_time_ns: 100,
            tag: 0,
            line: 1,
            flags: 0,
        };
        let hdr_cloud = RecordHeader {
            record_type: RECORD_CLOUD,
            reserved: [0; 3],
            timestamp_ns: 1_000_000_000,
            sequence: 0,
            count: 1,
            payload_bytes: POINT_BYTES as u32,
        };
        bytes.extend_from_slice(&hdr_cloud.encode_le());
        bytes.extend_from_slice(&pt.encode_le());

        let imu = ImuSample {
            gyro_x: 0.1,
            gyro_y: 0.2,
            gyro_z: 0.3,
            acc_x: 0.0,
            acc_y: 0.0,
            acc_z: 1.0,
        };
        let hdr_imu = RecordHeader {
            record_type: RECORD_IMU,
            reserved: [0; 3],
            timestamp_ns: 1_005_000_000,
            sequence: 1,
            count: 1,
            payload_bytes: IMU_SAMPLE_BYTES as u32,
        };
        bytes.extend_from_slice(&hdr_imu.encode_le());
        bytes.extend_from_slice(&imu.encode_le());

        let odom = OdomPrior {
            qw: 1.0,
            ..OdomPrior::default()
        };
        let hdr_odom = RecordHeader {
            record_type: RECORD_ODOM_PRIOR,
            reserved: [0; 3],
            timestamp_ns: 1_010_000_000,
            sequence: 2,
            count: 1,
            payload_bytes: LEGACY_ODOM_PRIOR_BYTES as u32,
        };
        bytes.extend_from_slice(&hdr_odom.encode_le());
        bytes.extend_from_slice(&odom.encode_le()[..LEGACY_ODOM_PRIOR_BYTES]);

        let exit = Arc::new(StreamExitState::new());
        let mut cursor = Cursor::new(bytes);
        let summary = run_stdin_records(
            &mut cursor,
            None,
            &exit,
            ReplayOptions {
                replay_rate: 0.0,
                validate_only: true,
                restamp_records: false,
                navigation_fixture: false,
            },
        );
        assert_eq!(summary.exit_code, 0);
        assert_eq!(summary.cloud_records, 1);
        assert_eq!(summary.imu_records, 1);
        assert_eq!(summary.odom_records, 1);
    }
}
