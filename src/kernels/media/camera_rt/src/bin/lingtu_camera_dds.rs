//! Pure-Rust camera capture -> POSIX `LTCSHM01` SHM ring + Zenoh publisher (`lingtu_camera_dds`).

use std::env;
use std::process::ExitCode;

use lingtu_camera_rt::camera_dds::{parse_dds_args, DDS_USAGE_TEXT};
use lingtu_camera_rt::signals::install_stop_handlers;

#[cfg(unix)]
mod runtime {
    use std::io;
    use std::os::unix::io::{AsRawFd, RawFd};
    use std::os::unix::process::CommandExt;
    use std::process::{Child, ChildStdout, Command, Stdio};
    use std::thread;
    use std::time::{Duration, SystemTime, UNIX_EPOCH};

    use lingtu_zenoh_bus::generated::messages as msg;
    use lingtu_zenoh_bus::{BusSession, CdrWriter, QosProfile, TypedPublisher};

    use lingtu_camera_rt::camera_dds::{
        attach_calibration, encode_image_cdr, to_camera_info_msg, to_shm_metadata,
        transform_color_frame, transform_depth_frame, write_status_file, CameraDdsStatus,
        DdsCliConfig, RecordSource,
    };
    use lingtu_camera_rt::record::{
        make_deadline, read_exact_until, read_header_until, timestamp_ns, validate_header,
        validate_sequence, ReadResult, RecordHeader, RecordValidation, WaitResult, KIND_COLOR,
        KIND_DEPTH, KIND_INTRINSICS,
    };
    use lingtu_camera_rt::shm::{unix_time_ns, FrameWriter, StreamKind, WriterConfig, FLAG_UPRIGHT};
    use lingtu_camera_rt::signals::stop_requested;
    use lingtu_camera_rt::transform::rotate_intrinsics;

    fn now_seconds() -> f64 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0)
    }

    struct CaptureProcess {
        child: Option<Child>,
        stdout: Option<ChildStdout>,
        fd: RawFd,
    }

    impl CaptureProcess {
        fn start(cfg: &DdsCliConfig) -> Result<Self, String> {
            if cfg.record_source == RecordSource::Stdin {
                return Ok(Self {
                    child: None,
                    stdout: None,
                    fd: libc::STDIN_FILENO,
                });
            }
            let mut cmd = Command::new(&cfg.capture_bin);
            cmd.args(&cfg.capture_args)
                .stdout(Stdio::piped())
                .stderr(Stdio::inherit());
            // Ensure capture subprocess exits if lingtu_camera_dds dies abruptly.
            unsafe {
                cmd.pre_exec(|| {
                    #[cfg(target_os = "linux")]
                    {
                        libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM);
                    }
                    if libc::getppid() == 1 {
                        libc::_exit(1);
                    }
                    Ok(())
                });
            }
            let mut child = cmd
                .spawn()
                .map_err(|e| format!("spawn({}): {e}", cfg.capture_bin))?;
            let stdout = child
                .stdout
                .take()
                .ok_or_else(|| "failed to capture child stdout pipe".to_owned())?;
            let fd = stdout.as_raw_fd();
            Ok(Self {
                child: Some(child),
                stdout: Some(stdout),
                fd,
            })
        }

        fn wait_readable(fd: RawFd, timeout_ms: i32) -> Result<WaitResult, String> {
            if stop_requested() {
                return Ok(WaitResult::EndOfStream);
            }
            let mut pfd = libc::pollfd {
                fd,
                events: libc::POLLIN,
                revents: 0,
            };
            let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            if rc == 0 {
                return Ok(WaitResult::Timeout);
            }
            if rc < 0 {
                let err = io::Error::last_os_error();
                if err.raw_os_error() == Some(libc::EINTR) {
                    return Ok(WaitResult::Retry);
                }
                return Err(format!("poll camera capture: {err}"));
            }
            if (pfd.revents & (libc::POLLERR | libc::POLLNVAL)) != 0 {
                return Err("camera capture pipe error".to_owned());
            }
            if (pfd.revents & libc::POLLHUP) != 0 && (pfd.revents & libc::POLLIN) == 0 {
                return Ok(WaitResult::EndOfStream);
            }
            Ok(WaitResult::Ready)
        }

        fn read_some(fd: RawFd, dst: &mut [u8]) -> Result<isize, String> {
            let n = unsafe { libc::read(fd, dst.as_mut_ptr() as *mut libc::c_void, dst.len()) };
            if n >= 0 {
                return Ok(n);
            }
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                return Ok(-1);
            }
            Err(format!("read camera capture: {err}"))
        }

        fn read_header(
            &self,
            deadline: std::time::Instant,
        ) -> Result<Option<RecordHeader>, String> {
            let fd = self.fd;
            let res = read_header_until(
                deadline,
                || !stop_requested(),
                |ms| Self::wait_readable(fd, ms),
                |buf| Self::read_some(fd, buf),
            )?;
            let Some((header, skipped)) = res else {
                return Ok(None);
            };
            if skipped > 0 {
                eprintln!(
                    "lingtu_camera_dds: skipped {skipped} non-record camera capture bytes"
                );
            }
            Ok(Some(header))
        }

        fn read_exact(
            &self,
            out: &mut [u8],
            deadline: std::time::Instant,
        ) -> Result<bool, String> {
            let fd = self.fd;
            match read_exact_until(
                out,
                deadline,
                |ms| Self::wait_readable(fd, ms),
                |buf| Self::read_some(fd, buf),
            )? {
                ReadResult::Complete => Ok(true),
                ReadResult::EndOfStream => Ok(false),
                ReadResult::Timeout => {
                    Err("camera record exceeded absolute read deadline".to_owned())
                }
            }
        }
    }

    impl Drop for CaptureProcess {
        fn drop(&mut self) {
            self.stdout.take();
            if let Some(mut child) = self.child.take() {
                if matches!(child.try_wait(), Ok(None)) {
                    let pid = child.id() as libc::pid_t;
                    unsafe {
                        libc::kill(pid, libc::SIGINT);
                    }
                    thread::sleep(Duration::from_millis(200));
                    if matches!(child.try_wait(), Ok(None)) {
                        let _ = child.kill();
                        let _ = child.wait();
                    }
                }
            }
        }
    }

    struct DdsRuntime {
        // Publishers drop before `_session` (Rust drops fields in declaration order).
        color_writer: Option<TypedPublisher<msg::Image>>,
        depth_writer: Option<TypedPublisher<msg::Image>>,
        info_writer: TypedPublisher<msg::CameraInfo>,
        _session: BusSession,
    }

    impl DdsRuntime {
        fn open(cfg: &DdsCliConfig) -> Result<Self, String> {
            let session = BusSession::open(cfg.domain_id, None)?;
            let info_writer = session
                .declare_typed_publisher::<msg::CameraInfo>(&cfg.info_topic, QosProfile::CameraInfo)?;
            let (color_writer, depth_writer) = if cfg.publish_image_dds {
                let color = session.declare_typed_publisher::<msg::Image>(
                    &cfg.color_topic,
                    QosProfile::CameraStream,
                )?;
                let depth = session.declare_typed_publisher::<msg::Image>(
                    &cfg.depth_topic,
                    QosProfile::CameraStream,
                )?;
                (Some(color), Some(depth))
            } else {
                (None, None)
            };
            Ok(Self {
                color_writer,
                depth_writer,
                info_writer,
                _session: session,
            })
        }

        fn image_dds_enabled(&self) -> bool {
            self.color_writer.is_some() && self.depth_writer.is_some()
        }

        fn write_info(&self, msg: &msg::CameraInfo) {
            if let Err(err) = self.info_writer.publish(msg) {
                eprintln!("zenoh_publish(camera_info): {err}");
            }
        }

        fn write_color(&self, header: &RecordHeader, encoding: &str, frame_id: &str, payload: &[u8]) {
            write_image_zero_copy(
                self.color_writer.as_ref(),
                "zenoh_publish(camera_color)",
                header,
                encoding,
                frame_id,
                payload,
            );
        }

        fn write_depth(&self, header: &RecordHeader, encoding: &str, frame_id: &str, payload: &[u8]) {
            write_image_zero_copy(
                self.depth_writer.as_ref(),
                "zenoh_publish(camera_depth)",
                header,
                encoding,
                frame_id,
                payload,
            );
        }
    }

    fn write_image_zero_copy(
        writer: Option<&TypedPublisher<msg::Image>>,
        what: &str,
        header: &RecordHeader,
        encoding: &str,
        frame_id: &str,
        payload: &[u8],
    ) {
        let Some(writer) = writer else {
            return;
        };
        if !writer.has_matching_subscribers() {
            return;
        }
        let mut counter = CdrWriter::new_counter();
        if let Err(err) = encode_image_cdr(&mut counter, header, encoding, frame_id, payload) {
            eprintln!("{what}: {err}");
            return;
        }
        let encoded_len = counter.len();
        let ts_ns = match timestamp_ns(header.timestamp_s) {
            Ok(ns) => ns,
            Err(err) => {
                eprintln!("{what}: {err}");
                return;
            }
        };
        if let Err(err) = writer.raw().publish_in_place(encoded_len, ts_ns, |slot| {
            let mut w = CdrWriter::from_slice(slot);
            let _ = encode_image_cdr(&mut w, header, encoding, frame_id, payload);
        }) {
            eprintln!("{what}: {err}");
        }
    }

    fn shm_writer_config(cfg: &DdsCliConfig, name: &str, source_generation: u64) -> WriterConfig {
        WriterConfig {
            name: name.to_owned(),
            slot_count: cfg.shm_slot_count,
            slot_capacity: cfg.shm_slot_capacity,
            source_generation,
            ..WriterConfig::default()
        }
    }

    pub fn run(cfg: DdsCliConfig) -> Result<(), String> {
        let dds = DdsRuntime::open(&cfg)?;
        let source_generation = unix_time_ns();
        let mut color_shm =
            FrameWriter::open(shm_writer_config(&cfg, &cfg.color_shm, source_generation))?;
        let mut depth_shm =
            FrameWriter::open(shm_writer_config(&cfg, &cfg.depth_shm, source_generation))?;
        let mut info_shm =
            FrameWriter::open(shm_writer_config(&cfg, &cfg.info_shm, source_generation))?;
        let capture = CaptureProcess::start(&cfg)?;

        let mut status = CameraDdsStatus {
            image_dds_enabled: dds.image_dds_enabled(),
            ..CameraDdsStatus::default()
        };
        let mut records: u64 = 0;
        let mut last_info_header: Option<RecordHeader> = None;
        let mut next_info_publish_s = 0.0f64;

        let capture_label = if cfg.record_source == RecordSource::Stdin {
            "stdin"
        } else {
            cfg.capture_bin.as_str()
        };
        eprintln!(
            "lingtu_camera_dds: domain={} color_shm={} depth_shm={} info_shm={} image_dds={} record_source={} capture={}",
            cfg.domain_id,
            cfg.color_shm,
            cfg.depth_shm,
            cfg.info_shm,
            if cfg.publish_image_dds { "enabled" } else { "disabled" },
            cfg.record_source.as_str(),
            capture_label
        );

        let mut payload = Vec::<u8>::with_capacity(cfg.shm_slot_capacity as usize);
        let mut transformed = Vec::<u8>::with_capacity(cfg.shm_slot_capacity as usize);
        let shm_flags = if cfg.upright { FLAG_UPRIGHT } else { 0 };

        while !stop_requested() {
            payload.clear();
            let record_deadline = make_deadline(cfg.capture_stale_timeout_ms);
            let header = match capture.read_header(record_deadline) {
                Ok(Some(h)) => h,
                Ok(None) => {
                    if !stop_requested() && (cfg.max_frames == 0 || records < cfg.max_frames) {
                        status.last_error =
                            "camera capture ended before publishing the next record".to_owned();
                        write_status_file(&cfg.status_file, &status);
                        return Err(status.last_error);
                    }
                    break;
                }
                Err(err) => {
                    status.last_error = err.clone();
                    write_status_file(&cfg.status_file, &status);
                    return Err(err);
                }
            };

            let hdr_check = validate_header(&header);
            if hdr_check != RecordValidation::Valid {
                let err = hdr_check.reason().to_owned();
                status.last_error = err.clone();
                write_status_file(&cfg.status_file, &status);
                return Err(err);
            }
            let seq_check = validate_sequence(&header, last_info_header.is_some());
            if seq_check != RecordValidation::Valid {
                let err = seq_check.reason().to_owned();
                status.last_error = err.clone();
                write_status_file(&cfg.status_file, &status);
                return Err(err);
            }

            payload.resize(header.payload_size as usize, 0);
            if !payload.is_empty() {
                match capture.read_exact(&mut payload, record_deadline) {
                    Ok(true) => {}
                    Ok(false) => {
                        status.last_error =
                            "camera capture ended before publishing full payload".to_owned();
                        write_status_file(&cfg.status_file, &status);
                        return Err(status.last_error);
                    }
                    Err(err) => {
                        status.last_error = err.clone();
                        write_status_file(&cfg.status_file, &status);
                        return Err(err);
                    }
                }
            }

            if header.kind == KIND_INTRINSICS {
                last_info_header = Some(header);
                let mut published_info = header;
                rotate_intrinsics(&mut published_info, cfg.rotate_deg)?;
                let meta = to_shm_metadata(
                    &published_info,
                    StreamKind::Info,
                    "camera_info",
                    &cfg.frame_id,
                    shm_flags,
                )?;
                status.info_shm_sequence = info_shm.publish(&meta, &[])?;
                let info_msg = to_camera_info_msg(&published_info, &cfg.frame_id)?;
                dds.write_info(&info_msg);
                status.info_frames += 1;
                next_info_publish_s = now_seconds() + 1.0;
            } else if header.kind == KIND_COLOR {
                let (out_header, encoding, use_transformed) = transform_color_frame(
                    &header,
                    &payload,
                    &cfg.output_format,
                    cfg.rotate_deg,
                    &mut transformed,
                )?;
                let out_bytes: &[u8] = if use_transformed {
                    &transformed
                } else {
                    &payload
                };
                let shm_header =
                    attach_calibration(&out_header, last_info_header.as_ref(), cfg.rotate_deg)?;
                let meta = to_shm_metadata(
                    &shm_header,
                    StreamKind::Color,
                    encoding,
                    &cfg.frame_id,
                    shm_flags,
                )?;
                status.color_shm_sequence = color_shm.publish(&meta, out_bytes)?;
                if dds.image_dds_enabled() {
                    dds.write_color(&out_header, encoding, &cfg.frame_id, out_bytes);
                }
                status.color_frames += 1;
            } else if header.kind == KIND_DEPTH {
                let (out_header, encoding, use_transformed) =
                    transform_depth_frame(&header, &payload, cfg.rotate_deg, &mut transformed)?;
                let out_bytes: &[u8] = if use_transformed {
                    &transformed
                } else {
                    &payload
                };
                let shm_header =
                    attach_calibration(&out_header, last_info_header.as_ref(), cfg.rotate_deg)?;
                let meta = to_shm_metadata(
                    &shm_header,
                    StreamKind::Depth,
                    encoding,
                    &cfg.frame_id,
                    shm_flags,
                )?;
                status.depth_shm_sequence = depth_shm.publish(&meta, out_bytes)?;
                if dds.image_dds_enabled() {
                    dds.write_depth(&out_header, encoding, &cfg.frame_id, out_bytes);
                }
                status.depth_frames += 1;
            }

            let now_s = now_seconds();
            if let Some(last_info) = last_info_header {
                if now_s >= next_info_publish_s {
                    let mut info_header = last_info;
                    info_header.timestamp_s = now_s;
                    rotate_intrinsics(&mut info_header, cfg.rotate_deg)?;
                    let meta = to_shm_metadata(
                        &info_header,
                        StreamKind::Info,
                        "camera_info",
                        &cfg.frame_id,
                        shm_flags,
                    )?;
                    status.info_shm_sequence = info_shm.publish(&meta, &[])?;
                    let info_msg = to_camera_info_msg(&info_header, &cfg.frame_id)?;
                    dds.write_info(&info_msg);
                    status.info_frames += 1;
                    next_info_publish_s = now_s + 1.0;
                }
            }

            status.last_ts = now_s;
            records += 1;
            if records % 30 == 0 {
                write_status_file(&cfg.status_file, &status);
            }
            if cfg.max_frames > 0 && records >= cfg.max_frames {
                break;
            }
        }

        write_status_file(&cfg.status_file, &status);
        Ok(())
    }
}

#[cfg(not(unix))]
mod runtime {
    use lingtu_camera_rt::camera_dds::DdsCliConfig;

    pub fn run(_cfg: DdsCliConfig) -> Result<(), String> {
        Err("lingtu_camera_dds requires Linux/Unix POSIX SHM".to_owned())
    }
}

fn main() -> ExitCode {
    install_stop_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let cfg = match parse_dds_args(&args) {
        Ok(Some(cfg)) => cfg,
        Ok(None) => {
            eprint!("{DDS_USAGE_TEXT}");
            return ExitCode::SUCCESS;
        }
        Err(err) => {
            eprintln!("lingtu_camera_dds failed: {err}");
            return ExitCode::from(1);
        }
    };
    if let Err(err) = runtime::run(cfg) {
        eprintln!("lingtu_camera_dds failed: {err}");
        return ExitCode::from(1);
    }
    ExitCode::SUCCESS
}
