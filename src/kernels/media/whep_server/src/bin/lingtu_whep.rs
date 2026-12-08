//! Pure-Rust str0m + Zenoh WHEP server binary (`lingtu_whep`).

use std::env;
use std::net::IpAddr;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use tokio::net::TcpListener;
use tokio::sync::{mpsc, watch};

use lingtu_whep::http::{serve_whep_http, HttpConfig};
use lingtu_whep::hub::{spawn_whep_hub, HubConfig};
use lingtu_whep::zenoh_bridge::start_zenoh_bridge;

static STOP_FLAG: OnceLock<Arc<AtomicBool>> = OnceLock::new();

fn stop_flag() -> &'static Arc<AtomicBool> {
    STOP_FLAG.get_or_init(|| Arc::new(AtomicBool::new(false)))
}

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    if let Some(flag) = STOP_FLAG.get() {
        flag.store(true, Ordering::SeqCst);
    }
}

#[cfg(unix)]
fn install_signal_handlers() {
    let _ = stop_flag();
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as *const () as usize);
        libc::signal(libc::SIGTERM, handle_signal as *const () as usize);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {
    let _ = stop_flag();
}

struct CliConfig {
    bind_addr: String,
    endpoint_path: String,
    endpoint_url: String,
    status_file: Option<PathBuf>,
    domain_id: i32,
    bind_ips: Vec<String>,
    public_ip: Option<IpAddr>,
    preferred_udp_port: Option<u16>,
    initial_bitrate_kbps: u32,
}

fn parse_listen(raw: &str) -> (String, Option<String>) {
    let stripped = raw
        .trim()
        .strip_prefix("http://")
        .or_else(|| raw.trim().strip_prefix("https://"))
        .unwrap_or(raw.trim());
    match stripped.split_once('/') {
        Some((host_port, rest)) => (
            host_port.to_owned(),
            Some(format!("/{}", rest.trim_matches('/'))),
        ),
        None => (stripped.to_owned(), None),
    }
}

fn parse_cli(args: &[String]) -> Result<CliConfig, String> {
    let listen_env = env::var("LINGTU_VIDEO_LISTEN").unwrap_or_else(|_| "http://127.0.0.1:9090".to_owned());
    let (mut bind_addr, parsed_path) = parse_listen(&listen_env);
    let mut endpoint_path = parsed_path.unwrap_or_else(|| "/whep/endpoint".to_owned());
    let mut status_file = env::var("LINGTU_VIDEO_STATUS_FILE")
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .or_else(|| Some(PathBuf::from("/dev/shm/lingtu/video_status.json")));
    let mut domain_id: i32 = env::var("LINGTU_DDS_DOMAIN_ID")
        .ok()
        .and_then(|s| s.trim().parse().ok())
        .unwrap_or(0);
    let mut bind_ips: Vec<String> = env::var("LINGTU_WEBRTC_UDP_IPS")
        .unwrap_or_default()
        .split(',')
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .collect();
    let mut public_ip: Option<IpAddr> = env::var("LINGTU_WEBRTC_PUBLIC_IP")
        .ok()
        .and_then(|s| s.trim().parse().ok());
    let mut preferred_udp_port: Option<u16> = env::var("LINGTU_VIDEO_UDP_PORT")
        .ok()
        .and_then(|s| s.trim().parse().ok());
    let mut initial_bitrate_kbps: u32 = env::var("LINGTU_VIDEO_BITRATE")
        .ok()
        .and_then(|s| s.trim().parse::<u32>().ok())
        .map(|bps| if bps > 50_000 { bps / 1000 } else { bps })
        .unwrap_or(2000);

    let mut i = 0;
    while i < args.len() {
        let arg = &args[i];
        let next = |idx: usize| -> Result<&str, String> {
            args.get(idx + 1)
                .map(String::as_str)
                .ok_or_else(|| format!("missing value for {arg}"))
        };
        match arg.as_str() {
            "--listen" => {
                let (addr, path) = parse_listen(next(i)?);
                bind_addr = addr;
                if let Some(p) = path {
                    endpoint_path = p;
                }
                i += 2;
            }
            "--endpoint-path" => {
                let p = next(i)?.trim().trim_matches('/');
                endpoint_path = format!("/{p}");
                i += 2;
            }
            "--status-file" => {
                let raw = next(i)?.trim();
                status_file = if raw.is_empty() || raw == "-" {
                    None
                } else {
                    Some(PathBuf::from(raw))
                };
                i += 2;
            }
            "--domain-id" => {
                domain_id = next(i)?
                    .parse()
                    .map_err(|_| format!("invalid --domain-id: {}", args[i + 1]))?;
                i += 2;
            }
            "--udp-ips" => {
                bind_ips = next(i)?
                    .split(',')
                    .map(|s| s.trim().to_owned())
                    .filter(|s| !s.is_empty())
                    .collect();
                i += 2;
            }
            "--public-ip" => {
                public_ip = Some(
                    next(i)?
                        .parse()
                        .map_err(|_| format!("invalid --public-ip: {}", args[i + 1]))?,
                );
                i += 2;
            }
            "--udp-port" => {
                preferred_udp_port = Some(
                    next(i)?
                        .parse()
                        .map_err(|_| format!("invalid --udp-port: {}", args[i + 1]))?,
                );
                i += 2;
            }
            "--bitrate-kbps" => {
                initial_bitrate_kbps = next(i)?
                    .parse()
                    .map_err(|_| format!("invalid --bitrate-kbps: {}", args[i + 1]))?;
                i += 2;
            }
            "--help" | "-h" => {
                return Err(
                    "Usage: lingtu_whep [--listen URL_OR_ADDR] [--endpoint-path PATH] [--status-file PATH] [--domain-id N] [--udp-ips CSV] [--public-ip IP] [--udp-port PORT] [--bitrate-kbps KBPS]"
                        .to_owned(),
                );
            }
            other => return Err(format!("unknown argument: {other}")),
        }
    }

    let advertised_host = if let Some(rest) = bind_addr.strip_prefix("0.0.0.0:") {
        format!("127.0.0.1:{rest}")
    } else {
        bind_addr.clone()
    };
    let endpoint_url = env::var("LINGTU_WEBRTC_URL")
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| format!("http://{advertised_host}{endpoint_path}"));

    Ok(CliConfig {
        bind_addr,
        endpoint_path,
        endpoint_url,
        status_file,
        domain_id,
        bind_ips,
        public_ip,
        preferred_udp_port,
        initial_bitrate_kbps,
    })
}

fn main() -> ExitCode {
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let cli = match parse_cli(&args) {
        Ok(c) => c,
        Err(msg) => {
            eprintln!("{msg}");
            return ExitCode::from(2);
        }
    };

    let rt = match tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .worker_threads(2)
        .build()
    {
        Ok(r) => r,
        Err(err) => {
            eprintln!("lingtu_whep: tokio runtime init failed: {err}");
            return ExitCode::from(2);
        }
    };

    let exit = rt.block_on(async move {
        let listener = match TcpListener::bind(&cli.bind_addr).await {
            Ok(l) => l,
            Err(err) => {
                eprintln!("lingtu_whep: bind {} failed: {err}", cli.bind_addr);
                return ExitCode::from(2);
            }
        };

        let (frame_tx, frame_rx) = mpsc::channel(4);
        let (control_tx, control_rx) = mpsc::channel(32);

        let hub_cfg = HubConfig {
            bind_ips: cli.bind_ips,
            public_ip: cli.public_ip,
            preferred_udp_port: cli.preferred_udp_port,
            endpoint_url: cli.endpoint_url.clone(),
            status_file: cli.status_file,
            initial_bitrate_kbps: cli.initial_bitrate_kbps,
        };

        let (hub, hub_task) = match spawn_whep_hub(hub_cfg, frame_rx, control_tx) {
            Ok(pair) => pair,
            Err(err) => {
                eprintln!("lingtu_whep: hub init failed: {err}");
                return ExitCode::from(2);
            }
        };

        let zenoh_handles =
            match start_zenoh_bridge(cli.domain_id, Arc::clone(stop_flag()), frame_tx, control_rx)
            {
                Ok(h) => h,
                Err(err) => {
                    eprintln!("lingtu_whep: zenoh bridge init failed: {err}");
                    hub.shutdown().await;
                    let _ = hub_task.await;
                    return ExitCode::from(2);
                }
            };

        let (shutdown_tx, shutdown_rx) = watch::channel(false);
        let http_cfg = HttpConfig {
            endpoint_path: cli.endpoint_path,
            session_prefix: "/whep/session".to_owned(),
        };
        let mut http_task = tokio::spawn(serve_whep_http(
            listener,
            hub.clone(),
            http_cfg,
            shutdown_rx,
        ));
        let mut hub_task = hub_task;

        let mut exit_code = ExitCode::SUCCESS;
        let stop_wait = async {
            while !stop_flag().load(Ordering::Relaxed) {
                tokio::time::sleep(Duration::from_millis(100)).await;
            }
        };
        tokio::pin!(stop_wait);

        tokio::select! {
            _ = &mut stop_wait => {
                let _ = shutdown_tx.send(true);
                hub.shutdown().await;
                let _ = http_task.await;
                let _ = hub_task.await;
            }
            res = &mut http_task => {
                eprintln!("lingtu_whep: HTTP server task exited unexpectedly: {res:?}");
                stop_flag().store(true, Ordering::SeqCst);
                hub.shutdown().await;
                let _ = hub_task.await;
                exit_code = ExitCode::FAILURE;
            }
            res = &mut hub_task => {
                eprintln!("lingtu_whep: WHEP hub task exited unexpectedly: {res:?}");
                stop_flag().store(true, Ordering::SeqCst);
                let _ = shutdown_tx.send(true);
                let _ = http_task.await;
                exit_code = ExitCode::FAILURE;
            }
        }
        zenoh_handles.join();
        exit_code
    });

    exit
}
