//! Zero-dependency pure-Rust NTRIP v1/v2 client for feeding RTCM3 corrections into UM982.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, PartialEq)]
pub struct NtripConfig {
    pub host: String,
    pub port: u16,
    pub mountpoint: String,
    pub username: String,
    pub password: String,
    pub gga_interval_s: f64,
    pub reconnect_min_s: f64,
    pub reconnect_max_s: f64,
}

impl Default for NtripConfig {
    fn default() -> Self {
        Self {
            host: String::new(),
            port: 8001,
            mountpoint: String::new(),
            username: String::new(),
            password: String::new(),
            gga_interval_s: 5.0,
            reconnect_min_s: 1.0,
            reconnect_max_s: 15.0,
        }
    }
}

impl NtripConfig {
    pub fn is_enabled(&self) -> bool {
        !self.host.trim().is_empty() && !self.mountpoint.trim().is_empty() && self.port > 0
    }
}

/// RFC 4648 base64 encoder (used for HTTP Basic auth without external dependencies).
pub fn base64_encode(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = u32::from(chunk[0]);
        let b1 = if chunk.len() > 1 {
            u32::from(chunk[1])
        } else {
            0
        };
        let b2 = if chunk.len() > 2 {
            u32::from(chunk[2])
        } else {
            0
        };
        let triple = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((triple >> 18) & 0x3F) as usize] as char);
        out.push(TABLE[((triple >> 12) & 0x3F) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((triple >> 6) & 0x3F) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(TABLE[(triple & 0x3F) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

/// Build an NTRIP v1 HTTP request compatible with Qianxun / Sixents / BKG / RTK2GO casters.
pub fn build_ntrip_request(cfg: &NtripConfig) -> String {
    let mount = cfg.mountpoint.trim().trim_start_matches('/');
    let mut req = format!(
        "GET /{mount} HTTP/1.0\r\nHost: {}:{}\r\nNtrip-Version: Ntrip/1.0\r\nUser-Agent: NTRIP LingTu-GNSS/1.0\r\nAccept: */*\r\nConnection: close\r\n",
        cfg.host.trim(),
        cfg.port
    );
    if !cfg.username.is_empty() || !cfg.password.is_empty() {
        let creds = format!("{}:{}", cfg.username, cfg.password);
        req.push_str("Authorization: Basic ");
        req.push_str(&base64_encode(creds.as_bytes()));
        req.push_str("\r\n");
    }
    req.push_str("\r\n");
    req
}

fn connect_once(
    cfg: &NtripConfig,
    running: &AtomicBool,
    latest_gga: &Mutex<Option<String>>,
    sink: &mut dyn FnMut(&[u8]) -> Result<(), String>,
    bytes_counter: &AtomicU64,
) -> Result<(), String> {
    let addr_str = format!("{}:{}", cfg.host.trim(), cfg.port);
    let mut addrs = addr_str
        .to_socket_addrs()
        .map_err(|e| format!("ntrip resolve {addr_str}: {e}"))?;
    let sock_addr = addrs
        .next()
        .ok_or_else(|| format!("ntrip resolve {addr_str}: no addresses"))?;

    let mut stream = TcpStream::connect_timeout(&sock_addr, Duration::from_secs(5))
        .map_err(|e| format!("ntrip connect {addr_str}: {e}"))?;
    stream
        .set_read_timeout(Some(Duration::from_millis(500)))
        .map_err(|e| format!("ntrip set_read_timeout: {e}"))?;
    stream
        .set_write_timeout(Some(Duration::from_secs(3)))
        .map_err(|e| format!("ntrip set_write_timeout: {e}"))?;

    let request = build_ntrip_request(cfg);
    stream
        .write_all(request.as_bytes())
        .map_err(|e| format!("ntrip write request: {e}"))?;

    let mut reader = BufReader::new(
        stream
            .try_clone()
            .map_err(|e| format!("ntrip clone stream: {e}"))?,
    );
    let mut status_line = String::new();
    reader
        .read_line(&mut status_line)
        .map_err(|e| format!("ntrip read status: {e}"))?;
    let status_trimmed = status_line.trim();
    if !(status_trimmed.contains("200") && status_trimmed.to_ascii_uppercase().contains("OK")) {
        return Err(format!("ntrip caster rejected mountpoint: {status_trimmed}"));
    }

    // Drain optional HTTP headers when the caster answers with HTTP/1.x instead of bare ICY 200 OK.
    if status_trimmed.to_ascii_uppercase().starts_with("HTTP/") {
        loop {
            let mut hdr = String::new();
            let n = reader
                .read_line(&mut hdr)
                .map_err(|e| format!("ntrip read header: {e}"))?;
            if n == 0 || hdr == "\r\n" || hdr == "\n" {
                break;
            }
        }
    }

    let gga_interval = Duration::from_secs_f64(cfg.gga_interval_s.clamp(1.0, 60.0));
    let mut last_gga_sent: Option<Instant> = None;
    let mut buf = [0u8; 1024];

    while running.load(Ordering::Relaxed) {
        let gga_due = last_gga_sent.is_none_or(|t| t.elapsed() >= gga_interval);
        if gga_due {
            let gga_opt = latest_gga.lock().ok().and_then(|g| g.clone());
            if let Some(mut gga) = gga_opt {
                if !gga.ends_with("\r\n") {
                    gga.push_str("\r\n");
                }
                stream
                    .write_all(gga.as_bytes())
                    .map_err(|e| format!("ntrip send GGA: {e}"))?;
                last_gga_sent = Some(Instant::now());
            }
        }

        match reader.read(&mut buf) {
            Ok(0) => return Err("ntrip caster closed stream".to_owned()),
            Ok(n) => {
                sink(&buf[..n])?;
                bytes_counter.fetch_add(n as u64, Ordering::Relaxed);
            }
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue;
            }
            Err(e) => return Err(format!("ntrip read error: {e}")),
        }
    }
    Ok(())
}

pub struct NtripClient {
    handle: Option<JoinHandle<()>>,
}

impl NtripClient {
    pub fn spawn(
        cfg: NtripConfig,
        running: Arc<AtomicBool>,
        latest_gga: Arc<Mutex<Option<String>>>,
        mut sink: Box<dyn FnMut(&[u8]) -> Result<(), String> + Send>,
        bytes_counter: Arc<AtomicU64>,
    ) -> Self {
        let handle = thread::spawn(move || {
            let mut backoff_s = cfg.reconnect_min_s.clamp(0.1, 30.0);
            let max_backoff_s = cfg.reconnect_max_s.max(backoff_s);
            while running.load(Ordering::Relaxed) {
                let start = Instant::now();
                let res = connect_once(&cfg, &running, &latest_gga, sink.as_mut(), &bytes_counter);
                if !running.load(Ordering::Relaxed) {
                    break;
                }
                if let Err(err) = res {
                    eprintln!("lingtu_gnss_dds ntrip: {err}");
                }
                // Reset backoff if session stayed healthy for > 15 s.
                if start.elapsed() >= Duration::from_secs(15) {
                    backoff_s = cfg.reconnect_min_s.clamp(0.1, 30.0);
                }
                let sleep_until = Instant::now() + Duration::from_secs_f64(backoff_s);
                while running.load(Ordering::Relaxed) && Instant::now() < sleep_until {
                    thread::sleep(Duration::from_millis(50));
                }
                backoff_s = (backoff_s * 2.0).min(max_backoff_s);
            }
        });
        Self {
            handle: Some(handle),
        }
    }

    pub fn join(mut self) {
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    // Verifies RFC 4648 base64 encoding and NTRIP v1 Basic auth request formatting.
    #[test]
    fn ntrip_request_format() {
        assert_eq!(base64_encode(b"user:pass"), "dXNlcjpwYXNz");
        assert_eq!(base64_encode(b"a"), "YQ==");
        assert_eq!(base64_encode(b"ab"), "YWI=");
        let cfg = NtripConfig {
            host: "rtk.ntrip.qxwz.com".to_owned(),
            port: 8002,
            mountpoint: "/AUTO".to_owned(),
            username: "qx_user".to_owned(),
            password: "secret".to_owned(),
            ..Default::default()
        };
        let req = build_ntrip_request(&cfg);
        assert!(req.starts_with("GET /AUTO HTTP/1.0\r\n"));
        assert!(req.contains("Authorization: Basic "));
        assert!(req.contains("Ntrip-Version: Ntrip/1.0\r\n"));
    }

    // Spins up a local mock NTRIP caster and verifies GGA uplink + RTCM3 byte delivery.
    #[test]
    fn ntrip_loopback_rtcm_stream() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let rtcm_payload = b"\xD3\x00\x04\x43\x21\x10\xFF\x01\x02\x03".to_vec();
        let payload_srv = rtcm_payload.clone();

        let server = thread::spawn(move || {
            let (mut sock, _) = listener.accept().unwrap();
            sock.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
            let mut rdr = BufReader::new(sock.try_clone().unwrap());
            let mut req_lines = String::new();
            loop {
                let mut line = String::new();
                let n = rdr.read_line(&mut line).unwrap();
                req_lines.push_str(&line);
                if n == 0 || line == "\r\n" {
                    break;
                }
            }
            assert!(req_lines.contains("GET /RTCM33_GRCE HTTP/1.0"));
            assert!(req_lines.contains("Authorization: Basic dXNlcjpwYXNz"));
            sock.write_all(b"ICY 200 OK\r\n").unwrap();
            sock.flush().unwrap();

            // Expect client to send latest GGA for VRS.
            let mut gga_line = String::new();
            rdr.read_line(&mut gga_line).unwrap();
            assert!(gga_line.starts_with("$GNGGA,"));

            sock.write_all(&payload_srv).unwrap();
            sock.flush().unwrap();
            thread::sleep(Duration::from_millis(120));
        });

        let running = Arc::new(AtomicBool::new(true));
        let gga = Arc::new(Mutex::new(Some(
            "$GNGGA,123519,3118.2472,N,12130.4926,E,4,18,0.6,12.5,M,10.0,M,0.5,0000*5F".to_owned(),
        )));
        let received = Arc::new(Mutex::new(Vec::<u8>::new()));
        let recv_sink = Arc::clone(&received);
        let bytes = Arc::new(AtomicU64::new(0));

        let cfg = NtripConfig {
            host: "127.0.0.1".to_owned(),
            port,
            mountpoint: "RTCM33_GRCE".to_owned(),
            username: "user".to_owned(),
            password: "pass".to_owned(),
            gga_interval_s: 1.0,
            reconnect_min_s: 0.1,
            reconnect_max_s: 0.2,
        };
        let client = NtripClient::spawn(
            cfg,
            Arc::clone(&running),
            gga,
            Box::new(move |chunk| {
                recv_sink.lock().unwrap().extend_from_slice(chunk);
                Ok(())
            }),
            Arc::clone(&bytes),
        );

        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline && bytes.load(Ordering::Relaxed) < rtcm_payload.len() as u64 {
            thread::sleep(Duration::from_millis(20));
        }
        running.store(false, Ordering::Relaxed);
        client.join();
        server.join().unwrap();

        assert_eq!(*received.lock().unwrap(), rtcm_payload);
    }
}
