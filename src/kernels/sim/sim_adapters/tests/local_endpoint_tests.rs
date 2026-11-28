#![forbid(unsafe_code)]

//! Authenticated local TCP endpoint tests mirroring `test_local_endpoint_server.cpp`
//! plus a live cross-language compatibility test against
//! `sim/scripts/mujoco/native_runtime_endpoint.py`.

use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_sim_adapters::local_endpoint_os::unprotect_secret;
use lingtu_sim_adapters::local_endpoint_server::{
    canonical_ack, canonical_readiness, canonical_request, to_hex, EndpointError,
    LocalEndpointServer, ServerConfig,
};

fn unique_dir(prefix: &str) -> PathBuf {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("{prefix}-{}-{nanos}-{n}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // Normalize/canonicalize so macOS/Windows/Linux temp symlinks never fail lexical checks.
    std::fs::canonicalize(&dir).unwrap_or(dir)
}

fn read_secret_hex(auth_path: &Path) -> (Vec<u8>, Vec<u8>, String) {
    let protected = std::fs::read(auth_path).unwrap();
    let raw = unprotect_secret(&protected).unwrap();
    assert_eq!(raw.len(), 32);
    let hex = to_hex(&raw);
    (protected, raw, hex)
}

fn connect_loopback(port: u16) -> TcpStream {
    let stream = TcpStream::connect(SocketAddr::from((Ipv4Addr::LOCALHOST, port))).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    stream
        .set_write_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    stream
}

fn frame_bytes(payload: &str) -> Vec<u8> {
    let len = payload.len() as u32;
    let mut out = Vec::with_capacity(4 + payload.len());
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(payload.as_bytes());
    out
}

fn send_frame(stream: &mut TcpStream, payload: &str) {
    stream.write_all(&frame_bytes(payload)).unwrap();
}

fn recv_frame(stream: &mut TcpStream) -> std::io::Result<String> {
    let mut hdr = [0u8; 4];
    stream.read_exact(&mut hdr)?;
    let size = u32::from_be_bytes(hdr) as usize;
    assert!((1..=4096).contains(&size));
    let mut buf = vec![0u8; size];
    stream.read_exact(&mut buf)?;
    Ok(String::from_utf8(buf).unwrap())
}

fn recv_line(stream: &mut TcpStream) -> String {
    let mut line = Vec::new();
    let mut b = [0u8; 1];
    loop {
        stream.read_exact(&mut b).unwrap();
        if b[0] == b'\n' {
            return String::from_utf8(line).unwrap();
        }
        assert!(b[0] <= 0x7f);
        line.push(b[0]);
        assert!(line.len() <= 4096);
    }
}

#[test]
fn canonical_handshake_and_binary_stream() {
    let dir = unique_dir("lingtu-ep-bin");
    let readiness = dir.join("sensor.ready.json");
    let sid = "a".repeat(64);
    let cfg = ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1".to_owned(),
        product_session_id: sid.clone(),
        readiness_path: readiness,
        auth_file_name: "sensor.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg.clone()).unwrap();
    server.start().unwrap();
    let port = server.port().unwrap();
    let auth_path = server.auth_path().to_path_buf();
    let payload: Vec<u8> = vec![b'L', b'T', b'U', b'1', 1, 0, 0, 0, 0xde, 0xad, 0xbe, 0xef];
    let payload_clone = payload.clone();

    let client = thread::spawn(move || {
        let (_, _, nonce) = read_secret_hex(&auth_path);
        let mut conn = connect_loopback(port);
        send_frame(&mut conn, &canonical_request(&cfg, &nonce));
        assert_eq!(recv_frame(&mut conn).unwrap(), canonical_ack(&cfg));
        conn.write_all(&payload_clone).unwrap();
    });

    let mut stream = server.accept_authenticated(Duration::from_millis(1500)).unwrap();
    let received = stream
        .read_exact(payload.len(), Duration::from_millis(1000))
        .unwrap();
    assert_eq!(received, payload);
    stream.close();
    client.join().unwrap();
    server.close();
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn bulk_read_reports_orderly_eof_and_timeout() {
    // 1. Orderly EOF.
    let dir = unique_dir("lingtu-ep-bulk");
    let cfg = ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1".to_owned(),
        product_session_id: "6".repeat(64),
        readiness_path: dir.join("bulk.ready.json"),
        auth_file_name: "bulk.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg.clone()).unwrap();
    server.start().unwrap();
    let port = server.port().unwrap();
    let auth_path = server.auth_path().to_path_buf();
    let payload: Vec<u8> = vec![b'L', b'T', b'U', b'1', 2, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9];
    let p2 = payload.clone();

    let client = thread::spawn(move || {
        let (_, _, nonce) = read_secret_hex(&auth_path);
        let mut conn = connect_loopback(port);
        send_frame(&mut conn, &canonical_request(&cfg, &nonce));
        assert_eq!(recv_frame(&mut conn).unwrap(), canonical_ack(&cfg));
        conn.write_all(&p2).unwrap();
        conn.shutdown(Shutdown::Write).unwrap();
    });

    let mut stream = server.accept_authenticated(Duration::from_millis(1500)).unwrap();
    let mut received = Vec::new();
    while received.len() < payload.len() {
        let chunk = stream
            .read_some(64, Duration::from_millis(1000))
            .unwrap()
            .expect("unexpected EOF before payload");
        received.extend_from_slice(&chunk);
    }
    assert_eq!(received, payload);
    assert!(stream.read_some(64, Duration::from_millis(1000)).unwrap().is_none());
    stream.close();
    client.join().unwrap();
    server.close();
    let _ = std::fs::remove_dir_all(&dir);

    // 2. Bulk read timeout is not EOF.
    let dir = unique_dir("lingtu-ep-bulk-to");
    let cfg = ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1".to_owned(),
        product_session_id: "8".repeat(64),
        readiness_path: dir.join("bulk-timeout.ready.json"),
        auth_file_name: "bulk-timeout.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg.clone()).unwrap();
    server.start().unwrap();
    let port = server.port().unwrap();
    let auth_path = server.auth_path().to_path_buf();

    let client = thread::spawn(move || {
        let (_, _, nonce) = read_secret_hex(&auth_path);
        let mut conn = connect_loopback(port);
        send_frame(&mut conn, &canonical_request(&cfg, &nonce));
        assert_eq!(recv_frame(&mut conn).unwrap(), canonical_ack(&cfg));
        thread::sleep(Duration::from_millis(300));
    });

    let mut stream = server.accept_authenticated(Duration::from_millis(1500)).unwrap();
    let err = stream.read_some(64, Duration::from_millis(100)).unwrap_err();
    assert!(err.is_timeout());
    stream.close();
    client.join().unwrap();
    server.close();
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn pre_accept_poll_and_independent_handshake_deadline() {
    // Pre-accept poll timeout then valid client.
    let dir = unique_dir("lingtu-ep-poll");
    let cfg = ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1-v1".to_owned(),
        product_session_id: "6".repeat(64),
        readiness_path: dir.join("poll.ready.json"),
        auth_file_name: "poll.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg.clone()).unwrap();
    server.start().unwrap();
    assert!(server
        .accept_authenticated(Duration::from_millis(50))
        .unwrap_err()
        .is_timeout());

    let port = server.port().unwrap();
    let auth_path = server.auth_path().to_path_buf();
    let client = thread::spawn(move || {
        let (_, _, nonce) = read_secret_hex(&auth_path);
        let mut conn = connect_loopback(port);
        send_frame(&mut conn, &canonical_request(&cfg, &nonce));
        assert_eq!(recv_frame(&mut conn).unwrap(), canonical_ack(&cfg));
        conn.write_all(b"OK").unwrap();
    });
    let mut stream = server.accept_authenticated(Duration::from_millis(1500)).unwrap();
    assert_eq!(stream.read_exact(2, Duration::from_millis(1000)).unwrap(), b"OK");
    stream.close();
    client.join().unwrap();
    server.close();
    let _ = std::fs::remove_dir_all(&dir);

    // Accepted socket gets independent handshake deadline.
    let dir = unique_dir("lingtu-ep-indep");
    let cfg = ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1-v1".to_owned(),
        product_session_id: "8".repeat(64),
        readiness_path: dir.join("indep.ready.json"),
        auth_file_name: "indep.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg).unwrap();
    server.start().unwrap();
    let _silent = connect_loopback(server.port().unwrap());
    let started = Instant::now();
    let err = server
        .accept_authenticated_with_timeouts(Duration::from_millis(50), Duration::from_millis(150))
        .unwrap_err();
    let elapsed = started.elapsed();
    assert!(err.is_timeout());
    assert!(elapsed >= Duration::from_millis(100));
    assert!(elapsed < Duration::from_millis(500));
    server.close();
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn rejected_auth_and_timeout_preserve_slot_and_ascii_lines() {
    // 1. Unauthenticated timeout does not consume client slot.
    let dir = unique_dir("lingtu-ep-slot");
    let cfg = ServerConfig {
        role: "driver_bridge".to_owned(),
        protocol: "line-v1".to_owned(),
        product_session_id: "c".repeat(64),
        readiness_path: dir.join("auth-timeout.ready.json"),
        auth_file_name: "auth-timeout.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg.clone()).unwrap();
    server.start().unwrap();
    let port = server.port().unwrap();
    let silent = thread::spawn(move || {
        let _conn = connect_loopback(port);
        thread::sleep(Duration::from_millis(250));
    });
    assert!(server
        .accept_authenticated(Duration::from_millis(100))
        .unwrap_err()
        .is_timeout());
    silent.join().unwrap();

    let auth_path = server.auth_path().to_path_buf();
    let cfg_c = cfg.clone();
    let client = thread::spawn(move || {
        let (_, _, nonce) = read_secret_hex(&auth_path);
        let mut conn = connect_loopback(port);
        send_frame(&mut conn, &canonical_request(&cfg_c, &nonce));
        assert_eq!(recv_frame(&mut conn).unwrap(), canonical_ack(&cfg_c));
        conn.write_all(b"CMD 0.25 -0.50 9\n").unwrap();
        assert_eq!(recv_line(&mut conn), "ACK 9 1");
    });
    let mut stream = server.accept_authenticated(Duration::from_millis(1500)).unwrap();
    assert_eq!(
        stream.read_line(4096, Duration::from_millis(1000)).unwrap(),
        "CMD 0.25 -0.50 9"
    );
    stream
        .write_all(b"ACK 9 1\n", Duration::from_millis(1000))
        .unwrap();
    stream.close();
    client.join().unwrap();

    // Single-use after authenticated accept.
    assert!(matches!(
        server.accept_authenticated(Duration::from_millis(50)),
        Err(EndpointError::Protocol(_))
    ));
    server.close();
    let _ = std::fs::remove_dir_all(&dir);

    // 2. Malformed + wrong auth rejected without consuming slot.
    let dir = unique_dir("lingtu-ep-wrong");
    let cfg = ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1".to_owned(),
        product_session_id: "c".repeat(64),
        readiness_path: dir.join("wrong.ready.json"),
        auth_file_name: "wrong.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg.clone()).unwrap();
    server.start().unwrap();
    let port = server.port().unwrap();
    let auth_path = server.auth_path().to_path_buf();
    let client = thread::spawn(move || {
        {
            let mut c = connect_loopback(port);
            c.write_all(&[0, 0, 0, 0]).unwrap();
            assert!(recv_frame(&mut c).is_err());
        }
        {
            let mut c = connect_loopback(port);
            send_frame(&mut c, &canonical_request(&cfg, &"0".repeat(64)));
            assert!(recv_frame(&mut c).is_err());
        }
        let (_, _, nonce) = read_secret_hex(&auth_path);
        let mut c = connect_loopback(port);
        send_frame(&mut c, &canonical_request(&cfg, &nonce));
        assert_eq!(recv_frame(&mut c).unwrap(), canonical_ack(&cfg));
        c.write_all(b"OK").unwrap();
    });
    let mut stream = server.accept_authenticated(Duration::from_millis(1500)).unwrap();
    assert_eq!(stream.read_exact(2, Duration::from_millis(1000)).unwrap(), b"OK");
    stream.close();
    client.join().unwrap();
    assert!(server.accept_authenticated(Duration::from_millis(50)).is_err());
    server.close();
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn handshake_and_line_drip_use_absolute_deadlines() {
    // Handshake drip.
    let dir = unique_dir("lingtu-ep-hdrip");
    let cfg = ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1".to_owned(),
        product_session_id: "d".repeat(64),
        readiness_path: dir.join("drip.ready.json"),
        auth_file_name: "drip.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg.clone()).unwrap();
    server.start().unwrap();
    let port = server.port().unwrap();
    let auth_path = server.auth_path().to_path_buf();
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let client = thread::spawn(move || {
        let (_, _, nonce) = read_secret_hex(&auth_path);
        let req = frame_bytes(&canonical_request(&cfg, &nonce));
        let mut conn = connect_loopback(port);
        for b in req {
            if stop_c.load(Ordering::Relaxed) || conn.write_all(&[b]).is_err() {
                return;
            }
            thread::sleep(Duration::from_millis(40));
        }
    });
    let started = Instant::now();
    let err = server.accept_authenticated(Duration::from_millis(150)).unwrap_err();
    let elapsed = started.elapsed();
    stop.store(true, Ordering::Relaxed);
    client.join().unwrap();
    assert!(err.is_timeout());
    assert!(elapsed >= Duration::from_millis(100) && elapsed < Duration::from_millis(400));
    assert!(server.accept_authenticated(Duration::from_millis(80)).is_err());
    server.close();
    let _ = std::fs::remove_dir_all(&dir);

    // Line drip.
    let dir = unique_dir("lingtu-ep-ldrip");
    let cfg = ServerConfig {
        role: "driver_bridge".to_owned(),
        protocol: "line-v1".to_owned(),
        product_session_id: "4".repeat(64),
        readiness_path: dir.join("line-drip.ready.json"),
        auth_file_name: "line-drip.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg.clone()).unwrap();
    server.start().unwrap();
    let port = server.port().unwrap();
    let auth_path = server.auth_path().to_path_buf();
    let stop = Arc::new(AtomicBool::new(false));
    let stop_c = Arc::clone(&stop);
    let client = thread::spawn(move || {
        let (_, _, nonce) = read_secret_hex(&auth_path);
        let mut conn = connect_loopback(port);
        send_frame(&mut conn, &canonical_request(&cfg, &nonce));
        assert_eq!(recv_frame(&mut conn).unwrap(), canonical_ack(&cfg));
        for &b in b"COMMAND 123456\n" {
            if stop_c.load(Ordering::Relaxed) || conn.write_all(&[b]).is_err() {
                return;
            }
            thread::sleep(Duration::from_millis(40));
        }
    });
    let mut stream = server.accept_authenticated(Duration::from_millis(1500)).unwrap();
    let started = Instant::now();
    let err = stream.read_line(4096, Duration::from_millis(150)).unwrap_err();
    let elapsed = started.elapsed();
    stop.store(true, Ordering::Relaxed);
    stream.close();
    client.join().unwrap();
    assert!(err.is_timeout());
    assert!(elapsed >= Duration::from_millis(100) && elapsed < Duration::from_millis(400));
    server.close();
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn readiness_publication_lease_ownership_and_identity_guards() {
    // 1. Canonical readiness + private auth (0600 on Unix / DPAPI on Windows) + cleanup.
    let dir = unique_dir("lingtu-ep-pub");
    let readiness_path = dir.join("published.ready.json");
    let auth_path = dir.join("published.auth");
    let cfg = ServerConfig {
        role: "driver_bridge".to_owned(),
        protocol: "line-v1".to_owned(),
        product_session_id: "e".repeat(64),
        readiness_path: readiness_path.clone(),
        auth_file_name: "published.auth".to_owned(),
    };
    let mut server = LocalEndpointServer::new(cfg.clone()).unwrap();
    server.start().unwrap();
    let port = server.port().unwrap();
    let readiness_text = std::fs::read_to_string(&readiness_path).unwrap();
    assert_eq!(readiness_text, canonical_readiness(&cfg, port));
    assert!(!readiness_text.contains("nonce"));
    assert_eq!(server.readiness_path(), readiness_path.as_path());
    assert_eq!(server.auth_path(), auth_path.as_path());

    let (protected, raw, _) = read_secret_hex(&auth_path);
    assert!(protected.len() <= 4096);
    #[cfg(windows)]
    {
        assert_ne!(protected, raw);
        assert!(!protected.windows(raw.len()).any(|w| w == raw.as_slice()));
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(protected, raw);
        let mode = std::fs::metadata(&auth_path).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600);
    }
    server.close();
    assert!(!readiness_path.exists());
    assert!(!auth_path.exists());
    let _ = std::fs::remove_dir_all(&dir);

    // 2. Close preserves successor files.
    let dir = unique_dir("lingtu-ep-succ");
    let rp = dir.join("successor.ready.json");
    let ap = dir.join("successor.auth");
    let mut server = LocalEndpointServer::new(ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1".to_owned(),
        product_session_id: "f".repeat(64),
        readiness_path: rp.clone(),
        auth_file_name: "successor.auth".to_owned(),
    })
    .unwrap();
    server.start().unwrap();
    std::fs::remove_file(&rp).unwrap();
    std::fs::remove_file(&ap).unwrap();
    std::fs::write(&rp, b"successor-r").unwrap();
    std::fs::write(&ap, b"successor-a").unwrap();
    server.close();
    assert_eq!(std::fs::read(&rp).unwrap(), b"successor-r");
    assert_eq!(std::fs::read(&ap).unwrap(), b"successor-a");
    let _ = std::fs::remove_dir_all(&dir);

    // 3. Lost readiness lease prevents auth cleanup.
    let dir = unique_dir("lingtu-ep-lease");
    let rp = dir.join("lease.ready.json");
    let ap = dir.join("lease.auth");
    let mut server = LocalEndpointServer::new(ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1".to_owned(),
        product_session_id: "0".repeat(64),
        readiness_path: rp.clone(),
        auth_file_name: "lease.auth".to_owned(),
    })
    .unwrap();
    server.start().unwrap();
    let owned_auth = std::fs::read(&ap).unwrap();
    std::fs::remove_file(&rp).unwrap();
    std::fs::write(&rp, b"successor").unwrap();
    server.close();
    assert_eq!(std::fs::read(&rp).unwrap(), b"successor");
    assert_eq!(std::fs::read(&ap).unwrap(), owned_auth);
    let _ = std::fs::remove_dir_all(&dir);

    // 4. Atomic no-replace never overwrites existing readiness or auth.
    let dir = unique_dir("lingtu-ep-norep");
    let rp = dir.join("existing.ready.json");
    let ap = dir.join("existing.auth");
    std::fs::write(&rp, b"existing-r").unwrap();
    let mut s1 = LocalEndpointServer::new(ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1".to_owned(),
        product_session_id: "1".repeat(64),
        readiness_path: rp.clone(),
        auth_file_name: "existing.auth".to_owned(),
    })
    .unwrap();
    assert!(s1.start().is_err());
    assert_eq!(std::fs::read(&rp).unwrap(), b"existing-r");
    assert!(!ap.exists());

    std::fs::remove_file(&rp).unwrap();
    std::fs::write(&ap, b"existing-a").unwrap();
    let mut s2 = LocalEndpointServer::new(ServerConfig {
        role: "sensor_publisher".to_owned(),
        protocol: "ltu1".to_owned(),
        product_session_id: "2".repeat(64),
        readiness_path: rp.clone(),
        auth_file_name: "existing.auth".to_owned(),
    })
    .unwrap();
    assert!(s2.start().is_err());
    assert_eq!(std::fs::read(&ap).unwrap(), b"existing-a");
    assert!(!rp.exists());
    let _ = std::fs::remove_dir_all(&dir);

    // 5. Unsafe identity rejected.
    let dir = unique_dir("lingtu-ep-ident");
    let rp = dir.join("identity.ready.json");
    for bad in [
        ServerConfig {
            role: "bad role".to_owned(),
            protocol: "ltu1".to_owned(),
            product_session_id: "3".repeat(64),
            readiness_path: rp.clone(),
            auth_file_name: "identity.auth".to_owned(),
        },
        ServerConfig {
            role: "sensor_publisher".to_owned(),
            protocol: "bad/protocol".to_owned(),
            product_session_id: "3".repeat(64),
            readiness_path: rp.clone(),
            auth_file_name: "identity.auth".to_owned(),
        },
        ServerConfig {
            role: "sensor_publisher".to_owned(),
            protocol: "ltu1".to_owned(),
            product_session_id: "unsafe/session".to_owned(),
            readiness_path: rp.clone(),
            auth_file_name: "identity.auth".to_owned(),
        },
        ServerConfig {
            role: "sensor_publisher".to_owned(),
            protocol: "ltu1".to_owned(),
            product_session_id: String::new(),
            readiness_path: rp.clone(),
            auth_file_name: "identity.auth".to_owned(),
        },
        ServerConfig {
            role: "sensor_publisher".to_owned(),
            protocol: "ltu1".to_owned(),
            product_session_id: "3".repeat(64),
            readiness_path: rp.clone(),
            auth_file_name: "../auth".to_owned(),
        },
        ServerConfig {
            role: "sensor_publisher".to_owned(),
            protocol: "ltu1".to_owned(),
            product_session_id: "3".repeat(64),
            readiness_path: PathBuf::from("relative.ready.json"),
            auth_file_name: "identity.auth".to_owned(),
        },
    ] {
        assert!(LocalEndpointServer::new(bad).is_err());
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn python_native_runtime_endpoint_compat() {
    let python = ["python3", "python"].into_iter().find(|bin| {
        Command::new(bin)
            .arg("--version")
            .output()
            .map(|o| o.status.success())
            .unwrap_or(false)
    });
    let Some(python_bin) = python else {
        // No Python interpreter available in this environment.
        return;
    };

    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir
        .ancestors()
        .nth(4)
        .expect("workspace root")
        .to_path_buf();
    if !repo_root
        .join("sim")
        .join("scripts")
        .join("mujoco")
        .join("native_runtime_endpoint.py")
        .is_file()
    {
        return;
    }

    let dir = unique_dir("lingtu-ep-py");
    let readiness_path = dir.join("python.ready.json");
    let sid = "7".repeat(63);
    let mut server = LocalEndpointServer::new(ServerConfig {
        role: "driver_bridge".to_owned(),
        protocol: "line-v1".to_owned(),
        product_session_id: sid.clone(),
        readiness_path: readiness_path.clone(),
        auth_file_name: "python.auth".to_owned(),
    })
    .unwrap();
    server.start().unwrap();

    let script = r#"
import sys
from pathlib import Path
repo = Path(sys.argv[1])
ready = Path(sys.argv[2])
sid = sys.argv[3]
sys.path.insert(0, str(repo))
sys.path.insert(0, str(repo / "src"))
from sim.scripts.mujoco.native_runtime_endpoint import _connect_authenticated
conn, _ = _connect_authenticated(
    ready,
    role="driver_bridge",
    protocol="line-v1",
    product_session_id=sid,
    timeout_s=3.0,
)
try:
    conn.sendall(b"PYTHON\n")
    buf = bytearray()
    while not buf.endswith(b"\n"):
        chunk = conn.recv(64)
        assert chunk, "unexpected EOF"
        buf.extend(chunk)
    assert bytes(buf) == b"RUST\n", repr(bytes(buf))
finally:
    conn.close()
"#;

    let ready_arg = readiness_path.clone();
    let sid_arg = sid.clone();
    let repo_arg = repo_root.clone();
    let py_thread = thread::spawn(move || {
        Command::new(python_bin)
            .arg("-c")
            .arg(script)
            .arg(&repo_arg)
            .arg(&ready_arg)
            .arg(&sid_arg)
            .output()
            .expect("spawn python")
    });

    let accept_res = server.accept_authenticated(Duration::from_secs(15));
    let mut stream = match accept_res {
        Ok(s) => s,
        Err(err) => {
            server.close();
            let output = py_thread.join().unwrap();
            panic!(
                "accept_authenticated failed ({err}); python status={:?} stdout={:?} stderr={:?}",
                output.status.code(),
                String::from_utf8_lossy(&output.stdout),
                String::from_utf8_lossy(&output.stderr)
            );
        }
    };
    assert_eq!(stream.read_line(4096, Duration::from_secs(5)).unwrap(), "PYTHON");
    stream.write_all(b"RUST\n", Duration::from_secs(5)).unwrap();
    stream.close();

    let output = py_thread.join().unwrap();
    assert!(
        output.status.success(),
        "python compat failed: stdout={:?} stderr={:?}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    server.close();
    assert!(!readiness_path.exists());
    let _ = std::fs::remove_dir_all(&dir);
}
