use serde_json::{json, Value};
use std::{
    io::{BufRead, BufReader, Read, Write},
    net::TcpListener,
    process::Command,
    thread,
};

fn exchange(args: &[&str], status: &str, response: Value) -> (std::process::Output, String, Value) {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let url = format!("http://{}", listener.local_addr().unwrap());
    let status = status.to_owned();
    listener.set_nonblocking(true).unwrap();
    let server = thread::spawn(move || {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        let mut socket = loop {
            match listener.accept() {
                Ok((s, _)) => break s,
                Err(e)
                    if e.kind() == std::io::ErrorKind::WouldBlock
                        && std::time::Instant::now() < deadline =>
                {
                    thread::sleep(std::time::Duration::from_millis(1))
                }
                Err(e) => panic!("{e}"),
            }
        };
        socket.set_nonblocking(false).unwrap();
        socket
            .set_read_timeout(Some(std::time::Duration::from_secs(3)))
            .unwrap();
        let mut reader = BufReader::new(&socket);
        let mut headers = String::new();
        loop {
            let len = reader.read_line(&mut headers).unwrap();
            assert!(len > 0);
            if headers.ends_with("\r\n\r\n") {
                break;
            }
        }
        let lower = headers.to_lowercase();
        let size = lower
            .lines()
            .find_map(|s| s.strip_prefix("content-length: "))
            .map(|v| v.parse().unwrap())
            .unwrap_or(0);
        let mut buf = vec![0; size];
        reader.read_exact(&mut buf).unwrap();
        let body = if size == 0 {
            Value::Null
        } else {
            serde_json::from_slice(&buf).unwrap()
        };
        let data = response.to_string();
        write!(
            socket,
            "HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{data}",
            data.len()
        )
        .unwrap();
        (headers, body)
    });
    let out = Command::new(env!("CARGO_BIN_EXE_lingtu"))
        .args(args)
        .args(["--gateway", &url])
        .env("LINGTU_API_KEY", "field-key")
        .env_remove("LINGTU_REPO")
        .output()
        .unwrap();
    let (headers, body) = server.join().unwrap();
    (out, headers, body)
}
#[test]
fn online_mode() {
    let (out, head, body) = exchange(
        &[
            "mode",
            "nav",
            "--map",
            "floor",
            "--no-avoid",
            "--initial-pose",
            "1",
            "2",
            "-0.5",
            "--json",
        ],
        "200 OK",
        json!({"mode":"nav"}),
    );
    assert!(out.status.success());
    assert!(head.starts_with("POST /api/v1/mode/switch "));
    assert!(head.to_lowercase().contains("x-api-key: field-key"));
    assert_eq!(
        body,
        json!({"mode":"nav","map_name":"floor","reason":"cli_mode_switch","teleop_avoid":false,"initial_pose":{"x":1.0,"y":2.0,"yaw":-0.5}})
    );
}
#[test]
fn live_status() {
    let (out, head, _) = exchange(
        &["status"],
        "200 OK",
        json!({"mode":"map","active_map":"lab","teleop_avoid":true}),
    );
    assert!(out.status.success());
    assert!(head.starts_with("GET /api/v1/mode "));
    assert_eq!(
        String::from_utf8(out.stdout).unwrap().trim(),
        "active: mode=map map=lab avoid=on"
    );
}
#[test]
fn gateway_refusal() {
    let (out, _, _) = exchange(
        &["mode", "explore"],
        "409 Conflict",
        json!({"message":"recording active"}),
    );
    assert!(!out.status.success());
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["ok"], false);
    assert!(v["error"].as_str().unwrap().contains("recording active"));
}
