use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use rustls_pki_types::ServerName;

#[derive(Clone, Debug)]
struct ParsedUrl {
    tls: bool,
    host: String,
    port: u16,
    path_and_query: String,
}

fn parse_url(url: &str) -> Result<ParsedUrl, String> {
    let trimmed = url.trim();
    let (tls, rest) = if let Some(r) = trimmed.strip_prefix("https://") {
        (true, r)
    } else if let Some(r) = trimmed.strip_prefix("http://") {
        (false, r)
    } else {
        return Err(format!("unsupported URL scheme: {url}"));
    };
    let (authority, path) = match rest.find('/') {
        Some(idx) => (&rest[..idx], &rest[idx..]),
        None => (rest, "/"),
    };
    if authority.is_empty() {
        return Err(format!("missing host in URL: {url}"));
    }
    let default_port = if tls { 443 } else { 80 };
    let (host, port) = if let Some(bracketed) = authority.strip_prefix('[') {
        let close = bracketed
            .find(']')
            .ok_or_else(|| format!("invalid IPv6 authority: {authority}"))?;
        let host = &bracketed[..close];
        let after = &bracketed[close + 1..];
        let port = if let Some(p_str) = after.strip_prefix(':') {
            p_str
                .parse::<u16>()
                .map_err(|_| format!("invalid port in URL: {url}"))?
        } else {
            default_port
        };
        (host.to_owned(), port)
    } else if let Some((h, p_str)) = authority.rsplit_once(':') {
        let port = p_str
            .parse::<u16>()
            .map_err(|_| format!("invalid port in URL: {url}"))?;
        (h.to_owned(), port)
    } else {
        (authority.to_owned(), default_port)
    };
    Ok(ParsedUrl {
        tls,
        host,
        port,
        path_and_query: path.to_owned(),
    })
}

fn tls_client_config() -> Result<&'static Arc<rustls::ClientConfig>, String> {
    static CONFIG: OnceLock<Result<Arc<rustls::ClientConfig>, String>> = OnceLock::new();
    let res = CONFIG.get_or_init(|| {
        let mut roots = rustls::RootCertStore::empty();
        roots.extend(webpki_roots::TLS_SERVER_ROOTS.iter().cloned());
        let provider = Arc::new(rustls::crypto::ring::default_provider());
        let cfg = rustls::ClientConfig::builder_with_provider(provider)
            .with_safe_default_protocol_versions()
            .map_err(|e| format!("tls protocol config failed: {e}"))?
            .with_root_certificates(roots)
            .with_no_client_auth();
        Ok(Arc::new(cfg))
    });
    res.as_ref().map_err(|e| e.clone())
}

enum HttpStream {
    Plain(TcpStream),
    Tls(Box<rustls::StreamOwned<rustls::ClientConnection, TcpStream>>),
}

impl Read for HttpStream {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        match self {
            Self::Plain(s) => s.read(buf),
            Self::Tls(s) => s.read(buf),
        }
    }
}

impl Write for HttpStream {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        match self {
            Self::Plain(s) => s.write(buf),
            Self::Tls(s) => s.write(buf),
        }
    }

    fn flush(&mut self) -> std::io::Result<()> {
        match self {
            Self::Plain(s) => s.flush(),
            Self::Tls(s) => s.flush(),
        }
    }
}

fn decode_chunked(mut data: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    loop {
        let Some(pos) = data.windows(2).position(|w| w == b"\r\n") else {
            return Err("incomplete chunked size line".to_owned());
        };
        let line = std::str::from_utf8(&data[..pos])
            .map_err(|_| "invalid UTF-8 in chunk size".to_owned())?;
        let hex_str = line.split(';').next().unwrap_or("").trim();
        let size = usize::from_str_radix(hex_str, 16)
            .map_err(|_| format!("invalid chunk size: {hex_str}"))?;
        data = &data[pos + 2..];
        if size == 0 {
            return Ok(out);
        }
        if data.len() < size + 2 {
            return Err("truncated chunked body".to_owned());
        }
        out.extend_from_slice(&data[..size]);
        if &data[size..size + 2] != b"\r\n" {
            return Err("missing CRLF after chunk payload".to_owned());
        }
        data = &data[size + 2..];
    }
}

fn single_request(
    method: &str,
    parsed: &ParsedUrl,
    headers: &[(&str, &str)],
    body: Option<&[u8]>,
    timeout: Duration,
) -> Result<(u16, Vec<u8>), (bool, String)> {
    let addr_str = format!("{}:{}", parsed.host, parsed.port);
    let mut addrs = addr_str
        .to_socket_addrs()
        .map_err(|e| (true, format!("DNS resolution failed for {addr_str}: {e}")))?;
    let sock_addr = addrs
        .next()
        .ok_or_else(|| (true, format!("no resolved address for {addr_str}")))?;
    let tcp = TcpStream::connect_timeout(&sock_addr, timeout)
        .map_err(|e| (true, format!("TCP connect {addr_str} failed: {e}")))?;
    let _ = tcp.set_read_timeout(Some(timeout));
    let _ = tcp.set_write_timeout(Some(timeout));

    let mut stream = if parsed.tls {
        let cfg = tls_client_config().map_err(|e| (false, e))?;
        let server_name = ServerName::try_from(parsed.host.clone())
            .map_err(|e| (false, format!("invalid TLS host {:?}: {e}", parsed.host)))?;
        let conn = rustls::ClientConnection::new(Arc::clone(cfg), server_name)
            .map_err(|e| (false, format!("TLS handshake init failed: {e}")))?;
        HttpStream::Tls(Box::new(rustls::StreamOwned::new(conn, tcp)))
    } else {
        HttpStream::Plain(tcp)
    };

    let host_header = if (parsed.tls && parsed.port == 443) || (!parsed.tls && parsed.port == 80) {
        parsed.host.clone()
    } else if parsed.host.contains(':') {
        format!("[{}]:{}", parsed.host, parsed.port)
    } else {
        format!("{}:{}", parsed.host, parsed.port)
    };

    let mut req = format!(
        "{method} {} HTTP/1.1\r\nHost: {host_header}\r\nConnection: close\r\nAccept-Encoding: identity\r\n",
        parsed.path_and_query
    );
    for (k, v) in headers {
        req.push_str(&format!("{k}: {v}\r\n"));
    }
    if let Some(payload) = body {
        req.push_str(&format!("Content-Length: {}\r\n", payload.len()));
    }
    req.push_str("\r\n");

    stream
        .write_all(req.as_bytes())
        .map_err(|e| (true, format!("HTTP write failed: {e}")))?;
    if let Some(payload) = body {
        stream
            .write_all(payload)
            .map_err(|e| (true, format!("HTTP body write failed: {e}")))?;
    }
    let _ = stream.flush();

    let mut raw = Vec::new();
    stream
        .read_to_end(&mut raw)
        .map_err(|e| (true, format!("HTTP read failed: {e}")))?;

    let sep = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| (true, "malformed HTTP response headers".to_owned()))?;
    let head_str = std::str::from_utf8(&raw[..sep])
        .map_err(|_| (false, "non-UTF-8 HTTP headers".to_owned()))?;
    let mut lines = head_str.split("\r\n");
    let status_line = lines
        .next()
        .ok_or_else(|| (false, "missing HTTP status line".to_owned()))?;
    let status: u16 = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .ok_or_else(|| (false, format!("invalid HTTP status line: {status_line}")))?;

    let mut is_chunked = false;
    let mut content_length: Option<usize> = None;
    for line in lines {
        if let Some((name, val)) = line.split_once(':') {
            let lower = name.trim().to_ascii_lowercase();
            if lower == "transfer-encoding" && val.to_ascii_lowercase().contains("chunked") {
                is_chunked = true;
            } else if lower == "content-length" {
                content_length = val.trim().parse().ok();
            }
        }
    }

    let body_slice = &raw[sep + 4..];
    let body_bytes = if is_chunked {
        decode_chunked(body_slice).map_err(|e| (true, e))?
    } else if let Some(len) = content_length {
        if body_slice.len() < len {
            return Err((true, "truncated HTTP body".to_owned()));
        }
        body_slice[..len].to_vec()
    } else {
        body_slice.to_vec()
    };

    Ok((status, body_bytes))
}

pub fn http_json_request(
    method: &str,
    url: &str,
    headers: &[(&str, &str)],
    body: Option<&[u8]>,
    timeout: Duration,
    max_retries: usize,
    retry_backoff: Duration,
) -> Result<serde_json::Value, String> {
    let parsed = parse_url(url)?;
    let attempts = max_retries.saturating_add(1);
    for attempt in 0..attempts {
        match single_request(method, &parsed, headers, body, timeout) {
            Ok((status, raw_body)) if (200..300).contains(&status) => {
                return serde_json::from_slice(&raw_body)
                    .map_err(|e| format!("invalid JSON response from {url}: {e}"));
            }
            Ok((status, raw_body)) => {
                let transient = matches!(status, 429 | 502 | 503);
                if transient && attempt + 1 < attempts {
                    let wait = retry_backoff.saturating_mul(1u32 << attempt.min(5));
                    std::thread::sleep(wait);
                    continue;
                }
                let snippet = String::from_utf8_lossy(&raw_body);
                return Err(format!(
                    "HTTP {status} from {url}: {}",
                    &snippet[..snippet.len().min(320)]
                ));
            }
            Err((transient, msg)) => {
                if transient && attempt + 1 < attempts {
                    let wait = retry_backoff.saturating_mul(1u32 << attempt.min(5));
                    std::thread::sleep(wait);
                    continue;
                }
                return Err(msg);
            }
        }
    }
    Err(format!("HTTP request failed after {attempts} attempts: {url}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;
    use std::thread;

    #[test]
    fn http_json_request_retries_429_and_parses_chunked() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let handle = thread::spawn(move || {
            for attempt in 0..2 {
                let (mut sock, _) = listener.accept().unwrap();
                let mut buf = [0u8; 2048];
                let _ = sock.read(&mut buf);
                if attempt == 0 {
                    let resp = "HTTP/1.1 429 Too Many Requests\r\nContent-Length: 2\r\nConnection: close\r\n\r\n{}";
                    sock.write_all(resp.as_bytes()).unwrap();
                } else {
                    let body = br#"{"ok":true,"n":7}"#;
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\nConnection: close\r\n\r\n{:x}\r\n{}\r\n0\r\n\r\n",
                        body.len(),
                        std::str::from_utf8(body).unwrap()
                    );
                    sock.write_all(resp.as_bytes()).unwrap();
                }
            }
        });

        let url = format!("http://127.0.0.1:{port}/health");
        let val = http_json_request(
            "GET",
            &url,
            &[],
            None,
            Duration::from_secs(2),
            1,
            Duration::from_millis(5),
        )
        .unwrap();
        assert_eq!(val["ok"], true);
        assert_eq!(val["n"], 7);
        handle.join().unwrap();
    }
}
