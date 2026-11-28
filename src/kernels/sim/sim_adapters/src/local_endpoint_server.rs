#![forbid(unsafe_code)]

//! Authenticated loopback TCP endpoint server matching `local_endpoint_server.cpp`
//! and `sim/scripts/mujoco/native_runtime_endpoint.py`.

use std::fmt;
use std::io::Read;
use std::net::{IpAddr, Ipv4Addr, Shutdown, SocketAddr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use crate::local_endpoint_os::{
    self, FileIdentity, OsEndpointError, MAX_PROTECTED_SECRET_BYTES,
};
use crate::run_plan_process_environment::is_lexically_normal_absolute;

pub const SECRET_BYTES: usize = 32;
pub const MAX_HANDSHAKE_BYTES: usize = 4096;
pub const MAX_BULK_READ_BYTES: usize = 1024 * 1024;
pub const CONNECT_SCHEMA: &str = "lingtu.sim.local_endpoint.connect.v1";
pub const ACK_SCHEMA: &str = "lingtu.sim.local_endpoint.ack.v1";
pub const READINESS_SCHEMA: &str = "lingtu.sim.local_endpoint.v1";

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EndpointError {
    Timeout(String),
    Protocol(String),
}

impl EndpointError {
    pub fn is_timeout(&self) -> bool {
        matches!(self, Self::Timeout(_))
    }
}

impl fmt::Display for EndpointError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout(m) | Self::Protocol(m) => f.write_str(m),
        }
    }
}

impl std::error::Error for EndpointError {}

impl From<OsEndpointError> for EndpointError {
    fn from(value: OsEndpointError) -> Self {
        match value {
            OsEndpointError::Timeout(m) => Self::Timeout(m),
            OsEndpointError::Other(m) => Self::Protocol(m),
        }
    }
}

#[derive(Debug, Clone)]
pub struct ServerConfig {
    pub role: String,
    pub protocol: String,
    pub product_session_id: String,
    pub readiness_path: PathBuf,
    pub auth_file_name: String,
}

#[derive(Debug, Clone, Default)]
struct PublishedFile {
    path: PathBuf,
    identity: FileIdentity,
    bytes: Vec<u8>,
}

fn is_safe_token(value: &str) -> bool {
    let bytes = value.as_bytes();
    if bytes.is_empty()
        || bytes.len() > 128
        || !bytes[0].is_ascii_alphanumeric()
        || !bytes[bytes.len() - 1].is_ascii_alphanumeric()
    {
        return false;
    }
    bytes.iter().all(|&b| {
        b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.' | b':' | b'-')
    })
}

fn is_safe_auth_basename(value: &str) -> bool {
    let bytes = value.as_bytes();
    if bytes.is_empty()
        || bytes.len() > 128
        || !bytes[0].is_ascii_alphanumeric()
        || !bytes[bytes.len() - 1].is_ascii_alphanumeric()
    {
        return false;
    }
    bytes
        .iter()
        .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.' | b'-'))
}

pub fn constant_time_equal(left: &[u8], right: &[u8]) -> bool {
    if left.len() != right.len() {
        return false;
    }
    let mut diff = 0u8;
    for (&a, &b) in left.iter().zip(right.iter()) {
        diff |= a ^ b;
    }
    diff == 0
}

pub fn to_hex(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}

pub fn canonical_request(config: &ServerConfig, nonce: &str) -> String {
    format!(
        "{{\"nonce\":\"{nonce}\",\"product_session_id\":\"{}\",\"protocol\":\"{}\",\"role\":\"{}\",\"schema\":\"{CONNECT_SCHEMA}\"}}",
        config.product_session_id, config.protocol, config.role
    )
}

pub fn canonical_ack(config: &ServerConfig) -> String {
    format!(
        "{{\"ok\":true,\"product_session_id\":\"{}\",\"protocol\":\"{}\",\"role\":\"{}\",\"schema\":\"{ACK_SCHEMA}\"}}",
        config.product_session_id, config.protocol, config.role
    )
}

pub fn canonical_readiness(config: &ServerConfig, port: u16) -> String {
    format!(
        "{{\"auth_file\":\"{}\",\"host\":\"127.0.0.1\",\"port\":{port},\"product_session_id\":\"{}\",\"protocol\":\"{}\",\"ready\":true,\"role\":\"{}\",\"schema\":\"{READINESS_SCHEMA}\"}}",
        config.auth_file_name, config.product_session_id, config.protocol, config.role
    )
}

fn validate_config(config: &ServerConfig) -> Result<(), EndpointError> {
    if !is_safe_token(&config.role) {
        return Err(EndpointError::Protocol(
            "local endpoint role is not a safe identifier".to_owned(),
        ));
    }
    if !is_safe_token(&config.protocol) {
        return Err(EndpointError::Protocol(
            "local endpoint protocol is not a safe identifier".to_owned(),
        ));
    }
    if !is_safe_auth_basename(&config.product_session_id) {
        return Err(EndpointError::Protocol(
            "local endpoint product session id is not a safe identifier".to_owned(),
        ));
    }
    if !is_safe_auth_basename(&config.auth_file_name) {
        return Err(EndpointError::Protocol(
            "local endpoint auth file must be a safe basename".to_owned(),
        ));
    }
    let Some(filename) = config.readiness_path.file_name().and_then(|f| f.to_str()) else {
        return Err(EndpointError::Protocol(
            "local endpoint readiness path must be normalized and absolute".to_owned(),
        ));
    };
    if !is_lexically_normal_absolute(&config.readiness_path) {
        return Err(EndpointError::Protocol(
            "local endpoint readiness path must be normalized and absolute".to_owned(),
        ));
    }
    let Some(parent) = config.readiness_path.parent() else {
        return Err(EndpointError::Protocol(
            "local endpoint readiness parent must exist".to_owned(),
        ));
    };
    let parent_is_dir = std::fs::metadata(parent).map(|m| m.is_dir()).unwrap_or(false);
    if !parent_is_dir {
        return Err(EndpointError::Protocol(
            "local endpoint readiness parent must exist".to_owned(),
        ));
    }
    if filename == config.auth_file_name {
        return Err(EndpointError::Protocol(
            "local endpoint readiness and auth files must differ".to_owned(),
        ));
    }
    Ok(())
}

fn make_deadline(timeout: Duration) -> Result<Instant, EndpointError> {
    if timeout.is_zero() {
        return Err(EndpointError::Protocol(
            "endpoint timeout must be positive".to_owned(),
        ));
    }
    Ok(Instant::now() + timeout)
}

fn receive_exact(
    stream: &mut TcpStream,
    size: usize,
    deadline: Instant,
) -> Result<Vec<u8>, EndpointError> {
    let mut result = vec![0u8; size];
    let mut offset = 0usize;
    while offset < size {
        local_endpoint_os::wait_stream_ready(stream, false, deadline)?;
        match stream.read(&mut result[offset..]) {
            Ok(0) => {
                return Err(EndpointError::Protocol(
                    "local endpoint connection closed".to_owned(),
                ))
            }
            Ok(n) => offset += n,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(_) => {
                return Err(EndpointError::Protocol(
                    "receiving local endpoint bytes failed".to_owned(),
                ))
            }
        }
    }
    Ok(result)
}

fn receive_some(
    stream: &mut TcpStream,
    maximum: usize,
    deadline: Instant,
) -> Result<Option<Vec<u8>>, EndpointError> {
    let mut result = vec![0u8; maximum];
    loop {
        local_endpoint_os::wait_stream_ready(stream, false, deadline)?;
        match stream.read(&mut result) {
            Ok(0) => return Ok(None),
            Ok(n) => {
                result.truncate(n);
                return Ok(Some(result));
            }
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(_) => {
                return Err(EndpointError::Protocol(
                    "receiving local endpoint bytes failed".to_owned(),
                ))
            }
        }
    }
}

fn send_all(stream: &TcpStream, payload: &[u8], deadline: Instant) -> Result<(), EndpointError> {
    let mut offset = 0usize;
    while offset < payload.len() {
        local_endpoint_os::wait_stream_ready(stream, true, deadline)?;
        match local_endpoint_os::send_nonblocking(stream, &payload[offset..]) {
            Ok(0) => {
                return Err(EndpointError::Protocol(
                    "local endpoint connection closed".to_owned(),
                ))
            }
            Ok(n) => offset += n,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(_) => {
                return Err(EndpointError::Protocol(
                    "sending local endpoint bytes failed".to_owned(),
                ))
            }
        }
    }
    Ok(())
}

fn send_frame(stream: &TcpStream, payload: &[u8], deadline: Instant) -> Result<(), EndpointError> {
    if payload.is_empty() || payload.len() > MAX_HANDSHAKE_BYTES {
        return Err(EndpointError::Protocol(
            "local endpoint frame size is invalid".to_owned(),
        ));
    }
    let header = (payload.len() as u32).to_be_bytes();
    send_all(stream, &header, deadline)?;
    send_all(stream, payload, deadline)
}

fn receive_frame(stream: &mut TcpStream, deadline: Instant) -> Result<Vec<u8>, EndpointError> {
    let header = receive_exact(stream, 4, deadline)?;
    let size = u32::from_be_bytes([header[0], header[1], header[2], header[3]]) as usize;
    if size == 0 || size > MAX_HANDSHAKE_BYTES {
        return Err(EndpointError::Protocol(
            "local endpoint frame size is invalid".to_owned(),
        ));
    }
    receive_exact(stream, size, deadline)
}

fn temporary_path(target: &Path) -> Result<PathBuf, EndpointError> {
    let suffix = to_hex(&local_endpoint_os::secure_random(8)?);
    let filename = target
        .file_name()
        .and_then(|s| s.to_str())
        .ok_or_else(|| EndpointError::Protocol("invalid target path".to_owned()))?;
    let parent = target
        .parent()
        .ok_or_else(|| EndpointError::Protocol("invalid target parent".to_owned()))?;
    Ok(parent.join(format!(".{filename}.tmp-{suffix}")))
}

fn publish_no_replace(
    target: &Path,
    bytes: &[u8],
    private_file: bool,
) -> Result<PublishedFile, EndpointError> {
    let temp = temporary_path(target)?;
    local_endpoint_os::write_exclusive_file(&temp, bytes, private_file)?;
    let link_res = std::fs::hard_link(&temp, target);
    if link_res.is_err() {
        let _ = std::fs::remove_file(&temp);
        return Err(EndpointError::Protocol(
            "endpoint file already exists or cannot be published".to_owned(),
        ));
    }
    let limit = if private_file {
        MAX_PROTECTED_SECRET_BYTES
    } else {
        MAX_HANDSHAKE_BYTES
    };
    let read_res = local_endpoint_os::read_trusted_file(target, limit);
    let _ = std::fs::remove_file(&temp);
    let (identity, published_bytes) = read_res?;
    if published_bytes != bytes {
        return Err(EndpointError::Protocol(
            "published endpoint file changed unexpectedly".to_owned(),
        ));
    }
    Ok(PublishedFile {
        path: target.to_path_buf(),
        identity,
        bytes: bytes.to_vec(),
    })
}

fn matches_owned_file(published: &PublishedFile) -> bool {
    if !published.identity.valid || published.path.as_os_str().is_empty() {
        return false;
    }
    let limit = published.bytes.len().max(1);
    let Ok((id1, bytes1)) = local_endpoint_os::read_trusted_file(&published.path, limit) else {
        return false;
    };
    if id1 != published.identity || bytes1 != published.bytes {
        return false;
    }
    let Ok((id2, bytes2)) = local_endpoint_os::read_trusted_file(&published.path, limit) else {
        return false;
    };
    id2 == published.identity && bytes2 == published.bytes
}

fn remove_if_owned(published: &PublishedFile) {
    if !matches_owned_file(published) {
        return;
    }
    let _ = std::fs::remove_file(&published.path);
}

#[derive(Debug)]
pub struct ClientStream {
    stream: Option<TcpStream>,
    line_buffer: Vec<u8>,
}

impl ClientStream {
    fn new(stream: TcpStream) -> Self {
        Self {
            stream: Some(stream),
            line_buffer: Vec::new(),
        }
    }

    pub fn read_exact(&mut self, size: usize, timeout: Duration) -> Result<Vec<u8>, EndpointError> {
        let Some(stream) = self.stream.as_mut() else {
            return Err(EndpointError::Protocol(
                "local endpoint stream is closed".to_owned(),
            ));
        };
        if size == 0 {
            return Ok(Vec::new());
        }
        receive_exact(stream, size, make_deadline(timeout)?)
    }

    pub fn read_some(
        &mut self,
        max_bytes: usize,
        timeout: Duration,
    ) -> Result<Option<Vec<u8>>, EndpointError> {
        let Some(stream) = self.stream.as_mut() else {
            return Err(EndpointError::Protocol(
                "local endpoint stream is closed".to_owned(),
            ));
        };
        if max_bytes == 0 || max_bytes > MAX_BULK_READ_BYTES {
            return Err(EndpointError::Protocol(
                "local endpoint bulk read limit is invalid".to_owned(),
            ));
        }
        receive_some(stream, max_bytes, make_deadline(timeout)?)
    }

    pub fn read_line(
        &mut self,
        max_bytes: usize,
        timeout: Duration,
    ) -> Result<String, EndpointError> {
        if self.stream.is_none() {
            return Err(EndpointError::Protocol(
                "local endpoint stream is closed".to_owned(),
            ));
        }
        if max_bytes == 0 || max_bytes > MAX_HANDSHAKE_BYTES {
            return Err(EndpointError::Protocol(
                "local endpoint line limit is invalid".to_owned(),
            ));
        }
        let deadline = make_deadline(timeout)?;
        loop {
            if let Some(newline) = self.line_buffer.iter().position(|&b| b == b'\n') {
                if newline > max_bytes {
                    return Err(EndpointError::Protocol(
                        "local endpoint line exceeds its limit".to_owned(),
                    ));
                }
                if self.line_buffer[..newline].iter().any(|&b| b > 0x7f) {
                    return Err(EndpointError::Protocol(
                        "local endpoint line must be ASCII".to_owned(),
                    ));
                }
                let line = String::from_utf8(self.line_buffer[..newline].to_vec()).map_err(
                    |_| EndpointError::Protocol("local endpoint line must be ASCII".to_owned()),
                )?;
                self.line_buffer.drain(..=newline);
                return Ok(line);
            }
            if self.line_buffer.len() > max_bytes {
                return Err(EndpointError::Protocol(
                    "local endpoint line exceeds its limit".to_owned(),
                ));
            }
            let capacity = (max_bytes + 1 - self.line_buffer.len()).min(1024);
            let stream = self.stream.as_mut().unwrap();
            let Some(chunk) = receive_some(stream, capacity, deadline)? else {
                return Err(EndpointError::Protocol(
                    "local endpoint connection closed".to_owned(),
                ));
            };
            self.line_buffer.extend_from_slice(&chunk);
        }
    }

    pub fn write_all(&mut self, payload: &[u8], timeout: Duration) -> Result<(), EndpointError> {
        let Some(stream) = self.stream.as_ref() else {
            return Err(EndpointError::Protocol(
                "local endpoint stream is closed".to_owned(),
            ));
        };
        let deadline = make_deadline(timeout)?;
        if !payload.is_empty() {
            send_all(stream, payload, deadline)?;
        }
        Ok(())
    }

    pub fn close(&mut self) {
        if let Some(stream) = self.stream.take() {
            let _ = stream.shutdown(Shutdown::Both);
        }
        self.line_buffer.clear();
    }
}

impl Drop for ClientStream {
    fn drop(&mut self) {
        self.close();
    }
}

pub struct LocalEndpointServer {
    config: ServerConfig,
    readiness_path: PathBuf,
    auth_path: PathBuf,
    listener: Option<TcpListener>,
    bound_port: u16,
    started: bool,
    accepted: bool,
    secret: Vec<u8>,
    expected_request: Vec<u8>,
    ack: Vec<u8>,
    auth_file: PublishedFile,
    readiness_file: PublishedFile,
}

impl LocalEndpointServer {
    pub fn new(config: ServerConfig) -> Result<Self, EndpointError> {
        validate_config(&config)?;
        let readiness_path = config.readiness_path.clone();
        let auth_path = readiness_path
            .parent()
            .expect("validated parent")
            .join(&config.auth_file_name);
        Ok(Self {
            config,
            readiness_path,
            auth_path,
            listener: None,
            bound_port: 0,
            started: false,
            accepted: false,
            secret: Vec::new(),
            expected_request: Vec::new(),
            ack: Vec::new(),
            auth_file: PublishedFile::default(),
            readiness_file: PublishedFile::default(),
        })
    }

    pub fn start(&mut self) -> Result<(), EndpointError> {
        if self.started {
            return Err(EndpointError::Protocol(
                "local endpoint server is already started".to_owned(),
            ));
        }
        let result = self.start_inner();
        if result.is_err() {
            self.close();
        }
        result
    }

    fn start_inner(&mut self) -> Result<(), EndpointError> {
        self.secret = local_endpoint_os::secure_random(SECRET_BYTES)?;
        let protected_secret = local_endpoint_os::protect_secret(&self.secret)?;

        let listener = TcpListener::bind(SocketAddr::from((Ipv4Addr::LOCALHOST, 0))).map_err(
            |_| EndpointError::Protocol("binding local endpoint listener failed".to_owned()),
        )?;
        listener.set_nonblocking(true).map_err(|_| {
            EndpointError::Protocol("setting socket nonblocking mode failed".to_owned())
        })?;
        let local_addr = listener.local_addr().map_err(|_| {
            EndpointError::Protocol("reading local endpoint listener address failed".to_owned())
        })?;
        if local_addr.ip() != IpAddr::V4(Ipv4Addr::LOCALHOST) || local_addr.port() == 0 {
            return Err(EndpointError::Protocol(
                "local endpoint listener port is invalid".to_owned(),
            ));
        }
        self.bound_port = local_addr.port();
        self.listener = Some(listener);

        let nonce = to_hex(&self.secret);
        self.expected_request = canonical_request(&self.config, &nonce).into_bytes();
        self.ack = canonical_ack(&self.config).into_bytes();

        self.auth_file = publish_no_replace(&self.auth_path, &protected_secret, true)?;
        let readiness_bytes = canonical_readiness(&self.config, self.bound_port).into_bytes();
        self.readiness_file = publish_no_replace(&self.readiness_path, &readiness_bytes, false)?;
        self.started = true;
        Ok(())
    }

    pub fn accept_authenticated(&mut self, timeout: Duration) -> Result<ClientStream, EndpointError> {
        self.accept_authenticated_with_timeouts(timeout, timeout)
    }

    pub fn accept_authenticated_with_timeouts(
        &mut self,
        accept_timeout: Duration,
        handshake_timeout: Duration,
    ) -> Result<ClientStream, EndpointError> {
        if !self.started {
            return Err(EndpointError::Protocol(
                "local endpoint server is not started".to_owned(),
            ));
        }
        if self.accepted {
            return Err(EndpointError::Protocol(
                "local endpoint server accepts only one client".to_owned(),
            ));
        }
        let accept_deadline = make_deadline(accept_timeout)?;
        let _ = make_deadline(handshake_timeout)?;

        loop {
            let mut client: Option<TcpStream> = None;
            while client.is_none() {
                let listener = self.listener.as_ref().ok_or_else(|| {
                    EndpointError::Protocol("local endpoint listener is closed".to_owned())
                })?;
                local_endpoint_os::wait_listener_readable(listener, accept_deadline)?;
                match listener.accept() {
                    Ok((stream, peer)) => {
                        if peer.ip() != IpAddr::V4(Ipv4Addr::LOCALHOST) {
                            drop(stream);
                            return Err(EndpointError::Protocol(
                                "local endpoint client must use loopback".to_owned(),
                            ));
                        }
                        client = Some(stream);
                    }
                    Err(e)
                        if matches!(
                            e.kind(),
                            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::Interrupted
                        ) =>
                    {
                        continue;
                    }
                    Err(_) => {
                        return Err(EndpointError::Protocol(
                            "accepting local endpoint client failed".to_owned(),
                        ))
                    }
                }
            }

            let mut stream = client.unwrap();
            stream.set_nonblocking(true).map_err(|_| {
                EndpointError::Protocol("setting socket nonblocking mode failed".to_owned())
            })?;
            stream.set_nodelay(true).map_err(|_| {
                EndpointError::Protocol("setting TCP_NODELAY failed".to_owned())
            })?;

            let handshake_deadline = make_deadline(handshake_timeout)?;
            let request = match receive_frame(&mut stream, handshake_deadline) {
                Ok(req) => req,
                Err(err @ EndpointError::Timeout(_)) => {
                    drop(stream);
                    return Err(err);
                }
                Err(EndpointError::Protocol(_)) => {
                    drop(stream);
                    continue;
                }
            };
            if !constant_time_equal(&request, &self.expected_request) {
                drop(stream);
                continue;
            }
            send_frame(&stream, &self.ack, handshake_deadline)?;
            self.accepted = true;
            self.listener = None;
            return Ok(ClientStream::new(stream));
        }
    }

    pub fn port(&self) -> Result<u16, EndpointError> {
        if !self.started || self.bound_port == 0 {
            return Err(EndpointError::Protocol(
                "local endpoint server is not started".to_owned(),
            ));
        }
        Ok(self.bound_port)
    }

    pub fn readiness_path(&self) -> &Path {
        &self.readiness_path
    }

    pub fn auth_path(&self) -> &Path {
        &self.auth_path
    }

    pub fn close(&mut self) {
        self.listener = None;
        if self.readiness_file.identity.valid {
            // Keep readiness lease intact while removing private auth file, then unlink lease.
            if matches_owned_file(&self.readiness_file) {
                remove_if_owned(&self.auth_file);
                remove_if_owned(&self.readiness_file);
            }
        } else {
            remove_if_owned(&self.auth_file);
        }
        self.readiness_file = PublishedFile::default();
        self.auth_file = PublishedFile::default();
        for b in &mut self.secret {
            *b = 0;
        }
        self.secret.clear();
        self.expected_request.clear();
        self.ack.clear();
        self.bound_port = 0;
        self.started = false;
        self.accepted = false;
    }
}

impl Drop for LocalEndpointServer {
    fn drop(&mut self) {
        self.close();
    }
}
