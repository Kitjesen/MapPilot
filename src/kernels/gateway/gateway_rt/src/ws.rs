//! Zero-dependency RFC 6455 WebSocket upgrade and cancel-safe frame codec over `hyper::upgrade::on`.

use std::future::Future;

use axum::body::Body;
use axum::extract::Request;
use axum::response::Response;
use base64::engine::general_purpose::STANDARD as BASE64_STD;
use base64::Engine as _;
use bytes::{Buf, BytesMut};
use http::{header, HeaderMap, HeaderValue, StatusCode};
use hyper::upgrade::Upgraded;
use hyper_util::rt::TokioIo;
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt, ReadHalf, WriteHalf};

use crate::http_util::error_response;

const WS_GUID: &str = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
const MAX_CONTROL_LEN: usize = 125;
const MAX_FRAME_LEN: usize = 16 * 1024 * 1024;
const READ_CHUNK_RESERVE: usize = 4096;

pub const OP_CONT: u8 = 0x0;
pub const OP_TEXT: u8 = 0x1;
pub const OP_BINARY: u8 = 0x2;
pub const OP_CLOSE: u8 = 0x8;
pub const OP_PING: u8 = 0x9;
pub const OP_PONG: u8 = 0xA;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WsMessage {
    Text(String),
    Binary(Vec<u8>),
    Ping(Vec<u8>),
    Pong(Vec<u8>),
    Close(Option<(u16, String)>),
}

#[derive(Debug, thiserror::Error)]
pub enum WsError {
    #[error("websocket I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("websocket protocol error: {0}")]
    Protocol(&'static str),
    #[error("websocket payload exceeds limit")]
    PayloadTooLarge,
    #[error("invalid UTF-8 in text frame")]
    InvalidUtf8,
}

/// Pure-Rust RFC 3174 SHA-1 used exclusively for RFC 6455 Sec-WebSocket-Accept derivation.
pub fn sha1_digest(data: &[u8]) -> [u8; 20] {
    let mut h0: u32 = 0x6745_2301;
    let mut h1: u32 = 0xEFCD_AB89;
    let mut h2: u32 = 0x98BA_DCFE;
    let mut h3: u32 = 0x1032_5476;
    let mut h4: u32 = 0xC3D2_E1F0;

    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut msg = Vec::with_capacity(((data.len() + 9 + 63) / 64) * 64);
    msg.extend_from_slice(data);
    msg.push(0x80);
    while (msg.len() % 64) != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());

    let mut w = [0u32; 80];
    for chunk in msg.chunks_exact(64) {
        for (i, word) in chunk.chunks_exact(4).enumerate() {
            w[i] = u32::from_be_bytes([word[0], word[1], word[2], word[3]]);
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }

        let (mut a, mut b, mut c, mut d, mut e) = (h0, h1, h2, h3, h4);
        for (i, &wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | ((!b) & d), 0x5A82_7999u32),
                20..=39 => (b ^ c ^ d, 0x6ED9_EBA1u32),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1B_BCDC),
                _ => (b ^ c ^ d, 0xCA62_C1D6u32),
            };
            let temp = a
                .rotate_left(5)
                .wrapping_add(f)
                .wrapping_add(e)
                .wrapping_add(k)
                .wrapping_add(wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = temp;
        }

        h0 = h0.wrapping_add(a);
        h1 = h1.wrapping_add(b);
        h2 = h2.wrapping_add(c);
        h3 = h3.wrapping_add(d);
        h4 = h4.wrapping_add(e);
    }

    let mut out = [0u8; 20];
    out[0..4].copy_from_slice(&h0.to_be_bytes());
    out[4..8].copy_from_slice(&h1.to_be_bytes());
    out[8..12].copy_from_slice(&h2.to_be_bytes());
    out[12..16].copy_from_slice(&h3.to_be_bytes());
    out[16..20].copy_from_slice(&h4.to_be_bytes());
    out
}

/// Computes `Sec-WebSocket-Accept` from `Sec-WebSocket-Key` per RFC 6455 section 1.3.
pub fn derive_accept_key(sec_key: &str) -> String {
    let mut input = Vec::with_capacity(sec_key.len() + WS_GUID.len());
    input.extend_from_slice(sec_key.trim().as_bytes());
    input.extend_from_slice(WS_GUID.as_bytes());
    BASE64_STD.encode(sha1_digest(&input))
}

fn header_contains_token(headers: &HeaderMap, name: header::HeaderName, token: &str) -> bool {
    headers.get_all(name).iter().any(|v| {
        v.to_str()
            .map(|s| {
                s.split(',')
                    .any(|part| part.trim().eq_ignore_ascii_case(token))
            })
            .unwrap_or(false)
    })
}

pub fn validate_upgrade_headers(headers: &HeaderMap) -> Result<String, &'static str> {
    if !header_contains_token(headers, header::CONNECTION, "upgrade") {
        return Err("missing Connection: Upgrade header");
    }
    if !header_contains_token(headers, header::UPGRADE, "websocket") {
        return Err("missing Upgrade: websocket header");
    }
    let version = headers
        .get("sec-websocket-version")
        .and_then(|v| v.to_str().ok())
        .map(str::trim)
        .unwrap_or("");
    if version != "13" {
        return Err("Sec-WebSocket-Version must be 13");
    }
    let key = headers
        .get("sec-websocket-key")
        .and_then(|v| v.to_str().ok())
        .map(str::trim)
        .unwrap_or("");
    if key.is_empty() {
        return Err("missing Sec-WebSocket-Key header");
    }
    Ok(derive_accept_key(key))
}

/// Upgrades an incoming HTTP/1.1 request to RFC 6455 WebSocket and spawns `handler`.
pub fn upgrade_websocket<F, Fut>(mut req: Request, handler: F) -> Response
where
    F: FnOnce(WsStream<TokioIo<Upgraded>>) -> Fut + Send + 'static,
    Fut: Future<Output = ()> + Send + 'static,
{
    let accept_key = match validate_upgrade_headers(req.headers()) {
        Ok(k) => k,
        Err(reason) => return error_response(StatusCode::BAD_REQUEST, "ws_upgrade_failed", reason),
    };

    let on_upgrade = hyper::upgrade::on(&mut req);
    tokio::spawn(async move {
        match on_upgrade.await {
            Ok(upgraded) => {
                let ws = WsStream::new(TokioIo::new(upgraded));
                handler(ws).await;
            }
            Err(err) => {
                tracing::debug!(error = %err, "websocket upgrade failed");
            }
        }
    });

    let mut resp = Response::new(Body::empty());
    *resp.status_mut() = StatusCode::SWITCHING_PROTOCOLS;
    resp.headers_mut()
        .insert(header::UPGRADE, HeaderValue::from_static("websocket"));
    resp.headers_mut()
        .insert(header::CONNECTION, HeaderValue::from_static("Upgrade"));
    if let Ok(val) = HeaderValue::from_str(&accept_key) {
        resp.headers_mut().insert("sec-websocket-accept", val);
    }
    resp
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct RawFrame {
    fin: bool,
    opcode: u8,
    payload: Vec<u8>,
}

/// Encodes a single RFC 6455 frame.
pub fn encode_frame(opcode: u8, payload: &[u8], fin: bool, mask: Option<[u8; 4]>) -> Vec<u8> {
    let len = payload.len();
    let mut out = Vec::with_capacity(len + 14);
    let b0 = (if fin { 0x80 } else { 0x00 }) | (opcode & 0x0F);
    out.push(b0);

    let mask_bit = if mask.is_some() { 0x80u8 } else { 0x00u8 };
    if len < 126 {
        out.push(mask_bit | (len as u8));
    } else if len <= u16::MAX as usize {
        out.push(mask_bit | 126);
        out.extend_from_slice(&(len as u16).to_be_bytes());
    } else {
        out.push(mask_bit | 127);
        out.extend_from_slice(&(len as u64).to_be_bytes());
    }

    if let Some(m) = mask {
        out.extend_from_slice(&m);
        for (idx, &byte) in payload.iter().enumerate() {
            out.push(byte ^ m[idx & 3]);
        }
    } else {
        out.extend_from_slice(payload);
    }
    out
}

/// Parses one complete RFC 6455 frame from `buf` without consuming bytes until complete.
fn try_parse_raw_frame(buf: &mut BytesMut, require_mask: bool) -> Result<Option<RawFrame>, WsError> {
    if buf.len() < 2 {
        return Ok(None);
    }
    let b0 = buf[0];
    let b1 = buf[1];
    let fin = (b0 & 0x80) != 0;
    let rsv = b0 & 0x70;
    if rsv != 0 {
        return Err(WsError::Protocol("non-zero RSV bits are unsupported"));
    }
    let opcode = b0 & 0x0F;
    let masked = (b1 & 0x80) != 0;
    if require_mask && !masked {
        return Err(WsError::Protocol("client frames must be masked"));
    }

    let len7 = b1 & 0x7F;
    let (mut cursor, payload_len) = match len7 {
        0..=125 => (2usize, len7 as usize),
        126 => {
            if buf.len() < 4 {
                return Ok(None);
            }
            (4usize, u16::from_be_bytes([buf[2], buf[3]]) as usize)
        }
        127 => {
            if buf.len() < 10 {
                return Ok(None);
            }
            let full = u64::from_be_bytes([
                buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8], buf[9],
            ]);
            if (full & (1u64 << 63)) != 0 {
                return Err(WsError::Protocol("64-bit frame length MSB must be zero"));
            }
            let n = usize::try_from(full).map_err(|_| WsError::PayloadTooLarge)?;
            (10usize, n)
        }
        _ => unreachable!(),
    };

    let is_control = (opcode & 0x08) != 0;
    if is_control {
        if !fin {
            return Err(WsError::Protocol("fragmented control frame"));
        }
        if payload_len > MAX_CONTROL_LEN {
            return Err(WsError::Protocol("control frame exceeds 125 bytes"));
        }
    } else if payload_len > MAX_FRAME_LEN {
        return Err(WsError::PayloadTooLarge);
    }

    let mask_bytes = if masked { 4usize } else { 0usize };
    let total_needed = cursor
        .checked_add(mask_bytes)
        .and_then(|v| v.checked_add(payload_len))
        .ok_or(WsError::PayloadTooLarge)?;
    if buf.len() < total_needed {
        return Ok(None);
    }

    let mask = if masked {
        let m = [
            buf[cursor],
            buf[cursor + 1],
            buf[cursor + 2],
            buf[cursor + 3],
        ];
        cursor += 4;
        Some(m)
    } else {
        None
    };

    let mut payload = buf[cursor..cursor + payload_len].to_vec();
    buf.advance(total_needed);
    if let Some(m) = mask {
        for (i, byte) in payload.iter_mut().enumerate() {
            *byte ^= m[i & 3];
        }
    }

    Ok(Some(RawFrame {
        fin,
        opcode,
        payload,
    }))
}

fn parse_close_payload(payload: &[u8]) -> Option<(u16, String)> {
    if payload.len() < 2 {
        return None;
    }
    let code = u16::from_be_bytes([payload[0], payload[1]]);
    let reason = String::from_utf8_lossy(&payload[2..]).into_owned();
    Some((code, reason))
}

/// Cancel-safe RFC 6455 reader supporting fragmentation and interleaved control frames.
///
/// Safe to poll inside `tokio::select!`: incoming bytes accumulate in `read_buf` and are
/// only consumed once a complete frame has arrived.
pub struct WsReader<R> {
    inner: R,
    require_mask: bool,
    read_buf: BytesMut,
    frag_opcode: Option<u8>,
    frag_buf: Vec<u8>,
}

impl<R: AsyncRead + Unpin> WsReader<R> {
    pub fn new(inner: R, require_mask: bool) -> Self {
        Self {
            inner,
            require_mask,
            read_buf: BytesMut::with_capacity(READ_CHUNK_RESERVE),
            frag_opcode: None,
            frag_buf: Vec::new(),
        }
    }

    pub async fn read_message(&mut self) -> Result<Option<WsMessage>, WsError> {
        loop {
            while let Some(frame) = try_parse_raw_frame(&mut self.read_buf, self.require_mask)? {
                match frame.opcode {
                    OP_PING => return Ok(Some(WsMessage::Ping(frame.payload))),
                    OP_PONG => return Ok(Some(WsMessage::Pong(frame.payload))),
                    OP_CLOSE => {
                        return Ok(Some(WsMessage::Close(parse_close_payload(&frame.payload))))
                    }
                    OP_TEXT | OP_BINARY => {
                        if self.frag_opcode.is_some() {
                            return Err(WsError::Protocol(
                                "new data frame started before continuation finished",
                            ));
                        }
                        if frame.fin {
                            return Self::finalize_data(frame.opcode, frame.payload).map(Some);
                        }
                        self.frag_opcode = Some(frame.opcode);
                        self.frag_buf = frame.payload;
                    }
                    OP_CONT => {
                        let Some(opcode) = self.frag_opcode else {
                            return Err(WsError::Protocol("unexpected continuation frame"));
                        };
                        if self.frag_buf.len().saturating_add(frame.payload.len()) > MAX_FRAME_LEN {
                            self.frag_opcode = None;
                            self.frag_buf.clear();
                            return Err(WsError::PayloadTooLarge);
                        }
                        self.frag_buf.extend_from_slice(&frame.payload);
                        if frame.fin {
                            self.frag_opcode = None;
                            let data = std::mem::take(&mut self.frag_buf);
                            return Self::finalize_data(opcode, data).map(Some);
                        }
                    }
                    _ => return Err(WsError::Protocol("unsupported WebSocket opcode")),
                }
            }

            // Single cancel-safe read into persistent buffer.
            if self.read_buf.capacity() - self.read_buf.len() < READ_CHUNK_RESERVE {
                self.read_buf.reserve(READ_CHUNK_RESERVE);
            }
            let n = self.inner.read_buf(&mut self.read_buf).await?;
            if n == 0 {
                return Ok(None);
            }
        }
    }

    fn finalize_data(opcode: u8, payload: Vec<u8>) -> Result<WsMessage, WsError> {
        if opcode == OP_TEXT {
            let text = String::from_utf8(payload).map_err(|_| WsError::InvalidUtf8)?;
            Ok(WsMessage::Text(text))
        } else {
            Ok(WsMessage::Binary(payload))
        }
    }
}

/// Framed RFC 6455 writer (server-side unmasked by default).
pub struct WsWriter<W> {
    inner: W,
    client_mask: bool,
}

fn encode_unmasked_header(opcode: u8, payload_len: usize, fin: bool) -> ([u8; 10], usize) {
    let mut hdr = [0u8; 10];
    hdr[0] = if fin { 0x80 | (opcode & 0x0F) } else { opcode & 0x0F };
    let len = if payload_len < 126 {
        hdr[1] = payload_len as u8;
        2
    } else if payload_len <= 65535 {
        hdr[1] = 126;
        hdr[2..4].copy_from_slice(&(payload_len as u16).to_be_bytes());
        4
    } else {
        hdr[1] = 127;
        hdr[2..10].copy_from_slice(&(payload_len as u64).to_be_bytes());
        10
    };
    (hdr, len)
}

impl<W: AsyncWrite + Unpin> WsWriter<W> {
    pub fn new(inner: W, client_mask: bool) -> Self {
        Self { inner, client_mask }
    }

    async fn write_frame(&mut self, opcode: u8, payload: &[u8]) -> Result<(), WsError> {
        if self.client_mask {
            let bytes = encode_frame(opcode, payload, true, Some([0x37, 0xFA, 0x21, 0x3D]));
            tokio::time::timeout(std::time::Duration::from_secs(5), async {
                self.inner.write_all(&bytes).await?;
                self.inner.flush().await
            })
            .await
            .map_err(|_| {
                std::io::Error::new(std::io::ErrorKind::TimedOut, "websocket write timed out")
            })??;
            return Ok(());
        }

        // Zero-copy vectored write for server-to-client unmasked frames (stack header + &[u8] payload).
        let (hdr, hdr_len) = encode_unmasked_header(opcode, payload.len(), true);
        tokio::time::timeout(std::time::Duration::from_secs(5), async {
            let mut hdr_off = 0usize;
            let mut pay_off = 0usize;
            while hdr_off < hdr_len || pay_off < payload.len() {
                let written = if hdr_off < hdr_len && pay_off < payload.len() {
                    let bufs = [
                        std::io::IoSlice::new(&hdr[hdr_off..hdr_len]),
                        std::io::IoSlice::new(&payload[pay_off..]),
                    ];
                    self.inner.write_vectored(&bufs).await?
                } else if hdr_off < hdr_len {
                    self.inner.write(&hdr[hdr_off..hdr_len]).await?
                } else {
                    self.inner.write(&payload[pay_off..]).await?
                };
                if written == 0 {
                    return Err(std::io::Error::new(
                        std::io::ErrorKind::WriteZero,
                        "websocket write returned 0 bytes",
                    ));
                }
                let hdr_rem = hdr_len - hdr_off;
                if written <= hdr_rem {
                    hdr_off += written;
                } else {
                    hdr_off = hdr_len;
                    pay_off += written - hdr_rem;
                }
            }
            self.inner.flush().await
        })
        .await
        .map_err(|_| {
            std::io::Error::new(std::io::ErrorKind::TimedOut, "websocket write timed out")
        })??;
        Ok(())
    }

    pub async fn send_text(&mut self, text: &str) -> Result<(), WsError> {
        self.write_frame(OP_TEXT, text.as_bytes()).await
    }

    pub async fn send_binary(&mut self, data: &[u8]) -> Result<(), WsError> {
        self.write_frame(OP_BINARY, data).await
    }

    pub async fn send_ping(&mut self, data: &[u8]) -> Result<(), WsError> {
        self.write_frame(OP_PING, data).await
    }

    pub async fn send_pong(&mut self, data: &[u8]) -> Result<(), WsError> {
        self.write_frame(OP_PONG, data).await
    }

    pub async fn send_close(&mut self, code: u16, reason: &str) -> Result<(), WsError> {
        let mut payload = Vec::with_capacity(2 + reason.len().min(123));
        payload.extend_from_slice(&code.to_be_bytes());
        let max_reason = reason.len().min(MAX_CONTROL_LEN - 2);
        payload.extend_from_slice(&reason.as_bytes()[..max_reason]);
        self.write_frame(OP_CLOSE, &payload).await
    }
}

/// Bidirectional server-side WebSocket stream over an upgraded connection.
pub struct WsStream<T> {
    inner: T,
}

impl<T: AsyncRead + AsyncWrite + Unpin> WsStream<T> {
    pub fn new(inner: T) -> Self {
        Self { inner }
    }

    pub fn split(self) -> (WsReader<ReadHalf<T>>, WsWriter<WriteHalf<T>>) {
        let (r, w) = tokio::io::split(self.inner);
        (WsReader::new(r, true), WsWriter::new(w, false))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rfc6455_handshake_accept_key_matches_standard_vector() {
        // RFC 6455 Section 1.3 canonical test vector
        assert_eq!(
            derive_accept_key("dGhlIHNhbXBsZSBub25jZQ=="),
            "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="
        );
    }

    #[test]
    fn sha1_matches_fips_vectors() {
        assert_eq!(
            hex_lower(&sha1_digest(b"")),
            "da39a3ee5e6b4b0d3255bfef95601890afd80709"
        );
        assert_eq!(
            hex_lower(&sha1_digest(b"abc")),
            "a9993e364706816aba3e25717850c26c9cd0d89d"
        );
    }

    fn hex_lower(bytes: &[u8]) -> String {
        let mut s = String::with_capacity(bytes.len() * 2);
        for &b in bytes {
            s.push_str(&format!("{b:02x}"));
        }
        s
    }

    #[tokio::test]
    async fn codec_handles_masked_fragmentation_and_interleaved_ping() {
        let (mut client, server) = tokio::io::duplex(4096);
        let (mut reader, mut writer) = WsStream::new(server).split();

        let f1 = encode_frame(OP_TEXT, b"hello ", false, Some([1, 2, 3, 4]));
        let ping = encode_frame(OP_PING, b"p", true, Some([5, 6, 7, 8]));
        let f2 = encode_frame(OP_CONT, b"world", true, Some([9, 10, 11, 12]));
        let bin_payload = vec![0xABu8; 300];
        let bin = encode_frame(OP_BINARY, &bin_payload, true, Some([0xAA, 0xBB, 0xCC, 0xDD]));
        let close = encode_frame(OP_CLOSE, &[0x03, 0xE8, b'o', b'k'], true, Some([1, 1, 1, 1]));

        client.write_all(&f1).await.unwrap();
        client.write_all(&ping).await.unwrap();
        client.write_all(&f2).await.unwrap();
        client.write_all(&bin).await.unwrap();
        client.write_all(&close).await.unwrap();

        assert_eq!(
            reader.read_message().await.unwrap(),
            Some(WsMessage::Ping(b"p".to_vec()))
        );
        assert_eq!(
            reader.read_message().await.unwrap(),
            Some(WsMessage::Text("hello world".to_owned()))
        );
        assert_eq!(
            reader.read_message().await.unwrap(),
            Some(WsMessage::Binary(bin_payload))
        );
        assert_eq!(
            reader.read_message().await.unwrap(),
            Some(WsMessage::Close(Some((1000, "ok".to_owned()))))
        );

        let big = vec![0x42u8; 70_000];
        let big_expected = big.clone();
        let send_task = tokio::spawn(async move {
            writer.send_text("ack").await.unwrap();
            writer.send_binary(&big).await.unwrap();
        });
        let mut client_reader = WsReader::new(client, false);
        assert_eq!(
            client_reader.read_message().await.unwrap(),
            Some(WsMessage::Text("ack".to_owned()))
        );
        assert_eq!(
            client_reader.read_message().await.unwrap(),
            Some(WsMessage::Binary(big_expected))
        );
        send_task.await.unwrap();
    }

    #[tokio::test]
    async fn server_rejects_unmasked_client_frame() {
        let (mut client, server) = tokio::io::duplex(256);
        let (mut reader, _writer) = WsStream::new(server).split();
        let unmasked = encode_frame(OP_TEXT, b"nope", true, None);
        client.write_all(&unmasked).await.unwrap();
        let err = reader.read_message().await.unwrap_err();
        assert!(matches!(err, WsError::Protocol(_)));
    }

    // Verifies cancelling read_message() in tokio::select! mid-frame never drops bytes.
    #[tokio::test]
    async fn reader_is_cancel_safe_across_partial_frame_reads() {
        let (mut client, server) = tokio::io::duplex(4096);
        let (mut reader, _writer) = WsStream::new(server).split();

        let frame = encode_frame(
            OP_TEXT,
            br#"{"vx":0.5,"vy":0.0,"wz":0.2}"#,
            true,
            Some([0x12, 0x34, 0x56, 0x78]),
        );
        // Send only the first 5 bytes (header + partial mask).
        client.write_all(&frame[..5]).await.unwrap();
        client.flush().await.unwrap();

        let (tx, mut rx) = tokio::sync::mpsc::channel::<()>(1);
        tokio::spawn(async move {
            tokio::time::sleep(std::time::Duration::from_millis(20)).await;
            let _ = tx.send(()).await;
        });

        let cancelled = tokio::select! {
            _ = reader.read_message() => false,
            _ = rx.recv() => true,
        };
        assert!(cancelled, "select! should cancel pending partial read");

        // Now send the remaining bytes and verify the full frame parses intact.
        client.write_all(&frame[5..]).await.unwrap();
        client.flush().await.unwrap();
        let msg = reader.read_message().await.unwrap();
        assert_eq!(
            msg,
            Some(WsMessage::Text(r#"{"vx":0.5,"vy":0.0,"wz":0.2}"#.to_owned()))
        );
    }

    // Verifies 64-bit extended payload length (indicator 127) used by large PCLD v2 frames.
    #[tokio::test]
    async fn codec_handles_64bit_extended_payload_length_over_65535() {
        let payload: Vec<u8> = (0..70_000usize).map(|i| (i & 0xFF) as u8).collect();
        let (mut client, server) = tokio::io::duplex(131_072);
        let (mut reader, mut writer) = WsStream::new(server).split();

        let framed = encode_frame(OP_BINARY, &payload, true, Some([0xDE, 0xAD, 0xBE, 0xEF]));
        assert_eq!(framed[1] & 0x7F, 127);

        let write_task = tokio::spawn(async move {
            client.write_all(&framed).await.unwrap();
            client.flush().await.unwrap();
            client
        });

        let received = reader.read_message().await.unwrap();
        assert_eq!(received, Some(WsMessage::Binary(payload.clone())));

        let client = write_task.await.unwrap();
        let mut client_reader = WsReader::new(client, false);
        let payload_out = payload.clone();
        let srv_write = tokio::spawn(async move {
            writer.send_binary(&payload_out).await.unwrap();
        });
        let echoed = client_reader.read_message().await.unwrap();
        srv_write.await.unwrap();
        assert_eq!(echoed, Some(WsMessage::Binary(payload)));
    }
}
