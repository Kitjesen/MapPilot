//! Sans-IO `str0m` 1-to-N WebRTC hub and ICE/DTLS/RTP reactor loop.

use std::collections::HashMap;
use std::net::{IpAddr, SocketAddr, UdpSocket as StdUdpSocket};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use str0m::bwe::{Bitrate, BweKind};
use str0m::change::SdpOffer;
use str0m::config::DtlsCert;
use str0m::crypto::from_feature_flags;
use str0m::format::Codec;
use str0m::media::{MediaKind, MediaTime, Mid, Pt};
use str0m::net::{Protocol, Receive};
use str0m::{Candidate, Event, IceConnectionState, Input, Output, Rtc, RtcConfig};
use tokio::net::UdpSocket;
use tokio::sync::{mpsc, oneshot, watch};
use tokio::task::JoinHandle;

use crate::annexb::AccessUnitCache;
use crate::net::discover_bind_ips;
use crate::status::{unix_now_s, write_status_file, VideoStatusSnapshot};

const CONNECT_TIMEOUT: Duration = Duration::from_secs(20);
const SOURCE_STALE_TIMEOUT: Duration = Duration::from_secs(3);
const HEARTBEAT_INTERVAL: Duration = Duration::from_millis(250);
const STATUS_WRITE_INTERVAL: Duration = Duration::from_millis(500);
const KEYFRAME_MIN_INTERVAL: Duration = Duration::from_millis(250);
const BWE_MIN_INTERVAL: Duration = Duration::from_millis(1000);
const BWE_MIN_KBPS: u32 = 600;
const BWE_MAX_KBPS: u32 = 6000;
const BWE_INITIAL_KBPS: u32 = 2500;

#[derive(Debug, Clone)]
pub struct VideoFrameInput {
    pub width: u32,
    pub height: u32,
    pub sequence: u64,
    pub generation: u64,
    pub pts_us: u64,
    pub is_keyframe: bool,
    pub bitrate_kbps: u32,
    pub encoder: String,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VideoControlEvent {
    pub force_keyframe: bool,
    pub target_bitrate_kbps: u32,
    pub reason: String,
}

#[derive(Debug, Clone)]
pub struct HubConfig {
    pub bind_ips: Vec<String>,
    pub public_ip: Option<IpAddr>,
    pub preferred_udp_port: Option<u16>,
    pub endpoint_url: String,
    pub status_file: Option<PathBuf>,
    pub initial_bitrate_kbps: u32,
}

impl Default for HubConfig {
    fn default() -> Self {
        Self {
            bind_ips: Vec::new(),
            public_ip: None,
            preferred_udp_port: None,
            endpoint_url: "http://127.0.0.1:9090/whep/endpoint".to_owned(),
            status_file: None,
            initial_bitrate_kbps: BWE_INITIAL_KBPS,
        }
    }
}

#[derive(Debug, Clone)]
pub struct CreatedSession {
    pub id: String,
    pub etag: String,
    pub answer_sdp: String,
}

#[derive(Debug)]
pub enum HubError {
    BadRequest(String),
    NotAcceptable(String),
    NotFound(String),
    PreconditionFailed(String),
    Internal(String),
}

enum HubCommand {
    CreateSession {
        offer_sdp: String,
        reply: oneshot::Sender<Result<CreatedSession, HubError>>,
    },
    AddIceFragment {
        session_id: String,
        if_match: Option<String>,
        fragment: String,
        reply: oneshot::Sender<Result<String, HubError>>,
    },
    CloseSession {
        session_id: String,
        if_match: Option<String>,
        reply: oneshot::Sender<Result<(), HubError>>,
    },
    Shutdown,
}

struct UdpDatagram {
    local: SocketAddr,
    remote: SocketAddr,
    bytes: Vec<u8>,
}

struct SocketSlot {
    local_addr: SocketAddr,
    socket: Arc<UdpSocket>,
    reader_task: tokio::task::JoinHandle<()>,
}

impl Drop for SocketSlot {
    fn drop(&mut self) {
        self.reader_task.abort();
    }
}

struct PeerEntry {
    etag: String,
    rtc: Rtc,
    video_mid: Mid,
    h264_pt: Pt,
    created_at: Instant,
    connected: bool,
    sent_keyframe: bool,
    last_sent_sequence: Option<u64>,
    pts_generation: Option<u64>,
    pts_origin_us: Option<u64>,
    pts_offset_us: u64,
    last_written_us: u64,
    has_written: bool,
    bwe_kbps: Option<u32>,
}

#[derive(Clone)]
pub struct WhepHubHandle {
    cmd_tx: mpsc::Sender<HubCommand>,
    status_rx: watch::Receiver<VideoStatusSnapshot>,
}

impl WhepHubHandle {
    pub async fn create_session(&self, offer_sdp: String) -> Result<CreatedSession, HubError> {
        let (tx, rx) = oneshot::channel();
        self.cmd_tx
            .send(HubCommand::CreateSession {
                offer_sdp,
                reply: tx,
            })
            .await
            .map_err(|_| HubError::Internal("whep hub closed".to_owned()))?;
        rx.await
            .map_err(|_| HubError::Internal("whep hub dropped reply".to_owned()))?
    }

    pub async fn add_ice_fragment(
        &self,
        session_id: String,
        if_match: Option<String>,
        fragment: String,
    ) -> Result<String, HubError> {
        let (tx, rx) = oneshot::channel();
        self.cmd_tx
            .send(HubCommand::AddIceFragment {
                session_id,
                if_match,
                fragment,
                reply: tx,
            })
            .await
            .map_err(|_| HubError::Internal("whep hub closed".to_owned()))?;
        rx.await
            .map_err(|_| HubError::Internal("whep hub dropped reply".to_owned()))?
    }

    pub async fn close_session(
        &self,
        session_id: String,
        if_match: Option<String>,
    ) -> Result<(), HubError> {
        let (tx, rx) = oneshot::channel();
        self.cmd_tx
            .send(HubCommand::CloseSession {
                session_id,
                if_match,
                reply: tx,
            })
            .await
            .map_err(|_| HubError::Internal("whep hub closed".to_owned()))?;
        rx.await
            .map_err(|_| HubError::Internal("whep hub dropped reply".to_owned()))?
    }

    pub fn status(&self) -> VideoStatusSnapshot {
        self.status_rx.borrow().clone()
    }

    pub async fn shutdown(&self) {
        let _ = self.cmd_tx.send(HubCommand::Shutdown).await;
    }
}

pub fn spawn_whep_hub(
    config: HubConfig,
    frame_rx: mpsc::Receiver<VideoFrameInput>,
    control_tx: mpsc::Sender<VideoControlEvent>,
) -> Result<(WhepHubHandle, JoinHandle<()>), String> {
    let provider = Arc::new(from_feature_flags());
    let cert: DtlsCert = provider
        .dtls_provider
        .generate_certificate()
        .ok_or_else(|| "generate DTLS cert failed".to_owned())?;

    let initial_kbps = config
        .initial_bitrate_kbps
        .clamp(BWE_MIN_KBPS, BWE_MAX_KBPS);
    let base_config = RtcConfig::new()
        .clear_codecs()
        .enable_h264(true)
        .enable_bwe(Some(Bitrate::kbps(u64::from(initial_kbps))))
        .set_ice_lite(false)
        .set_crypto_provider(provider)
        .set_dtls_cert(cert);

    let bind_ips = discover_bind_ips(&config.bind_ips);
    let mut sockets = Vec::new();
    let (udp_tx, udp_rx) = mpsc::channel::<UdpDatagram>(1024);

    for ip in bind_ips {
        if let Some(slot) = bind_udp_slot(ip, config.preferred_udp_port, udp_tx.clone()) {
            sockets.push(slot);
        }
    }

    if sockets.is_empty() {
        return Err("failed to bind any WebRTC UDP socket".to_owned());
    }

    let initial_status = VideoStatusSnapshot {
        status: "waiting_for_source".to_owned(),
        endpoint: config.endpoint_url.clone(),
        ..VideoStatusSnapshot::default()
    };
    if let Some(ref status_path) = config.status_file {
        let _ = write_status_file(status_path, &initial_status);
    }

    let (cmd_tx, cmd_rx) = mpsc::channel::<HubCommand>(128);
    let (status_tx, status_rx) = watch::channel(initial_status);

    let hub = WhepHub {
        config,
        base_config,
        sockets,
        udp_tx,
        peers: HashMap::new(),
        cache: AccessUnitCache::default(),
        next_session_seq: 1,
        cmd_rx,
        frame_rx,
        udp_rx,
        control_tx,
        status_tx,
        source_generation: 0,
        source_sequence: 0,
        encoder_name: String::new(),
        last_frame_at: None,
        last_keyframe_req: None,
        last_bwe_emit: None,
        last_bwe_kbps: None,
        last_status_write: Instant::now() - STATUS_WRITE_INTERVAL,
        last_ready_state: None,
        last_error: String::new(),
    };

    let join = tokio::spawn(hub.run());
    Ok((WhepHubHandle { cmd_tx, status_rx }, join))
}

fn bind_udp_slot(
    ip: IpAddr,
    preferred_udp_port: Option<u16>,
    reader_tx: mpsc::Sender<UdpDatagram>,
) -> Option<SocketSlot> {
    let try_port = if !ip.is_loopback() {
        preferred_udp_port.unwrap_or(0)
    } else {
        0
    };
    let std_sock = match StdUdpSocket::bind(SocketAddr::new(ip, try_port)) {
        Ok(s) => s,
        Err(_) if try_port != 0 => StdUdpSocket::bind(SocketAddr::new(ip, 0)).ok()?,
        Err(_) => return None,
    };
    std_sock.set_nonblocking(true).ok()?;
    let tokio_sock = UdpSocket::from_std(std_sock).ok()?;
    let local_addr = tokio_sock.local_addr().ok()?;
    let sock_arc = Arc::new(tokio_sock);
    let reader_sock = Arc::clone(&sock_arc);
    let reader_task = tokio::spawn(async move {
        let mut buf = vec![0u8; 2048];
        loop {
            match reader_sock.recv_from(&mut buf).await {
                Ok((n, remote)) => {
                    if reader_tx
                        .send(UdpDatagram {
                            local: local_addr,
                            remote,
                            bytes: buf[..n].to_vec(),
                        })
                        .await
                        .is_err()
                    {
                        break;
                    }
                }
                Err(err) => {
                    if reader_tx.is_closed() {
                        break;
                    }
                    // Transient ICMP/link errors (e.g. WiFi/VPN handoff) must not kill the reader.
                    if err.kind() == std::io::ErrorKind::InvalidInput {
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            }
        }
    });
    Some(SocketSlot {
        local_addr,
        socket: sock_arc,
        reader_task,
    })
}

struct WhepHub {
    config: HubConfig,
    base_config: RtcConfig,
    sockets: Vec<SocketSlot>,
    udp_tx: mpsc::Sender<UdpDatagram>,
    peers: HashMap<String, PeerEntry>,
    cache: AccessUnitCache,
    next_session_seq: u64,
    cmd_rx: mpsc::Receiver<HubCommand>,
    frame_rx: mpsc::Receiver<VideoFrameInput>,
    udp_rx: mpsc::Receiver<UdpDatagram>,
    control_tx: mpsc::Sender<VideoControlEvent>,
    status_tx: watch::Sender<VideoStatusSnapshot>,
    source_generation: u64,
    source_sequence: u64,
    encoder_name: String,
    last_frame_at: Option<Instant>,
    last_keyframe_req: Option<Instant>,
    last_bwe_emit: Option<Instant>,
    last_bwe_kbps: Option<u32>,
    last_status_write: Instant,
    last_ready_state: Option<(bool, bool, usize)>,
    last_error: String,
}

impl WhepHub {
    async fn run(mut self) {
        self.publish_status(true);

        loop {
            let now = Instant::now();
            let mut next_wake = now + HEARTBEAT_INTERVAL;

            for peer in self.peers.values_mut() {
                if !peer.rtc.is_alive() {
                    continue;
                }
                if let Some(t) = drain_peer(
                    peer,
                    &self.sockets,
                    &mut self.last_keyframe_req,
                    &self.control_tx,
                ) {
                    if t < next_wake {
                        next_wake = t;
                    }
                }
            }

            self.prune_and_bwe();

            let now = Instant::now();
            let wake_instant = next_wake.max(now + Duration::from_millis(1));

            tokio::select! {
                maybe_cmd = self.cmd_rx.recv() => {
                    match maybe_cmd {
                        Some(HubCommand::CreateSession { offer_sdp, reply }) => {
                            let _ = reply.send(self.handle_create_session(&offer_sdp));
                        }
                        Some(HubCommand::AddIceFragment { session_id, if_match, fragment, reply }) => {
                            let _ = reply.send(self.handle_add_ice(&session_id, if_match.as_deref(), &fragment));
                        }
                        Some(HubCommand::CloseSession { session_id, if_match, reply }) => {
                            let _ = reply.send(self.handle_close(&session_id, if_match.as_deref()));
                        }
                        Some(HubCommand::Shutdown) | None => {
                            for (_, mut peer) in self.peers.drain() {
                                let _ = peer.rtc.close();
                                let _ = drain_peer(&mut peer, &self.sockets, &mut self.last_keyframe_req, &self.control_tx);
                            }
                            self.publish_stopped_status();
                            break;
                        }
                    }
                }
                maybe_frame = self.frame_rx.recv() => {
                    match maybe_frame {
                        Some(frame) => self.handle_frame(frame),
                        None => {
                            self.publish_stopped_status();
                            break;
                        }
                    }
                }
                maybe_dgram = self.udp_rx.recv() => {
                    if let Some(dgram) = maybe_dgram {
                        self.handle_udp(dgram);
                    }
                }
                _ = tokio::time::sleep_until(tokio::time::Instant::from_std(wake_instant)) => {
                    let tick_now = Instant::now();
                    for peer in self.peers.values_mut() {
                        if !peer.rtc.is_alive() {
                            continue;
                        }
                        if let Err(err) = peer.rtc.handle_input(Input::Timeout(tick_now)) {
                            self.last_error = format!("rtc timeout failed: {err}");
                            peer.rtc.disconnect();
                        }
                    }
                    self.publish_status(false);
                }
            }
        }
    }

    fn refresh_sockets(&mut self) {
        if !self.config.bind_ips.is_empty() {
            return;
        }
        let current_ips = discover_bind_ips(&self.config.bind_ips);
        let mut idx = 0;
        while idx < self.sockets.len() {
            if !current_ips.contains(&self.sockets[idx].local_addr.ip()) {
                let removed = self.sockets.swap_remove(idx);
                removed.reader_task.abort();
            } else {
                idx += 1;
            }
        }
        for ip in current_ips {
            if self.sockets.iter().any(|s| s.local_addr.ip() == ip) {
                continue;
            }
            if let Some(slot) = bind_udp_slot(ip, self.config.preferred_udp_port, self.udp_tx.clone())
            {
                self.sockets.push(slot);
            }
        }
    }

    fn handle_create_session(&mut self, offer_sdp: &str) -> Result<CreatedSession, HubError> {
        self.refresh_sockets();
        let offer = SdpOffer::from_sdp_string(offer_sdp)
            .map_err(|e| HubError::BadRequest(format!("invalid SDP offer: {e}")))?;

        let now = Instant::now();
        let mut rtc = self.base_config.clone().build(now);

        for slot in &self.sockets {
            if let Ok(cand) = Candidate::host(slot.local_addr, "udp") {
                rtc.add_local_candidate(cand);
            }
            if let Some(pub_ip) = self.config.public_ip {
                if !slot.local_addr.ip().is_loopback() && pub_ip.is_ipv4() == slot.local_addr.is_ipv4() {
                    let pub_addr = SocketAddr::new(pub_ip, slot.local_addr.port());
                    if pub_addr != slot.local_addr {
                        if let Ok(cand) = Candidate::server_reflexive(pub_addr, slot.local_addr, "udp") {
                            rtc.add_local_candidate(cand);
                        }
                    }
                }
            }
        }

        let answer = rtc
            .sdp_api()
            .accept_offer(offer)
            .map_err(|e| HubError::BadRequest(format!("accept_offer failed: {e}")))?;

        let answer_sdp = answer.to_sdp_string();
        let mut video_mid = find_sending_video_mid(&answer_sdp, &rtc);

        loop {
            match rtc.poll_output() {
                Ok(Output::Timeout(_)) => break,
                Ok(Output::Transmit(tx)) => send_datagram(&self.sockets, &tx.source, tx.destination, &tx.contents),
                Ok(Output::Event(Event::MediaAdded(added))) => {
                    if added.kind == MediaKind::Video && added.direction.is_sending() && video_mid.is_none() {
                        video_mid = Some(added.mid);
                    }
                }
                Ok(Output::Event(_)) => {}
                Err(err) => {
                    return Err(HubError::Internal(format!("rtc init drain failed: {err}")));
                }
            }
        }

        let Some(mid) = video_mid else {
            return Err(HubError::NotAcceptable(
                "offer must include a recvonly or sendrecv video m-line".to_owned(),
            ));
        };

        let h264_pt = rtc
            .writer(mid)
            .and_then(|writer| {
                let mut fallback = None;
                for p in writer.payload_params() {
                    if p.spec().codec != Codec::H264 {
                        continue;
                    }
                    if p.spec().format.packetization_mode == Some(1) {
                        return Some(p.pt());
                    }
                    if fallback.is_none() {
                        fallback = Some(p.pt());
                    }
                }
                fallback
            })
            .ok_or_else(|| {
                HubError::NotAcceptable("offer must negotiate H.264 video codec".to_owned())
            })?;

        if let Some(stream) = rtc.direct_api().stream_tx_by_mid(mid, None) {
            stream.set_unpaced(true);
        }

        let seq = self.next_session_seq;
        self.next_session_seq += 1;
        let session_id = format!("whep-{}-{seq:04x}", std::process::id());
        let etag = format!("v1-{seq}");

        self.peers.insert(
            session_id.clone(),
            PeerEntry {
                etag: etag.clone(),
                rtc,
                video_mid: mid,
                h264_pt,
                created_at: now,
                connected: false,
                sent_keyframe: false,
                last_sent_sequence: None,
                pts_generation: None,
                pts_origin_us: None,
                pts_offset_us: 0,
                last_written_us: 0,
                has_written: false,
                bwe_kbps: None,
            },
        );

        let _ = self.control_tx.try_send(VideoControlEvent {
            force_keyframe: true,
            target_bitrate_kbps: 0,
            reason: "whep_join".to_owned(),
        });
        self.publish_status(true);

        Ok(CreatedSession {
            id: session_id,
            etag,
            answer_sdp,
        })
    }

    fn handle_add_ice(
        &mut self,
        session_id: &str,
        if_match: Option<&str>,
        fragment: &str,
    ) -> Result<String, HubError> {
        let Some(peer) = self.peers.get_mut(session_id) else {
            return Err(HubError::NotFound("unknown WHEP session".to_owned()));
        };
        if !etag_matches(&peer.etag, if_match) {
            return Err(HubError::PreconditionFailed("ETag mismatch".to_owned()));
        }

        for raw_line in fragment.lines() {
            let line = raw_line.trim();
            if line.is_empty() {
                continue;
            }
            let cand_str = if let Some(rest) = line.strip_prefix("a=") {
                rest
            } else {
                line
            };
            if cand_str.starts_with("candidate:") {
                if let Ok(cand) = Candidate::from_sdp_string(cand_str) {
                    peer.rtc.add_remote_candidate(cand);
                }
            }
        }
        let _ = drain_peer(peer, &self.sockets, &mut self.last_keyframe_req, &self.control_tx);
        Ok(peer.etag.clone())
    }

    fn handle_close(&mut self, session_id: &str, if_match: Option<&str>) -> Result<(), HubError> {
        let Some(existing) = self.peers.get(session_id) else {
            return Err(HubError::NotFound("unknown WHEP session".to_owned()));
        };
        if !etag_matches(&existing.etag, if_match) {
            return Err(HubError::PreconditionFailed("ETag mismatch".to_owned()));
        }
        if let Some(mut peer) = self.peers.remove(session_id) {
            let _ = peer.rtc.close();
            let _ = drain_peer(&mut peer, &self.sockets, &mut self.last_keyframe_req, &self.control_tx);
        }
        self.publish_status(true);
        Ok(())
    }

    fn handle_udp(&mut self, dgram: UdpDatagram) {
        let now = Instant::now();
        let Ok(contents) = dgram.bytes.as_slice().try_into() else {
            return;
        };
        let input = Input::Receive(
            now,
            Receive {
                proto: Protocol::Udp,
                source: dgram.remote,
                destination: dgram.local,
                contents,
            },
        );
        for peer in self.peers.values_mut() {
            if peer.rtc.is_alive() && peer.rtc.accepts(&input) {
                if let Err(err) = peer.rtc.handle_input(input) {
                    self.last_error = format!("rtc udp handle failed: {err}");
                    peer.rtc.disconnect();
                } else {
                    let _ = drain_peer(
                        peer,
                        &self.sockets,
                        &mut self.last_keyframe_req,
                        &self.control_tx,
                    );
                }
                break;
            }
        }
    }

    fn handle_frame(&mut self, frame: VideoFrameInput) {
        let now = Instant::now();
        let generation_changed = self.source_generation != frame.generation;
        self.source_generation = frame.generation;
        self.source_sequence = frame.sequence;
        if !frame.encoder.is_empty() {
            self.encoder_name = frame.encoder.clone();
        }
        self.last_frame_at = Some(now);

        let (normalized, is_keyframe) = self.cache.prepare_frame(
            frame.generation,
            frame.sequence,
            frame.width,
            frame.height,
            frame.is_keyframe,
            &frame.data,
        );
        let shared_payload: Arc<[u8]> = Arc::from(normalized);

        if generation_changed && !self.peers.is_empty() && !is_keyframe {
            maybe_request_keyframe(&mut self.last_keyframe_req, &self.control_tx, "gen_change");
        }

        for peer in self.peers.values_mut() {
            if !peer.rtc.is_alive() {
                continue;
            }
            if !peer.rtc.is_connected() {
                continue;
            }

            if peer.pts_generation != Some(frame.generation) {
                peer.pts_generation = Some(frame.generation);
                peer.pts_origin_us = None;
                peer.sent_keyframe = false;
                peer.last_sent_sequence = None;
            }

            if peer.sent_keyframe
                && !is_keyframe
                && peer
                    .last_sent_sequence
                    .is_some_and(|prev| frame.sequence != prev.saturating_add(1))
            {
                peer.sent_keyframe = false;
                peer.last_sent_sequence = None;
                maybe_request_keyframe(&mut self.last_keyframe_req, &self.control_tx, "au_drop");
                continue;
            }

            if !peer.sent_keyframe {
                if is_keyframe {
                    peer.sent_keyframe = true;
                } else if let Some(cached) = self.cache.cached_keyframe() {
                    if cached.generation == frame.generation && cached.sequence + 1 == frame.sequence
                    {
                        let key_payload: Arc<[u8]> = Arc::from(cached.annexb.as_slice());
                        write_peer_au(peer, frame.pts_us.saturating_sub(16_667), now, key_payload);
                        peer.sent_keyframe = true;
                        peer.last_sent_sequence = Some(cached.sequence);
                    } else {
                        maybe_request_keyframe(
                            &mut self.last_keyframe_req,
                            &self.control_tx,
                            "await_idr",
                        );
                        continue;
                    }
                } else {
                    maybe_request_keyframe(
                        &mut self.last_keyframe_req,
                        &self.control_tx,
                        "await_idr",
                    );
                    continue;
                }
            }

            write_peer_au(peer, frame.pts_us, now, Arc::clone(&shared_payload));
            peer.last_sent_sequence = Some(frame.sequence);
            let _ = drain_peer(
                peer,
                &self.sockets,
                &mut self.last_keyframe_req,
                &self.control_tx,
            );
        }

        self.publish_status(false);
    }

    fn prune_and_bwe(&mut self) {
        let before = self.peers.len();
        self.peers.retain(|_, peer| {
            peer.rtc.is_alive()
                && (peer.connected || peer.created_at.elapsed() < CONNECT_TIMEOUT)
        });
        if self.peers.len() != before {
            self.publish_status(true);
        }

        if let Some(min_kbps) = self.peers.values().filter_map(|p| p.bwe_kbps).min() {
            let clamped = min_kbps.clamp(BWE_MIN_KBPS, BWE_MAX_KBPS);
            let now = Instant::now();
            let interval_ok = self
                .last_bwe_emit
                .map(|t| now.duration_since(t) >= BWE_MIN_INTERVAL)
                .unwrap_or(true);
            let delta_ok = match self.last_bwe_kbps {
                None => true,
                Some(prev) => {
                    let diff = clamped.abs_diff(prev);
                    diff * 100 >= prev.max(1) * 15
                }
            };
            if interval_ok && delta_ok {
                self.last_bwe_emit = Some(now);
                self.last_bwe_kbps = Some(clamped);
                let _ = self.control_tx.try_send(VideoControlEvent {
                    force_keyframe: false,
                    target_bitrate_kbps: clamped,
                    reason: "bwe".to_owned(),
                });
            }
        }
    }

    fn publish_status(&mut self, force: bool) {
        let now = Instant::now();
        let (source_fresh, frame_age_ms) = match self.last_frame_at {
            Some(ts) => {
                let elapsed = now.saturating_duration_since(ts);
                (elapsed <= SOURCE_STALE_TIMEOUT, elapsed.as_secs_f64() * 1000.0)
            }
            None => (false, 0.0),
        };
        let ready = source_fresh && self.cache.has_param_sets();
        let consumers = self.peers.len();
        let state_key = (ready, source_fresh, consumers);
        let state_changed = self.last_ready_state != Some(state_key);

        if !force
            && !state_changed
            && now.saturating_duration_since(self.last_status_write) < STATUS_WRITE_INTERVAL
        {
            return;
        }
        self.last_status_write = now;
        self.last_ready_state = Some(state_key);

        let status = if ready {
            "running"
        } else {
            "waiting_for_source"
        };

        let snapshot = VideoStatusSnapshot {
            schema_version: crate::status::STATUS_SCHEMA_VERSION.to_owned(),
            status: status.to_owned(),
            ready,
            source_fresh,
            heartbeat_timestamp_s: unix_now_s(),
            source_generation: self.source_generation,
            source_sequence: self.source_sequence,
            frame_age_ms,
            endpoint: self.config.endpoint_url.clone(),
            encoder: self.encoder_name.clone(),
            backend: "str0m".to_owned(),
            active_consumers: consumers,
            last_error: self.last_error.clone(),
        };

        let _ = self.status_tx.send(snapshot.clone());
        if let Some(ref path) = self.config.status_file {
            if let Err(err) = write_status_file(path, &snapshot) {
                self.last_error = err;
            }
        }
    }

    fn publish_stopped_status(&mut self) {
        let snapshot = VideoStatusSnapshot {
            schema_version: crate::status::STATUS_SCHEMA_VERSION.to_owned(),
            status: "stopped".to_owned(),
            ready: false,
            source_fresh: false,
            heartbeat_timestamp_s: unix_now_s(),
            source_generation: self.source_generation,
            source_sequence: self.source_sequence,
            frame_age_ms: 0.0,
            endpoint: self.config.endpoint_url.clone(),
            encoder: self.encoder_name.clone(),
            backend: "str0m".to_owned(),
            active_consumers: 0,
            last_error: self.last_error.clone(),
        };
        let _ = self.status_tx.send(snapshot.clone());
        if let Some(ref path) = self.config.status_file {
            let _ = write_status_file(path, &snapshot);
        }
    }
}

const MIN_RTP_STEP_US: u64 = 1_000;

fn next_peer_pts_us(
    pts_origin_us: &mut Option<u64>,
    pts_offset_us: &mut u64,
    last_written_us: &mut u64,
    has_written: &mut bool,
    pts_us: u64,
) -> u64 {
    let rel_us = match *pts_origin_us {
        Some(origin) => {
            let raw = pts_offset_us.saturating_add(pts_us.saturating_sub(origin));
            if *has_written && raw < last_written_us.saturating_add(MIN_RTP_STEP_US) {
                last_written_us.saturating_add(MIN_RTP_STEP_US)
            } else {
                raw
            }
        }
        None => {
            *pts_origin_us = Some(pts_us);
            let base = if *has_written {
                last_written_us.saturating_add(16_667)
            } else {
                0
            };
            *pts_offset_us = base;
            base
        }
    };
    *last_written_us = rel_us;
    *has_written = true;
    rel_us
}

fn write_peer_au(peer: &mut PeerEntry, pts_us: u64, now: Instant, data: Arc<[u8]>) {
    let rel_us = next_peer_pts_us(
        &mut peer.pts_origin_us,
        &mut peer.pts_offset_us,
        &mut peer.last_written_us,
        &mut peer.has_written,
        pts_us,
    );
    if let Some(writer) = peer.rtc.writer(peer.video_mid) {
        let _ = writer.write(peer.h264_pt, now, MediaTime::from_micros(rel_us), data);
    }
}

fn drain_peer(
    peer: &mut PeerEntry,
    sockets: &[SocketSlot],
    last_keyframe_req: &mut Option<Instant>,
    control_tx: &mpsc::Sender<VideoControlEvent>,
) -> Option<Instant> {
    let mut ticks = 0usize;
    loop {
        if !peer.rtc.is_alive() {
            return None;
        }
        match peer.rtc.poll_output() {
            Ok(Output::Timeout(t)) => {
                // Drain immediate pacer/RTP timeouts in the same turn instead of
                // bouncing through the 1ms+ OS sleep clamping in WhepHub::run.
                let now = Instant::now();
                if t <= now && ticks < 256 {
                    ticks += 1;
                    if peer.rtc.handle_input(str0m::Input::Timeout(now)).is_err() {
                        peer.rtc.disconnect();
                        return None;
                    }
                    continue;
                }
                return Some(t);
            }
            Ok(Output::Transmit(tx)) => {
                send_datagram(sockets, &tx.source, tx.destination, &tx.contents);
            }
            Ok(Output::Event(ev)) => match ev {
                Event::Connected => {
                    peer.connected = true;
                    peer.sent_keyframe = false;
                    maybe_request_keyframe(last_keyframe_req, control_tx, "peer_connected");
                }
                Event::IceConnectionStateChange(IceConnectionState::Disconnected) => {
                    peer.rtc.disconnect();
                    return None;
                }
                Event::Closed => {
                    peer.rtc.disconnect();
                    return None;
                }
                Event::KeyframeRequest(_) => {
                    maybe_request_keyframe(last_keyframe_req, control_tx, "pli");
                }
                Event::EgressBitrateEstimate(kind) => {
                    let bitrate = match kind {
                        BweKind::Twcc { estimate, .. } | BweKind::Remb { estimate, .. } => estimate,
                        _ => Bitrate::INFINITY,
                    };
                    if bitrate.is_valid() {
                        let kbps = (bitrate.as_u64() / 1000).clamp(
                            u64::from(BWE_MIN_KBPS),
                            u64::from(BWE_MAX_KBPS),
                        ) as u32;
                        peer.bwe_kbps = Some(kbps);
                    }
                }
                _ => {}
            },
            Err(_) => {
                peer.rtc.disconnect();
                return None;
            }
        }
    }
}

fn send_datagram(sockets: &[SocketSlot], source: &SocketAddr, dest: SocketAddr, bytes: &[u8]) {
    if let Some(slot) = sockets.iter().find(|s| s.local_addr == *source) {
        let _ = slot.socket.try_send_to(bytes, dest);
        return;
    }
    if let Some(slot) = sockets.iter().find(|s| s.local_addr.ip() == source.ip()) {
        let _ = slot.socket.try_send_to(bytes, dest);
        return;
    }
    if let Some(slot) = sockets.first() {
        let _ = slot.socket.try_send_to(bytes, dest);
    }
}

fn maybe_request_keyframe(
    last_req: &mut Option<Instant>,
    control_tx: &mpsc::Sender<VideoControlEvent>,
    reason: &str,
) {
    let now = Instant::now();
    if let Some(prev) = *last_req {
        if now.saturating_duration_since(prev) < KEYFRAME_MIN_INTERVAL {
            return;
        }
    }
    *last_req = Some(now);
    let _ = control_tx.try_send(VideoControlEvent {
        force_keyframe: true,
        target_bitrate_kbps: 0,
        reason: reason.to_owned(),
    });
}

fn find_sending_video_mid(answer_sdp: &str, rtc: &Rtc) -> Option<Mid> {
    let mut in_video = false;
    let mut current_mid: Option<Mid> = None;
    for raw in answer_sdp.lines() {
        let line = raw.trim();
        if let Some(rest) = line.strip_prefix("m=") {
            if let Some(mid) = current_mid.take() {
                if let Some(m) = rtc.media(mid) {
                    if m.kind() == MediaKind::Video && !m.disabled() && m.direction().is_sending() {
                        return Some(mid);
                    }
                }
            }
            let mut parts = rest.split_whitespace();
            let kind = parts.next().unwrap_or("");
            let port = parts.next().unwrap_or("0");
            in_video = kind == "video" && port != "0";
        } else if in_video {
            if let Some(mid_str) = line.strip_prefix("a=mid:") {
                current_mid = Some(Mid::from(mid_str.trim()));
            }
        }
    }
    if let Some(mid) = current_mid {
        if let Some(m) = rtc.media(mid) {
            if m.kind() == MediaKind::Video && !m.disabled() && m.direction().is_sending() {
                return Some(mid);
            }
        }
    }
    None
}

fn etag_matches(expected: &str, header: Option<&str>) -> bool {
    let Some(raw) = header else {
        return true;
    };
    let trimmed = raw.trim();
    if trimmed.is_empty() || trimmed == "*" {
        return true;
    }
    trimmed.trim_matches('"') == expected
}

#[cfg(test)]
mod tests {
    use super::next_peer_pts_us;

    // WebRTC peer RTP timestamps must keep advancing smoothly after a long-uptime camera restart.
    #[test]
    fn pts_advances_after_restart() {
        let mut origin: Option<u64> = None;
        let mut offset: u64 = 0;
        let mut last_written: u64 = 0;
        let mut has_written = false;

        // Generation 1 streams for 120 seconds (3601 frames at 30 fps).
        let gen1_start = 5_000_000u64;
        let step = 33_333u64;
        let mut prev =
            next_peer_pts_us(&mut origin, &mut offset, &mut last_written, &mut has_written, gen1_start);
        assert_eq!(prev, 0);
        for i in 1..=3600u64 {
            let rel = next_peer_pts_us(
                &mut origin,
                &mut offset,
                &mut last_written,
                &mut has_written,
                gen1_start + i * step,
            );
            assert_eq!(rel - prev, step);
            prev = rel;
        }
        assert_eq!(last_written, 3600 * step);

        // Duplicate/backward PTS must advance by at least 1 ms (90 ticks at 90 kHz).
        let dup = next_peer_pts_us(
            &mut origin,
            &mut offset,
            &mut last_written,
            &mut has_written,
            gen1_start + 3600 * step,
        );
        assert!((dup * 90) / 1_000 > (prev * 90) / 1_000);

        // Camera restarts with a new generation and PTS resetting to 0.
        origin = None;
        let gen2_f1 =
            next_peer_pts_us(&mut origin, &mut offset, &mut last_written, &mut has_written, 0);
        assert_eq!(gen2_f1, dup + 16_667);
        let gen2_f2 =
            next_peer_pts_us(&mut origin, &mut offset, &mut last_written, &mut has_written, step);
        assert_eq!(gen2_f2 - gen2_f1, step);
        let gen2_f3 = next_peer_pts_us(
            &mut origin,
            &mut offset,
            &mut last_written,
            &mut has_written,
            2 * step,
        );
        assert_eq!(gen2_f3 - gen2_f2, step);

        // A second restart continues monotonically from the cumulative offset.
        origin = None;
        let gen3_f1 = next_peer_pts_us(
            &mut origin,
            &mut offset,
            &mut last_written,
            &mut has_written,
            100_000,
        );
        assert_eq!(gen3_f1, gen2_f3 + 16_667);
        let gen3_f2 = next_peer_pts_us(
            &mut origin,
            &mut offset,
            &mut last_written,
            &mut has_written,
            100_000 + step,
        );
        assert_eq!(gen3_f2 - gen3_f1, step);
    }
}
