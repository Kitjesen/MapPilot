use std::net::UdpSocket;
use std::time::{Duration, Instant};

use str0m::media::{Direction, KeyframeRequestKind, MediaKind};
use str0m::net::{Protocol, Receive};
use str0m::{Candidate, Event, Input, Output, Rtc, RtcConfig};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::{mpsc, watch};

use lingtu_whep::annexb::AccessUnitCache;
use lingtu_whep::http::{serve_whep_http, HttpConfig};
use lingtu_whep::hub::{spawn_whep_hub, HubConfig, VideoFrameInput};
use lingtu_whep::status::STATUS_SCHEMA_VERSION;

fn sample_sps_pps_idr(idr_byte: u8) -> Vec<u8> {
    let mut out = Vec::new();
    // Minimal H.264 Baseline SPS (NAL 7), PPS (NAL 8), IDR slice (NAL 5)
    out.extend_from_slice(&[0, 0, 0, 1, 0x67, 0x42, 0xe0, 0x1f, 0xda, 0x02, 0x80, 0xf6, 0x40]);
    out.extend_from_slice(&[0, 0, 0, 1, 0x68, 0xce, 0x3c, 0x80]);
    out.extend_from_slice(&[0, 0, 0, 1, 0x65, 0x88, 0x84, 0x21, idr_byte, 0xaa, 0xbb]);
    out
}

fn sample_non_idr(seq_byte: u8) -> Vec<u8> {
    vec![0, 0, 0, 1, 0x41, 0x9a, seq_byte, 0x01, 0x02, 0x03]
}

async fn http_exchange(addr: &str, raw_req: &str) -> (u16, String, Vec<u8>) {
    let mut stream = TcpStream::connect(addr).await.expect("connect test http");
    stream.write_all(raw_req.as_bytes()).await.expect("write req");
    let mut buf = Vec::new();
    stream.read_to_end(&mut buf).await.expect("read resp");

    let text = String::from_utf8_lossy(&buf);
    let (head, body_bytes) = if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
        (
            String::from_utf8_lossy(&buf[..pos]).into_owned(),
            buf[pos + 4..].to_vec(),
        )
    } else {
        (text.into_owned(), Vec::new())
    };
    let status_code = head
        .lines()
        .next()
        .and_then(|line| line.split_whitespace().nth(1))
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(0);
    (status_code, head, body_bytes)
}

fn build_client_h264_offer() -> (
    Rtc,
    str0m::change::SdpPendingOffer,
    str0m::media::Mid,
    UdpSocket,
    String,
) {
    let udp = UdpSocket::bind("127.0.0.1:0").expect("bind client udp");
    udp.set_nonblocking(true).expect("nonblocking client udp");
    let local_addr = udp.local_addr().unwrap();

    let mut rtc = RtcConfig::new()
        .clear_codecs()
        .enable_h264(true)
        .build(Instant::now());
    rtc.add_local_candidate(Candidate::host(local_addr, "udp").unwrap());
    let mut changes = rtc.sdp_api();
    let mid = changes.add_media(MediaKind::Video, Direction::RecvOnly, None, None, None);
    let (offer, pending) = changes.apply().expect("offer");
    let offer_sdp = offer.to_sdp_string();
    (rtc, pending, mid, udp, offer_sdp)
}

#[test]
fn annexb_cache_prepends_param_sets_and_resets_across_generations() {
    let mut cache = AccessUnitCache::default();
    let sps_pps_idr = sample_sps_pps_idr(0x11);
    let (norm1, key1) = cache.prepare_frame(1, 1, 640, 480, false, &sps_pps_idr);
    assert!(key1);
    assert_eq!(norm1, sps_pps_idr);
    assert!(cache.has_param_sets());

    // Bare IDR without SPS/PPS inherits cached parameter sets.
    let bare_idr = vec![0, 0, 0, 1, 0x65, 0x88, 0x99];
    let (norm2, key2) = cache.prepare_frame(1, 2, 640, 480, false, &bare_idr);
    assert!(key2);
    assert!(norm2.len() > bare_idr.len());
    assert!(cache.cached_keyframe().is_some());

    // Generation bump resets cached SPS/PPS cleanly.
    let (_, key3) = cache.prepare_frame(2, 1, 640, 480, false, &sample_non_idr(5));
    assert!(!key3);
    assert!(!cache.has_param_sets());
    assert!(cache.cached_keyframe().is_none());
}

#[tokio::test]
async fn http_whep_lifecycle_and_status_file() {
    let tmp = std::env::temp_dir().join(format!("whep_status_{}.json", std::process::id()));
    let _ = std::fs::remove_file(&tmp);

    let listener = TcpListener::bind("127.0.0.1:0").await.expect("bind http");
    let http_addr = listener.local_addr().unwrap().to_string();
    let endpoint_url = format!("http://{http_addr}/whep/endpoint");

    let (frame_tx, frame_rx) = mpsc::channel(16);
    let (control_tx, mut control_rx) = mpsc::channel(16);
    let cfg = HubConfig {
        bind_ips: vec!["127.0.0.1".to_owned()],
        public_ip: None,
        preferred_udp_port: None,
        endpoint_url: endpoint_url.clone(),
        status_file: Some(tmp.clone()),
        initial_bitrate_kbps: 2000,
    };
    let (hub, hub_task) = spawn_whep_hub(cfg, frame_rx, control_tx).expect("hub");
    let (shutdown_tx, shutdown_rx) = watch::channel(false);
    let http_task = tokio::spawn(serve_whep_http(
        listener,
        hub.clone(),
        HttpConfig::default(),
        shutdown_rx,
    ));

    // Feed an initial keyframe so status goes ready=true.
    frame_tx
        .send(VideoFrameInput {
            width: 640,
            height: 480,
            sequence: 1,
            generation: 1,
            pts_us: 0,
            is_keyframe: true,
            bitrate_kbps: 2000,
            encoder: "test_enc".to_owned(),
            data: sample_sps_pps_idr(0x12),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;

    let (opt_code, opt_head, _) =
        http_exchange(&http_addr, "OPTIONS /whep/endpoint HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
            .await;
    assert_eq!(opt_code, 204);
    assert!(opt_head.to_ascii_lowercase().contains("accept-post: application/sdp"));

    let (_rtc, _pending, _mid, _udp, offer_sdp) = build_client_h264_offer();
    let post_req = format!(
        "POST /whep/endpoint HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/sdp\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
        offer_sdp.len(),
        offer_sdp
    );
    let (post_code, post_head, post_body) = http_exchange(&http_addr, &post_req).await;
    assert_eq!(post_code, 201, "POST failed: {post_head}");
    let answer_sdp = String::from_utf8(post_body).unwrap();
    assert!(answer_sdp.contains("m=video"));
    assert!(answer_sdp.contains("H264"));

    let location = post_head
        .lines()
        .find_map(|l| {
            let (k, v) = l.split_once(':')?;
            k.eq_ignore_ascii_case("location").then(|| v.trim().to_owned())
        })
        .expect("Location header");
    let etag = post_head
        .lines()
        .find_map(|l| {
            let (k, v) = l.split_once(':')?;
            k.eq_ignore_ascii_case("etag").then(|| v.trim().to_owned())
        })
        .expect("ETag header");

    let ctrl = tokio::time::timeout(Duration::from_secs(1), control_rx.recv())
        .await
        .expect("join control event")
        .unwrap();
    assert!(ctrl.force_keyframe);
    assert_eq!(ctrl.reason, "whep_join");

    // Trickle ICE PATCH
    let frag = "candidate:1 1 udp 2113929471 127.0.0.1 55555 typ host\r\n";
    let patch_req = format!(
        "PATCH {location} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/trickle-ice-sdpfrag\r\nIf-Match: {etag}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
        frag.len(),
        frag
    );
    let (patch_code, _, _) = http_exchange(&http_addr, &patch_req).await;
    assert_eq!(patch_code, 204);

    // Status file reflects active consumer + ready=true + str0m backend
    let status_text = std::fs::read_to_string(&tmp).expect("read status json");
    let parsed: serde_json::Value = serde_json::from_str(&status_text).unwrap();
    assert_eq!(parsed["schema_version"], STATUS_SCHEMA_VERSION);
    assert_eq!(parsed["ready"], true);
    assert_eq!(parsed["source_fresh"], true);
    assert_eq!(parsed["backend"], "str0m");
    assert_eq!(parsed["encoder"], "test_enc");
    assert_eq!(parsed["active_consumers"], 1);
    assert_eq!(parsed["endpoint"], endpoint_url);

    // DELETE cleans up consumer
    let del_req = format!(
        "DELETE {location} HTTP/1.1\r\nHost: localhost\r\nIf-Match: {etag}\r\nConnection: close\r\n\r\n"
    );
    let (del_code, _, _) = http_exchange(&http_addr, &del_req).await;
    assert_eq!(del_code, 200);
    assert_eq!(hub.status().active_consumers, 0);

    let _ = shutdown_tx.send(true);
    hub.shutdown().await;
    let _ = http_task.await;
    let _ = hub_task.await;
    let _ = std::fs::remove_file(&tmp);
}

#[tokio::test]
async fn webrtc_loopback_streams_h264_handles_pli_and_generation_jump() {
    let (frame_tx, frame_rx) = mpsc::channel(32);
    let (control_tx, mut control_rx) = mpsc::channel(32);
    let cfg = HubConfig {
        bind_ips: vec!["127.0.0.1".to_owned()],
        public_ip: None,
        preferred_udp_port: None,
        endpoint_url: "http://127.0.0.1:9090/whep/endpoint".to_owned(),
        status_file: None,
        initial_bitrate_kbps: 2000,
    };
    let (hub, hub_task) = spawn_whep_hub(cfg, frame_rx, control_tx).expect("hub");

    let (mut client, pending, rx_mid, client_udp, offer_sdp) = build_client_h264_offer();
    let created = hub.create_session(offer_sdp).await.expect("create session");
    let answer = str0m::change::SdpAnswer::from_sdp_string(&created.answer_sdp).expect("answer");
    client
        .sdp_api()
        .accept_answer(pending, answer)
        .expect("accept answer");

    let client_local = client_udp.local_addr().unwrap();
    let mut connected_at: Option<Instant> = None;
    let mut received_frames = 0usize;
    let mut pli_sent = false;
    let mut saw_pli_control = false;
    let mut seq = 1u64;
    let mut generation = 1u64;
    let mut pts_us = 0u64;
    let mut last_feed = Instant::now();
    let deadline = Instant::now() + Duration::from_secs(6);
    let mut buf = [0u8; 2048];

    while Instant::now() < deadline && (!saw_pli_control || received_frames < 15) {
        while let Ok(ev) = control_rx.try_recv() {
            if ev.reason == "pli" && ev.force_keyframe {
                saw_pli_control = true;
            }
        }

        // Drive client str0m outputs
        let mut _next_timeout;
        loop {
            match client.poll_output().expect("client poll") {
                Output::Timeout(t) => {
                    _next_timeout = t;
                    break;
                }
                Output::Transmit(tx) => {
                    let _ = client_udp.send_to(&tx.contents, tx.destination);
                }
                Output::Event(Event::Connected) => {
                    if connected_at.is_none() {
                        connected_at = Some(Instant::now());
                    }
                }
                Output::Event(Event::MediaData(data)) => {
                    assert!(!data.data.is_empty());
                    received_frames += 1;
                    if received_frames == 3 {
                        // Simulate camera generation restart with pts resetting to 0
                        generation = 2;
                        pts_us = 0;
                    }
                }
                Output::Event(_) => {}
            }
        }

        if let Some(conn_ts) = connected_at {
            if !pli_sent && received_frames >= 5 && conn_ts.elapsed() >= Duration::from_millis(320) {
                if let Some(mut writer) = client.writer(rx_mid) {
                    if writer
                        .request_keyframe(None, KeyframeRequestKind::Pli)
                        .is_ok()
                    {
                        pli_sent = true;
                    }
                }
            }
        }

        // Read UDP packets on client socket
        loop {
            match client_udp.recv_from(&mut buf) {
                Ok((n, src)) => {
                    if let Ok(contents) = buf[..n].try_into() {
                        let input = Input::Receive(
                            Instant::now(),
                            Receive {
                                proto: Protocol::Udp,
                                source: src,
                                destination: client_local,
                                contents,
                            },
                        );
                        let _ = client.handle_input(input);
                    }
                }
                Err(_) => break,
            }
        }

        if connected_at.is_some() && last_feed.elapsed() >= Duration::from_millis(20) {
            last_feed = Instant::now();
            let is_idr = seq == 1 || pts_us == 0;
            let payload = if is_idr {
                sample_sps_pps_idr((seq & 0xff) as u8)
            } else {
                sample_non_idr((seq & 0xff) as u8)
            };
            let _ = frame_tx
                .send(VideoFrameInput {
                    width: 640,
                    height: 480,
                    sequence: seq,
                    generation,
                    pts_us,
                    is_keyframe: is_idr,
                    bitrate_kbps: 2000,
                    encoder: "loopback_test".to_owned(),
                    data: payload,
                })
                .await;
            seq += 1;
            pts_us += 33_333;
        }

        tokio::time::sleep(Duration::from_millis(5)).await;
        let _ = client.handle_input(Input::Timeout(Instant::now()));
    }

    assert!(connected_at.is_some(), "DTLS/ICE never connected");
    assert!(pli_sent, "client never sent PLI");
    assert!(received_frames >= 6, "received only {received_frames} H264 frames");
    assert!(saw_pli_control, "PLI control command not emitted");

    hub.shutdown().await;
    let _ = hub_task.await;
}
