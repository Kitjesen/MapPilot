//! Pure-Rust read-only live Zenoh bus observer (`lingtu_dds_observer`).

use std::env;
use std::fmt::Write as _;
use std::process::ExitCode;
use std::thread;
use std::time::{Duration, Instant};

use lingtu_recording_cli::{find_topic_contract, json_escape, DEFAULT_RECORDING_TOPICS};
use lingtu_zenoh_bus::generated::topics::TopicContract;
use lingtu_zenoh_bus::{BusSession, BusSubscriber};

pub fn run_cli() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let mut domain_id = 0i32;
    let mut interval_ms = 500u64;
    let mut seconds = 0.0f64;
    let mut topics: Vec<String> = Vec::new();

    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            if *idx + 1 >= args.len() {
                return Err(format!("missing value for {a}"));
            }
            *idx += 1;
            Ok(args[*idx].clone())
        };
        let res: Result<(), String> = match a {
            "-h" | "--help" => {
                println!("usage: lingtu_dds_observer [--domain N] [--interval-ms N] [--seconds N] [--topic TOPIC ...]");
                return ExitCode::SUCCESS;
            }
            "--domain" => next(&mut i).and_then(|v| {
                domain_id = v.parse().map_err(|_| "invalid --domain".to_owned())?;
                Ok(())
            }),
            "--interval-ms" => next(&mut i).and_then(|v| {
                interval_ms = v.parse().map_err(|_| "invalid --interval-ms".to_owned())?;
                Ok(())
            }),
            "--seconds" => next(&mut i).and_then(|v| {
                seconds = v.parse().map_err(|_| "invalid --seconds".to_owned())?;
                Ok(())
            }),
            "--topic" => next(&mut i).map(|v| topics.push(v)),
            other => Err(format!("unknown argument: {other}")),
        };
        if let Err(e) = res {
            eprintln!("lingtu_dds_observer: {e}");
            return ExitCode::from(2);
        }
        i += 1;
    }

    let contracts: Vec<&'static TopicContract> = if topics.is_empty() {
        DEFAULT_RECORDING_TOPICS
            .iter()
            .filter_map(|t| find_topic_contract(t))
            .collect()
    } else {
        match topics
            .iter()
            .map(|t| find_topic_contract(t).ok_or_else(|| format!("unknown topic: {t}")))
            .collect::<Result<Vec<_>, _>>()
        {
            Ok(c) => c,
            Err(e) => {
                eprintln!("lingtu_dds_observer: {e}");
                return ExitCode::from(2);
            }
        }
    };

    let session = match BusSession::open(domain_id, None) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("lingtu_dds_observer: {e}");
            return ExitCode::from(2);
        }
    };

    struct Stream {
        contract: &'static TopicContract,
        sub: BusSubscriber,
        total_samples: u64,
        total_bytes: u64,
        window_samples: u64,
        window_bytes: u64,
    }
    let mut streams: Vec<Stream> = Vec::with_capacity(contracts.len());
    for c in contracts {
        match session.declare_subscriber(c.wire_key, c.qos) {
            Ok(sub) => streams.push(Stream {
                contract: c,
                sub,
                total_samples: 0,
                total_bytes: 0,
                window_samples: 0,
                window_bytes: 0,
            }),
            Err(e) => {
                eprintln!("lingtu_dds_observer: {e}");
                return ExitCode::from(2);
            }
        }
    }

    let started = Instant::now();
    let mut last_tick = started;
    let tick = Duration::from_millis(interval_ms.max(50));
    loop {
        thread::sleep(Duration::from_millis(10));
        for st in &mut streams {
            while let Some(s) = st.sub.take() {
                let bytes_len = s.len() as u64;
                st.total_samples += 1;
                st.total_bytes += bytes_len;
                st.window_samples += 1;
                st.window_bytes += bytes_len;
            }
        }
        let now = Instant::now();
        if now.duration_since(last_tick) >= tick {
            let dt = now.duration_since(last_tick).as_secs_f64().max(1e-6);
            let mut line = format!("{{\"domain\":{domain_id},\"streams\":[");
            for (idx, st) in streams.iter_mut().enumerate() {
                if idx > 0 {
                    line.push(',');
                }
                let _ = write!(
                    line,
                    "{{\"topic\":{},\"samples\":{},\"bytes\":{},\"hz\":{:.2},\"bytes_per_s\":{:.1}}}",
                    json_escape(st.contract.topic),
                    st.total_samples,
                    st.total_bytes,
                    st.window_samples as f64 / dt,
                    st.window_bytes as f64 / dt
                );
                st.window_samples = 0;
                st.window_bytes = 0;
            }
            line.push_str("]}");
            println!("{line}");
            last_tick = now;
        }
        if seconds > 0.0 && now.duration_since(started).as_secs_f64() >= seconds {
            break;
        }
    }
    ExitCode::SUCCESS
}

#[allow(dead_code)]
fn main() -> ExitCode {
    run_cli()
}
