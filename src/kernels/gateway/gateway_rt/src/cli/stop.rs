use anyhow::{bail, ensure, Context, Result};
use lingtu_nav_client::client::now_boottime_ns;
use serde_json::Value;
use std::{
    env, fs,
    process::Command,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

fn confirmed(v: &Value, id: &str, now: f64) -> bool {
    let fresh = match v["boottime_ns"].as_u64().filter(|&bt| bt > 0) {
        Some(bt) => {
            let age_s = (now_boottime_ns() as i128 - bt as i128) as f64 * 1e-9;
            (-0.05..=1.0).contains(&age_s)
        }
        None => v["stamp_s"]
            .as_f64()
            .is_some_and(|stamp| (-0.5..=1.0).contains(&(now - stamp))),
    };
    fresh
        && v["motion_stop_evidence"]["request_id"] == id
        && v["motion_stop_evidence"]["state"]
            .as_str()
            .is_some_and(|s| s.eq_ignore_ascii_case("confirmed"))
}

pub fn stop_motion() -> Result<()> {
    let id = format!("stack-down-{}", uuid::Uuid::new_v4().simple());
    let mut cmd = Command::new(
        env::var_os("LINGTU_NAV_CONTROL_BIN")
            .unwrap_or_else(|| "/opt/lingtu/current/bin/lingtu_nav_control".into()),
    );
    cmd.args([
        "stop",
        "persistent_stack_down",
        "--timeout-ms",
        "5000",
        "--request-id",
        &id,
    ]);
    if let Ok(domain) = env::var("LINGTU_DDS_DOMAIN_ID") {
        cmd.args(["--domain-id", &domain]);
    }
    let mut child = cmd
        .stdout(std::process::Stdio::null())
        .spawn()
        .context("requesting native navigation stop")?;
    let deadline = Instant::now() + Duration::from_secs(10);
    let exit = loop {
        if let Some(code) = child.try_wait()? {
            break code;
        }
        if Instant::now() >= deadline {
            child.kill()?;
            child.wait()?;
            bail!("native stop timed out; services left running");
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    ensure!(exit.success(), "native navigation stop failed: {exit}");
    let path = env::var_os("LINGTU_NAV_STATUS_FILE")
        .unwrap_or_else(|| "/dev/shm/lingtu/nav_endpoint_status.json".into());
    let timeout: f64 = env::var("LINGTU_STOP_CONFIRM_TIMEOUT_S")
        .unwrap_or_else(|_| "3".into())
        .parse()?;
    let deadline = Instant::now() + Duration::try_from_secs_f64(timeout)?;
    loop {
        if let Some(v) = fs::read(&path)
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
        {
            if confirmed(
                &v,
                &id,
                SystemTime::now().duration_since(UNIX_EPOCH)?.as_secs_f64(),
            ) {
                return Ok(());
            }
        }
        if Instant::now() >= deadline {
            bail!("no fresh confirmed zero-speed evidence for {id}; services left running");
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    #[test]
    fn matched_stop_evidence() {
        let v = json!({"stamp_s":10,"motion_stop_evidence":{"request_id":"a","state":"CONFIRMED"}});
        assert!(confirmed(&v, "a", 10.5));
        assert!(!confirmed(&v, "b", 10.5));
        assert!(!confirmed(&v, "a", 12.0));
    }
}
