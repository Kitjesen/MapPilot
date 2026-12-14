use anyhow::{bail, ensure, Context, Result};
use serde_json::{json, Value};
use std::{env, fs, path::PathBuf};

pub const HELP: &str = "Usage: lingtu up [--profile standard|camera|semantic] [--robot MODEL]
       lingtu mode MODE [--map NAME] [--initial-pose X Y [Z] YAW] [--avoid|--no-avoid] [--reset-map] [--mapless]
       lingtu status
       lingtu down
       lingtu catalog <install-services|install-modes|install-unit|retired-units|resolve-batch> ...
       lingtu platform-overrides [--systemd-dir DIR] [--voice-env FILE] [--pin-rt-irqs] [UNIT...]
       lingtu robot-info [--robot MODEL] [--repo PATH] [--format defaults|backend|go2-net|json]
       lingtu build-scripts PRODUCT [--profile NAME] [--camera-driver DRIVER] [--repo PATH]
       lingtu prepare-profile ROBOT PROFILE [--directory DIR] [--repo PATH]
       lingtu gen-settings <settings-dir> <output-hpp>
       lingtu release-version <metadata.json>
       lingtu hash-manifest --root DIR --out FILE [--jobs N] <targets...>
       lingtu verify-release --root DIR [--manifest REL] [--jobs N]
Options: --gateway HTTP_URL  --env real  --state-dir PATH  --dry-run (up/down)  --json
Modes: teleop, teleop_avoid, map, nav, explore";

pub fn env_file(path: &std::path::Path, key: &str) -> Result<Option<String>> {
    let text = match fs::read_to_string(path) {
        Ok(s) => s,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(e).with_context(|| path.display().to_string()),
    };
    Ok(text
        .lines()
        .filter_map(|line| {
            let line = line.trim().strip_prefix("export ").unwrap_or(line.trim());
            let (k, v) = line.split_once('=')?;
            if k.trim() != key {
                return None;
            }
            let v = v.trim();
            Some(
                v.strip_prefix('"')
                    .and_then(|s| s.strip_suffix('"'))
                    .or_else(|| v.strip_prefix('\'').and_then(|s| s.strip_suffix('\'')))
                    .unwrap_or(v)
                    .to_owned(),
            )
        })
        .last())
}

pub struct Args {
    pub action: String,
    pub target: String,
    pub profile: String,
    pub implementation: Option<String>,
    pub robot: Option<String>,
    pub gateway: String,
    pub env: String,
    pub state: PathBuf,
    pub session: PathBuf,
    pub current: PathBuf,
    pub plans: PathBuf,
    pub root: PathBuf,
    pub dry: bool,
    pub body: Value,
}

fn setting(name: &str) -> Option<String> {
    env::var(name).ok().filter(|s| !s.is_empty())
}

/// Resolve the LingTu repository or installed release root directory.
pub fn default_repo_root() -> PathBuf {
    setting("LINGTU_REPO").map(PathBuf::from).unwrap_or_else(|| {
        if cfg!(target_os = "linux")
            && std::path::Path::new("/opt/lingtu/current/config/system").is_dir()
        {
            "/opt/lingtu/current".into()
        } else {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../..")
        }
    })
}

impl Args {
    pub fn parse(words: Vec<String>) -> Result<Self> {
        let session =
            PathBuf::from(setting("LINGTU_SESSION_ROOT").unwrap_or_else(|| "/run/lingtu".into()));
        let mut a = Self {
            action: String::new(),
            target: String::new(),
            profile: setting("LINGTU_PROFILE").unwrap_or_else(|| "standard".into()),
            implementation: setting("LINGTU_GATEWAY_IMPL"),
            robot: setting("LINGTU_ROBOT"),
            gateway: setting("GW").unwrap_or_else(|| "http://127.0.0.1:5050".into()),
            env: setting("LINGTU_ENV").unwrap_or_else(|| "real".into()),
            state: session.clone(),
            current: PathBuf::new(),
            plans: setting("LINGTU_PLANS_DIR")
                .map_or_else(|| "/etc/lingtu/plans".into(), Into::into),
            session,
            root: default_repo_root(),
            dry: false,
            body: json!({"reason":"cli_mode_switch"}),
        };
        let mut it = words.into_iter().peekable();
        while let Some(arg) = it.next() {
            let (flag, inline) = arg
                .split_once('=')
                .map_or((arg.as_str(), None), |(k, v)| (k, Some(v)));
            let mut next = || {
                inline
                    .map(str::to_owned)
                    .or_else(|| it.next().filter(|v| !v.starts_with("--")))
                    .with_context(|| format!("{flag} requires a value"))
            };
            match flag {
                "--profile" => a.profile = next()?,
                "--gateway-impl" => a.implementation = Some(next()?),
                "--robot" => a.robot = Some(next()?),
                "--env" => a.env = next()?,
                "--gateway" => a.gateway = next()?,
                "--state-dir" => a.state = next()?.into(),
                "--map" => a.body["map_name"] = json!(next()?.trim()),
                "--initial-pose" => {
                    let mut coords = vec![next()?.parse::<f64>()?];
                    while it.peek().is_some_and(|s| s.parse::<f64>().is_ok()) {
                        coords.push(it.next().unwrap().parse()?);
                    }
                    ensure!(
                        matches!(coords.len(), 3 | 4) && coords.iter().all(|v| v.is_finite()),
                        "initial pose needs 3 or 4 finite coordinates"
                    );
                    a.body["initial_pose"] = if coords.len() == 3 {
                        json!({"x":coords[0],"y":coords[1],"yaw":coords[2]})
                    } else {
                        json!(coords)
                    };
                }
                _ if inline.is_some() => bail!("invalid argument {arg}"),
                "--avoid" | "--no-avoid" => {
                    ensure!(
                        a.body["teleop_avoid"].is_null(),
                        "conflicting avoidance flags"
                    );
                    a.body["teleop_avoid"] = json!(flag == "--avoid");
                }
                "--mapless" => a.body["allow_mapless"] = json!(true),
                "--reset-map" => a.body["reset_map"] = json!(true),
                "--dry-run" => a.dry = true,
                "--json" => (),
                _ if flag.starts_with('-') => bail!("unknown option {flag}"),
                _ if a.action.is_empty() => a.action = arg,
                _ if a.target.is_empty() => a.target = arg,
                _ => bail!("unexpected argument {arg}"),
            }
        }
        ensure!(
            matches!(a.env.as_str(), "real" | "sim"),
            "unknown environment"
        );
        ensure!(
            matches!(a.action.as_str(), "up" | "mode" | "status" | "down"),
            "{HELP}"
        );
        ensure!(
            a.action == "mode" || a.target.is_empty(),
            "unexpected target mode"
        );
        if a.action == "mode" {
            ensure!(!a.dry, "mode does not support --dry-run");
            a.target = a.target.trim().to_lowercase();
            ensure!(
                matches!(
                    a.target.as_str(),
                    "teleop" | "teleop_avoid" | "map" | "nav" | "explore"
                ),
                "mode requires a valid target"
            );
            a.body["mode"] = json!(a.target);
        }
        if a.action == "up" {
            ensure!(
                matches!(a.profile.as_str(), "standard" | "camera" | "semantic"),
                "unknown profile"
            );
            ensure!(
                matches!(a.implementation.as_deref(), None | Some("python" | "rust")),
                "invalid gateway implementation"
            );
        }
        a.current = env::var_os("LINGTU_CURRENT_FILE")
            .map_or_else(|| a.state.join("current.json"), Into::into);
        Ok(a)
    }

    pub fn config(&self, group: &str, name: &str) -> Result<Value> {
        let path = self
            .root
            .join("config/system")
            .join(group)
            .join(format!("{name}.yaml"));
        let v: Value =
            serde_yaml::from_slice(&fs::read(&path).with_context(|| path.display().to_string())?)?;
        ensure!(
            v["name"] == name,
            "configuration name mismatch in {}",
            path.display()
        );
        Ok(v)
    }
}
