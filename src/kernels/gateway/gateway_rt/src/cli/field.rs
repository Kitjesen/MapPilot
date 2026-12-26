use super::{args::Args, gateway::Gateway};
use anyhow::{bail, ensure, Context, Result};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{collections::BTreeMap, fs, time::Duration};

const TARGET: &str = "lt-stack.target";
pub trait Runner {
    fn stop_motion(&self) -> Result<()>;
    fn active(&self, unit: &str) -> Result<bool>;
    fn active_batch(&self, units: &[String]) -> Result<Vec<bool>> {
        units.iter().map(|u| self.active(u)).collect()
    }
    fn change(&self, verb: &str, units: &[String]) -> Result<()>;
}
pub struct Systemctl;
impl Systemctl {
    fn run(&self, verb: &str, units: &[String]) -> Result<std::process::Output> {
        ensure!(
            cfg!(target_os = "linux"),
            "systemctl field operations require Linux"
        );
        Ok(std::process::Command::new("systemctl")
            .arg(verb)
            .args(units)
            .output()
            .context("running systemctl")?)
    }
}
impl Runner for Systemctl {
    fn stop_motion(&self) -> Result<()> {
        super::stop::stop_motion()
    }
    fn active(&self, unit: &str) -> Result<bool> {
        let out = self.run("is-active", &[unit.into()])?;
        match (
            out.status.code(),
            String::from_utf8_lossy(&out.stdout).trim(),
        ) {
            (Some(0), "active") => Ok(true),
            (Some(3 | 4), "inactive" | "failed" | "unknown") => Ok(false),
            _ => bail!(
                "cannot determine {unit} state: {} {}",
                String::from_utf8_lossy(&out.stdout),
                String::from_utf8_lossy(&out.stderr)
            ),
        }
    }
    fn active_batch(&self, units: &[String]) -> Result<Vec<bool>> {
        if units.is_empty() {
            return Ok(Vec::new());
        }
        let out = self.run("is-active", units)?;
        let stdout = String::from_utf8_lossy(&out.stdout);
        let lines: Vec<&str> = stdout.lines().map(str::trim).collect();
        if !matches!(out.status.code(), Some(0 | 3 | 4)) || lines.len() != units.len() {
            bail!(
                "cannot determine unit states ({}): {} {}",
                units.join(" "),
                stdout,
                String::from_utf8_lossy(&out.stderr)
            );
        }
        let mut states = Vec::with_capacity(units.len());
        for (unit, line) in units.iter().zip(lines) {
            match line {
                "active" => states.push(true),
                "inactive" | "failed" | "unknown" => states.push(false),
                other => bail!("cannot determine {unit} state: {other}"),
            }
        }
        Ok(states)
    }
    fn change(&self, verb: &str, units: &[String]) -> Result<()> {
        let out = self.run(verb, units)?;
        ensure!(
            out.status.success(),
            "systemctl {verb} {}: {}",
            units.join(" "),
            String::from_utf8_lossy(&out.stderr)
        );
        Ok(())
    }
}

#[derive(Deserialize)]
struct Profile {
    extends: Option<String>,
    default_mode: String,
    #[serde(default)]
    processes: Vec<String>,
    #[serde(default)]
    processes_add: Vec<String>,
    #[serde(default)]
    optional_processes_add: Vec<String>,
}
#[derive(Deserialize)]
struct Service {
    target: String,
    order: u32,
    #[serde(default)]
    provides: Vec<String>,
}
#[derive(Deserialize)]
struct Deployment {
    processes: BTreeMap<String, Service>,
    stop_before_start: Vec<String>,
    #[serde(default)]
    conflicts: Vec<String>,
}

pub struct Field<'a, R> {
    pub args: &'a Args,
    pub runner: &'a R,
    pub gw: Gateway,
}

impl<R: Runner> Field<'_, R> {
    fn units(&self, deploy: &Deployment) -> Result<(Vec<String>, Vec<String>)> {
        let mut roles = Vec::new();
        let mut optional = Vec::new();
        let mut parent = Some(self.args.profile.clone());
        let mut seen = Vec::new();
        while let Some(name) = parent {
            ensure!(
                matches!(name.as_str(), "standard" | "camera" | "semantic")
                    && !seen.contains(&name),
                "invalid profile inheritance: {name}"
            );
            let p: Profile = serde_json::from_value(self.args.config("profiles", &name)?)?;
            ensure!(
                p.default_mode == "teleop_avoid",
                "unsupported boot mode {}",
                p.default_mode
            );
            roles.extend(p.processes);
            roles.extend(p.processes_add);
            optional.extend(p.optional_processes_add);
            seen.push(name);
            parent = p.extends;
        }
        let mut services = Vec::new();
        for role in roles {
            let (owner, s) = deploy
                .processes
                .get_key_value(&role)
                .or_else(|| {
                    deploy
                        .processes
                        .iter()
                        .find(|(_, s)| s.provides.contains(&role))
                })
                .with_context(|| format!("no real process for {role}"))?;
            services.push((s.order, s.target.clone(), optional.contains(owner)));
        }
        services.sort();
        services.dedup();
        let (mut required, mut extras) = (Vec::new(), Vec::new());
        for (_, unit, opt) in services {
            if opt {
                extras.push(unit)
            } else {
                required.push(unit)
            }
        }
        Ok((required, extras))
    }

    fn write_session(&self) -> Result<Option<Value>> {
        let a = self.args;
        let mut record = None;
        let mut values = BTreeMap::<String, String>::new();
        let mut vars: Vec<(&str, String)> = vec![
            ("LINGTU_PROFILE", a.profile.clone()),
            ("LINGTU_MODE", "teleop_avoid".into()),
            ("LINGTU_ENV", "real".into()),
        ];
        if let Some(robot) = &a.robot {
            let (canon_robot, _) = super::robot::find_robot_yaml(&a.root, robot)?;
            let path = a
                .plans
                .join(&canon_robot)
                .join(&a.profile)
                .join("profile.json");
            let (plan, compiled_env) = if path.exists() {
                let bundle: Value = serde_json::from_slice(&fs::read(&path)?)?;
                let plan = bundle["plan"].clone();
                let identity = &plan["identity"];
                ensure!(
                    identity["schema"] == "lingtu.run_plan.v11"
                        && identity["env"] == "real"
                        && identity["product"] == "teleop_avoid"
                        && identity["robot"] == canon_robot.as_str()
                        && identity["product_variant"] == a.profile
                        && plan["launch"]["controller"] == "systemd",
                    "prepared RunPlan identity mismatch"
                );
                let env_map: BTreeMap<String, String> =
                    serde_json::from_value(bundle["environment"].clone())?;
                (plan, env_map)
            } else {
                super::profile::compile_profile(&a.root, &canon_robot, &a.profile)?
            };
            values = compiled_env;
            let id = format!("product-{}", uuid::Uuid::new_v4().simple());
            let state_dir = a.state.canonicalize()?;
            let plan_path = state_dir.join(format!("plan-{id}.json"));
            fs::write(&plan_path, serde_json::to_vec(&plan)?)?;
            values.insert("LINGTU_PRODUCT_SESSION_ID".into(), id.clone());
            values.insert("LINGTU_SESSION_ROOT".into(), state_dir.display().to_string());
            values.insert("LINGTU_RUN_PLAN".into(), plan_path.display().to_string());
            record = Some(
                json!({"schema_version":"lingtu.current.v1","env":"real","product":"teleop_avoid","product_variant":a.profile,"run_plan_path":plan_path,"product_session_id":id,"map_name":null,"committed_at":std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH)?.as_secs_f64()}),
            );
            vars.push(("LINGTU_ROBOT", canon_robot));
        }
        let imp = a.implementation.as_deref().unwrap_or("rust");
        vars.push(("LINGTU_GATEWAY_IMPL", imp.into()));
        if imp == "rust" {
            if a.profile == "semantic" {
                vars.push(("LINGTU_ENABLE_AGENT_SIDECAR", "1".into()));
                vars.push(("LINGTU_AGENT_UPSTREAM_URL", "http://127.0.0.1:5051".into()));
            } else {
                vars.push(("LINGTU_ENABLE_AGENT_SIDECAR", "0".into()));
            }
        }
        // Always forward operator glass/detector overrides even when using a cached profile.json.
        for key in [
            "LINGTU_GLASS_DEPTH_MODEL",
            "LINGTU_GLASS_MASK_MODEL",
            "LINGTU_GLASS_MASK_CLASS_IDS",
            "LINGTU_GLASS_DEPTH_MAX_SIDE",
            "LINGTU_GLASS_RECON_MIN_INTERVAL_S",
            "LINGTU_GLASS_OBSERVATION_ZENOH",
            "LINGTU_TRT_CACHE_DIR",
            "LINGTU_PERCEPTION_DETECTOR",
        ] {
            if let Ok(val) = std::env::var(key) {
                let trimmed = val.trim();
                if !trimmed.is_empty() {
                    vars.push((key, trimmed.to_owned()));
                }
            }
        }
        fs::create_dir_all(&a.session)?;
        let temp = a
            .session
            .join(format!(".session-{}.tmp", uuid::Uuid::new_v4()));
        values.extend(vars.into_iter().map(|(k, v)| (k.to_owned(), v)));
        let mut content = String::new();
        for (k, v) in values {
            ensure!(
                k.bytes()
                    .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')
                    && !v.contains(['\r', '\n', '\0']),
                "invalid session setting {k}"
            );
            let escaped = v.replace('\\', "\\\\").replace('"', "\\\"");
            content.push_str(&format!("{k}=\"{escaped}\"\n"));
        }
        fs::write(&temp, content)?;
        fs::rename(temp, a.session.join("session.env"))?;
        Ok(record)
    }

    async fn shutdown(&self, deploy: &Deployment) -> Result<()> {
        if self.runner.active("lt-nav.service")? {
            self.runner.stop_motion()?;
        }
        self.runner.change("stop", &[TARGET.into()])?;
        // PartOf handles an active target. Also clean up independently started units in one check.
        let active_flags = self.runner.active_batch(&deploy.stop_before_start)?;
        let mut active_units: Vec<String> = deploy
            .stop_before_start
            .iter()
            .zip(active_flags)
            .filter_map(|(u, active)| active.then(|| u.clone()))
            .collect();
        if !active_units.iter().any(|u| u == "lt-agent.service")
            && self.runner.active("lt-agent.service").unwrap_or(false)
        {
            active_units.push("lt-agent.service".into());
        }
        if !active_units.is_empty() {
            self.runner.change("stop", &active_units)?;
        }
        for path in [
            self.args.session.join("session.env"),
            self.args.current.clone(),
        ] {
            if let Err(e) = fs::remove_file(path) {
                if e.kind() != std::io::ErrorKind::NotFound {
                    return Err(e.into());
                }
            }
        }
        Ok(())
    }

    pub async fn apply(&self) -> Result<Value> {
        let a = self.args;
        let deploy: Deployment = serde_json::from_value(a.config("envs", "real")?)?;
        let up = a.action == "up";
        let (required, optional) = if up {
            self.units(&deploy)?
        } else {
            (vec![], vec![])
        };
        let mut report = json!({"ok":true,"action":a.action,"env":"real","status":"planned"});
        if up {
            report["profile"] = json!(a.profile);
            report["mode"] = json!("teleop_avoid");
            report["planned"] = json!(required);
            report["optional"] = json!(optional);
            report["product"] = json!("teleop_avoid");
            report["product_variant"] = json!(a.profile);
            report["robot"] = json!(a.robot);
            if let Some(imp) = &a.implementation {
                report["gateway_impl"] = json!(imp);
            }
        }
        if a.dry {
            return Ok(report);
        }
        ensure!(
            cfg!(target_os = "linux") || cfg!(test),
            "systemctl field operations require Linux"
        );
        fs::create_dir_all(&a.state)?;
        let lock = fs::OpenOptions::new()
            .create(true)
            .read(true)
            .write(true)
            .truncate(false)
            .open(a.state.join(".product-control.lock"))?;
        lock.try_lock()
            .context("could not acquire ProductControl lock")?;
        if a.current.try_exists()? {
            let record: Value = serde_json::from_slice(&fs::read(&a.current)?)?;
            ensure!(
                record["env"] == "real" && record["schema_version"] == "lingtu.current.v1",
                "state directory does not contain a real field session"
            );
            if let Some(robot) = &a.robot {
                let (canon_robot, _) = super::robot::find_robot_yaml(&a.root, robot)?;
                let path = record["run_plan_path"]
                    .as_str()
                    .context("current session has no RunPlan")?;
                let plan: Value = serde_json::from_slice(&fs::read(path)?)?;
                ensure!(
                    plan["identity"]["robot"] == canon_robot.as_str(),
                    "current session belongs to another robot"
                );
            }
        } else if !up {
            if let Some(robot) = &a.robot {
                let (canon_robot, _) = super::robot::find_robot_yaml(&a.root, robot)?;
                if let Some(owner) =
                    super::args::env_file(&a.session.join("session.env"), "LINGTU_ROBOT")?
                {
                    ensure!(owner == canon_robot, "current session belongs to another robot");
                }
            }
        }
        if up {
            // Do not replace calibration or an already running stack's session parameters.
            let stack_check = [TARGET.to_owned(), "lt-nav.service".to_owned()];
            let stack_active = self.runner.active_batch(&stack_check)?;
            ensure!(
                !stack_active[0] && !stack_active[1],
                "stack already running; use mode, or down before changing profile"
            );
            ensure!(
                !a.session.join("session.env").exists() && !a.current.try_exists()?,
                "existing session.env; run down before replacing the session"
            );
            let pre_units: Vec<String> = deploy
                .conflicts
                .iter()
                .chain(&required)
                .chain(&optional)
                .cloned()
                .collect();
            let pre_active = self.runner.active_batch(&pre_units)?;
            for (unit, active) in pre_units.iter().zip(pre_active) {
                ensure!(!active, "service already active outside stack: {unit}");
            }
            let record = self.write_session()?;
            let result: Result<()> = async {
                self.runner.change("start", &required)?;
                self.runner.change("start", &[TARGET.into()])?;
                for unit in &optional {
                    if let Err(err) = self
                        .runner
                        .change("start", std::slice::from_ref(unit))
                        .and_then(|()| {
                            ensure!(self.runner.active(unit)?, "service inactive");
                            Ok(())
                        })
                    {
                        report["degraded"][unit] = json!(err.to_string());
                    }
                }
                let imp = a.implementation.as_deref().unwrap_or("rust");
                if imp == "rust" && a.profile == "semantic" {
                    let sidecar = "lt-agent.service".to_owned();
                    if let Err(err) = self
                        .runner
                        .change("start", std::slice::from_ref(&sidecar))
                        .and_then(|()| {
                            ensure!(self.runner.active(&sidecar)?, "service inactive");
                            Ok(())
                        })
                    {
                        report["degraded"][&sidecar] = json!(err.to_string());
                    }
                }
                let deadline = tokio::time::Instant::now() + Duration::from_secs(120);
                loop {
                    match self.gw.call("health", None, 3).await {
                        Ok(_) => break,
                        Err(e) if tokio::time::Instant::now() >= deadline => {
                            return Err(
                                e.context("stack started but Gateway did not become healthy")
                            )
                        }
                        Err(_) => tokio::time::sleep(Duration::from_millis(200)).await,
                    }
                }
                let status = self.gw.call("status", None, 3).await?;
                if let Some(profile) = status["profile"].as_str() {
                    ensure!(profile == a.profile, "Gateway profile mismatch");
                }
                let mode = self.gw.call("mode", None, 3).await?;
                ensure!(
                    mode["mode"] == "teleop_avoid",
                    "Gateway is not in boot mode"
                );
                let req_active = self.runner.active_batch(&required)?;
                for (unit, active) in required.iter().zip(req_active) {
                    ensure!(active, "required service inactive: {unit}");
                }
                if let Some(record) = record {
                    let temp = a.current.with_extension("json.tmp");
                    fs::write(&temp, serde_json::to_vec_pretty(&record)?)?;
                    fs::rename(temp, &a.current)?;
                    report["product_session_id"] = record["product_session_id"].clone();
                }
                Ok(())
            }
            .await;
            if let Err(err) = result {
                if let Err(cleanup) = self.shutdown(&deploy).await {
                    bail!("{err:#}; shutdown incomplete: {cleanup:#}");
                }
                return Err(err);
            }
            report["status"] = json!("active");
        } else {
            self.shutdown(&deploy).await?;
            report["status"] = json!("stopped");
        }
        Ok(report)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    #[derive(Default)]
    struct Mock {
        calls: RefCell<Vec<String>>,
        confirmed: bool,
    }
    impl Runner for Mock {
        fn active(&self, unit: &str) -> Result<bool> {
            Ok(unit == "lt-nav.service")
        }
        fn stop_motion(&self) -> Result<()> {
            self.calls.borrow_mut().push("confirm".into());
            ensure!(self.confirmed, "stop unconfirmed");
            Ok(())
        }
        fn change(&self, verb: &str, units: &[String]) -> Result<()> {
            self.calls
                .borrow_mut()
                .push(format!("{verb} {}", units.join(" ")));
            Ok(())
        }
    }
    #[tokio::test]
    async fn shutdown_order() {
        for confirmed in [false, true] {
            let runner = Mock {
                confirmed,
                ..Mock::default()
            };
            let mut a = Args::parse(vec!["down".into()]).unwrap();
            a.session = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
            a.state = a.session.clone();
            a.current = a.state.join("current.json");
            let f = Field {
                args: &a,
                runner: &runner,
                gw: Gateway::new("http://localhost").unwrap(),
            };
            let d = Deployment {
                processes: BTreeMap::new(),
                stop_before_start: vec!["lt-nav.service".into()],
                conflicts: vec![],
            };
            assert_eq!(f.shutdown(&d).await.is_ok(), confirmed);
            let calls = runner.calls.borrow();
            if confirmed {
                assert_eq!(
                    calls.as_slice(),
                    ["confirm", "stop lt-stack.target", "stop lt-nav.service"]
                );
            } else {
                assert_eq!(calls.as_slice(), ["confirm"]);
            }
        }
    }
    #[tokio::test]
    async fn prepared_start() {
        use std::io::{BufRead, BufReader, Write};
        struct Units(RefCell<Vec<String>>);
        impl Runner for Units {
            fn active(&self, unit: &str) -> Result<bool> {
                Ok(self.0.borrow().iter().any(|v| v == unit))
            }
            fn change(&self, verb: &str, units: &[String]) -> Result<()> {
                assert_eq!(verb, "start");
                self.0.borrow_mut().extend_from_slice(units);
                Ok(())
            }
            fn stop_motion(&self) -> Result<()> {
                bail!("unexpected stop")
            }
        }
        let mut args = Args::parse(
            [
                "up",
                "--profile",
                "camera",
                "--robot",
                "unitree/go2",
                "--gateway-impl",
                "rust",
            ]
            .map(String::from)
            .to_vec(),
        )
        .unwrap();
        let tmp = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        args.state = tmp.clone();
        args.session = tmp.clone();
        args.current = tmp.join("current.json");
        args.plans = tmp.join("plans");
        let dir = args.plans.join("unitree/go2/camera");
        fs::create_dir_all(&dir).unwrap();
        let plan = json!({"identity":{"schema":"lingtu.run_plan.v11","env":"real","product":"teleop_avoid","product_variant":"camera","robot":"unitree/go2"},"launch":{"controller":"systemd"}});
        fs::write(
            dir.join("profile.json"),
            json!({"plan":plan,"environment":{"LINGTU_NAV_VEHICLE_WIDTH_M":"0.31"}}).to_string(),
        )
        .unwrap();
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}", listener.local_addr().unwrap());
        let server = std::thread::spawn(move || {
            for (route, reply) in [
                ("health", json!({"ok":true})),
                ("status", json!({"profile":"camera"})),
                ("mode", json!({"mode":"teleop_avoid"})),
            ] {
                let (mut conn, _) = listener.accept().unwrap();
                let mut line = String::new();
                let mut reader = BufReader::new(&conn);
                reader.read_line(&mut line).unwrap();
                assert_eq!(line, format!("GET /api/v1/{route} HTTP/1.1\r\n"));
                while line != "\r\n" {
                    line.clear();
                    assert_ne!(reader.read_line(&mut line).unwrap(), 0);
                }
                let data = reply.to_string();
                write!(
                    conn,
                    "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{data}",
                    data.len()
                )
                .unwrap();
            }
        });
        let runner = Units(RefCell::new(vec![]));
        let result = Field {
            args: &args,
            runner: &runner,
            gw: Gateway::new(&url).unwrap(),
        }
        .apply()
        .await
        .unwrap();
        server.join().unwrap();
        let record: Value = serde_json::from_slice(&fs::read(&args.current).unwrap()).unwrap();
        assert_eq!(record["product_session_id"], result["product_session_id"]);
        let snapshot: Value =
            serde_json::from_slice(&fs::read(record["run_plan_path"].as_str().unwrap()).unwrap())
                .unwrap();
        assert_eq!(snapshot, plan);
        let env = fs::read_to_string(tmp.join("session.env")).unwrap();
        assert!(
            env.contains("LINGTU_NAV_VEHICLE_WIDTH_M=\"0.31\"")
                && env.contains("LINGTU_GATEWAY_IMPL=\"rust\"")
        );
        fs::remove_dir_all(tmp).unwrap();
    }

    #[test]
    fn profile_units() {
        let a = Args::parse(
            ["up", "--profile", "semantic", "--gateway-impl", "rust"]
                .map(String::from)
                .to_vec(),
        )
        .unwrap();
        let runner = Mock::default();
        let f = Field {
            args: &a,
            runner: &runner,
            gw: Gateway::new("http://localhost").unwrap(),
        };
        let d = serde_json::from_value(a.config("envs", "real").unwrap()).unwrap();
        let (required, optional) = f.units(&d).unwrap();
        assert_eq!(optional, ["lt-video.service"]);
        assert!(
            required.contains(&"lt-camera.service".into())
                && required.contains(&"lt-host.service".into())
                && !required.iter().any(|s| s == "lt-agent.service")
        );
        assert_eq!(
            required
                .iter()
                .filter(|s| s.as_str() == "lt-lidar.service")
                .count(),
            1
        );
    }

    #[test]
    fn live_compile_session_without_prepared_profile() {
        let mut args = Args::parse(
            ["up", "--profile", "camera", "--robot", "go2"]
                .map(String::from)
                .to_vec(),
        )
        .unwrap();
        let tmp = std::env::temp_dir().join(format!("lt_live_{}", uuid::Uuid::new_v4()));
        args.state = tmp.clone();
        args.session = tmp.clone();
        args.current = tmp.join("current.json");
        args.plans = tmp.join("missing_plans");
        fs::create_dir_all(&tmp).unwrap();
        let f = Field {
            args: &args,
            runner: &Mock::default(),
            gw: Gateway::new("http://localhost").unwrap(),
        };
        let record = f.write_session().unwrap().expect("expected session record");
        assert_eq!(record["product_variant"], "camera");
        let env_txt = fs::read_to_string(tmp.join("session.env")).unwrap();
        assert!(env_txt.contains("LINGTU_ROBOT=\"unitree/go2\""));
        assert!(env_txt.contains("LINGTU_CAMERA_DRIVER=\"realsense_native\""));
        assert!(env_txt.contains("LINGTU_NAV_GLASS_DEPTH_ENABLED=\"1\""));
        assert!(env_txt.contains("LINGTU_ENABLE_AGENT_SIDECAR=\"0\""));
        assert!(env_txt.contains("LINGTU_LIVOX_CONFIG_JSON="));
        fs::remove_dir_all(tmp).unwrap();
    }

    #[test]
    fn semantic_session_enables_agent_sidecar() {
        let mut args = Args::parse(
            ["up", "--profile", "semantic", "--robot", "go2", "--gateway-impl", "rust"]
                .map(String::from)
                .to_vec(),
        )
        .unwrap();
        let tmp = std::env::temp_dir().join(format!("lt_sem_{}", uuid::Uuid::new_v4()));
        args.state = tmp.clone();
        args.session = tmp.clone();
        args.current = tmp.join("current.json");
        args.plans = tmp.join("missing_plans");
        fs::create_dir_all(&tmp).unwrap();
        let f = Field {
            args: &args,
            runner: &Mock::default(),
            gw: Gateway::new("http://localhost").unwrap(),
        };
        let record = f.write_session().unwrap().expect("expected session record");
        assert_eq!(record["product_variant"], "semantic");
        let env_txt = fs::read_to_string(tmp.join("session.env")).unwrap();
        assert!(env_txt.contains("LINGTU_ENABLE_AGENT_SIDECAR=\"1\""));
        assert!(env_txt.contains("LINGTU_AGENT_UPSTREAM_URL=\"http://127.0.0.1:5051\""));
        assert!(env_txt.contains("LINGTU_NAV_GLASS_DEPTH_ENABLED=\"1\""));
        fs::remove_dir_all(tmp).unwrap();
    }
}
