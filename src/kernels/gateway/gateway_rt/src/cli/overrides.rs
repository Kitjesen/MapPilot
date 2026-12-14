//! Configure systemd CPU affinity drop-ins, voice env defaults, and RT IRQ pinning.

use anyhow::{Context, Result};
use std::collections::{BTreeMap, BTreeSet};
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

const CPU_DROPIN_NAME: &str = "10-lingtu-cpu-affinity.conf";
const DEFAULT_VOICE_AUDIO_URL: &str = "http://127.0.0.1:8780";
const REALTIME_PEER_UNITS: &[&str] = &["doso-brainstem.service"];
const VOICE_PEER_UNITS: &[&str] = &["doso-voice-audio.service"];

/// Parse systemd/Linux CPU list syntax (e.g. `"0-3,6-7"` or `"4 5"`).
pub fn parse_cpu_spec(raw: &str) -> BTreeSet<usize> {
    let mut cpus = BTreeSet::new();
    for token in raw.split(|c: char| c.is_ascii_whitespace() || c == ',') {
        if token.is_empty() {
            continue;
        }
        if let Some((lo_s, hi_s)) = token.split_once('-') {
            if let (Ok(lo), Ok(hi)) = (lo_s.parse::<usize>(), hi_s.parse::<usize>()) {
                if lo <= hi {
                    cpus.extend(lo..=hi);
                }
            }
        } else if let Ok(idx) = token.parse::<usize>() {
            cpus.insert(idx);
        }
    }
    cpus
}

/// Format sorted CPU indices into compact systemd range notation.
pub fn format_cpu_spec(cpus: &BTreeSet<usize>) -> String {
    let mut it = cpus.iter().copied();
    let Some(first) = it.next() else {
        return String::new();
    };
    let mut ranges = Vec::new();
    let (mut start, mut prev) = (first, first);
    for cpu in it {
        if cpu == prev + 1 {
            prev = cpu;
        } else {
            ranges.push(format_range(start, prev));
            start = cpu;
            prev = cpu;
        }
    }
    ranges.push(format_range(start, prev));
    ranges.join(",")
}

fn format_range(start: usize, end: usize) -> String {
    if end > start {
        format!("{start}-{end}")
    } else {
        start.to_string()
    }
}

pub fn read_online_cpus(sysfs_online: &Path) -> BTreeSet<usize> {
    if let Ok(text) = fs::read_to_string(sysfs_online) {
        let parsed = parse_cpu_spec(&text);
        if !parsed.is_empty() {
            return parsed;
        }
    }
    let count = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(0);
    (0..count).collect()
}

fn unit_search_roots(systemd_dir: &Path, extra_roots: &[PathBuf]) -> Vec<PathBuf> {
    let mut roots = vec![systemd_dir.to_path_buf()];
    roots.extend(extra_roots.iter().cloned());
    for def in ["/lib/systemd/system", "/usr/lib/systemd/system"] {
        let p = PathBuf::from(def);
        if !roots.contains(&p) {
            roots.push(p);
        }
    }
    roots
}

fn read_unit_cpu_affinity(unit_name: &str, search_roots: &[PathBuf]) -> BTreeSet<usize> {
    let mut files = Vec::new();
    for root in search_roots.iter().rev() {
        let candidate = root.join(unit_name);
        if candidate.is_file() {
            files.push(candidate);
        }
    }
    let mut dropins = BTreeMap::<String, PathBuf>::new();
    for root in search_roots.iter().rev() {
        let dropin_dir = root.join(format!("{unit_name}.d"));
        let Ok(entries) = fs::read_dir(dropin_dir) else {
            continue;
        };
        let mut sorted: Vec<PathBuf> = entries
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.extension().and_then(|e| e.to_str()) == Some("conf"))
            .collect();
        sorted.sort();
        for conf in sorted {
            if let Some(name) = conf.file_name().and_then(|n| n.to_str()) {
                dropins.insert(name.to_owned(), conf);
            }
        }
    }
    files.extend(dropins.into_values());

    let mut cpus = BTreeSet::new();
    for path in files {
        let Ok(text) = fs::read_to_string(path) else {
            continue;
        };
        for line in text.lines() {
            let trimmed = line.trim();
            if trimmed.is_empty() || trimmed.starts_with(['#', ';']) {
                continue;
            }
            if let Some(val) = trimmed.strip_prefix("CPUAffinity=") {
                let val = val.trim();
                if val.is_empty() {
                    cpus.clear();
                } else {
                    cpus.extend(parse_cpu_spec(val));
                }
            }
        }
    }
    cpus
}

pub fn detect_reserved_realtime_cpus(systemd_dir: &Path, extra_roots: &[PathBuf]) -> BTreeSet<usize> {
    let roots = unit_search_roots(systemd_dir, extra_roots);
    let mut reserved = BTreeSet::new();
    for unit in REALTIME_PEER_UNITS {
        reserved.extend(read_unit_cpu_affinity(unit, &roots));
    }
    reserved
}

/// Compute effective CPUAffinity for LingTu units, or None when uncapped.
pub fn resolve_lingtu_cpu_affinity(
    explicit_env: Option<&str>,
    systemd_dir: &Path,
    online_cpus: Option<&BTreeSet<usize>>,
    extra_roots: &[PathBuf],
) -> Option<String> {
    if let Some(raw) = explicit_env {
        let trimmed = raw.trim();
        let lower = trimmed.to_ascii_lowercase();
        if matches!(lower.as_str(), "" | "none" | "off" | "all") {
            return None;
        }
        if lower != "auto" {
            let parsed = parse_cpu_spec(trimmed);
            return (!parsed.is_empty()).then(|| format_cpu_spec(&parsed));
        }
    }

    let owned_online;
    let host_cpus = match online_cpus {
        Some(c) => c,
        None => {
            owned_online = read_online_cpus(Path::new("/sys/devices/system/cpu/online"));
            &owned_online
        }
    };
    if host_cpus.len() <= 1 {
        return None;
    }
    let reserved = detect_reserved_realtime_cpus(systemd_dir, extra_roots);
    if reserved.is_empty() {
        return None;
    }
    let allowed: BTreeSet<usize> = host_cpus.difference(&reserved).copied().collect();
    if allowed.is_empty() || allowed.len() == host_cpus.len() {
        return None;
    }
    Some(format_cpu_spec(&allowed))
}

pub fn apply_cpu_affinity_dropins(
    systemd_dir: &Path,
    units: &[String],
    affinity: Option<&str>,
) -> Result<(usize, usize)> {
    let (mut written, mut removed) = (0, 0);
    for unit in units {
        if !unit.ends_with(".service") {
            continue;
        }
        let dropin_dir = systemd_dir.join(format!("{unit}.d"));
        let dropin = dropin_dir.join(CPU_DROPIN_NAME);
        if let Some(aff) = affinity.filter(|s| !s.is_empty()) {
            fs::create_dir_all(&dropin_dir)?;
            let content = format!(
                "# Managed by LingTu install_services.sh to stay clear of co-located realtime cores.\n[Service]\nCPUAffinity={aff}\n"
            );
            fs::write(dropin, content)?;
            written += 1;
        } else if dropin.exists() {
            fs::remove_file(dropin)?;
            removed += 1;
        }
    }
    Ok((written, removed))
}

pub fn ensure_voice_env_file(
    env_file: &Path,
    systemd_dir: &Path,
    extra_roots: &[PathBuf],
    url: &str,
) -> Result<bool> {
    if env_file.exists() {
        return Ok(false);
    }
    let roots = unit_search_roots(systemd_dir, extra_roots);
    let has_voice = roots
        .iter()
        .any(|r| VOICE_PEER_UNITS.iter().any(|u| r.join(u).is_file()));
    if !has_voice {
        return Ok(false);
    }
    if let Some(parent) = env_file.parent() {
        fs::create_dir_all(parent)?;
    }
    fs::write(
        env_file,
        format!(
            "# Auto-generated for co-located doso-voice-audio.service; override in /etc/lingtu/gateway.env.\nLINGTU_VOICE_AUDIO_URL={url}\n"
        ),
    )?;
    Ok(true)
}

fn line_has_word(line: &str, word: &str) -> bool {
    let bytes = line.as_bytes();
    let is_word = |b: u8| b.is_ascii_alphanumeric() || b == b'_';
    let mut start = 0;
    while let Some(pos) = line[start..].find(word) {
        let abs = start + pos;
        let left_ok = abs == 0 || !is_word(bytes[abs - 1]);
        let right = abs + word.len();
        let right_ok = right >= bytes.len() || !is_word(bytes[right]);
        if left_ok && right_ok {
            return true;
        }
        start = abs + 1;
    }
    false
}

pub fn pin_nic_irq_threads(nic_names: &[&str], affinity: &str, proc_root: &Path) -> usize {
    if affinity.is_empty() || !proc_root.is_dir() {
        return 0;
    }
    let Ok(interrupts) = fs::read_to_string(proc_root.join("interrupts")) else {
        return 0;
    };
    let mut irq_ids = Vec::new();
    for line in interrupts.lines() {
        let Some((irq, _)) = line.split_once(':') else {
            continue;
        };
        let irq_str = irq.trim();
        if irq_str.is_empty() || !irq_str.bytes().all(|b| b.is_ascii_digit()) {
            continue;
        }
        if nic_names.iter().any(|nic| line_has_word(line, nic)) {
            irq_ids.push(irq_str.to_owned());
        }
    }

    let mut pinned = 0;
    for irq_id in &irq_ids {
        let smp = proc_root.join("irq").join(irq_id).join("smp_affinity_list");
        if fs::write(smp, format!("{affinity}\n")).is_ok() {
            pinned += 1;
        }
    }
    if let Ok(entries) = fs::read_dir(proc_root) {
        for entry in entries.flatten() {
            let pid_name = entry.file_name();
            let pid = pid_name.to_string_lossy();
            if !pid.bytes().all(|b| b.is_ascii_digit()) {
                continue;
            }
            let Ok(comm) = fs::read_to_string(entry.path().join("comm")) else {
                continue;
            };
            let comm = comm.trim();
            if irq_ids
                .iter()
                .any(|id| comm.starts_with(&format!("irq/{id}-")))
                && Command::new("taskset")
                    .args(["-pc", affinity, &pid])
                    .stdout(Stdio::null())
                    .stderr(Stdio::null())
                    .status()
                    .is_ok()
            {
                pinned += 1;
            }
        }
    }
    pinned
}

/// Dispatch `lingtu platform-overrides [--systemd-dir DIR] [--voice-env FILE] [--pin-rt-irqs] [UNIT...]`.
pub fn run(args: &[String]) -> Result<()> {
    let mut systemd_dir = PathBuf::from("/etc/systemd/system");
    let mut voice_env = PathBuf::from("/etc/lingtu/voice.env");
    let mut pin_irqs = false;
    let mut units = Vec::new();

    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--systemd-dir" => systemd_dir = PathBuf::from(it.next().context("--systemd-dir requires path")?),
            "--voice-env" => voice_env = PathBuf::from(it.next().context("--voice-env requires path")?),
            "--pin-rt-irqs" => pin_irqs = true,
            _ => units.push(arg.clone()),
        }
    }

    let explicit = env::var("LINGTU_CPU_AFFINITY").ok();
    let affinity = resolve_lingtu_cpu_affinity(explicit.as_deref(), &systemd_dir, None, &[]);
    let (written, removed) = apply_cpu_affinity_dropins(&systemd_dir, &units, affinity.as_deref())?;
    if let Some(ref aff) = affinity {
        if written > 0 {
            println!("Configured LingTu CPUAffinity={aff} drop-ins ({written} service(s)).");
        }
    } else if removed > 0 {
        println!("Cleared stale LingTu CPUAffinity drop-ins ({removed} service(s)).");
    }

    if ensure_voice_env_file(&voice_env, &systemd_dir, &[], DEFAULT_VOICE_AUDIO_URL)? {
        println!("Configured local voice bridge default: {}", voice_env.display());
    }
    if pin_irqs {
        if let Some(ref aff) = affinity {
            pin_nic_irq_threads(&["eth1"], aff, Path::new("/proc"));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cpu_spec_and_complement() {
        let set = parse_cpu_spec("0-2, 4 5, 7");
        assert_eq!(format_cpu_spec(&set), "0-2,4-5,7");

        let tmp = std::env::temp_dir().join(format!("lt_ov_{}", uuid::Uuid::new_v4()));
        fs::create_dir_all(tmp.join("doso-brainstem.service.d")).unwrap();
        fs::write(tmp.join("doso-brainstem.service"), "[Service]\nCPUAffinity=0-1\n").unwrap();
        fs::write(
            tmp.join("doso-brainstem.service.d/99-override.conf"),
            "[Service]\nCPUAffinity=\nCPUAffinity=2-3\n",
        )
        .unwrap();

        let online = parse_cpu_spec("0-7");
        let aff = resolve_lingtu_cpu_affinity(Some("auto"), &tmp, Some(&online), &[]);
        assert_eq!(aff.as_deref(), Some("0-1,4-7"));

        let (w, _) = apply_cpu_affinity_dropins(
            &tmp,
            &["lt-nav.service".into(), "lt-stack.target".into()],
            aff.as_deref(),
        )
        .unwrap();
        assert_eq!(w, 1);
        let dropin = tmp.join("lt-nav.service.d").join(CPU_DROPIN_NAME);
        assert!(fs::read_to_string(&dropin).unwrap().contains("CPUAffinity=0-1,4-7"));

        let (_, rem) = apply_cpu_affinity_dropins(&tmp, &["lt-nav.service".into()], None).unwrap();
        assert_eq!(rem, 1);
        assert!(!dropin.exists());

        fs::write(tmp.join("doso-voice-audio.service"), "[Unit]\n").unwrap();
        let venv = tmp.join("voice.env");
        assert!(ensure_voice_env_file(&venv, &tmp, &[], DEFAULT_VOICE_AUDIO_URL).unwrap());
        assert!(!ensure_voice_env_file(&venv, &tmp, &[], "http://changed").unwrap());
        assert!(fs::read_to_string(&venv).unwrap().contains(DEFAULT_VOICE_AUDIO_URL));

        fs::remove_dir_all(tmp).unwrap();
    }
}
