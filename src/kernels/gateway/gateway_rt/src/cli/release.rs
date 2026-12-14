//! Native release version checks and parallel SHA-256 manifest verification.

use anyhow::{bail, ensure, Context, Result};
use serde_json::Value;
use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Read;
use std::path::{Path, PathBuf};

const K: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

struct Sha256 {
    state: [u32; 8],
    len_bits: u64,
    buf: [u8; 64],
    pos: usize,
}

impl Sha256 {
    fn new() -> Self {
        Self {
            state: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
            ],
            len_bits: 0,
            buf: [0; 64],
            pos: 0,
        }
    }

    fn compress(state: &mut [u32; 8], block: &[u8; 64]) {
        let mut w = [0u32; 64];
        for (i, chunk) in block.chunks_exact(4).enumerate() {
            w[i] = u32::from_be_bytes(chunk.try_into().unwrap());
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = *state;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = h.wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        for (s, v) in state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
            *s = s.wrapping_add(v);
        }
    }

    fn update(&mut self, mut data: &[u8]) {
        self.len_bits += (data.len() as u64) * 8;
        while !data.is_empty() {
            let take = data.len().min(64 - self.pos);
            self.buf[self.pos..self.pos + take].copy_from_slice(&data[..take]);
            self.pos += take;
            data = &data[take..];
            if self.pos == 64 {
                let block = self.buf;
                Self::compress(&mut self.state, &block);
                self.pos = 0;
            }
        }
    }

    fn finish_hex(mut self) -> String {
        let len_bits = self.len_bits;
        self.buf[self.pos] = 0x80;
        self.pos += 1;
        if self.pos > 56 {
            self.buf[self.pos..].fill(0);
            let block = self.buf;
            Self::compress(&mut self.state, &block);
            self.pos = 0;
        }
        self.buf[self.pos..56].fill(0);
        self.buf[56..64].copy_from_slice(&len_bits.to_be_bytes());
        let block = self.buf;
        Self::compress(&mut self.state, &block);
        let mut hex = String::with_capacity(64);
        for word in self.state {
            use std::fmt::Write;
            let _ = write!(hex, "{word:08x}");
        }
        hex
    }
}

fn sha256_file(path: &Path) -> Result<String> {
    let mut f = File::open(path).with_context(|| path.display().to_string())?;
    let mut hasher = Sha256::new();
    let mut buf = [0u8; 64 * 1024];
    loop {
        let n = f.read(&mut buf)?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
    }
    Ok(hasher.finish_hex())
}

fn file_inode_key(meta: &fs::Metadata, seq: u64) -> (u64, u64) {
    #[cfg(unix)]
    {
        let _ = seq;
        use std::os::unix::fs::MetadataExt;
        (meta.dev(), meta.ino())
    }
    #[cfg(not(unix))]
    {
        let _ = meta;
        (0, seq)
    }
}

fn hash_groups_parallel<T: Send + Sync>(
    root: &Path,
    groups: &[Vec<(String, T)>],
    jobs: usize,
) -> Result<Vec<Vec<String>>> {
    let workers = jobs.max(1).min(groups.len().max(1));
    if groups.is_empty() {
        return Ok(Vec::new());
    }
    let chunk_size = groups.len().div_ceil(workers);
    let results: Result<Vec<Vec<String>>> = std::thread::scope(|s| {
        let handles: Vec<_> = groups
            .chunks(chunk_size)
            .map(|slice| {
                s.spawn(|| -> Result<Vec<String>> {
                    slice
                        .iter()
                        .map(|g| sha256_file(&root.join(&g[0].0)))
                        .collect()
                })
            })
            .collect();
        let mut flat = Vec::new();
        for h in handles {
            flat.extend(h.join().unwrap()?);
        }
        Ok(flat.into_iter().map(|hex| vec![hex]).collect())
    });
    results
}

fn is_valid_version(v: &str) -> bool {
    let Some(rest) = v.strip_prefix('v') else {
        return false;
    };
    let core = rest.split(['+', '-']).next().unwrap_or("");
    let parts: Vec<&str> = core.split('.').collect();
    parts.len() == 3
        && parts
            .iter()
            .all(|p| !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit()))
}

/// Dispatch `lingtu release-version <metadata.json>`.
pub fn run_version(args: &[String]) -> Result<()> {
    ensure!(args.len() == 1, "usage: lingtu release-version <metadata.json>");
    let data: Value = serde_json::from_slice(&fs::read(&args[0])?)?;
    let ver = data["version"].as_str().context("missing version in metadata.json")?;
    ensure!(is_valid_version(ver), "Package metadata contains an invalid version: {ver}");
    println!("{ver}");
    Ok(())
}

fn walk_files(root: &Path, dir: &Path, seq: &mut u64, groups: &mut BTreeMap<(u64, u64), Vec<(String, ())>>) -> Result<()> {
    for entry in fs::read_dir(dir)? {
        let p = entry?.path();
        let meta = fs::symlink_metadata(&p)?;
        if meta.file_type().is_symlink() {
            continue;
        }
        if meta.is_dir() {
            walk_files(root, &p, seq, groups)?;
        } else if meta.is_file() {
            *seq += 1;
            let rel = p.strip_prefix(root)?.to_string_lossy().replace('\\', "/");
            groups.entry(file_inode_key(&meta, *seq)).or_default().push((rel, ()));
        }
    }
    Ok(())
}

/// Dispatch `lingtu hash-manifest --root DIR --out FILE [--jobs N] <targets...>`.
pub fn run_hash_manifest(args: &[String]) -> Result<()> {
    let mut root: Option<PathBuf> = None;
    let mut out: Option<PathBuf> = None;
    let mut jobs = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4);
    let mut targets = Vec::new();
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--root" => root = Some(PathBuf::from(it.next().context("--root requires path")?)),
            "--out" => out = Some(PathBuf::from(it.next().context("--out requires path")?)),
            "--jobs" => jobs = it.next().context("--jobs requires int")?.parse::<usize>()?.max(1),
            _ => targets.push(arg.clone()),
        }
    }
    let root = root.context("hash-manifest requires --root")?;
    let out = out.context("hash-manifest requires --out")?;
    let mut groups = BTreeMap::<(u64, u64), Vec<(String, ())>>::new();
    let mut seq = 0u64;
    for target in &targets {
        let base = root.join(target);
        let Ok(meta) = fs::symlink_metadata(&base) else {
            continue;
        };
        if meta.file_type().is_symlink() {
            continue;
        }
        if meta.is_file() {
            seq += 1;
            groups.entry(file_inode_key(&meta, seq)).or_default().push((target.replace('\\', "/"), ()));
        } else if meta.is_dir() {
            walk_files(&root, &base, &mut seq, &mut groups)?;
        }
    }

    let group_vec: Vec<_> = groups.into_values().collect();
    let hashes = hash_groups_parallel(&root, &group_vec, jobs)?;
    let mut pairs: Vec<(String, String)> = Vec::new();
    for (g, hs) in group_vec.iter().zip(hashes) {
        let digest = &hs[0];
        for (rel, ()) in g {
            pairs.push((rel.clone(), digest.clone()));
        }
    }
    pairs.sort_by(|a, b| a.0.as_bytes().cmp(b.0.as_bytes()));
    let mut body = String::new();
    for (rel, digest) in pairs {
        body.push_str(&format!("{digest}  {rel}\n"));
    }
    if let Some(parent) = out.parent() {
        fs::create_dir_all(parent)?;
    }
    fs::write(out, body)?;
    Ok(())
}

/// Dispatch `lingtu verify-release --root DIR [--manifest REL] [--jobs N]`.
pub fn run_verify(args: &[String]) -> Result<i32> {
    let mut root: Option<PathBuf> = None;
    let mut manifest = "config/native-release-sha256.txt".to_owned();
    let mut jobs = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4);
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--root" => root = Some(PathBuf::from(it.next().context("--root requires path")?)),
            "--manifest" => manifest = it.next().context("--manifest requires path")?.clone(),
            "--jobs" => jobs = it.next().context("--jobs requires int")?.parse::<usize>()?.max(1),
            other => bail!("unknown verify-release option: {other}"),
        }
    }
    let root = root.context("verify-release requires --root")?;
    let text = fs::read_to_string(root.join(&manifest))?;
    let mut entries = Vec::new();
    for raw in text.lines() {
        if raw.trim().is_empty() {
            continue;
        }
        let (digest, rel) = if raw.len() > 66 && raw.as_bytes()[64] == b' ' && matches!(raw.as_bytes()[65], b' ' | b'*') {
            (&raw[..64], &raw[66..])
        } else {
            let mut parts = raw.split_whitespace();
            let d = parts.next().context("malformed checksum line")?;
            let r = parts.next().context("malformed checksum path")?.trim_start_matches('*');
            (d, r)
        };
        entries.push((rel.to_owned(), digest.to_ascii_lowercase()));
    }

    let mut groups = BTreeMap::<(u64, u64), Vec<(String, String)>>::new();
    let mut failures = Vec::new();
    for (idx, (rel, expected)) in entries.iter().enumerate() {
        let p = root.join(rel);
        if !p.is_file() {
            failures.push(format!("MISSING: {rel}"));
            continue;
        }
        let meta = fs::metadata(&p)?;
        groups
            .entry(file_inode_key(&meta, idx as u64))
            .or_default()
            .push((rel.clone(), expected.clone()));
    }

    let group_vec: Vec<_> = groups.into_values().collect();
    let actuals = hash_groups_parallel(&root, &group_vec, jobs)?;
    for (g, hs) in group_vec.iter().zip(actuals) {
        let actual = &hs[0];
        for (rel, expected) in g {
            if actual != expected {
                failures.push(format!("FAILED: {rel}"));
            }
        }
    }

    if !failures.is_empty() {
        for msg in failures {
            eprintln!("{msg}");
        }
        return Ok(1);
    }
    println!(
        "Verified {} release artifact checksums ({} unique inodes, {jobs} workers): OK",
        entries.len(),
        group_vec.len()
    );
    Ok(0)
}

/// Print 7 lines from `current.json` + its `run_plan_path`:
/// run_plan_path, product, env, robot, map_name, requires_mapd ("1"|"0"), product_variant.
pub fn run_plan_facts(args: &[String]) -> Result<()> {
    ensure!(args.len() == 1, "usage: lingtu release-plan-facts <current.json>");
    let current_path = Path::new(&args[0]);
    let current: Value = serde_json::from_slice(&fs::read(current_path)?)?;
    let plan_path_str = current["run_plan_path"]
        .as_str()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .context("current RunPlan is missing")?;
    let plan_path = Path::new(plan_path_str);
    ensure!(plan_path.is_file(), "current RunPlan is missing");

    let plan: Value = serde_json::from_slice(&fs::read(plan_path)?)?;
    let identity = plan.get("identity").context("RunPlan missing identity")?;
    let product = identity["product"].as_str().unwrap_or("").trim();
    let env = identity["env"].as_str().unwrap_or("").trim();
    let robot = identity["robot"].as_str().unwrap_or("").trim();
    let variant = identity["product_variant"].as_str().unwrap_or("").trim();

    ensure!(
        current["product"].as_str().map(str::trim) == Some(product)
            && current["env"].as_str().map(str::trim) == Some(env),
        "current Product identity does not match its RunPlan"
    );
    let map_name = match current.get("map_name") {
        None | Some(Value::Null) => "",
        Some(Value::String(s)) => s.as_str(),
        Some(_) => bail!("current Product map name is invalid"),
    };
    let requires_mapd = plan
        .get("processes")
        .and_then(Value::as_array)
        .is_some_and(|procs| {
            procs.iter().any(|p| {
                let name = p["name"].as_str().unwrap_or("").to_ascii_lowercase();
                let target = p["target"].as_str().unwrap_or("").to_ascii_lowercase();
                matches!(name.as_str(), "maps" | "mapd") || target.contains("mapd")
            })
        });
    println!("{plan_path_str}\n{product}\n{env}\n{robot}\n{map_name}\n{}\n{variant}", if requires_mapd { "1" } else { "0" });
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn digest_bytes(bytes: &[u8]) -> String {
        let mut s = Sha256::new();
        s.update(bytes);
        s.finish_hex()
    }

    #[test]
    fn sha256_nist_vectors() {
        assert_eq!(digest_bytes(b""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
        assert_eq!(digest_bytes(b"abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    }

    #[test]
    fn hash_and_verify_roundtrip_and_tamper() {
        let tmp = std::env::temp_dir().join(format!("lt_rel_{}", uuid::Uuid::new_v4()));
        fs::create_dir_all(tmp.join("bin")).unwrap();
        fs::create_dir_all(tmp.join("config")).unwrap();
        fs::write(tmp.join("bin/app"), b"hello-lingtu").unwrap();
        fs::write(tmp.join("metadata.json"), r#"{"version":"v1.2.3-rc1"}"#).unwrap();

        run_version(&[tmp.join("metadata.json").display().to_string()]).unwrap();
        let manifest = tmp.join("config/native-release-sha256.txt");
        run_hash_manifest(&[
            "--root".into(),
            tmp.display().to_string(),
            "--out".into(),
            manifest.display().to_string(),
            "--jobs".into(),
            "2".into(),
            "bin".into(),
        ])
        .unwrap();
        assert_eq!(run_verify(&["--root".into(), tmp.display().to_string()]).unwrap(), 0);

        fs::write(tmp.join("bin/app"), b"tampered").unwrap();
        assert_eq!(run_verify(&["--root".into(), tmp.display().to_string()]).unwrap(), 1);

        let plan_p = tmp.join("plan.json");
        let cur_p = tmp.join("current.json");
        fs::write(&plan_p, r#"{"identity":{"product":"nav","env":"real","robot":"unitree/go2","product_variant":"standard"},"processes":[{"name":"maps","target":"lt-maps.service"}]}"#).unwrap();
        fs::write(&cur_p, serde_json::json!({"product":"nav","env":"real","run_plan_path":plan_p,"map_name":"lab"}).to_string()).unwrap();
        run_plan_facts(&[cur_p.display().to_string()]).unwrap();

        fs::remove_dir_all(tmp).unwrap();
    }
}
