use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

pub const HARD_HAZARD_LABELS: &[&str] = &[
    "wall", "barrier", "fence", "car", "person", "cliff", "pit", "hole", "ditch", "pothole",
    "tree", "rock",
];

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SurfaceRule {
    pub risk: f32,
    pub steppable: f32,
    pub preferred_area: f32,
}

impl SurfaceRule {
    pub fn clamped(self) -> Result<Self, String> {
        if !self.risk.is_finite() || !self.steppable.is_finite() || !self.preferred_area.is_finite()
        {
            return Err("surface rule values must be finite".to_owned());
        }
        Ok(Self {
            risk: self.risk.clamp(0.0, 1.0),
            steppable: self.steppable.clamp(0.0, 1.0),
            preferred_area: self.preferred_area.clamp(0.0, 1.0),
        })
    }

    pub fn to_u8(self) -> (u8, u8, u8) {
        let to_byte = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
        (to_byte(self.risk), to_byte(self.steppable), to_byte(self.preferred_area))
    }
}

pub fn clean_label(raw: &str) -> String {
    let filtered: String = raw
        .trim()
        .to_ascii_lowercase()
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == ' ')
        .collect();
    let mut out = String::with_capacity(filtered.len());
    for part in filtered.split_whitespace() {
        if !out.is_empty() {
            out.push('_');
        }
        out.push_str(part);
    }
    if out == "other" {
        out.clear();
    }
    out
}

pub fn is_hard_hazard(label: &str) -> bool {
    let norm = clean_label(label);
    HARD_HAZARD_LABELS.iter().any(|&h| h == norm)
}

pub fn default_surface_rules() -> BTreeMap<String, SurfaceRule> {
    let mut m = BTreeMap::new();
    let walkable = |risk: f32, preferred_area: f32| SurfaceRule {
        risk,
        steppable: 1.0,
        preferred_area,
    };
    let hazard = SurfaceRule {
        risk: 1.0,
        steppable: 0.0,
        preferred_area: 0.0,
    };
    m.insert("dirt_path".to_owned(), walkable(0.0, 1.0));
    m.insert("road".to_owned(), walkable(0.05, 0.0));
    m.insert("sidewalk".to_owned(), walkable(0.05, 0.0));
    m.insert("concrete".to_owned(), walkable(0.05, 0.0));
    m.insert("grass".to_owned(), walkable(0.25, 0.0));
    m.insert("gravel".to_owned(), walkable(0.40, 0.0));
    for key in [
        "water_puddle",
        "mud",
        "pothole",
        "rock",
        "wall",
        "barrier",
        "person",
        "tree",
    ] {
        m.insert(key.to_owned(), hazard);
    }
    m
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct PreferenceUpdate {
    #[serde(default)]
    pub avoid: Vec<String>,
    #[serde(default)]
    pub prefer: Vec<String>,
    #[serde(default)]
    pub allow: Vec<String>,
    #[serde(default)]
    pub labels: Option<BTreeMap<String, SurfaceRule>>,
    #[serde(default)]
    pub instruction: Option<String>,
    #[serde(default)]
    pub reset: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PreferenceSnapshot {
    pub description: String,
    pub labels: BTreeMap<String, SurfaceRule>,
    pub overrides: BTreeMap<String, SurfaceRule>,
    pub instruction: String,
    pub vlm_calls: u64,
    pub last_vlm_latency_ms: f64,
}

#[derive(Clone, Debug)]
pub struct PreferenceApplyOutput {
    pub snapshot: PreferenceSnapshot,
    pub rejected_unsafe: Vec<String>,
    pub changed_instruction: bool,
}

#[derive(Serialize, Deserialize, Default)]
struct PersistedPrefs {
    #[serde(default)]
    overrides: BTreeMap<String, SurfaceRule>,
    #[serde(default)]
    instruction: String,
}

pub struct PreferenceStore {
    base_labels: BTreeMap<String, SurfaceRule>,
    overrides: BTreeMap<String, SurfaceRule>,
    instruction: String,
    description: String,
    epoch: u64,
    vlm_calls: u64,
    last_vlm_latency_ms: f64,
    force_vlm_refresh: bool,
    prefs_path: Option<PathBuf>,
}

impl PreferenceStore {
    pub fn new(prefs_path: Option<PathBuf>) -> Self {
        let mut store = Self {
            base_labels: BTreeMap::new(),
            overrides: BTreeMap::new(),
            instruction: String::new(),
            description: String::new(),
            epoch: 0,
            vlm_calls: 0,
            last_vlm_latency_ms: 0.0,
            force_vlm_refresh: false,
            prefs_path,
        };
        store.load_persisted();
        store
    }

    fn load_persisted(&mut self) {
        let Some(ref path) = self.prefs_path else {
            return;
        };
        let Ok(raw) = fs::read_to_string(path) else {
            return;
        };
        let Ok(parsed) = serde_json::from_str::<PersistedPrefs>(&raw) else {
            return;
        };
        for (k, rule) in parsed.overrides {
            let key = clean_label(&k);
            if key.is_empty() {
                continue;
            }
            let Ok(clamped) = rule.clamped() else {
                continue;
            };
            if is_hard_hazard(&key) && (clamped.risk < 0.7 || clamped.steppable > 0.3) {
                continue;
            }
            self.overrides.insert(key, clamped);
        }
        self.instruction = parsed.instruction.trim().to_owned();
    }

    fn save_persisted(&self) -> Result<(), String> {
        let Some(ref path) = self.prefs_path else {
            return Ok(());
        };
        let payload = PersistedPrefs {
            overrides: self.overrides.clone(),
            instruction: self.instruction.clone(),
        };
        let json = serde_json::to_string_pretty(&payload)
            .map_err(|e| format!("serialize preferences failed: {e}"))?;
        write_atomic(path, json.as_bytes())
    }

    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    pub fn instruction(&self) -> &str {
        &self.instruction
    }

    pub fn has_vlm_base(&self) -> bool {
        !self.base_labels.is_empty()
    }

    pub fn take_force_vlm_refresh(&mut self) -> bool {
        let was = self.force_vlm_refresh;
        self.force_vlm_refresh = false;
        was
    }

    pub fn force_vlm_refresh_pending(&self) -> bool {
        self.force_vlm_refresh
    }

    pub fn active_labels(&self) -> BTreeMap<String, SurfaceRule> {
        let base = if self.base_labels.is_empty() {
            default_surface_rules()
        } else {
            self.base_labels.clone()
        };
        merge_rules(&base, &self.overrides)
    }

    pub fn snapshot(&self) -> PreferenceSnapshot {
        PreferenceSnapshot {
            description: self.description.clone(),
            labels: self.active_labels(),
            overrides: self.overrides.clone(),
            instruction: self.instruction.clone(),
            vlm_calls: self.vlm_calls,
            last_vlm_latency_ms: self.last_vlm_latency_ms,
        }
    }

    pub fn update_vlm_base(
        &mut self,
        description: String,
        labels: BTreeMap<String, SurfaceRule>,
        latency_ms: f64,
        from_epoch: u64,
    ) {
        self.base_labels = labels;
        self.description = description;
        self.vlm_calls = self.vlm_calls.saturating_add(1);
        self.last_vlm_latency_ms = latency_ms;
        if from_epoch == self.epoch {
            self.force_vlm_refresh = false;
        }
    }

    pub fn apply_update(&mut self, update: PreferenceUpdate) -> Result<PreferenceApplyOutput, String> {
        let had_input = update.reset
            || !update.avoid.is_empty()
            || !update.prefer.is_empty()
            || !update.allow.is_empty()
            || update.labels.as_ref().is_some_and(|m| !m.is_empty())
            || update.instruction.is_some();
        if !had_input {
            return Err("at least one surface preference or reset=true is required".to_owned());
        }

        let mut staged: BTreeMap<String, SurfaceRule> = BTreeMap::new();
        let mut rejected_unsafe = Vec::new();
        let mut seen_rejected = BTreeSet::new();

        let allow_rule = SurfaceRule {
            risk: 0.15,
            steppable: 1.0,
            preferred_area: 0.0,
        };
        let prefer_rule = SurfaceRule {
            risk: 0.0,
            steppable: 1.0,
            preferred_area: 1.0,
        };
        let avoid_rule = SurfaceRule {
            risk: 1.0,
            steppable: 0.0,
            preferred_area: 0.0,
        };

        for raw in &update.allow {
            let key = validate_label(raw)?;
            if is_hard_hazard(&key) {
                if seen_rejected.insert(key.clone()) {
                    rejected_unsafe.push(key);
                }
                continue;
            }
            staged.insert(key, allow_rule);
        }
        for raw in &update.prefer {
            let key = validate_label(raw)?;
            if is_hard_hazard(&key) {
                if seen_rejected.insert(key.clone()) {
                    rejected_unsafe.push(key);
                }
                continue;
            }
            staged.insert(key, prefer_rule);
        }
        for raw in &update.avoid {
            let key = validate_label(raw)?;
            staged.insert(key, avoid_rule);
        }
        if let Some(ref custom) = update.labels {
            for (raw_k, rule) in custom {
                let key = validate_label(raw_k)?;
                let clamped = rule.clamped()?;
                if is_hard_hazard(&key) && (clamped.risk < 0.7 || clamped.steppable > 0.3) {
                    if seen_rejected.insert(key.clone()) {
                        rejected_unsafe.push(key);
                    }
                    continue;
                }
                staged.insert(key, clamped);
            }
        }

        if staged.is_empty()
            && !rejected_unsafe.is_empty()
            && !update.reset
            && update.instruction.is_none()
        {
            return Err(format!(
                "unsafe override rejected for physical hazards: {}",
                rejected_unsafe.join(", ")
            ));
        }

        let mut changed_instruction = false;
        if update.reset {
            let had_note = !self.instruction.is_empty();
            self.overrides.clear();
            self.instruction.clear();
            if had_note {
                self.force_vlm_refresh = true;
                changed_instruction = true;
            }
            self.epoch = self.epoch.saturating_add(1);
        }

        let preferred_keys: BTreeSet<String> = staged
            .iter()
            .filter_map(|(k, v)| (v.preferred_area >= 0.5).then_some(k.clone()))
            .collect();
        if !preferred_keys.is_empty() {
            for (k, v) in self.overrides.iter_mut() {
                if !preferred_keys.contains(k) {
                    v.preferred_area = 0.0;
                }
            }
        }
        for (k, v) in staged {
            self.overrides.insert(k, v);
        }

        if let Some(instr) = update.instruction {
            let clean_instr = instr.trim().to_owned();
            if clean_instr != self.instruction || !clean_instr.is_empty() {
                self.instruction = clean_instr;
                self.force_vlm_refresh = true;
                self.epoch = self.epoch.saturating_add(1);
                changed_instruction = true;
            }
        }

        let _ = self.save_persisted();
        Ok(PreferenceApplyOutput {
            snapshot: self.snapshot(),
            rejected_unsafe,
            changed_instruction,
        })
    }
}

fn validate_label(raw: &str) -> Result<String, String> {
    let key = clean_label(raw);
    if key.is_empty() {
        return Err(format!("invalid surface label: {raw:?}"));
    }
    Ok(key)
}

fn merge_rules(
    base: &BTreeMap<String, SurfaceRule>,
    overrides: &BTreeMap<String, SurfaceRule>,
) -> BTreeMap<String, SurfaceRule> {
    let has_override_pref = overrides.values().any(|r| r.preferred_area >= 0.5);
    let mut merged = BTreeMap::new();
    for (k, v) in base {
        merged.insert(
            k.clone(),
            SurfaceRule {
                risk: v.risk.clamp(0.0, 1.0),
                steppable: v.steppable.clamp(0.0, 1.0),
                preferred_area: if has_override_pref {
                    0.0
                } else {
                    v.preferred_area.clamp(0.0, 1.0)
                },
            },
        );
    }
    for (k, v) in overrides {
        merged.insert(
            k.clone(),
            SurfaceRule {
                risk: v.risk.clamp(0.0, 1.0),
                steppable: v.steppable.clamp(0.0, 1.0),
                preferred_area: v.preferred_area.clamp(0.0, 1.0),
            },
        );
    }
    merged
}

fn write_atomic(path: &Path, data: &[u8]) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| format!("mkdir {}: {e}", parent.display()))?;
        }
    }
    let tmp = path.with_extension(format!("tmp.{}", std::process::id()));
    fs::write(&tmp, data).map_err(|e| format!("write {}: {e}", tmp.display()))?;
    fs::rename(&tmp, path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        format!("rename {}: {e}", path.display())
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn clean_label_normalizes_and_excludes_other() {
        assert_eq!(clean_label("Water Puddle!"), "water_puddle");
        assert_eq!(clean_label("  dirt   path "), "dirt_path");
        assert_eq!(clean_label("other"), "");
    }

    #[test]
    fn preference_precedence_single_prefer_and_hard_hazard_guard() {
        let uniq = SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_nanos();
        let path = std::env::temp_dir().join(format!("lt_surf_prefs_{}_{uniq}.json", std::process::id()));
        let mut store = PreferenceStore::new(Some(path.clone()));

        // Safety guardrail blocks allow/prefer on physical hazards like wall/rock.
        let err = store
            .apply_update(PreferenceUpdate {
                allow: vec!["wall".into(), "rock".into()],
                ..Default::default()
            })
            .unwrap_err();
        assert!(err.contains("wall"));

        // Mixed safe + unsafe keeps safe ones and reports rejected unsafe labels.
        let out = store
            .apply_update(PreferenceUpdate {
                prefer: vec!["gravel".into(), "cliff".into()],
                avoid: vec!["water_puddle".into()],
                allow: vec!["grass".into()],
                instruction: Some("stay on gravel path".into()),
                ..Default::default()
            })
            .unwrap();
        assert_eq!(out.rejected_unsafe, vec!["cliff".to_owned()]);
        assert!(out.changed_instruction);
        let labels = &out.snapshot.labels;
        assert_eq!(labels["gravel"].preferred_area, 1.0);
        assert_eq!(labels["dirt_path"].preferred_area, 0.0);
        assert_eq!(labels["water_puddle"].risk, 1.0);
        assert_eq!(labels["water_puddle"].steppable, 0.0);
        assert_eq!(labels["grass"].steppable, 1.0);

        // Precedence: avoid beats prefer on same surface.
        let out2 = store
            .apply_update(PreferenceUpdate {
                prefer: vec!["mud".into()],
                avoid: vec!["mud".into()],
                ..Default::default()
            })
            .unwrap();
        assert_eq!(out2.snapshot.labels["mud"].risk, 1.0);
        assert_eq!(out2.snapshot.labels["mud"].steppable, 0.0);

        // Reloading from disk restores persisted overrides and instruction.
        let reloaded = PreferenceStore::new(Some(path.clone()));
        assert_eq!(reloaded.instruction(), "stay on gravel path");
        assert_eq!(reloaded.snapshot().overrides["water_puddle"].risk, 1.0);

        let reset_out = store
            .apply_update(PreferenceUpdate {
                reset: true,
                ..Default::default()
            })
            .unwrap();
        assert!(reset_out.snapshot.overrides.is_empty());
        assert_eq!(reset_out.snapshot.labels["dirt_path"].preferred_area, 1.0);
        let _ = fs::remove_file(path);
    }
}
