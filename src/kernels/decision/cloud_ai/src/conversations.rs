//! Pure-Rust multi-turn conversation store matching Web UI `agentConversation.ts` contracts.
//!
//! Replaces the Python conversation sidecar (`src/gateway/routes/commands.py` + `conversations`)
//! so `lingtu_gateway` serves `/api/v1/agent/conversations/*` directly in Rust with zero Python.

use std::collections::HashMap;
use std::fs;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

use parking_lot::RwLock;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

const MAX_RETAINED_CONVERSATIONS: usize = 64;
const MAX_HISTORY_TURNS_FOR_PROMPT: usize = 10;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConversationForkRef {
    pub conversation_id: String,
    pub message_id: String,
    pub title: String,
    pub seq: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConversationMetadata {
    pub conversation_id: String,
    pub title: String,
    pub created_at: f64,
    pub updated_at: f64,
    pub archived: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bot_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub forked_from: Option<ConversationForkRef>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConversationMessage {
    pub revision: usize,
    pub id: String,
    pub seq: usize,
    pub role: String, // "user" | "assistant" | "tool"
    pub text: String,
    pub turn_id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub run_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kind: Option<String>,
    pub created_at: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub metadata: Option<Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConversationTurn {
    pub turn_id: String,
    pub state: String, // "queued" | "running" | "completed" | "failed" | "cancelled" | "interrupted"
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kind: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub text: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub run_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub message_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reply_to_message_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reply_quote: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub failure_reason: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reasoning: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub permission_mode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub started_at: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finished_at: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConversationRecord {
    pub metadata: ConversationMetadata,
    pub messages: Vec<ConversationMessage>,
    pub turns: Vec<ConversationTurn>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConversationSearchHit {
    pub conversation_id: String,
    pub title: String,
    pub message_id: String,
    pub seq: usize,
    pub role: String,
    pub snippet: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TurnSubmission {
    pub message_id: String,
    pub text: String,
    pub model: Option<String>,
    pub reasoning: Option<String>,
    pub permission_mode: Option<String>,
    pub reply_to_message_id: Option<String>,
    pub reply_quote: Option<String>,
}

/// Thread-safe JSON-backed multi-turn conversation store.
pub struct ConversationStore {
    root_dir: PathBuf,
    records: RwLock<HashMap<String, ConversationRecord>>,
}

impl ConversationStore {
    pub fn new(root_dir: impl Into<PathBuf>) -> Self {
        let dir = root_dir.into();
        let loaded = load_all_from_disk(&dir);
        Self {
            root_dir: dir,
            records: RwLock::new(loaded),
        }
    }

    pub fn create(&self, bot_id: Option<String>) -> ConversationMetadata {
        let now = unix_now_s();
        let cid = format!("conv-{}", &uuid::Uuid::new_v4().simple().to_string()[..12]);
        let meta = ConversationMetadata {
            conversation_id: cid.clone(),
            title: "新对话".to_owned(),
            created_at: now,
            updated_at: now,
            archived: false,
            bot_id: bot_id.filter(|s| !s.trim().is_empty()),
            forked_from: None,
        };
        let rec = ConversationRecord {
            metadata: meta.clone(),
            messages: Vec::new(),
            turns: Vec::new(),
        };
        {
            let mut guard = self.records.write();
            guard.insert(cid.clone(), rec.clone());
            prune_excess(&mut guard, &self.root_dir);
        }
        self.persist(&rec);
        meta
    }

    pub fn list(&self, archived: bool, bot_id: Option<&str>) -> Vec<ConversationMetadata> {
        let bot_filter = bot_id.map(str::trim).filter(|s| !s.is_empty());
        let mut out: Vec<ConversationMetadata> = self
            .records
            .read()
            .values()
            .filter(|r| r.metadata.archived == archived)
            .filter(|r| {
                bot_filter.is_none_or(|b| r.metadata.bot_id.as_deref() == Some(b))
            })
            .map(|r| r.metadata.clone())
            .collect();
        out.sort_by(|a, b| b.updated_at.total_cmp(&a.updated_at));
        out
    }

    pub fn search(
        &self,
        query: &str,
        archived: bool,
        bot_id: Option<&str>,
    ) -> Vec<ConversationSearchHit> {
        let q = query.trim().to_lowercase();
        if q.is_empty() {
            return Vec::new();
        }
        let bot_filter = bot_id.map(str::trim).filter(|s| !s.is_empty());
        let mut hits = Vec::new();
        for rec in self.records.read().values() {
            if rec.metadata.archived != archived {
                continue;
            }
            if let Some(b) = bot_filter {
                if rec.metadata.bot_id.as_deref() != Some(b) {
                    continue;
                }
            }
            for msg in &rec.messages {
                if msg.role != "user" && msg.role != "assistant" {
                    continue;
                }
                if msg.text.to_lowercase().contains(&q) {
                    hits.push(ConversationSearchHit {
                        conversation_id: rec.metadata.conversation_id.clone(),
                        title: rec.metadata.title.clone(),
                        message_id: msg.id.clone(),
                        seq: msg.seq,
                        role: msg.role.clone(),
                        snippet: msg.text.chars().take(160).collect(),
                    });
                    if hits.len() >= 30 {
                        return hits;
                    }
                }
            }
        }
        hits
    }

    pub fn get_snapshot(&self, cid: &str, before_seq: Option<usize>) -> Option<Value> {
        let guard = self.records.read();
        let rec = guard.get(cid)?;
        let msgs: Vec<&ConversationMessage> = match before_seq {
            Some(cut) => rec.messages.iter().filter(|m| m.seq < cut).collect(),
            None => rec.messages.iter().collect(),
        };
        let active_run = rec
            .turns
            .iter()
            .rev()
            .find(|t| t.state == "running")
            .and_then(|t| {
                t.run_id.as_ref().map(|rid| {
                    json!({
                        "run_id": rid,
                        "instruction": t.text.clone().unwrap_or_default(),
                    })
                })
            });
        Some(json!({
            "conversation_id": rec.metadata.conversation_id,
            "server_time": unix_now_s(),
            "history_cursor": Value::Null,
            "messages": msgs,
            "turns": rec.turns,
            "approvals": [],
            "metadata": rec.metadata,
            "share": Value::Null,
            "active_run": active_run,
        }))
    }

    pub fn update(
        &self,
        cid: &str,
        title: Option<String>,
        archived: Option<bool>,
    ) -> Result<ConversationMetadata, String> {
        let updated = {
            let mut guard = self.records.write();
            let rec = guard
                .get_mut(cid)
                .ok_or_else(|| "conversation_not_found".to_owned())?;
            if let Some(t) = title.map(|s| s.trim().to_owned()).filter(|s| !s.is_empty()) {
                rec.metadata.title = t.chars().take(80).collect();
            }
            if let Some(a) = archived {
                rec.metadata.archived = a;
            }
            rec.metadata.updated_at = unix_now_s();
            rec.clone()
        };
        self.persist(&updated);
        Ok(updated.metadata)
    }

    pub fn fork(&self, cid: &str, message_id: &str) -> Result<ConversationMetadata, String> {
        let now = unix_now_s();
        let forked = {
            let mut guard = self.records.write();
            let src = guard
                .get(cid)
                .ok_or_else(|| "conversation_not_found".to_owned())?;
            let cut_idx = src
                .messages
                .iter()
                .position(|m| m.id == message_id)
                .ok_or_else(|| "message_not_found".to_owned())?;
            let cut_seq = src.messages[cut_idx].seq;
            let new_id = format!("conv-{}", &uuid::Uuid::new_v4().simple().to_string()[..12]);
            let meta = ConversationMetadata {
                conversation_id: new_id.clone(),
                title: src.metadata.title.clone(),
                created_at: now,
                updated_at: now,
                archived: false,
                bot_id: src.metadata.bot_id.clone(),
                forked_from: Some(ConversationForkRef {
                    conversation_id: cid.to_owned(),
                    message_id: message_id.to_owned(),
                    title: src.metadata.title.clone(),
                    seq: cut_seq,
                }),
            };
            let rec = ConversationRecord {
                metadata: meta,
                messages: src.messages[..=cut_idx].to_vec(),
                turns: Vec::new(),
            };
            guard.insert(new_id, rec.clone());
            prune_excess(&mut guard, &self.root_dir);
            rec
        };
        self.persist(&forked);
        Ok(forked.metadata)
    }

    /// Record a new user message + running turn and return prior `(role, text)` history for prompt context.
    pub fn start_turn(
        &self,
        cid: &str,
        sub: TurnSubmission,
        run_id: &str,
    ) -> Result<(ConversationMessage, ConversationTurn, Vec<(String, String)>), String> {
        let now = unix_now_s();
        let turn_id = format!("turn-{}", &uuid::Uuid::new_v4().simple().to_string()[..10]);
        let (user_msg, turn, history, snapshot) = {
            let mut guard = self.records.write();
            let rec = guard
                .get_mut(cid)
                .ok_or_else(|| "conversation_not_found".to_owned())?;
            if rec.metadata.archived {
                return Err("conversation_archived".to_owned());
            }
            if rec.turns.iter().any(|t| t.state == "running") {
                return Err("conversation_active".to_owned());
            }
            let history: Vec<(String, String)> = rec
                .messages
                .iter()
                .filter(|m| m.role == "user" || m.role == "assistant")
                .rev()
                .take(MAX_HISTORY_TURNS_FOR_PROMPT * 2)
                .collect::<Vec<_>>()
                .into_iter()
                .rev()
                .map(|m| (m.role.clone(), m.text.clone()))
                .collect();

            let next_seq = rec.messages.last().map(|m| m.seq + 1).unwrap_or(1);
            let msg_id = if sub.message_id.trim().is_empty() {
                format!("msg-{}", &uuid::Uuid::new_v4().simple().to_string()[..10])
            } else {
                sub.message_id.trim().to_owned()
            };
            let user_msg = ConversationMessage {
                revision: 1,
                id: msg_id.clone(),
                seq: next_seq,
                role: "user".to_owned(),
                text: sub.text.clone(),
                turn_id: turn_id.clone(),
                run_id: Some(run_id.to_owned()),
                kind: Some("user_message".to_owned()),
                created_at: now,
                metadata: None,
            };
            let turn = ConversationTurn {
                turn_id: turn_id.clone(),
                state: "running".to_owned(),
                kind: Some("instruction".to_owned()),
                text: Some(sub.text.clone()),
                run_id: Some(run_id.to_owned()),
                message_id: Some(msg_id),
                reply_to_message_id: sub.reply_to_message_id,
                reply_quote: sub.reply_quote,
                failure_reason: None,
                model: sub.model,
                reasoning: sub.reasoning,
                permission_mode: sub.permission_mode.or_else(|| Some("default".to_owned())),
                started_at: Some(now),
                finished_at: None,
            };
            if rec.messages.is_empty() && rec.metadata.title == "新对话" {
                rec.metadata.title = sub.text.trim().chars().take(28).collect();
            }
            rec.messages.push(user_msg.clone());
            rec.turns.push(turn.clone());
            rec.metadata.updated_at = now;
            (user_msg, turn, history, rec.clone())
        };
        self.persist(&snapshot);
        Ok((user_msg, turn, history))
    }

    pub fn append_tool_message(
        &self,
        cid: &str,
        turn_id: &str,
        run_id: &str,
        tool_name: &str,
        args: &Value,
        ok: bool,
        result: &Value,
    ) -> Option<ConversationMessage> {
        let now = unix_now_s();
        let (msg, snapshot) = {
            let mut guard = self.records.write();
            let rec = guard.get_mut(cid)?;
            let next_seq = rec.messages.last().map(|m| m.seq + 1).unwrap_or(1);
            let msg = ConversationMessage {
                revision: 1,
                id: format!("tool-{}", &uuid::Uuid::new_v4().simple().to_string()[..10]),
                seq: next_seq,
                role: "tool".to_owned(),
                text: result.to_string().chars().take(500).collect(),
                turn_id: turn_id.to_owned(),
                run_id: Some(run_id.to_owned()),
                kind: Some("tool_call".to_owned()),
                created_at: now,
                metadata: Some(json!({
                    "tool_name": tool_name,
                    "status": if ok { "ok" } else { "error" },
                    "activity_state": if ok { "completed" } else { "failed" },
                    "activity_type": if tool_name.contains("navigate") || tool_name.contains("approach") || tool_name.contains("move_pixel") { "navigation" } else { "tool" },
                    "arguments": args,
                })),
            };
            rec.messages.push(msg.clone());
            rec.metadata.updated_at = now;
            (msg, rec.clone())
        };
        self.persist(&snapshot);
        Some(msg)
    }

    pub fn finish_turn(
        &self,
        cid: &str,
        turn_id: &str,
        run_id: &str,
        state: &str,
        assistant_reply: Option<String>,
        failure_reason: Option<String>,
    ) -> Option<(Option<ConversationMessage>, ConversationTurn)> {
        let now = unix_now_s();
        let (assistant_msg, turn_out, snapshot) = {
            let mut guard = self.records.write();
            let rec = guard.get_mut(cid)?;
            let assistant_msg = assistant_reply
                .filter(|s| !s.trim().is_empty())
                .map(|reply| {
                    let next_seq = rec.messages.last().map(|m| m.seq + 1).unwrap_or(1);
                    let m = ConversationMessage {
                        revision: 1,
                        id: format!("asst-{}", &uuid::Uuid::new_v4().simple().to_string()[..10]),
                        seq: next_seq,
                        role: "assistant".to_owned(),
                        text: reply,
                        turn_id: turn_id.to_owned(),
                        run_id: Some(run_id.to_owned()),
                        kind: Some("assistant_reply".to_owned()),
                        created_at: now,
                        metadata: None,
                    };
                    rec.messages.push(m.clone());
                    m
                });
            let turn = rec.turns.iter_mut().find(|t| t.turn_id == turn_id)?;
            if turn.state == "running" || turn.state == "queued" {
                turn.state = state.to_owned();
                turn.failure_reason = failure_reason;
                turn.finished_at = Some(now);
            }
            let turn_clone = turn.clone();
            rec.metadata.updated_at = now;
            (assistant_msg, turn_clone, rec.clone())
        };
        self.persist(&snapshot);
        Some((assistant_msg, turn_out))
    }

    pub fn find_turn_run_id(&self, cid: &str, turn_id: &str) -> Option<String> {
        let guard = self.records.read();
        let rec = guard.get(cid)?;
        rec.turns
            .iter()
            .find(|t| t.turn_id == turn_id)
            .and_then(|t| t.run_id.clone())
    }

    fn persist(&self, rec: &ConversationRecord) {
        if fs::create_dir_all(&self.root_dir).is_err() {
            return;
        }
        let Ok(bytes) = serde_json::to_vec_pretty(rec) else {
            return;
        };
        let fname = format!("{}.json", rec.metadata.conversation_id);
        let tmp = self
            .root_dir
            .join(format!(".{}-{}.tmp", rec.metadata.conversation_id, uuid::Uuid::new_v4().simple()));
        let dst = self.root_dir.join(fname);
        if fs::write(&tmp, bytes).is_ok() {
            let _ = fs::rename(&tmp, &dst);
        }
    }
}

fn load_all_from_disk(dir: &PathBuf) -> HashMap<String, ConversationRecord> {
    let mut out = HashMap::new();
    let Ok(entries) = fs::read_dir(dir) else {
        return out;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().and_then(|e| e.to_str()) != Some("json") {
            continue;
        }
        if let Ok(bytes) = fs::read(&path) {
            if let Ok(mut rec) = serde_json::from_slice::<ConversationRecord>(&bytes) {
                // Any turn still marked running after process restart becomes interrupted.
                for t in &mut rec.turns {
                    if t.state == "running" || t.state == "queued" {
                        t.state = "interrupted".to_owned();
                        t.finished_at = Some(unix_now_s());
                    }
                }
                out.insert(rec.metadata.conversation_id.clone(), rec);
            }
        }
    }
    out
}

fn prune_excess(map: &mut HashMap<String, ConversationRecord>, dir: &PathBuf) {
    if map.len() <= MAX_RETAINED_CONVERSATIONS {
        return;
    }
    let mut ids: Vec<(String, f64)> = map
        .values()
        .map(|r| (r.metadata.conversation_id.clone(), r.metadata.updated_at))
        .collect();
    ids.sort_by(|a, b| a.1.total_cmp(&b.1));
    let remove_count = map.len() - MAX_RETAINED_CONVERSATIONS;
    for (id, _) in ids.into_iter().take(remove_count) {
        map.remove(&id);
        let _ = fs::remove_file(dir.join(format!("{id}.json")));
    }
}

fn unix_now_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversation_store_persists_turns_search_and_fork() {
        let tmp = std::env::temp_dir().join(format!("lt_conv_{}", uuid::Uuid::new_v4().simple()));
        let store = ConversationStore::new(&tmp);

        let meta = store.create(Some("lingtu-default".to_owned()));
        assert_eq!(meta.title, "新对话");

        let (umsg, turn, hist) = store
            .start_turn(
                &meta.conversation_id,
                TurnSubmission {
                    message_id: "m1".to_owned(),
                    text: "帮我找粉色花瓶旁的吧台椅".to_owned(),
                    model: Some("gemini-2.5-flash".to_owned()),
                    reasoning: None,
                    permission_mode: None,
                    reply_to_message_id: None,
                    reply_quote: None,
                },
                "run-1",
            )
            .expect("start turn");
        assert!(hist.is_empty());
        assert_eq!(umsg.seq, 1);
        assert_eq!(turn.state, "running");

        let (amsg, finished) = store
            .finish_turn(
                &meta.conversation_id,
                &turn.turn_id,
                "run-1",
                "completed",
                Some("已贴近 0.70 米并确认找到吧台椅。".to_owned()),
                None,
            )
            .expect("finish");
        assert_eq!(finished.state, "completed");
        assert_eq!(amsg.unwrap().seq, 2);

        // Reload from disk and verify search + fork + multi-turn history carryover.
        let reloaded = ConversationStore::new(&tmp);
        let hits = reloaded.search("吧台椅", false, Some("lingtu-default"));
        assert_eq!(hits.len(), 2);

        let forked = reloaded.fork(&meta.conversation_id, "m1").expect("fork");
        assert_ne!(forked.conversation_id, meta.conversation_id);
        assert_eq!(forked.forked_from.unwrap().seq, 1);

        let (_, _, hist2) = reloaded
            .start_turn(
                &meta.conversation_id,
                TurnSubmission {
                    message_id: "m2".to_owned(),
                    text: "再去看看灭火器".to_owned(),
                    model: None,
                    reasoning: None,
                    permission_mode: None,
                    reply_to_message_id: None,
                    reply_quote: None,
                },
                "run-2",
            )
            .expect("second turn");
        assert_eq!(hist2.len(), 2);
        assert_eq!(hist2[0].0, "user");
        assert_eq!(hist2[1].0, "assistant");

        let _ = fs::remove_dir_all(&tmp);
    }
}
