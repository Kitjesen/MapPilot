//! Retained Follow task records and child navigation bookkeeping.

use std::collections::{HashMap, VecDeque};

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChildNavTask {
    pub request_id: String,
    pub state: String,
    pub terminal: bool,
    #[serde(default)]
    pub accepted: Option<bool>,
    #[serde(default)]
    pub reason: String,
    #[serde(default)]
    pub cancel_state: Option<String>,
    #[serde(default)]
    pub cancel_reason: Option<String>,
    #[serde(default)]
    pub native_status: Option<Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FollowTaskRecord {
    pub follow_task_id: String,
    pub product_session_id: String,
    pub request_id: String,
    pub client_id: String,
    pub target: String,
    pub target_id: String,
    pub state: String,
    pub terminal: bool,
    pub result: Option<String>,
    pub reason: String,
    pub require_confirmation: bool,
    pub confirmation_required: bool,
    pub confirmed_target_id: Option<String>,
    pub child_order: VecDeque<String>,
    pub children: HashMap<String, ChildNavTask>,
    pub created_at: f64,
    pub finished_at: Option<f64>,
    pub phase: String,
    pub details: Option<Value>,
}

#[derive(Debug)]
pub struct FollowTaskLedger {
    retention: usize,
    order: VecDeque<String>,
    tasks: HashMap<String, FollowTaskRecord>,
}

impl FollowTaskLedger {
    pub fn new(retention: usize) -> Self {
        Self {
            retention: retention.max(1),
            order: VecDeque::new(),
            tasks: HashMap::new(),
        }
    }

    pub fn retention_label(&self) -> String {
        format!("host_last_{}_executions", self.retention)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn create(
        &mut self,
        follow_task_id: String,
        product_session_id: String,
        request_id: String,
        client_id: String,
        target: String,
        target_id: String,
        require_confirmation: bool,
        created_at: f64,
    ) -> &mut FollowTaskRecord {
        let task = FollowTaskRecord {
            follow_task_id: follow_task_id.clone(),
            product_session_id,
            request_id,
            client_id,
            target,
            target_id,
            state: "running".to_owned(),
            terminal: false,
            result: None,
            reason: String::new(),
            require_confirmation,
            confirmation_required: require_confirmation,
            confirmed_target_id: None,
            child_order: VecDeque::new(),
            children: HashMap::new(),
            created_at,
            finished_at: None,
            phase: String::new(),
            details: None,
        };
        if !self.tasks.contains_key(&follow_task_id) {
            self.order.push_back(follow_task_id.clone());
        }
        self.tasks.insert(follow_task_id.clone(), task);
        while self.tasks.len() > self.retention {
            if let Some(evicted) = self.order.pop_front() {
                self.tasks.remove(&evicted);
            } else {
                break;
            }
        }
        self.tasks.get_mut(&follow_task_id).expect("inserted task")
    }

    pub fn get(&self, follow_task_id: &str) -> Option<&FollowTaskRecord> {
        self.tasks.get(follow_task_id)
    }

    pub fn get_mut(&mut self, follow_task_id: &str) -> Option<&mut FollowTaskRecord> {
        self.tasks.get_mut(follow_task_id)
    }

    pub fn find_request(&self, request_id: &str, client_id: &str) -> Option<&FollowTaskRecord> {
        self.order.iter().find_map(|id| {
            let task = self.tasks.get(id)?;
            (task.request_id == request_id && task.client_id == client_id).then_some(task)
        })
    }

    pub fn snapshot(
        &self,
        follow_task_id: &str,
        current: bool,
        details: Option<&Value>,
        phase: &str,
        reason: &str,
    ) -> Option<Value> {
        let task = self.tasks.get(follow_task_id)?;
        let ops: Vec<&str> = if task.terminal {
            Vec::new()
        } else if task.confirmation_required {
            vec!["confirm", "cancel"]
        } else {
            vec!["cancel"]
        };
        let children_map: serde_json::Map<String, Value> = task
            .children
            .iter()
            .map(|(k, v)| {
                let mut child_obj = json!({
                    "request_id": v.request_id,
                    "state": v.state,
                    "terminal": v.terminal,
                });
                if let Some(obj) = child_obj.as_object_mut() {
                    if let Some(acc) = v.accepted {
                        obj.insert("accepted".to_owned(), Value::Bool(acc));
                    }
                    if !v.reason.is_empty() {
                        obj.insert("reason".to_owned(), Value::String(v.reason.clone()));
                    }
                    if let Some(ref cs) = v.cancel_state {
                        obj.insert("cancel_state".to_owned(), Value::String(cs.clone()));
                    }
                    if let Some(ref cr) = v.cancel_reason {
                        obj.insert("cancel_reason".to_owned(), Value::String(cr.clone()));
                    }
                    if let Some(ref ns) = v.native_status {
                        obj.insert("native_status".to_owned(), ns.clone());
                    }
                }
                (k.clone(), child_obj)
            })
            .collect();

        let eff_phase = if current && !task.terminal {
            phase
        } else {
            task.phase.as_str()
        };
        let eff_reason = if current && !task.terminal && task.state != "cancelling" {
            reason
        } else {
            task.reason.as_str()
        };
        let eff_details = if current && !task.terminal {
            details.cloned().unwrap_or_else(|| json!({}))
        } else {
            task.details.clone().unwrap_or(Value::Null)
        };

        let mut obj = json!({
            "follow_task_id": task.follow_task_id,
            "product_session_id": task.product_session_id,
            "request_id": task.request_id,
            "target": task.target,
            "target_id": task.target_id,
            "state": task.state,
            "terminal": task.terminal,
            "result": task.result,
            "reason": eff_reason,
            "require_confirmation": task.require_confirmation,
            "confirmation_required": task.confirmation_required,
            "children": Value::Object(children_map),
            "created_at": task.created_at,
            "found": true,
            "kind": "follow",
            "available_operations": ops,
            "retention": self.retention_label(),
        });
        if let Some(map) = obj.as_object_mut() {
            if let Some(ref cid) = task.confirmed_target_id {
                map.insert("confirmed_target_id".to_owned(), Value::String(cid.clone()));
            }
            if let Some(fin) = task.finished_at {
                map.insert("finished_at".to_owned(), json!(fin));
            }
            if !eff_phase.is_empty() || (current && !task.terminal) {
                map.insert("phase".to_owned(), Value::String(eff_phase.to_owned()));
            }
            if !eff_details.is_null() {
                map.insert("details".to_owned(), eff_details);
            }
        }
        Some(obj)
    }

    pub fn add_child(&mut self, follow_task_id: &str, child_id: String, child: ChildNavTask) {
        let Some(task) = self.tasks.get_mut(follow_task_id) else {
            return;
        };
        if !task.children.contains_key(&child_id) {
            task.child_order.push_back(child_id.clone());
        }
        task.children.insert(child_id, child);
    }

    pub fn trim_child_history(&mut self, follow_task_id: &str) {
        let Some(task) = self.tasks.get_mut(follow_task_id) else {
            return;
        };
        let completed_keys: Vec<String> = task
            .child_order
            .iter()
            .filter(|k| task.children.get(*k).is_some_and(|c| c.terminal))
            .cloned()
            .collect();
        if completed_keys.len() > 128 {
            let remove_cnt = completed_keys.len() - 128;
            for key in &completed_keys[..remove_cnt] {
                task.children.remove(key);
            }
            task.child_order.retain(|k| task.children.contains_key(k));
        }
    }

    pub fn finish_cancel(
        &mut self,
        follow_task_id: &str,
        details: Value,
        finished_at: f64,
    ) -> bool {
        let Some(task) = self.tasks.get_mut(follow_task_id) else {
            return false;
        };
        if task.state != "cancelling" {
            return false;
        }
        task.state = "cancelled".to_owned();
        task.terminal = true;
        task.result = Some("cancelled".to_owned());
        task.finished_at = Some(finished_at);
        task.phase = "cancelled".to_owned();
        task.details = Some(details);
        true
    }
}
