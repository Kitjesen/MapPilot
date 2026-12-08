//! Pure-Rust VLM backend routing person-following visual verification through `doso-voice-gateway`
//! (`X-Voice-Purpose: vision`) with zero vendor API keys on the robot.

use std::sync::Arc;
use std::time::Duration;

use lingtu_cloud_ai::{DosoGatewayClient, DEFAULT_VISION_PURPOSE};
use serde_json::{json, Value};

use super::{BoxFuture, VlmBackend};

pub struct DosoGatewayVlmBackend {
    client: Arc<DosoGatewayClient>,
    purpose: String,
    timeout: Duration,
}

impl DosoGatewayVlmBackend {
    pub fn new(client: Arc<DosoGatewayClient>) -> Self {
        Self {
            client,
            purpose: DEFAULT_VISION_PURPOSE.to_owned(),
            timeout: Duration::from_secs(30),
        }
    }

    pub fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout.max(Duration::from_millis(200));
        self
    }
}

impl VlmBackend for DosoGatewayVlmBackend {
    fn is_available(&self) -> bool {
        self.client.has_credentials()
    }

    fn chat<'a>(
        &'a self,
        messages: Value,
        temperature: f64,
    ) -> BoxFuture<'a, Result<String, String>> {
        Box::pin(async move {
            let payload = json!({
                "model": self.purpose,
                "messages": messages,
                "temperature": temperature,
                "stream": false,
            });
            let (resp, _meta) = self
                .client
                .chat_raw(&self.purpose, payload, Some(self.timeout))
                .await
                .map_err(|e| format!("doso_gateway_vlm_failed:{e}"))?;
            if let Some(txt) = resp.get("text").and_then(Value::as_str) {
                return Ok(txt.to_owned());
            }
            if let Some(content) = resp
                .get("choices")
                .and_then(Value::as_array)
                .and_then(|arr| arr.first())
                .and_then(|c| c.get("message"))
                .and_then(|m| m.get("content"))
                .and_then(Value::as_str)
            {
                return Ok(content.to_owned());
            }
            Err("vlm_invalid_response".to_owned())
        })
    }
}
