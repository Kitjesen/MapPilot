use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use base64::engine::general_purpose::STANDARD as BASE64;
use base64::Engine;
use serde_json::{json, Value};

use crate::http_client::http_json_request;
use crate::png_codec::{decode_png, encode_rgb_png, RgbImage};
use crate::policy::{clean_label, SurfaceRule};

const SURFACE_ANALYSIS_PROMPT: &str = "\
Analyze this image taken by an onboard camera of a quadruped robot to identify walkable paths, \
ground surface types, and obstacles.\n\
Output 4 to 8 concise lowercase English labels recognizable by an open-vocabulary segmenter \
(for example: road, asphalt, concrete, sidewalk, dirt_path, grass, gravel, sand, mud, \
water_puddle, pothole, hole, ditch, rock, snow, wall, fence, barrier, tree, bush, person, car).\n\
Rules:\n\
- Avoid synonyms for the same surface. Always use \"dirt_path\" for bare dirt trails, \"rock\" for boulders/rocks, and \"water_puddle\" for standing water/puddles/spills.\n\
- Do NOT use directional words (left, right, ahead).\n\
- Return STRICT JSON only (no markdown wrapper) with this schema:\n\
{\"description\":\"brief scene description\",\"labels\":{\"<category>\":{\"risk\":<0..1>,\"steppable\":<0..1>,\"preferred_area\":<0..1>}}}\n\
Defaults:\n\
- road, asphalt, concrete, sidewalk, dirt_path: risk=0.0, steppable=1.0, assign preferred_area=1.0 ONLY to the single safest main path and 0.0 elsewhere.\n\
- grass: risk=0.25, steppable=1.0, preferred_area=0.0.\n\
- gravel, sand: risk=0.40, steppable=1.0, preferred_area=0.0.\n\
- water_puddle, mud, pothole, hole, ditch, rock, wall, fence, barrier, tree, person, car: risk=1.0, steppable=0.0, preferred_area=0.0.";

#[derive(Clone, Debug)]
pub struct SegMask {
    pub width: u32,
    pub height: u32,
    pub vocab: Vec<String>,
    pub argmax: Vec<u8>,
    pub risk: Vec<u8>,
    pub steppable: Vec<u8>,
    pub preferred: Vec<u8>,
    pub argmax_pct: BTreeMap<String, f32>,
    pub infer_ms: f64,
}

pub trait SurfaceSegmenter: Send + Sync {
    fn segment(
        &self,
        rgb: &RgbImage,
        labels: &BTreeMap<String, SurfaceRule>,
    ) -> Result<SegMask, String>;

    fn endpoint_label(&self) -> String;
}

/// Re-maps an existing segmentation mask's per-pixel class indices against updated rules in < 1 ms.
pub fn rescore_mask(mask: &SegMask, labels: &BTreeMap<String, SurfaceRule>) -> (Vec<u8>, Vec<u8>, Vec<u8>) {
    let n = mask.argmax.len();
    let mut lut: Vec<Option<(u8, u8, u8)>> = Vec::with_capacity(mask.vocab.len());
    for entry in &mask.vocab {
        let key = clean_label(entry);
        let mapped = labels
            .get(&key)
            .copied()
            .or_else(|| (key == "boulder").then(|| labels.get("rock").copied()).flatten())
            .map(SurfaceRule::to_u8);
        lut.push(mapped);
    }

    let mut risk = mask.risk.clone();
    let mut steppable = mask.steppable.clone();
    let mut preferred = mask.preferred.clone();
    if risk.len() == n && steppable.len() == n && preferred.len() == n {
        for i in 0..n {
            let cls = mask.argmax[i] as usize;
            if let Some(Some((r, s, p))) = lut.get(cls).copied() {
                risk[i] = r;
                steppable[i] = s;
                preferred[i] = p;
            }
        }
    }
    (risk, steppable, preferred)
}

#[derive(Clone, Debug)]
pub struct HttpSegmenter {
    base_url: String,
    softmax_temperature: f32,
    timeout: Duration,
}

impl HttpSegmenter {
    pub fn new(base_url: impl Into<String>, softmax_temperature: f32, timeout: Duration) -> Self {
        let url = base_url.into().trim().trim_end_matches('/').to_owned();
        Self {
            base_url: url,
            softmax_temperature: softmax_temperature.clamp(0.01, 5.0),
            timeout,
        }
    }
}

impl SurfaceSegmenter for HttpSegmenter {
    fn endpoint_label(&self) -> String {
        self.base_url.clone()
    }

    fn segment(
        &self,
        rgb: &RgbImage,
        labels: &BTreeMap<String, SurfaceRule>,
    ) -> Result<SegMask, String> {
        if labels.is_empty() {
            return Err("surface labels map must not be empty".to_owned());
        }
        let png_bytes = encode_rgb_png(rgb)?;
        let image_b64 = BASE64.encode(&png_bytes);

        let mut wire_labels: BTreeMap<String, SurfaceRule> = BTreeMap::new();
        for (k, v) in labels {
            let key = if k.eq_ignore_ascii_case("boulder") {
                "rock".to_owned()
            } else {
                k.replace('_', " ")
            };
            if let Some(prev) = wire_labels.get_mut(&key) {
                prev.risk = prev.risk.max(v.risk);
                prev.steppable = prev.steppable.min(v.steppable);
                prev.preferred_area = prev.preferred_area.min(v.preferred_area);
            } else {
                wire_labels.insert(key, *v);
            }
        }

        let payload = json!({
            "image_b64": image_b64,
            "labels": wire_labels,
            "softmax_temperature": self.softmax_temperature,
        });
        let body = serde_json::to_vec(&payload)
            .map_err(|e| format!("serialize segment request failed: {e}"))?;
        let url = format!("{}/segment", self.base_url);
        let resp = http_json_request(
            "POST",
            &url,
            &[("Content-Type", "application/json")],
            Some(&body),
            self.timeout,
            0,
            Duration::from_millis(500),
        )?;

        if resp.get("ok").and_then(Value::as_bool) != Some(true) {
            return Err(format!("segmentation backend error: {resp}"));
        }

        let ch_b64 = resp
            .get("channels_png_b64")
            .and_then(Value::as_str)
            .ok_or_else(|| "missing channels_png_b64".to_owned())?;
        let ch_png = decode_png(
            &BASE64
                .decode(ch_b64)
                .map_err(|e| format!("invalid channels_png_b64: {e}"))?,
        )?;
        if ch_png.channels < 3 {
            return Err(format!("channels PNG must have >=3 channels, got {}", ch_png.channels));
        }

        let arg_b64 = resp
            .get("argmax_png_b64")
            .and_then(Value::as_str)
            .ok_or_else(|| "missing argmax_png_b64".to_owned())?;
        let arg_png = decode_png(
            &BASE64
                .decode(arg_b64)
                .map_err(|e| format!("invalid argmax_png_b64: {e}"))?,
        )?;
        if arg_png.width != ch_png.width || arg_png.height != ch_png.height {
            return Err("argmax PNG dimensions do not match channels PNG".to_owned());
        }

        let px_count = (ch_png.width as usize) * (ch_png.height as usize);
        let ch_step = ch_png.channels as usize;
        let mut risk = Vec::with_capacity(px_count);
        let mut steppable = Vec::with_capacity(px_count);
        let mut preferred = Vec::with_capacity(px_count);
        for i in 0..px_count {
            let base = i * ch_step;
            risk.push(ch_png.data[base]);
            steppable.push(ch_png.data[base + 1]);
            preferred.push(ch_png.data[base + 2]);
        }

        let arg_step = arg_png.channels as usize;
        let argmax = if arg_step == 1 {
            arg_png.data
        } else {
            (0..px_count).map(|i| arg_png.data[i * arg_step]).collect()
        };

        let vocab = resp
            .get("vocab")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_str().map(str::to_owned))
                    .collect()
            })
            .unwrap_or_default();

        let mut argmax_pct = BTreeMap::new();
        if let Some(obj) = resp.get("argmax_pct").and_then(Value::as_object) {
            for (k, v) in obj {
                if let Some(num) = v.as_f64() {
                    argmax_pct.insert(k.clone(), num as f32);
                }
            }
        }
        let infer_ms = resp.get("infer_ms").and_then(Value::as_f64).unwrap_or(0.0);

        Ok(SegMask {
            width: ch_png.width,
            height: ch_png.height,
            vocab,
            argmax,
            risk,
            steppable,
            preferred,
            argmax_pct,
            infer_ms,
        })
    }
}

#[derive(Clone, Debug)]
pub struct VlmPriorResult {
    pub description: String,
    pub labels: BTreeMap<String, SurfaceRule>,
    pub latency_ms: f64,
}

pub trait VlmPriorClient: Send + Sync {
    fn configured(&self) -> bool;
    fn analyze(&self, rgb: &RgbImage, extra_prompt: &str) -> Result<VlmPriorResult, String>;
}

#[derive(Clone, Debug)]
pub struct OpenAiVlmConfig {
    pub base_url: String,
    pub model: String,
    pub api_key: String,
    pub timeout: Duration,
    pub max_retries: usize,
    pub retry_backoff: Duration,
    pub max_tokens: u32,
}

pub struct OpenAiVlmClient {
    cfg: OpenAiVlmConfig,
}

impl OpenAiVlmClient {
    pub fn new(mut cfg: OpenAiVlmConfig) -> Self {
        cfg.base_url = cfg.base_url.trim().trim_end_matches('/').to_owned();
        Self { cfg }
    }
}

pub fn parse_vlm_labels_json(raw_text: &str) -> Result<(String, BTreeMap<String, SurfaceRule>), String> {
    let mut text = raw_text.trim();
    if let Some(fence_start) = text.find("```") {
        let after = &text[fence_start + 3..];
        let body_start = after.find('\n').map_or(0, |n| n + 1);
        if let Some(fence_end) = after[body_start..].find("```") {
            text = after[body_start..body_start + fence_end].trim();
        }
    }
    let start = text
        .find('{')
        .ok_or_else(|| "VLM response did not contain a JSON object".to_owned())?;
    let end = text
        .rfind('}')
        .filter(|&e| e > start)
        .ok_or_else(|| "VLM response JSON object truncated".to_owned())?;

    let root: Value = serde_json::from_str(&text[start..=end])
        .map_err(|e| format!("invalid VLM JSON: {e}"))?;
    let desc = root
        .get("description")
        .and_then(Value::as_str)
        .unwrap_or("")
        .trim()
        .to_owned();
    let labels_obj = root
        .get("labels")
        .and_then(Value::as_object)
        .or_else(|| root.as_object())
        .ok_or_else(|| "VLM JSON missing 'labels' dictionary".to_owned())?;

    let mut parsed = BTreeMap::new();
    for (raw_k, raw_v) in labels_obj {
        if raw_k == "description" || raw_k == "labels" {
            continue;
        }
        let Some(entry) = raw_v.as_object() else {
            continue;
        };
        let key = clean_label(raw_k);
        if key.is_empty() {
            continue;
        }
        let Some(r) = entry.get("risk").and_then(Value::as_f64) else {
            continue;
        };
        let Some(s) = entry.get("steppable").and_then(Value::as_f64) else {
            continue;
        };
        let p = entry
            .get("preferred_area")
            .or_else(|| entry.get("preferred"))
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        if let Ok(rule) = (SurfaceRule {
            risk: r as f32,
            steppable: s as f32,
            preferred_area: p as f32,
        })
        .clamped()
        {
            parsed.insert(key, rule);
        }
    }
    if parsed.is_empty() {
        return Err("VLM response contained no valid surface labels".to_owned());
    }
    Ok((desc, parsed))
}

impl VlmPriorClient for OpenAiVlmClient {
    fn configured(&self) -> bool {
        !self.cfg.api_key.trim().is_empty() && !self.cfg.base_url.is_empty()
    }

    fn analyze(&self, rgb: &RgbImage, extra_prompt: &str) -> Result<VlmPriorResult, String> {
        if !self.configured() {
            return Err("missing VLM API key or base URL".to_owned());
        }
        let png_bytes = encode_rgb_png(rgb)?;
        let image_b64 = BASE64.encode(&png_bytes);
        let mut prompt = SURFACE_ANALYSIS_PROMPT.to_owned();
        let note = extra_prompt.trim();
        if !note.is_empty() {
            prompt.push_str("\n\nOperator surface preferences:\n");
            prompt.push_str(note);
        }

        let mut payload = json!({
            "model": self.cfg.model,
            "messages": [{
                "role": "user",
                "content": [
                    {"type": "text", "text": prompt},
                    {"type": "image_url", "image_url": {"url": format!("data:image/png;base64,{image_b64}")}}
                ]
            }],
            "max_tokens": self.cfg.max_tokens,
        });
        let lower_model = self.cfg.model.to_ascii_lowercase();
        if lower_model == "kimi-k2.5" || lower_model == "kimi-k2.6" {
            payload["thinking"] = json!({"type": "disabled"});
            payload["response_format"] = json!({"type": "json_object"});
        } else if lower_model.starts_with("kimi-k3") {
            payload["reasoning_effort"] = json!("low");
            payload["response_format"] = json!({"type": "json_object"});
        } else {
            payload["temperature"] = json!(0.2);
        }

        let body = serde_json::to_vec(&payload)
            .map_err(|e| format!("serialize VLM request failed: {e}"))?;
        let auth = format!("Bearer {}", self.cfg.api_key.trim());
        let url = format!("{}/chat/completions", self.cfg.base_url);
        let t0 = Instant::now();
        let resp = http_json_request(
            "POST",
            &url,
            &[
                ("Content-Type", "application/json"),
                ("Authorization", &auth),
            ],
            Some(&body),
            self.cfg.timeout,
            self.cfg.max_retries,
            self.cfg.retry_backoff,
        )?;
        let latency_ms = (t0.elapsed().as_secs_f64() * 1000.0 * 10.0).round() / 10.0;

        let content = resp
            .get("choices")
            .and_then(Value::as_array)
            .and_then(|c| c.first())
            .and_then(|first| first.get("message"))
            .and_then(|m| m.get("content"))
            .ok_or_else(|| format!("VLM response missing message content: {resp}"))?;
        let text = match content {
            Value::String(s) => s.clone(),
            Value::Array(parts) => parts
                .iter()
                .filter_map(|p| p.get("text").and_then(Value::as_str))
                .collect::<Vec<_>>()
                .join("\n"),
            other => return Err(format!("unexpected VLM content type: {other}")),
        };
        let (description, labels) = parse_vlm_labels_json(&text)?;
        Ok(VlmPriorResult {
            description,
            labels,
            latency_ms,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::thread;

    #[test]
    fn parse_vlm_json_handles_fences_and_rescore_updates_pixels() {
        let raw = r#"```json
{"description":"dirt trail next to puddle","labels":{"Dirt Path":{"risk":0.0,"steppable":1.0,"preferred_area":1.0},"water puddle!":{"risk":1.0,"steppable":0.0,"preferred_area":0.0},"other":{"risk":0.5,"steppable":0.5}}}
```"#;
        let (desc, rules) = parse_vlm_labels_json(raw).unwrap();
        assert_eq!(desc, "dirt trail next to puddle");
        assert_eq!(rules.len(), 2);
        assert_eq!(rules["dirt_path"].preferred_area, 1.0);

        let mask = SegMask {
            width: 2,
            height: 1,
            vocab: vec!["dirt path".into(), "water puddle".into()],
            argmax: vec![0, 1],
            risk: vec![0, 255],
            steppable: vec![255, 0],
            preferred: vec![255, 0],
            argmax_pct: BTreeMap::new(),
            infer_ms: 4.0,
        };
        let mut updated = rules;
        updated.insert(
            "dirt_path".into(),
            SurfaceRule {
                risk: 1.0,
                steppable: 0.0,
                preferred_area: 0.0,
            },
        );
        let (r, s, p) = rescore_mask(&mask, &updated);
        assert_eq!(r, vec![255, 255]);
        assert_eq!(s, vec![0, 0]);
        assert_eq!(p, vec![0, 0]);
    }

    #[test]
    fn http_segmenter_and_vlm_client_roundtrip_mock_server() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let handle = thread::spawn(move || {
            for idx in 0..2 {
                let (mut sock, _) = listener.accept().unwrap();
                let mut req_buf = Vec::new();
                let mut tmp = [0u8; 4096];
                let mut expected_total: Option<usize> = None;
                loop {
                    let n = sock.read(&mut tmp).unwrap_or(0);
                    if n == 0 {
                        break;
                    }
                    req_buf.extend_from_slice(&tmp[..n]);
                    if expected_total.is_none() {
                        if let Some(sep) = req_buf.windows(4).position(|w| w == b"\r\n\r\n") {
                            let head = String::from_utf8_lossy(&req_buf[..sep]);
                            let cl = head
                                .lines()
                                .find_map(|l| {
                                    let (k, v) = l.split_once(':')?;
                                    k.trim()
                                        .eq_ignore_ascii_case("content-length")
                                        .then(|| v.trim().parse::<usize>().ok())?
                                })
                                .unwrap_or(0);
                            expected_total = Some(sep + 4 + cl);
                        }
                    }
                    if expected_total.is_some_and(|total| req_buf.len() >= total) {
                        break;
                    }
                }
                let body = if idx == 0 {
                    json!({
                        "choices": [{
                            "message": {
                                "content": r#"{"description":"gravel trail","labels":{"gravel":{"risk":0.0,"steppable":1.0,"preferred_area":1.0}}}"#
                            }
                        }]
                    })
                } else {
                    let ch_img = RgbImage::new(2, 2, vec![10, 240, 255].repeat(4)).unwrap();
                    let ch_png = encode_rgb_png(&ch_img).unwrap();
                    let arg_img = RgbImage::new(2, 2, vec![0, 0, 0].repeat(4)).unwrap();
                    let arg_png = encode_rgb_png(&arg_img).unwrap();
                    json!({
                        "ok": true,
                        "vocab": ["gravel"],
                        "argmax_pct": {"gravel": 100.0},
                        "infer_ms": 6.5,
                        "channels_png_b64": BASE64.encode(ch_png),
                        "argmax_png_b64": BASE64.encode(arg_png),
                    })
                };
                let bytes = serde_json::to_vec(&body).unwrap();
                let hdr = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    bytes.len()
                );
                sock.write_all(hdr.as_bytes()).unwrap();
                sock.write_all(&bytes).unwrap();
                let _ = sock.flush();
                let _ = sock.shutdown(std::net::Shutdown::Write);
            }
        });

        let base = format!("http://127.0.0.1:{port}");
        let vlm = OpenAiVlmClient::new(OpenAiVlmConfig {
            base_url: base.clone(),
            model: "kimi-k3.1-pro".into(),
            api_key: "test-key".into(),
            timeout: Duration::from_secs(2),
            max_retries: 0,
            retry_backoff: Duration::from_millis(10),
            max_tokens: 512,
        });
        let rgb = RgbImage::new(2, 2, vec![120; 12]).unwrap();
        let vlm_res = vlm.analyze(&rgb, "prefer gravel").unwrap();
        assert_eq!(vlm_res.description, "gravel trail");
        assert!(vlm_res.labels.contains_key("gravel"));

        let seg = HttpSegmenter::new(base, 0.15, Duration::from_secs(2));
        let mask = seg.segment(&rgb, &vlm_res.labels).unwrap();
        assert_eq!(mask.width, 2);
        assert_eq!(mask.height, 2);
        assert_eq!(mask.risk, vec![10; 4]);
        assert_eq!(mask.preferred, vec![255; 4]);
        handle.join().unwrap();
    }
}
