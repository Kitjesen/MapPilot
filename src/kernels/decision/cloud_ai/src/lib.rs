//! Pure-Rust DOSO Cloud AI Gateway client & ReAct robot navigation agent.
//!
//! Replaces Python `LLMModule` / `sdk_agent` / `model_connections.json` on the robot:
//! - Zero third-party vendor API keys stored on the robot.
//! - Native Ed25519 (`ring`) challenge signing for short-lived `doso1.*` tokens with
//!   75% TTL refresh and HTTP `Date` clock-skew recovery.
//! - OpenAI-compatible HTTP & SSE streaming client targeting `doso-voice-gateway`
//!   with `X-Device-Id`, `X-Voice-Purpose` (`nav_plan` | `vision` | `chat` | `digest`),
//!   and `X-Doso-*` routing observability headers.
//! - Bounded pure-Rust ReAct tool-calling loop (`RobotAgentRuntime`) wired directly to
//!   native Rust navigation, maps/POIs, camera VLM inspection, and follow controllers.

pub mod agent;
pub mod auth;
pub mod client;
pub mod geo;
pub mod http_client;

pub use agent::{
    AgentRunRecord, AgentRunState, AgentStep, BoxFuture, RobotAgentRuntime, RobotToolExecutor,
    SubmitReceipt,
};
pub use auth::{
    canonical_challenge_json, decode_signed_token_exp, sign_ed25519_pkcs8_pem, DosoAuthConfig,
    GatewayTokenCache,
};
pub use client::{
    ChatMeta, ChatRequest, ChatResponse, CloudAiError, DosoGatewayClient, DosoGatewayConfig,
    HealthzReport, StreamEvent, ToolCall, TokenUsage, DEFAULT_NAV_PURPOSE, DEFAULT_VISION_PURPOSE,
};
pub use http_client::{normalize_gateway_urls, GatewayUrls};
