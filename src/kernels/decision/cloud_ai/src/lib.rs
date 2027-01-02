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
pub mod conversations;
pub mod geo;
pub mod http_client;
pub mod spatial_memory;
pub mod spatial_raycast;

pub use agent::{
    AgentLifecycleEvent, AgentRunRecord, AgentRunState, AgentStep, BoxFuture, RobotAgentRuntime,
    RobotToolExecutor, SubmitReceipt,
};
pub use auth::{
    canonical_challenge_json, decode_signed_token_exp, sign_ed25519_pkcs8_pem, DosoAuthConfig,
    GatewayTokenCache,
};
pub use client::{
    detect_image_mime, multimodal_user_message, multimodal_user_message_multi, ChatMeta,
    ChatRequest, ChatResponse, CloudAiError, DosoGatewayClient, DosoGatewayConfig, HealthzReport,
    StreamEvent, TokenUsage, ToolCall, DEFAULT_NAV_PURPOSE, DEFAULT_VISION_PURPOSE,
};
pub use conversations::{
    ConversationForkRef, ConversationMessage, ConversationMetadata, ConversationRecord,
    ConversationSearchHit, ConversationStore, ConversationTurn, TurnSubmission,
};
pub use http_client::{normalize_gateway_urls, GatewayUrls};
pub use spatial_memory::{
    MemoryQueryMatch, NavTraceLogger, SpatialMemoryStore, SpatialSite, SpatialSiteStatus,
    PATROL_KEYFRAME_LABEL,
};
pub use spatial_raycast::{
    plan_terminal_approach, project_pixel_to_3d, raycast_points_dda, CameraModel, RaycastConfig,
    RaycastGoal, TerminalApproachPlan, DEFAULT_ARRIVAL_THRESHOLD_M, DEFAULT_WALL_STANDOFF_M,
};
