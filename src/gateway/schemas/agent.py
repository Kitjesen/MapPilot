"""Agent instruction, conversation, model provider, and workspace Gateway schemas."""

from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, field_validator, model_validator

from .common import GATEWAY_MAP_FRAME_ID, GatewayResponseModel

class InstructionRequest(BaseModel):
    text: str = Field(min_length=1, max_length=1024)
    run_id: str | None = Field(default=None, max_length=128)
    control_only: bool = False
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class AgentTaskCancelRequest(BaseModel):
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class ConversationMapContext(BaseModel):
    model_config = ConfigDict(extra="forbid")
    map_id: str = Field(min_length=1, max_length=128)
    content_epoch: int = Field(gt=0, strict=True)
    selection: dict[Literal["min", "max"], tuple[FiniteFloat, FiniteFloat, FiniteFloat]] | None = None

    @field_validator("selection")
    @classmethod
    def valid_selection(cls, value):
        if value is not None and (set(value) != {"min", "max"}
                                  or any(a > b for a, b in zip(value["min"], value["max"]))):
            raise ValueError("selection requires ordered min/max coordinates")
        return value


class ConversationMessageRequest(BaseModel):
    enqueue: bool = False
    message_id: str = Field(min_length=1, max_length=128)
    text: str = Field(default="", max_length=8000)
    reply_to_message_id: str | None = Field(default=None, min_length=1, max_length=128)
    reply_quote: str | None = Field(default=None, min_length=1)
    client_id: str = Field(default="web", max_length=128)
    model: str | None = Field(default=None, min_length=1, max_length=256)
    reasoning: str = Field(default="default", min_length=1, max_length=32)
    permission_mode: Literal["read_only", "default", "full_access"] = "default"
    persona: str = Field(default="", max_length=2000)
    attachment_ids: list[str] = Field(default_factory=list, max_length=4)
    map_context: ConversationMapContext | None = None
    workspace_id: str | None = Field(default=None, min_length=1, max_length=64)

    @field_validator("message_id")
    @classmethod
    def reject_blank(cls, value: str) -> str:
        if not value.strip():
            raise ValueError("must not be blank")
        return value

    @field_validator("workspace_id")
    @classmethod
    def normalize_workspace_id(cls, value: str | None) -> str | None:
        if value is None:
            return None
        cleaned = value.strip()
        if not cleaned:
            raise ValueError("must not be blank")
        return cleaned

    @model_validator(mode="after")
    def require_content(self) -> ConversationMessageRequest:
        if not self.text.strip() and not self.attachment_ids:
            raise ValueError("text or attachments required")
        if any(not value.strip() or len(value) > 128 for value in self.attachment_ids):
            raise ValueError("invalid attachment id")
        if len(set(self.attachment_ids)) != len(self.attachment_ids):
            raise ValueError("duplicate attachment id")
        return self


class ConversationForkRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    message_id: str = Field(min_length=1, max_length=128)

    @field_validator("message_id")
    @classmethod
    def reject_blank(cls, value: str) -> str:
        if not value.strip():
            raise ValueError("must not be blank")
        return value


class ConversationQueueEditRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    text: str = Field(min_length=1, max_length=8000)


class ConversationUpdateRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    title: str | None = Field(default=None, min_length=1, max_length=80)
    archived: bool | None = Field(default=None, strict=True)

    @field_validator("title")
    @classmethod
    def reject_blank_title(cls, value: str | None) -> str | None:
        if value is not None:
            value = value.strip()
            if not value:
                raise ValueError("must not be blank")
        return value


class ConversationApprovalRequest(BaseModel):
    approved: bool = Field(strict=True)


class ConversationAttachmentRequest(BaseModel):
    model: str | None = Field(default=None, min_length=1, max_length=256)
    attachment_id: str = Field(min_length=1, max_length=128)
    name: str = Field(min_length=1, max_length=255)
    mime_type: str = Field(min_length=1, max_length=128)
    data_base64: str = Field(max_length=13981016)


class ModelConnectionTestRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    provider: str = Field(min_length=1, max_length=64)
    model: str | None = Field(default=None, min_length=1, max_length=256)

    @field_validator("provider")
    @classmethod
    def reject_blank_provider(cls, value: str) -> str:
        value = value.strip()
        if not value:
            raise ValueError("must not be blank")
        return value

    @field_validator("model")
    @classmethod
    def reject_blank_model(cls, value: str | None) -> str | None:
        if value is not None:
            value = value.strip()
            if not value:
                raise ValueError("must not be blank")
        return value


class ProviderKeyRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    provider: str = Field(min_length=1, max_length=64)
    api_key: str = Field(min_length=1, max_length=512)


class DefaultModelRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    model: str = Field(default="", max_length=256)


class BotProfileRequest(BaseModel):
    name: str = Field(min_length=1, max_length=64)
    shape: str = Field(default="orb", min_length=1, max_length=64)
    color: str = Field(default="graphite", min_length=1, max_length=64)
    size: Literal[48, 64] = 48
    instructions: str = Field(default="", max_length=2000)
    role: str = Field(default="", max_length=120)
    capabilities: list[str] = Field(default_factory=list, max_length=24)

    @field_validator("name", "shape", "color")
    @classmethod
    def reject_blank_identity(cls, value: str) -> str:
        value = value.strip()
        if not value:
            raise ValueError("must not be blank")
        return value

    @field_validator("instructions", "role", mode="before")
    @classmethod
    def coerce_none_text(cls, value: Any) -> Any:
        return "" if value is None else value

    @field_validator("instructions", "role")
    @classmethod
    def strip_text(cls, value: str) -> str:
        return value.strip()

    @field_validator("capabilities", mode="before")
    @classmethod
    def coerce_none_capabilities(cls, value: Any) -> Any:
        return [] if value is None else value

    @field_validator("capabilities")
    @classmethod
    def clean_capabilities(cls, value: list[str]) -> list[str]:
        cleaned = [item.strip() for item in value if item.strip()]
        if any(len(item) > 64 for item in cleaned):
            raise ValueError("capability entry too long")
        return cleaned


class AgentWorkspaceCreateRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    name: str = Field(min_length=1, max_length=80)
    branch: str | None = Field(default=None, min_length=1, max_length=160)
    base_revision: str = Field(default="HEAD", min_length=1, max_length=256)
    conversation_id: str | None = Field(default=None, min_length=1, max_length=128)

    @field_validator("name")
    @classmethod
    def workspace_name_not_blank(cls, value: str) -> str:
        value = value.strip()
        if not value:
            raise ValueError("must not be blank")
        return value


class AgentWorkspaceCheckpointRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    label: str = Field(min_length=1, max_length=120)
    message: str | None = Field(default=None, max_length=500)

    @field_validator("label")
    @classmethod
    def checkpoint_label_not_blank(cls, value: str) -> str:
        value = value.strip()
        if not value:
            raise ValueError("must not be blank")
        return value
