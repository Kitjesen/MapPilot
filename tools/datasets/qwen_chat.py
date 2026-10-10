"""Local Qwen3-VL chat callable for recorded-data experiments."""

from __future__ import annotations

import asyncio
import base64
import io
import time
from pathlib import Path

from PIL import Image


def model_messages(messages: list[dict]) -> list[dict]:
    """Convert the existing chat/crop message format to Transformers inputs."""
    converted = []
    for message in messages:
        content = message["content"]
        if isinstance(content, str):
            content = [{"type": "text", "text": content}]
        parts = []
        for part in content:
            if part["type"] == "text":
                parts.append({"type": "text", "text": part["text"]})
            elif part["type"] == "image_url":
                url = part["image_url"]["url"]
                if not url.startswith("data:image/"):
                    raise ValueError("Recorded experiment images must be inline data URLs")
                data = base64.b64decode(url.split(",", 1)[1])
                with Image.open(io.BytesIO(data)) as image:
                    parts.append({"type": "image", "image": image.convert("RGB")})
            else:
                raise ValueError(f"Unsupported chat part: {part['type']}")
        converted.append({"role": message["role"], "content": parts})
    return converted


class QwenChat:
    """Run real text and image inference without an external API or mock."""

    def __init__(self, model_path: Path | str, device: str = "cuda") -> None:
        import torch
        from transformers import AutoProcessor, Qwen3VLForConditionalGeneration

        self.model_path = str(model_path)
        self.device = device
        self.calls: list[dict] = []
        self.model = Qwen3VLForConditionalGeneration.from_pretrained(
            self.model_path,
            dtype=torch.bfloat16 if device.startswith("cuda") else torch.float32,
            attn_implementation="sdpa",
        ).to(device).eval()
        self.processor = AutoProcessor.from_pretrained(
            self.model_path, min_pixels=64 * 64, max_pixels=256 * 256,
        )

    def _generate(self, messages: list[dict]) -> str:
        import torch

        start = time.perf_counter()
        inputs = self.processor.apply_chat_template(
            model_messages(messages), tokenize=True, add_generation_prompt=True,
            return_dict=True, return_tensors="pt",
        ).to(self.device)
        with torch.inference_mode():
            output = self.model.generate(**inputs, max_new_tokens=512, do_sample=False)
        response = self.processor.batch_decode(
            output[:, inputs["input_ids"].shape[-1]:], skip_special_tokens=True,
            clean_up_tokenization_spaces=False,
        )[0]
        self.calls.append({
            "model": "Qwen3-VL-2B-Instruct", "model_path": self.model_path,
            "messages": messages, "response": response,
            "elapsed_s": time.perf_counter() - start, "mock": False,
        })
        return response

    async def chat(self, messages: list[dict]) -> str:
        return await asyncio.to_thread(self._generate, messages)
