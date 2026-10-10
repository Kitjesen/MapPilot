"""The local model adapter must preserve real crop colors and message order."""

import base64
import io

import pytest
from PIL import Image
from tools.datasets.qwen_chat import model_messages


def test_text_and_inline_crop_messages_keep_roles_and_rgb_colors():
    image = Image.new("RGB", (4, 3), (220, 20, 10))
    output = io.BytesIO()
    image.save(output, format="PNG")
    url = "data:image/png;base64," + base64.b64encode(output.getvalue()).decode()
    messages = [
        {"role": "system", "content": "Parse a follow task"},
        {"role": "user", "content": [
            {"type": "text", "text": "Person 1:"},
            {"type": "image_url", "image_url": {"url": url}},
        ]},
    ]
    converted = model_messages(messages)
    assert converted[0] == {"role": "system", "content": [{"type": "text", "text": "Parse a follow task"}]}
    assert converted[1]["content"][0]["text"] == "Person 1:"
    crop = converted[1]["content"][1]["image"]
    assert crop.mode == "RGB"
    assert crop.size == (4, 3)
    assert crop.getpixel((0, 0)) == (220, 20, 10)


def test_external_image_is_not_silently_dropped_from_selection_inputs():
    with pytest.raises(ValueError, match="inline data URLs"):
        model_messages([{"role": "user", "content": [
            {"type": "image_url", "image_url": {"url": "https://example.com/crop.png"}},
        ]}])
