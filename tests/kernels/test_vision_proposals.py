import pytest
from scripts import fast_vision_server as vision


def test_proposal_merge_parity(monkeypatch):
    merge = vision._load_vision_fn("merge_proposals")
    if merge is None:
        pytest.skip("requires the native proposal merge kernel")

    targets = [(0, 0, 100, 100, 0.91), (200, 0, 300, 100, 0.81)]
    targets += [(x, 120, x + 100, 220, 0.72) for x in range(0, 600, 100)]
    # Include overlap just above and exactly at each threshold, then fill both quotas.
    landmarks = [(0, 0, 66, 100), (0, 0, 65, 100)]
    landmarks += [(x, 240, x + 50, 290) for x in range(0, 250, 50)]
    hues = [(200, 0, 271, 100), (200, 0, 270, 100)]
    hues += [(x, 360, x + 50, 410) for x in range(0, 250, 50)]
    tile = (0, 0, 120, 125)
    cases = [
        (targets, [(*box, 0.5, "chair") for box in landmarks], hues, 640, 480, True),
        ([], [(*tile, 0.5, "chair")], [tile], 320, 240, True),
        ([], [], [], 853, 481, True),
        (targets, [], [], 640, 480, False),
        (targets[:1], [(*landmarks[0], 0.5, "chair")], [], 640, 480, False),
        (targets[:1], [], hues[:1], 640, 480, False),
    ]
    calls = []

    def call_merge(*args):
        calls.append(args)
        return merge(*args)

    assemble = vision.FastVisionEngine._assemble_proposals
    for targets, landmarks, hues, width, height, native in cases:
        monkeypatch.setattr(vision, "_load_vision_fn", lambda _name: None)
        expected = assemble(targets, landmarks, hues, w=width, h=height)
        monkeypatch.setattr(vision, "_load_vision_fn", lambda _name: call_merge)
        calls.clear()
        assert assemble(targets, landmarks, hues, w=width, h=height) == expected
        assert len(calls) == int(native)
