"""Tests for Fast-Vision binary HTTP keep-alive, snapshot caching, and zero-copy depth."""

from __future__ import annotations

import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.scene_memory import ViewSnapshot
from decision.semantic_navigation.visual_policy import FastVisionClient
from decision.vision import vlm_scene
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


def test_view_snapshot_b64_cache(monkeypatch):
    """ViewSnapshot.jpeg_b64() encodes once and returns identical cached string."""
    calls = 0
    orig_encode = vlm_scene.encode_image_b64

    def _counting_encode(img):
        nonlocal calls
        calls += 1
        return orig_encode(img)

    monkeypatch.setattr(vlm_scene, "encode_image_b64", _counting_encode)
    snap = ViewSnapshot(
        snapshot_id="snap_01",
        x=1.0,
        y=2.0,
        z=0.4,
        yaw=0.0,
        room="office",
        labels=("desk",),
        ts=1.0,
        bgr=np.full((120, 160, 3), 90, dtype=np.uint8),
    )
    first = snap.jpeg_b64()
    second = snap.jpeg_b64()
    assert first and first == second
    assert calls == 1


def test_depth_raw_zero_copy():
    """SemanticPlannerModule._extract_depth_raw keeps u16 depth zero-copy and validates scale."""
    intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480)
    raw_arr = np.full((64, 64), 3200, dtype=np.uint16)

    def _make_obs(arr: np.ndarray, scale: float) -> SemanticObservation:
        return SemanticObservation(
            sequence=1,
            source_ts=10.0,
            completed_ts=10.0,
            source_generation=1,
            status="negative",
            map_id="",
            content_epoch=0,
            robot_pose=PoseStamped(Pose(Vector3(0.0, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=10.0),
            depth=Image(arr, format=ImageFormat.DEPTH_U16, ts=10.0),
            depth_scale_m=scale,
            camera_info=intrinsics,
            scene_graph=SceneGraph(objects=[], ts=10.0, frame_id="map", map_id="", content_epoch=0),
        )

    extracted = SemanticPlannerModule._extract_depth_raw(_make_obs(raw_arr, 0.001))
    assert extracted is not None
    arr_out, scale_out = extracted
    assert arr_out.dtype == np.uint16
    assert scale_out == 0.001
    assert np.shares_memory(arr_out, raw_arr)
    assert SemanticPlannerModule._has_valid_depth(_make_obs(raw_arr, 0.001)) is True
    assert SemanticPlannerModule._extract_depth_raw(_make_obs(raw_arr, 0.0)) is None
    assert SemanticPlannerModule._has_valid_depth(_make_obs(raw_arr, -1.0)) is False


def test_fast_vision_binary_keepalive():
    """FastVisionClient reuses HTTP/1.1 connection and decodes UTF-8 X-Instruction on binary endpoints."""
    from scripts.fast_vision_server import make_handler

    seen: list[tuple[str, str, tuple[int, ...]]] = []
    seen_frames: list[np.ndarray] = []

    class _FakeEngine:
        _device = "cpu"

        def detect(self, bgr: np.ndarray, instruction: str):
            seen.append(("detect", instruction, tuple(bgr.shape)))
            seen_frames.append(bgr.copy())
            return {
                "detected": True,
                "point_norm": [500.0, 500.0],
                "bbox": [40, 40, 120, 120],
                "score": 0.35,
                "prob": 0.9,
                "reason": "ok",
            }

        def detect_and_value(self, bgr: np.ndarray, instruction: str):
            seen.append(("detect_and_value", instruction, tuple(bgr.shape)))
            res = self.detect(bgr, instruction)
            res["values_lcr"] = [0.2, 0.8, 0.3]
            return res

        def verify(self, bgr: np.ndarray, instruction: str):
            seen.append(("verify", instruction, tuple(bgr.shape)))
            return {"verdict": "match", "score": 0.34, "prob": 0.88, "margin": 0.09}

    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(_FakeEngine()))
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    client = FastVisionClient(f"http://127.0.0.1:{port}", timeout_s=2.0)
    try:
        frame = np.arange(120 * 160 * 3, dtype=np.uint8).reshape((120, 160, 3))
        zh_inst = "找一下蓝色集装箱"
        out, vals = client.detect_and_value(frame, zh_inst)
        assert out is not None and out.target_visible is True
        assert vals == (0.2, 0.8, 0.3)
        conn_first = client._conn
        assert conn_first is not None
        assert np.array_equal(seen_frames[0], frame)

        det = client.detect(frame, zh_inst)
        assert det is not None and det.object_point == (500.0, 500.0)
        assert client._conn is conn_first

        ver = client.verify_crop(frame, (20, 20, 100, 100), zh_inst)
        assert ver is not None and ver["verdict"] == "match"
        assert client._conn is conn_first
        assert seen[0] == ("detect_and_value", zh_inst, (120, 160, 3))
        remote = FastVisionClient("http://10.0.0.5:18765", timeout_s=2.0)
        assert remote._use_raw is False
        assert remote._use_binary is True
        remote.close()
    finally:
        client.close()
        server.shutdown()
        server.server_close()


def test_fast_vision_binary_404_fallback():
    """FastVisionClient falls back cleanly through raw -> bin -> JSON when newer endpoints return 404."""
    seen_paths: list[str] = []

    class _LegacyHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args) -> None:
            return

        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length)
            seen_paths.append(self.path)
            if self.path.endswith(("_raw", "_bin")):
                body = json.dumps({"error": "not_found"}).encode("utf-8")
                self.send_response(404)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            payload = json.loads(raw.decode("utf-8"))
            assert payload["instruction"] == "find chair"
            body = json.dumps({
                "detected": True,
                "point_norm": [450.0, 520.0],
                "bbox": [30, 30, 90, 90],
                "score": 0.31,
                "prob": 0.8,
                "values_lcr": [0.1, 0.7, 0.2],
            }).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    server = ThreadingHTTPServer(("127.0.0.1", 0), _LegacyHandler)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    client = FastVisionClient(f"http://127.0.0.1:{port}", timeout_s=2.0)
    try:
        frame = np.full((120, 160, 3), 110, dtype=np.uint8)
        out, vals = client.detect_and_value(frame, "find chair")
        assert out is not None and out.target_visible is True
        assert vals == (0.1, 0.7, 0.2)
        assert client._use_raw is False
        assert client._use_binary is False
        assert client._in_backoff() is False
        assert seen_paths == ["/detect_and_value_raw", "/detect_and_value_bin", "/detect_and_value"]
    finally:
        client.close()
        server.shutdown()
        server.server_close()


def test_verify_box_color_dominant_hue():
    """Verify interior HSV color check passes valid targets and blocks dominant-hue distractors."""
    from scripts.fast_vision_server import _verify_box_color

    box = (0, 0, 100, 100)
    blue = np.full((100, 100, 3), (210, 80, 20), dtype=np.uint8)
    assert _verify_box_color(blue, box, "blue")[0] is True

    # Yellow object with small 10% blue corner bleed must reject "blue" queries.
    yellow_bleed = np.full((100, 100, 3), (20, 210, 220), dtype=np.uint8)
    yellow_bleed[12:36, 12:36] = (210, 80, 20)
    assert _verify_box_color(yellow_bleed, box, "blue")[0] is False

    # Green cabinet with small yellow warning placard still passes "green".
    green_sticker = np.full((100, 100, 3), (40, 190, 40), dtype=np.uint8)
    green_sticker[20:42, 35:57] = (20, 210, 220)
    assert _verify_box_color(green_sticker, box, "green")[0] is True

    white = np.full((100, 100, 3), (235, 235, 235), dtype=np.uint8)
    black = np.full((100, 100, 3), (20, 20, 20), dtype=np.uint8)
    gray = np.full((100, 100, 3), (115, 115, 115), dtype=np.uint8)
    red = np.full((100, 100, 3), (30, 30, 210), dtype=np.uint8)
    assert _verify_box_color(white, box, "white")[0] is True
    assert _verify_box_color(black, box, "black")[0] is True
    assert _verify_box_color(gray, box, "gray")[0] is True
    assert _verify_box_color(red, box, "red")[0] is True


def test_prompt_desk_and_symmetric_distractors():
    """Prompt builder separates desk/table, includes industrial aliases, and contrasts lookalikes."""
    from scripts.fast_vision_server import _build_clip_prompts

    pos_desk, _, _ = _build_clip_prompts("find the desk")
    assert pos_desk[0] == "a desk"

    _, neg_vend, _ = _build_clip_prompts("find the vending machine")
    assert any("charging station" in n for n in neg_vend)
    assert any("electrical cabinet" in n for n in neg_vend)

    _, neg_bench, _ = _build_clip_prompts("find the workbench")
    assert any("conveyor belt" in n for n in neg_bench)

    _, _, yw_fork = _build_clip_prompts("find the forklift")
    assert "lift truck" in yw_fork


def test_fuse_hit_cluster_rejects_outlier():
    """Multi-view 3D consensus fusion rejects XY depth-bleed and vertical Z outliers."""
    import math

    hits_xy = [
        (1.0, (5.00, 2.00, 0.60), 0.90, (2.0, 2.0, 0.0)),
        (2.0, (5.04, 2.02, 0.62), 0.92, (2.5, 1.5, 0.2)),
        (3.0, (5.80, 2.00, 0.60), 0.85, (3.0, 2.5, -0.2)),
    ]
    fused_xy, inliers_xy = SemanticPlannerModule._fuse_hit_cluster(hits_xy)
    assert len(inliers_xy) == 2
    assert math.dist(fused_xy, (5.02, 2.01, 0.61)) < 0.1

    hits_z = [
        (1.0, (5.00, 2.00, 0.60), 0.90, (2.0, 2.0, 0.0)),
        (2.0, (5.04, 2.02, 0.62), 0.92, (2.5, 1.5, 0.2)),
        (3.0, (5.00, 2.00, 1.80), 0.85, (3.0, 2.5, -0.2)),
    ]
    fused_z, inliers_z = SemanticPlannerModule._fuse_hit_cluster(hits_z)
    assert len(inliers_z) == 2
    assert math.dist(fused_z, (5.02, 2.01, 0.61)) < 0.1


def test_cart_color_subbox():
    from scripts.fast_vision_server import FastVisionEngine, _verify_box_color

    engine = FastVisionEngine.__new__(FastVisionEngine)
    engine._is_siglip = True
    engine._clip_model_tag = "test"
    engine._yw_graph = None
    engine._clip_graphs = {}
    engine._lock = threading.Lock()
    engine._get_prompts_and_features = lambda text: ([text], ["background"], ["cart"], None, None)
    box = (140, 60, 290, 250)
    engine._propose_regions = lambda *a, **kw: ([(*box, 0.8, "yw")], [])
    scored = []
    engine._encode_padded_cpu = lambda crop, boxes, **kw: scored.extend(boxes)
    engine._score_features = lambda *a: [(0.16, 0.98, 0.05, 0, 0.4)]
    crop = np.full((340, 448, 3), 95, dtype=np.uint8)
    for y in (100, 145, 190):
        crop[y:y + 22, 160:270] = (20, 30, 220)
    assert not _verify_box_color(crop, (0, 0, 448, 340), "red")[0]
    result = engine.verify(crop, "find the red rolling tool cart")
    assert result["verdict"] == "match" and result["sub_bbox"] == list(box)
    assert scored == [box]
    assert engine.verify(crop, "find the orange storage rack")["verdict"] == "mismatch"
    assert scored == [box]
    engine._score_features = lambda *a: [(0.08, 0.1, -0.05, 0, 0.01)]
    assert engine.verify(crop, "find the red rolling tool cart")["verdict"] == "mismatch"
    assert scored == [box, box]


def test_verify_crop_expands_aspect_square():
    """verify_crop sends a 1.18x aspect-preserving context square rather than a distorted narrow strip."""
    captured_shapes: list[tuple[int, int, int]] = []

    class _RecordingClient(FastVisionClient):
        def _post_image_auto(self, *args, **kwargs):
            bgr_sent = args[3]
            captured_shapes.append(tuple(bgr_sent.shape))
            return {"verdict": "match", "score": 0.16, "prob": 0.95}

    client = _RecordingClient("http://127.0.0.1:18765", timeout_s=1.0)
    frame = np.full((480, 640, 3), 100, dtype=np.uint8)
    out = client.verify_crop(frame, (260, 220, 360, 260), "find the blue sofa")
    assert out is not None and out["verdict"] == "match"
    # 100x40 bbox expands to 118x118 square context crop instead of 40x100 strip
    assert len(captured_shapes) == 1
    ch, cw, _ = captured_shapes[0]
    assert abs(ch - cw) <= 1 and ch >= 110


def test_letterbox_square_and_subbox_helper():
    """Verify extreme-aspect letterbox square padding and sub-box containment fraction."""
    from scripts.fast_vision_server import _box_contained_frac, _letterbox_square

    narrow = np.full((40, 100, 3), 90, dtype=np.uint8)
    sq = _letterbox_square(narrow)
    assert sq.shape == (100, 100, 3)

    near_sq = np.full((90, 100, 3), 90, dtype=np.uint8)
    assert _letterbox_square(near_sq).shape == (90, 100, 3)

    assert _box_contained_frac((20, 20, 40, 40), (10, 10, 50, 50)) == 1.0
    assert _box_contained_frac((0, 0, 20, 20), (30, 30, 50, 50)) == 0.0


def test_augment_verification_industrial_notes():
    """Verification prompt augmentation appends contrastive industrial category hints."""
    from types import SimpleNamespace

    state = SimpleNamespace(instruction="find the red vending machine", target=SimpleNamespace(label="vending machine"))
    msgs = [
        {"role": "system", "content": "Verify target."},
        {"role": "user", "content": [{"type": "text", "text": json.dumps({"instruction": state.instruction})}]},
    ]
    sample = SimpleNamespace(
        bgr=np.full((480, 640, 3), 80, dtype=np.uint8),
        bbox=(100, 100, 200, 300),
        position=(2.0, 1.0, 0.8),
        robot_position=(0.0, 0.0, 0.4),
    )
    for label in ("vending machine", "charging station", "electrical cabinet", "workbench"):
        state.instruction = f"find the {label}"
        state.target.label = label
        out_msgs = SemanticPlannerModule._augment_verification_messages(
            [{"role": "system", "content": "Verify target."}, {"role": "user", "content": list(msgs[1]["content"])}],
            state,
            sample,
        )
        assert "Category check:" in str(out_msgs[0]["content"])


def test_clause_head_extraction_and_room_prior_endpoint():
    """Head-phrase extraction strips spatial clauses and /room_prior + set_room_affinity integrate cleanly."""
    from scripts.fast_vision_server import _build_clip_prompts, _extract_head_phrase, make_handler

    from decision.semantic_navigation.scene_memory import OnlineSceneMemory

    assert _extract_head_phrase("find the microwave in the white kitchen") == "microwave"
    pos, _, yw = _build_clip_prompts("find the microwave in the white kitchen")
    assert yw[0] == "microwave"
    assert pos[-1] == "a microwave"

    class _RoomPriorEngine:
        _device = "cpu"
        _clip_model_tag = "fast-vision:siglip2-vit-b-16"
        _landmark_profile = "indoor"

        def room_prior(self, instruction: str):
            assert "microwave" in instruction.lower()
            return {"priors": {"kitchen": 0.25, "bathroom": -0.22}, "latency_ms": 1.2}

    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(_RoomPriorEngine()))
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    client = FastVisionClient(f"http://127.0.0.1:{port}", timeout_s=2.0)
    try:
        priors = client.room_prior("find the microwave in the kitchen")
        assert priors is not None and priors["kitchen"] == 0.25 and priors["bathroom"] == -0.22
        assert client.room_prior("FIND THE MICROWAVE IN THE KITCHEN") == priors
    finally:
        client.close()
        server.shutdown()
        server.server_close()

    lan_client = FastVisionClient("http://172.21.144.1:18765", local_lan=True)
    assert lan_client._is_local is True and lan_client._use_raw is True
    lan_client.close()

    mem = OnlineSceneMemory()
    mem.observe_landmark("refrigerator", (4.0, 2.0, 0.9), conf=0.9)
    mem.observe_landmark("refrigerator", (4.1, 2.0, 0.9), conf=0.9)
    mem.observe_landmark("toilet", (-4.0, 2.0, 0.5), conf=0.9)
    mem.observe_landmark("toilet", (-4.1, 2.0, 0.5), conf=0.9)
    mem.set_room_affinity_override("find the toaster", {"kitchen": 0.24, "bathroom": -0.24})
    assert mem.frontier_room_prior(4.0, 2.0, "find the toaster") > 0.20
    assert mem.frontier_room_prior(-4.0, 2.0, "find the toaster") < -0.20


def test_siglip_verify_match_and_sink_classes():
    """SigLIP2 close-up verify accepts crisp high-margin crops and sink includes faucet."""
    from scripts.fast_vision_server import _build_clip_prompts, _siglip_verify_match

    assert _siglip_verify_match(0.1445, 0.9987, 0.066, 0.380) is True
    assert _siglip_verify_match(0.1008, 0.9683, 0.036, 0.004) is True
    assert _siglip_verify_match(0.0659, 0.0195, -0.0312, 0.000) is False
    assert _siglip_verify_match(0.1108, 0.1558, -0.0122, 0.014) is False

    _pos, _neg, yw_sink = _build_clip_prompts("find the sink")
    assert "faucet" in yw_sink


def test_garbage_bag_and_small_boxes():
    """Garbage can rejects tied garbage bags and tabletop classes retain 14x18 boxes."""
    from scripts.fast_vision_server import FastVisionEngine, _build_clip_prompts

    _pos, neg_gb, _yw = _build_clip_prompts("find the garbage can")
    assert "a tied black plastic garbage bag on the floor" in neg_gb
    assert "bread toaster" in _build_clip_prompts("find the toaster")[2]
    assert "notebook computer" in _build_clip_prompts("find the laptop")[2]
    assert "ceramic vase" in _build_clip_prompts("find the vase")[2]

    kept = FastVisionEngine._decode_target_boxes(
        [(10, 10, 24, 28, 0.12), (30, 30, 38, 42, 0.25)],
        w=640,
        h=480,
    )
    assert len(kept) == 1
    assert kept[0][:4] == (10, 10, 24, 28)

    _p, neg_arm, yw_arm = _build_clip_prompts("find the armchair")
    assert "a dining chair" in neg_arm
    assert "chair" not in yw_arm
    _p_s, _n_s, yw_sink = _build_clip_prompts("find the sink")
    assert "pedestal sink" in yw_sink and "washbasin" in yw_sink


# Domain-scoped zero-mean normalization keeps mismatched residential rooms negative despite low industrial baseline.
def test_domain_room_prior():
    from scripts.fast_vision_server import _ROOM_DESCRIPTIONS, _normalize_room_priors

    names = [name for name, _ in _ROOM_DESCRIPTIONS]
    sims = [
        0.130, 0.135, 0.155, 0.125, 0.118, 0.138,  # residential: living_room highest, dining/kitchen/bathroom lower
        0.040, 0.045, 0.035, 0.030, 0.032, 0.036, 0.034, 0.038, 0.055,  # industrial much lower overall
    ]
    priors = _normalize_room_priors(names, sims)
    assert priors["living_room"] > 0.20
    assert priors["bathroom"] < 0.0
    assert priors["kitchen"] < 0.0
    assert priors["dining"] < 0.0
    assert priors["exterior_yard"] > 0.15
    assert priors["charging_bay"] < 0.0


# Centered small high-conf boxes enter sub-box verification while off-center small boxes stay rejected;
# bounded low-yw detect accepts clear SigLIP2 matches while dining-chair negatives remain rejected.
def test_small_subbox_and_yw_clause():
    from scripts.fast_vision_server import FastVisionEngine, _is_centered_small_subbox

    # Centered 20x30 box inside 360x360 frame with yw=0.90 passes; corner 20x30 or low-yw rejected.
    assert _is_centered_small_subbox(170, 165, 190, 195, 0.90, 360, 360) is True
    assert _is_centered_small_subbox(10, 10, 30, 40, 0.90, 360, 360) is False
    assert _is_centered_small_subbox(170, 165, 190, 195, 0.25, 360, 360) is False
    assert _is_centered_small_subbox(170, 165, 190, 195, 0.04, 360, 360, min_yw=0.04) is True
    assert _is_centered_small_subbox(170, 165, 190, 195, 0.03, 360, 360, min_yw=0.04) is False

    eng = FastVisionEngine.__new__(FastVisionEngine)
    eng._is_siglip = True
    bgr = np.zeros((480, 640, 3), dtype=np.uint8)

    # yw=0.13 armchair with strong SigLIP2 separation passes bounded low-yw clause.
    det_arm = eng._build_detect_response(
        bgr,
        [(323, 258, 455, 382, 0.134, "yw")],
        [],
        [(0.1178, 0.839, 0.0250, 0, 0.0294)],
        ["an armchair"],
        ["a wooden desk chair"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_arm["detected"] is True

    # yw>=0.25 with strong sig>=0.14 and positive separation over distractor passes; weak margin stays rejected.
    det_sig = eng._build_detect_response(
        bgr,
        [(300, 240, 440, 390, 0.26, "yw")],
        [],
        [(0.135, 0.72, 0.011, 0, 0.181)],
        ["an armchair"],
        ["a wooden desk chair"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_sig["detected"] is True
    det_weak = eng._build_detect_response(
        bgr,
        [(300, 240, 440, 390, 0.26, "yw")],
        [],
        [(0.135, 0.60, 0.008, 0, 0.181)],
        ["an armchair"],
        ["a wooden desk chair"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_weak["detected"] is False

    # Coarse tile fallback requires sig_prob >= 0.08 to suppress false wall approaches.
    det_tile_low = eng._build_detect_response(
        bgr,
        [(0, 0, 240, 250, 0.0, "tile")],
        [],
        [(0.125, 0.96, 0.031, 0, 0.062)],
        ["a toilet"],
        ["an empty wall"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_tile_low["detected"] is False
    det_tile_ok = eng._build_detect_response(
        bgr,
        [(0, 0, 240, 250, 0.0, "tile")],
        [],
        [(0.125, 0.93, 0.026, 0, 0.09)],
        ["a toilet"],
        ["an empty wall"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_tile_ok["detected"] is True

    # Negative margin vs dining chair remains rejected even with high yw_conf.
    det_neg = eng._build_detect_response(
        bgr,
        [(216, 249, 380, 480, 0.615, "yw")],
        [],
        [(0.1282, 0.096, -0.0179, 0, 0.0892)],
        ["an armchair"],
        ["a wooden desk chair"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_neg["detected"] is False


# Deduplicated window negative on wall targets, dishwasher negative on fridge, and high-yw positive-margin clause.
def test_neg_dedup_and_high_yw_clause():
    from scripts.fast_vision_server import FastVisionEngine, _build_clip_prompts

    for query in ("find the television", "find the framed painting"):
        _, negs, _ = _build_clip_prompts(query)
        assert sum(1 for n in negs if "window" in n) == 1

    _, fridge_negs, _ = _build_clip_prompts("find the refrigerator")
    assert any("dishwasher" in n for n in fridge_negs)

    eng = FastVisionEngine.__new__(FastVisionEngine)
    eng._is_siglip = True
    bgr = np.zeros((480, 640, 3), dtype=np.uint8)

    det_ok = eng._build_detect_response(
        bgr,
        [(180, 120, 320, 260, 0.798, "yw")],
        [],
        [(0.1304, 0.703, 0.012, 0, 0.111)],
        ["a television"],
        ["a window"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_ok["detected"] is True

    det_neg_margin = eng._build_detect_response(
        bgr,
        [(180, 120, 320, 260, 0.798, "yw")],
        [],
        [(0.120, 0.703, -0.008, 0, 0.111)],
        ["a television"],
        ["a window"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_neg_margin["detected"] is False

    det_low_sig = eng._build_detect_response(
        bgr,
        [(180, 120, 320, 260, 0.798, "yw")],
        [],
        [(0.110, 0.75, 0.015, 0, 0.004)],
        ["a television"],
        ["a window"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_low_sig["detected"] is False


# Sub-box coordinate mapping, background depth gate, and low-yw large sub-box acceptance thresholds.
def test_subbox_crop_map_and_depth_gate():
    from types import SimpleNamespace

    from scripts.fast_vision_server import FastVisionEngine

    class _SubboxClient(FastVisionClient):
        def _post_image_auto(self, *args, **kwargs):
            # Crop is 480x480 resized to max_width=448 -> server sees 448x448 and returns sub_bbox in 448x448 coords
            return {
                "verdict": "match",
                "score": 0.155,
                "prob": 0.99,
                "margin": 0.055,
                "sub_bbox": [224, 224, 246, 250],
                "crop_shape": [448, 448],
                "reason": "clip match(sub): a garbage can",
            }

    client = _SubboxClient("http://127.0.0.1:18765", timeout_s=1.0)
    frame = np.full((480, 640, 3), 100, dtype=np.uint8)
    # 100x400 -> side=472 -> crop=[0..472, 64..536] (472x472) -> full_sub_bbox around (300, 236)..(323, 263)
    out = client.verify_crop(frame, (250, 40, 350, 440), "find the garbage can")
    assert out is not None and "full_sub_bbox" in out
    fx0, fy0, fx1, fy1 = out["full_sub_bbox"]
    assert 290 <= fx0 <= 310 and 220 <= fy0 <= 245 and fx1 > fx0 and fy1 > fy0

    # Background sub-box at 6.38m vs foreground hypothesis at 1.0m is rejected; 1.1m foreground is accepted.
    mod = SemanticPlannerModule.__new__(SemanticPlannerModule)
    mod._visual_search = True
    mod._visual_grounded_targets = {"t1": SimpleNamespace(object_id="t1")}
    mod._active_target_standoff_m = 0.72
    depth = np.full((480, 640), 1.1, dtype=np.float32)
    depth[220:270, 290:330] = 6.38
    mod._latest_observation = SimpleNamespace(
        depth=SimpleNamespace(data=depth),
        depth_scale_m=1.0,
        camera_info=SimpleNamespace(depth_scale=1.0),
        map_from_camera=np.eye(4, dtype=np.float64),
    )
    state = SimpleNamespace(target=SimpleNamespace(object_id="t1", position=(0.0, 0.0, 1.0)))
    ctx = mod._target_depth_context(state, mod._latest_observation)
    assert mod._subbox_depth_mismatch(ctx, [fx0, fy0, fx1, fy1]) is not None
    assert mod._subbox_depth_mismatch(ctx, [50, 50, 150, 150]) is None
    # Occluded 2.06m background sub-box behind 1.0m foreground target is rejected; elevated 1.45m sub-box at 1.26m passes.
    depth[10:60, 10:60] = 2.06
    assert mod._subbox_depth_mismatch(ctx, [10, 10, 60, 60]) is not None
    mod._active_target_standoff_m = 1.26
    depth_elev = np.full((480, 640), 1.45, dtype=np.float32)
    obs_elev = SimpleNamespace(
        depth=SimpleNamespace(data=depth_elev),
        depth_scale_m=1.0,
        camera_info=SimpleNamespace(depth_scale=1.0),
        map_from_camera=np.eye(4, dtype=np.float64),
    )
    state_elev = SimpleNamespace(target=SimpleNamespace(object_id="t1", position=(0.0, 0.0, 1.40)))
    ctx_elev = mod._target_depth_context(state_elev, obs_elev)
    assert mod._subbox_depth_mismatch(ctx_elev, [10, 10, 120, 120]) is None

    # Exercise FastVisionEngine.verify() low_yw_large sub-box rules and output keys.
    eng = FastVisionEngine.__new__(FastVisionEngine)
    eng._is_siglip = True
    eng._clip_model_tag = "fast-vision:siglip2-vit-b-16"
    eng._yw_graph = None
    eng._clip_graphs = {}
    eng._lock = threading.Lock()
    eng._get_prompts_and_features = lambda inst: (["a sofa"], ["an empty wall"], ["sofa"], None, None)
    scores_iter = iter([
        [(0.115, 0.70, 0.010, 0, 0.03)],
        [(0.141, 0.94, 0.030, 0, 0.28)],
    ])
    eng._encode_padded_cpu = lambda *a, **kw: None
    eng._score_features = lambda *a, **kw: next(scores_iter)

    # 1) yw=0.11 non-small (380x220 inside 480x480 -> area 36%) passes low_yw_large with sig=0.28, prob=0.94, mar=0.030
    eng._propose_regions = lambda bgr, cls, color="": ([(10, 250, 390, 470, 0.11, "yw")], [])
    res_ok = eng.verify(np.full((480, 480, 3), 80, dtype=np.uint8), "find the sofa")
    assert res_ok["verdict"] == "match"
    assert res_ok["sub_bbox"] == [10, 250, 390, 470]
    assert res_ok["crop_shape"] == [480, 480]

    # 2) yw=0.11 small centered (20x25 -> area < 1%) is skipped -> stays uncertain
    eng._score_features = lambda *a, **kw: [(0.115, 0.70, 0.010, 0, 0.03)]
    eng._propose_regions = lambda bgr, cls, color="": ([(230, 225, 250, 250, 0.11, "yw")], [])
    res_small = eng.verify(np.full((480, 480, 3), 80, dtype=np.uint8), "find the sofa")
    assert res_small["verdict"] == "uncertain" and res_small["sub_bbox"] is None

    # 3) yw=0.11 non-small with weaker SigLIP2 (prob=0.80, mar=0.015) rejected by low_yw_large bar
    scores_weak = iter([[(0.115, 0.70, 0.010, 0, 0.03)], [(0.130, 0.80, 0.015, 0, 0.20)]])
    eng._score_features = lambda *a, **kw: next(scores_weak)
    eng._propose_regions = lambda bgr, cls, color="": ([(10, 250, 390, 470, 0.11, "yw")], [])
    res_weak = eng.verify(np.full((480, 480, 3), 80, dtype=np.uint8), "find the sofa")
    assert res_weak["verdict"] == "uncertain" and res_weak["sub_bbox"] is None


# Strong close hit clears non-midroute search.pending alongside _visual_search_pending.
def test_fv_hit_clears_search_pending():
    import time
    from types import SimpleNamespace

    from decision.semantic_navigation.search import SearchHistory
    from decision.semantic_navigation.visual_policy import VisualPolicyOutput

    mod = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        allow_live_mapless=True,
        visual_search=True,
        scene_graph_max_age_s=0.0,
    )
    now = time.time()
    ctx = ("b", "", 0)
    mod._navigation_context = ctx
    mod._current_instruction = "find the sofa"
    mod._current_robot_pose = PoseStamped(Pose(Vector3(0.0, 0.0, 0.4), Quaternion.from_yaw(0.0)), frame_id="map", ts=now)
    mod._current_scene_graph = SceneGraph(objects=[], ts=now, frame_id="map", map_id="", content_epoch=0)
    search = SearchHistory("find the sofa", mod._symbolic_llm_instruction_epoch, ctx, None)
    search.pending = True
    mod._search = search
    mod._visual_search_pending = {"midroute": False, "request_id": "req-1"}

    depth = np.full((120, 160), 1.8, dtype=np.float32)
    intr = CameraIntrinsics(fx=120.0, fy=120.0, cx=80.0, cy=60.0, width=160, height=120)
    obs = SemanticObservation(
        sequence=1,
        source_ts=now,
        completed_ts=now,
        source_generation=1,
        status="negative",
        map_id="",
        content_epoch=0,
        robot_pose=mod._current_robot_pose,
        depth=Image(depth, format=ImageFormat.DEPTH_F32, ts=now),
        camera_info=intr,
        map_from_camera=np.eye(4, dtype=np.float64),
        scene_graph=mod._current_scene_graph,
    )
    out = VisualPolicyOutput(
        target_visible=True,
        object_point=(500.0, 500.0),
        affordance_point=None,
        confidence=0.98,
        score=0.145,
        prob=0.98,
        bbox=(40, 20, 120, 100),
    )
    locked = mod.ingest_fast_vision_hit(obs, out, allow_lock=True)
    assert locked is True
    assert mod._visual_search_pending is None
    assert search.pending is False


# Transient path_blocked demotes target by azimuth instead of permanent blacklisting.
def test_path_blocked_demotes_target():
    import time
    from types import SimpleNamespace

    from decision.semantic_navigation.observation import ObjectTarget, ObservationRequest

    mod = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        allow_live_mapless=True,
        visual_search=True,
        scene_graph_max_age_s=0.0,
    )
    now = time.time()
    oid = "fast-fused-blk"
    target = ObjectTarget(oid, "microwave", (2.0, 0.0, 1.0))
    mod._navigation_context = ("b", "", 0)
    mod._current_instruction = "find the microwave"
    robot0 = PoseStamped(Pose(Vector3(0.0, 0.0, 0.9), Quaternion.from_yaw(0.0)), frame_id="map", ts=now)
    mod._current_robot_pose = robot0
    mod._current_scene_graph = SceneGraph(objects=[], ts=now, frame_id="map", map_id="", content_epoch=0)
    mod._visual_grounded_targets[oid] = target
    req = ObservationRequest(mod._symbolic_llm_instruction_epoch, "find the microwave", target, robot0, "")
    mod._pending_observation = req

    mod._select_observation_goal(
        req,
        lambda *_a: {"feasible": False, "start_valid": True, "frame_id": "map", "path": []},
    )
    assert target.position not in mod._visual_rejected_positions
    assert len(mod._visual_demoted_targets) == 1
    assert mod._observed_target(oid) is None

    # Moving to a >= 45 deg new viewing angle unlocks the transiently blocked target.
    mod._current_robot_pose = PoseStamped(
        Pose(Vector3(2.0, 2.0, 0.9), Quaternion.from_yaw(-1.57)),
        frame_id="map",
        ts=now,
    )
    assert mod._observed_target(oid) == target


# Dresser includes cubby/shelving distractors and sofa includes compact armchair distractors.
def test_dresser_sofa_distractors():
    from scripts.fast_vision_server import _build_clip_prompts

    _, dresser_negs, _ = _build_clip_prompts("find the dresser")
    assert any("shelving unit" in n for n in dresser_negs)
    assert any("cube storage shelf" in n for n in dresser_negs)

    _, sofa_negs, _ = _build_clip_prompts("find the sofa")
    assert any("lounge chair" in n for n in sofa_negs)
    assert any("club chair" in n for n in sofa_negs)


# Sink includes toilet distractors without kitchen appliance distractors; verify admits strong close hits.
def test_sink_negatives_and_verify_match():
    from scripts.fast_vision_server import _build_clip_prompts, _siglip_verify_match

    _, sink_negs, _ = _build_clip_prompts("find the sink")
    assert "a white bathroom toilet bowl" in sink_negs
    assert "a bathroom toilet with tank" in sink_negs
    assert "a bathtub or shower" not in sink_negs
    assert "a kitchen stove or range" not in sink_negs

    assert _siglip_verify_match(0.112, 0.91, 0.030, 0.015) is True
    assert _siglip_verify_match(0.112, 0.89, 0.030, 0.015) is False
    assert _siglip_verify_match(0.112, 0.91, 0.024, 0.015) is False
    assert _siglip_verify_match(0.105, 0.91, 0.030, 0.015) is False


# Blocked frontier search leg arriving via goal_reached_near_obstacle is rejected from retries.
def test_near_obstacle_search_rejected():
    from types import SimpleNamespace

    from decision.semantic_navigation.execution import GoalExecution
    from decision.semantic_navigation.search import SearchHistory
    from runtime.msgs.nav import NavigationGoalState

    mod = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        allow_live_mapless=True,
        visual_search=True,
        scene_graph_max_age_s=0.0,
    )
    mod._current_instruction = "find the chair"
    mod._navigation_context = ("b", "", 0)
    mod._observation_boundary = (1, "", 0)
    search = SearchHistory("find the chair", mod._symbolic_llm_instruction_epoch, ("b", "", 0), (1, "", 0))
    mod._search = search

    goal_pose = PoseStamped(Pose(Vector3(1.5, 2.0, 0.87), Quaternion.from_yaw(0.5)), frame_id="map", ts=10.0)
    task = GoalExecution("t-search", "r-search", mod._symbolic_llm_instruction_epoch, "find the chair", "search", goal_pose)
    status = SimpleNamespace(state=int(NavigationGoalState.REACHED), reason="goal_reached_near_obstacle", ts=11.0)
    mod._finish_search_move(task, status)
    assert (1.5, 2.0, 0.87, 0.5) in search.rejected


# Path-blocked demotions expire in 6s while verification uncertain demotions keep a 25s cooldown.
def test_demotion_expiry_split(monkeypatch):
    from types import SimpleNamespace

    import decision.modules.semantic_planner as sp_pkg
    from decision.semantic_navigation.observation import ObjectTarget, ObservationRequest
    from decision.semantic_navigation.verification import TargetVerification

    clock = [100.0]
    monkeypatch.setattr(sp_pkg.time, "monotonic", lambda: clock[0])

    mod = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        allow_live_mapless=True,
        visual_search=True,
        scene_graph_max_age_s=0.0,
    )
    mod._navigation_context = ("b", "", 0)
    mod._current_instruction = "find the television"
    robot = PoseStamped(Pose(Vector3(0.0, 0.0, 0.87), Quaternion.from_yaw(0.0)), frame_id="map", ts=100.0)
    mod._current_robot_pose = robot

    blk_target = ObjectTarget("tv-blk", "television", (2.0, 0.0, 1.5))
    mod._visual_grounded_targets[blk_target.object_id] = blk_target
    req = ObservationRequest(mod._symbolic_llm_instruction_epoch, "find the television", blk_target, robot, "")
    mod._pending_observation = req
    mod._select_observation_goal(req, lambda *_a: {"feasible": False, "start_valid": True, "frame_id": "map", "path": []})

    ver_target = ObjectTarget("tv-ver", "television", (10.0, 0.0, 1.5))
    mod._visual_grounded_targets[ver_target.object_id] = ver_target
    state = TargetVerification("tv-task", mod._symbolic_llm_instruction_epoch, "find the television", ver_target, 100.0, 160.0)
    state.viewpoints = [(8.5, 0.0, 0.87)]
    mod._record_visual_demotion(state)

    clock[0] = 103.0
    assert mod._visual_candidate_already_rejected(blk_target.position, robot) is True
    clock[0] = 106.5
    assert mod._visual_candidate_already_rejected(blk_target.position, robot) is False

    far_robot = PoseStamped(Pose(Vector3(8.5, 0.0, 0.87), Quaternion.from_yaw(0.0)), frame_id="map", ts=110.0)
    clock[0] = 110.0
    assert mod._visual_candidate_already_rejected(ver_target.position, far_robot) is True
    clock[0] = 125.5
    assert mod._visual_candidate_already_rejected(ver_target.position, far_robot) is False


# Object approach no_path/motion_blocked retries alternate observation poses before demoting.
def test_object_no_path_retries_pose(monkeypatch):
    import math
    import time
    from types import SimpleNamespace

    import decision.modules.semantic_planner as sp_pkg
    from decision.semantic_navigation.observation import ObjectTarget
    from nav.services.goals import GoalService
    from runtime.msgs.nav import (
        NavigationCommandKind,
        NavigationCommandReceipt,
        NavigationGoalState,
        NavigationGoalStatus,
        NavigationState,
    )

    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    threads = []
    real_thread = threading.Thread

    def _spawn(**kw):
        worker = real_thread(**kw)
        threads.append(worker)
        return worker

    monkeypatch.setattr(
        sp_pkg,
        "threading",
        SimpleNamespace(Thread=_spawn, Timer=threading.Timer, Event=threading.Event, RLock=threading.RLock, Lock=threading.Lock),
    )

    def _join():
        while threads:
            batch = tuple(threads)
            threads.clear()
            for w in batch:
                w.join(3.0)

    rejected_xy: list[tuple[float, float]] = []
    search_queries = []

    class _Cmds:
        def preview_plan(self, x, y, _z):
            if any(math.hypot(x - rx, y - ry) < 0.35 for rx, ry in rejected_xy):
                return {"feasible": False, "start_valid": True, "frame_id": "map", "path": []}
            return {"feasible": True, "start_valid": True, "frame_id": "map", "path": [[0.0, 0.0], [x, y]]}

        def send_goal(self, _x, _y, _z, _yaw, *, task_id, request_id, **_kw):
            return NavigationCommandReceipt(
                accepted=True, kind=NavigationCommandKind.GOAL,
                task_id=task_id, request_id=request_id, reason="", endpoint_timestamp_s=100.0,
            )

        def cancel_task(self, task_id, _reason, *, request_id):
            return NavigationCommandReceipt(
                accepted=True, kind=NavigationCommandKind.TASK_CANCEL,
                task_id=task_id, request_id=request_id, reason="", endpoint_timestamp_s=100.0,
            )

        def pause_task(self, task_id, _reason, *, request_id):
            return NavigationCommandReceipt(
                accepted=True, kind=NavigationCommandKind.PAUSE_TASK,
                task_id=task_id, request_id=request_id, reason="", endpoint_timestamp_s=100.0,
            )

        def resume_task(self, task_id, _reason, *, request_id):
            return NavigationCommandReceipt(
                accepted=True, kind=NavigationCommandKind.RESUME_TASK,
                task_id=task_id, request_id=request_id, reason="", endpoint_timestamp_s=100.0,
            )

        def query_semantic_views(self, **kw):
            search_queries.append(kw)
            return {
                "available": True,
                "geometry_exhausted": False,
                "reason": "",
                "boot_id": kw["boot_id"],
                "map_id": kw["map_id"],
                "map_content_epoch": kw["map_content_epoch"],
                "frame_id": kw["frame_id"],
                "frame_epoch": 1,
                "reference_z": 0.4,
                "candidates": [
                    {"x": 4.0, "y": 1.0, "z": 0.4, "yaw": 0.1, "route_cost_m": 4.1, "visible_cells": 30, "score": 25.0},
                ],
            }

    cmds = _Cmds()
    goals = GoalService(command_module="nav.commands")
    goals.on_system_modules({"nav.commands": cmds})
    goals.setup()

    mod = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        approach_distance=0.72,
        allow_live_mapless=True,
        visual_search=True,
        scene_graph_max_age_s=0.0,
    )
    mod.setup()
    mod.on_system_modules({"nav.commands": cmds, "nav.goals": goals})
    mod.nav_command.subscribe(goals.goal_command._deliver)
    goals.task_status.subscribe(mod.navigation_goal_status._deliver)

    now = time.time()
    mod.navigation_state._deliver(NavigationState(boot_id="b", sequence=1, map_id="", map_content_epoch=0))
    robot = PoseStamped(Pose(Vector3(0.0, 0.0, 0.87), Quaternion.from_yaw(0.0)), frame_id="map", ts=now)
    mod._current_robot_pose = robot
    mod._current_scene_graph = SceneGraph(objects=[], ts=now, frame_id="map", map_id="", content_epoch=0)
    mod._observation_boundary = (1, "", 0)
    cam_mat = np.array(
        [[0.0, 0.0, 1.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.87], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    mod._latest_observation = SemanticObservation(
        sequence=1,
        source_ts=now,
        completed_ts=now,
        source_generation=1,
        status="negative",
        map_id="",
        content_epoch=0,
        robot_pose=robot,
        depth=Image(np.full((480, 640), 3.0, dtype=np.float32), format=ImageFormat.DEPTH_F32, ts=now),
        camera_info=CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480),
        map_from_camera=cam_mat,
        scene_graph=mod._current_scene_graph,
    )

    oid = "fast-fused-tv"
    target = ObjectTarget(oid, "television", (5.0, 0.0, 1.5))
    mod._visual_grounded_targets[oid] = target
    mod._current_instruction = "find the television"
    mod._queue_observation_goal("find the television", oid)
    _join()
    first_task = mod._active_goal
    assert first_task is not None
    pose1 = (float(first_task.pose.x), float(first_task.pose.y))

    # 1st no_path retries the same target with an alternate standoff pose.
    rejected_xy.append(pose1)
    mod._on_navigation_goal_status(NavigationGoalStatus(
        task_id=first_task.task_id,
        request_id=first_task.request_id,
        state=int(NavigationGoalState.FAILED),
        boot_id="b",
        sequence=1,
        frame_id="map",
        ts=now + 1.0,
        reason="no_path",
    ))
    _join()
    second_task = mod._active_goal
    assert second_task is not None and second_task.task_id != first_task.task_id
    pose2 = (float(second_task.pose.x), float(second_task.pose.y))
    assert math.hypot(pose2[0] - pose1[0], pose2[1] - pose1[1]) >= 0.40
    assert len(mod._failed_approach_poses[oid]) == 1

    # 2nd failure on execution_grid_path_blocked also retries before exceeding limit.
    rejected_xy.append(pose2)
    mod._on_navigation_goal_status(NavigationGoalStatus(
        task_id=second_task.task_id,
        request_id=second_task.request_id,
        state=int(NavigationGoalState.FAILED),
        boot_id="b",
        sequence=2,
        frame_id="map",
        ts=now + 2.0,
        reason="execution_grid_path_blocked",
    ))
    _join()
    third_task = mod._active_goal
    assert third_task is not None

    rejected_xy.append((float(third_task.pose.x), float(third_task.pose.y)))
    mod._on_navigation_goal_status(NavigationGoalStatus(
        task_id=third_task.task_id,
        request_id=third_task.request_id,
        state=int(NavigationGoalState.FAILED),
        boot_id="b",
        sequence=3,
        frame_id="map",
        ts=now + 3.0,
        reason="motion_blocked",
    ))
    _join()
    assert mod._object_candidates[oid] == "path_blocked"
    assert oid not in mod._failed_approach_poses
    assert len(mod._visual_demoted_targets) == 1
    assert len(search_queries) >= 1


# Compound queries do not match modifier-only scene-memory landmarks on either Rust or Python paths.
def test_compound_landmark_no_misrecall(monkeypatch):
    from decision.semantic_navigation.scene_memory import OnlineSceneMemory

    for disable in ("0", "1"):
        if disable == "1":
            monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
        else:
            monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
        mem = OnlineSceneMemory()
        mem.observe_landmark("desk", (2.0, 2.0, 0.7), 0.90)
        mem.observe_landmark("desk", (2.0, 2.0, 0.7), 0.90)
        mem.observe_landmark("chair", (3.0, 2.0, 0.5), 0.90)
        mem.observe_landmark("armchair", (3.5, 2.0, 0.5), 0.90)
        mem.observe_landmark("television", (4.0, 2.0, 1.3), 0.90)
        mem.observe_landmark("sofa", (5.0, 2.0, 0.5), 0.90)
        mem.observe_landmark("table", (6.0, 2.0, 0.7), 0.90)

        for q in ("desk lamp", "desklamp", "tv stand", "tvstand", "sidetable", "coffeemachine", "garbagecan"):
            assert mem.query_landmarks(q) == []
        arm_hits = mem.query_landmarks("armchair")
        assert [h["label"] for h in arm_hits] == ["armchair"]
        chair_hits = mem.query_landmarks("chair")
        assert len(chair_hits) == 2 and {h["label"] for h in chair_hits} == {"chair", "armchair"}
        assert len(mem.query_landmarks("desk")) == 1
        assert len(mem.query_landmarks("couch")) == 1


# Small centered low-yw sub-boxes enter verification only with strong SigLIP2 separation.
def test_small_low_yw_subbox_bar():
    from scripts.fast_vision_server import FastVisionEngine, _siglip_subbox_match

    assert _siglip_subbox_match("small_center_low_yw", 0.14, 0.91, 0.030, 0.16) is True
    assert _siglip_subbox_match("small_center_low_yw", 0.12, 0.88, 0.030, 0.16) is False
    assert _siglip_subbox_match("small_center_low_yw", 0.14, 0.91, 0.020, 0.16) is False

    eng = FastVisionEngine.__new__(FastVisionEngine)
    eng._is_siglip = True
    eng._clip_model_tag = "fast-vision:siglip2-vit-b-16"
    eng._yw_graph = None
    eng._clip_graphs = {}
    eng._lock = threading.Lock()
    eng._get_prompts_and_features = lambda _inst: (["a toaster"], ["an empty wall"], ["toaster"], None, None)
    eng._encode_padded_cpu = lambda *a, **kw: None
    eng._propose_regions = lambda bgr, cls, color="": ([(230, 230, 250, 250, 0.10, "yw")], [])

    strong_scores = iter([[(0.072, 0.01, -0.036, 0, 0.001)], [(0.145, 0.96, 0.035, 0, 0.28)]])
    eng._score_features = lambda *a, **kw: next(strong_scores)
    res_ok = eng.verify(np.full((480, 480, 3), 80, dtype=np.uint8), "find the toaster")
    assert res_ok["verdict"] == "match"
    assert res_ok["sub_bbox"] == [230, 230, 250, 250]

    weak_scores = iter([[(0.105, 0.65, 0.005, 0, 0.02)], [(0.118, 0.80, 0.015, 0, 0.08)]])
    eng._score_features = lambda *a, **kw: next(weak_scores)
    res_bad = eng.verify(np.full((480, 480, 3), 80, dtype=np.uint8), "find the toaster")
    assert res_bad["verdict"] == "uncertain" and res_bad["sub_bbox"] is None


# Centered 55% zoom recovers small centered tabletop objects without admitting weak crops.
def test_center_zoom_subbox_bar():
    from scripts.fast_vision_server import FastVisionEngine, _siglip_subbox_match

    assert _siglip_subbox_match("center_zoom", 0.122, 0.98, 0.045, 0.048) is True
    assert _siglip_subbox_match("center_zoom", 0.130, 0.90, 0.028, 0.09) is True
    assert _siglip_subbox_match("center_zoom", 0.105, 0.10, -0.020, 0.007) is False
    assert _siglip_subbox_match("center_zoom", 0.115, 0.92, 0.020, 0.03) is False

    eng = FastVisionEngine.__new__(FastVisionEngine)
    eng._is_siglip = True
    eng._clip_model_tag = "fast-vision:siglip2-vit-b-16"
    eng._yw_graph = None
    eng._clip_graphs = {}
    eng._lock = threading.Lock()
    eng._get_prompts_and_features = lambda _inst: (["a desk lamp"], ["an empty wall"], ["desk lamp"], None, None)
    eng._encode_padded_cpu = lambda *a, **kw: None
    eng._propose_regions = lambda bgr, cls, color="": ([], [])

    zoom_scores = iter([[(0.105, 0.62, 0.005, 0, 0.01)], [(0.122, 0.98, 0.045, 0, 0.048)]])
    eng._score_features = lambda *a, **kw: next(zoom_scores)
    res_zoom = eng.verify(np.full((400, 400, 3), 80, dtype=np.uint8), "find the desk lamp")
    assert res_zoom["verdict"] == "match"
    assert res_zoom["sub_bbox"] == [90, 90, 310, 310]


# High-YW verify sub-boxes follow strict SigLIP2 matching, and detect() yw/tile parity holds.
def test_high_yw_and_tile_parity():
    from scripts.fast_vision_server import FastVisionEngine, _siglip_subbox_match

    assert _siglip_subbox_match("regular", 0.131, 0.70, 0.014, 0.118) is False
    assert _siglip_subbox_match("regular", 0.131, 0.82, 0.014, 0.118) is True

    eng = FastVisionEngine.__new__(FastVisionEngine)
    eng._is_siglip = True
    eng._clip_model_tag = "fast-vision:siglip2-vit-b-16"
    eng._yw_graph = None
    eng._clip_graphs = {}
    eng._lock = threading.Lock()
    eng._get_prompts_and_features = lambda _inst: (["a television"], ["a bathroom mirror"], ["television"], None, None)
    eng._encode_padded_cpu = lambda *a, **kw: None
    eng._propose_regions = lambda bgr, cls, color="": ([(160, 30, 500, 370, 0.85, "yw")], [])

    hi_scores_unc = iter([[(0.125, 0.65, 0.008, 0, 0.02)], [(0.131, 0.70, 0.014, 0, 0.118)]])
    eng._score_features = lambda *a, **kw: next(hi_scores_unc)
    res_unc = eng.verify(np.full((480, 640, 3), 80, dtype=np.uint8), "find the television")
    assert res_unc["verdict"] == "uncertain"

    hi_scores_ok = iter([[(0.125, 0.65, 0.008, 0, 0.02)], [(0.131, 0.82, 0.014, 0, 0.118)]])
    eng._score_features = lambda *a, **kw: next(hi_scores_ok)
    res_ver = eng.verify(np.full((480, 640, 3), 80, dtype=np.uint8), "find the television")
    assert res_ver["verdict"] == "match"
    assert res_ver["sub_bbox"] == [160, 30, 500, 370]

    bgr = np.full((480, 640, 3), 80, dtype=np.uint8)
    props = [(200, 120, 260, 180, 0.08, "yw")]
    det_ok = eng._build_detect_response(
        bgr, props, [], [(0.122, 0.94, 0.029, 0, 0.045)],
        ["a toaster"], ["a coffee maker"], color="", w=640, h=480, t0=0.0,
    )
    assert det_ok["detected"] is True
    det_low = eng._build_detect_response(
        bgr, props, [], [(0.105, 0.94, 0.029, 0, 0.045)],
        ["a toaster"], ["a coffee maker"], color="", w=640, h=480, t0=0.0,
    )
    assert det_low["detected"] is False


# VP2 repositioning steps past the current standoff radius instead of re-picking cur_d.
def test_vp2_step_out_past_standoff():
    import math
    import time
    from types import SimpleNamespace

    from decision.semantic_navigation.observation import ObjectTarget, ObservationRequest
    from decision.semantic_navigation.verification import TargetVerification

    def _first_vp2_standoff(target: ObjectTarget, cur_d: float, base_dist: float) -> float:
        mod = SemanticPlannerModule(
            map_query=SimpleNamespace(),
            approach_distance=base_dist,
            allow_live_mapless=True,
            visual_search=True,
            scene_graph_max_age_s=0.0,
        )
        now = time.time()
        epoch = mod._symbolic_llm_instruction_epoch
        robot = PoseStamped(Pose(Vector3(target.position[0] - cur_d, 0.0, 0.87)), frame_id="map", ts=now)
        mod._current_robot_pose = robot
        mod._visual_grounded_targets[target.object_id] = target
        req = ObservationRequest(epoch, f"find {target.label}", target, robot, "task-1")
        state = TargetVerification("task-1", epoch, req.instruction, target, now, now + 30.0, state="repositioning")
        state.viewpoints.append((float(robot.x), float(robot.y), float(robot.z)))
        mod._verification = state
        mod._pending_observation = req
        mod._observed_target = lambda oid: target if oid == target.object_id else None
        mod._dispatch_navigation_goal = lambda *_a, **_kw: SimpleNamespace(state="accepted")
        picked: list[float] = []

        def _preview(x, y, _z):
            picked.append(round(math.hypot(x - target.position[0], y - target.position[1]), 3))
            return {"feasible": True, "start_valid": True, "frame_id": "map", "path": [[robot.x, robot.y], [x, y]]}

        mod._select_observation_goal(req, _preview)
        assert picked
        return picked[0]

    assert _first_vp2_standoff(ObjectTarget("tv-1", "television", (5.0, 0.0, 1.03)), 1.05, 0.72) == 1.39
    assert _first_vp2_standoff(ObjectTarget("tv-1", "television", (5.0, 0.0, 1.03)), 1.20, 0.72) == 1.54
    assert _first_vp2_standoff(ObjectTarget("tv-1", "television", (5.0, 0.0, 1.03)), 1.23, 0.72) == 1.56
    assert _first_vp2_standoff(ObjectTarget("sofa-1", "sofa", (5.0, 0.0, 0.45)), 0.75, 0.75) == 1.05


# Desk lamp includes "lamp" without floor-lamp negative competition and accepts 0.110/0.92/0.028 yw hits.
def test_desklamp_yw_and_bar():
    from scripts.fast_vision_server import FastVisionEngine, _build_clip_prompts

    pos, neg, yw_cls = _build_clip_prompts("find the desk lamp")
    assert "lamp" in yw_cls
    assert "a table or floor lamp" in pos
    assert "a tall floor standing lamp" not in neg

    eng = FastVisionEngine.__new__(FastVisionEngine)
    eng._is_siglip = True
    bgr = np.full((480, 640, 3), 80, dtype=np.uint8)
    props = [(306, 62, 361, 153, 0.05, "yw")]

    res_ok = eng._build_detect_response(
        bgr, props, [], [(0.111, 0.93, 0.031, 0, 0.013)],
        pos, neg, color="", w=640, h=480, t0=0.0,
    )
    assert res_ok["detected"] is True

    res_low_prob = eng._build_detect_response(
        bgr, props, [], [(0.111, 0.89, 0.031, 0, 0.013)],
        pos, neg, color="", w=640, h=480, t0=0.0,
    )
    assert res_low_prob["detected"] is False

    res_low_score = eng._build_detect_response(
        bgr, props, [], [(0.105, 0.95, 0.035, 0, 0.008)],
        pos, neg, color="", w=640, h=480, t0=0.0,
    )
    assert res_low_score["detected"] is False


# Coarse src=tile proposals never trigger single-view strong_close_hit lock, whereas src=yw does.
def test_tile_no_single_view_lock():
    import time
    from types import SimpleNamespace

    from decision.semantic_navigation.search import SearchHistory
    from decision.semantic_navigation.visual_policy import VisualPolicyOutput

    mod = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        allow_live_mapless=True,
        visual_search=True,
        scene_graph_max_age_s=0.0,
    )
    now = time.time()
    ctx = ("b", "", 0)
    mod._navigation_context = ctx
    mod._current_instruction = "find the refrigerator"
    mod._current_robot_pose = PoseStamped(Pose(Vector3(0.0, 0.0, 0.87), Quaternion.from_yaw(0.0)), frame_id="map", ts=now)
    mod._current_scene_graph = SceneGraph(objects=[], ts=now, frame_id="map", map_id="", content_epoch=0)
    mod._search = SearchHistory("find the refrigerator", mod._symbolic_llm_instruction_epoch, ctx, None)

    depth = np.full((120, 160), 1.8, dtype=np.float32)
    intr = CameraIntrinsics(fx=120.0, fy=120.0, cx=80.0, cy=60.0, width=160, height=120)
    obs = SemanticObservation(
        sequence=1,
        source_ts=now,
        completed_ts=now,
        source_generation=1,
        status="negative",
        map_id="",
        content_epoch=0,
        robot_pose=mod._current_robot_pose,
        depth=Image(depth, format=ImageFormat.DEPTH_F32, ts=now),
        camera_info=intr,
        map_from_camera=np.eye(4, dtype=np.float64),
        scene_graph=mod._current_scene_graph,
    )
    tile_out = VisualPolicyOutput(
        target_visible=True,
        object_point=(500.0, 500.0),
        affordance_point=None,
        confidence=0.99,
        score=0.153,
        prob=0.99,
        bbox=(40, 20, 120, 100),
        reason="a refrigerator src=tile s=0.153 p=0.99",
    )
    assert mod.ingest_fast_vision_hit(obs, tile_out, allow_lock=True) is False

    mod._fast_vision_hits.clear()
    yw_out = VisualPolicyOutput(
        target_visible=True,
        object_point=(500.0, 500.0),
        affordance_point=None,
        confidence=0.99,
        score=0.153,
        prob=0.99,
        bbox=(40, 20, 120, 100),
        reason="a refrigerator src=yw s=0.153 p=0.99",
    )
    assert mod.ingest_fast_vision_hit(obs, yw_out, allow_lock=True) is True


# Critic route review skips local-only/no-VLM resolvers so blind heuristics never hijack frontier search.
def test_critic_review_requires_vision_vlm():
    from types import SimpleNamespace

    mod = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        allow_live_mapless=True,
        visual_search=True,
        scene_graph_max_age_s=0.0,
    )
    called: list[str] = []
    done = threading.Event()

    def _fake_review(_inst: str, trig: str, _epoch: int) -> None:
        called.append(trig)
        done.set()

    mod._run_critic_route_review = _fake_review
    alerts = [SimpleNamespace(kind="loop_suspected")]

    mod._goal_resolver = None
    mod._maybe_trigger_critic_route_review(alerts, "find the sink")
    assert called == []

    mod._goal_resolver = SimpleNamespace(
        _primary=SimpleNamespace(supports_vision=True, is_fast_vision_local=True),
    )
    mod._maybe_trigger_critic_route_review(alerts, "find the sink")
    assert called == []

    mod._route_review_last_mono = -100.0
    mod._goal_resolver = SimpleNamespace(
        _primary=SimpleNamespace(supports_vision=True, is_fast_vision_local=False),
    )
    mod._maybe_trigger_critic_route_review(alerts, "find the sink")
    assert done.wait(timeout=2.0)
    assert called == ["loop_suspected"]


# GPU sector and box crops stay disjoint along X and match SigLIP2 normalization.
def test_gpu_sector_crops_disjoint():
    import torch
    import torch.nn.functional as F
    from scripts import fast_vision_server as fvs

    assert fvs._YW_TGT_TOPK >= 128
    assert fvs._YW_LM_TOPK >= 192

    eng = fvs.FastVisionEngine.__new__(fvs.FastVisionEngine)
    eng._device = "cpu"
    eng._torch = torch
    eng._F = F
    eng._clip_mean = torch.tensor([0.5, 0.5, 0.5], dtype=torch.float32).view(1, 3, 1, 1)
    eng._clip_std = torch.tensor([0.5, 0.5, 0.5], dtype=torch.float32).view(1, 3, 1, 1)

    img = torch.zeros((1, 3, 480, 640), dtype=torch.float32)
    img[:, 0, :, :288] = 1.0
    img[:, 1, :, 288:352] = 1.0
    img[:, 2, :, 352:] = 1.0

    crops = eng._gpu_sector_crops(img)
    assert crops.shape == (4, 3, 224, 224)
    assert crops.dtype == torch.float16
    assert float(crops[0, 0].mean().item()) > 0.99
    assert float(crops[0, 2].mean().item()) < -0.99
    assert float(crops[2, 2].mean().item()) > 0.99
    assert float(crops[2, 0].mean().item()) < -0.99

    box_crops = eng._gpu_padded_crops(img, [(10, 10, 60, 60)], scale=1.18)
    assert box_crops.shape == (1, 3, 224, 224)
    assert box_crops.dtype == torch.float16
    assert float(box_crops[0, 0].mean().item()) > 0.99
    assert float(box_crops[0, 2].mean().item()) < -0.99


# Re-observation skips behind-the-wall candidates whose preview path exceeds local step-out range.
def test_vp2_rejects_wall_detour():
    import time
    from types import SimpleNamespace

    from decision.semantic_navigation.observation import ObjectTarget, ObservationRequest
    from decision.semantic_navigation.verification import TargetVerification

    mod = SemanticPlannerModule(
        map_query=SimpleNamespace(),
        approach_distance=0.72,
        allow_live_mapless=True,
        visual_search=True,
        scene_graph_max_age_s=0.0,
    )
    now = time.time()
    epoch = mod._symbolic_llm_instruction_epoch
    target = ObjectTarget("tv-wall", "television", (5.0, 0.0, 1.03))
    robot = PoseStamped(Pose(Vector3(3.95, 0.0, 0.87)), frame_id="map", ts=now)
    mod._current_robot_pose = robot
    mod._visual_grounded_targets[target.object_id] = target
    req = ObservationRequest(epoch, "find the television", target, robot, "task-wall")
    state = TargetVerification("task-wall", epoch, req.instruction, target, now, now + 30.0, state="repositioning")
    state.viewpoints.append((float(robot.x), float(robot.y), float(robot.z)))
    mod._verification = state
    mod._pending_observation = req
    mod._observed_target = lambda oid: target if oid == target.object_id else None

    dispatched: list[tuple[float, float]] = []
    mod._dispatch_navigation_goal = lambda pose, **_kw: dispatched.append((float(pose.x), float(pose.y))) or SimpleNamespace(state="accepted")
    calls = [0]

    def _preview(x, y, z):
        calls[0] += 1
        if calls[0] == 1:
            return {
                "feasible": True,
                "start_valid": True,
                "frame_id": "map",
                "path": [{"x": float(robot.x), "y": 0.0, "z": z}, {"x": float(robot.x) + 15.0, "y": 0.0, "z": z}],
            }
        return {
            "feasible": True,
            "start_valid": True,
            "frame_id": "map",
            "path": [{"x": float(robot.x), "y": 0.0, "z": z}, {"x": float(robot.x) + 1.2, "y": 0.0, "z": z}],
        }

    mod._select_observation_goal(req, _preview)
    assert calls[0] == 2
    assert len(dispatched) == 1


# Keep R0 candidate selection without double-scoring and preserve real target_id on verdict fallback.
def test_fv_client_frontier_select() -> None:
    import asyncio
    import json

    from sim.evaluation.ai2thor.runner import _FastVisionPlannerClient

    client = _FastVisionPlannerClient()
    prompt = (
        "Pick next frontier:\n"
        "A: score=45 eff=45 pos=(1.0, 2.0) d=3.0 sem=0.10\n"
        "B: score=100 eff=80 pos=(3.0, -1.0) d=2.0 sem=0.77\n"
    )
    res = json.loads(asyncio.run(client.chat([{"role": "user", "content": [{"type": "text", "text": prompt}]}])))
    assert res["candidate_id"] == "A"
    assert res["candidate_scores"] == {"A": 8}

    fb = json.loads(asyncio.run(client.chat([{"role": "user", "content": "Prompt without labels"}])))
    assert fb["candidate_id"] == "A"
    assert fb["candidate_scores"] == {"A": 8}

    vf_payload = json.dumps({"instruction": "find bed", "target_id": "fast-fused-1-2"})
    vf = json.loads(asyncio.run(client.chat([
        {"role": "system", "content": "Return JSON with target_id, verdict, reason."},
        {"role": "user", "content": [{"type": "text", "text": vf_payload}]},
    ])))
    assert vf["target_id"] == "fast-fused-1-2"
    assert vf["verdict"] == "uncertain"

    vf_def = json.loads(asyncio.run(client.chat([{"role": "user", "content": "Return target_id and verdict."}])))
    assert vf_def["target_id"] == "fv-target"
    assert vf_def["verdict"] == "uncertain"


# Reject narrow side-clipped sofa boxes whose opposite armrest is out of view.
def test_border_clipped_sofa_guard() -> None:
    from scripts.fast_vision_server import FastVisionEngine, _is_border_clipped_sofa

    assert _is_border_clipped_sofa(["a sofa"], (0, 250, 240, 480), 640) is True
    assert _is_border_clipped_sofa(["a sofa"], (120, 250, 460, 480), 640) is False
    assert _is_border_clipped_sofa(["a sofa"], (0, 250, 500, 480), 640) is False
    assert _is_border_clipped_sofa(["an armchair"], (0, 250, 240, 480), 640) is False

    eng = FastVisionEngine.__new__(FastVisionEngine)
    eng._is_siglip = True
    eng._clip_model_tag = "fast-vision:siglip2-vit-b-16"
    eng._yw_graph = None
    eng._clip_graphs = {}
    eng._lock = threading.Lock()
    bgr = np.full((480, 640, 3), 80, dtype=np.uint8)
    strong = [(0.141, 0.90, 0.025, 0, 0.30)]

    det_clipped = eng._build_detect_response(
        bgr,
        [(0, 250, 240, 480, 0.85, "yw")],
        [],
        strong,
        ["a sofa"],
        ["a single-seat armchair"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_clipped["detected"] is False

    det_interior = eng._build_detect_response(
        bgr,
        [(120, 250, 460, 480, 0.85, "yw")],
        [],
        strong,
        ["a sofa"],
        ["a single-seat armchair"],
        color="",
        w=640,
        h=480,
        t0=0.0,
    )
    assert det_interior["detected"] is True

    eng._get_prompts_and_features = lambda _inst: (["a sofa"], ["a single-seat armchair"], ["sofa"], None, None)
    eng._encode_padded_cpu = lambda _bgr, boxes, **_kw: list(boxes)
    eng._propose_regions = lambda bgr, cls, color="": ([(0, 250, 240, 480, 0.85, "yw")], [])
    eng._score_features = lambda feats, *_a: [
        strong[0] if bx == (0, 250, 240, 480) else (0.115, 0.40, -0.005, 0, 0.02)
        for bx in feats
    ]
    res_ver = eng.verify(bgr, "find the sofa")
    assert res_ver["verdict"] == "uncertain"
    assert res_ver["sub_bbox"] is None




