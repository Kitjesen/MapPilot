"""Fair zero-prior frontier baselines for the unified 3,000 m2 interactive navigation benchmark.

All methods share the identical empty structural shell map, zero oracle object coordinates/masses,
onboard depth (opt.geomgroup[2]=0, [4]=1), 50 Hz wheel-legged RL controller, and scoring logic.

- `MPPI-Avoid`: reactive online depth + MPPI avoidance without pushing.
- `VLMnav-Voxel`: 0.10 m binary 2D voxel navigability mask + 11 polar rays (Goetting et al., NeuS 2025).
- `HybridA-Push`: zero-prior blocker detection + fixed push threshold (Bi et al., IROS 2025) via UnifiedController.
- `NAMO-Unc`: zero-prior blocker detection + Laplace midpoint p=0.50 (Zhang et al., 2025) via UnifiedController.
- `SVG-MPPI`: semantic-visibility passage weighting + rolling-depth MPPI + online resistance reclassification
  aligned with TU Delft `tud-amr/SVG-MPPI` (Weeda et al., ICRA 2025).
- `VL-Affordance`: real GPU YOLO-World v2 + OpenCLIP ViT-B-32 zero-shot affordance classifier over live
  RGB crops paired with state-conditioned graph + safety abort (inspired by AINav 2025 & MultINav 2026).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

from decision.semantic_navigation.interactive_perception import (
    BlockerObservation,
    OnlineInteractiveMap,
    detect_corridor_blockers,
)
from decision.semantic_navigation.proprio_impedance import ProprioImpedanceEstimator
from decision.semantic_navigation.unified_controller import _lookahead_carrot, _steer
from sim.evaluation.external_baselines import (
    SvgMppiController,
    VlmnavGeomAgent,
    depth_open_side,
    depth_to_obs_xy,
)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class VlaffordanceScorer:
    """Real GPU OpenCLIP ViT-B-32 + optional YOLO-World v2 crop affordance scorer (offline cache)."""

    _PROMPTS = (
        ("pushable ajar wooden or teal office door", 0.78),
        ("lightweight cardboard shipping box", 0.82),
        ("heavy steel tool chest or metal crate", 0.14),
        ("solid locked wall or dark barrier", 0.12),
        ("rolling leather office chair", 0.35),
    )

    def __init__(self, device: str = "cuda") -> None:
        self._device = device
        self._loaded = False
        self._clip_model: Any = None
        self._preprocess: Any = None
        self._text_feat: Any = None
        self._yolo: Any = None

    def _ensure_loaded(self) -> None:
        if self._loaded:
            return
        import open_clip
        import torch

        dev = self._device if (self._device == "cuda" and torch.cuda.is_available()) else "cpu"
        self._device = dev
        clip_path = Path.home() / ".cache" / "clip" / "ViT-B-32.pt"
        if not clip_path.is_file():
            raise FileNotFoundError(f"Offline OpenCLIP weights missing: {clip_path}")
        model, _, preprocess = open_clip.create_model_and_transforms(
            "ViT-B-32", pretrained=str(clip_path), device=dev, weights_only=False
        )
        model.eval()
        tok = open_clip.get_tokenizer("ViT-B-32")
        with torch.no_grad():
            tx = tok([p for p, _ in self._PROMPTS]).to(dev)
            tf = model.encode_text(tx)
            tf = tf / tf.norm(dim=-1, keepdim=True)
        self._clip_model = model
        self._preprocess = preprocess
        self._text_feat = tf

        yolo_path = Path.home() / ".cache" / "ultralytics" / "yolov8s-worldv2.pt"
        if yolo_path.is_file():
            from ultralytics import YOLO

            ym = YOLO(str(yolo_path))
            ym.set_classes(["door", "cardboard box", "metal tool chest", "crate", "chair"])
            self._yolo = ym
        self._loaded = True

    def score_blocker(self, rgb: np.ndarray, blocker: BlockerObservation) -> float:
        """Return visual movability prior p_vis in [0.10, 0.90] from real RGB crop embeddings."""
        import torch
        from PIL import Image

        self._ensure_loaded()
        h, w = rgb.shape[:2]
        box = blocker.bbox_px
        if box is None:
            x0, y0, x1, y1 = w // 3, h // 4, (2 * w) // 3, (3 * h) // 4
        else:
            x0, y0, x1, y1 = box
            x0, x1 = max(0, x0), min(w, max(x0 + 16, x1))
            y0, y1 = max(0, y0), min(h, max(y0 + 16, y1))

        # Optionally tighten ROI using YOLO-World v2 detection overlapping the perceived cluster.
        if self._yolo is not None:
            preds = self._yolo.predict(rgb, conf=0.18, imgsz=320, verbose=False, device=self._device)
            if preds and len(preds[0].boxes) > 0:
                bx_c, by_c = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
                best_d = 75.0
                for bxy in preds[0].boxes.xyxy.cpu().numpy():
                    cx, cy = 0.5 * (bxy[0] + bxy[2]), 0.5 * (bxy[1] + bxy[3])
                    d = math.hypot(cx - bx_c, cy - by_c)
                    if d < best_d:
                        best_d = d
                        x0, y0, x1, y1 = max(0, int(bxy[0])), max(0, int(bxy[1])), min(w, int(bxy[2])), min(h, int(bxy[3]))

        crop = Image.fromarray(rgb[y0:y1, x0:x1])
        img_t = self._preprocess(crop).unsqueeze(0).to(self._device)
        with torch.no_grad():
            im_f = self._clip_model.encode_image(img_t)
            im_f = im_f / im_f.norm(dim=-1, keepdim=True)
            logits = (100.0 * im_f @ self._text_feat.T)[0]
            probs = torch.softmax(logits, dim=-1).cpu().numpy()
        p_vis = float(sum(float(pr) * wt for pr, (_, wt) in zip(probs, self._PROMPTS)))
        return max(0.10, min(0.90, p_vis))


class MppiAvoidBaseline:
    """Non-interactive MPPI reactive obstacle avoidance over online depth + empty-shell A*."""

    def __init__(self, omap: OnlineInteractiveMap, seed: int = 0) -> None:
        self.omap = omap
        self.ctrl = SvgMppiController(k_samples=64, horizon=16, dt_s=0.15, lam=1.0, seed=seed)
        self.ctrl.w_obs_static = 32.0
        self.wps: list[tuple[float, float]] = []
        self._tick = 0
        self.peak_leg_torque = 0.0
        self.peak_wheel_torque = 0.0
        self.probes_started = 0
        self.aborts = 0
        self.nbv_peeks = 0
        self.hidden_detected = 0

    def reset_episode(self, *, clear_persistent: bool = False) -> None:
        self.omap.reset_dynamic()
        self.ctrl.reset()
        self.wps = []
        self._tick = 0
        self.peak_leg_torque = 0.0
        self.peak_wheel_torque = 0.0

    def step(self, *, rx: float, ry: float, yaw: float, goal_xy: tuple[float, float], depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray, tau_leg: object, tau_wheel: object, **_: Any) -> tuple[float, float]:
        self._tick += 1
        tl = math.sqrt(sum(float(v) ** 2 for v in tau_leg))  # type: ignore[union-attr]
        tw = sum(abs(float(v)) for v in tau_wheel) / 4.0  # type: ignore[union-attr]
        self.peak_leg_torque = max(self.peak_leg_torque, tl)
        self.peak_wheel_torque = max(self.peak_wheel_torque, tw)
        if self._tick == 1 or self._tick % 10 == 0 or not self.wps:
            self.omap.integrate_depth(depth, k_mat, cam_t, rx, ry)
            res = self.omap.plan_path((rx, ry), goal_xy, use_dynamic=True) or self.omap.plan_path((rx, ry), goal_xy, use_dynamic=False)
            self.wps = res[0] if res else [goal_xy]
        carrot = _lookahead_carrot(self.wps, rx, ry, look_m=2.6) or goal_xy
        if self._tick % 3 == 1:
            cmd = self.ctrl.plan(depth, k_mat, cam_t, rx, ry, yaw, carrot, push_zones=None)
            self._last = (cmd.linear_x, cmd.angular_z)
        return self._last


class VlmnavVoxelBaseline:
    """Faithful 0.10 m binary 2D voxel navigability mask + 11 polar rays (Goetting et al., NeuS 2025)."""

    def __init__(self, omap: OnlineInteractiveMap) -> None:
        self.omap = omap
        self.agent = VlmnavGeomAgent(voxel_m=0.10, r_max=3.0)
        self.wps: list[tuple[float, float]] = []
        self._tgt: tuple[float, float] | None = None
        self._tick = 0
        self.peak_leg_torque = 0.0
        self.peak_wheel_torque = 0.0
        self.probes_started = 0
        self.aborts = 0
        self.nbv_peeks = 0
        self.hidden_detected = 0

    def reset_episode(self, *, clear_persistent: bool = False) -> None:
        self.omap.reset_dynamic()
        self.agent.reset()
        self.wps = []
        self._tgt = None
        self._tick = 0
        self.peak_leg_torque = 0.0
        self.peak_wheel_torque = 0.0

    def step(self, *, rx: float, ry: float, yaw: float, goal_xy: tuple[float, float], depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray, tau_leg: object, tau_wheel: object, **_: Any) -> tuple[float, float]:
        self._tick += 1
        tl = math.sqrt(sum(float(v) ** 2 for v in tau_leg))  # type: ignore[union-attr]
        tw = sum(abs(float(v)) for v in tau_wheel) / 4.0  # type: ignore[union-attr]
        self.peak_leg_torque = max(self.peak_leg_torque, tl)
        self.peak_wheel_torque = max(self.peak_wheel_torque, tw)
        if self._tick == 1 or self._tick % 10 == 0 or not self.wps:
            self.omap.integrate_depth(depth, k_mat, cam_t, rx, ry)
            res = self.omap.plan_path((rx, ry), goal_xy, use_dynamic=True) or self.omap.plan_path((rx, ry), goal_xy, use_dynamic=False)
            self.wps = res[0] if res else [goal_xy]
            carrot = _lookahead_carrot(self.wps, rx, ry, look_m=2.8) or goal_xy
            self._tgt = self.agent.propose_target(rx, ry, yaw, carrot, depth, k_mat, cam_t) or carrot
        if self._tgt is None:
            return 0.0, 0.45 * depth_open_side(depth)
        return _steer(self._tgt[0], self._tgt[1], rx, ry, yaw, max_vx=0.48)


class SvgMppiZeroPriorBaseline:
    """Zero-prior SVG-MPPI aligned with TU Delft `tud-amr/SVG-MPPI` (Weeda et al., ICRA 2025).

    Perceived residual clusters become weighted passage nodes (cost = movability * mass_proxy)
    in the global route; soft push-zone costs guide MPPI rollouts; sustained resistance triggers
    reclassification to static obstacle (`w_obs = 28.0`), reverse recovery, and global replanning.
    """

    def __init__(self, omap: OnlineInteractiveMap, seed: int = 0) -> None:
        self.omap = omap
        self.ctrl = SvgMppiController(k_samples=64, horizon=16, dt_s=0.15, lam=1.0, seed=seed)
        self.ctrl.w_obs_static = 28.0
        self.stall = ProprioImpedanceEstimator()
        self.wps: list[tuple[float, float]] = []
        self._push_zones: list[tuple[float, float, float, float]] = []
        self._reclass: list[tuple[float, float]] = []
        self._tick = 0
        self._rev_left = 0
        self._last = (0.0, 0.0)
        self.peak_leg_torque = 0.0
        self.peak_wheel_torque = 0.0
        self.probes_started = 0
        self.aborts = 0
        self.nbv_peeks = 0
        self.hidden_detected = 0
        self._in_zone_prev = False

    def reset_episode(self, *, clear_persistent: bool = False) -> None:
        self.omap.reset_dynamic()
        self.ctrl.reset()
        self.stall = ProprioImpedanceEstimator()
        self.wps = []
        self._push_zones.clear()
        self._reclass.clear()
        self._tick = 0
        self._rev_left = 0
        self._last = (0.0, 0.0)
        self.peak_leg_torque = 0.0
        self.peak_wheel_torque = 0.0
        self._in_zone_prev = False

    def _mass_proxy(self, bl: BlockerObservation) -> float:
        # SVG-MPPI uses object mass proxy below mass_threshold; without mass oracle, use geometry proxy.
        if bl.is_door_like:
            return 1.2
        area = bl.size_xy[0] * bl.size_xy[1]
        return 1.8 if (area < 0.55 and bl.z_max < 0.72) else 4.2

    def step(
        self,
        *,
        rx: float,
        ry: float,
        rz: float,
        yaw: float,
        v_fwd: float,
        tilt_deg: float,
        wheel_vel: object,
        tau_wheel: object,
        tau_leg: object,
        goal_xy: tuple[float, float],
        depth: np.ndarray,
        k_mat: np.ndarray,
        cam_t: np.ndarray,
        **_: Any,
    ) -> tuple[float, float]:
        self._tick += 1
        tl = math.sqrt(sum(float(v) ** 2 for v in tau_leg))  # type: ignore[union-attr]
        tw = sum(abs(float(v)) for v in tau_wheel) / 4.0  # type: ignore[union-attr]
        self.peak_leg_torque = max(self.peak_leg_torque, tl)
        self.peak_wheel_torque = max(self.peak_wheel_torque, tw)

        if self._rev_left > 0:
            self._rev_left -= 1
            if self._rev_left == 0:
                res = self.omap.plan_path((rx, ry), goal_xy, use_dynamic=False)
                self.wps = res[0] if res else [goal_xy]
            self._last = (-0.28, 0.0)
            return self._last

        # Check whether robot is near a perceived movable passage zone.
        near_zone = next((z for z in self._push_zones if math.hypot(rx - z[0], ry - z[1]) <= z[2] + 0.55), None)
        if near_zone is not None and not self._in_zone_prev:
            self.probes_started += 1
            self.stall.reset_probe((rx, ry))
        self._in_zone_prev = near_zone is not None

        # SVG-MPPI resistance reclassification relies on observable velocity stall & tilt (no torque-slip model).
        snap = self.stall.step(
            xy=(rx, ry), z=rz, v_fwd=v_fwd, v_cmd=self._last[0], tilt_deg=tilt_deg,
            wheel_vel=wheel_vel, tau_wheel=tau_wheel, tau_leg=tau_leg, active_probe=(near_zone is not None),
        )
        if near_zone is not None and snap.abort and snap.reason in ("odom_stall", "imu_tilt", "height_drop"):
            self.aborts += 1
            cx, cy = near_zone[0], near_zone[1]
            self._reclass.append((cx, cy))
            self._push_zones = [z for z in self._push_zones if math.hypot(z[0] - cx, z[1] - cy) > 0.65]
            self.omap.set_taboo_circle(cx, cy, 0.72)
            self._rev_left = 36
            self._in_zone_prev = False
            self._last = (-0.28, 0.0)
            return self._last

        if self._tick == 1 or self._tick % 10 == 0 or not self.wps:
            self.omap.integrate_depth(depth, k_mat, cam_t, rx, ry)
            blockers = detect_corridor_blockers(depth, k_mat, cam_t, self.omap)
            zones: list[tuple[float, float, float, float]] = []
            for bl in blockers:
                cx, cy = bl.centroid_xy
                if any(math.hypot(cx - rx_i, cy - ry_i) <= 0.85 for rx_i, ry_i in self._reclass):
                    continue
                mp = self._mass_proxy(bl)
                zones.append((cx, cy, 0.72 if bl.is_door_like else 0.58, mp))
            self._push_zones = zones
            # Plan route over static shell + reclassified immovable taboos so soft push zones stay reachable.
            res = self.omap.plan_path((rx, ry), goal_xy, use_dynamic=False)
            self.wps = res[0] if res else [goal_xy]

        carrot = _lookahead_carrot(self.wps, rx, ry, look_m=2.8) or goal_xy
        if self._tick % 3 == 1:
            cmd = self.ctrl.plan(depth, k_mat, cam_t, rx, ry, yaw, carrot, push_zones=self._push_zones)
            self._last = (cmd.linear_x, cmd.angular_z)
        return self._last
