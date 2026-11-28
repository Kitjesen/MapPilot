"""video_gs backend — synced RGB-D / video 3DGS + structural GLB exporter.

Registered as ``video_gs`` in the reconstruction server registry. Uses exact
robot SLAM camera poses when running on a CUDA workstation (e.g. RTX 5090 with
nerfstudio ``splatfacto``) to emit both ``scene.splat`` and ``scene.glb``, and
cleanly falls back to CPU structural ``scene.glb`` when requested.
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any

from perception.reconstruction.video_scene_pipeline import (
    VideoReconOptions,
    probe_toolchain,
    reconstruct_from_keyframes,
)

from .base import Keyframe, ReconBackendBase, ReconResult
from .registry import register_backend


@register_backend("video_gs")
class VideoGaussianBackend(ReconBackendBase):
    """Export aligned ``scene.splat`` + ``scene.glb`` + ``scene_manifest.json``."""

    name = "video_gs"

    def check_dependencies(self) -> tuple[bool, str]:
        tc = probe_toolchain()
        if tc.torch_cuda and tc.ns_train and tc.ns_export:
            gpu = tc.gpu_name or "CUDA GPU"
            return True, f"ready ({gpu}, nerfstudio splatfacto)"
        return True, "cpu structural fallback only (install torch+CUDA and nerfstudio for 3DGS)"

    def reconstruct(
        self,
        keyframes: list[Keyframe],
        output_dir: Path,
        **options: Any,
    ) -> ReconResult:
        t0 = time.perf_counter()
        if not keyframes:
            return ReconResult(success=False, message="No keyframes provided")

        opts = VideoReconOptions(
            max_iterations=int(options.get("max_iterations", 15000)),
            method=str(options.get("method", "splatfacto")),
            max_splats=int(options.get("max_splats", 500_000)),
            min_opacity=float(options.get("min_opacity", 0.02)),
        )
        ref_pcd = options.get("reference_pcd_path")
        allow_fallback = bool(options.get("allow_cpu_fallback", True))

        try:
            summary = reconstruct_from_keyframes(
                keyframes,
                output_dir,
                reference_pcd_path=Path(ref_pcd) if ref_pcd else None,
                options=opts,
                allow_cpu_fallback=allow_fallback,
            )
        except Exception as exc:
            return ReconResult(
                success=False,
                num_frames=len(keyframes),
                elapsed_sec=time.perf_counter() - t0,
                message=str(exc),
            )

        primary = summary.splat_path or summary.mesh_path
        fmt = "gaussian_splat" if summary.splat_path else "glb"
        return ReconResult(
            success=primary is not None,
            output_path=primary,
            output_format=fmt,
            num_frames=len(keyframes),
            elapsed_sec=time.perf_counter() - t0,
            message="; ".join(summary.notes) if summary.notes else "ok",
            extra=summary.to_dict(),
        )
