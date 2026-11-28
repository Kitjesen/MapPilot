"""GPU memory cleanup helpers for perception backends."""

from __future__ import annotations

import logging

logger = logging.getLogger(__name__)


def _try_empty_cuda_cache() -> None:
    """Release cached CUDA memory when torch/NumPy are safely available."""
    try:
        from runtime.msgs.numpy_compat import numpy_import_is_safe

        if not numpy_import_is_safe():
            logger.debug("Skipping torch CUDA cache cleanup: NumPy import is unsafe")
            return

        import torch

        if torch.cuda.is_available():
            torch.cuda.empty_cache()
    except Exception:
        pass
