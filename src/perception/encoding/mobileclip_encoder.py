"""OpenCLIP encoder for cached label embeddings and on-demand visual recall.

The registered mobileclip backend defaults to the OpenAI ViT-B/32 weights.
The camera's label path caches text embeddings. Visual history uses the same
model's image tower on retained BGR frames or batches of object crops.
"""

import logging
from typing import Any

import numpy as np

logger = logging.getLogger(__name__)


class MobileCLIPEncoder:
    """Share one model across text and image queries."""

    def __init__(
        self,
        model_name: str = "ViT-B-32",
        device: str = "auto",
        pretrained: str = "openai",
    ):
        self._model_name = model_name
        self._device = device  # resolved lazily in load_model()
        self._pretrained = pretrained

        self._model: Any = None
        self._preprocess: Any = None
        self._tokenizer: Any = None
        self._feature_dim: int = 0

        self._text_cache: dict[str, np.ndarray] = {}
        self._cache_hits = 0
        self._cache_misses = 0

    @property
    def feature_dim(self) -> int:
        return self._feature_dim

    @property
    def cache_hit_rate(self) -> float:
        total = self._cache_hits + self._cache_misses
        return self._cache_hits / total if total > 0 else 0.0

    def _resolve_device(self) -> str:
        """Resolve 'auto' device string to 'cuda' or 'cpu'."""
        if self._device != "auto":
            return self._device
        try:
            import torch
            return "cuda" if torch.cuda.is_available() else "cpu"
        except ImportError:
            return "cpu"

    def load_model(self) -> None:
        """Load the configured model and its validation transform."""
        self._device = self._resolve_device()
        self._load_openclip()

    def _load_openclip(self) -> None:
        """Keep the validation transform paired with the loaded image tower."""
        import open_clip
        import torch

        clip_model_name = self._model_name.replace("/", "-")
        logger.info(
            "Loading open_clip encoder: %s",
            clip_model_name,
        )

        pretrained = self._pretrained
        if clip_model_name == "ViT-B-32" and pretrained == "openai":
            import glob
            import os

            cache = os.path.expanduser("~/.cache/huggingface/hub/models--timm--vit_base_patch32_clip_224.openai")
            for filename in ("open_clip_model.safetensors", "open_clip_pytorch_model.bin"):
                hits = glob.glob(f"{cache}/snapshots/*/{filename}")
                if hits:
                    pretrained = hits[0]
                    logger.info("Using local CLIP weights: %s", pretrained)
                    break

        self._model, _, self._preprocess = open_clip.create_model_and_transforms(
            clip_model_name,
            pretrained=pretrained,
            device=self._device,
        )
        self._tokenizer = open_clip.get_tokenizer(clip_model_name)
        self._model.eval()

        with torch.no_grad():
            dummy = self._tokenizer(["test"]).to(self._device)
            feat = self._model.encode_text(dummy)
            self._feature_dim = feat.shape[-1]

        logger.info(
            "open_clip text encoder loaded: %s, dim=%d, device=%s",
            clip_model_name, self._feature_dim, self._device,
        )

    def encode_image(self, image: np.ndarray) -> np.ndarray:
        """Encode one BGR camera view into the same space as encode_text."""
        return self.encode_images([image]).squeeze(axis=0)

    def encode_images(self, images: list[np.ndarray]) -> np.ndarray:
        """Encode a batch of retained BGR regions in input order."""
        import torch
        from PIL import Image

        batch = torch.stack([self._preprocess(Image.fromarray(im[:, :, ::-1])) for im in images])
        with torch.inference_mode():
            features = self._model.encode_image(batch.to(self._device))
            vectors: np.ndarray = torch.nn.functional.normalize(features, dim=-1).float().cpu().numpy()
            return vectors

    def precompute_labels(self, labels: list[str]) -> None:
        """
        预编码标签集合并缓存 (USS-Nav: 初始化时一次性完成)。

        由于物体类别集有限 (~10-50 个), 全部预编码仅需 ~5ms。
        """
        uncached = [label for label in labels if label not in self._text_cache]
        if uncached:
            features = self._batch_encode(uncached)
            for label, feat in zip(uncached, features):
                self._text_cache[label] = feat
            logger.info("Pre-encoded %d labels (total cached: %d)", len(uncached), len(self._text_cache))

    def encode_label(self, label: str) -> np.ndarray:
        """
        编码单个标签 → 语义向量 (缓存优先)。

        USS-Nav Eq.2: vi = MobileCLIP.encode_text(li)
        """
        if label in self._text_cache:
            self._cache_hits += 1
            return self._text_cache[label]

        self._cache_misses += 1
        features = self._batch_encode([label])
        feat = features[0]
        self._text_cache[label] = feat
        return feat

    def encode_text(
        self,
        texts: list[str],
        use_cache: bool = True,
    ) -> np.ndarray:
        """
        编码文本列表 (兼容原 CLIPEncoder 接口)。

        Returns:
            (N, feature_dim) 归一化特征矩阵
        """
        if self._model is None or not texts:
            return np.array([])

        results: list[np.ndarray | None] = [None] * len(texts)
        to_encode = []
        to_encode_indices = []

        for i, text in enumerate(texts):
            if use_cache and text in self._text_cache:
                results[i] = self._text_cache[text]
                self._cache_hits += 1
            else:
                self._cache_misses += 1
                to_encode.append(text)
                to_encode_indices.append(i)

        if to_encode:
            features = self._batch_encode(to_encode)
            for idx, feat in zip(to_encode_indices, features):
                results[idx] = feat
                if use_cache:
                    self._text_cache[texts[idx]] = feat

        return np.array(results)

    def _batch_encode(self, texts: list[str]) -> list[np.ndarray]:
        """批量文本编码 (GPU)。"""
        import torch

        tokens = self._tokenizer(texts).to(self._device)
        with torch.no_grad():
            features = self._model.encode_text(tokens)
            features = features / features.norm(dim=-1, keepdim=True)
            return [f.cpu().numpy() for f in features]

    def text_text_similarity(
        self,
        text_query: str,
        text_list: list[str],
    ) -> list[float] | None:
        """文本-文本余弦相似度 (兼容原 CLIPEncoder 接口)。"""
        if self._model is None or not text_list:
            return None
        q_feat = self.encode_label(text_query)
        if q_feat.size == 0:
            return None
        sims = []
        for t in text_list:
            t_feat = self.encode_label(t)
            if t_feat.size == 0:
                sims.append(0.0)
            else:
                sims.append(float(max(0.0, np.dot(q_feat, t_feat))))
        return sims

    def text_image_similarity(
        self,
        text_query: str,
        image_features: list[np.ndarray],
    ) -> list[float]:
        """
        文本与语义特征的相似度 (兼容原接口)。

        注: USS-Nav 模式下 image_features 实际是 text-encoded label features,
        不是真正的图像特征。接口保持一致以兼容 goal_resolver。
        """
        q_feat = self.encode_label(text_query)
        if q_feat.size == 0:
            return [0.0] * len(image_features)
        return [
            float(max(0.0, np.dot(q_feat, f))) if f.size > 0 else 0.0
            for f in image_features
        ]

    def get_statistics(self) -> dict[str, float]:
        return {
            "cache_hit_rate": self.cache_hit_rate,
            "cache_hits": self._cache_hits,
            "cache_misses": self._cache_misses,
            "text_cache_size": len(self._text_cache),
            "feature_dim": self._feature_dim,
        }

    def clear_cache(self):
        self._text_cache.clear()
        self._cache_hits = 0
        self._cache_misses = 0

    def shutdown(self) -> None:
        self._model = None
        self._preprocess = None
        self.clear_cache()
        try:
            import torch
            if torch.cuda.is_available():
                torch.cuda.empty_cache()
        except ImportError:
            pass
        logger.info("MobileCLIP encoder shut down")
