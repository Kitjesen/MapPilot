"""VectorMemoryModule — CLIP embedding + ChromaDB vector search for fuzzy spatial queries.

Stores scene snapshots as CLIP embeddings associated with robot position.
Supports queries like "去上次放背包的地方" → vector search → return position.

Pipeline:
  scene_graph + synchronized map pose + map identity → encode labels → ChromaDB upsert
  query text → CLIP encode → ChromaDB search → top-k (position, score, labels)

ChromaDB runs in-process (persistent mode, no server needed).
Falls back to brute-force numpy search if chromadb not installed.

Ports:
  In: scene_graph, robot_pose, navigation_state; odometry/image for query-only context
  Out: query_result (dict)  — triggered by query_location skill
"""

from __future__ import annotations

import hashlib
import logging
import math
import os
import time
import uuid
from typing import Any

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn
from runtime.backend_status import BackendStatus
from runtime.encoder_protocol import EncoderProtocol
from runtime.module import Module, skill
from runtime.msgs.geometry import PoseStamped
from runtime.msgs.nav import NavigationState, Odometry
from runtime.msgs.numpy_compat import np
from runtime.msgs.semantic import SceneGraph
from runtime.registry import get, register
from runtime.stream import In, Out

_rust_vector_query = load_vision_fn("vector_query_top_k", None)
_rust_cosine_top_k = load_vision_fn("cosine_top_k", None)

logger = logging.getLogger(__name__)

_DEFAULT_PERSIST_DIR = os.path.join(os.path.expanduser("~"), ".nova", "vector_memory")


@register("vector_memory", "default", description="CLIP + ChromaDB spatial vector search")
class VectorMemoryModule(Module, layer=3):
    """Vector-based spatial memory for fuzzy location queries.

    Stores CLIP embeddings of scene snapshots indexed by robot position.
    Queries return the closest matching location from past experience.
    """

    scene_graph: In[SceneGraph]
    odometry:    In[Odometry]
    robot_pose: In[PoseStamped]
    navigation_state: In[NavigationState]
    image:       In[Any]

    query_result: Out[dict]

    def __init__(
        self,
        persist_dir: str = "",
        collection_name: str = "spatial_memory",
        store_interval: float = 5.0,
        max_results: int = 5,
        **kw,
    ):
        super().__init__(**kw)
        self._encoder_status = BackendStatus.configured_as(kw.get("encoder_backend", "auto"))
        self._persist_dir = persist_dir or _DEFAULT_PERSIST_DIR
        self._collection_name = collection_name
        self._store_interval = store_interval
        self._max_results = max_results
        self._model_name = kw.get("encoder_model_name", "ViT-B/32")
        self._device = kw.get("encoder_device", "auto")

        self._collection = None      # ChromaDB collection
        self._encoder: EncoderProtocol | None = None
        self._st_model = None        # sentence-transformers model (fallback to CLIP)
        self._encoder_type = "none"  # "mobileclip" | "clip" | "sentence_transformers" | "lexical_hash" | "none"
        self._embedding_dim: int | None = None
        self._use_chromadb = False

        self._max_np_entries: int = kw.get("max_np_entries", 10000)

        # Fallback numpy store — deque(maxlen) gives O(1) FIFO eviction vs O(n) list.pop(0)
        from collections import deque
        self._np_embeddings: deque = deque(maxlen=self._max_np_entries)
        self._np_metadata: deque = deque(maxlen=self._max_np_entries)
        self._np_cache_rev: int = 0
        self._np_cache_sig: tuple[Any, ...] | None = None
        self._np_matrix_cache: np.ndarray | None = None
        self._np_matrix_metas: list[dict[str, Any]] = []

        self._robot_xy = (0.0, 0.0)
        self._robot_z = 0.0
        self._observation_pose: PoseStamped | None = None
        self._navigation_context: tuple[str, str, int] | None = None
        self._navigation_sequence = 0
        self._latest_labels: list[str] = []
        self._latest_image: np.ndarray | None = None
        self._last_store_time = 0.0
        self._store_count = 0

    def setup(self) -> None:
        self.scene_graph.subscribe(self._on_scene_graph)
        self.odometry.subscribe(self._on_odom)
        self.robot_pose.subscribe(self._on_robot_pose)
        self.navigation_state.subscribe(self._on_navigation_state)
        self.image.subscribe(self._on_image)
        self.scene_graph.set_policy("throttle", interval=self._store_interval)

        self._init_encoder()
        self._init_store()

    def _init_registry_encoder(self, backend: str) -> bool:
        """Create an encoder through the core registry instead of importing semantic/.

        The provider may live in perception, but VectorMemoryModule only
        depends on the core registry/protocol boundary. This keeps memory/ from
        growing a direct business dependency on semantic/perception internals.
        """

        try:
            from runtime.plugin_seed import seed_registered_plugins

            seed_registered_plugins(groups=("perception",))
            provider = get("encoder", backend)
            candidate = provider.create()
            candidate.load_model()
            test_result = candidate.encode_text(["test"])
            if test_result is not None and len(test_result) > 0:
                self._encoder = candidate
                self._encoder_type = backend
                self._encoder_status.use(backend, degraded=False)
                self._embedding_dim = int(np.array(test_result[0]).size)
                logger.info("VectorMemoryModule: %s text encoder ready", backend)
                return True
            logger.info(
                "VectorMemoryModule: %s smoke-test returned empty; trying next encoder",
                backend,
            )
            return False
        except ImportError:
            logger.info("VectorMemoryModule: %s encoder not available", backend)
            return False
        except KeyError:
            logger.info("VectorMemoryModule: %s encoder provider not registered", backend)
            return False
        except Exception as exc:
            logger.warning("VectorMemoryModule: %s encoder init failed: %s", backend, exc)
            return False

    def _init_encoder(self) -> None:
        # Attempt 1: MobileCLIP text encoder (preferred for robot text queries).
        # Encoder constructors do not load weights; load_model() is required
        # before encode_text() can produce embeddings. Attempt 2 keeps the older
        # CLIP backend as a fallback. Both are resolved through runtime.registry so
        # memory/ stays decoupled from perception concrete classes.
        if self._init_registry_encoder("mobileclip"):
            return

        if self._init_registry_encoder("clip"):
            return

        # Attempt 2: sentence-transformers (CPU-safe, 384-dim, semantically meaningful).
        try:
            from sentence_transformers import SentenceTransformer
            self._st_model = SentenceTransformer("all-MiniLM-L6-v2")
            self._encoder_type = "sentence_transformers"
            self._encoder_status.use("sentence_transformers", degraded=False)
            self._embedding_dim = 384
            logger.info("VectorMemoryModule: sentence-transformers encoder ready (all-MiniLM-L6-v2, 384-dim)")
            return
        except ImportError:
            pass
        except Exception as exc:
            logger.warning("VectorMemoryModule: sentence-transformers model load failed: %s", exc)

        # No semantic encoder available: keep the module usable with a stable
        # lexical fallback, while reporting that semantic embeddings are degraded.
        self._encoder_type = "lexical_hash"
        self._encoder_status.use(
            "lexical_hash",
            reason="no semantic text encoder available",
            degraded=True,
        )
        self._embedding_dim = 512
        logger.warning(
            "VectorMemoryModule: no semantic text encoder available; using "
            "deterministic lexical fallback. Install sentence-transformers for "
            "semantic vector search."
        )

    def _init_store(self) -> None:
        try:
            import chromadb
            os.makedirs(self._persist_dir, exist_ok=True)
            client = chromadb.PersistentClient(path=self._persist_dir)
            self._collection = client.get_or_create_collection(
                name=self._collection_name,
                metadata={
                    "hnsw:space": "cosine",
                    "lingtu_encoder_type": self._encoder_type,
                    "lingtu_embedding_dim": str(self._embedding_dim or ""),
                },
            )
            self._use_chromadb = True
            count = self._collection.count()
            logger.info("VectorMemoryModule: ChromaDB ready (%d entries)", count)
        except ImportError:
            logger.info("VectorMemoryModule: chromadb not installed, using numpy fallback")
        except Exception as e:
            logger.warning("VectorMemoryModule: ChromaDB init failed (%s), using numpy", e)

    # ── Input handlers ────────────────────────────────────────────────────────

    def _on_odom(self, odom: Odometry) -> None:
        self._robot_xy = (odom.x, odom.y)
        self._robot_z = getattr(odom, "z", 0.0)

    def _on_image(self, img: np.ndarray) -> None:
        self._latest_image = img

    def _on_robot_pose(self, pose: PoseStamped) -> None:
        self._observation_pose = pose

    def _on_navigation_state(self, state: NavigationState) -> None:
        context = (state.boot_id, state.map_id, int(state.map_content_epoch))
        previous = self._navigation_context
        if previous is not None and previous[0] == state.boot_id and state.sequence <= self._navigation_sequence:
            return
        if previous != context:
            self._observation_pose = None
        self._navigation_context = context
        self._navigation_sequence = int(state.sequence)

    # Called on scene receipt, so freshness is implicit. Stamps are sensor time
    # and are only compared with each other, never with host wall time.
    def _observation_binding(self, scene: SceneGraph) -> dict[str, Any]:
        pose, context = self._observation_pose, self._navigation_context
        if (
            pose is None or context is None or not context[1] or context[2] <= 0
            or scene.frame_id != "map" or pose.frame_id != "map"
            or pose.ts != scene.ts or not math.isfinite(scene.ts) or scene.ts <= 0.0
            or not all(math.isfinite(v) for v in (pose.x, pose.y, pose.z))
        ):
            return {}
        return {
            "map_id": context[1], "map_content_epoch": context[2], "frame_id": "map",
            "x": float(pose.x), "y": float(pose.y), "z": float(pose.z), "ts": scene.ts,
        }

    def _on_scene_graph(self, sg: SceneGraph) -> None:
        labels = [obj.label for obj in sg.objects if obj.label]
        if not labels:
            return

        self._latest_labels = labels
        now = time.time()
        if now - self._last_store_time < self._store_interval:
            return

        self._store_snapshot(labels, binding=self._observation_binding(sg))
        self._last_store_time = now

    # ── Store ─────────────────────────────────────────────────────────────────

    def _snapshot_metadata(
        self, text: str, embedding: np.ndarray, binding: dict[str, Any],
    ) -> dict[str, Any]:
        semantic_encoder_ready = self._semantic_encoder_ready()
        degraded = self._encoder_type == "lexical_hash"
        embedding_dim = int(np.array(embedding).size)
        return {
            "x": float(self._robot_xy[0]),
            "y": float(self._robot_xy[1]),
            "z": float(self._robot_z),
            "labels": text,
            "ts": time.time(),
            "encoder_type": self._encoder_type,
            "semantic_encoder_ready": semantic_encoder_ready,
            "degraded": degraded,
            "navigable": bool(binding) and semantic_encoder_ready and not degraded,
            "embedding_dim": embedding_dim,
            **binding,
        }

    def _store_snapshot(self, labels: list[str], *, binding: dict[str, Any] | None = None) -> None:
        text = ", ".join(sorted(set(labels)))
        embedding = self._encode_text(text)
        if embedding is None:
            return

        meta = self._snapshot_metadata(text, embedding, binding or {})
        doc_id = f"snap_{uuid.uuid4().hex}"
        self._store_count += 1

        if self._use_chromadb and self._collection is not None:
            try:
                self._collection.upsert(
                    ids=[doc_id],
                    embeddings=[embedding.tolist()],
                    metadatas=[meta],
                    documents=[text],
                )
                return
            except Exception as exc:
                logger.warning(
                    "VectorMemory: ChromaDB upsert failed (%s), using numpy fallback",
                    exc,
                )
                self._use_chromadb = False

        self._np_embeddings.append(embedding)
        self._np_metadata.append(meta)
        self._np_cache_rev += 1
        # deque(maxlen) auto-evicts oldest entry automatically.

    def _encode_text(self, text: str) -> np.ndarray | None:
        """Encode text to a unit-L2-normalized embedding vector.

        Priority: MobileCLIP -> CLIP -> sentence-transformers -> deterministic lexical hash.
        The lexical path is intentionally exposed as a degraded runtime fallback
        so fuzzy location queries still work for exact labels without optional
        model dependencies.
        """
        if self._encoder_type in ("mobileclip", "clip") and self._encoder is not None:
            try:
                results = self._encoder.encode_text([text])
                if results is not None and len(results) > 0:
                    vec = np.array(results[0], dtype=np.float32).flatten()
                    norm = float(np.linalg.norm(vec))
                    if norm > 1e-8:
                        vec /= norm
                        return vec
            except Exception as exc:
                logger.debug(
                    "VectorMemory: %s encode_text failed: %s",
                    self._encoder_type,
                    exc,
                )
            return None

        if self._encoder_type == "sentence_transformers" and self._st_model is not None:
            try:
                vec = np.array(
                    self._st_model.encode(text, normalize_embeddings=True),
                    dtype=np.float32,
                ).flatten()
                return vec
            except Exception as exc:
                logger.debug("VectorMemory: sentence-transformers encode failed: %s", exc)
            return None

        # _encoder_type == "lexical_hash": runtime degraded fallback.
        # _encoder_type == "none": setup() was bypassed in lightweight tests.
        return self._hash_embedding(text)

    @staticmethod
    def _hash_embedding(text: str, dim: int = 512) -> np.ndarray:
        """Deterministic hash embedding for text (fallback when no CLIP).

        Tokenizes on spaces, commas, and common stop words to ensure
        'find backpack' matches 'backpack, bench'.
        """
        import re
        _STOP = {
            "go", "to", "the", "find", "where", "is", "a", "an", "my",
            "at", "in", "on", "for", "of", "area", "place", "spot",
        }
        words = re.split(r'[,\s]+', text.lower().strip())
        words = [w for w in words if w and w not in _STOP]
        vec = np.zeros(dim, dtype=np.float32)
        for word in words:
            digest = hashlib.blake2b(word.encode("utf-8"), digest_size=8).digest()
            h = int.from_bytes(digest, byteorder="big", signed=False) % dim
            vec[h] += 1.0
        norm = np.linalg.norm(vec)
        if norm > 0:
            vec /= norm
        return vec

    # ── Query ─────────────────────────────────────────────────────────────────

    def _entry_count(self) -> int:
        if self._use_chromadb and self._collection is not None:
            try:
                return int(self._collection.count())
            except Exception as exc:
                logger.warning(
                    "VectorMemory: ChromaDB count failed (%s), using numpy fallback",
                    exc,
                )
                self._use_chromadb = False
        return len(self._np_embeddings)

    def _hit_matches_active_encoder(self, meta: dict[str, Any] | None) -> bool:
        if not isinstance(meta, dict):
            return False

        meta_encoder = str(meta.get("encoder_type") or "")
        if meta_encoder != self._encoder_type:
            return False

        meta_dim = meta.get("embedding_dim")
        if meta_dim is not None and self._embedding_dim is not None:
            try:
                if int(meta_dim) != int(self._embedding_dim):
                    return False
            except (TypeError, ValueError):
                return False
        return True

    def _query(self, text: str, n: int = 0) -> list[dict]:
        n = n or self._max_results
        embedding = self._encode_text(text)
        if embedding is None:
            return []

        if self._use_chromadb and self._collection is not None:
            try:
                count = int(self._collection.count())
                results = self._collection.query(
                    query_embeddings=[embedding.tolist()],
                    n_results=min(n, max(count, 1)),
                )
                hits = []
                for i in range(len(results["ids"][0])):
                    meta = results["metadatas"][0][i]
                    if not self._hit_matches_active_encoder(meta):
                        continue
                    hits.append({
                        **meta,
                        "x": meta["x"],
                        "y": meta["y"],
                        "z": meta.get("z", 0.0),
                        "labels": meta.get("labels", ""),
                        "score": 1.0 - results["distances"][0][i],  # cosine → similarity
                        "ts": meta.get("ts", 0),
                        "encoder_type": meta.get("encoder_type", "unknown"),
                        "semantic_encoder_ready": bool(meta.get("semantic_encoder_ready", False)),
                        "degraded": bool(meta.get("degraded", True)),
                        "navigable": bool(meta.get("navigable", False)),
                        "embedding_dim": meta.get("embedding_dim"),
                    })
                return hits
            except Exception as e:
                logger.warning("VectorMemory: ChromaDB query failed: %s", e)
                return self._numpy_query(embedding, n)
        else:
            return self._numpy_query(embedding, n)

    def _get_np_matrix_cache(self, q_dim: int) -> tuple[np.ndarray, list[dict[str, Any]]]:
        """Build or reuse contiguous float32 matrix for active-encoder vectors."""
        n_emb = len(self._np_embeddings)
        n_meta = len(self._np_metadata)
        sig = (
            self._np_cache_rev,
            n_emb,
            n_meta,
            id(self._np_embeddings[0]) if n_emb else 0,
            id(self._np_embeddings[-1]) if n_emb else 0,
            id(self._np_metadata[-1]) if n_meta else 0,
            self._encoder_type,
            self._embedding_dim,
            q_dim,
        )
        if sig == self._np_cache_sig and self._np_matrix_cache is not None:
            return self._np_matrix_cache, self._np_matrix_metas

        rows: list[np.ndarray] = []
        metas: list[dict[str, Any]] = []
        target_shape = (q_dim,)
        for vec, meta in zip(list(self._np_embeddings), list(self._np_metadata)):
            if not self._hit_matches_active_encoder(meta):
                continue
            arr = np.asarray(vec, dtype=np.float32).flatten()
            if arr.shape != target_shape:
                continue
            rows.append(arr)
            metas.append(meta)
        mat = np.ascontiguousarray(np.stack(rows), dtype=np.float32) if rows else np.empty((0, q_dim), dtype=np.float32)
        self._np_matrix_cache = mat
        self._np_matrix_metas = metas
        self._np_cache_sig = sig
        return mat, metas

    def _numpy_query(self, query_vec: np.ndarray, n: int) -> list[dict]:
        if not self._np_embeddings:
            return []

        q_flat = np.asarray(query_vec, dtype=np.float32).flatten()
        if not is_vision_core_disabled() and _rust_cosine_top_k is not None:
            try:
                mat, metas = self._get_np_matrix_cache(q_flat.shape[0])
                if mat.shape[0] == 0:
                    return []
                hits = _rust_cosine_top_k(mat, q_flat, int(n), 0.1, False)
                return [{**metas[idx], "score": float(score)} for idx, score in hits]
            except Exception as exc:
                logger.warning("VectorMemory: rust query failed (%s), falling back to numpy", exc)

        return self._py_numpy_query(q_flat, n)

    def _py_numpy_query(self, query_vec: np.ndarray, n: int) -> list[dict]:
        rows = []
        metas = []
        query_vec = np.asarray(query_vec, dtype=np.float32).flatten()
        for vec, meta in zip(list(self._np_embeddings), list(self._np_metadata)):
            arr = np.asarray(vec, dtype=np.float32).flatten()
            if arr.shape != query_vec.shape:
                continue
            if not self._hit_matches_active_encoder(meta):
                continue
            rows.append(arr)
            metas.append(meta)

        if not rows:
            return []

        try:
            mat = np.stack(rows)
            sims = mat @ query_vec
        except Exception as exc:
            logger.warning("VectorMemory: numpy query failed: %s", exc)
            return []

        top_idx = np.argsort(sims)[::-1][:n]
        return [
            {**metas[i], "score": float(sims[i])}
            for i in top_idx if sims[i] > 0.1
        ]

    # ── @skill methods (MCP-exposed) ──────────────────────────────────────────

    @skill
    def query_location(self, text: str) -> str:
        """Fuzzy search for a location by natural language description.

        Example: "去上次放背包的地方" → returns closest matching position.
        """
        import json
        results = self._query(text)
        semantic_encoder_ready = self._semantic_encoder_ready()
        degraded = self._encoder_type == "lexical_hash"
        context = self._navigation_context
        results = [
            {**hit, "navigable": bool(
                semantic_encoder_ready and not degraded and hit.get("navigable") is True
                and context and context[1] and context[2] > 0
                and hit.get("map_id") == context[1]
                and hit.get("map_content_epoch") == context[2]
                and hit.get("frame_id") == "map"
            )}
            for hit in results
        ]
        # Prefer a usable same-map observation within the retrieved candidates.
        results.sort(key=lambda hit: hit["navigable"], reverse=True)
        navigable = bool(results and results[0]["navigable"])
        if not results:
            return json.dumps({
                "query": text,
                "found": False,
                "results": [],
                "encoder_type": self._encoder_type,
                "semantic_encoder_ready": semantic_encoder_ready,
                "degraded": degraded,
                "navigable": navigable,
            }, ensure_ascii=False)
        return json.dumps({
            "query": text,
            "found": True,
            "best": dict(results[0]),
            "results": results[:3],
            "encoder_type": self._encoder_type,
            "semantic_encoder_ready": semantic_encoder_ready,
            "degraded": degraded,
            "navigable": navigable,
        }, ensure_ascii=False)

    def _semantic_encoder_ready(self) -> bool:
        return self._encoder_type in (
            "mobileclip",
            "clip",
            "sentence_transformers",
        )

    def _encoder_backend_health(self) -> dict[str, Any]:
        fields = self._encoder_status.as_health_fields()
        if self._encoder_type == "none" or fields["backend"] == self._encoder_type:
            return fields
        degraded = self._encoder_type == "lexical_hash"
        return {
            "configured_backend": fields["configured_backend"],
            "backend": self._encoder_type,
            "degraded": degraded,
            "degraded_reason": (
                "no semantic text encoder available" if degraded else ""
            ),
        }

    def health(self) -> dict[str, Any]:
        info = super().port_summary()
        entry_count = self._entry_count()
        info["entry_count"] = entry_count
        info["backend"] = "chromadb" if self._use_chromadb else "numpy"
        info["store_count"] = self._store_count
        info["encoder_ready"] = self._encoder_type != "none"
        info["semantic_encoder_ready"] = self._semantic_encoder_ready()
        info["degraded"] = self._encoder_type == "lexical_hash"
        info["encoder_type"] = self._encoder_type
        info["encoder_backend"] = self._encoder_backend_health()
        info["embedding_dim"] = self._embedding_dim
        info["persist_dir"] = self._persist_dir
        return info

    @skill
    def get_memory_stats(self) -> str:
        """Return vector memory statistics."""
        import json
        count = self._entry_count()
        return json.dumps({
            "backend": "chromadb" if self._use_chromadb else "numpy",
            "entries": count,
            "store_count": self._store_count,
            "persist_dir": self._persist_dir,
            "max_np_entries": self._max_np_entries,
            "encoder_type": self._encoder_type,
            "encoder_backend": self._encoder_backend_health(),
            "semantic_encoder_ready": self._semantic_encoder_ready(),
            "degraded": self._encoder_type == "lexical_hash",
            "embedding_dim": self._embedding_dim,
        })
