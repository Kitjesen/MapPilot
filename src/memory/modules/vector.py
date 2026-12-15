"""VectorMemoryModule — CLIP embedding + ChromaDB vector search for fuzzy spatial queries.

Index detected label text from each sampled SemanticObservation. Each result
describes the observer and carries its capture time and sequence so visual
search can retrieve the corresponding view. The planner owns the images.
Image recall uses the same encoder's visual tower for retained photos and
detection crops. The archive caches those vectors under the selected model.

ChromaDB runs in-process (persistent mode, no server needed).
Falls back to brute-force numpy search if chromadb not installed.

The Host supplies observation and navigation_state. Standalone compositions
can supply scene_graph and robot_pose. The query_location skill publishes
query_result with the ranked candidates.
"""

from __future__ import annotations

import hashlib
import logging
import math
import os
import threading
import time
import uuid
from typing import Any

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn
from memory.storage.temporal_store import TemporalStore
from runtime.backend_status import BackendStatus
from runtime.config import get_config
from runtime.encoder_protocol import EncoderProtocol
from runtime.module import Module, skill
from runtime.msgs.geometry import PoseStamped
from runtime.msgs.nav import NavigationState, Odometry
from runtime.msgs.numpy_compat import np
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.registry import get, register
from runtime.stream import In, Out

_rust_vector_query = load_vision_fn("vector_query_top_k", None)
_rust_cosine_top_k = load_vision_fn("cosine_top_k", None)

logger = logging.getLogger(__name__)

_DEFAULT_PERSIST_DIR = os.path.join(os.path.expanduser("~"), ".nova", "vector_memory")


@register("vector_memory", "default", description="CLIP + ChromaDB spatial vector search")
class VectorMemoryModule(Module, layer=3):
    """Vector-based spatial memory for fuzzy location queries.

    Stores text embeddings of object labels indexed by robot position.
    Queries return the closest matching location from past experience.
    """

    observation: In[SemanticObservation]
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
        self._model_name = kw.get("encoder_model_name") or get_config().perception.encoder.clip_model_name
        self._device = kw.get("encoder_device", "auto")

        self._collection = None      # ChromaDB collection
        self._encoder: EncoderProtocol | None = None
        self._st_model = None        # sentence-transformers model (fallback to CLIP)
        self._encoder_type = "none"  # "mobileclip" | "clip" | "sentence_transformers" | "lexical_hash" | "none"
        self._embedding_dim: int | None = None
        self._last_query_embedding: tuple[str, np.ndarray] | None = None
        self._image_vectors: dict[tuple[str, float], np.ndarray] = {}
        self._image_lock = threading.Lock()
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
        self._np_ring_buf: np.ndarray | None = None
        self._np_ring_metas: list[dict[str, Any]] = []
        self._np_ring_len: int = 0
        self._np_ring_cursor: int = 0
        self._np_ring_dim: int = 0
        self._np_ring_encoder: tuple[str, int | None] = ("", None)
        self._np_ring_tail_id: int = 0
        self._np_ring_src_len: int = 0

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
        self.observation.subscribe(self._on_observation)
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
            provider: Any = get("encoder", backend)
            candidate = provider.create(model_name=self._model_name, device=self._device)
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
        self._last_query_embedding = None
        self._image_vectors.clear()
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
            collection = client.get_or_create_collection(
                name=self._collection_name,
                metadata={
                    "hnsw:space": "cosine",
                    "lingtu_encoder_type": self._encoder_type,
                    "lingtu_embedding_dim": str(self._embedding_dim or ""),
                },
            )
            count = collection.count()
            self._collection = collection
            self._use_chromadb = True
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
            self._image_vectors.clear()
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

    def _on_observation(self, obs: SemanticObservation) -> None:
        if obs.status != "positive" or obs.robot_pose is None or obs.scene_graph is None:
            return
        self._observation_pose = obs.robot_pose
        context = self._navigation_context
        binding = self._observation_binding(obs.scene_graph) if (
            context and context[1:] == (obs.map_id, obs.content_epoch)
        ) else {}
        self._record_labels([obj.label for obj in obs.detections if obj.label],
                            {"ts": obs.source_ts, "sequence": obs.sequence, **binding})

    def _on_scene_graph(self, sg: SceneGraph) -> None:
        if self.observation.latest is None:
            self._record_labels([obj.label for obj in sg.objects if obj.label], self._observation_binding(sg))

    def _record_labels(self, labels: list[str], binding: dict[str, Any]) -> None:
        if not labels:
            return

        self._latest_labels = labels
        now = time.time()
        if now - self._last_store_time < self._store_interval:
            return

        self._store_snapshot(labels, binding=binding)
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
            "navigable": bool(binding.get("map_id")) and semantic_encoder_ready and not degraded,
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

        self._append_np_entry(embedding, meta)
        # deque(maxlen) auto-evicts oldest entry automatically.

    def _append_np_entry(self, embedding: np.ndarray, meta: dict[str, Any]) -> None:
        """Append one entry to the numpy fallback store and update the ring matrix in O(1)."""
        self._np_embeddings.append(embedding)
        self._np_metadata.append(meta)
        self._np_cache_rev += 1
        if (
            self._np_ring_buf is not None
            and self._np_ring_encoder == (self._encoder_type, self._embedding_dim)
            and self._np_ring_len == self._np_ring_src_len
            and self._hit_matches_active_encoder(meta)
        ):
            arr = np.asarray(embedding, dtype=np.float32).ravel()
            if arr.shape == (self._np_ring_dim,):
                cap = self._np_ring_buf.shape[0]
                if self._np_ring_len < cap and len(self._np_embeddings) > self._np_ring_src_len:
                    self._np_ring_buf[self._np_ring_len] = arr
                    self._np_ring_metas.append(meta)
                    self._np_ring_len += 1
                    self._np_ring_cursor = self._np_ring_len % cap
                else:
                    slot = self._np_ring_cursor
                    self._np_ring_buf[slot] = arr
                    self._np_ring_metas[slot] = meta
                    self._np_ring_cursor = (slot + 1) % cap
                self._np_ring_tail_id = id(embedding)
                self._np_ring_src_len = len(self._np_embeddings)
                self._np_matrix_cache = self._np_ring_buf[: self._np_ring_len]
                self._np_matrix_metas = self._np_ring_metas
                self._np_cache_sig = None
                return
        # Any encoder/dimension mismatch or partial-filter state triggers lazy resync on query.
        self._np_ring_buf = None
        self._np_cache_sig = None

    @property
    def image_model(self) -> str:
        if self._encoder_type not in ("mobileclip", "clip") or not isinstance(self._encoder, EncoderProtocol):
            return ""
        return f"{self._encoder_type}:{self._model_name}:{self._embedding_dim}"

    # Bound each encoder call so a user-requested crop search can yield to current photos.
    REGION_BATCH = 4

    def _remember_image(self, key: tuple[str, float], feature: np.ndarray) -> np.ndarray | None:
        vector = np.asarray(feature, dtype=np.float32).ravel()
        norm = float(np.linalg.norm(vector))
        if not norm > 0:
            return None
        vector = vector / norm
        self._image_vectors[key] = vector
        if len(self._image_vectors) > self._max_np_entries:
            del self._image_vectors[next(iter(self._image_vectors))]
        return vector

    def image_feature(self, sid: str, ts: float, bgr: np.ndarray) -> np.ndarray | None:
        """Let background indexing and a simultaneous query share one image inference."""
        key = sid, ts
        with self._image_lock:
            vector = self._image_vectors.get(key)
            if vector is None and self._encoder is not None:
                return self._remember_image(key, self._encoder.encode_image(bgr))
            return vector

    def region_features(
        self, samples: dict[tuple[int, str], tuple[float, bytes]],
    ) -> dict[tuple[int, str], np.ndarray]:
        """Encode only uncached boxes, in small batches, preserving their original references."""
        import cv2

        encoder = self._encoder
        if encoder is None:
            return {}
        keys = {(n, site): (f"snap_{n:02d}/{site}", ts) for (n, site), (ts, _) in samples.items()}
        with self._image_lock:
            ready = {ref: self._image_vectors[key] for ref, key in keys.items() if key in self._image_vectors}
        missing = [ref for ref in keys if ref not in ready]
        encode_many = getattr(encoder, "encode_images", None)
        for offset in range(0, len(missing), self.REGION_BATCH):
            refs = missing[offset:offset + self.REGION_BATCH]
            images = [cv2.imdecode(np.frombuffer(samples[r][1], np.uint8), cv2.IMREAD_COLOR) for r in refs]
            with self._image_lock:
                if len(images) > 1 and callable(encode_many):
                    vectors = encode_many(images)
                else:
                    vectors = [encoder.encode_image(image) for image in images]
                for ref, raw in zip(refs, vectors):
                    vector = self._remember_image(keys[ref], raw)
                    if vector is not None:
                        ready[ref] = vector
        return ready

    def rank_images(
        self, text: str, frames: dict[str, tuple[float, np.ndarray]], *, similar_to: str = "",
        store: TemporalStore | None = None, map_id: str = "", epoch: int = 0, as_of: float | None = None,
    ) -> dict[str, float]:
        """Rank retained pixels and map-bound archive vectors in the same encoder space."""
        model = self.image_model
        if not model:
            return {}

        vectors: dict[str, np.ndarray] = {}
        try:
            if store is not None:
                pending = {}
                for number, ts, cached, data in store.image_index(map_id, epoch, model, as_of):
                    sid = f"snap_{number:02d}"
                    if cached:
                        vectors[sid] = data
                    else:
                        feature = self.image_feature(sid, ts, data)
                        if feature is not None:
                            vectors[sid] = pending[number] = feature
                if pending:
                    store.cache_images(model, pending)
            for sid, (ts, bgr) in frames.items():
                if sid not in vectors:
                    feature = self.image_feature(sid, ts, bgr)
                    if feature is not None:
                        vectors[sid] = feature
        except Exception as exc:
            logger.warning("Image recall unavailable for %s: %s", self._encoder_type, exc)
            return {}
        query = vectors.pop(similar_to, None) if similar_to else self._encode_text(text)
        if query is None or not vectors:
            return {}
        scores = self.image_scores(query, np.stack(list(vectors.values())))
        keys = list(vectors)
        return {keys[i]: score for i, score in scores}

    @staticmethod
    def image_scores(query: np.ndarray, matrix: np.ndarray) -> list[tuple[int, float]]:
        """Compare normalized region or full-frame features in the active encoder space."""
        if not is_vision_core_disabled() and _rust_cosine_top_k is not None:
            ranked = _rust_cosine_top_k(matrix, query, len(matrix), -2.0, False)
            return [(i, float(score)) for i, score in ranked]
        return list(enumerate((matrix @ query).tolist()))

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
        cached = self._last_query_embedding
        embedding: np.ndarray | None
        if cached is not None and cached[0] == text:
            embedding = cached[1]
        else:
            embedding = self._encode_text(text)
            if embedding is None:
                return []
            # MobileCLIP and CLIP already cache text encodings in their providers.
            if self._encoder_type == "sentence_transformers":
                self._last_query_embedding = (text, embedding)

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
        """Build or incrementally maintain a contiguous float32 ring matrix for active-encoder vectors."""
        n_emb = len(self._np_embeddings)
        n_meta = len(self._np_metadata)
        if n_emb == 0 or n_meta == 0:
            return np.empty((0, q_dim), dtype=np.float32), []

        enc_key = (self._encoder_type, self._embedding_dim)
        tail_id = id(self._np_embeddings[-1])
        if (
            self._np_ring_buf is not None
            and self._np_ring_dim == q_dim
            and self._np_ring_encoder == enc_key
            and n_emb == n_meta
        ):
            if tail_id == self._np_ring_tail_id and n_emb == self._np_ring_src_len:
                return self._np_ring_buf[: self._np_ring_len], self._np_ring_metas

            # Detect small direct appends to _np_embeddings/_np_metadata (1..8 items) in O(k).
            if self._np_ring_len == self._np_ring_src_len and n_emb >= self._np_ring_src_len:
                max_scan = min(8, n_emb - 1)
                found_delta = 0
                for delta in range(1, max_scan + 1):
                    if id(self._np_embeddings[-1 - delta]) == self._np_ring_tail_id:
                        found_delta = delta
                        break
                if found_delta > 0:
                    cap = self._np_ring_buf.shape[0]
                    ok = True
                    new_pairs: list[tuple[np.ndarray, dict[str, Any]]] = []
                    for offset in range(found_delta, 0, -1):
                        vec = self._np_embeddings[-offset]
                        meta = self._np_metadata[-offset]
                        if not self._hit_matches_active_encoder(meta):
                            ok = False
                            break
                        arr = np.asarray(vec, dtype=np.float32).ravel()
                        if arr.shape != (q_dim,):
                            ok = False
                            break
                        new_pairs.append((arr, meta))
                    if ok:
                        for arr, meta in new_pairs:
                            if self._np_ring_len < cap:
                                self._np_ring_buf[self._np_ring_len] = arr
                                self._np_ring_metas.append(meta)
                                self._np_ring_len += 1
                                self._np_ring_cursor = self._np_ring_len % cap
                            else:
                                slot = self._np_ring_cursor
                                self._np_ring_buf[slot] = arr
                                self._np_ring_metas[slot] = meta
                                self._np_ring_cursor = (slot + 1) % cap
                        self._np_ring_tail_id = tail_id
                        self._np_ring_src_len = n_emb
                        self._np_matrix_cache = self._np_ring_buf[: self._np_ring_len]
                        self._np_matrix_metas = self._np_ring_metas
                        return self._np_matrix_cache, self._np_matrix_metas

        rows: list[np.ndarray] = []
        metas: list[dict[str, Any]] = []
        target_shape = (q_dim,)
        for vec, meta in zip(self._np_embeddings, self._np_metadata):
            if not self._hit_matches_active_encoder(meta):
                continue
            arr = np.asarray(vec, dtype=np.float32).ravel()
            if arr.shape != target_shape:
                continue
            rows.append(arr)
            metas.append(meta)

        cap = max(self._max_np_entries, len(rows), 1)
        buf = np.empty((cap, q_dim), dtype=np.float32)
        if rows:
            buf[: len(rows)] = np.stack(rows)
        self._np_ring_buf = buf
        self._np_ring_metas = metas
        self._np_ring_len = len(rows)
        self._np_ring_cursor = len(rows) % cap
        self._np_ring_dim = q_dim
        self._np_ring_encoder = enc_key
        self._np_ring_tail_id = tail_id
        self._np_ring_src_len = n_emb
        self._np_matrix_cache = buf[: self._np_ring_len]
        self._np_matrix_metas = metas
        return self._np_matrix_cache, metas

    def _numpy_query(self, query_vec: np.ndarray, n: int) -> list[dict]:
        if not self._np_embeddings:
            return []

        q_flat = np.asarray(query_vec, dtype=np.float32).ravel()
        mat, metas = self._get_np_matrix_cache(int(q_flat.shape[0]))
        if mat.shape[0] == 0:
            return []
        if not is_vision_core_disabled() and _rust_cosine_top_k is not None:
            try:
                hits = _rust_cosine_top_k(mat, q_flat, int(n), 0.1, False)
                return [{**metas[idx], "score": float(score)} for idx, score in hits]
            except Exception as exc:
                logger.warning("VectorMemory: rust query failed (%s), falling back to numpy", exc)

        return self._score_np_matrix(mat, metas, q_flat, n)

    @staticmethod
    def _score_np_matrix(
        mat: np.ndarray,
        metas: list[dict[str, Any]],
        query_vec: np.ndarray,
        n: int,
    ) -> list[dict]:
        try:
            sims = mat @ query_vec
        except Exception as exc:
            logger.warning("VectorMemory: numpy query failed: %s", exc)
            return []
        k = min(int(n), int(sims.shape[0]))
        if k <= 0:
            return []
        if k < sims.shape[0]:
            part = np.argpartition(-sims, k - 1)[:k]
            top_idx = part[np.argsort(-sims[part])].tolist()
        else:
            top_idx = np.argsort(-sims).tolist()
        return [
            {**metas[i], "score": float(sims[i])}
            for i in top_idx if sims[i] > 0.1
        ]

    def _py_numpy_query(self, query_vec: np.ndarray, n: int) -> list[dict]:
        q_flat = np.asarray(query_vec, dtype=np.float32).ravel()
        mat, metas = self._get_np_matrix_cache(int(q_flat.shape[0]))
        if mat.shape[0] == 0:
            return []
        return self._score_np_matrix(mat, metas, q_flat, n)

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
