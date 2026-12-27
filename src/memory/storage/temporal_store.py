"""TemporalStore — flat SQLite backend for per-entity temporal observations.

Flat schema optimised for label + time + spatial queries. Both TemporalMemoryModule (writer)
and GatewayModule (reader) instantiate this class pointing at the same
file — SQLite's WAL mode keeps concurrent access safe.

Schema:
    entity_observations(id, label, confidence,
                        pos_x, pos_y, robot_x, robot_y,
                        ts, session_id)
"""

from __future__ import annotations

import json
import sqlite3
import threading
import time
import uuid
from collections.abc import Iterator
from pathlib import Path
from typing import Any

from runtime.msgs.numpy_compat import np

_DDL = """
CREATE TABLE IF NOT EXISTS entity_observations (
    id          INTEGER PRIMARY KEY AUTOINCREMENT,
    label       TEXT    NOT NULL,
    confidence  REAL    NOT NULL DEFAULT 1.0,
    pos_x       REAL,
    pos_y       REAL,
    robot_x     REAL,
    robot_y     REAL,
    ts          REAL    NOT NULL,
    session_id  TEXT    NOT NULL DEFAULT '',
    embedding   BLOB                          -- CLIP feature vector (float32 numpy array)
);
CREATE INDEX IF NOT EXISTS idx_eo_ts    ON entity_observations(ts);
CREATE INDEX IF NOT EXISTS idx_eo_label ON entity_observations(label);
CREATE TABLE IF NOT EXISTS search_attempts (
    attempt_id TEXT PRIMARY KEY,
    map_id TEXT NOT NULL,
    epoch INTEGER NOT NULL,
    started REAL NOT NULL,
    label TEXT NOT NULL,
    run_id TEXT NOT NULL,
    record TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_search_context ON search_attempts(map_id, epoch, started);
CREATE TABLE IF NOT EXISTS visual_frames (
    id          INTEGER PRIMARY KEY,
    map_id      TEXT NOT NULL,
    epoch       INTEGER NOT NULL,
    captured    REAL NOT NULL,
    metadata    TEXT NOT NULL,
    jpeg        BLOB NOT NULL,
    image_model TEXT,
    image_vector BLOB
);
CREATE INDEX IF NOT EXISTS idx_visual_time ON visual_frames(map_id, epoch, captured);
CREATE TABLE IF NOT EXISTS visual_crops (
    frame_id INTEGER NOT NULL REFERENCES visual_frames(id) ON DELETE CASCADE,
    site TEXT NOT NULL,
    jpeg BLOB NOT NULL,
    width INTEGER NOT NULL,
    height INTEGER NOT NULL,
    PRIMARY KEY(frame_id, site)
) WITHOUT ROWID;
CREATE TABLE IF NOT EXISTS visual_region_vectors (
    frame_id INTEGER NOT NULL REFERENCES visual_frames(id) ON DELETE CASCADE,
    site TEXT NOT NULL,
    model TEXT NOT NULL,
    vector BLOB NOT NULL,
    PRIMARY KEY(frame_id, site)
) WITHOUT ROWID;
CREATE TABLE IF NOT EXISTS visual_frame_sites (
    map_id   TEXT    NOT NULL,
    epoch    INTEGER NOT NULL,
    site     TEXT    NOT NULL,
    frame_id INTEGER NOT NULL REFERENCES visual_frames(id) ON DELETE CASCADE,
    captured REAL    NOT NULL,
    PRIMARY KEY(map_id, epoch, site, frame_id)
) WITHOUT ROWID;
CREATE INDEX IF NOT EXISTS idx_vfs_frame ON visual_frame_sites(frame_id);
CREATE TABLE IF NOT EXISTS visual_frame_labels (
    map_id   TEXT    NOT NULL,
    epoch    INTEGER NOT NULL,
    label    TEXT    NOT NULL,
    frame_id INTEGER NOT NULL REFERENCES visual_frames(id) ON DELETE CASCADE,
    captured REAL    NOT NULL,
    PRIMARY KEY(map_id, epoch, label, frame_id)
) WITHOUT ROWID;
CREATE INDEX IF NOT EXISTS idx_vfl_frame ON visual_frame_labels(frame_id);
CREATE TABLE IF NOT EXISTS semantic_places (
    map_id          TEXT    NOT NULL,
    epoch           INTEGER NOT NULL,
    place_id        TEXT    NOT NULL,
    parent_place_id TEXT    NOT NULL DEFAULT '',
    level           INTEGER NOT NULL DEFAULT 1,
    room_label      TEXT    NOT NULL DEFAULT 'unknown',
    name            TEXT    NOT NULL DEFAULT '',
    center_x        REAL    NOT NULL,
    center_y        REAL    NOT NULL,
    center_z        REAL    NOT NULL DEFAULT 0.0,
    radius_m        REAL    NOT NULL DEFAULT 2.5,
    summary_text    TEXT    NOT NULL DEFAULT '',
    labels_json     TEXT    NOT NULL DEFAULT '[]',
    neighbors_json  TEXT    NOT NULL DEFAULT '[]',
    source          TEXT    NOT NULL DEFAULT 'camera',
    visits          INTEGER NOT NULL DEFAULT 1,
    updated_ts      REAL    NOT NULL,
    snapshot_id     TEXT    NOT NULL DEFAULT '',
    PRIMARY KEY(map_id, epoch, place_id)
) WITHOUT ROWID;
CREATE INDEX IF NOT EXISTS idx_sp_room ON semantic_places(map_id, epoch, room_label);
CREATE TABLE IF NOT EXISTS spatial_relations (
    map_id            TEXT    NOT NULL,
    epoch             INTEGER NOT NULL,
    edge_key          TEXT    NOT NULL,
    first_ts          REAL    NOT NULL,
    subject_site      TEXT    NOT NULL,
    subject_label     TEXT    NOT NULL,
    predicate         TEXT    NOT NULL,
    object_site       TEXT    NOT NULL,
    object_label      TEXT    NOT NULL,
    last_ts           REAL    NOT NULL,
    distance_m        REAL    NOT NULL DEFAULT 0.0,
    viewpoint_yaw     REAL,
    status            TEXT    NOT NULL DEFAULT 'active',
    ended_ts          REAL,
    ended_by_snapshot TEXT    NOT NULL DEFAULT '',
    end_reason        TEXT    NOT NULL DEFAULT '',
    support_snapshots TEXT    NOT NULL DEFAULT '[]',
    support_ts_json   TEXT    NOT NULL DEFAULT '[]',
    PRIMARY KEY(map_id, epoch, edge_key, first_ts)
) WITHOUT ROWID;
CREATE INDEX IF NOT EXISTS idx_sr_site ON spatial_relations(map_id, epoch, subject_site, object_site);
CREATE INDEX IF NOT EXISTS idx_sr_time ON spatial_relations(map_id, epoch, first_ts);
CREATE TABLE IF NOT EXISTS site_prototypes (
    map_id       TEXT    NOT NULL,
    epoch        INTEGER NOT NULL,
    site         TEXT    NOT NULL,
    az_bin       INTEGER NOT NULL,
    label        TEXT    NOT NULL DEFAULT '',
    colour       TEXT    NOT NULL DEFAULT '',
    observer_az  REAL    NOT NULL DEFAULT 0.0,
    extent_json  TEXT    NOT NULL DEFAULT 'null',
    lab_hist     BLOB,
    patches      BLOB,
    patch_rows   INTEGER NOT NULL DEFAULT 0,
    patch_cols   INTEGER NOT NULL DEFAULT 0,
    snapshot_id  TEXT    NOT NULL DEFAULT '',
    updated_ts   REAL    NOT NULL DEFAULT 0.0,
    PRIMARY KEY(map_id, epoch, site, az_bin)
) WITHOUT ROWID;
CREATE INDEX IF NOT EXISTS idx_sp_site ON site_prototypes(map_id, epoch, site);

CREATE TABLE IF NOT EXISTS zone_observations (
    map_id       TEXT    NOT NULL,
    epoch        INTEGER NOT NULL,
    zone_id      TEXT    NOT NULL,
    concept      TEXT    NOT NULL,
    room_label   TEXT    NOT NULL DEFAULT 'unknown',
    obs_weight   REAL    NOT NULL DEFAULT 0.0,
    pos_weight   REAL    NOT NULL DEFAULT 0.0,
    clear_weight REAL    NOT NULL DEFAULT 0.0,
    last_obs_ts  REAL    NOT NULL DEFAULT 0.0,
    last_pos_ts  REAL    NOT NULL DEFAULT 0.0,
    PRIMARY KEY(map_id, epoch, zone_id, concept)
) WITHOUT ROWID;
CREATE INDEX IF NOT EXISTS idx_zo_zone ON zone_observations(map_id, epoch, zone_id);

CREATE TABLE IF NOT EXISTS episodic_events (
    map_id              TEXT    NOT NULL,
    epoch               INTEGER NOT NULL,
    event_id            TEXT    NOT NULL,
    place_id            TEXT    NOT NULL DEFAULT '',
    room_label          TEXT    NOT NULL DEFAULT 'unknown',
    kind                TEXT    NOT NULL DEFAULT 'scene_shift',
    surprise_score      REAL    NOT NULL DEFAULT 0.0,
    summary             TEXT    NOT NULL DEFAULT '',
    x                   REAL    NOT NULL DEFAULT 0.0,
    y                   REAL    NOT NULL DEFAULT 0.0,
    z                   REAL    NOT NULL DEFAULT 0.0,
    ts                  REAL    NOT NULL DEFAULT 0.0,
    snapshot_id         TEXT    NOT NULL DEFAULT '',
    labels_added_json   TEXT    NOT NULL DEFAULT '[]',
    labels_removed_json TEXT    NOT NULL DEFAULT '[]',
    PRIMARY KEY(map_id, epoch, event_id)
) WITHOUT ROWID;
CREATE INDEX IF NOT EXISTS idx_ee_time ON episodic_events(map_id, epoch, ts DESC);

CREATE TABLE IF NOT EXISTS affordance_nodes (
    map_id               TEXT    NOT NULL,
    epoch                INTEGER NOT NULL,
    node_id              TEXT    NOT NULL,
    label                TEXT    NOT NULL DEFAULT '',
    kind                 TEXT    NOT NULL DEFAULT 'movable_clutter',
    x                    REAL    NOT NULL DEFAULT 0.0,
    y                    REAL    NOT NULL DEFAULT 0.0,
    radius_m             REAL    NOT NULL DEFAULT 0.55,
    state                TEXT    NOT NULL DEFAULT 'uncertain',
    confidence           REAL    NOT NULL DEFAULT 0.6,
    interaction_cost_m   REAL    NOT NULL DEFAULT 4.5,
    attempts             INTEGER NOT NULL DEFAULT 0,
    consecutive_failures INTEGER NOT NULL DEFAULT 0,
    p_success            REAL    NOT NULL DEFAULT 0.65,
    portal_verified      INTEGER NOT NULL DEFAULT 0,
    evidence_source      TEXT    NOT NULL DEFAULT 'visual',
    updated_ts           REAL    NOT NULL DEFAULT 0.0,
    extra_json           TEXT    NOT NULL DEFAULT '{}',
    PRIMARY KEY(map_id, epoch, node_id)
) WITHOUT ROWID;
"""

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn

_rust_cosine_top_k = load_vision_fn("cosine_top_k", None)

DEFAULT_DB_PATH = "~/.lingtu/temporal_memory.db"

# One UUID per process lifetime — groups all observations from this run.
_SESSION_ID: str = str(uuid.uuid4())


def encode_jpeg(image: np.ndarray) -> bytes:
    import cv2

    ok, jpeg = cv2.imencode(".jpg", image)
    if not ok:
        raise ValueError("Could not encode the camera view")
    return jpeg.tobytes()


def thumbnail_crop(
    bgr: np.ndarray, frame_size: tuple[int, int], box: tuple[int, int, int, int],
) -> np.ndarray:
    """Recover a direct detection from a stored thumbnail in original capture coordinates."""
    sx, sy = bgr.shape[1] / frame_size[0], bgr.shape[0] / frame_size[1]
    x, y, right, bottom = box
    return bgr[round(y * sy):round(bottom * sy), round(x * sx):round(right * sx)]


def _extract_frame_index_rows(
    frame_id: int,
    map_id: str,
    epoch: int,
    captured: float,
    meta: dict[str, Any],
) -> tuple[list[tuple[str, int, str, int, float]], list[tuple[str, int, str, int, float]]]:
    sites = {
        str(item.get("site") or "")
        for group in (meta.get("regions") or (), meta.get("reviews") or ())
        for item in group
        if isinstance(item, dict) and "site" in item
    }
    labels = {
        *(str(lbl) for lbl in (meta.get("labels") or ())),
        *(
            str(item.get("label") or "")
            for item in (meta.get("reviews") or ())
            if isinstance(item, dict) and item.get("label") is not None
        ),
    }
    return (
        [(map_id, epoch, site, frame_id, captured) for site in sites],
        [(map_id, epoch, label, frame_id, captured) for label in labels],
    )


def _frame_match(terms: tuple[str, ...], *, by_site: bool) -> str:
    """Indexed B-tree lookup on retained frame sites/labels (including negative reviews)."""
    slots = ",".join("?" for _ in terms)
    table = "visual_frame_sites" if by_site else "visual_frame_labels"
    col = "site" if by_site else "label"
    return (
        f" AND EXISTS (SELECT 1 FROM {table} idx"
        f" WHERE idx.map_id=visual_frames.map_id AND idx.epoch=visual_frames.epoch"
        f" AND idx.frame_id=visual_frames.id AND idx.{col} IN ({slots}))"
    )


class TemporalStore:
    """Flat SQLite store for per-entity observations.

    Thread-safe: SQLite WAL + check_same_thread=False.

    Usage::

        store = TemporalStore()                          # default path
        store = TemporalStore("/data/temporal.db")       # explicit path
        store = TemporalStore(":memory:")                # in-memory (tests)

        store.insert("person", 0.92, pos_x=3.1, pos_y=1.8,
                     robot_x=2.0, robot_y=1.5)

        rows = store.query(label="person", since_ts=time.time()-3600,
                           near_x=3.0, near_y=2.0, radius=2.0)
    """

    def __init__(self, db_path: str = "") -> None:
        raw = db_path or DEFAULT_DB_PATH
        self._path = raw if raw == ":memory:" else str(Path(raw).expanduser())
        self._conn: sqlite3.Connection | None = None
        self._lock = threading.RLock()

    # ------------------------------------------------------------------
    # Connection management
    # ------------------------------------------------------------------

    def _get_conn(self) -> sqlite3.Connection:
        with self._lock:
            if self._conn is None:
                if self._path != ":memory:":
                    Path(self._path).parent.mkdir(parents=True, exist_ok=True)
                conn = sqlite3.connect(self._path, check_same_thread=False)
                conn.execute("PRAGMA journal_mode=WAL")
                conn.execute("PRAGMA synchronous=NORMAL")
                conn.execute("PRAGMA temp_store=MEMORY")
                conn.execute("PRAGMA cache_size=-16384")
                conn.execute("PRAGMA busy_timeout=5000")
                conn.execute("PRAGMA foreign_keys=ON")
                conn.executescript(_DDL)
                ver = int(conn.execute("PRAGMA user_version").fetchone()[0])
                if ver < 2:
                    rows = conn.execute(
                        "SELECT id, map_id, epoch, captured, metadata FROM visual_frames"
                    ).fetchall()
                    site_rows: list[tuple[str, int, str, int, float]] = []
                    label_rows: list[tuple[str, int, str, int, float]] = []
                    for fid, mid, ep, cap, raw_meta in rows:
                        try:
                            meta = json.loads(raw_meta)
                        except Exception:
                            continue
                        s_r, l_r = _extract_frame_index_rows(fid, mid, ep, cap, meta)
                        site_rows.extend(s_r)
                        label_rows.extend(l_r)
                    if site_rows:
                        conn.executemany(
                            "INSERT OR IGNORE INTO visual_frame_sites VALUES (?,?,?,?,?)",
                            site_rows,
                        )
                    if label_rows:
                        conn.executemany(
                            "INSERT OR IGNORE INTO visual_frame_labels VALUES (?,?,?,?,?)",
                            label_rows,
                        )
                    conn.execute("PRAGMA user_version = 2")
                if ver < 3:
                    cols = {row[1] for row in conn.execute("PRAGMA table_info(semantic_places)").fetchall()}
                    if "center_z" not in cols:
                        conn.execute("ALTER TABLE semantic_places ADD COLUMN center_z REAL NOT NULL DEFAULT 0.0")
                    conn.execute("PRAGMA user_version = 3")
                if ver < 4:
                    conn.executescript(
                        """
                        CREATE TABLE IF NOT EXISTS zone_observations (
                            map_id       TEXT    NOT NULL,
                            epoch        INTEGER NOT NULL,
                            zone_id      TEXT    NOT NULL,
                            concept      TEXT    NOT NULL,
                            room_label   TEXT    NOT NULL DEFAULT 'unknown',
                            obs_weight   REAL    NOT NULL DEFAULT 0.0,
                            pos_weight   REAL    NOT NULL DEFAULT 0.0,
                            clear_weight REAL    NOT NULL DEFAULT 0.0,
                            last_obs_ts  REAL    NOT NULL DEFAULT 0.0,
                            last_pos_ts  REAL    NOT NULL DEFAULT 0.0,
                            PRIMARY KEY(map_id, epoch, zone_id, concept)
                        ) WITHOUT ROWID;
                        CREATE INDEX IF NOT EXISTS idx_zo_zone ON zone_observations(map_id, epoch, zone_id);
                        CREATE TABLE IF NOT EXISTS episodic_events (
                            map_id              TEXT    NOT NULL,
                            epoch               INTEGER NOT NULL,
                            event_id            TEXT    NOT NULL,
                            place_id            TEXT    NOT NULL DEFAULT '',
                            room_label          TEXT    NOT NULL DEFAULT 'unknown',
                            kind                TEXT    NOT NULL DEFAULT 'scene_shift',
                            surprise_score      REAL    NOT NULL DEFAULT 0.0,
                            summary             TEXT    NOT NULL DEFAULT '',
                            x                   REAL    NOT NULL DEFAULT 0.0,
                            y                   REAL    NOT NULL DEFAULT 0.0,
                            z                   REAL    NOT NULL DEFAULT 0.0,
                            ts                  REAL    NOT NULL DEFAULT 0.0,
                            snapshot_id         TEXT    NOT NULL DEFAULT '',
                            labels_added_json   TEXT    NOT NULL DEFAULT '[]',
                            labels_removed_json TEXT    NOT NULL DEFAULT '[]',
                            PRIMARY KEY(map_id, epoch, event_id)
                        ) WITHOUT ROWID;
                        CREATE INDEX IF NOT EXISTS idx_ee_time ON episodic_events(map_id, epoch, ts DESC);
                        """
                    )
                    conn.execute("PRAGMA user_version = 4")
                if ver < 5:
                    conn.execute(
                        """
                        CREATE TABLE IF NOT EXISTS affordance_nodes (
                            map_id               TEXT    NOT NULL,
                            epoch                INTEGER NOT NULL,
                            node_id              TEXT    NOT NULL,
                            label                TEXT    NOT NULL DEFAULT '',
                            kind                 TEXT    NOT NULL DEFAULT 'movable_clutter',
                            x                    REAL    NOT NULL DEFAULT 0.0,
                            y                    REAL    NOT NULL DEFAULT 0.0,
                            radius_m             REAL    NOT NULL DEFAULT 0.55,
                            state                TEXT    NOT NULL DEFAULT 'uncertain',
                            confidence           REAL    NOT NULL DEFAULT 0.6,
                            interaction_cost_m   REAL    NOT NULL DEFAULT 4.5,
                            attempts             INTEGER NOT NULL DEFAULT 0,
                            consecutive_failures INTEGER NOT NULL DEFAULT 0,
                            p_success            REAL    NOT NULL DEFAULT 0.65,
                            portal_verified      INTEGER NOT NULL DEFAULT 0,
                            evidence_source      TEXT    NOT NULL DEFAULT 'visual',
                            updated_ts           REAL    NOT NULL DEFAULT 0.0,
                            PRIMARY KEY(map_id, epoch, node_id)
                        ) WITHOUT ROWID
                        """
                    )
                    conn.execute("PRAGMA user_version = 5")
                if ver < 6:
                    cols = {row[1] for row in conn.execute("PRAGMA table_info(affordance_nodes)").fetchall()}
                    if "extra_json" not in cols:
                        conn.execute("ALTER TABLE affordance_nodes ADD COLUMN extra_json TEXT NOT NULL DEFAULT '{}'")
                    conn.execute("PRAGMA user_version = 6")
                conn.commit()
                self._conn = conn
            return self._conn

    def close(self) -> None:
        with self._lock:
            if self._conn is not None:
                try:
                    self._conn.close()
                except Exception:
                    pass
                self._conn = None

    def __del__(self) -> None:
        self.close()

    # ------------------------------------------------------------------
    # Write
    # ------------------------------------------------------------------


    def save_attempt(self, attempt: dict[str, Any], capacity: int) -> None:
        with self._lock, self._get_conn() as conn:
            conn.execute(
                """INSERT INTO search_attempts VALUES (?, ?, ?, ?, ?, ?, ?)
                   ON CONFLICT(attempt_id) DO UPDATE SET record=excluded.record""",
                (attempt["attempt_id"], attempt["map_id"], attempt["map_content_epoch"], attempt["started"],
                 attempt["label"], attempt["run_id"], json.dumps(attempt, ensure_ascii=False)),
            )
            conn.execute(
                """DELETE FROM search_attempts WHERE rowid <= (
                       SELECT rowid FROM search_attempts ORDER BY rowid DESC LIMIT 1 OFFSET ?
                   )""", (capacity,),
            )

    def load_attempts(
        self, map_id: str, epoch: int, *, label: str, run_id: str, limit: int,
    ) -> list[dict[str, Any]]:
        sql = "SELECT record FROM search_attempts WHERE map_id=? AND epoch=?"
        params: list[Any] = [map_id, epoch]
        if label:
            sql += " AND label=?"
            params.append(label)
        if run_id:
            sql += " AND run_id=?"
            params.append(run_id)
        with self._lock:
            rows = self._get_conn().execute(sql + " ORDER BY started DESC, rowid DESC LIMIT ?", (*params, limit))
            return [json.loads(row[0]) for row in rows]

    def save_view(
        self, *, number: int, map_id: str, epoch: int, meta: dict[str, Any],
        thumbnail: np.ndarray, capacity: int, crops: dict[str, np.ndarray] | None = None,
    ) -> None:
        """Commit the photo and its object details together. Deleting a photo also removes its crops."""
        view = dict(number=number, map_id=map_id, epoch=epoch, meta=meta, thumbnail=thumbnail, crops=crops)
        self.save_views([view], capacity)

    def save_views(self, views: list[dict[str, Any]], capacity: int) -> None:
        """Encode outside the database lock. Retention runs once per contiguous group of frames."""
        frames = [
            (v["number"], v["map_id"], v["epoch"], v["meta"]["ts"],
             json.dumps(v["meta"], ensure_ascii=False), encode_jpeg(v["thumbnail"]))
            for v in views
        ]
        details = [
            (v["number"], site, encode_jpeg(image), image.shape[1], image.shape[0])
            for v in views for site, image in (v["crops"] or {}).items()
        ]
        frame_ids = [(v["number"],) for v in views]
        site_rows: list[tuple[str, int, str, int, float]] = []
        label_rows: list[tuple[str, int, str, int, float]] = []
        for v in views:
            s_r, l_r = _extract_frame_index_rows(
                v["number"], v["map_id"], v["epoch"], v["meta"]["ts"], v["meta"],
            )
            site_rows.extend(s_r)
            label_rows.extend(l_r)
        with self._lock, self._get_conn() as conn:
            conn.executemany(
                """INSERT INTO visual_frames (id, map_id, epoch, captured, metadata, jpeg)
                   VALUES (?, ?, ?, ?, ?, ?)
                   ON CONFLICT(id) DO UPDATE SET metadata=excluded.metadata""",
                frames,
            )
            conn.executemany("DELETE FROM visual_frame_sites WHERE frame_id=?", frame_ids)
            conn.executemany("DELETE FROM visual_frame_labels WHERE frame_id=?", frame_ids)
            if site_rows:
                conn.executemany("INSERT OR IGNORE INTO visual_frame_sites VALUES (?,?,?,?,?)", site_rows)
            if label_rows:
                conn.executemany("INSERT OR IGNORE INTO visual_frame_labels VALUES (?,?,?,?,?)", label_rows)
            if details:
                conn.executemany(
                    "INSERT OR REPLACE INTO visual_crops(frame_id,site,jpeg,width,height) VALUES (?,?,?,?,?)",
                    details,
                )
            conn.execute(
                """DELETE FROM visual_frames WHERE id <= (
                       SELECT id FROM visual_frames ORDER BY id DESC LIMIT 1 OFFSET ?
                   )""",
                (capacity,),
            )

    def load_crop(self, map_id: str, epoch: int, number: int, site: str) -> tuple[bytes, int, int] | None:
        """Read only the requested JPEG. Timeline scans never load object pixels."""
        with self._lock:
            row = self._get_conn().execute(
                """SELECT c.jpeg,c.width,c.height FROM visual_crops c
                   JOIN visual_frames f ON c.frame_id=f.id
                   WHERE f.map_id=? AND f.epoch=? AND f.id=? AND c.site=?""",
                (map_id, epoch, number, site),
            ).fetchone()
        return (row[0], row[1], row[2]) if row else None

    def region_jpeg(self, map_id: str, epoch: int, number: int, site: str) -> bytes | None:
        """Read one requested region for background encoding, including older archives."""
        crop = self.load_crop(map_id, epoch, number, site)
        if crop:
            return crop[0]
        for meta, bgr in self.load_views(map_id, epoch, limit=1, numbers=(number,)):
            for obj in meta["regions"]:
                if obj["site"] == site:
                    patch = thumbnail_crop(bgr, meta["frame_size"], obj["box"])
                    return encode_jpeg(patch) if patch.size else None
        return None

    def region_index(
        self, map_id: str, epoch: int, model: str, since: float | None, as_of: float | None,
    ) -> Iterator[tuple[int, str, float, int, np.ndarray | None]]:
        """List direct detections and cached features, without reading any JPEGs or depth patches."""
        with self._lock:
            rows = self._get_conn().execute(
                """SELECT f.id, json_extract(r.value, '$.site'), f.captured,
                          json_extract(f.metadata, '$.sequence'), v.vector
                   FROM visual_frames f, json_each(f.metadata, '$.regions') r
                   LEFT JOIN visual_region_vectors v
                     ON v.frame_id=f.id AND v.site=json_extract(r.value, '$.site') AND v.model=?
                   WHERE f.map_id=? AND f.epoch=? AND f.captured BETWEEN ? AND ?
                     AND json_extract(r.value, '$.box') IS NOT NULL
                     AND json_extract(f.metadata, '$.frame_size') IS NOT NULL""",
                (model, map_id, epoch, since if since is not None else -float("inf"),
                 as_of if as_of is not None else float("inf")),
            ).fetchall()
        for number, site, ts, seq, vector in rows:
            yield number, site, ts, seq, np.frombuffer(vector, np.float32) if vector else None

    def cache_regions(self, model: str, vectors: dict[tuple[int, str], np.ndarray]) -> None:
        """Cache only features requested by a region search, including thumbnail-only archives."""
        with self._lock, self._get_conn() as conn:
            conn.executemany(
                """INSERT OR REPLACE INTO visual_region_vectors(frame_id,site,model,vector)
                   SELECT id,?,?,? FROM visual_frames WHERE id=?""",
                ((site, model, vector.tobytes(), number) for (number, site), vector in vectors.items()),
            )

    def view_number(self) -> int:
        with self._lock:
            row = self._get_conn().execute("SELECT coalesce(max(id), 0) FROM visual_frames").fetchone()
            return int(row[0])

    def image_index(
        self, map_id: str, epoch: int, model: str, as_of: float | None = None, *, missing_only: bool = False,
    ) -> Iterator[tuple[int, float, bool, np.ndarray]]:
        """Read cached vectors or one unindexed thumbnail at a time, outside the writer lock."""
        import cv2

        sql = """SELECT id, captured, image_model = ? AS cached,
                        CASE WHEN image_model = ? THEN image_vector ELSE jpeg END
                 FROM visual_frames WHERE map_id=? AND epoch=? AND captured <= ?"""
        args: list[Any] = [model, model, map_id, epoch, as_of if as_of is not None else float("inf")]
        if missing_only:
            sql += " AND image_model IS NOT ?"
            args.append(model)
        with self._lock:
            rows = self._get_conn().execute(sql + " ORDER BY captured DESC, id DESC", args)
        while True:
            with self._lock:
                batch = rows.fetchmany(16)
            if not batch:
                return
            for number, ts, cached, data in batch:
                if cached:
                    yield number, ts, True, np.frombuffer(data, np.float32)
                else:
                    yield number, ts, False, cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)

    def cache_images(self, model: str, vectors: dict[int, np.ndarray]) -> None:
        """Attach derived features to the source photos so retention also bounds the index."""
        with self._lock, self._get_conn() as conn:
            conn.executemany(
                "UPDATE visual_frames SET image_model=?, image_vector=? WHERE id=?",
                ((model, vector.tobytes(), number) for number, vector in vectors.items()),
            )

    def site_history(
        self, map_id: str, epoch: int, *, since: float | None = None, as_of: float | None = None,
        sites: tuple[str, ...] = (),
    ) -> Iterator[dict[str, Any]]:
        """Recover observations and contradictions independently of the thumbnail cache."""
        sql = "SELECT metadata FROM visual_frames WHERE map_id=? AND epoch=? AND captured BETWEEN ? AND ?"
        params: list[Any] = [map_id, epoch, since if since is not None else -float("inf"),
                             as_of if as_of is not None else float("inf")]
        if sites:
            sql += _frame_match(sites, by_site=True)
            params.extend(sites)
        else:
            sql += " AND EXISTS (SELECT 1 FROM visual_frame_sites idx WHERE idx.frame_id=visual_frames.id)"
        with self._lock:
            rows = self._get_conn().execute(sql + " ORDER BY captured DESC, id DESC", params)
        while True:
            with self._lock:
                batch = rows.fetchmany(16)
            if not batch:
                return
            for row in batch:
                yield json.loads(row[0])

    def load_views(
        self, map_id: str, epoch: int, *, limit: int, as_of: float | None = None,
        snapshot_id: str = "", labels: tuple[str, ...] = (), sites: tuple[str, ...] = (),
        numbers: tuple[int, ...] = (),
    ) -> list[tuple[dict[str, Any], np.ndarray]]:
        """Select by evidence before the frame budget, including negative reviews."""
        import cv2

        sql = """SELECT metadata, jpeg FROM visual_frames
                 WHERE map_id=? AND epoch=? AND captured <= ?"""
        params: list[Any] = [map_id, epoch, as_of if as_of is not None else float("inf")]
        if snapshot_id:
            # The numeric part of snap_01 is the primary key. Keep the exact spelling check.
            sql += " AND id=substr(?,6) AND json_extract(metadata, '$.snapshot_id')=?"
            params.extend((snapshot_id, snapshot_id))
        if numbers:
            sql += " AND id IN (" + ",".join("?" for _ in numbers) + ")"
            params.extend(numbers)
        if sites or labels:
            terms = sites or labels
            sql += _frame_match(terms, by_site=bool(sites))
            params.extend(terms)
        sql += " ORDER BY captured DESC, id DESC LIMIT ?"
        params.append(limit)
        with self._lock:
            rows = self._get_conn().execute(sql, params).fetchall()
        return [
            (json.loads(metadata), cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR))
            for metadata, jpeg in reversed(rows)
        ]

    def save_places(self, map_id: str, epoch: int, places: list[dict[str, Any]]) -> None:
        """Persist or update hierarchical place forest nodes scoped to one map/epoch."""
        if not places or not map_id or int(epoch) <= 0:
            return
        rows = [
            (
                map_id,
                int(epoch),
                str(p["place_id"]),
                str(p.get("parent_place_id") or ""),
                int(p.get("level", 1)),
                str(p.get("room_label") or "unknown"),
                str(p.get("name") or ""),
                float(p["center_x"]),
                float(p["center_y"]),
                float(p.get("center_z", 0.0)),
                float(p.get("radius_m", 2.5)),
                str(p.get("summary_text") or ""),
                json.dumps(list(p.get("labels", ())), ensure_ascii=False),
                json.dumps(list(p.get("neighbors", ())), ensure_ascii=False),
                str(p.get("source") or "camera"),
                max(1, int(p.get("visits", 1))),
                float(p.get("updated_ts", 0.0)),
                str(p.get("snapshot_id") or ""),
            )
            for p in places
        ]
        with self._lock, self._get_conn() as conn:
            conn.executemany(
                """INSERT INTO semantic_places (
                       map_id, epoch, place_id, parent_place_id, level, room_label,
                       name, center_x, center_y, center_z, radius_m, summary_text,
                       labels_json, neighbors_json, source, visits, updated_ts, snapshot_id
                   ) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)
                   ON CONFLICT(map_id, epoch, place_id) DO UPDATE SET
                       parent_place_id=excluded.parent_place_id,
                       level=excluded.level,
                       room_label=excluded.room_label,
                       name=excluded.name,
                       center_x=excluded.center_x,
                       center_y=excluded.center_y,
                       center_z=excluded.center_z,
                       radius_m=excluded.radius_m,
                       summary_text=excluded.summary_text,
                       labels_json=excluded.labels_json,
                       neighbors_json=excluded.neighbors_json,
                       source=excluded.source,
                       visits=excluded.visits,
                       updated_ts=excluded.updated_ts,
                       snapshot_id=excluded.snapshot_id""",
                rows,
            )

    def load_places(
        self, map_id: str, epoch: int, *, room_label: str = "", limit: int = 256,
    ) -> list[dict[str, Any]]:
        """Load persisted semantic place nodes for one map/epoch."""
        sql = (
            "SELECT place_id, parent_place_id, level, room_label, name, center_x, center_y, center_z, "
            "radius_m, summary_text, labels_json, neighbors_json, source, visits, updated_ts, snapshot_id "
            "FROM semantic_places WHERE map_id=? AND epoch=?"
        )
        params: list[Any] = [map_id, int(epoch)]
        if room_label:
            sql += " AND room_label=?"
            params.append(room_label.strip().lower())
        sql += " ORDER BY updated_ts DESC LIMIT ?"
        params.append(max(1, int(limit)))
        with self._lock:
            rows = self._get_conn().execute(sql, params).fetchall()
        out: list[dict[str, Any]] = []
        for row in rows:
            out.append({
                "place_id": row[0],
                "parent_place_id": row[1],
                "level": row[2],
                "room_label": row[3],
                "name": row[4],
                "center_x": row[5],
                "center_y": row[6],
                "center_z": row[7],
                "radius_m": row[8],
                "summary_text": row[9],
                "labels": json.loads(row[10]),
                "neighbors": json.loads(row[11]),
                "source": row[12],
                "visits": row[13],
                "updated_ts": row[14],
                "snapshot_id": row[15],
            })
        return out

    def save_relations(self, map_id: str, epoch: int, relations: list[dict[str, Any]]) -> None:
        """Persist or update temporal spatial relation intervals scoped to one map/epoch."""
        if not relations or not map_id or int(epoch) <= 0:
            return
        rows = [
            (
                map_id,
                int(epoch),
                str(r["edge_key"]),
                float(r["first_ts"]),
                str(r["subject_site"]),
                str(r["subject_label"]),
                str(r["predicate"]),
                str(r["object_site"]),
                str(r["object_label"]),
                float(r["last_ts"]),
                float(r.get("distance_m", 0.0)),
                (None if r.get("viewpoint_yaw") is None else float(r["viewpoint_yaw"])),
                str(r.get("status") or "active"),
                (None if r.get("ended_ts") is None else float(r["ended_ts"])),
                str(r.get("ended_by_snapshot") or ""),
                str(r.get("end_reason") or ""),
                json.dumps(list(r.get("support_snapshots", ())), ensure_ascii=False),
                json.dumps([float(t) for t in r.get("support_ts", ())], ensure_ascii=False),
            )
            for r in relations
        ]
        with self._lock, self._get_conn() as conn:
            conn.executemany(
                """INSERT INTO spatial_relations (
                       map_id, epoch, edge_key, first_ts, subject_site, subject_label,
                       predicate, object_site, object_label, last_ts, distance_m, viewpoint_yaw,
                       status, ended_ts, ended_by_snapshot, end_reason, support_snapshots, support_ts_json
                   ) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)
                   ON CONFLICT(map_id, epoch, edge_key, first_ts) DO UPDATE SET
                       last_ts=excluded.last_ts,
                       distance_m=excluded.distance_m,
                       viewpoint_yaw=excluded.viewpoint_yaw,
                       status=excluded.status,
                       ended_ts=excluded.ended_ts,
                       ended_by_snapshot=excluded.ended_by_snapshot,
                       end_reason=excluded.end_reason,
                       support_snapshots=excluded.support_snapshots,
                       support_ts_json=excluded.support_ts_json""",
                rows,
            )

    def load_relations(
        self,
        map_id: str,
        epoch: int,
        *,
        site: str = "",
        as_of: float | None = None,
        active_only: bool = False,
    ) -> list[dict[str, Any]]:
        """Load persisted temporal spatial relations for one map/epoch."""
        sql = (
            "SELECT edge_key, first_ts, subject_site, subject_label, predicate, object_site, "
            "object_label, last_ts, distance_m, viewpoint_yaw, status, ended_ts, "
            "ended_by_snapshot, end_reason, support_snapshots, support_ts_json "
            "FROM spatial_relations WHERE map_id=? AND epoch=?"
        )
        params: list[Any] = [map_id, int(epoch)]
        if site:
            sql += " AND (subject_site=? OR object_site=?)"
            params.extend((site, site))
        if as_of is not None:
            cutoff = float(as_of)
            sql += " AND first_ts<=?"
            params.append(cutoff)
            if active_only:
                sql += " AND (ended_ts IS NULL OR ended_ts>?)"
                params.append(cutoff)
        elif active_only:
            sql += " AND status='active'"
        sql += " ORDER BY first_ts ASC"
        with self._lock:
            rows = self._get_conn().execute(sql, params).fetchall()
        return [
            {
                "edge_key": row[0],
                "first_ts": row[1],
                "subject_site": row[2],
                "subject_label": row[3],
                "predicate": row[4],
                "object_site": row[5],
                "object_label": row[6],
                "last_ts": row[7],
                "distance_m": row[8],
                "viewpoint_yaw": row[9],
                "status": row[10],
                "ended_ts": row[11],
                "ended_by_snapshot": row[12],
                "end_reason": row[13],
                "support_snapshots": json.loads(row[14]),
                "support_ts": json.loads(row[15]),
            }
            for row in rows
        ]

    def save_prototypes(self, map_id: str, epoch: int, prototypes: list[dict[str, Any]]) -> None:
        """Persist azimuth-bucketed multi-view object appearance prototypes per map/epoch."""
        if not prototypes or not map_id or int(epoch) <= 0:
            return
        rows = [
            (
                map_id,
                int(epoch),
                str(p["site"]),
                int(p["az_bin"]),
                str(p.get("label") or ""),
                str(p.get("colour") or ""),
                float(p.get("observer_az", 0.0)),
                json.dumps(list(p["extent_m"])) if p.get("extent_m") is not None else "null",
                p.get("lab_hist"),
                p.get("patches"),
                int(p.get("patch_rows", 0)),
                int(p.get("patch_cols", 0)),
                str(p.get("snapshot_id") or ""),
                float(p.get("updated_ts", 0.0)),
            )
            for p in prototypes
            if p.get("site")
        ]
        if not rows:
            return
        with self._lock, self._get_conn() as conn:
            conn.executemany(
                """INSERT INTO site_prototypes (
                       map_id, epoch, site, az_bin, label, colour, observer_az, extent_json,
                       lab_hist, patches, patch_rows, patch_cols, snapshot_id, updated_ts
                   ) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?)
                   ON CONFLICT(map_id, epoch, site, az_bin) DO UPDATE SET
                       label=excluded.label,
                       colour=excluded.colour,
                       observer_az=excluded.observer_az,
                       extent_json=excluded.extent_json,
                       lab_hist=excluded.lab_hist,
                       patches=excluded.patches,
                       patch_rows=excluded.patch_rows,
                       patch_cols=excluded.patch_cols,
                       snapshot_id=excluded.snapshot_id,
                       updated_ts=excluded.updated_ts""",
                rows,
            )

    def load_prototypes(
        self,
        map_id: str,
        epoch: int,
        *,
        site: str = "",
    ) -> list[dict[str, Any]]:
        """Load persisted azimuth-bucketed multi-view prototypes for one map/epoch."""
        sql = (
            "SELECT site, az_bin, label, colour, observer_az, extent_json, lab_hist, "
            "patches, patch_rows, patch_cols, snapshot_id, updated_ts "
            "FROM site_prototypes WHERE map_id=? AND epoch=?"
        )
        params: list[Any] = [map_id, int(epoch)]
        if site:
            sql += " AND site=?"
            params.append(site)
        sql += " ORDER BY site ASC, az_bin ASC"
        with self._lock:
            rows = self._get_conn().execute(sql, params).fetchall()
        out: list[dict[str, Any]] = []
        for row in rows:
            ext = json.loads(row[5]) if row[5] else None
            out.append({
                "site": row[0],
                "az_bin": int(row[1]),
                "label": row[2],
                "colour": row[3],
                "observer_az": float(row[4]),
                "extent_m": tuple(float(v) for v in ext) if isinstance(ext, list) and len(ext) == 3 else None,
                "lab_hist": row[6],
                "patches": row[7],
                "patch_rows": int(row[8]),
                "patch_cols": int(row[9]),
                "snapshot_id": row[10],
                "updated_ts": float(row[11]),
            })
        return out

    def save_zone_observations(
        self,
        map_id: str,
        epoch: int,
        rows: list[dict[str, Any]],
    ) -> None:
        """Persist ECROM zone-concept observation stats for one map/epoch."""
        if not map_id or epoch <= 0 or not rows:
            return
        params = [
            (
                map_id,
                int(epoch),
                str(r["zone_id"]),
                str(r["concept"]),
                str(r.get("room_label") or "unknown"),
                float(r.get("obs_weight", 0.0)),
                float(r.get("pos_weight", 0.0)),
                float(r.get("clear_weight", 0.0)),
                float(r.get("last_obs_ts", 0.0)),
                float(r.get("last_pos_ts", 0.0)),
            )
            for r in rows
            if r.get("zone_id") and r.get("concept")
        ]
        if not params:
            return
        with self._lock:
            conn = self._get_conn()
            with conn:
                conn.executemany(
                    """
                    INSERT INTO zone_observations(
                        map_id, epoch, zone_id, concept, room_label,
                        obs_weight, pos_weight, clear_weight, last_obs_ts, last_pos_ts
                    ) VALUES(?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                    ON CONFLICT(map_id, epoch, zone_id, concept) DO UPDATE SET
                        room_label=excluded.room_label,
                        obs_weight=excluded.obs_weight,
                        pos_weight=excluded.pos_weight,
                        clear_weight=excluded.clear_weight,
                        last_obs_ts=excluded.last_obs_ts,
                        last_pos_ts=excluded.last_pos_ts
                    """,
                    params,
                )

    def load_zone_observations(
        self,
        map_id: str,
        epoch: int,
        *,
        zone_id: str = "",
    ) -> list[dict[str, Any]]:
        """Load persisted ECROM zone-concept observation rows for one map/epoch."""
        sql = (
            "SELECT zone_id, concept, room_label, obs_weight, pos_weight, clear_weight, "
            "last_obs_ts, last_pos_ts FROM zone_observations WHERE map_id=? AND epoch=?"
        )
        params: list[Any] = [map_id, int(epoch)]
        if zone_id:
            sql += " AND zone_id=?"
            params.append(zone_id)
        sql += " ORDER BY zone_id ASC, concept ASC"
        with self._lock:
            rows = self._get_conn().execute(sql, params).fetchall()
        return [
            {
                "zone_id": r[0],
                "concept": r[1],
                "room_label": r[2],
                "obs_weight": float(r[3]),
                "pos_weight": float(r[4]),
                "clear_weight": float(r[5]),
                "last_obs_ts": float(r[6]),
                "last_pos_ts": float(r[7]),
            }
            for r in rows
        ]

    def save_affordance_node(
        self,
        map_id: str,
        epoch: int,
        node: dict[str, Any],
    ) -> None:
        """Persist one interaction-graph affordance node scoped by (map_id, epoch)."""
        if not map_id or epoch <= 0:
            return
        nid = str(node.get("node_id") or "")
        if not nid:
            return
        pos = node.get("position_xy") or (node.get("x", 0.0), node.get("y", 0.0))
        extra_val = node.get("extra_json")
        if extra_val is None:
            extra_val = json.dumps(node.get("extra") or {}, ensure_ascii=False)
        with self._lock, self._get_conn() as conn:
            conn.execute(
                """
                INSERT INTO affordance_nodes (
                    map_id, epoch, node_id, label, kind, x, y, radius_m, state,
                    confidence, interaction_cost_m, attempts, consecutive_failures,
                    p_success, portal_verified, evidence_source, updated_ts, extra_json
                ) VALUES(?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(map_id, epoch, node_id) DO UPDATE SET
                    label=excluded.label,
                    kind=excluded.kind,
                    x=excluded.x,
                    y=excluded.y,
                    radius_m=excluded.radius_m,
                    state=excluded.state,
                    confidence=excluded.confidence,
                    interaction_cost_m=excluded.interaction_cost_m,
                    attempts=excluded.attempts,
                    consecutive_failures=excluded.consecutive_failures,
                    p_success=excluded.p_success,
                    portal_verified=excluded.portal_verified,
                    evidence_source=excluded.evidence_source,
                    updated_ts=excluded.updated_ts,
                    extra_json=excluded.extra_json
                """,
                (
                    map_id,
                    int(epoch),
                    nid,
                    str(node.get("label") or ""),
                    str(node.get("kind") or "movable_clutter"),
                    float(pos[0]),
                    float(pos[1]),
                    float(node.get("radius_m", 0.55)),
                    str(node.get("state") or "uncertain"),
                    float(node.get("confidence", 0.6)),
                    float(node.get("interaction_cost_m", 4.5)),
                    int(node.get("attempts", 0)),
                    int(node.get("consecutive_failures", 0)),
                    float(node.get("p_success", 0.65)),
                    1 if node.get("portal_verified") else 0,
                    str(node.get("evidence_source") or "visual"),
                    float(node.get("updated_ts", 0.0)),
                    str(extra_val),
                ),
            )

    def load_affordance_nodes(
        self,
        map_id: str,
        epoch: int,
    ) -> list[dict[str, Any]]:
        """Load persisted affordance nodes for one map/epoch without refreshing timestamps."""
        if not map_id or epoch <= 0:
            return []
        with self._lock:
            rows = self._get_conn().execute(
                "SELECT node_id, label, kind, x, y, radius_m, state, confidence, "
                "interaction_cost_m, attempts, consecutive_failures, p_success, "
                "portal_verified, evidence_source, updated_ts, extra_json "
                "FROM affordance_nodes WHERE map_id=? AND epoch=?",
                (map_id, int(epoch)),
            ).fetchall()
        return [
            {
                "node_id": r[0],
                "label": r[1],
                "kind": r[2],
                "position_xy": [float(r[3]), float(r[4])],
                "radius_m": float(r[5]),
                "state": r[6],
                "confidence": float(r[7]),
                "interaction_cost_m": float(r[8]),
                "attempts": int(r[9]),
                "consecutive_failures": int(r[10]),
                "p_success": float(r[11]),
                "portal_verified": bool(r[12]),
                "evidence_source": str(r[13]),
                "updated_ts": float(r[14]),
                "extra": json.loads(r[15] or "{}"),
            }
            for r in rows
        ]

    def save_episodic_events(
        self,
        map_id: str,
        epoch: int,
        events: list[dict[str, Any]],
    ) -> None:
        """Persist surprise-gated episodic events for one map/epoch."""
        if not map_id or epoch <= 0 or not events:
            return
        params: list[tuple[Any, ...]] = []
        for ev in events:
            eid = str(ev.get("event_id") or "")
            if not eid:
                continue
            added = ev.get("labels_added_json")
            if added is None:
                added = json.dumps(list(ev.get("labels_added") or ()), ensure_ascii=False)
            removed = ev.get("labels_removed_json")
            if removed is None:
                removed = json.dumps(list(ev.get("labels_removed") or ()), ensure_ascii=False)
            params.append((
                map_id,
                int(epoch),
                eid,
                str(ev.get("place_id") or ""),
                str(ev.get("room_label") or "unknown"),
                str(ev.get("kind") or "scene_shift"),
                float(ev.get("surprise_score", 0.0)),
                str(ev.get("summary") or ""),
                float(ev.get("x", 0.0)),
                float(ev.get("y", 0.0)),
                float(ev.get("z", 0.0)),
                float(ev.get("ts", 0.0)),
                str(ev.get("snapshot_id") or ""),
                str(added),
                str(removed),
            ))
        if not params:
            return
        with self._lock:
            conn = self._get_conn()
            with conn:
                conn.executemany(
                    """
                    INSERT INTO episodic_events(
                        map_id, epoch, event_id, place_id, room_label, kind,
                        surprise_score, summary, x, y, z, ts, snapshot_id,
                        labels_added_json, labels_removed_json
                    ) VALUES(?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                    ON CONFLICT(map_id, epoch, event_id) DO UPDATE SET
                        place_id=excluded.place_id,
                        room_label=excluded.room_label,
                        kind=excluded.kind,
                        surprise_score=excluded.surprise_score,
                        summary=excluded.summary,
                        x=excluded.x,
                        y=excluded.y,
                        z=excluded.z,
                        ts=excluded.ts,
                        snapshot_id=excluded.snapshot_id,
                        labels_added_json=excluded.labels_added_json,
                        labels_removed_json=excluded.labels_removed_json
                    """,
                    params,
                )

    def load_episodic_events(
        self,
        map_id: str,
        epoch: int,
        *,
        place_id: str = "",
        since: float | None = None,
        limit: int = 256,
    ) -> list[dict[str, Any]]:
        """Load persisted surprise-gated episodic events for one map/epoch."""
        sql = (
            "SELECT event_id, place_id, room_label, kind, surprise_score, summary, "
            "x, y, z, ts, snapshot_id, labels_added_json, labels_removed_json "
            "FROM episodic_events WHERE map_id=? AND epoch=?"
        )
        params: list[Any] = [map_id, int(epoch)]
        if place_id:
            sql += " AND place_id=?"
            params.append(place_id)
        if since is not None:
            sql += " AND ts>=?"
            params.append(float(since))
        sql += " ORDER BY ts DESC LIMIT ?"
        params.append(max(1, int(limit)))
        with self._lock:
            rows = self._get_conn().execute(sql, params).fetchall()
        return [
            {
                "event_id": r[0],
                "place_id": r[1],
                "room_label": r[2],
                "kind": r[3],
                "surprise_score": float(r[4]),
                "summary": r[5],
                "x": float(r[6]),
                "y": float(r[7]),
                "z": float(r[8]),
                "ts": float(r[9]),
                "snapshot_id": r[10],
                "labels_added": json.loads(r[11] or "[]"),
                "labels_removed": json.loads(r[12] or "[]"),
            }
            for r in reversed(rows)
        ]

    def insert(
        self,
        label: str,
        confidence: float = 1.0,
        *,
        pos_x: float = 0.0,
        pos_y: float = 0.0,
        robot_x: float = 0.0,
        robot_y: float = 0.0,
        ts: float | None = None,
        session_id: str = "",
        embedding: np.ndarray | None = None,
    ) -> None:
        """Insert one entity observation.

        Args:
            embedding: Optional CLIP feature vector (float32 ndarray). When
                       stored, enables semantic similarity queries via
                       ``query_semantic()``.
        """
        ts = ts if ts is not None else time.time()
        sid = session_id or _SESSION_ID
        emb_blob: bytes | None = None
        if embedding is not None:
            try:
                emb_blob = np.asarray(embedding, dtype=np.float32).tobytes()
            except Exception:
                pass
        with self._lock:
            conn = self._get_conn()
            conn.execute(
                """INSERT INTO entity_observations
                   (label, confidence, pos_x, pos_y, robot_x, robot_y, ts, session_id, embedding)
                   VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                (label, float(confidence), float(pos_x), float(pos_y),
                 float(robot_x), float(robot_y), float(ts), sid, emb_blob),
            )
            conn.commit()

    # ------------------------------------------------------------------
    # Query
    # ------------------------------------------------------------------

    def query(
        self,
        label: str | None = None,
        since_ts: float | None = None,
        near_x: float | None = None,
        near_y: float | None = None,
        radius: float | None = None,
        limit: int = 100,
    ) -> list[dict[str, Any]]:
        """Filter observations by label, time and radius before taking the most recent rows."""
        conditions: list[str] = []
        params: list[Any] = []

        if label:
            conditions.append("label = ?")
            params.append(label)
        if since_ts is not None:
            conditions.append("ts >= ?")
            params.append(float(since_ts))
        if near_x is not None and near_y is not None and radius is not None:
            conditions.append("(pos_x - ?) * (pos_x - ?) + (pos_y - ?) * (pos_y - ?) <= ?")
            params.extend((near_x, near_x, near_y, near_y, radius * radius))

        where = (" WHERE " + " AND ".join(conditions)) if conditions else ""
        sql = (
            f"SELECT label, confidence, pos_x, pos_y, robot_x, robot_y, ts"
            f" FROM entity_observations{where}"
            f" ORDER BY ts DESC LIMIT ?"
        )
        params.append(limit)

        with self._lock:
            rows = self._get_conn().execute(sql, params).fetchall()
        results: list[dict[str, Any]] = []
        for row in rows:
            lbl, conf, px, py, rx, ry, ts_val = row
            results.append({
                "label": lbl,
                "confidence": conf,
                "pos_x": px,
                "pos_y": py,
                "robot_x": rx,
                "robot_y": ry,
                "ts": ts_val,
            })
        return results

    def query_semantic(
        self,
        query_embedding: np.ndarray,
        top_k: int = 10,
        since_ts: float | None = None,
        label: str | None = None,
    ) -> list[dict[str, Any]]:
        """Find observations whose CLIP embedding is closest to query_embedding.

        Uses cosine similarity (in-Python dot product after L2 normalisation).
        Only rows with a stored embedding are considered.

        Args:
            query_embedding: 1-D float32 numpy array (CLIP feature vector).
            top_k:           Number of results to return.
            since_ts:        Optional unix timestamp lower bound.
            label:           Optional label filter.

        Returns:
            List of dicts (same schema as ``query()``), ordered by similarity
            descending.  Each dict has an additional ``similarity`` key (0-1).
        """
        if np is None:
            return []

        conditions = ["embedding IS NOT NULL"]
        params: list[Any] = []
        if label:
            conditions.append("label = ?")
            params.append(label)
        if since_ts is not None:
            conditions.append("ts >= ?")
            params.append(float(since_ts))

        where = " WHERE " + " AND ".join(conditions)
        sql = (
            f"SELECT label, confidence, pos_x, pos_y, robot_x, robot_y, ts, embedding"
            f" FROM entity_observations{where}"
            f" ORDER BY ts DESC LIMIT ?"
        )
        params.append(top_k * 20)  # fetch more candidates than needed

        with self._lock:
            rows = self._get_conn().execute(sql, params).fetchall()
        if not rows:
            return []

        q = np.asarray(query_embedding, dtype=np.float32).ravel()
        emb_dim = int(q.shape[0])
        q_nrm = float(np.linalg.norm(q))
        if emb_dim == 0 or q_nrm <= 1e-8:
            return []
        expected_bytes = emb_dim * 4

        valid_meta: list[tuple[str, float, float, float, float, float, float]] = []
        blobs: list[bytes] = []
        for lbl, conf, px, py, rx, ry, ts_val, emb_blob in rows:
            if not emb_blob or len(emb_blob) != expected_bytes:
                continue
            valid_meta.append((lbl, conf, px, py, rx, ry, ts_val))
            blobs.append(emb_blob if isinstance(emb_blob, (bytes, bytearray)) else bytes(emb_blob))
        if not valid_meta:
            return []

        mat = np.frombuffer(b"".join(blobs), dtype=np.float32).reshape(len(valid_meta), emb_dim)
        if not is_vision_core_disabled() and _rust_cosine_top_k is not None:
            hits = _rust_cosine_top_k(mat, q, k=top_k, min_score=-2.0, normalize=True)
        else:
            norms = np.linalg.norm(mat, axis=1) + 1e-8
            sims = (mat @ (q / (q_nrm + 1e-8))) / norms
            k = min(int(top_k), sims.shape[0])
            if k <= 0:
                return []
            if k < sims.shape[0]:
                part = np.argpartition(-sims, k - 1)[:k]
                order = part[np.argsort(-sims[part], kind="mergesort")]
            else:
                order = np.argsort(-sims, kind="mergesort")
            hits = [(int(idx), float(sims[idx])) for idx in order]

        return [
            {
                "label": valid_meta[idx][0],
                "confidence": valid_meta[idx][1],
                "pos_x": valid_meta[idx][2],
                "pos_y": valid_meta[idx][3],
                "robot_x": valid_meta[idx][4],
                "robot_y": valid_meta[idx][5],
                "ts": valid_meta[idx][6],
                "similarity": float(score),
            }
            for idx, score in hits
        ]

    def count(self, label: str | None = None) -> int:
        """Return total observation count (optionally filtered by label)."""
        with self._lock:
            if label:
                row = self._get_conn().execute(
                    "SELECT COUNT(*) FROM entity_observations WHERE label = ?", (label,)
                ).fetchone()
            else:
                row = self._get_conn().execute(
                    "SELECT COUNT(*) FROM entity_observations"
                ).fetchone()
        return int(row[0]) if row else 0

    def purge_older_than(self, max_age_days: float = 7.0) -> int:
        """Delete observations older than max_age_days. Returns deleted count."""
        cutoff = time.time() - max_age_days * 86400.0
        with self._lock:
            conn = self._get_conn()
            cur = conn.execute(
                "DELETE FROM entity_observations WHERE ts < ?", (cutoff,)
            )
            conn.execute("DELETE FROM visual_frames WHERE captured < ?", (cutoff,))
            conn.commit()
            return cur.rowcount
