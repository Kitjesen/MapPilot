"""Map lifecycle and viewer routes for GatewayModule."""

from __future__ import annotations

from gateway.maps.minimap import render_minimap_cached
from runtime.endpoints.map_paths import map_import_root, nav_map_root, resolve_exchange_path

from .artifacts import (
    _CHUNK_MANIFEST_HEADER,
    _CHUNK_MANIFEST_MAGIC,
    _CHUNK_MANIFEST_TILE,
    _CHUNK_POINT,
    _SCENE_ASSET_FILES,
    _artifact_response,
    _build_map_scene_structure,
    _describe_map_scene_assets,
    _open_preview_pcd,
    _read_scene_manifest,
    _read_spatial_map_chunks,
    _regular_file_stat,
    _resolve_map_dir,
    _stream_map_scene_file,
)
from .handlers import _register_save_operation_routes, register_map_routes
from .operations import (
    MAP_OPERATION_ID_PATTERN,
    _EXTERNAL_OPERATION_MESSAGES,
    _EXTERNAL_OPERATION_RESPONSE_FIELDS,
    _EXTERNAL_OPERATION_STATUS_FIELDS,
    _INTERNAL_PATH_PATTERN,
    _PUBLIC_MAP_STATES,
    _PUBLIC_OPERATION_REASON_CODES,
    _RESERVED_PUBLIC_MAP_NAMES,
    _customer_map_lifecycle_response,
    _external_map_processing,
    _external_operation_json_response,
    _external_operation_lifecycle_response,
    _external_operation_message,
    _external_operation_reason_code,
    _external_operation_scalar,
    _external_operation_service_response,
    _map_lifecycle_response,
    _map_mutation_status_code,
    _mapd_http_request,
    _sanitize_external_operation_payload,
    _sanitize_external_operation_status,
    _source_edit_error,
    get_operation,
    list_maps,
    map_lifecycle_payload,
    preview_map_edits_request,
    public_map_name_error,
    save_edited_map_as_request,
    save_map,
    set_no_go_request,
)
from .prewarm import (
    _PREWARM_DEDUP_FALLBACK,
    _PREWARM_DEDUP_LOCK,
    _PREWARM_DEDUP_MAX,
    _claim_prewarm_slot,
    _extract_save_map_prewarm_target,
    _maybe_trigger_save_map_prewarm,
    _notify_map_save_voice,
    _positive_int,
)
