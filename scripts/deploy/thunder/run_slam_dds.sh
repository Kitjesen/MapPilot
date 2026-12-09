#!/usr/bin/env bash
set -euo pipefail

: "${OMP_NUM_THREADS:=1}"
: "${OPENBLAS_NUM_THREADS:=1}"
: "${MKL_NUM_THREADS:=1}"
export OMP_NUM_THREADS OPENBLAS_NUM_THREADS MKL_NUM_THREADS

: "${LINGTU_REPO:=/opt/lingtu/current}"
: "${LINGTU_LIDAR_REQUIRED:=0}"
: "${LINGTU_LIDAR_DISABLED_MARKER:=/run/lingtu/lidar_disabled}"
if [ "${LINGTU_LIDAR_REQUIRED}" != "1" ] && { [ -f "${LINGTU_LIDAR_DISABLED_MARKER}" ] || [ -f /etc/doso/features/lidar.disabled ]; }; then
  echo "LingTu SLAM skipped cleanly: LiDAR not detected or disabled." >&2
  exit 0
fi
SLAM_BIN="${LINGTU_SLAM_BIN:-${LINGTU_REPO}/bin/slamd}"
SLAM_CONFIG="${LINGTU_SLAM_CONFIG:?LINGTU_SLAM_CONFIG is required}"
if [ ! -x "$SLAM_BIN" ]; then
  echo "ERROR: native SLAM DDS runtime is missing or not executable: $SLAM_BIN" >&2
  echo "Build it with: LINGTU_SLAM_BUILD_DDS_RUNTIME=ON bash scripts/build/build_slam_core.sh" >&2
  exit 2
fi

args=(
  "$SLAM_BIN"
  --backend "${LINGTU_SLAM_BACKEND:-ltlio}"
  --mode "${LINGTU_SLAM_MODE:-odometry}"
  --config "${SLAM_CONFIG}"
  --domain-id "${LINGTU_DDS_DOMAIN_ID:-0}"
  --status-json "${LINGTU_SLAM_STATUS_JSON:-/tmp/lingtu_slam_status.json}"
  --cloud-snapshot-dir "${LINGTU_SLAM_CLOUD_SNAPSHOT_DIR:-/dev/shm/lingtu_slam}"
)

if [ -n "${LINGTU_SLAM_MAP:-}" ]; then
  args+=(--map "$LINGTU_SLAM_MAP")
fi

track_seed_file="${LINGTU_SLAM_TRACK_SEED_FILE:-}"
if [ -z "$track_seed_file" ] && [ -n "${LINGTU_SLAM_MAP:-}" ]; then
  track_seed_file="$(dirname "$LINGTU_SLAM_MAP")/track_seed.json"
fi
if [ -n "$track_seed_file" ]; then
  args+=(--track-against-map-seed-file "$track_seed_file")
fi

if [ -n "${LINGTU_SLAM_TRACK_INITIAL_YAW:-}" ]; then
  args+=(
    --track-against-map-initial-pose
    "${LINGTU_SLAM_TRACK_INITIAL_X:-0}"
    "${LINGTU_SLAM_TRACK_INITIAL_Y:-0}"
    "${LINGTU_SLAM_TRACK_INITIAL_Z:-0}"
    "$LINGTU_SLAM_TRACK_INITIAL_YAW"
  )
fi

exec "${args[@]}"
