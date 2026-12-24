#!/usr/bin/env bash
# P0-06: autonomous exploration start -> observe -> stop.
#
# Pre-condition: LingTu is in a safe open test area and an operator is ready to
# stop the robot manually if needed. Omit --map for live mapping; pass --map MAP
# for saved-map localization.

set -e

DURATION=30
if [[ "${1:-}" =~ ^[0-9]+$ ]]; then
  DURATION="$1"
  shift
fi

EXPLORE_MAP=""
case "$#" in
  0) ;;
  2)
    if [[ "$1" != "--map" || -z "$2" ]]; then
      echo "Usage: $0 [DURATION_SECONDS] [--map MAP]" >&2
      exit 2
    fi
    EXPLORE_MAP="$2"
    ;;
  *)
    echo "Usage: $0 [DURATION_SECONDS] [--map MAP]" >&2
    exit 2
    ;;
esac

REPO_ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"

LOG_DIR="${HOME}/data/nav_logs"
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/$(date +%Y%m%d_%H%M%S)_p0_explore.log"
exec > >(tee -a "$LOG") 2>&1

echo "=== P0-06 Explore - $(date) - duration=${DURATION}s ==="
API_KEY="${LINGTU_API_KEY:?set LINGTU_API_KEY}"
AUTH_ARGS=(-H "Authorization: Bearer $API_KEY")

json_field() {
  local field="$1"
  python3 -c "import json,sys; d=json.load(sys.stdin); print(d.get('$field'))"
}

stop_explore() {
  bash "$REPO_ROOT/scripts/lingtu" mode teleop_avoid >/dev/null 2>&1 || true
}

echo "[1/6] Baseline health"
curl -sf "${AUTH_ARGS[@]}" http://localhost:5050/api/v1/health >/dev/null || {
  echo "FAIL: Gateway down"
  exit 2
}

echo "[2/6] Activating explore mode"
if [[ -n "$EXPLORE_MAP" ]]; then
  bash "$REPO_ROOT/scripts/lingtu" mode explore --map "$EXPLORE_MAP"
else
  bash "$REPO_ROOT/scripts/lingtu" mode explore
fi
trap stop_explore EXIT

echo "[3/6] Exploration readiness"
STATUS_JSON="$(curl -fsS "${AUTH_ARGS[@]}" \
  http://127.0.0.1:5050/api/v1/explore/status)"
echo "$STATUS_JSON" | python3 -m json.tool
AVAILABLE="$(echo "$STATUS_JSON" | json_field available)"
READY="$(echo "$STATUS_JSON" | json_field ready)"
BACKEND="$(echo "$STATUS_JSON" | json_field backend)"
if [[ "$AVAILABLE" != "True" || "$READY" != "True" ]]; then
  echo "FAIL: exploration is not ready (backend=$BACKEND available=$AVAILABLE ready=$READY)"
  exit 3
fi

echo ""
echo "[4/6] Starting exploration through the Gateway"
curl -fsS -X POST http://127.0.0.1:5050/api/v1/explore/start \
  "${AUTH_ARGS[@]}" \
  -H "Content-Type: application/json" \
  --data-binary '{}'

echo "[5/6] Observing exploration status for ${DURATION}s"
DEADLINE=$((SECONDS + DURATION))
SAW_EXPLORING=0
while [[ $SECONDS -lt $DEADLINE ]]; do
  STATUS_JSON="$(curl -fsS "${AUTH_ARGS[@]}" \
    http://127.0.0.1:5050/api/v1/explore/status)"
SUMMARY="$(echo "$STATUS_JSON" | python3 -c '
import json, sys
d = json.load(sys.stdin)
planner = d.get("planner") if isinstance(d.get("planner"), dict) else {}
print(
    "backend={} state={} exploring={} ready={} frontier_clusters={} reason={}".format(
        d.get("backend"),
        d.get("state"),
        d.get("exploring"),
        d.get("ready"),
        planner.get("frontier_clusters", 0),
        d.get("reason", ""),
    )
)
')"
  echo "  $SUMMARY"
  EXPLORING="$(echo "$STATUS_JSON" | json_field exploring)"
  if [[ "$EXPLORING" == "True" ]]; then
    SAW_EXPLORING=1
  fi
  sleep 2
done

if [[ "$SAW_EXPLORING" != "1" ]]; then
  echo "FAIL: exploration never reported exploring=true"
  exit 4
fi

echo "[6/6] Stopping exploration"
bash "$REPO_ROOT/scripts/lingtu" mode teleop_avoid
trap - EXIT

echo ""
echo "=== PASS - exploration started, reported active, and ProductControl confirmed stop ==="
echo "Log: $LOG"
