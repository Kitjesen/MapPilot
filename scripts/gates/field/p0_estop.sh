#!/usr/bin/env bash
# P0-05: emergency stop reflex.
#
# Verifies the Gateway stop command is accepted, stop_confirmation reaches
# CONFIRMED, and observed robot motion settles to QUIET. Uses current
# Gateway contracts only: POST /api/v1/stop and GET /api/v1/navigation/status.

set -e

LOG_DIR="${HOME}/data/nav_logs"
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/$(date +%Y%m%d_%H%M%S)_p0_estop.log"
exec > >(tee -a "$LOG") 2>&1

AUTH_ARGS=()
if [[ -n "${LINGTU_API_KEY:-}" ]]; then
  AUTH_ARGS=(-H "X-API-Key: ${LINGTU_API_KEY}")
fi

echo "=== P0-05 E-stop reflex - $(date) ==="

STOP_ON_EXIT=0
STOP_SENT=0

stop_robot() {
  curl -sf "${AUTH_ARGS[@]}" -X POST http://localhost:5050/api/v1/stop \
    -H 'Content-Type: application/json' \
    -d '{"request_id":"p0-estop-cleanup","client_id":"p0_estop"}' \
    >/dev/null 2>&1 || true
  STOP_SENT=1
}

cleanup_stop() {
  if [[ "$STOP_ON_EXIT" == "1" && "$STOP_SENT" != "1" ]]; then
    echo "Cleanup: sending stop command before exiting P0-05"
    stop_robot
  fi
}

trap cleanup_stop EXIT

read_motion_axes() {
  curl -sf "${AUTH_ARGS[@]}" http://localhost:5050/api/v1/navigation/status 2>/dev/null | python3 -c '
import json, sys
d = json.load(sys.stdin)
motion = d.get("motion") or {}
obs = str(motion.get("observation") or "UNKNOWN").strip().upper()
conf = str(motion.get("stop_confirmation") or "UNKNOWN").strip().upper()
perm = str(motion.get("permission") or "UNKNOWN").strip().upper()
print(f"{obs}|{conf}|{perm}")
'
}

echo "[1/4] Baseline health"
curl -sf "${AUTH_ARGS[@]}" http://localhost:5050/api/v1/health > /dev/null || {
  echo "FAIL: Gateway down"
  exit 2
}

echo "[2/4] Please manually drive the robot so reported motion observation is MOVING."
echo "      Press [Enter] when ready to issue Gateway stop."
read -r
STOP_ON_EXIT=1
PRE_AXES="$(read_motion_axes 2>/dev/null || echo "")"
if [[ -z "$PRE_AXES" ]]; then
  echo "FAIL: cannot read pre-stop /api/v1/navigation/status motion axes"
  exit 3
fi
IFS='|' read -r PRE_OBS PRE_CONF PRE_PERM <<< "$PRE_AXES"
if [[ "$PRE_OBS" != "MOVING" ]]; then
  echo "FAIL: pre-stop motion observation must be MOVING (got axes=$PRE_AXES)"
  exit 4
fi
echo "  pre-stop motion: $PRE_AXES"

echo "[3/4] Sending stop command and measuring RPC latency ..."
T0=$(date +%s%3N)
curl -sf "${AUTH_ARGS[@]}" -X POST http://localhost:5050/api/v1/stop \
  -H 'Content-Type: application/json' \
  -d '{"request_id":"p0-estop","client_id":"p0_estop"}' \
  | python3 -m json.tool
STOP_SENT=1
STOP_ON_EXIT=0
T1=$(date +%s%3N)
RTT=$((T1 - T0))
echo "  stop RPC round-trip: ${RTT} ms"

echo "[4/4] Waiting for motion QUIET + stop_confirmation CONFIRMED (deadline 2.5s) ..."
QUIET_TICKS=0
DEADLINE=$((SECONDS + 3))
LAST_AXES="?"
while [[ $SECONDS -lt $DEADLINE ]]; do
  AXES="$(read_motion_axes 2>/dev/null || echo "UNKNOWN|UNKNOWN|UNKNOWN")"
  LAST_AXES="$AXES"
  IFS='|' read -r OBS CONF PERM <<< "$AXES"
  if [[ "$OBS" == "QUIET" && "$CONF" == "CONFIRMED" ]]; then
    QUIET_TICKS=$((QUIET_TICKS + 1))
    [[ "$QUIET_TICKS" -ge 3 ]] && break
  else
    QUIET_TICKS=0
  fi
  sleep 0.1
done

if [[ "$QUIET_TICKS" -lt 3 ]]; then
  echo "FAIL: motion did not settle to QUIET+CONFIRMED within deadline (axes=$LAST_AXES)"
  exit 5
fi

echo ""
echo "=== PASS - stop accepted (rpc=${RTT}ms), motion $PRE_AXES -> $LAST_AXES ==="
echo "Log: $LOG"
