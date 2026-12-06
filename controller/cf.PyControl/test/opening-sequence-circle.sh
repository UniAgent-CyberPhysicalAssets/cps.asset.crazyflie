

#!/usr/bin/env bash
# Activate, take off, move +Y by 15 cm, fly one default circle, return, land.
# Reads the current position from the cf.PyControl WebSocket because
# /navigate/<x>/<y>/<z> requires absolute coordinates.
#
# Usage:
#   ./opening-sequence-circle.sh [base-url] [websocket-host] [websocket-port] [y-offset-m] [mode]
#
# Modes:
#   right  Counterclockwise circle (default)
#   left   Clockwise circle
#
# Examples:
#   ./opening-sequence-circle.sh http://127.0.0.1:5000 127.0.0.1 8765 0.15 right
#   ./opening-sequence-circle.sh http://127.0.0.1:5001 127.0.0.1 8766 0.15 left
#
# The service must be started with --wsendpoint --wsport 8765.

set -Eeuo pipefail

BASE_URL="${1:-http://127.0.0.1:5000}"
WS_HOST="${2:-127.0.0.1}"
WS_PORT="${3:-8765}"
Y_OFFSET="${4:-0.15}"
MODE="${5:-right}"
BASE_URL="${BASE_URL%/}"

# From the operator's perspective, the right drone circles counterclockwise,
# while the left drone circles clockwise. Only the spiral direction changes.
MODE="$(printf '%s' "$MODE" | tr '[:upper:]' '[:lower:]')"
case "$MODE" in
  right)
    CLOCKWISE=false
    SPIRAL_DIRECTION="counterclockwise"
    ;;
  left)
    CLOCKWISE=true
    SPIRAL_DIRECTION="clockwise"
    ;;
  *)
    echo "Error: mode must be 'right' or 'left' (received: ${MODE})." >&2
    echo "Usage: $0 [base-url] [websocket-host] [websocket-port] [y-offset-m] [right|left]" >&2
    exit 2
    ;;
esac

if ! command -v curl >/dev/null 2>&1; then
  echo "Error: curl is required." >&2
  exit 127
fi
if ! command -v python3 >/dev/null 2>&1; then
  echo "Error: python3 is required." >&2
  exit 127
fi

if ! awk -v offset="$Y_OFFSET" 'BEGIN { exit !(offset > 0) }'; then
  echo "Error: y-offset must be a positive number of metres." >&2
  exit 2
fi

read_position() {
  python3 - "$WS_HOST" "$WS_PORT" <<'PY'
import asyncio
import ast
import json
import math
import sys

import websockets

host, port = sys.argv[1], int(sys.argv[2])
uri = f"ws://{host}:{port}"

async def main():
    try:
        async with websockets.connect(uri, open_timeout=4, close_timeout=1) as ws:
            # Ignore other WebSocket messages until a valid position arrives.
            # Use wait_for rather than asyncio.timeout for Python 3.10 support.
            deadline = asyncio.get_running_loop().time() + 8.0
            while True:
                remaining = deadline - asyncio.get_running_loop().time()
                if remaining <= 0:
                    raise TimeoutError("No valid position message received within 8 seconds")
                raw = await asyncio.wait_for(ws.recv(), timeout=remaining)
                try:
                    msg = json.loads(raw)
                except (json.JSONDecodeError, TypeError):
                    continue
                if msg.get("message") != "crazyflie_position":
                    continue
                value = msg.get("value")
                try:
                    coords = ast.literal_eval(value) if isinstance(value, str) else value
                    if not isinstance(coords, (list, tuple)) or len(coords) != 3:
                        continue
                    coords = [float(v) for v in coords]
                    if not all(math.isfinite(v) for v in coords):
                        continue
                except (ValueError, TypeError, SyntaxError):
                    continue
                print(",".join(f"{v:.6f}" for v in coords))
                return
    except Exception as exc:
        print(f"Cannot read Crazyflie position from {uri}: {exc}", file=sys.stderr)
        raise SystemExit(1)

asyncio.run(main())
PY
}

post_empty() {
  local endpoint="$1"
  curl --fail --silent --show-error \
    --connect-timeout 3 \
    -X POST "${BASE_URL}${endpoint}" \
    -H 'Content-Type: application/json' \
    -d '{}'
}

post_spiral() {
  curl --fail --silent --show-error \
    --connect-timeout 3 \
    -X POST "${BASE_URL}/start_spiral" \
    -H 'Content-Type: application/json' \
    -d "{\"angle\":6.283185307179586,\"r0\":0.25,\"rF\":0.25,\"duration_s\":8.0,\"clockwise\":${CLOCKWISE}}"
}

get_current_state() {
  local status_json
  status_json="$(curl --fail --silent --show-error --connect-timeout 3 \
    "${BASE_URL}/status")" || return 1

  python3 -c '
import json, sys
payload = json.load(sys.stdin)
state = payload.get("state")
if not isinstance(state, str) or not state.strip():
    raise SystemExit("The /status response does not contain a valid state")
print(state.strip().lower())
' <<< "$status_json"
}

# Preflight the WebSocket before flight, so a missing WS endpoint is caught
# before takeoff rather than leaving the drone airborne without coordinates.
echo "Checking position stream at ws://${WS_HOST}:${WS_PORT} ..."
if ! initial_position="$(read_position)"; then
  echo "Error: position stream unavailable. Start cf.PyControl with --wsendpoint --wsport ${WS_PORT}. No flight command was sent." >&2
  exit 1
fi
echo "Initial ground/reference position: ${initial_position}"

# activate_idle is a state-machine transition from ACTIVE to IDLE; it is not
# idempotent. After a successful previous sequence the drone is already IDLE,
# so skip the transition on subsequent runs.
echo "Checking cf.PyControl state..."
if ! current_state="$(get_current_state)"; then
  echo "Error: could not read state from ${BASE_URL}/status. No flight command was sent." >&2
  exit 1
fi
echo "Current state: ${current_state}"

case "${current_state}" in
  active)
    echo "1/6 Activating drone..."
    post_empty "/activate_idle"
    echo
    ;;
  idle)
    echo "1/6 Drone is already IDLE; skipping activate_idle."
    ;;
  *)
    echo "Error: expected state 'active' or 'idle', found '${current_state}'." >&2
    echo "The script will not issue takeoff from this state. Check the drone and cf.PyControl status first." >&2
    exit 1
    ;;
esac

echo "2/6 Taking off with configured defaults..."
post_empty "/begin_takeoff"
echo

echo "Reading actual hover position from WebSocket..."
if ! hover_position="$(read_position)"; then
  echo "ERROR: Could not read position after takeoff. The drone may be airborne; check it immediately and land safely using your normal procedure." >&2
  exit 1
fi
IFS=',' read -r X0 Y0 Z0 <<< "$hover_position"
echo "Reference hover position: x=${X0}, y=${Y0}, z=${Z0}"

Y_PLUS="$(awk -v y="$Y0" -v d="$Y_OFFSET" 'BEGIN { printf "%.6f", y + d }')"
echo "3/6 Moving to y=${Y_PLUS} (+${Y_OFFSET} m), keeping x and z unchanged..."
curl --fail --silent --show-error --connect-timeout 3 \
  -X POST "${BASE_URL}/navigate/${X0}/${Y_PLUS}/${Z0}" \
  -H 'Content-Type: application/json' -d '{}'
echo

echo "4/6 Executing one full ${SPIRAL_DIRECTION} circle (mode=${MODE}, radius 0.3 m, duration 8 s)..."
post_spiral
echo

echo "5/6 Returning to reference hover position (${X0}, ${Y0}, ${Z0})..."
curl --fail --silent --show-error --connect-timeout 3 \
  -X POST "${BASE_URL}/navigate/${X0}/${Y0}/${Z0}" \
  -H 'Content-Type: application/json' -d '{}'
echo

echo "6/6 Landing..."
post_empty "/begin_landing"
echo

echo "Sequence completed."
