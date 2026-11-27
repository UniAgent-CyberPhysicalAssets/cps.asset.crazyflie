#!/usr/bin/env bash
# Cycle dimmed RGB rainbow colors through the cf.PyControl REST API.
#
# Usage:
#   ./rainbow-led.sh <seconds|-1> [base-url] [brightness] [step-delay]
#
# Examples:
#   ./rainbow-led.sh 30
#   ./rainbow-led.sh -1
#   ./rainbow-led.sh 60 http://localhost:5000 40 0.2
#
# brightness: 1..255 (default 48; lower values are dimmer)
# step-delay: seconds between updates, e.g. 0.15 (default 0.15)
# Ctrl+C stops the loop and requests that the LEDs turn off.

set -Eeuo pipefail

usage() {
  echo "Usage: $0 <seconds|-1> [base-url] [brightness:1-255] [step-delay-seconds]" >&2
  echo "  seconds: non-negative integer duration; -1 means run indefinitely" >&2
}

if [[ $# -lt 1 || $# -gt 4 ]]; then
  usage
  exit 2
fi

duration="$1"
base_url="${2:-http://127.0.0.1:5000}"
brightness="${3:-48}"
step_delay="${4:-0.15}"
base_url="${base_url%/}"

if [[ "$duration" != "-1" && ! "$duration" =~ ^[0-9]+$ ]]; then
  echo "Error: duration must be a non-negative integer or -1." >&2
  usage
  exit 2
fi

if [[ ! "$brightness" =~ ^[0-9]+$ ]] || (( brightness < 1 || brightness > 255 )); then
  echo "Error: brightness must be an integer from 1 to 255." >&2
  exit 2
fi

if [[ ! "$step_delay" =~ ^[0-9]+([.][0-9]+)?$ ]] ||
   ! awk -v delay="$step_delay" 'BEGIN { exit !(delay > 0) }'; then
  echo "Error: step-delay must be a positive number of seconds." >&2
  exit 2
fi

set_led_color() {
  local r="$1" g="$2" b="$3" w="${4:-0}"
  curl --silent --show-error --fail --max-time 2 \
    -X POST "${base_url}/set_led_color" \
    -H "Content-Type: application/json" \
    -d "{\"r\":${r},\"g\":${g},\"b\":${b},\"w\":${w}}" \
    >/dev/null
}

trap 'exit 130' INT
trap 'exit 143' TERM

if ! command -v curl >/dev/null 2>&1; then
  echo "Error: curl is required." >&2
  exit 127
fi
if ! command -v python3 >/dev/null 2>&1; then
  echo "Error: python3 is required to calculate rainbow colors." >&2
  exit 127
fi

echo "Cycling dimmed rainbow colors via ${base_url}/set_led_color"
if [[ "$duration" == "-1" ]]; then
  echo "Duration: infinite (Ctrl+C to stop); brightness: ${brightness}/255"
else
  echo "Duration: ${duration}s; brightness: ${brightness}/255"
fi

start_time=$SECONDS
hue=0

while [[ "$duration" == "-1" || $((SECONDS - start_time)) -lt "$duration" ]]; do
  read -r r g b < <(
    python3 - "$hue" "$brightness" <<'PY'
import colorsys
import sys

hue = (int(sys.argv[1]) % 360) / 360.0
brightness = int(sys.argv[2]) / 255.0
rgb = colorsys.hsv_to_rgb(hue, 1.0, brightness)
print(*(round(channel * 255) for channel in rgb))
PY
  )

  set_led_color "$r" "$g" "$b" 0
  hue=$(((hue + 3) % 360))
  sleep "$step_delay"
done

echo "Rainbow cycle finished."
