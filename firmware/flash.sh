#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SKETCH_DIR="$SCRIPT_DIR/finger_robot"
FQBN="esp32:esp32:esp32s3:USBMode=default,CDCOnBoot=default,PSRAM=opi,FlashSize=8M,PartitionScheme=huge_app"

COMPILE_ONLY=0
NO_BLE=0
PORT="${FINGER_ROBOT_PORT:-}"

usage() {
  cat <<'EOF'
Usage: flash.sh [options]

Compile and flash the unified finger_robot firmware via arduino-cli.

Options:
  --compile-only   Compile only; do not flash
  --port <dev>     Serial device for flashing (overrides auto-detect / FINGER_ROBOT_PORT)
  --no-ble         Compile with -DENABLE_BLE=0 (disables unauthenticated BLE NUS)
  -h, --help       Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --compile-only)
      COMPILE_ONLY=1
      shift
      ;;
    --no-ble)
      NO_BLE=1
      shift
      ;;
    --port)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --port requires a device path" >&2
        exit 2
      fi
      PORT="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

detect_port() {
  local pat candidate
  shopt -s nullglob
  if [[ "$(uname -s)" == "Darwin" ]]; then
    for pat in "/dev/cu.usbmodem*" "/dev/cu.wchusbserial*" "/dev/cu.usbserial*"; do
      for candidate in $pat; do
        shopt -u nullglob
        echo "$candidate"
        return 0
      done
    done
  else
    for pat in "/dev/ttyACM*" "/dev/ttyUSB*"; do
      for candidate in $pat; do
        shopt -u nullglob
        echo "$candidate"
        return 0
      done
    done
  fi
  shopt -u nullglob
  return 1
}

if ! command -v arduino-cli >/dev/null 2>&1; then
  echo "ERROR: arduino-cli not found in PATH" >&2
  exit 1
fi

BUILD_ARGS=(compile --fqbn "$FQBN")
if [[ "$NO_BLE" -eq 1 ]]; then
  BUILD_ARGS+=(--build-property "compiler.cpp.extra_flags=-DENABLE_BLE=0")
fi

echo "Compiling $SKETCH_DIR"
echo "  FQBN: $FQBN"
if [[ "$NO_BLE" -eq 1 ]]; then
  echo "  BLE : disabled (-DENABLE_BLE=0)"
else
  echo "  BLE : enabled (ENABLE_BLE=1)"
fi

arduino-cli "${BUILD_ARGS[@]}" "$SKETCH_DIR"

if [[ "$COMPILE_ONLY" -eq 1 ]]; then
  echo "Compile succeeded (--compile-only)."
  exit 0
fi

if [[ -z "$PORT" ]]; then
  if ! PORT="$(detect_port)"; then
    echo "ERROR: No serial device found. Pass --port <dev> or set FINGER_ROBOT_PORT." >&2
    exit 1
  fi
fi

echo "Flashing to $PORT..."
arduino-cli upload --fqbn "$FQBN" --port "$PORT" "$SKETCH_DIR"
echo "Flash complete."
