#!/usr/bin/env bash
# RoboStudio One-Command Launcher (macOS / Ubuntu / Jetson / WSL2)
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${ROOT_DIR}/target/release/robostudio"
WEB_DIST="${ROOT_DIR}/studio-web/dist"

PORT="${ROBOSTUDIO_PORT:-9000}"
BIND_HOST="127.0.0.1"
SOURCE="slam_demo"
DDS_DOMAIN="${ROS_DOMAIN_ID:-0}"
FOXGLOVE_URL="ws://127.0.0.1:8765"
SIMPLECAR_HTTP="http://127.0.0.1:8000"
ROS1_MASTER="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
OPEN_BROWSER=0
OPEN_FILE=""
FORCE_BUILD=0

usage() {
  cat <<'EOF'
RoboStudio One-Command Launcher (macOS / Ubuntu / Jetson / WSL2)

Usage:
  ./scripts/start.sh [OPTIONS]

Modes & Options:
  --port <PORT>          HTTP & WebSocket port (default: 9000)
  --lan                  Bind 0.0.0.0:<PORT> for LAN / Jetson / WSL2 browser access
  --ros2                 ROS 2 mode: bind 0.0.0.0, enable native RTPS & connect foxglove_bridge (:8765)
  --ros1                 ROS 1 mode: pass ROS_MASTER_URI to native XML-RPC/TCPROS bridge
  --foxglove <WS_URL>    Custom Foxglove WebSocket URL (default: ws://127.0.0.1:8765)
  --dds-domain <ID>      ROS 2 DDS domain ID (default: $ROS_DOMAIN_ID or 0)
  --source <ID>          Initial source: slam_demo | foxglove_simplecar | mcap_replay | open_dataset
  --open-file <PATH>     Immediately open a local .mcap/.bag/.pcd/.ply/.bin file after startup
  --open                 Auto-open browser after startup (macOS / Linux desktop)
  --build                Force rebuild frontend + Rust release binary before launching
  -h, --help             Show this help message

Examples:
  ./scripts/start.sh --open
  ./scripts/start.sh --lan --port 9000
  ./scripts/start.sh --ros2 --dds-domain 0
  ./scripts/start.sh --open-file ./datasets/ros2_mcap/ros2_humble_zstd_cdr.mcap --open
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --port) PORT="$2"; shift 2 ;;
    --lan) BIND_HOST="0.0.0.0"; shift ;;
    --ros2) BIND_HOST="0.0.0.0"; SOURCE="foxglove_simplecar"; shift ;;
    --ros1) BIND_HOST="0.0.0.0"; shift ;;
    --foxglove) FOXGLOVE_URL="$2"; SOURCE="foxglove_simplecar"; shift 2 ;;
    --dds-domain) DDS_DOMAIN="$2"; shift 2 ;;
    --source) SOURCE="$2"; shift 2 ;;
    --open-file) OPEN_FILE="$2"; shift 2 ;;
    --open) OPEN_BROWSER=1; shift ;;
    --build) FORCE_BUILD=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[robostudio] Unknown option: $1" >&2; usage; exit 1 ;;
  esac
done

if [[ "$FORCE_BUILD" -eq 1 || ! -f "${WEB_DIST}/index.html" ]]; then
  echo "[robostudio] Building embedded WebGL2 frontend (studio-web)..."
  (cd "${ROOT_DIR}/studio-web" && ([[ -d node_modules ]] || npm ci) && npm run build)
fi

if [[ "$FORCE_BUILD" -eq 1 || ! -x "$BIN" ]]; then
  echo "[robostudio] Building single-file Rust release binary..."
  (cd "${ROOT_DIR}" && cargo build --release --bin robostudio)
fi

mkdir -p "${ROOT_DIR}/datasets" "${ROOT_DIR}/exports"

ACCESS_URL="http://127.0.0.1:${PORT}"
LAN_IP=""
if [[ "$BIND_HOST" == "0.0.0.0" ]]; then
  if command -v hostname >/dev/null 2>&1; then
    LAN_IP="$(hostname -I 2>/dev/null | awk '{print $1}' || true)"
  fi
  if [[ -z "$LAN_IP" ]] && command -v ipconfig >/dev/null 2>&1; then
    LAN_IP="$(ipconfig getifaddr en0 2>/dev/null || true)"
  fi
fi

echo "============================================================"
echo "  RoboStudio  |  Single-Binary Robotics Studio"
echo "  Local URL :  ${ACCESS_URL}"
if [[ -n "$LAN_IP" ]]; then
  echo "  LAN URL   :  http://${LAN_IP}:${PORT}"
fi
echo "  Source    :  ${SOURCE}  |  DDS Domain: ${DDS_DOMAIN}"
echo "  ROS 1 URI :  ${ROS1_MASTER}"
echo "============================================================"

if [[ -n "$OPEN_FILE" || "$OPEN_BROWSER" -eq 1 ]]; then
  (
    for _ in $(seq 1 40); do
      if curl -sf "${ACCESS_URL}/api/health" >/dev/null 2>&1; then
        break
      fi
      sleep 0.25
    done
    if [[ -n "$OPEN_FILE" ]]; then
      ABS_PATH="$(python3 -c 'import os,sys; print(os.path.abspath(sys.argv[1]))' "$OPEN_FILE" 2>/dev/null || echo "$OPEN_FILE")"
      echo "[robostudio] Opening local file: ${ABS_PATH}"
      curl -sf -X POST "${ACCESS_URL}/api/datasets/open_path" \
        -H "Content-Type: application/json" \
        -d "{\"path\":\"${ABS_PATH}\"}" >/dev/null || true
    fi
    if [[ "$OPEN_BROWSER" -eq 1 ]]; then
      if command -v open >/dev/null 2>&1; then
        open "${ACCESS_URL}" >/dev/null 2>&1 || true
      elif command -v xdg-open >/dev/null 2>&1; then
        xdg-open "${ACCESS_URL}" >/dev/null 2>&1 || true
      fi
    fi
  ) &
fi

exec "$BIN" serve \
  --bind "${BIND_HOST}:${PORT}" \
  --source "${SOURCE}" \
  --dds-domain "${DDS_DOMAIN}" \
  --simplecar-http "${SIMPLECAR_HTTP}" \
  --simplecar-foxglove "${FOXGLOVE_URL}" \
  --ros1-master "${ROS1_MASTER}" \
  --dataset-dir "${ROOT_DIR}/datasets" \
  --mcap-dir "${ROOT_DIR}/datasets" \
  --exports-dir "${ROOT_DIR}/exports"
