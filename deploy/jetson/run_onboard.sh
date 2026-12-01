#!/usr/bin/env bash
# Jetson backend only. Does not start Gazebo, SITL or any operator UI.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
command -v ros2 >/dev/null || { echo 'ERROR: ROS2 Humble missing; run install.sh'; exit 1; }
command -v MicroXRCEAgent >/dev/null || { echo 'ERROR: MicroXRCEAgent v2.4.3 missing'; exit 1; }
mkdir -p "$JETSON_DIR/.runtime"
"$VERTIPORT_PYTHON" "$JETSON_DIR/onboard_config.py" "$JETSON_DIR/.runtime/params.yaml"
agent=(MicroXRCEAgent "${VERTIPORT_XRCE_TRANSPORT:-serial}")
case "${VERTIPORT_XRCE_TRANSPORT:-serial}" in
 serial)
   device=${VERTIPORT_PIXHAWK_DEVICE:?Set VERTIPORT_PIXHAWK_DEVICE}
   [[ -r "$device" && -w "$device" ]] || { echo "ERROR: Pixhawk serial device inaccessible: $device"; exit 1; }
   agent+=(-D "$device" -b "${VERTIPORT_PIXHAWK_BAUD:-921600}");;
 udp4) agent+=(-p "${VERTIPORT_XRCE_PORT:-8888}");;
 *) echo 'ERROR: XRCE transport must be serial or udp4'; exit 1;;
esac
# These children belong to this supervisor only. Safety stays onboard if the laptop disconnects.
children=()
cleanup() { trap - EXIT INT TERM; for pid in "${children[@]}"; do kill -INT "$pid" 2>/dev/null || true; done; wait || true; }
trap cleanup EXIT INT TERM
"${agent[@]}" & children+=("$!")
"$VERTIPORT_PYTHON" "$(command -v ros2)" launch vertiport_sim sim.launch.py sim:=false perception_yolo:=true \
  "config:=$JETSON_DIR/.runtime/params.yaml" "http_port:=${VERTIPORT_HTTP_PORT:-8080}" & children+=("$!")
wait -n "${children[@]}"
