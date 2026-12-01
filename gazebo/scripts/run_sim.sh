#!/usr/bin/env bash
# One-command Gazebo/PX4/ROS backend. Optional local settings: gazebo/sim.env.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$REPO/versions.env"
if [[ -f "$REPO/sim.env" ]]; then set -a; source "$REPO/sim.env"; set +a; fi
SESSION=${VERTIPORT_SIM_SESSION:-vp}
WORLD_FILE="$REPO/sim/worlds/vertiport.sdf"
HEADLESS=${HEADLESS:-0}; DEMO=0
for arg in "$@"; do
  case "$arg" in
    --headless) HEADLESS=1;;
    --demo) DEMO=1;;
    --kill)
      python3 "$REPO/scripts/sim_lifecycle.py" --kill
      exit 0;;
    --check) CHECK_ONLY=1;;
    -h|--help) echo 'run_sim.sh [--headless] [--demo] [--check] [--kill]'; exit 0;;
    *) echo "Unknown option: $arg" >&2; exit 2;;
  esac
done
[[ -f "$WORLD_FILE" ]] || { echo "ERROR: vertiport world file not found: $WORLD_FILE" >&2; exit 1; }
[[ ${CHECK_ONLY:-0} == 1 ]] && { echo "World: $WORLD_FILE"; exit 0; }
for cmd in tmux gz MicroXRCEAgent python3; do command -v "$cmd" >/dev/null || { echo "ERROR: missing $cmd" >&2; exit 1; }; done
[[ -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ]] || { echo 'ERROR: PX4 SITL build missing'; exit 1; }
[[ -f "$REPO/ros2_ws/install/setup.bash" ]] || { echo 'ERROR: build ROS workspace first: bash scripts/install.sh --only-ws'; exit 1; }
export VERTIPORT_PAD_MODEL_PATH=${VERTIPORT_PAD_MODEL_PATH:-$REPO/../models/landing_pad.pt}
export VERTIPORT_FOD_MODEL_PATH=${VERTIPORT_FOD_MODEL_PATH:-$REPO/../train_model/weights/best.pt}
if [[ $DEMO == 0 ]]; then
  for model in "$VERTIPORT_PAD_MODEL_PATH" "$VERTIPORT_FOD_MODEL_PATH"; do
    [[ -f "$model" ]] || { echo "ERROR: model not found: $model (configure gazebo/sim.env)" >&2; exit 1; }
  done
fi
export REPO PX4_DIR ROS_DISTRO WORLD_FILE HEADLESS DEMO
export SPAWN_X=${SPAWN_X:--6.0} SPAWN_Y=${SPAWN_Y:-0.0}
export PX4_GZ_WORLD PX4_SIM_MODEL
export VERTIPORT_SIM_LOG_DIR=${VERTIPORT_SIM_LOG_DIR:-$REPO/logs/runtime}
mkdir -p "$VERTIPORT_SIM_LOG_DIR"
python3 "$REPO/scripts/sim_lifecycle.py"
echo 'Backend: http://localhost:8080/api/health'
if [[ -t 0 && -t 1 ]]; then exec tmux attach -t "$SESSION"; fi
