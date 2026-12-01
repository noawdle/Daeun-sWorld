#!/usr/bin/env bash
JETSON_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$JETSON_DIR/../.." && pwd)"
cd "$PROJECT_ROOT"
if [[ -f "$JETSON_DIR/env.sh" ]]; then set -a; source "$JETSON_DIR/env.sh"; set +a; fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export VERTIPORT_REAL_CONFIG=${VERTIPORT_REAL_CONFIG:-$JETSON_DIR/real_camera.yaml}
export VERTIPORT_FOD_MODEL_PATH=${VERTIPORT_FOD_MODEL_PATH:-$PROJECT_ROOT/train_model/weights/best.pt}
export VERTIPORT_PYTHON=${VERTIPORT_PYTHON:-python3}
set +u
if [[ -f /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
if [[ -f "$PROJECT_ROOT/gazebo/ros2_ws/install/setup.bash" ]]; then source "$PROJECT_ROOT/gazebo/ros2_ws/install/setup.bash"; fi
set -u
# Same source code on PC and Jetson; no build-copy mismatch during deployment.
export PYTHONPATH="$PROJECT_ROOT/gazebo/ros2_ws/src/vertiport_sim${PYTHONPATH:+:$PYTHONPATH}"
