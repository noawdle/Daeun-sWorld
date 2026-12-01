#!/usr/bin/env bash
# Native Jetson backend installation. Never installs/replaces Torch or system OpenCV via pip.
set -euo pipefail
JETSON_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$JETSON_DIR/../.." && pwd)"
source /etc/os-release
[[ $(uname -m) == aarch64 && $ID == ubuntu && $VERSION_ID == 22.04 ]] || {
  echo 'ERROR: supported target is Jetson aarch64 / Ubuntu 22.04 / ROS2 Humble (Python 3.10).'; exit 1;
}
[[ -f /etc/nv_tegra_release ]] || { echo 'ERROR: JetPack/L4T not detected'; exit 1; }
cat /etc/nv_tegra_release
[[ -f /opt/ros/humble/setup.bash ]] || {
  echo 'ERROR: install ROS2 Humble ros-base from https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html then rerun.'; exit 1;
}
python3 - <<'PY'
import sys
assert sys.version_info[:2] == (3,10), 'ROS Humble requires native Python 3.10'
try:
 import torch, torchvision
 assert torch.cuda.is_available(), 'CUDA unavailable in installed Torch'
 from torchvision.ops import nms
 nms(torch.tensor([[0.,0.,1.,1.]],device='cuda'),torch.tensor([1.],device='cuda'),.5)
except Exception as e:
 raise SystemExit(f'ERROR: install JetPack-matched NVIDIA Torch + torchvision first: {e}\nhttps://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html')
print('Verified existing CUDA Torch:',torch.__version__,torch.version.cuda)
PY
sudo apt-get update
sudo apt-get install -y build-essential cmake git python3-pip python3-colcon-common-extensions \
  python3-numpy python3-opencv python3-yaml python3-pil python3-pytest python3-scipy \
  python3-matplotlib python3-requests python3-psutil python3-packaging \
  ros-humble-ros-base ros-humble-tf2-ros ros-humble-sensor-msgs ros-humble-geometry-msgs \
  ros-humble-rosgraph-msgs ros-humble-launch-ros
# --no-deps protects the preinstalled Jetson CUDA stack and GStreamer-enabled OpenCV.
python3 -m pip install --user --no-deps ultralytics==8.4.218 ultralytics-thop polars polars-runtime-32 nvidia-ml-py
python3 - <<'PYTHON'
from packaging.version import Version
import numpy as np
import cv2, torch
from ultralytics import YOLO
assert Version(np.__version__) >= Version('1.23'), 'Prepare JetPack/Torch-compatible numpy >=1.23; existing numpy was preserved'
assert Version(cv2.__version__) >= Version('4.7'), 'Prepare OpenCV >=4.7 with GStreamer for CSI; do not replace it with a desktop pip wheel'
# Validate NumPy ABI against the preserved NVIDIA Torch build.
torch.from_numpy(np.zeros((2,2),dtype=np.float32)).cuda()
print('Inference dependencies:',cv2.__version__,np.__version__,torch.__version__)
PYTHON
source "$PROJECT_ROOT/gazebo/versions.env"
mkdir -p "$PROJECT_ROOT/gazebo/ros2_ws/src"
msg_dir="$PROJECT_ROOT/gazebo/ros2_ws/src/px4_msgs"
if [[ ! -d "$msg_dir" ]]; then git clone --branch "$PX4_MSGS_BRANCH" --depth 1 https://github.com/PX4/px4_msgs.git "$msg_dir"; fi
[[ $(git -C "$msg_dir" branch --show-current) == "$PX4_MSGS_BRANCH" ]] || {
  echo "ERROR: px4_msgs must match firmware branch $PX4_MSGS_BRANCH; existing checkout preserved"; exit 1;
}
if ! command -v MicroXRCEAgent >/dev/null; then
  agent_dir="$JETSON_DIR/.runtime/Micro-XRCE-DDS-Agent"
  mkdir -p "$JETSON_DIR/.runtime"
  [[ -d "$agent_dir" ]] || git clone --branch "$XRCE_AGENT_TAG" --depth 1 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$agent_dir"
  cmake -S "$agent_dir" -B "$agent_dir/build"
  cmake --build "$agent_dir/build" -j2
  sudo cmake --install "$agent_dir/build"
  sudo ldconfig
fi
set +u
source /opt/ros/humble/setup.bash
set -u
cd "$PROJECT_ROOT/gazebo/ros2_ws"
colcon build --packages-select px4_msgs vertiport_sim --symlink-install
printf '%s\n' 'Backend installed. Copy env.example and real_camera.example.yaml, configure models/serial/calibration, then run check_env.sh.'
