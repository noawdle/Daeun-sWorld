# Jetson onboard backend → Laptop Dashboard

Jetson은 카메라·AI·geometry·Safety·Autoland·Pixhawk 통신·HTTP API만 실행한다.
Streamlit, Three.js/Digital Twin 렌더링, DEMO UI는 **노트북**에서 실행한다.
Gazebo/PX4 SITL은 Jetson 실행 경로에 포함되지 않는다. 노트북을 종료해도
onboard ROS timer와 Commander의 연속 Safety/최종 LAND gate는 계속 동작한다.

## 배포 범위와 설치

Repository를 Jetson에 clone/copy한다. 필요한 소스는 `deploy/jetson`,
`gazebo/ros2_ws/src/vertiport_sim`, firmware와 일치하는 `px4_msgs`, 두 모델이다.
`gazebo`라는 디렉터리 이름 아래 있는 공유 Python backend도 실기체에서 사용한다.
PC의 build/install, `.venv`, Gazebo/PX4 바이너리를 Jetson에 복사하지 않는다.

지원 설치 기준은 Jetson aarch64, JetPack의 Ubuntu 22.04, ROS2 Humble,
시스템 Python 3.10이다. JetPack 5/Ubuntu 20.04/Python 3.8 등에서는 강행하지 않는다.
먼저 ROS2 Humble ros-base와 **해당 JetPack에 맞는 CUDA Torch/torchvision**을 준비한다.
NVIDIA [설치 안내](https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html)
및 [호환표](https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform-release-notes/overview.html)를 사용한다.

```bash
cd ~/Daeun-sWorld
bash deploy/jetson/install.sh
cp deploy/jetson/env.example deploy/jetson/env.sh
cp deploy/jetson/real_camera.example.yaml deploy/jetson/real_camera.yaml
```

`install.sh`는 환경/기존 GPU Torch·torchvision NMS를 확인하고 ROS 메시지, numpy,
시스템 OpenCV, Pillow, YAML, scipy/matplotlib/requests/psutil 등과 Ultralytics를 설치한다.
Ultralytics는 `--no-deps`로 설치하여 Torch와 GStreamer OpenCV를 덮어쓰지 않는다.
선택한 Ultralytics 버전이 요구하는 numpy ≥1.23, OpenCV ≥4.7 및 Torch/NumPy ABI도 검사한다.
Ubuntu 기본 패키지가 이 기준보다 낮으면 명확히 중단한다. JetPack에 맞는 numpy와
GStreamer 포함 OpenCV를 먼저 준비하고 재실행하며 desktop OpenCV wheel로 대체하지 않는다.
px4_msgs와 Agent v2.4.3을 준비하고 workspace를 빌드한다. 기존 다른 브랜치를 강제 변경하지 않는다.
설치 script는 이 PC에서 실제 Jetson 설치로 검증한 것이 아니다. Jetson에서 CUDA·NMS·추론 검증이 필요하다.

## 모델과 설정

`env.sh`는 script가 자동으로 읽는다. `set -a; source ...; set +a`를 직접 해도 된다.
상대경로는 repository root 기준이다.

```bash
VERTIPORT_PAD_MODEL_PATH=models/landing_pad.pt
VERTIPORT_FOD_MODEL_PATH=train_model/weights/best.pt
VERTIPORT_REAL_CONFIG=deploy/jetson/real_camera.yaml
VERTIPORT_INFERENCE_BACKEND=ultralytics
VERTIPORT_AI_HZ=5
VERTIPORT_BRIDGE_ENABLE_COMMANDS=0
```

Pad class는 `landing_pad`, FOD class는 `FOD`여야 한다. 모델이 없으면 시작을 거절하며
로딩·추론 실패 시 geometry/착륙 허가는 무효다. 자동 다운로드/대체 모델은 없다.
`VERTIPORT_INFERENCE_BACKEND=tensorrt`는 Ultralytics adapter로 로컬 `.engine`을 읽는다.
engine은 실제 Jetson의 TensorRT/CUDA 환경에서 생성·검증해야 한다. 이 작업에서 TensorRT 실행은 검증하지 않았다.

## 카메라와 45° 보정

YAML `camera.source` 또는 환경변수 `VERTIPORT_CAMERA_SOURCE`를 사용한다.
기존 `VERTIPORT_JETSON_CAMERA_SOURCE`도 지원한다.

- USB: `/dev/video0`, `backend: auto`
- RTSP/MJPEG: stream URL, `backend: auto`
- CSI: 장치에 맞는 GStreamer pipeline, `backend: gstreamer`. 예:
  `nvarguscamerasrc ! video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1 ! nvvidconv ! video/x-raw,format=BGRx ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false`

CSI sensor-mode와 해상도는 실제 카메라에 맞춰야 하며 OpenCV의 GStreamer 지원이 필요하다.
캡처 실패/프레임 지연은 착륙 금지다. OpenCV URL 입력의 timestamp는 수신 시각이므로
네트워크 카메라 버퍼 지연을 측정해야 한다. 엄격한 촬영 시각이 필요한 경우 timestamp가 있는
ROS 카메라 driver를 사용하고 Image/CameraInfo와 telemetry 시계를 동기화한다.

`real_camera.yaml`에 intrinsics(fx, fy, cx, cy, width, height, D),
extrinsics(translation_m, roll_deg, pitch_deg, yaw_deg), frame origin/ground_z/gear_height_m를 실측 입력한다.
gear_height_m는 접지 시 base_link 높이이며 현재 최종접지 추적 범위상 0.5 m 미만 기체를 지원한다.
Commander의 touchdown 및 고도 제한도 ground_z 기준으로 설정한다.
회전은 body FLU에서 camera_link로 `Rz(yaw) Ry(pitch) Rx(roll)`, 이후 기존 optical-frame 변환이다.
이 정의에서 +45° pitch 중심 ray는 전방 하향이지만 **실제 장착 부호/축의 측정값을 대신하지 않는다**.
`calibrated: false`이면 카메라 영상과 bbox/confidence만 제공하며 모든 world 위치는 invalid이다.
필수 값이 없는데 `calibrated: true`를 설정하면 시작 자체를 거절한다.

## Pixhawk 연결과 좌표

기존 PX4 uXRCE-DDS → MicroXRCEAgent → ROS2 `/fmu/out/*`를 그대로 사용한다.
명령은 Commander → `/fmu/in/offboard_control_mode`, `trajectory_setpoint`, `vehicle_command`이다.
MAVSDK 등 다른 transport를 추가하지 않았다.

[PX4 v1.17 uXRCE-DDS 안내](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)에 따라
실제 firmware와 `px4_msgs` 버전을 일치시키고 PX4의 uXRCE client를 선택한 포트에서 활성화한다.
Jetson 예: `VERTIPORT_XRCE_TRANSPORT=serial`, `VERTIPORT_PIXHAWK_DEVICE=/dev/ttyTHS1`,
`VERTIPORT_PIXHAWK_BAUD=921600`. device 접근 권한과 배선/전압을 실제 보드에 맞게 확인한다.
UDP이면 `VERTIPORT_XRCE_TRANSPORT=udp4`, `VERTIPORT_XRCE_PORT=8888`와 PX4 목적지 IP/port를 맞춘다.

기본 REAL `ROS_DOMAIN_ID=42`와 Pixhawk `UXRCE_DDS_DOM_ID`를 일치시킨다.
SITL의 domain 0과 분리하며 backend는 `source=real` 이외 telemetry를 거절한다.
물리 장치인지 여부를 DDS 메시지 자체로 인증할 수는 없으므로 REAL domain에 SITL agent를 연결하지 않는다.
시뮬레이션용 RC/GCS failsafe 완화 파라미터는 onboard script에서 설정하지 않는다.

좌표는 PX4 local NED `(north,east,down)`를 ENU `(east,north,up)`로 변환한 후
실측 `frame.origin_offset_enu`를 더한다. ground_z와 이 원점은 EKF 초기화 위치에 맞춰야 한다.
API의 `GAZEBO_WORLD_ENU` 이름은 기존 schema 호환을 위한 이름이며 REAL에서는 같은 ENU 규약의
**실측 local world**다. simulation 위치를 가져오는 의미가 아니다.
Laptop 변환은 이 world와 관제 local frame 사이의 명시적 회전/이동만 수행한다.
Pad/FOD world 위치는 Jetson에서 한 번 계산한다.

## 실행과 readiness

```bash
cd ~/Daeun-sWorld
bash deploy/jetson/check_env.sh
bash deploy/jetson/run_onboard.sh
# 다른 터미널에서 실행 후 다시 검사
bash deploy/jetson/check_env.sh
```

점검은 아키텍처/OS/Python/ROS/패키지/CUDA/모델 로딩/class/카메라 설정·device/serial/API를 확인한다.
backend 실행 전에는 live telemetry/API가 없으므로 `REAL AUTOLAND READY: NO`가 정상이다.
실제 프레임 수신 여부는 backend의 camera freshness로 확인하며 단순 device 존재와 구분한다.

`/api/health.real_readiness`는 camera, camera_fresh, camera_calibrated, pad_model, fod_model,
telemetry, telemetry_fresh, pixhawk, geometry, commands_enabled와 reasons를 제공한다.
`real_ready`는 hardware/config 준비 상태다. FOD 유무·패드 탐지 여부는 여기에 넣지 않는다.
`/api/autoland.start_ready`에는 추가로 armed/airborne/hover 및 mission 중복 여부를 적용한다.
FOD가 있어도 요청 후 `NO_LAND → HOLD`를 볼 수 있다.

명령을 사용하려면 Jetson `VERTIPORT_BRIDGE_ENABLE_COMMANDS=1`과 Laptop 명령 flag를 모두 설정한다.
기본 backend 명령은 닫혀 있고 읽기 API는 `0.0.0.0:8080`에서 제공한다.
이 flag는 사용자 인증이 아니다. 명령을 열 때는 관제 전용 LAN/VPN 및 firewall로 접근을 제한한다.
ROS command topic도 동일하게 신뢰하는 onboard DDS domain 안에서만 사용한다.

카메라·telemetry·AI·geometry가 stale/invalid이면 HOLD/착륙 금지다.
REAL은 위치뿐 아니라 attitude 1초, status/land detector 2.5초 freshness도 확인한다.
최종 LAND 직전 HTTP gate와 Commander의 짧은 safety lease를 재검사한다.
파일을 수정한 보정값은 실행 중 자동 반영되지 않으므로 backend를 재시작해야 한다.

## 노트북 Dashboard와 실시간 Digital Twin

노트북에만 Dashboard requirements를 설치하고 실행한다.

```bash
cd ~/Daeun-sWorld
export VERTIPORT_REAL_BRIDGE_URL=http://JETSON_IP:8080
export VERTIPORT_REAL_ENABLE_COMMANDS=1
export VERTIPORT_TWIN_HZ=10
# 아래 identity는 backend world와 관제 local frame을 동일하게 정의한 경우에만 사용
export VERTIPORT_REAL_BRIDGE_TRANSFORM='{"source_frame":"VERTIPORT_LOCAL_XYZ_UP","target_frame":"GAZEBO_WORLD_ENU","yaw_deg":0,"offset_m":[0,0,0]}'
streamlit run vertiport_dashboard/app.py --server.port 8501
```

REAL을 선택한다. `VERTIPORT_BRIDGE_URL`/`VERTIPORT_BRIDGE_ENABLE_COMMANDS`도 REAL 설정의
fallback으로 지원하지만 두 모드를 함께 쓰는 노트북에서는 REAL 전용 변수를 권장한다.
GAZEBO endpoint는 별도로 `VERTIPORT_BRIDGE_URL=http://127.0.0.1:8080`을 사용한다.

Pixhawk → Jetson telemetry bridge 목표 20 Hz, AI 목표 `VERTIPORT_AI_HZ`(기본 5 Hz),
Laptop JS → `/api/scene` 및 2D/3D 공통 상태 갱신 목표 `VERTIPORT_TWIN_HZ`(기본 10 Hz, 1~20 제한).
JS는 한 요청이 끝난 뒤 다음 요청을 예약하며 응답이 느리면 실제 rate가 낮아진다.
실제 5~10 Hz AI 처리량은 Jetson에서 측정해야 한다. Streamlit 부가 패널은 기존 1초 fragment를 유지한다.
JS는 새 timestamp의 위치·자세·배터리·Autoland·객체를 반영하고 1초 stale, source mismatch,
통신 오류 시 위치/객체를 숨기고 STALE/DISCONNECTED/HOLD를 표시한다. 수동 refresh는 필요 없다.
브라우저도 Jetson IP에 접근 가능해야 한다. HTTPS 관제 화면에서 HTTP Jetson은 mixed-content 정책에
막힐 수 있으므로 양쪽에 같은 scheme을 쓰거나 동일-origin reverse proxy를 구성한다.

## 검증 범위

PC에서 공유 backend/unit tests, REAL config/readiness fail-closed, 좌표변환, JS 시간별 좌표 fixture,
Gazebo 실제 startup/비행을 검증한다. 실제 Jetson의 설치·CSI·CUDA 성능, 물리 Pixhawk 연결,
45° 보정 정확도, 네트워크 지연 및 실기체 착륙은 장비에서 별도 검증해야 한다.
JS fixture: `node vertiport_dashboard/map_component/test_live.cjs` (Node가 있는 개발 PC).
