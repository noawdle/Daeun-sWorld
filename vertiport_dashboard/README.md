# 스마트 버티포트 통합 관제

단일 X500 관제 흐름을 시연하는 Streamlit 대시보드입니다. DEMO에서 임무 단계와 로컬 이동 경로를 시뮬레이션하고, 브라우저 웹캠의 FOD 탐지 결과로 착륙 안전을 판단합니다. 실기체와 PX4 SITL 상태는 미연동으로 표시합니다.

## 설치와 실행

Windows 64비트 Python 3.12를 권장합니다. 저장소 루트에서 실행합니다. 이미 준비된 가상환경을 사용할 경우 생성 명령은 건너뜁니다.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r .\vertiport_dashboard\requirements.txt
.\.venv\Scripts\python.exe -m streamlit run .\vertiport_dashboard\app.py
```

브라우저에서 `http://localhost:8501`을 엽니다. 카메라에는 브라우저 권한과 localhost 또는 HTTPS가 필요합니다. 원격 연결 환경에 따라 WebRTC ICE 설정이 필요할 수 있습니다. 앱은 `train_model/weights/best.pt`를 우선 사용하고, 해당 파일이 없으면 `vertiport_dashboard/models/best.pt`를 확인합니다. 모델 클래스는 `{0: "FOD"}`입니다.

## 조작 순서

1. 오른쪽 **실시간 영상 분석**에서 START를 누릅니다. 유효한 분석의 FOD 개수, 최고 신뢰도, 마지막 분석 시각과 AI 처리시간이 표시됩니다. 기본 분석 간격은 0.5초, 유효시간은 3초입니다.
2. 중앙 3D 뷰어에서 지면을 클릭하거나 X/Y/Z를 직접 입력합니다. **목표 좌표 전송**을 눌러 DEMO 목표에 적용합니다. 목표를 적용할 수 있는 단계는 대기와 착륙 완료입니다. 2D 지도도 선택할 수 있습니다. [3D 디지털 트윈 사용법](../docs/3D_DIGITAL_TWIN.md)
3. 왼쪽에서 **사전 점검 → 임무 시작**을 누릅니다. Hover 도달 뒤 **패드 위치 확인**으로 설정된 패드를 운영자가 확인합니다. **착륙 요청**은 안전 조건이 충족될 때까지 대기하며, 충족되면 시뮬레이션이 중심 정렬과 하강을 진행합니다. 일시정지, 재개 및 취소도 DEMO 상태에만 적용됩니다.
4. 사이드바에서 기체 상태를 직접 지정하거나 기존 정상·배터리 부족·긴급 시뮬레이터를 실행할 수 있습니다. 지도 위치는 DEMO 임무 상태가, 하단 고도와 배터리는 선택한 DEMO 텔레메트리 공급자가 생성합니다.

**이미지 업로드**는 JPG/JPEG/PNG를 분석하고 박스와 신뢰도를 표시합니다. 이미지 분석 결과의 유효시간은 60초이며, 실시간 착륙 판단에는 사용하지 않습니다.

## 로컬 좌표와 안전 판단

- 지도는 로컬 미터 좌표입니다. 원점 `(0, 0, 0)`은 지상의 패드 중심이며, X는 오른쪽, Y는 위쪽, Z는 지상에서 위로 증가합니다. 지도 범위는 X/Y 각각 ±10 m, 목표 고도는 0~20 m입니다. 이 좌표는 GPS, Gazebo 좌표 또는 PX4 NED로 변환되지 않습니다.
- Landing Pad는 지도에 설정된 영역이며 운영자가 DEMO 임무에서 확인합니다. 별도의 패드 인식 모델은 연결되어 있지 않습니다.
- **HOLD**는 유효한 카메라 분석이 없거나, FOD 미탐지 상태에서 패드·기체·통신 조건을 확인해야 할 때 표시합니다. 카메라 연결 종료 또는 결과 만료 시 FOD 개수는 **미확인**입니다.
- **UNSAFE**는 유효 분석에서 FOD가 하나 이상 탐지됐을 때 표시합니다. **SAFE**는 유효한 FOD 0개 결과와 DEMO 패드 확인, 사전 점검 통과, 정상 기체 상태 및 최신 카메라 경로가 함께 확인됐을 때 표시합니다. 외부 MAVLink 연결 검증은 후속 단계입니다.
- 배터리 20% 미만과 긴급 상태는 기체 경고에도 별도로 표시합니다. SAFE를 잃으면 시뮬레이션 하강이 보류되며 재요청이 필요합니다.

## 기록과 구성

- 기존 열 구조의 CSV는 `vertiport_dashboard/logs/event_log.csv`에 저장됩니다. 임무 시작, 목표 좌표, Hover, 패드 확인, 착륙 판단, 하강, 완료 및 카메라 연결 오류 등을 최근 이벤트에서 확인할 수 있습니다.
- 실시간 첫 FOD 탐지의 프레임을 박스가 표시된 JPEG로 `vertiport_dashboard/data/fod_snapshots/`에 저장합니다. 같은 탐지가 이어지면 한 장만 저장하며, 유효한 미탐지가 3초 이상 이어진 뒤 재탐지하면 새로 기록합니다. JSON 메타데이터와 CSV 파일명으로 연결되며, 사진 갤러리에서 상세 보기와 다운로드를 제공합니다.
- `app.py`는 관제 화면과 이벤트를 연결합니다. `mission_controller.py`는 DEMO 단계, `map_controller.py`와 `map_component/`는 좌표 검증과 클릭 입력을 담당합니다. `telemetry_provider.py`는 기존 드론 시뮬레이터를 감싸는 데이터 공급 경계입니다. `smart_vertiport/landing_policy.py`의 단일 기체용 FOD 판단과 기존 다중 기체 알고리즘은 별도 경로입니다.

PX4 SITL·Gazebo·MAVSDK와 외부 Bridge 서버는 팀 환경에서 구축합니다. 대시보드는 HTTP 계약을 통해 연결하고, 미수신 GPS·MAVLink 정보는 비워 둡니다. Jetson은 필수 장비가 아닙니다.

## GAZEBO Bridge와 Mock

데이터 모드에서 **GAZEBO**를 선택하면 HTTP Bridge의 준비 상태와 최신 텔레메트리를 조회합니다. 기본 주소는 `http://127.0.0.1:8765`이며 `VERTIPORT_BRIDGE_URL`로 변경합니다. 서버 없이 검증할 때는 **Mock Bridge**와 **Mock 테스트 좌표 변환 사용**을 선택합니다. DEMO는 로컬 시뮬레이션을 유지하며 REAL은 미연동으로 표시됩니다.

실제 HTTP 명령은 기본 조회 전용 설정에서 꺼져 있습니다. 팀에서 승인한 시뮬레이션에 대해 별도 설정을 적용하면 목표 좌표, Hover, 임무 취소 요청을 Bridge에 전달할 수 있습니다. 실제 HTTP 착륙 요청은 하향 영상과 착륙 안전 판단 연동을 검증할 때까지 차단됩니다. 주소, 좌표 변환, JSON 예시 및 오류 처리는 [Bridge 팀 인터페이스](../docs/GAZEBO_BRIDGE_INTERFACE.md)를 참고하세요.


### Gazebo 시나리오 / 안전 관제

기존 실행 환경변수를 그대로 사용합니다.

```bash
export VERTIPORT_BRIDGE_URL=http://127.0.0.1:8080
export VERTIPORT_BRIDGE_ENABLE_COMMANDS=1
export VERTIPORT_BRIDGE_TRANSFORM='{"source_frame":"VERTIPORT_LOCAL_XYZ_UP","target_frame":"GAZEBO_WORLD_ENU","yaw_deg":0,"offset_m":[0,0,0]}'
source .venv311/bin/activate
streamlit run vertiport_dashboard/app.py
```

GAZEBO에서는 CLEAR/PERSON/VEHICLE/FOD/MIXED를 선택하고 적용합니다.
현재 시나리오와 객체는 Backend의 실제 배치 결과를 조회합니다.
2D 지도 클릭은 X/Y 목표 초안과 마커만 바꾸고 Z는 유지합니다.
실제 이동에는 **목표 좌표 전송** 버튼을 눌러야 합니다.
2D/3D는 같은 객체·드론·목표 상태를 사용합니다.

안전 표시는 Backend의 LAND_OK / HOLD / NO_LAND와 사유입니다.
LAND_OK일 때만 착륙 버튼이 활성화되며 Backend가 다시 검사합니다.
시나리오 변경·통신 지연·데이터 누락·Gazebo 작업 실패는 HOLD입니다.
GAZEBO 영상은 Bridge 하향 MJPEG이며 브라우저 웹캠 START와 분리되어 있습니다.
AI 실시간 추론은 아직 연결하지 않았습니다.

트윈 우측 상단 **⛶ 확대**는 같은 장면을 전체화면으로 확장합니다.
브라우저가 전체화면을 제한하면 컴포넌트 내부 높이를 확장합니다.
**닫기**로 복귀하며 뷰 모드와 목표·객체·기체 상태를 재생성하지 않습니다.

실제 Gazebo 확인 순서: S0에서 이동 및 착륙 허가 → 위험 시나리오별 객체와
NO_LAND 확인 → 8080 직접 착륙 거절 확인 → 2D 클릭 후 전송 전 정지 확인 →
전송 후 X500 이동 확인 → 2D/3D 전환·확대·닫기에서 상태 유지 확인.

## Autoland / 모드 분리

- DEMO: 수동 배터리/고도, browser webcam, 이미지 업로드와 기존 시연 유지.
- GAZEBO: 실제 PX4 읽기 전용 telemetry, Bridge MJPEG/AI overlay, Scenario selector,
  backend Autoland 상태·명령. 위험 시나리오에서도 `자율착륙 시작`을 요청할 수 있다.
- REAL: `VERTIPORT_REAL_BRIDGE_URL`, `VERTIPORT_REAL_BRIDGE_TRANSFORM`,
  `VERTIPORT_REAL_ENABLE_COMMANDS=1`을 별도로 설정한다. Provider는 backend의
  `ext.source == real`만 수락한다. 연결이 없으면 `REAL TELEMETRY DISCONNECTED`, 값은 null.
  `VERTIPORT_JETSON_CAMERA_URL`은 선택적인 Dashboard 표시 URL이며, 실제 AI 입력은
  backend ROS camera 또는 `VERTIPORT_JETSON_CAMERA_SOURCE`로 따로 구성한다.

```bash
export VERTIPORT_BRIDGE_URL=http://127.0.0.1:8080
export VERTIPORT_BRIDGE_ENABLE_COMMANDS=1
export VERTIPORT_BRIDGE_TRANSFORM='{"source_frame":"VERTIPORT_LOCAL_XYZ_UP","target_frame":"GAZEBO_WORLD_ENU","yaw_deg":0,"offset_m":[0,0,0.24]}'
.venv311/bin/streamlit run vertiport_dashboard/app.py --server.port 8501
```

8501의 개발자 도구 링크로 8080 Viewer를 새 탭에서 연다. iframe으로 합치지 않는다.
GAZEBO 위험판단 source 기본값은 Scenario Ground Truth, 패드 위치는 실제 AI이다.
REAL FOD 판단은 항상 AI이며 실측 camera calibration 없이는 착륙을 허용하지 않는다.
상세 backend 계약과 camera frame convention은 `gazebo/docs/INTERFACE.md` 참고.

### Jetson backend + 노트북 관제

Streamlit은 노트북에서만 실행한다. Jetson 설치·카메라·Pixhawk·readiness와 노트북 실행 명령은
[Jetson 배포 문서](../deploy/jetson/README.md)를 따른다.
REAL은 `VERTIPORT_REAL_BRIDGE_URL`(또는 `VERTIPORT_BRIDGE_URL`)에 연결하고
`VERTIPORT_REAL_BRIDGE_TRANSFORM`으로 실측 local frame 변환을 지정한다.
Digital Twin은 기존 JS component에서 직접 `/api/scene`을 기본 10 Hz로 읽는다.
`VERTIPORT_TWIN_HZ`로 1~20 Hz를 지정한다. 2D/3D가 같은 최신 객체/기체 상태를 사용하며
1초 stale 또는 REAL source 불일치 시 위치/객체를 숨긴다. 부가 Streamlit 패널은 1초 갱신이다.
이 직접 폴링은 UI 표시만 담당하며 비행 Safety는 Jetson backend에서 독립 실행된다.
