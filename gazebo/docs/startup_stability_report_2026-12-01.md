# Startup 안정화 검증 — 2026-12-01

기존 변경과 index를 보존했다. commit/push/merge 및 파일 복원을 실행하지 않았다.

## 원인과 수정

1. **Root cause:** tmux-only 종료 후 프로젝트 Gazebo 서버가 남고, 기존 startup은 잔존 Gazebo를 검사하지 않은 채 같은 world/기본 transport partition으로 새 서버를 시작했다. PX4 `GZBridge::clockCallback`은 수신한 simulation time으로 내부 CLOCK_MONOTONIC을 갱신하므로 두 clock 발행자의 시간이 섞인다. 비행하지 않는 SITL에 두 번째 동일 world를 실행해 12초 동안 clock 역행 2,244회와 IMU timestamp 오류 58회를 직접 재현했다. 실제 PX4 오류 예: `previous timestamp_sample: 64160000` → `timestamp_sample: 280000`. 과거 원본 전체 로그는 없어 과거 모든 disconnect가 동일 원인이었다고 단정하지 않는다. 당시 startup은 DDS 수신/health 없이 성공 반환해 장애를 감추기도 했다.
2. **NVML:** `torch.cuda.is_available() == False`, device count 0. Landing Pad/FOD 모두 실제 추론 성공 후 `device=cpu`를 로그로 확인했다. NVML/CUDA 사용 불가와 Gazebo clock 충돌은 별개다. 패키지는 재설치하지 않았다.
3. **순서:** 소유 프로세스 정리 → 고유 partition의 Gazebo → 소유 PID·scene 본문·clock 증가 → Agent → PX4 standalone → DDS connected → 실제 위치/상태 연속 수신 → ROS backend → HTTP health. `make px4_sitl`과 별도 world 실행을 겹치지 않는다. 현재 `PX4_GZ_STANDALONE=1` 구조를 유지했다.
4. **Cleanup:** UID, 실행 token, PID/starttime을 확인한다. TERM 후 최대 5초 대기, KILL 후 최대 3초 재검사한다. 이전 버전 프로세스는 프로젝트 REPO/WORLD_FILE/TMUX 환경이 모두 일치해야 한다. tmux 서버는 제외하며 session도 기록된 token이 맞을 때만 종료한다. lifecycle lock, 다른 PX4/Agent·포트 충돌 검사를 추가했다. stale timeout은 늘리지 않았다.

Commander의 sim connected 조건은 local-position callback의 monotonic 수신 나이가 1초 미만인 것이다. telemetry bridge는 새 callback 때만 샘플을 발행하며 실제 수신 wall time과 health의 monotonic receipt age를 사용한다. PX4 microseconds를 wall time으로 오인하는 원인은 확인되지 않았다. REAL의 추가 freshness/readiness 조건도 유지했다.

## 실제 runtime 결과

| 요청 항목 | 결과 |
|---|---|
| 5. Gazebo instance | 매 실행 1개 |
| 6. PX4 instance | 매 실행 1개; x500_mono_cam_down_0도 scene에서 1개 |
| 7. Agent | 1개, client connected, timesync converged; 실행당 establish_session 1회 |
| DDS 설정 | UDP 127.0.0.1:8888, namespace 없음, key 1/session 0x81; 현재 ROS와 PX4 domain 모두 30. 미지정 기본값은 0 |
| 8. vehicle_status | 실제 `/fmu/out/vehicle_status_v1` 연속 수신 |
| 9. vehicle_local_position | 실제 `/fmu/out/vehicle_local_position_v1` 연속 수신 |
| 10. 주파수 | startup 위치 약 50 Hz, 상태 약 1.98 Hz; 최종 추가 probe는 각각 44.97/1.76 Hz. Bridge 20.00 Hz; Twin 9.995 Hz, AI 4.895 Hz |
| 11. health | status=ok, simulation_ready=true; telemetry/px4/commander/world/camera/perception 모두 ok. 미사용 decision=false는 차단하지 않음 |
| 12. 재시작 | 3/3 통과. 첫 종료는 tmux kill-session으로 잔존 재현 후 다음 startup 정리; 두 번째는 --kill 사용. 각 실행 health 20회 관찰 |
| 13. IMU 오류 | 정상 세 실행 및 최종 비행에서 0회. 의도적 충돌 재현 로그와 분리 |
| 14. Commander loop | 정상 실행 px4 connection lost 0회. 초기 None→DISCONNECTED→IDLE는 구독 초기 연결 과정 |
| 15. CLEAR | 실제 요청→PAD_DETECTED→APPROACH_PAD→ALIGN_PAD→DESCEND→TOUCHDOWN. 0.2초 API 샘플이므로 짧은 SAFETY_CHECK 상태 자체는 trace에 포착되지 않음 |
| 16. 착지/disarm | TOUCHDOWN 확인, 실제 PX4 armed=false 확인 |
| 17. FOD | S3_fod → NO_LAND/HOLD; S3 시작~다음 시나리오 로그 구간 LAND 명령 0건. 사람/차량/혼합도 HOLD |
| 18. 테스트 | backend 108 passed (기존 103 + 신규 5), Dashboard 11 passed; REAL/HTTP/E2E fake ROS 통합 통과; colcon build, Python compile, bash syntax, git diff --check 통과 |

신규 자동 검증은 소유 프로세스 구분, PID 재사용 보호, TERM 무시 프로세스의 KILL 및 다른 프로세스 보존, stale/replay/backwards telemetry 거부, 소유 PID 및 실제 scene 응답 확인이다. colcon의 기존 setuptools tests_require 경고는 남아 있다. 실제 Jetson/Pixhawk 하드웨어 검증은 수행하지 않았다.

## 변경 파일 및 증거

19. 이번 수정: `scripts/run_sim.sh`, `scripts/sim_lifecycle.py`(신규), `scripts/sim_readiness.py`(신규), `scripts/validate_autoland.py`(출력 경로 선택), `ros2_ws/src/vertiport_sim/vertiport_sim/perception_yolo.py`(실제 추론 장치 로그), `ros2_ws/src/vertiport_sim/test/test_sim_lifecycle.py`(신규), `README.md`, 아래 검증 결과 및 본 보고서. 기존 `sim_component.sh`, REAL/Jetson, Dashboard 변경은 보존했다.

- [clock 충돌 재현](startup_clock_collision_2026-12-01.json)
- [3회 재시작](startup_restart_validation_2026-12-01.json)
- [실제 비행 결과](startup_flight_validation_2026-12-01.json)
- 현재 실행 로그: `/home/leedaeun/Daeun-sWorld/gazebo/logs/6743dba021d34984bef39532e0c1df45`

현재 세 번째 실행의 tmux `vp`와 backend는 실행 중이며 기체는 disarmed 상태다.

20. `git status --short --branch --untracked-files=all`:

```text
## feature/dashboard-safety-integration...origin/feature/dashboard-safety-integration [ahead 1]
 M .gitignore
 M gazebo/README.md
 M gazebo/docs/INTERFACE.md
 M gazebo/ros2_ws/src/vertiport_sim/launch/sim.launch.py
 M gazebo/ros2_ws/src/vertiport_sim/vertiport_sim/http_bridge.py
 M gazebo/ros2_ws/src/vertiport_sim/vertiport_sim/jetson_camera.py
 M gazebo/ros2_ws/src/vertiport_sim/vertiport_sim/perception_core.py
 M gazebo/ros2_ws/src/vertiport_sim/vertiport_sim/perception_yolo.py
 M gazebo/ros2_ws/src/vertiport_sim/vertiport_sim/px4_io.py
 M gazebo/scripts/run_sim.sh
 M vertiport_dashboard/README.md
 M vertiport_dashboard/app.py
 M vertiport_dashboard/map_component/index.html
 M vertiport_dashboard/telemetry_provider.py
 M vertiport_dashboard/test_mode_ui.py
?? deploy/jetson/README.md
?? deploy/jetson/check_env.py
?? deploy/jetson/check_env.sh
?? deploy/jetson/common.sh
?? deploy/jetson/env.example
?? deploy/jetson/install.sh
?? deploy/jetson/onboard_config.py
?? deploy/jetson/real_camera.example.yaml
?? deploy/jetson/run_onboard.sh
?? gazebo/docs/startup_clock_collision_2026-12-01.json
?? gazebo/docs/startup_flight_validation_2026-12-01.json
?? gazebo/docs/startup_onboard_validation_2026-12-01.json
?? gazebo/docs/startup_restart_validation_2026-12-01.json
?? gazebo/docs/startup_stability_report_2026-12-01.md
?? gazebo/ros2_ws/src/vertiport_sim/test/real_fake_ros.py
?? gazebo/ros2_ws/src/vertiport_sim/test/test_real_deployment.py
?? gazebo/ros2_ws/src/vertiport_sim/test/test_sim_lifecycle.py
?? gazebo/ros2_ws/src/vertiport_sim/vertiport_sim/inference_backend.py
?? gazebo/ros2_ws/src/vertiport_sim/vertiport_sim/real_config.py
?? gazebo/ros2_ws/src/vertiport_sim/vertiport_sim/real_readiness.py
?? gazebo/scripts/sim_component.sh
?? gazebo/scripts/sim_lifecycle.py
?? gazebo/scripts/sim_readiness.py
?? gazebo/scripts/validate_autoland.py
?? gazebo/sim.env.example
?? vertiport_dashboard/map_component/live.js
?? vertiport_dashboard/map_component/test_live.cjs
```

21. `git diff --stat` (tracked 파일만; 이전 작업 변경 포함):

```text
 .gitignore                                         |   6 ++
 gazebo/README.md                                   |  66 ++++++++-----
 gazebo/docs/INTERFACE.md                           |  32 +++++-
 .../ros2_ws/src/vertiport_sim/launch/sim.launch.py |   9 +-
 .../src/vertiport_sim/vertiport_sim/http_bridge.py |  38 +++++--
 .../vertiport_sim/vertiport_sim/jetson_camera.py   |  40 ++++++--
 .../vertiport_sim/vertiport_sim/perception_core.py |   2 +-
 .../vertiport_sim/vertiport_sim/perception_yolo.py |  51 +++++-----
 .../src/vertiport_sim/vertiport_sim/px4_io.py      |  11 ++-
 gazebo/scripts/run_sim.sh                          | 110 +++++++--------------
 vertiport_dashboard/README.md                      |  11 +++
 vertiport_dashboard/app.py                         |  31 ++++--
 vertiport_dashboard/map_component/index.html       |  47 ++++++++-
 vertiport_dashboard/telemetry_provider.py          |   5 +-
 vertiport_dashboard/test_mode_ui.py                |  25 +++++
 15 files changed, 319 insertions(+), 165 deletions(-)
```

22. `git diff --cached --stat`:

```text
(empty; staging 변경 없음)
```
