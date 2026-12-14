# PR #28 RTX 2060 최종 인수 시험

후보 `f080b34a33e33f93369d983e4b722c24b16f2c1e`와 고정 Adapter `3a42bcb`에서 전용 Isaac 5.1.0·Nav2·RMF 및 Common 18개 목적지의 접근 가능성을 시험했다. **최종 FAIL, 머지 보류.** Isaac 물리 시뮬레이션 실제 도착 12/18, 안전 정책 차단 6, 실행 실패 0, 미시험 0.

충전소 기준 시험은 PASS다. Preflight에서 단일 Control·MoveTo·NavigateToPose·Adapter·schedule·relay, Collision Monitor Stop 및 PhysX LiDAR를 확인했다. `charge_B` 이동 중 취소한 뒤 MoveTo 종료와 정차, 예약 해제를 관측했다. E-stop 해제 후 자동 재주행 없이 변위 0.0044 m를 기록했고 새 소환으로 `charge_A`에 복귀했다. L1 종료 로그의 `stop_observed=True`와 종료 후 외부 Nav2/MoveTo action 검색 결과를 확인했다.

호스트와 이미지의 Python은 3.12.3이며 이미지의 RMF 패키지는 Common 잠금과 일치한다. 호스트에서는 Dynamic TF와 AMCL을 수신했다. IPC 격리 조건을 호스트 IPC와 비교하니 같은 로컬 DDS 설정에서 호스트 IPC일 때만 컨테이너가 테스트 메시지를 수신했다. 호스트 IPC와 Nav2 활성화 후 실제 AMCL 정지 갱신으로 충전소 Preflight를 통과했다.

Common 좌표를 그대로 읽고 기존 원형 footprint 판정을 유지했다. 6개 고정 방향 지점은 로봇 중심을 둘 수 있는 위치의 지도 여유가 0.600–0.650 m로 기존 원형 판정에 필요한 0.772 m보다 작다. 현행 NavigateToPose에는 그 위치의 고정 방향 접근을 보장하는 제약이 없으므로 시험용 Live Graph에서도 Control이 거절했다. 재개 지점은 이 여섯 좌표에 대해 기존 안전 기준을 충족하는 경로 또는 고정 방향 접근의 실행 보장 확보 후 해당 목적지만 재시험하는 단계다.

| 목적지 | 판정 | 근거 |
|---|---|---|
| `stock` | BLOCKED | 기존 전 방향 footprint 여유 미달. 고정 방향 접근 보장 없음 (0.650 m < 0.772 m) |
| `stock_wait` | PASS | control_ros_service, 위치 오차 0.032 m, 방향 오차 0.000 rad |
| `tool_rack` | BLOCKED | 기존 전 방향 footprint 여유 미달. 고정 방향 접근 보장 없음 (0.600 m < 0.772 m) |
| `tool_rack_wait` | BLOCKED | 기존 전 방향 footprint 여유 미달. 고정 방향 접근 보장 없음 (0.600 m < 0.772 m) |
| `waste` | BLOCKED | 기존 전 방향 footprint 여유 미달. 고정 방향 접근 보장 없음 (0.600 m < 0.772 m) |
| `waste_wait` | PASS | tablet_rosbridge, 위치 오차 0.045 m, 방향 오차 0.008 rad |
| `lift_1_tray` | BLOCKED | 기존 전 방향 footprint 여유 미달. 고정 방향 접근 보장 없음 (0.600 m < 0.772 m) |
| `lift_1_wait` | PASS | control_ros_service, 위치 오차 0.042 m, 방향 오차 0.000 rad |
| `lift_2_tray` | BLOCKED | 기존 전 방향 footprint 여유 미달. 고정 방향 접근 보장 없음 (0.600 m < 0.772 m) |
| `lift_2_wait` | PASS | tablet_rosbridge, 위치 오차 0.014 m, 방향 오차 0.010 rad |
| `lift_1_park_1` | PASS | tablet_rosbridge, 위치 오차 0.042 m, 방향 오차 0.008 rad |
| `lift_1_park_2` | PASS | tablet_rosbridge, 위치 오차 0.013 m, 방향 오차 0.011 rad |
| `lift_2_park_1` | PASS | control_ros_service, 위치 오차 0.013 m, 방향 오차 0.021 rad |
| `lift_2_park_2` | PASS | control_ros_service, 위치 오차 0.030 m, 방향 오차 0.001 rad |
| `charge_A` | PASS | control_ros_service, 위치 오차 0.051 m, 방향 오차 0.034 rad |
| `charge_B` | PASS | tablet_rosbridge, 위치 오차 0.051 m, 방향 오차 0.024 rad |
| `charge_C` | PASS | tablet_rosbridge, 위치 오차 0.011 m, 방향 오차 0.013 rad |
| `charge_D` | PASS | control_ros_service, 위치 오차 0.041 m, 방향 오차 0.005 rad |

RMF ON에서 실제 태블릿과 동일한 `/robot/summon` rosbridge 호출과 직접 Control 서비스 요청을 사용했다. HTTP `config.json`에 포함된 목적지 좌표를 Common과 비교했다. RMF OFF는 다른 DDS 도메인의 기본 reservations/FSM에서 같은 태블릿 통신 경로로 `stock_wait` Fake 도착을 확인했다. 실물 로봇과 태블릿 브라우저 화면은 NOT TESTED다.

위치와 방향은 map TF의 m와 rad, 소요 시간은 wall monotonic s다. 도착 기준은 위치 0.15 m 미만, 방향 0.15 rad 미만, 활성 goal 없음과 연속 정차 1.5 wall s다. 정차는 최신 TF와 필터링 odometry로 확인했다. 센서 발행 주기는 이번 실행에서 재측정하지 않았다.

## 재현 및 증거

[L1 재현 절차](../../../L1_REPRODUCE.md)에 따라 전용 Isaac·Nav2를 준비하고 `bash tools/l1/gpu-final.sh "$L1_ADAPTER" 141 "$L1_RUNS"`를 실행한다. 연속 시험용 토폴로지 diff와 자동 실행 스크립트는 아래 배치 로그에 있다. 재실행 시 새 run 디렉터리를 만들고 원본 스크립트를 복사한 뒤 그 경로를 첫 번째 인자로 전달한다.

- 충전소 증거 `/tmp/l1-gpu-shared.5hHBHfWr/live-final.WQnTC7Pc`의 `probe.jsonl`, `supervisor.log`, `preflight-sensors.log`, `external-actions.log`.
- 목적지 증거 `/tmp/l1-gpu-destinations.cS2yil1o`의 `destinations.py`, `web.log`, `nav2.log`와 `/tmp/l1-gpu-destinations.cS2yil1o/live-final.99RoanoU`의 `probe.jsonl`, `topology.patch` 및 `live/graph/manifest.json`.
- 실패 비교, 원본 경로와 크기는 [메타데이터](metadata.json)에 있다. 원본은 호스트 `jeong`의 로컬 `/tmp`에 있다. 동일 호스트에서 필요한 실행 폴더를 복사한다.
- [18개 목적지 표](destinations.csv)와 [측정 자료](measurements.json).

로컬 토폴로지의 Live Graph가 GPU에서 시험한 Graph와 바이트 단위로 동일하고 기존 그래프 회귀 2건이 통과했다. 결과는 `/tmp/l1-graph-regression.yVDdsKaQ/session.log`에 있다. 이 결과는 12개 보존본의 근거다. 18개 인수 및 머지 판정은 FAIL이다.

보존 커밋 준비 시 CPU 단위 126건 및 검증 스크립트 문법 검사가 통과했다. 로그는 `/tmp/l1-preservation-cpu.MxY7GAZc/session.log`에 있다. 통합 런처와 공용노트북 GUI 절차는 이번 보존 작업에서 GPU로 재실행하지 않았다.
