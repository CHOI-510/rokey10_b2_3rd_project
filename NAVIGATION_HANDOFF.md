# V2 주행 인수인계

브랜치는 `integration/v2-navigation`, 통합 기준은 `6c3f990`이다. 운영 진입점은 `repair_bringup up.launch.py`이며 PC A 단독 실행과 로봇 단독 실행은 각각 `pc_a.launch.py`, `robot.launch.py`를 사용한다.

## 통합 내용

| 작업 | 변경 |
| --- | --- |
| #113 전용 회피 | `isolated_local_escape:=true`일 때 robot1 네임스페이스에 `escape_collision_monitor`와 전용 lifecycle manager를 추가한다. 일반 Collision Monitor의 Stop 상태는 `collision_monitor_state`, 전용 상태는 `escape_collision_monitor_state`를 사용한다. 두 모니터 모두 상대 `tf`, `tf_static`, `scan`을 사용한다. |
| #117 전방 D455 | `4123436`의 검출기를 [repair_navigation_vision](robotics/repair_navigation_vision/README.md) 패키지로 이관했다. 로봇별 전방 RGB를 받아 YOLO11n COCO 사람 0과 자동차 2의 `nav_cam/detections`, 표시용 `nav_cam/annotated`를 발행한다. 가중치는 외부에서 공급한다. |
| #119 · #120 보조 감속 | 두 원격 브랜치의 트리 차이는 실험 README 두 파일뿐이다. 공통 구현에서 RGB-D 투영과 감속 정책을 한 번 이관했다. 물체 점의 몸체 외곽 거리가 1.5 m 이내면 명령을 50%로 축소하며, 탐지 소실이나 데이터 만료 후 점진적으로 원래 배율로 복귀한다. 기존 고정 D455 복원과 RGB 설정에 같은 렌더 제품의 깊이·카메라 보정 및 optical TF를 추가했다. |

일반 주행은 `cmd_vel_smoothed → cmd_vel_monitored → Drive Gate → cmd_vel`을 사용한다. 회피 시에는 `cmd_vel_escape → cmd_vel_escape_monitored → Drive Gate → cmd_vel`을 사용하며, 활성 MoveTo와 유효한 회피 명령 허가가 필요하다. 게이트가 모니터 출력 원본을 검증한 뒤 감속을 적용하므로 회피 허가 비교, 영점 정지, 상태 감시 및 센서 결함 래치가 유지된다. MoveTo 취소·제어권 인계와 IMU, wheel, EKF, TF 신선도 검사는 기존 구현을 그대로 사용한다.

공구상자 검출 후 수납 확인, 직접 접근의 스캔 위치·예약 검사와 `~/toolbox_drive` 배타 제어권 인계를 유지했다. 비전 감속은 게이트가 전달하는 일반·회피 속도에 적용된다. 공구상자 직접 접근은 기존 전용 경로를 사용한다.

## 활성화 인자

| ROS launch 인자 | 기본값과 조건 |
| --- | --- |
| `sensor_odom` | `false`. `true`면 실제 Nav2, `use_sim_time:=true`, 검증된 `wheel_kinematics_file`이 필요하다. Isaac에는 `--sensor-odom --sensor-config <검증 YAML>`이 필요하다. 빈 기본 wheel 행렬은 launch에서 거부한다. |
| `isolated_local_escape` | `false`. 독립 장면의 `robots:=robot1 sensor_odom:=true`에서만 사용한다. robot 단독 launch에서는 `ns:=robot1`이다. 팔과 적재물을 포함한 수납 상태의 전체 외곽을 `isolated_escape_body_bounds:='[xmin,ymin,xmax,ymax]'`로 m 단위로 제공한다. 기존 시험용 장면의 측정값은 운용 장면에 자동 적용되지 않는다. 여러 로봇의 회피 구간을 중재하는 설정은 이 기능의 범위 밖이다. |
| `forward_vision` | `false`. 켜면 Nav2를 맡은 PC에서 로봇별 검출기를 실행한다. Isaac 자동 실행 시 `--nav-camera`를 추가한다. |
| `vision_slowdown` | `false`. `forward_vision:=true` 필요. Isaac 자동 실행 시 RGB·깊이·보정·TF를 함께 켜는 `--nav-camera-depth`를 사용한다. |
| `nav_vision_weights` | 로컬 체크포인트 경로. 생략 시 `REPAIR_NAV_VISION_WEIGHTS`, 그다음 패키지 기본 모델 경로 순으로 사용한다. 모델 SHA-256과 배치 위치는 [모델 안내](robotics/repair_navigation_vision/models/README.md)에 있다. 검출기 PC의 ROS Python에 Ultralytics와 PyTorch가 필요하다. |

### 운영 명령 예시

Jazzy 및 현재 저장소를 빌드한 ROS overlay를 소싱한 환경의 예시다. 각 파일 경로는 해당 장면에서 검증한 절대 경로로 설정한다. 다중 PC 배치에서는 같은 로봇 목록과 기능 인자를 사용한다.

```bash
ros2 launch repair_bringup up.launch.py layout:=two host:=gpu_a robots:=robot1 \
  sensor_odom:=true wheel_kinematics_file:="$WHEEL_CONFIG" \
  forward_vision:=true vision_slowdown:=true nav_vision_weights:="$NAV_YOLO_WEIGHTS" \
  isaac_args:="--environment unified --play-on-start --sensor-config '$SENSOR_CONFIG'"
```

격리 회피 검증 시 위 명령에 `isolated_local_escape:=true isolated_escape_body_bounds:="$VERIFIED_STOWED_BOUNDS"`를 추가한다. `robot.launch.py`와 `pc_a.launch.py`는 ROS 노드를 관리하므로 별도 Isaac 명령에 `--sensor-odom --sensor-config "$SENSOR_CONFIG" --nav-camera-depth`를 지정한다. `up.launch.py isaac:=false`도 같은 방식이다. 검출만 실행할 경우 `forward_vision:=true`와 별도 Isaac의 `--nav-camera`를 사용한다. 두 카메라 인자 모두 렌더링이 필요하다.

## 검증과 증거

- 기존 36개 성공 기록은 [기존 회피 보고서](experiments/local_escape/run_20261216T163426952716Z_jeong-xps_local_escape_97fcf944/report.md)에 보존했다. 이번 변경 검증 범위에서 제외했다.
- Jazzy에서 패키지 4개를 빌드하고 변경 경로 테스트 9개를 통과했다. 설치된 launch 3종의 인자와 검출기 가중치 누락 오류를 확인했다. 별도 DDS 실행에서 실제 전용 Collision Monitor가 Active로 전환됐고 전용 속도·상태 및 scan·TF 토픽을 확인했다. 모의 명령 0.40 → 0.20 m/s 및 회피 0.10 → 0.05 m/s, 정지 0 m/s 유지와 센서 만료 시 차단을 확인했다. 실제 로봇에서 측정한 속도는 N/A다.
- #117의 학습·검출 결과는 [이관된 기존 실험](experiments/nav_d455_yolo11n/README.md)에 있다. #119 · #120의 기존 기록은 1.130 m에서 0.40 → 0.20 m/s 명령과 0.52초 후 EKF 0.159 m/s를 보고했다. 이번 실행에서 물리 검증을 반복하지 않았다.
- Isaac, 학습 가중치를 사용한 추론, 실제 RGB-D/TF 동기화, 제동·회피 거리, 실제 주행과 현장 수납 외곽은 이번 실행에서 **NOT TESTED**다.
- [실행별 결과와 재현 절차](experiments/v2_navigation_launch/README.md)에 Run ID와 원본 증거 위치를 기록했다. 커밋·Push·PR은 사용자에게 인계한다.

## #113 정차 보정과 전용 파라미터 선택

`./run.sh system`에서 다음 인자를 선택할 수 있다. 생략 시 기존 baseline 설정을 사용한다.

| 인자 | 적용 대상 |
| --- | --- |
| `--scan-refine` | MoveTo의 LiDAR 지도 정합을 켠다. |
| `--terminal-recovery` | MoveTo의 정차 실패 복구를 켠다. 센서 모드와 `--scan-refine`이 필요하다. 생략 시 MoveTo YAML의 값을 유지하며 기본값은 꺼짐이다. |
| `--nav2-params-file FILE` | 지정 Nav2 YAML을 사용한다. `--nav-profile`보다 우선한다. 운영 지도, AMCL 시작 위치 및 Drive Gate 토픽 연결은 launch가 적용한다. 사용자 YAML도 일반 LiDAR Stop, 양수의 센서 타임아웃, 상대 `scan`과 비스탬프 `cmd_vel_smoothed` 연결을 유지해야 한다. |
| `--move-to-params-file FILE` | 지정 MoveTo ROS 파라미터 YAML을 읽는다. `/robot1/move_to_server` 등 실제 노드명에 맞춰야 한다. 센서 모드, Drive Gate 및 명시한 실행 옵션은 launch 설정이 우선한다. |

`anticipatory`는 V2 기본 Nav2 파일에 10 m 로컬 창, MPPI 64스텝(3.2 s), 인플레이션 0.85 m와 공통 속도·정지 설정을 적용한다. #113 원본 최종 시험은 별도 Nav2 YAML에서 6 m 로컬 창, MPPI 48스텝(2.4 s), 인플레이션 1.0 m 및 스캔 장애물 최소 거리 0.15 m를 사용했고 MoveTo의 스캔 보정·복구·격리 회피를 별도로 켰다. `anticipatory` 선택만으로 이 옵션들은 활성화되지 않는다.

현장 시험에는 최신 Pocket 장면의 footprint, 수납 외곽, 스캔 참조면 및 충돌 모니터 정지·센서 제한을 검증한 파일을 지정한다. 원본 시험 파일과 실측 외곽은 자동 선택되지 않는다.

```bash
./run.sh system --robots 1 --domain 141 --headless --tray-profile pocket \
  --sensor-config "${SENSOR_CONFIG:?set verified sensor YAML}" \
  --wheel-kinematics-file "${WHEEL_CONFIG:?set verified wheel YAML}" \
  --scan-refine --terminal-recovery \
  --nav2-params-file "${NAV2_PARAMS:?set verified Nav2 YAML}" \
  --move-to-params-file "${MOVE_TO_PARAMS:?set verified MoveTo YAML}"
```

[인자 전달 실험](experiments/v2_scan_args/README.md)에서 기본·선택 실행과 LiDAR 소스 타임아웃 가드 3건이 통과했다.
