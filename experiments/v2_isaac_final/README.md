# V2 통합 검증

기준 커밋 `822917c`는 #128 `5030d31`과 #129 `ab71063`를 합쳤다. 확인한 `origin/main`은 `10a1a25`였으며 통합 브랜치에 이미 포함됐다. #129의 스폰 보정은 독립 실행에만 적용된다. 공통 장면에서 A/B 각 4개가 생성됐고 두 정리대의 슬롯 지정과 예약은 슬롯 프로필에서 사용한다.

## 비교 결과

| 시험 | 결과 | Run ID 또는 증거 |
| --- | --- | --- |
| Jazzy 격리 ROS 빌드 | PASS, 12개 패키지 | `run_20261217T040037372163Z_jeong_build_d5be78ae` |
| `./test.sh` | PASS, 286개 | `run_20261217T040041756406Z_jeong_regression_743ba8a9` |
| `python3 tools/layout/check_shop.py` | PASS, 두 PGM의 장면 대비 차이 0칸 | `run_20261217T040115115317Z_jeong_layout_074a56b1` |
| `python3 tools/layout/check_toolbox_slots.py` | PASS, 충돌 형상을 가진 동적 prim 8개 | `run_20261217T040115115268Z_jeong_slots_0cb2d467` |
| robot1 정면 스캔·접근·파지·Pocket 적재·수납 | PASS, Isaac 5.1 / RTX 2060 | `run_20261217T040124330935Z_jeong_robot1_toolbox_716a96f6` |
| robot1 적재 후 `lift_1_tray` 주행 | FAIL, Collision Monitor 발동 후 Nav2 진행 실패 | 동일 실행, `nav_trace.csv`, `scan_trace.csv`, `arm-stopped.yaml`, `final-status.txt` |

물리 재현은 기존 체크포인트와 같은 직접 접근 프로필로 진행했다. 통합 공통 장면, robot1, Fast DDS 도메인 218, 신규 DB, 작업자 보행 OFF 조건이다. 대조 실행에서 A 검출 신뢰도 0.888, 마스크 1231 px, 근접 오차 0.040 m·0.001 rad, PhysX 상승 0.101 m, Pocket 해제 후 기울기 0.2°를 기록했다.

`lift_1_tray` 이동 시작 약 6.7초 뒤 Stop 폴리곤이 연속 발동했다. 이후 28초 구간(호스트 시계, 0.5초 간격)에서 수집한 원본 속도 및 smoother 명령 56개가 모두 0 이외 값을 가졌다. 같은 구간에서 수신한 monitor 출력과 최종 `cmd_vel`은 각각 5개였고 모두 0이었다. Odometry 최대 변위는 약 0.019 m였다. 한 시점의 local costmap은 해상도 0.05 m, 120×120칸, 점유 100 칸 수 0이었다. 따라서 정지 출력이 우선 원인이다. 고정 정지 표본에서 차체 좌표의 반사점 18개가 Stop 폴리곤 안에 있었으며, 팔은 `stowed=true`, 적재는 `tray`였다. 해당 좌표는 Pocket 근처와 겹쳤다. 기존 기록과 이번 시험의 센서 반사체 식별자는 N/A다.

초기 실행은 상속된 다른 워크스페이스의 overlay 때문에 종료 코드 2로 차단됐다. 격리 빌드에서 해결했다. 검사기의 일반 Python과 Isaac 내장 Python에서 `pxr` 가져오기가 실패했으며, 임시 venv에 `usd-core`를 설치해 두 검사를 통과했다. 실패 실행도 같은 로컬 기록에 보존했다.

## 재현과 증거

```bash
./run.sh build
./test.sh
python3 tools/layout/check_shop.py
python3 tools/layout/check_toolbox_slots.py
```

Isaac 기동과 요청은 통합 Draft PR의 실행 명령을 사용한다. 과거 물리 대조는 `--toolbox-direct-approach`를 사용했고, 슬롯 운영 시험은 `--toolbox-slots`를 사용한다. 두 옵션은 상호 배타다.

원시 기록은 호스트 `jeong`의 `/tmp/v2-final.vpb3VR`이다. 해당 PC에서 `runs/<시험>/<Run ID>`로 접근한다. 호스트별 실제 시연에서 물리 센서·프레임 처리 성능 및 화면 캡처는 N/A다.

## 슬롯 운영 경로 비교

| 시험 | 결과 | 증거 |
| --- | --- | --- |
| 변경 전 슬롯 검출 및 고정 정차 | 첫 검출에서 다른 정리대 A 선택. 실행기가 `toolbox_observation_outside_reserved_instance`로 차단. 재검출에서는 A1을 골라 파지 로그를 남겼고, 비교를 위해 Pocket 동작 중 시험을 종료했다. | `run_20261217T040700725419Z_jeong_robot1_slots_ecdbd450` |
| 예약 후보 선택 후 고정 정차 | A1 첫 시도 검출 0.958, 10113 px, 물리 상승 0.101 m. Pocket 상부 `slot_above_failed`, 수납 `home_failed`, 공급 FAIL. | `run_20261217T041039883074Z_jeong_robot1_slot_vision_7e754b74` |
| 슬롯 정면 접근 첫 통합 | 스캔 위치 도착. 슬롯 프로필용 TF 구독이 초기화되지 않아 파지 전 FAIL. | `run_20261217T041559183755Z_jeong_robot1_slot_direct_aad136e1` |
| 슬롯 정면 접근 및 TF 초기화 | A1 파지·Pocket 삽입·수납 PASS. 작업대 주행 FAIL | `run_20261217T041840972423Z_jeong_robot1_slot_direct_tf_5975202a` |

슬롯 모드 Detect는 `toolbox_A:tool_rack_a1`처럼 예약 ID를 전달한다. 촬영 시점의 map TF와 깊이로 공통 슬롯 XY 영역을 투영하고, 영역에 픽셀 과반이 포함되는 동일 클래스 마스크 중 신뢰도가 가장 높은 후보를 쓴다. 영역 여유 0.05 m를 적용한다. 실행기는 기존처럼 관측점이 예약한 물체의 실제 경계 안에 있는지 확인한다.

고정 정차에서 안착 실패를 확인해, Pocket에 성공했던 정면 접근을 슬롯 프로필에서 선택할 수 있게 연결했다. 정면 스캔 위치와 지정 정리대를 관제에서 예약하며, 기존 근접 접근 중 라이다 검사를 적용한다. 슬롯 반납은 기존 `rack_slot:<ID>` 계약을 사용한다.

변경 후 단위 286개와 별도 Fake 관제 공급 스모크를 통과했다. ROS RGB-D 모델 라우팅과 동일 클래스 슬롯 후보 비교 4개도 통과했다. 단계별 실행 종료 코드, 실패 중단, 환경 및 저장 위치는 각 metadata와 호스트 로그에 남겼다.

다중 로봇, robot3 S/L, 전구·오일·워셔액, 범퍼, 차량과 리프트는 P0 통과를 선행 조건으로 둔다. 상태는 NOT TESTED다.
## 재개 지점

도메인 224에서는 A1 상승 0.102 m, Pocket 해제 후 기울기 0.2°, 팔 수납 ACK를 확인했다. 주행 시작 시 적재 중심 오차 0.51 mm에서 약 5.4초 후 16.90 mm로 증가해 15 mm 안착 조건을 넘었다. 오차 시점의 자세 변화는 0.414°였고 적재물은 차체 footprint 안에 있었다. 라이다에 Pocket 방향 반사점 16개가 돌아왔고 Collision Monitor가 정지시켰다. 이후 Nav2는 진행 실패를 반환했다. 작업대 배치·충전소 복귀·회수·반납은 이 비교에서 NOT TESTED다.

도메인 225에서 controller와 smoother의 가감속만 낮춘 대조 `run_20261217T042335625497Z_jeong_robot1_pocket_accel_d4bbafd9`를 시작했다. 새 DB는 `/tmp/v2-final.vpb3VR/pocket-comparison.db`이며 설정 스냅샷은 동일 Run의 `config/nav2-pocket-comparison.yaml`에 있다. 안착 판정, footprint, Collision Monitor는 그대로 적용한다. 공급 및 충전소 복귀 확인 후 자동 회수 요청을 보내는 계정 내 실험 스크립트는 호스트의 `/tmp/v2-final.vpb3VR/slot_cycle.py`다.

## PC별 P0 실행

모든 PC는 `integration/v2-isaac-final`의 동일 커밋을 체크아웃한다. 기존 ROS 워크스페이스를 source하지 않은 새 셸에서 실행한다. PC마다 독립 빌드를 생성하고, 후속 명령을 같은 환경에서 실행한다.

```bash
export REPAIR_BUILD_DIR="$(mktemp -d /tmp/v2-final-build.XXXXXX)"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_whitelist.xml"
export ROS_DOMAIN_ID=222
./run.sh build
```

GPU A에서 Isaac Sim 5.1, 비전 실행 PC에서 A/B와 소매 모델 설치 경로를 설정한다. 아래는 RTX 2060 검증 호스트 경로다.

```bash
export ISAAC_DIR="$HOME/isaacsim-5.1.0"
export REPAIR_TOOLBOX_WEIGHTS="$HOME/toolbox_AB_seg_v2_best.pt"
export REPAIR_RETAIL_WEIGHTS="$HOME/retail_3cls_seg_v2_best.pt"
export PYTHONPATH="$HOME/pr51_vision_venv/lib/python3.12/site-packages"
```

단일 GPU PC에서 전체를 실행한다.

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
demo_dir=$(mktemp -d /tmp/v2-final-demo.XXXXXX)
./run.sh system --robots 1 --domain 222 --headless --no-worker-walk --no-cctv --no-gui --no-web \
  --tray-profile pocket --toolbox-slots --toolbox-direct-approach --apply-demo-inventory --db-path "$demo_dir/demo.db"
```

3대 분산 배치는 현재 물리 검증 범위 밖이다. 팀 유선 Fast DDS 설정을 사용하며 각 PC에서 `LOCALHOST` 제한을 해제한다. GPU A는 Isaac·주행·팔, GPU B는 비전, Ops PC는 관제와 DB 역할이다.

```bash
# GPU A
unset ROS_AUTOMATIC_DISCOVERY_RANGE
./run.sh system --layout three --host gpu_a --robots 1 --domain 222 --headless --no-worker-walk --no-cctv \
  --tray-profile pocket --toolbox-slots --toolbox-direct-approach

# GPU B
unset ROS_AUTOMATIC_DISCOVERY_RANGE
./run.sh system --layout three --host gpu_b --robots 1 --domain 222 \
  --tray-profile pocket --toolbox-slots --toolbox-direct-approach

# Ops PC
unset ROS_AUTOMATIC_DISCOVERY_RANGE
demo_dir=$(mktemp -d /tmp/v2-final-demo.XXXXXX)
./run.sh system --layout three --host ops --robots 1 --domain 222 --no-gui --no-web \
  --tray-profile pocket --toolbox-slots --toolbox-direct-approach --apply-demo-inventory --db-path "$demo_dir/demo.db"
```

제어 셸에 같은 도메인과 빌드 환경을 설정한 뒤 robot1이 `CHARGING` 상태에서 A를 요청한다. 공급 SUCCESS와 복귀 확인 후 정리를 요청한다.

```bash
source /opt/ros/jazzy/setup.bash
source "$REPAIR_BUILD_DIR/install/local_setup.bash"
ros2 run repair_control cli status
ros2 run repair_control cli request toolbox_A --workplace lift_1 --robots robot1
ros2 run repair_control cli status
ros2 run repair_control cli ops CLEANUP --workplace lift_1 --robots robot1
ros2 run repair_control cli status
python3 - "$demo_dir/demo.db" <<'PY'
import sqlite3
import sys

with sqlite3.connect(f'file:{sys.argv[1]}?mode=ro', uri=True) as db:
    print(db.execute("SELECT item, count FROM inventory WHERE item IN ('toolbox_A', 'toolbox_B')").fetchall())
    print("reservations:", db.execute("SELECT COUNT(*) FROM toolbox_reservations").fetchone()[0])
PY
```

완료 기준은 두 작업 SUCCESS, robot1 충전소 복귀, 재고 A/B 각 4개, 예약 0개다.

## 물리 디버깅 종료 체크포인트

도메인 225에서 가속도를 전체 경로에 적용하면 빈 차체가 충전소 인접 Stop 영역에서 멈췄다. 도메인 226에서 스캔 이후 smoother 가감속만 줄인 비교에서도 Pocket 안착 후 주행 중 중심 오차 15.30 mm와 Stop 반사 17개를 확인했다. 같은 표본에서 차체에 투영한 물체 외곽 변화는 1 mm 미만이었다.

월드 축별 메시 중앙값은 회전 불변이 아니므로, 적재 위치를 Pocket 좌표계에 기록한 강체 원점과 비교하도록 수정했다. 이동 15 mm·회전 5°·팔 수납·외곽 검증을 적용한다. 라이다 및 강체 판정 단위 시험 7개는 PASS다. 도메인 227 물리 확인은 작업 방향 전환으로 중단했다. 변경 적용 후 작업대 주행, 배치, 충전소 복귀, 회수·반납과 최종 재고·예약은 NOT TESTED다. 기존 적재 주행 FAIL 기록은 유지한다.

#114의 빈 슬롯 스캔과 배치 계획은 기존 V2 `worker_tray_scan.py`, `worker_tray_layout.py`, `WorkerTrayPlace`에 연결돼 있다. #111의 사선 관측과 Pocket 재파지는 V2의 workbench Detect 및 ArmTask 경로를 사용한다. 독립 실험의 차체 순간이동 단계는 운영 경로에 적용하지 않았다. P1 이관은 이 물리 시험과 독립으로 계속한다.
