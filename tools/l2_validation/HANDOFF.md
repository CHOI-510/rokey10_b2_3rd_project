# A04 L2 다중 로봇 검증 인계

이 도구는 관측과 판정 전용이다. 이번 작업은 `62f84bf`에서 시작했고, 기존 L1 판정기와 협동3·A02 작업 트리에는 변경을 가하지 않았다. CPU/Fake와 A02 저장 증거를 검증했다. GPU와 Isaac 실증은 별도 승인 세션에서 진행한다.

GPU 측 L1 상태는 사용자 전달 기준이다. 위치·yaw 실증을 관측했고 `a130cd0`에 booking–UUID 수집 수정이 있다. 세 번째 Isaac 실증의 이동·동일 booking 취소·정지·예약 유지가 PASS였다. charge_A 복귀는 Nav2 도착 후 MoveTo의 최종 자세 timeout으로 ABORTED였다. 이 결과는 L2 기록과 별도로 보존한다.

## 라이브 실행

A02의 다중 로봇 adapter, 해당 협동3 checkout으로 빌드한 Jazzy install 및 RMF Schedule이 필요하다. 이 저장소의 L1 단일 로봇 adapter를 L2 프로듀서로 사용하면 두 번째 로봇의 게이트는 미확인이다. recorder에는 Jazzy `rclpy`, `repair_interfaces`, `rmf_traffic_msgs`, `rmf_task_msgs`, TF 및 Uvicorn/wsproto가 필요하다. 절대 경로를 사용하고 셸 사이에 동일 도메인·loopback 설정을 전달한다.

```bash
evidence_parent=$(mktemp -d /tmp/a04-l2-session.XXXXXXXX)
run_dir="$evidence_parent/record"
source tools/l2_validation/env.sh "$run_dir" "$L2_INSTALL"
python3 tools/l2_validation/run.py live "$run_dir" \
  --robot robot1="$ROBOT1_RADIUS_M" --robot robot2="$ROBOT2_RADIUS_M" \
  --level L1 --clearance "$CLEARANCE_M" --max-gap 0.25 --seconds 120 \
  --require negotiation yield replan cancel --reservation "$RESERVATION_ID"
```

1. 양쪽 robot 좌표가 같은 L1 map에 있고, radius와 clearance가 검토된 세션에서 recorder를 먼저 실행한다. `server_uri.txt`를 해당 새 adapter의 `server_uri`로 사용한다. 로컬 컨테이너에서 실행하면 recorder와 스택이 같은 격리 네트워크 및 루프백을 사용해야 한다. 여러 실행 단위가 같은 ROS 네트워크를 사용하면 `L2_LOCK_DIR`도 공유한다.
2. recorder가 구독한 뒤 전용 Schedule, 로봇 센서, Action 서버 및 adapter를 준비한다. `preflight.json`의 동일 run ID 및 최근 `observed_ns`를 확인한다. 각 로봇의 RMF participant, MoveTo 서버, single /clock 기반 전진 TF/filtered odom, L1 idle fleet pose 갱신과 direct-task commission을 독립적으로 검사한다. active booking이 없는 두 fleet 표본이 필요하다. `preflight.json`은 첫 Action이 확인되면 새 작업 준비 표시를 종료한다.
3. 별도 승인된 운영 경로가 실행을 소유한다. recorder는 명령이나 Action goal을 보내지 않는다. A02의 `Negotiation*`, `Itinerary*`, native wait와 `RMF_PLANNED_WAIT/RESUME`, adapter의 `GOAL_ACCEPTED`, `ACTION_RESULT`, `REPLAN_RESUME` 및 Action status를 수집한다. 필요한 시나리오만 `--require`에 지정할 수 있다. 모든 실행은 preflight, Action 상관관계, 최소 거리 및 기록 종료를 검사한다.
4. 취소 시험의 관제 관측기는 필요한 모든 `--reservation` ID에 대해 `/l2_validation/reservations`에 `std_msgs/msg/String` JSON을 게시한다. 필드는 `run_id`, `robot`, `booking`, `uuid`, `reservation`, `held`(boolean), `sample_id`(해당 예약의 증가하는 정수)다. 관제 소유권의 실제 스냅샷을 사용한다. 취소 전부터 `--max-gap` 이하 간격으로 유지 표본을 보내고 소유권 해제도 기록한다. recorder는 동일 booking의 API 요청·성공 응답, RMF와 MoveTo 종결, fresh TF/odom 정지 창, 유효한 예약 유지와 해제 순서를 연결한다. 소유권 스냅샷을 내보내지 않는 현재 A02 fixture에서는 해제를 판정할 수 없다.
5. 지정 시간이 끝나면 `REPORT.md`, `report.json`, `manifest.json`, `events.jsonl`을 함께 보존한다. 종료 코드는 PASS 0, FAIL 1, UNVERIFIED 2다. 같은 디렉터리를 다시 쓰지 않는다. 보고서 재생성에는 `judge RUN_DIR --output NEW_REPORT_DIR`를 사용한다.

분리는 Action 시작부터 종결 또는 취소 예약 해제까지의 공통 좌표에서 보간한 중심 간 최소 거리다. 임계값은 두 footprint 반경과 추가 clearance의 합이다. 표본 gap, stale 센서 또는 기록 경계가 구간을 덮지 못하면 분리 PASS를 보류한다. 보간은 표본 사이의 경로 추정이므로 실제 접촉 여부는 별도 관측에 의존한다.

## CPU/Fake 회귀 및 저장 증거 재생

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider \
  tools/l2_validation/test_l2.py
# 격리 Jazzy/RMF 컨테이너 및 전용 overlay에서
L2_FAKE_ROS=1 python3 -m pytest -q -p no:cacheprovider \
  tools/l2_validation/test_l2.py tools/l2_validation/test_live.py

python3 tools/l2_validation/run.py import-a02 "$NEW_REPORT_DIR" \
  --source "$A02_EVIDENCE/l2/moving-replan" \
  --robot robot1=0.67 --robot robot2=0.67 --clearance 0.1 \
  --require negotiation replan
```

A02 입력은 한 실행의 `launch.log`, `observations.json`, `result.json`이다. 도구가 입력 해시를 남기고 관측 시각 및 Action UUID를 같은 실행과 대조한다. AMCL 저장 표본으로 간격을 재생할 수 있다. 당시 라이브 TF/odom preflight나 관제 예약 이력이 빠진 경우 종합 결과는 UNVERIFIED다.
