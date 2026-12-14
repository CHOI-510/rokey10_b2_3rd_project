# PR #28 머지 후보 검증 · 최종 GPU PENDING

검증 당시 기준은 `2023e6877379b4ff572a3ab6b2c4bfcedbf3b257`와 로컬 수정 5개다. 기존 기본 관제 경로와 Common 기반 단일 robot1 RMF 경계를 검증했다. 최종 후보의 Headless Isaac 실행은 아직 수행하지 않았다.

| 검증 | 결과 | 근거 |
|---|---|---|
| 격리 CPU/Fake `cpu-2023e68.WlPoMuiE` | PASS | 그래프/allowlist, 예약·취소 9건, Control 경유 18개 목적지, 중복 차단, TIME_WAIT 재기동/활성 포트 차단. E-stop 정차 관측 1.5 wall s, Fake 위치 변위 0 m |
| E-stop 경합 `estop.8AosyBub` → `rmf.69ilq1x5` | FAIL → PASS | 장비 잠금 해제 시 E-stop 주입 전후 RMF 발행 1건 → 0건. 수정 후 미발행 요청의 이동 인터락 정리와 백엔드 회귀 9건 PASS |
| 기본 관제 `smoke.MXaoy5Yg` | PASS | 격리 CPU 단위 126건, 기본 reservations/FSM Fake T001 SUCCESS. 기본 경로 smoke는 RMF 발행 직렬화 수정 전 실행 |
| 이전 GPU `2023e68.KM6hiZF7` | PASS | RTX 5080 Laptop, IsaacSim16, robot1, Adapter `3a42bcb`. OFF charge_B, ON charge_A/B/C/D, 취소·정차·이동 예약 해제 및 새 소환 복귀 |
| 이전 Nav2 직접 종료 | FAIL 관측 | RMF OFF에서 FollowPath 실행 중 Nav2 직접 SIGINT 후 SIGSEGV. 크래시 원인은 백트레이스 부재로 미확정. 지원하는 L1 supervisor 정지 당시에는 `stop_observed=True` 관측 |
| 최종 Headless GPU | PENDING | 최종 후보에서 실제 취소·연속 정차·예약 해제·복귀·소유 RMF 종료·외부 Nav2 잔존 확인 예정 |

[실행 메타데이터](metadata.json)와 [측정값](measurements.json)을 보존했다. 측정 시간은 wall monotonic s, 위치는 map m 및 yaw rad다. Fake 위치는 물리 검증 자료가 아니다. 원본과 설정 스냅샷은 IsaacSim16에서만 접근 가능한 Git 제외 경로 `experiments/rmf_l1_validation/log/` 아래 위 run ID로 보존했다. 세 묶음은 각각 약 836 KiB, 436 KiB, 1.8 MiB이며, 접근이 필요하면 IsaacSim16 작업공간에서 해당 폴더를 복사한다. 최종 GPU 측정값과 종료 코드는 아직 없다.

## 재현

후보 checkout과 독립 Adapter 클론을 사용한다. `out`은 새 외부 폴더이고 `adapter`는 클론의 절대경로다. 아래 컨테이너는 host ROS 및 포트와 격리한다.

```bash
docker run --rm --pull never --network none --ipc private \
  --user "$(id -u):$(id -g)" -e HOME=/out -e ROS_HOME=/out/ros-home \
  -e ROS_DOMAIN_ID=177 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e PYTEST_ADDOPTS='-p no:cacheprovider' \
  -v "$PWD:/coop:ro" -v "$adapter:/adapter:ro" -v "$out:/out" \
  --entrypoint bash repair-rmf:jazzy -eo pipefail -c '
    bash /coop/tools/l1/build.sh /adapter /out/build
    source /out/build/install/setup.bash
    export REPAIR_SMOKE_DIR=/out/smoke
    bash /coop/test.sh --smoke
    bash /coop/tools/l1/verify.sh /out/build/install /out/fake
    export PYTHONPATH=/coop/repair_control/test:/coop/repair_control:$PYTHONPATH
    python3 /coop/experiments/issue_026_rmf_backend/run_20261214_l1_merge_candidate/estop-gate.py
  '
```

[데스크탑 Headless 절차](../../../L1_REPRODUCE.md#집-데스크탑-headless-최종-검증--pending)로 최종 GPU 검증을 재현한다. 전체 목적지 실제 접근, 정밀 도킹, wait/park, Live Graph 확장 및 다중 로봇은 후속 PR 범위다. L1 반영 후 L2/L3에서 요청 원장 종료와 E-stop 발행 차단의 통합을 검증한다.
