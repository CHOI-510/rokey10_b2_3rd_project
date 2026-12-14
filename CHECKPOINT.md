# PR #43 순차 통합

- A WIP. 기준 origin/main `b2df5fbe2a16b09c064cbda2b2e7f84b70bed295`, 읽기 전용 #43 `4efe26ad84e1b498e2c009f598fec90aa0d95070`.
- 첫 변경은 `repair_common/config/{locations,inventory}.yaml` 및 `repair_common/repair_common/names.py`의 신규 품목 ID와 반납 계약이다. 시험 자산 검증 전 초기 재고는 0이다.
- GPU PENDING. 초기 점검에서 RTX 2060 12,288 MiB에 RMF 공동 시험 Isaac 5.1.0 프로세스가 실행 중이었다. 호스트 ROS Jazzy.
- 작업 위치 `/home/eunjeong/rmf_sprint_A/pr43-integration`. A Base는 main이며 C → B → D는 직전 단계 브랜치를 Base로 사용한다. PM 순차 병합 후 후속 Base 변경 및 diff 재검토가 필요하다.
- A PARTIAL. `run_sim.py --environment unified`로 시험 품목 5개와 공구세트·화물 구획 트레이를 세션 레이어에 추가한다. 기본 모드는 legacy다. `spawn.py`, `unified_env.py`, `sim_config.yaml` 변경. #41 도구 배치는 공통 경로에서 한 번 실행한다.
- CPU 관제·재고 회귀 107 PASS. 첫 실행은 전체 재고 기대값 4건 FAIL, 다음 실행에서 신규 품목 0개도 함께 확인했다. OpenUSD 1대 시험 PASS (강체 5, 트레이 충돌체 6, 배치 프레임 2, 물리 스텝 0).
- Run ID 및 로그 (이 호스트에서만 접근 가능, `/home/eunjeong/rmf_sprint_A/pr43-runs` 아래 실험명/Run ID/logs/stdout-stderr.log)
  - `run_20261214T122646309131Z_jeong_pr43_a_catalog_dc05f591` FAIL, 17.19 s wall
  - `run_20261214T122736519554Z_jeong_pr43_a_catalog_9dd015e1` PASS, 16.79 s wall
  - `run_20261214T122849770421Z_jeong_pr43_a_environment_1b14d8c5` PASS, `python experiments/pr43_a_environment/verify_stage.py` (usd-core, PyYAML, numpy)
- GPU 재현 (GPU가 비어 있고 격리 도메인 예약 후): `export ROS_HOME="$(mktemp -d)"`, `ISAAC_DIR="$HOME/isaacsim-5.1.0" ISAAC_LOG_PATH="$ROS_HOME/isaac.log" ROS_DOMAIN_ID="$PR43_TEST_DOMAIN" isaacpjt/repair_shop/run_isaac.sh --headless --robots robot1 --play-on-start --environment unified`.
- NOT TESTED. Isaac 물리 안정성, 다중 로봇, Fake ROS smoke, Nav2 맵 정합 및 선반 접근. 공용 라이저·패드는 기존 모듈을 유지하며 통합 런타임 연결은 남아 있다. 위치/재고 계약의 stock은 기존 정차점으로 시험 PartsRack과 별개다. 좌표와 접근성을 GPU에서 검증한 뒤 운영 재고를 활성화한다.
- 자산 교체 지점 `sim_config.yaml`의 `unified_env.trial_items/trial_tray` 및 `unified_env.py`의 시험 형상 생성. 실측 치수·질량·트레이 여유와 B의 파지/배치 자세를 확정하면 USD 지지·충돌 검사, 적재/재파지, 주행 검증을 반복한다.
