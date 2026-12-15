# run_20261215T023213Z_IsaacSim01_shop_environment_layout_ddb9538

- 목적: PR 환경 USD와 toolbox/Ampoule 참조, 재고 박스 배치 속성을 오프라인에서 검증.
- 조건: Isaac Sim 5.1.0 Python 3.11.13, host IsaacSim01, branch `feat/isaacsim-environment-config`, baseline commit `ddb9538db2e6072fd13756b64babbc5c5bfc2dd5`.
- 명령: `commands.sh`. 설정 스크립트 read-only 확인, USD stage 질의, YAML parse, `git diff --check`.
- 결과: PASS (exit 0). 36개 S/L 박스와 크기·질량·재질, 6개 row의 그룹/15cm 간격, 양쪽 선반 벽 접촉, Ampoule 그림 64개, 실제 toolbox USD reference, 삭제된 TransferStation/ForkliftSpawn을 확인.
- 제한: GUI 및 PhysX 실행과 실제 그리퍼 파지는 실행하지 않아 NOT TESTED.
- stdout/stderr 원문 로그는 보관하지 않았으며, 요약 결과는 `results.json`에 기록했다.
