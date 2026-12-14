# PR #36 협동 운반 종료·결과 전달 검증

## 목적과 환경

현재 실행의 최종 판정과 프로세스 종료 코드를 일치시키고, 실패 및 예외
경로에서 두 로봇의 바퀴 속도 목표를 0으로 내리는지 확인했다. 기준
main은 `f5ebecaf`, 기존 PR 참조는 `fb5b6c5`이다. 호스트는
`jeong-xps`, Python 3.12.3, NumPy 1.26.4, Bash 5.2.21이다. 시작·종료
UTC, SHA와 변경 상태, 명령, wall time은 각 Run의 `metadata.json`에
기록되어 있다. 기존 ROS 환경을 유지했고 ROS 노드, 빌드, DB는 사용하지 않았다.

| Run ID | 조건 | 결과 |
|---|---|---|
| `run_20261214T014920828380Z_jeong-xps_pr36_cpu_c8f79bdd` | CPU mock 최초 회귀 | 12개 통과, 묶음 종료 0 |
| `run_20261214T015040105983Z_jeong-xps_pr36_cpu_910a16eb` | 동일한 CPU 조건, 사례별 출력과 JSON 추가 보존 | 12개 통과, 묶음 종료 0 |
| `run_20261214T015007799202Z_jeong-xps_pr36_gpu_preflight_02c37fe0` | GPU·Isaac 실행기·Seg 가중치 확인 | 준비 검사 종료 1. `nvidia-smi -L` 종료 9, 기본 경로 실행기와 가중치 파일 미발견 |

CPU에서 주입한 PASS는 0, 인식 FAIL 판정과 잡힌 예외·정리 예외·실제 가중치
누락은 1, 잘못된 옵션 및 NaN은 2였다. 래퍼는 모의 실행기의 37을 그대로
전달했고, 현재 실행 ID와 맞지 않는 PASS를 받은 경우 1을 반환했다.
Leader 바퀴 명령 실패를 주입한 뒤에도 Follower 바퀴 0 명령을 시도하는
것을 mock 호출로 확인했다.

## 재현과 증거

저장소 루트에서 실행한다. 각 검증 명령의 종료 코드는 0이었다.

```bash
env PYTHONDONTWRITEBYTECODE=1 python3 isaacpjt/repair_shop/coop/test_execution.py -v
env PYTHONPYCACHEPREFIX=/tmp/pr36-evidence/pycache \
  python3 -m py_compile isaacpjt/repair_shop/coop/{coop_bumper_demo,seg_bridge,test_execution}.py
bash -n isaacpjt/repair_shop/coop/run_case.sh
git diff --check
```

원본은 이 호스트의 `/tmp/pr36-evidence/{pr36_cpu,pr36_gpu_preflight}/<run_id>/`에
있다. Run별 `logs/stdout-stderr.log`, `resources.csv`, `metadata.json`,
`summary.json`, `commands.sh`를 확인할 수 있다. CPU 재검증은 `config/`에
설정·diff·테스트 스냅샷을, `artifacts/`에 사례별 stdout/stderr와 JSON을
보존했다. 표의 세 실행과 해당 파일은 호스트 로컬 보존본이다.

기본 및 오프셋 배치의 Isaac 물리 검증은 **NOT TESTED**다. 두 배치의 실제
프로세스 종료 코드, PASS, 예상 밖 충돌 수, 수령대 지지, 양쪽 퇴각과 정지
측정은 N/A다. CPU 벽시계 측정과 mock 호출로 물리 동작을 판정하지 않았다.
[IsaacSim16 재현 명령과 확인 기준](../../isaacpjt/repair_shop/coop/README.md#isaacsim16-물리-재현)을 사용한다.
