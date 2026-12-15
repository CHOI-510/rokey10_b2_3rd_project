# run_20261215T232439410423Z_vm_control_guards_787fedb8

## 목적과 조건

- 목적 | 범퍼 접수 경로 · 복귀 명령 · 피난점 · 협동 복구 4건 회귀
- 가설 | 수정 전 main 에서 실패하는 시험이 통과하고 기존 시험이 유지된다
- 구성 | ROS 없음 · pytest 단위 (FakeNode)
- 관련 이슈 | #84
- Git | fix-84-control-guards / f9d33808474641249d1406b6c186c26e35c32f67
- 환경 | vm · Linux-6.18.44-fc-v1782-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T23:24:39.488878+00:00 / 2026-12-15T23:25:20.060670+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

## 결과 (사람 작성)
- `./test.sh` 335 passed · 3 skipped (수정 전 main ac03ec3 은 316 passed · 3 skipped, 신규 19).
- 신규 `test_control_guards.py` 18개를 수정 전 main 에서 돌리면 17 failed · 1 passed (남은 1개는 기존 동작 유지 확인).
- NOT TESTED: ROS 2 프로세스 · Fake bringup · Isaac · `tools/experiment/check_cooperative_transport.py` (수정했으나 이 환경에 ROS 없음).
