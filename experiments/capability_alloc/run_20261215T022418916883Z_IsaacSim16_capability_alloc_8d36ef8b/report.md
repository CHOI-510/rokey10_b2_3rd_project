# run_20261215T022418916883Z_IsaacSim16_capability_alloc_8d36ef8b

## 목적과 조건

- 목적 | 그리퍼 기반 배정 및 구형 DB 재고 회귀
- 가설 | 품목별 조건에 맞는 로봇만 배정하고 기존 재고 수량을 보존한다
- 구성 | CPU 단위·Mock 시험, ROS 미기동
- 관련 이슈 | N/A
- Git | feat-capability-alloc / a6b8bb8aba548ac118deda99c710bcb6621d9ce6
- 환경 | IsaacSim16 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T02:24:18.946456+00:00 / 2026-12-15T02:24:39.468663+00:00
- 명령 종료 결과 | FAIL (1)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)

- pytest 실제 결과 | 1 failed, 192 passed in 20.23s
- 원본 로그 보관 | IsaacSim16 작업 트리의 `experiments/capability_alloc/run_20261215T022418916883Z_IsaacSim16_capability_alloc_8d36ef8b/logs/stdout-stderr.log` (1552 B). 이 호스트에 접근 가능한 경우에만 열람 가능.
- 로봇 가동, 실제 그리퍼·흡착 물리, RMF 입찰, 관리자 GUI·작업자 Web·CLI 화면 | NOT TESTED
- 실패 원인 | 공구 반납 뒤 재고 기댓값을 1로 두었으나 실제 반납 후 수량은 2. 다음 실행에서 기댓값 수정.
