# run_20261215T022549213126Z_IsaacSim16_capability_alloc_87e7c3d6

## 목적과 조건

- 목적 | main #60·#52 반영 후 배정 및 구형 DB 회귀
- 가설 | 리베이스 후에도 품목별 배정과 구형 재고 이관이 유지된다
- 구성 | CPU 단위·Mock 시험, ROS 미기동
- 관련 이슈 | N/A
- Git | feat-capability-alloc / ddb9538db2e6072fd13756b64babbc5c5bfc2dd5
- 환경 | IsaacSim16 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T02:25:49.243075+00:00 / 2026-12-15T02:26:09.667173+00:00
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

- pytest 실제 결과 | 206 passed in 20.14s
- 원본 로그 보관 | IsaacSim16 작업 트리의 `experiments/capability_alloc/run_20261215T022549213126Z_IsaacSim16_capability_alloc_87e7c3d6/logs/stdout-stderr.log` (284 B). 이 호스트에 접근 가능한 경우에만 열람 가능.
- 로봇 가동, 실제 그리퍼·흡착 물리, RMF 입찰, 관리자 GUI·작업자 Web·CLI 화면 | NOT TESTED
