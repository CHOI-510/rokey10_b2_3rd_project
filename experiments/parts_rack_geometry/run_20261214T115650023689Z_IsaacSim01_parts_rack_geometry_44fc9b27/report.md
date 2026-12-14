# run_20261214T115650023689Z_IsaacSim01_parts_rack_geometry_44fc9b27

## 목적과 조건

- 목적 | PR HEAD 회귀 테스트
- 가설 | 선반 USD 및 실험 도구 추가가 저장소 테스트 회귀를 유발하지 않는다
- 구성 | CPU test suite; no Isaac Sim physics; isolated worktree
- 관련 이슈 | N/A
- Git | feat-parts-rack-box-layout / c2cb78d0ea9f6ec686380a3a75a212b3594c77a7
- 환경 | IsaacSim01 · Linux-6.14.0-27-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-14T11:56:50.073619+00:00 / 2026-12-14T11:57:06.899063+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 그래프 생성: numpy.core.multiarray failed to import

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.
