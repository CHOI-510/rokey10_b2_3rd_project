# run_20261212T141513767563Z_jeong-xps_issue_022_nav_handoff_6b252f83

## 목적과 조건

- 목적 | P0 위치 수정 후 회전 footprint 정적 지도 검사
- 가설 | lift_1 wait가 구역 밖이면서 정적 footprint occupancy가 없다
- 구성 | Static PGM map only; assumed 1.2x1.0m footprint; 0.025m samples
- 관련 이슈 | #30
- Git | fix/pr30-navigation-stabilization / 556c36b43db38d984ea819eca7ab4123cd536175
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
python3 tools/experiment/check_location_footprints.py
```

- 시작 / 종료 | 2026-12-12T14:15:13.804465+00:00 / 2026-12-12T14:15:13.936569+00:00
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
