# run_20261214T172906056136Z_jeong_tidy_integration_8786ba1a

## 목적과 조건

- 목적 | 통합 정리 단위·회귀
- 가설 | N/A
- 구성 | CPU/Fake, GPU 미사용
- 관련 이슈 | #56
- Git | chore-tidy-integration / 1ba6ba9b2cbb82cd48af687115f5e13a3a5218d5
- 환경 | jeong · Linux-6.8.0-151-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c './test.sh && python3 -m pytest -q repair_bringup/test'
```

- 시작 / 종료 | 2026-12-14T17:29:06.098491+00:00 / 2026-12-14T17:29:30.237808+00:00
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
