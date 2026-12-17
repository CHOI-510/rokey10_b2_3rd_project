# run_20261217T033430968502Z_jeong-xps_system_integration_1917b8de

## 목적과 조건

- 목적 | 장면 배치 정적 검사 재실행
- 가설 | N/A
- 구성 | CPU usd-core 26.11 numpy 2.5.5 pillow 13 가상환경 Isaac 미설치
- 관련 이슈 | N/A
- Git | fix/v2-control-integration / 10a1a254146b69212fad155335d7bd20168645eb
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
/tmp/repair-v2-usd-venv/bin/python tools/layout/check_shop.py
```

- 시작 / 종료 | 2026-12-17T03:34:31.016988+00:00 / 2026-12-17T03:34:32.889685+00:00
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
