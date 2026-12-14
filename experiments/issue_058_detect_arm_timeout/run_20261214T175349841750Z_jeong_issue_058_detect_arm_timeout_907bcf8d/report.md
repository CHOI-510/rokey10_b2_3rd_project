# run_20261214T175349841750Z_jeong_issue_058_detect_arm_timeout_907bcf8d

## 목적과 조건

- 목적 | Detect 대기 40 s · 팔 실패 분류 · 팔 단계 sim 시간 제한 단위 시험
- 가설 | ./test.sh 전체 통과
- 구성 | CPU 단위 시험(mock). GPU · Isaac 물리 NOT TESTED
- 관련 이슈 | #58
- Git | fix-detect-timeout-retry / 9be3d60780bf04b13551c46496c1be23d54be67a
- 환경 | jeong · Linux-6.8.0-151-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-14T17:53:49.885206+00:00 / 2026-12-14T17:54:13.075868+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | 없음

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

결과: 188 passed in 22.40s. mock 단위 시험만이며 Detect 실제 소요 시간 · 팔 동작 · sim/wall 비율은 NOT TESTED. 원본 로그는 작업 PC(jeong)의 이 Run 폴더 `logs/` 에만 있다.

![실측 그래프](figures/measurements.png)
