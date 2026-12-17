# run_20261217T021031632280Z_vm_v2_test_fix_4312369a

## 목적과 조건

- 목적 | V2 병합 후 실패 테스트 4개 갱신 검증
- 가설 | N/A
- 구성 | CPU · ROS/Isaac 없음
- 관련 이슈 | N/A
- Git | fix/v2-tests / 7c921a7e216225c06dbf579f86d5adb57048fbfd
- 환경 | vm · Linux-6.18.44-fc-v2771-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-17T02:10:32.049491+00:00 / 2026-12-17T02:10:57.403163+00:00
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
