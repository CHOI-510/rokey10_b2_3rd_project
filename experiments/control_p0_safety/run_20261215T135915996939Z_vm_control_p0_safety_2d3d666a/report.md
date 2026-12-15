# run_20261215T135915996939Z_vm_control_p0_safety_2d3d666a

## 목적과 조건

- 목적 | P0 안전 보완 4건(ManipTask 시간초과 stop · arm_safe=stopped · 범퍼 supply_from · 보닛 보수적 점유/RELEASE) 회귀
- 가설 | N/A
- 구성 | ROS 없음, pytest 단위 (FakeNode)
- 관련 이슈 | #84
- Git | feat-84-ops-e / 43dca5d1da4c90ce91362118500598065c0f1b00
- 환경 | vm · Linux-6.18.44-fc-v1782-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T13:59:16.044850+00:00 / 2026-12-15T13:59:54.711681+00:00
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
- 결과: `./test.sh` 308 passed · 3 skipped (+4 신규: supply_from · 보닛 열기 실패=점유+소환 차단+RELEASE · UNSUPPORTED 는 점유 아님 · RELEASE 로봇 필수)
- 가상 병합: origin/main(60e0edc) 에 #73 → #86 → #87 → #88 → #89 → #74 순서 merge 모두 충돌 없음 · #85 는 robot.launch.py · locations.yaml 충돌 (보고서 본문 참고)
- NOT TESTED: manip_task_server 시간 초과 stop 은 실제 ROS 노드 미실행 (단위 시험 없음 · 코드 리뷰만) · Isaac 실행부가 정상 완료 시 stopped=True 를 채우는지 (번역 서버는 home_failed/stop_unconfirmed 가 아니면 True)
