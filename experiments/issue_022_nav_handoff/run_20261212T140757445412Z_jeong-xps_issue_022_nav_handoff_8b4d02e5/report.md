# run_20261212T140757445412Z_jeong-xps_issue_022_nav_handoff_8b4d02e5

## 목적과 조건

- 목적 | P0 격리 ROS fake smoke 회귀
- 가설 | localhost 전용 DDS domain에서 fake_all 시나리오가 종료된다
- 구성 | ROS_DOMAIN_ID=177; ROS_LOCALHOST_ONLY=1; temporary Fast DDS LOCAL profile; GPU physics NOT TESTED
- 관련 이슈 | #30
- Git | fix/pr30-navigation-stabilization / 556c36b43db38d984ea819eca7ab4123cd536175
- 환경 | jeong-xps · Linux-7.0.0-44-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
bash -c './test.sh --smoke'
```

- 시작 / 종료 | 2026-12-12T14:07:57.474201+00:00 / 2026-12-12T14:08:26.831158+00:00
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
