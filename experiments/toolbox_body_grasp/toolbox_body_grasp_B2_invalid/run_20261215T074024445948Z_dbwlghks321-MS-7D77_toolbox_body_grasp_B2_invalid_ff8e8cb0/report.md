# run_20261215T074024445948Z_dbwlghks321-MS-7D77_toolbox_body_grasp_B2_invalid_ff8e8cb0

## 목적과 조건

- 목적 | CV(손목 깊이)로 상자 윗면을 찾아 몸통을 위에서 수직으로 집고 트레이 홈에 넣는다 (폭 110 mm · 손잡이 없음 USD, 세션 변환 없음)
- 가설 | 홈 실시간 위치 보정을 넣으면 A·B 단독, 위치/각도 오차, 이웃 홈 점유 조건에서 홈 삽입에 성공한다
- 구성 | B xy +3/+2 cm yaw +12 (파지 전 상자가 이미 기운 무효 조건 · 실패 기록)
- 관련 이슈 | 공구상자 몸통 수직 파지 → 트레이 홈 (PR #65 USD)
- Git | feat/toolbox-body-grasp-test / 418c6f130260ba1328e3a7fb1e43fc780914b748
- 환경 | dbwlghks321-MS-7D77 · Linux-7.0.0-38-generic-x86_64-with-glibc2.39

## 실행과 관측

```bash
isaacpjt/repair_shop/toolbox_grasp/run.sh --out /tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/caf7d98e-cc95-474c-a114-1b9b2ea0a9f2/scratchpad/final/B2_invalid --item toolbox_B --xy-noise 0.03 0.02 --yaw-noise-deg 12
```

- 시작 / 종료 | 2026-12-15T07:40:24.507249+00:00 / 2026-12-15T07:40:59.515026+00:00
- 명령 종료 결과 | PASS (0)
- 원본 로그 | [stdout/stderr](logs/stdout-stderr.log)
- 시스템 측정값 | [CSV](resources.csv)
- 환경과 재현 조건 | [메타데이터](metadata.json)
- 산출물 오류 | [Errno 2] No such file or directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/caf7d98e-cc95-474c-a114-1b9b2ea0a9f2/scratchpad/final/B2_invalid/final_iso.png', [Errno 2] No such file or directory: '/tmp/claude-1000/-home-dbwlghks321-ws-cobot3-pjt/caf7d98e-cc95-474c-a114-1b9b2ea0a9f2/scratchpad/final/B2_invalid/final_top.png'

## 해석과 재현

[실행 명령](commands.sh)과 메타데이터의 환경을 사용한다.
명령 종료 결과를 기준으로 표시했다. 검증 기준별 판정, 원인, 미측정 지표,
이전 Run과의 비교는 실행 담당자가 실제 로그와 측정에 근거해 보완한다.

![실측 그래프](figures/measurements.png)
