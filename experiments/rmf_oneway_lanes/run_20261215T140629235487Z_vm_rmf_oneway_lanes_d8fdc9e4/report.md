# run_20261215T140629235487Z_vm_rmf_oneway_lanes_d8fdc9e4

## 목적과 조건

- 목적 | RMF 지도 일방통행 lane 지원(상행·하행·충전소 빗 구조 준비) 회귀
- 가설 | N/A
- 구성 | ROS 없음, pytest (실제 shop.pgm 으로 rmf_graph 생성 · 임시 topology 사본)
- 관련 이슈 | #26
- Git | feat-84-oneway-lanes / 0832cec7b24b8648b00dca8137773d70c32ac812
- 환경 | vm · Linux-6.18.44-fc-v1782-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T14:06:29.274272+00:00 / 2026-12-15T14:07:07.982216+00:00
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
- 형식: `rmf_topology.yaml` links 에 `[a, b, oneway]` → a → b lane 하나만. 기존 `[a, b]` 는 그대로 양방향 (현재 지도 변화 없음)
- 검사: 일방통행이 섞이면 모든 목적지가 충전소에서 **왕복** 가능해야 함(막다른 일방통행 거절) · 모르는 옵션 거절
- L3-A 구역 → lane 닫힘 번호를 실제 lane 순서로 계산 (양방향 2 · 일방 1) · 화면 지도(GUI · 웹)에 화살표
- 결과: `./test.sh` 311 passed · 3 skipped (+3: 일방 lane 1개 · 구역 번호 일치 / 막다른 일방 거절 / 옵션 오타 거절)
- NOT TESTED: repair_rmf adapter 가 단방향 lane 으로 실제 경로 계획 (adapter 는 graph 파일만 읽으므로 코드 변경 없음) · 실제 상행/하행 지도는 #85 새 맵 좌표 확정 후
