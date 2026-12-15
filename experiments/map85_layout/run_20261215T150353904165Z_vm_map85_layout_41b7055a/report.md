# run_20261215T150353904165Z_vm_map85_layout_41b7055a

## 목적과 조건

- 목적 | #85 새 맵 기준 장소 · RMF 도로망(가운데 2차선) 재배치 + #73 · #74 · #85 통합 회귀
- 가설 | N/A
- 구성 | ROS 없음, pytest (shop_collision 으로 rmf_graph 생성)
- 관련 이슈 | 84
- Git | feat-84-map85 / 3bc80610cc2deb668421754e0a9f64726526e398
- 환경 | vm · Linux-6.18.44-fc-v1782-x86_64-with-glibc2.39

## 실행과 관측

```bash
./test.sh
```

- 시작 / 종료 | 2026-12-15T15:03:53.920539+00:00 / 2026-12-15T15:04:31.583332+00:00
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
- 통합: #91 위에 #73 · #74 · #85 merge (충돌 2: robot.launch.py 인자 둘 다 유지 · locations.yaml 은 새 배치로)
- 장소: 로봇 정차 지점만 27곳 (판매대 · 부품창고 · 범퍼 보관대 · 공구정리대 1 · 2 · 정비구역 1 · 2 · 공용 범퍼 거치대 · 쓰레기통 · 충전소 4 · 대피 2) · 추정 좌표는 status: provisional
- 도로망: 가운데 큰 길(차량 길 위) 2차선 · 우측통행 일방 + 사다리 · 위아래 진입로 양방향 · 충전소 빗 구조 · 충전소에서 전 지점 왕복 가능
- 지도: rmf.launch.py 와 같은 shop_collision 기준 외접원 0.688 m (Nav2 footprint 1.04 × 0.84 + 0.02) 검사 통과
- 구역: 차량 큰 길 / 회전 분리 (대기 자리는 회전 구역 밖) · 범퍼 운반 서쪽 통로 · 큰 길 · 거치대
- 결과: `./test.sh` 311 passed · 3 skipped (장소 이름 · 지도 경로 테스트 갱신)
- NOT TESTED: Isaac 실주행 · 새 좌표 정차 정밀도 · 협동 범퍼 실행기가 공용 거치대 좌표 사용 (sim_config receiving_stands 는 아직 리프트별) · 정리대 2 장면 배치
