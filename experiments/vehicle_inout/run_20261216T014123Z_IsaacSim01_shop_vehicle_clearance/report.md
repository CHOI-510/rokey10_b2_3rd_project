# 축소 정비소와 차량 입출고 경로 PR 검증

## 목적 및 범위

최신 `main`의 통합 환경과 장비 제어를 보존하면서 정비소 상단 벽·작업 구역 위치, 배치 위치, 차량 입출고와 리프트 경로 설정을 반영했다. 팔·비전·주행 인터페이스 정의는 수정하지 않았다.

## 설정 및 오프라인 결과

- 장면 크기: 바닥 AABB x=[-10, 20]m, y=[-9, 7]m; WallTop 상단 y=7.2m.
- Station1/2 중심: (-2, 3.5)m / (9, 3.5)m. 작업자·전달대·충전행·재고 위치를 장면 구성과 맞춤.
- 충전 로봇: robot1/2 gripper, robot3 suction; 각 로봇 ID 및 spawn 값은 `sim_config.yaml`에 보존.
- 입고는 후진, 출고는 전진. Lift 1 직선 최고속도 2.0m/s, Lift 2 1.4m/s; 회전 상한 0.7m/s, 회전점 전 2.5m부터 감속.
- 각 리프트 Dock 중심 경로를 +X 0.1m 옮기고 기둥 clearance 검사에 0.25m 여유를 적용.
- IsaacKit 오프라인 운동학: 입고·출고 네 경로 모두 정착; 입고 방향 오차 Lift1 0.932°, Lift2 0.931°.
- 경로 충돌 0건; 두 리프트 기둥과 0.25m 여유 위반 0건; 최소 회전반경 4.818m (조향 설정 최소 4.742m보다 큼).
- YAML 파싱, Python 컴파일, `git diff --check` 통과.

## 팀 확인 항목

- 팔: `PickPlace` 계약 변경 없음; 투핑거 공구상자 집기→0.45m 전달대 안착 물리 시험 NOT TESTED, 흡착 집기·놓기 NOT TESTED.
- 비전: `Detect` 계약 변경 없음; 손목 카메라 검출 pose와 실제 집기 위치 대응 NOT TESTED.
- 주행: `MoveTo` 계약 변경 없음; tray 목적지는 새 Y 좌표로 갱신, Nav2/RMF 실제 정차·팔 접근 거리 시험 NOT TESTED.
- Isaac: 설정상 robot1/2 gripper·robot3 suction 및 scene asset 경로 확인; 3대 unified 기동, robot3 `home=done`, 실제 작업대/선반 파지·놓기 NOT TESTED.
- 실제 PhysX 차량 접촉: NOT TESTED. 실행 중 Isaac Sim은 변경 전 프로세스이므로 건드리지 않았다.

## 재현 및 증거

[commands.sh](commands.sh)로 오프라인 경로 검증을 재현한다. 결과는 [routes_final.json](logs/routes_final.json), 설정·코드 스냅샷과 diff는 [config](config/), 실행 메타데이터는 [metadata.json](metadata.json)에 기록했다.
