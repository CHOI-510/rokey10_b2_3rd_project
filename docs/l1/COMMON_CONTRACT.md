# Common 설정 및 인터페이스 계약 초안

## 확정 계약

- 공통 목적지의 이름과 map 좌표(x/y m, yaw rad)는 `repair_common/config/locations.yaml`을 원본으로 한다. Control, Navigation, RMF는 이름과 좌표를 공유한다.
- Fleet, graph 원본 및 traffic policy는 `repair_common/config`에 둔다. RMF 변환 산출물은 원본에서 생성한다.
- 기존 MoveTo, Control, FSM, Web, GUI, DB 및 장비 인터페이스와 기본 실행 경로를 유지한다. L1을 명시적으로 선택한다.
- 다른 목적지에 대한 charge_B 대체 매핑을 허용하지 않는다. 미검증 목적지 및 주행 경로는 실행 승인과 분리한다.
- Agent A 소유 범위는 Common·Graph·Bringup이며 adapter와 주행 담당자의 구현을 활용한다.

## 검증 또는 합의 대기

- 최신 main/L1 및 외부 adapter SHA, 지도·footprint·costmap 기준과 graph 좌표 확인.
- 현장 검증 목적지/대기점과 미검증 임시 좌표의 목록, route 수용 조건, DDS 및 시계 설정.
- 실제 Nav2 주행·정지·회피와 L2 교차 진입 판정은 GPU 담당자와 후속 확인.

## Agent A 구현 기준 · 2026-12-14

- 확인된 기준은 main `f5ebeca`, L1 보존 `cabcb2a`, 공식 adapter `3a42bcb1bfff41bf010a858bbf95ed783ca17262`, Jazzy/Fast DDS/LOCALHOST다. L1 단일 robot1, traffic single, 이름 직접 매핑으로 구성한다.
- `rmf_topology.yaml`의 통로 목록은 shop.pgm 및 Nav2 footprint로 검사한다. 정비소 위치 18개는 좌표 변경 없이 양쪽 graph에 포함한다. 주행 허용 목록은 준비 시 생성한 manifest에서 읽는다.
- CPU graph는 경유점과 지도 검사에 성공한 고정 heading 접근 후보를 포함한다. live graph는 고정 heading 제한과 임시 wait/park로 들어가는 lane을 제거하며 충전소 네 곳만 외부 목적지로 허용한다.
- transit/holding 후보는 현장 실측과 안전성 확정 대기다. 실제 Nav2의 정밀 도킹, 장비 동선과 lane 결합, L2 동시 주행은 Agent B/C/D와 검증할 항목이다.
