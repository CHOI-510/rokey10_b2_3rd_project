# 아이작심 정비소 환경 구성 PR

## 변경 내용

- 최신 `main` 장면을 기준으로 `/World/PartsRack`를 벽 안쪽 면에 정렬하고 X=-15m로 옮겼다. 남은 0.14m 박스 64개 전면에는 원본 `Ampoule.usd`의 bulb/base/filament 윤곽을 쓴 그림이 있다.
- 공구테이블에는 받은 `Toolbox_A_Gripper.usda`와 `Toolbox_B_Gripper.usda`를 각각 2개씩 reference로 배치했다. 원본 손잡이, rigid body, 질량, 충돌체를 유지한다.
- 큰 박스 선반은 3개 베이, 베이마다 2층으로 구성했다. 각 층에 L 3개와 S 3개를 크기별로 모으고, 인접 박스 사이를 0.15m 띄웠다. S는 0.24×0.18×0.15m/1kg, L은 0.34×0.26×0.30m/5kg이다. L은 파랑, S는 주황 USD 재질을 적용했다.
- 큰 박스 선반의 0.52m 깊이 프레임을 WallLeft 안쪽 면에 맞췄다. 재고 이송 테이블과 지게차 spawn/approach marker를 제거했다.
- 지게차 전용 설정, 명령 처리, 메시지 적재 상태 필드, UI 및 launch 기본값을 제거했다. 차량·리프트 및 RMF 차량 동선 잠금 코드는 유지했다.

## 검사

Run `run_20261215T023213Z_IsaacSim01_shop_environment_layout_ddb9538`에서 Isaac Sim 5.1.0의 USD Python으로 장면을 읽고 확인했다. 박스 36개의 크기/질량/재질, 층별 그룹과 간격, 선반-벽 간격, 전구 그림 64개, toolbox reference와 손잡이, 이송 테이블 및 지게차 prim 제거가 PASS다. 세 YAML 파일 파싱 및 `git diff --check`도 PASS다.

SimulationApp/PhysX와 GUI는 실행하지 않았고, 실제 그리퍼 파지는 NOT TESTED. ROS 인터페이스 메시지가 바뀌므로 PR 사용 전 워크스페이스 재빌드가 필요하다.

## 재현

```bash
cd <repo>
# toolbox 원본 및 생성된 ampoule_outline.json이 포함되어 있어 외부 Downloads 경로가 없어도 적용 가능
/home/rokey/isaacsim/python.sh experiments/shop_environment_layout/configure_shop_assets.py --apply
/home/rokey/isaacsim/python.sh experiments/shop_environment_layout/configure_warehouse.py --apply
```

## 산출물

- Run report: `experiments/shop_environment_layout/run_20261215T023213Z_IsaacSim01_shop_environment_layout_ddb9538/report.md`
- 재현 명령: run 폴더의 `commands.sh`; 검증 결과 요약: `results.json`
- 최종 장면 SHA-256: `3866be129fcb949d41ecc4bf95b007c522c38e3e388eebc3367c189ca2a9ad83`
