# 차량 입출고 경로 오프라인 검사

## 조건

- Ubuntu 24.04, Isaac Sim 5.1 USD/Python 라이브러리, branch `feat-vehicle-inout`, dirty working tree.
- `tools/experiment/check_vehicle_routes.py` 실행. Isaac GUI, PhysX timeline 및 ROS 장비 명령은 사용하지 않았다.

## 결과

- lift_1/lift_2 입고와 입고 경로 역순 후진 출고 네 경로 모두 pure-pursuit 자전거 모델에서 정착했다.
- lift_1 각 경로 33.893m, 모델 시간 39.408s. lift_2 각 경로 22.893m, 모델 시간 27.192s.
- 종점 오차 1.3–2.0mm. USD 장애물 정적 AABB 교차 0건. Sonata bounds 약 5.0245 x 2.0640 x 1.4830m.

## 한계

- 이 결과는 kinematic route 모델과 정적 USD AABB 검사다. PhysX 차량 접촉, 지면 mesh/피트, ROS, GUI, 승강 및 실제 입출고 동작은 **NOT TESTED**.
- measurements.csv의 시간은 모델 시뮬레이션 시간이며 wall-clock 또는 GPU PhysX 시간이 아니다.
