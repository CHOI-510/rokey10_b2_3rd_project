# 이관 맵

기준 소스는 `d8e6d561e1732dd81bb092795f41484d3201cc11`이다.

| 기존 루트 패키지 | 신규 상위 디렉터리 |
|---|---|
| repair_control, repair_database | operations |
| repair_manipulator, repair_navigation, repair_vision | robotics |
| repair_equipment | facility |
| repair_gui, repair_web | applications |
| repair_openrmf | extensions |

모든 ROS 패키지 이름은 기존 이름을 사용한다. 별도 cherry-pick은 없다.
