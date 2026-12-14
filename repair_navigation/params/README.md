# Nav2 파라미터와 정비소 지도

> [PR #51 통합 상태](../../docs/PR51_BASELINE.md) · [실행 매뉴얼](../../docs/PR51_RUNBOOK.md)

`repair_bringup robot.launch.py`에서 `fake_nav:=false`를 선택하면
`ns` 아래에 Nav2와 MoveTo 서버가 실행된다. Nav2 bringup은 `/tf`와
`/tf_static`을 상대 이름으로 remap한다. Isaac은 같은 namespace에
`scan`, `odom`, `tf`, `tf_static`을 발행하고 `cmd_vel`(Twist)을
구독한다. `/clock`은 전역이다. 프레임 이름은 `map`, `odom`,
`base_link`, `laser`를 사용한다.

`../maps/shop.yaml`과 `shop.pgm`은 원본 `environment_setting.usd`의
정적 충돌체를 월드 XY에 투영한 5 cm 지도다. Isaac 월드가 바뀌면
지도와 AMCL 초기 자세를 함께 확인한다. 초기 자세는 통합 USD의
`/World/ChargingArea/Robot1`에서 시작하는 robot1의 월드 XY와 yaw를 사용한다.
`/World/Robot1ROS2`에 ROS2 그래프가 저장돼 있다.

원본과 새 장면에서 각각 다시 추출한 지도 YAML과 PGM은 바이트 단위로
일치했다. 도메인 138에서 Map Server의 지도 로딩(840 × 520)을 확인했다.
장면을 재생해 `tool_rack`, `lift_1_tray`, `charge_A`의 AMCL 좌표를
`locations.yaml`에 반영했다.

도메인 138에서 `ns:=robot1 fake_nav:=false fake_manip:=true`로 시작한다.
`/robot1/move_to`로 `tool_rack`, `lift_1_tray`, `charge_A`를 순서대로
검증하고 `/robot1/amcl_pose`로 위치 오차 5 cm, 자세 오차 3° 이내를 확인한다.

`ekf.yaml`은 장면의 `odom` 자세와 속도를 받아 `odometry/filtered`와
`odom → base_link`를 발행한다. 개인 정밀 주행 launch의 AMCL 조정값을
`nav2_params.yaml`에 반영했고, 팀 지도·스폰 초기 자세를 사용한다.

도메인 138의 충전소 근처 짧은 목표에서 EKF·AMCL과 MoveTo를 확인했다.
같은 목표를 두 번 시도해 접근 후 정렬 시간 초과 1회와 정렬 성공 1회를
확인했다. 이 변경으로 세 정차 지점 전체를 다시 순회하는 검증은 남아 있다.
