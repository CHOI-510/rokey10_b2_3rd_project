# 환경 세팅 · 실행 (처음부터)

> [PR #51 통합 상태](PR51_BASELINE.md) · [실행 매뉴얼](PR51_RUNBOOK.md)

한 번만 하면 되는 설치 → 매번 하는 실행 순서. 통합 날 절차는 [MERGE.md](MERGE.md), 파트별 할 일은 MERGE.md 「1차」.

## 0. 공통 전제

| 항목 | 값 |
|---|---|
| OS · ROS | Ubuntu 24.04 · ROS 2 Jazzy (`/opt/ros/jazzy`) |
| 워크스페이스 | `~/3rd_project_ws` · 레포는 `~/3rd_project_ws/src/repair_project` (**폴더 이름 고정**) |
| DDS | `rmw_fastrtps_cpp` · `ROS_DOMAIN_ID=136` (통합) · 유선 IP `10.10.0.1~5` (`fastdds_whitelist.xml`) |
| Isaac Sim | 5.1 · 기본 `~/isaacsim` (다르면 `ISAAC_DIR=<경로> run_isaac.sh`) · GPU PC 만 |

### 도메인 규칙

| `ROS_DOMAIN_ID` | 용도 |
|---|---|
| 136 | **팀 통합 전용** · 혼자 시험할 때는 쓰지 않는다 |
| 137 · 138 · 142 · 143 등 | 개인 단독 시험 (번호 배정은 [README](../README.md#ros_domain_id-팀-배정-136--142)) |

`setup_env.sh` 기본값이 136 이므로 단독 시험은 모든 터미널에서 `export ROS_DOMAIN_ID=<내 번호>` 를 덮어쓴다.

## 1. 설치 (PC 마다 한 번)

```bash
# ROS 패키지 — 모든 PC
sudo apt install python3-colcon-common-extensions python3-pytest python3-yaml python3-pyqt5 \
  ros-jazzy-nav2-msgs ros-jazzy-rosbridge-server
# PC A (Isaac · 주행 · 팔) 추가
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-robot-localization
# (선택) 외부 레포 가져오기 · repair.repos
sudo apt install python3-vcstool

# 레포
mkdir -p ~/3rd_project_ws/src && cd ~/3rd_project_ws/src
git clone https://github.com/CHOI-510/rokey10_b2_3rd_project.git repair_project
cd repair_project && ./test.sh            # 빌드 전에도 되는 단위 테스트 (전부 passed)
```

Isaac Sim 은 NVIDIA 안내대로 `~/isaacsim` 에 풀고 `~/isaacsim/python.sh` 가 실행되는지만 확인한다. 다른 위치면 `ISAAC_DIR=<설치경로>` 를 붙여 실행하거나 `ln -s <설치경로> ~/isaacsim`.
장면 · 에셋 USD 는 레포에 들어 있다 (클론만 하면 됨 · 머티리얼 일부는 Isaac 클라우드라 인터넷 필요).

## 2. 빌드 · 환경 (터미널마다)

```bash
source ~/3rd_project_ws/src/repair_project/setup_env.sh a   # PC A=a · 관제 PC B=b · 비전 PC C=c
                                                              # 한 PC 단독이면 뒤에 local (whitelist 끔)
```

`setup_env.sh` 가 ROS source · 도메인 · DDS 설정 · `colcon build` · `install/setup.bash` 까지 한다.
**인터페이스(`repair_interfaces`)가 바뀐 뒤**에는 `cd ~/3rd_project_ws && rm -rf build install log` 후 다시.
**Isaac 터미널에는 source 하지 않는다** (파이썬 버전 충돌 · `run_isaac.sh` 가 알아서 정리).

## 3. 실행

### 3-1. 노트북 한 대 · 전부 fake (Isaac 없이 흐름 확인)

```bash
source ~/3rd_project_ws/src/repair_project/setup_env.sh b local
ros2 launch repair_bringup fake_all.launch.py equipment:=true     # 관제 + 관리자 GUI + 로봇 4대 · 비전 · 장비 fake
```

자동 한 사이클 확인(smoke)은 **위 fake_all 을 끈 뒤** 따로 (같은 도메인에 fake_all 을 또 띄우고 fake DB 를 초기화하기 때문):

```bash
cd ~/3rd_project_ws/src/repair_project
REPAIR_SMOKE_DIR=$(mktemp -d) ./test.sh --smoke                  # 기록은 임시 폴더에 (내 /tmp/repair_fake.db 보존)
```

smoke 는 로봇 운반 · 회수만 본다. 장비는 GUI 버튼으로 따로 ([TESTING](TESTING.md)).

작업자 웹까지: `fake_all.launch.py web:=true` → 같은 네트워크에서 `http://<PC IP>:8080`. ROS 없이 화면만: `cd repair_web/web && python3 -m http.server 8080` → `?demo=1`.

### 3-2. 한 PC · 내 파트만 진짜 (집 · 주말)

[MERGE.md 「집 PC 단독 테스트」](MERGE.md) 순서 그대로. 단독 시험이므로 **모든 터미널에 본인 도메인** (`ROS_DOMAIN_ID=<ID> run_isaac.sh` · ROS 터미널은 `export ROS_DOMAIN_ID=<ID>`). 요약:

```bash
isaacpjt/repair_shop/run_isaac.sh                              # 터미널 1 · 창 뜨면 Play
ros2 launch repair_bringup pc_a.launch.py robots:=robot1       # 터미널 2 · 주행 + 팔 + 장비 (fake_nav:=true / fake_manip:=true / equipment:=false)
ros2 launch repair_bringup pc_c.launch.py use_fake:=true       # 터미널 3 · 비전 (본인이 비전이면 use_fake 빼기)
ros2 launch repair_bringup pc_b.launch.py                      # 터미널 4 · 관제 + GUI
ros2 run repair_control cli request driver --robots robot1     # 또는 GUI
```

### 3-3. 통합 (PC 3대 · 유선)

| PC | 터미널 | 명령 |
|---|---|---|
| A (GPU) | 1 | `isaacpjt/repair_shop/run_isaac.sh` → Play |
| A | 2 | `source setup_env.sh a` → `ros2 launch repair_bringup pc_a.launch.py robots:=robot1,robot2` |
| C (비전) | 1 | `source setup_env.sh c` → `ros2 launch repair_bringup pc_c.launch.py` |
| B (관제) | 1 | `source setup_env.sh b` → `ros2 launch repair_bringup pc_b.launch.py web:=true robots:=robot1,robot2` |

PC A 는 장비 bridge(`lift_1,lift_2,forklift,car_1,car_2`)를 기본 포함한다. 따로 띄우려면 `equipment:=false`.
지게차는 Isaac 동작이 아직 없어 bridge 명령이 실패한다.

세 PC 가 같은 커밋인지 먼저: `git rev-parse --short HEAD`. **PC A 와 PC B 의 `robots:=` 는 같게** — 관제는 그 로봇에만 작업을 보낸다 (안 띄운 로봇에 배정되는 걸 막음). 안 되는 파트는 그 launch 만 fake 로 바꿔 계속 (`fake_nav:=true` · `fake_manip:=true` · `use_fake:=true`).

## 4. 자주 막히는 것

| 증상 | 확인 |
|---|---|
| 다른 PC 토픽이 안 보임 | 같은 `ROS_DOMAIN_ID` · 유선 IP 가 whitelist 에 있는지 · 같은 커밋 · 클린 빌드 |
| Isaac 이 켜지자마자 죽음 | ROS 를 source 한 터미널에서 직접 실행 → `run_isaac.sh` 로 |
| `arm_cmd` 응답 없음 | Isaac 재시작했으면 관제 · robot.launch 도 재시작 (번호 초기화) |
| GUI 에 장비가 "연결 없음" | `pc_a` 를 `equipment:=false` 로 켰거나 도메인이 다름 |
| `colcon build` 메시지 오류 | 인터페이스 변경 후 클린 빌드 안 함 |
