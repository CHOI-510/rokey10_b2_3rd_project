# 환경 세팅 · 실행 (처음부터)

System V2 최종 시연의 동일 SHA·Jazzy 빌드·단독 및 3호스트 실행은 [최종 시연 실행 가이드](handoff/FINAL_DEMO_RUNBOOK.md)를 따릅니다.

> 기준: main `17dd8f8` (#105 병합). 실행은 **PC 마다 `up.launch.py` 한 줄**이 기본이다 (3-0). 예전 PC별 launch(3-2 · 3-3)도 그대로 된다.

한 번만 하면 되는 설치 → 매번 하는 실행 순서.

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
| 137 · 138 | 상엽 GPU 단독 · 우현 GPU 단독 |
| 139 · 140 · 141 · 142 | 상엽 개인 · 우현 개인 · 은정 개인 · 지환 개인 |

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

`setup_env.sh` 가 ROS source · 도메인 · DDS 설정 · `colcon build` · `install/setup.bash` 까지 한다. 기본 빌드는 `repair_openrmf`를 제외한다. 관제 PC는 `source setup_env.sh b`를 사용한다. RMF 연구 실행이 필요하면 [RMF 의존성](../repair_openrmf/RMF_RUNBOOK.md#준비-pc-b)을 설치한 뒤 `source setup_env.sh b rmf`로 빌드하고 `up.launch.py`에 `move_backend:=rmf`를 지정한다. 로컬 DDS와 함께 쓰려면 `source setup_env.sh b local rmf`를 사용한다.
**인터페이스(`repair_interfaces`)가 바뀐 뒤**에는 `cd ~/3rd_project_ws && rm -rf build install log` 후 다시.
**Isaac 터미널에는 source 하지 않는다** (파이썬 버전 충돌 · `run_isaac.sh` 가 알아서 정리).

## 3. 실행

### 3-0. PC 마다 한 줄 (`up.launch.py`)

배치(`layout`)는 [`repair_common/config/deploy.yaml`](../repair_common/config/deploy.yaml) · 각 PC 의 역할만 켜고, Isaac 이 `/clock` · 로봇 `scan` 을 내기 시작한 뒤 주행 · 팔 · 비전을 켠다.

```bash
# 노트북 한 대 · fake
ros2 launch repair_bringup up.launch.py layout:=solo use_fake:=true isaac:=false
# 두 대 (GPU A + 관제)
ros2 launch repair_bringup up.launch.py layout:=two host:=gpu_a              # Isaac 까지 (따로 켜려면 isaac:=false)
ros2 launch repair_bringup up.launch.py layout:=two host:=ops web:=true      # RMF 는 move_backend:=rmf
# 세 대 (비전 분리)
ros2 launch repair_bringup up.launch.py layout:=three host:=gpu_b
```

| 배치 | GPU A | GPU B | 관제 |
|---|---|---|---|
| `solo` | 전부 | – | – |
| `two` (기본) | sim · nav · arm · vision | – | control |
| `three` | sim · nav · arm | vision | control |
| `three_nav` | sim · arm | vision · nav | control |
| `three_split` | sim · nav · arm (robot1~3) | vision · nav · arm (robot4~6) | control |

- `host:=` 를 비우면 `deploy.yaml` `hosts` 의 IP 와 이 PC 주소를 맞춰 고른다 (IP 가 다르면 지정).
- 모든 PC 가 같은 `robots:=` · `ROS_DOMAIN_ID` · 같은 커밋.
- 게이트(`wait_ready`) 기본 600 s · 안 들어오면 주행 · 팔 · 비전을 켜지 않고 종료 → Isaac Play · 도메인 · 유선 확인.

### 3-1. 노트북 한 대 · 전부 fake (Isaac 없이 흐름 확인)

```bash
source ~/3rd_project_ws/src/repair_project/setup_env.sh b local
ros2 launch repair_bringup fake_all.launch.py equipment:=true     # 관제 + 관리자 GUI + 로봇(robots.yaml active · 3대) · 비전 · 장비 fake
```

자동 한 사이클 확인(smoke)은 **위 fake_all 을 끈 뒤** 따로 (같은 도메인에 fake_all 을 또 띄우고 fake DB 를 초기화하기 때문):

```bash
cd ~/3rd_project_ws/src/repair_project
REPAIR_SMOKE_DIR=$(mktemp -d) ./test.sh --smoke                  # 기록은 임시 폴더에 (내 /tmp/repair_fake.db 보존)
```

smoke 는 로봇 운반 · 회수만 본다. 장비는 GUI 버튼으로 따로 ([TESTING](TESTING.md)).

작업자 웹까지: `fake_all.launch.py web:=true` → 같은 네트워크에서 `http://<PC IP>:8080`. ROS 없이 화면만: `cd applications/repair_web/web && python3 -m http.server 8080` → `?demo=1`.

### 3-2. 한 PC · 내 파트만 진짜 (집 · 주말)

[MERGE.md 「집 PC 단독 테스트」](MERGE.md) 순서 그대로. 단독 시험이므로 **모든 터미널에 본인 도메인** (`ROS_DOMAIN_ID=<ID> run_isaac.sh` · ROS 터미널은 `export ROS_DOMAIN_ID=<ID>`). 요약:

```bash
isaacpjt/repair_shop/run_isaac.sh                              # 터미널 1 · 창 뜨면 Play
ros2 launch repair_bringup pc_a.launch.py robots:=robot1       # 터미널 2 · 주행 + 팔 + 장비 (fake_nav:=true / fake_manip:=true / equipment:=false)
ros2 launch repair_bringup pc_c.launch.py use_fake:=true       # 터미널 3 · 비전 (본인이 비전이면 use_fake 빼기)
ros2 launch repair_bringup pc_b.launch.py                      # 터미널 4 · 관제 + GUI
ros2 run repair_control cli request driver --robots robot1     # 또는 GUI
```

### 3-3. 통합 (PC 3대 · 유선 · 예전 방식)

| PC | 터미널 | 명령 |
|---|---|---|
| A (GPU) | 1 | `isaacpjt/repair_shop/run_isaac.sh` → Play |
| A | 2 | `source setup_env.sh a` → `ros2 launch repair_bringup pc_a.launch.py robots:=robot1,robot2` |
| C (비전) | 1 | `source setup_env.sh c` → `ros2 launch repair_bringup pc_c.launch.py` |
| B (관제) | 1 | `source setup_env.sh b` → `ros2 launch repair_bringup pc_b.launch.py web:=true robots:=robot1,robot2` |

PC A 는 장비 bridge(`lift_1,lift_2,car_1,car_2`)를 기본 포함한다. 따로 띄우려면 `equipment:=false`.

세 PC 가 같은 커밋인지 먼저: `git rev-parse --short HEAD`. **PC A 와 PC B 의 `robots:=` 는 같게** — 관제는 그 로봇에만 작업을 보낸다 (안 띄운 로봇에 배정되는 걸 막음). 안 되는 파트는 그 launch 만 fake 로 바꿔 계속 (`fake_nav:=true` · `fake_manip:=true` · `use_fake:=true`).

시뮬레이션을 Stop 후 초기 상태로 다시 시연하려면 [수동 재시작 절차](SIM_RESTART_RUNBOOK.md)를 따른다.

## 4. 자주 막히는 것

| 증상 | 확인 |
|---|---|
| 다른 PC 토픽이 안 보임 | 같은 `ROS_DOMAIN_ID` · 유선 IP 가 whitelist 에 있는지 · 같은 커밋 · 클린 빌드 |
| Isaac 이 켜지자마자 죽음 | ROS 를 source 한 터미널에서 직접 실행 → `run_isaac.sh` 로 |
| `arm_cmd` 응답 없음 | Isaac 재시작했으면 관제 · robot.launch 도 재시작 (번호 초기화) |
| GUI 에 장비가 "연결 없음" | `pc_a` 를 `equipment:=false` 로 켰거나 도메인이 다름 |
| `colcon build` 메시지 오류 | 인터페이스 변경 후 클린 빌드 안 함 |
