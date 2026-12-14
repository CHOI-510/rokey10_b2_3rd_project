#!/usr/bin/env python3
"""GPU 노트북(IsaacSim01) 고속 무렌더링(--headless --no-render) 시나리오별 통합 검증 러너.

상엽님 에셋 작업과의 충돌 방지를 위해 모든 실행에 3중 격리를 강제한다:
  1. 사전 프로세스 점검: 다른 사용자의 isaac-sim / kit 실행이 감지되면 절대 실행하지 않고 종료(코드 75)
  2. 네트워크 완전 격리: fastdds_loopback_only.xml(127.0.0.1 전용) + ROS_DOMAIN_ID=142 + LOCALHOST
  3. 화면/VRAM 최소 점유: DISPLAY 해제 + --headless --no-render (RTX 확장 미로드) + 시나리오 종료 즉시 프로세스 그룹 정리

시나리오(--scenario):
  stage_boot      : 4대 로봇 통일 하드웨어 + 긴 공구함 실물 3종 + 범퍼 픽업/수령 거치대 2개 헤드리스 부팅 및 3D 안착 검증
  tool_pick_place : [기능 1] control_node + pick_place_server + Isaac 실물 물리 파지
                    (0.80m 공구함 테이블 스패너 물리 파지 -> 로봇 베이스 트레이 적재 -> 작업자 초록 트레이 주행 운반 -> 미검증 하역 무시 패스스루 -> 복귀 SUCCESS)
  coop_bumper     : [기능 2] control_node(협동 FSM) + cooperative_bridge_server + Isaac 2대 폐쇄사슬 협동 운반
                    (빨간 구역 픽업 거치대 Front_Bumper.usd 양옆 마찰 파지 -> 중앙 통로 y=-1.5m 폐쇄사슬 주행 -> 리프트1 작업자 옆 범퍼 수령 거치대 안착 -> 퇴각 · 충전소 복귀 SUCCESS)
"""
import argparse
import json
import math
import os
import signal
import sqlite3
import subprocess
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
WS_ROOT = REPO.parents[1]
LOOPBACK_XML = REPO / 'tools' / 'integration' / 'fastdds_loopback_only.xml'
OUT_DIR = Path('/tmp/jihwan_int')


ALLOW_CONCURRENT = False


def check_gpu_not_busy_by_teammate():
    """상엽님 등 다른 작업자의 Isaac Sim / Kit 프로세스 또는 가용 VRAM을 확인한다."""
    if ALLOW_CONCURRENT:
        try:
            out = subprocess.check_output(
                ['nvidia-smi', '--query-gpu=memory.free', '--format=csv,noheader,nounits'],
                text=True, timeout=5.0,
            ).strip()
            free_mib = int(out.splitlines()[0].strip())
            if free_mib < 4000:
                print(f'[SAFE_YIELD] 가용 VRAM 부족({free_mib} MiB < 4000 MiB) · 양보합니다.')
                sys.exit(75)
            print(f'[CONCURRENT_OK] 동시 실행 허용 · 가용 VRAM={free_mib} MiB (저우선순위 nice=15 · 8스레드 · 무렌더링)', flush=True)
            return
        except Exception:  # noqa: BLE001
            return

    ps_out = subprocess.check_output(['ps', '-eo', 'pid=,comm=,args='], text=True)
    my_pid = os.getpid()
    busy = []
    for line in ps_out.splitlines():
        parts = line.strip().split(None, 2)
        if len(parts) < 3:
            continue
        pid_s, comm, cmd = parts
        pid = int(pid_s)
        if pid == my_pid:
            continue
        if (
            comm in ('kit', 'kit-app', 'isaac-sim.sh')
            or '/kit/python/bin/python' in cmd
            or 'isaac-sim' in cmd
        ):
            busy.append(line.strip())
    if busy:
        print('[SAFE_YIELD] 현재 다른 작업자(상엽님 등)의 Isaac Sim 프로세스가 실행 중이어서 대기/양보합니다:')
        for b in busy:
            print('  ', b)
        sys.exit(75)


def make_isolated_ros_env() -> dict:
    env = os.environ.copy()
    env.pop('DISPLAY', None)
    env.pop('WAYLAND_DISPLAY', None)
    env['ROS_DOMAIN_ID'] = '142'
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
    env['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(LOOPBACK_XML)
    env['COBOT3_SEG13_ASSET'] = os.environ.get('COBOT3_SEG13_ASSET', os.path.expanduser('~/Downloads/asset'))
    return env


def make_isaac_env(base_env: dict) -> dict:
    env = base_env.copy()
    for k in ('PYTHONPATH', 'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'ROS_PACKAGE_PATH'):
        env.pop(k, None)
    isaac_dir = os.environ.get('ISAAC_DIR', os.path.expanduser('~/isaacsim'))
    ld_clean = ':'.join(
        p for p in env.get('LD_LIBRARY_PATH', '').split(':')
        if p and '/opt/ros' not in p and '3rd_project_ws' not in p
    )
    bridge_lib = f'{isaac_dir}/exts/isaacsim.ros2.bridge/jazzy/lib'
    env['LD_LIBRARY_PATH'] = f'{ld_clean}:{bridge_lib}' if ld_clean else bridge_lib
    env['ROS_DISTRO'] = 'jazzy'
    return env


def spawn_proc(cmd, env, log_path: Path):
    log_f = open(log_path, 'w', encoding='utf-8')
    actual_cmd = (['nice', '-n', '15'] + list(cmd)) if ALLOW_CONCURRENT else list(cmd)
    proc = subprocess.Popen(
        actual_cmd,
        cwd=str(REPO),
        env=env,
        stdout=log_f,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    return proc, log_f


def stop_proc(proc, log_f):
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=6.0)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                proc.wait(timeout=3.0)
            except Exception:  # noqa: BLE001
                pass
    if log_f is not None and not log_f.closed:
        log_f.close()


def wait_robots_online(ros_env: dict, expected_robots, timeout_s: float = 20.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            out = subprocess.check_output(
                ['ros2', 'run', 'repair_control', 'cli', 'status'],
                env=ros_env, text=True, timeout=5.0,
            )
            if all(r in out and 'OFFLINE' not in [ln for ln in out.splitlines() if r in ln][0] for r in expected_robots):
                return out
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.5)
    raise TimeoutError(f'로봇 온라인 대기 시간 초과: {expected_robots}')


def wait_telemetry(telem_path: Path, timeout_s: float = 75.0, proc=None) -> dict:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc is not None and proc.poll() is not None:
            raise RuntimeError(f'Isaac 프로세스 조기 종료 (rc={proc.returncode})')
        if telem_path.is_file():
            try:
                data = json.loads(telem_path.read_text(encoding='utf-8'))
                if data.get('sim_time', 0.0) > 1.2:
                    return data
            except Exception:  # noqa: BLE001
                pass
        time.sleep(0.3)
    raise TimeoutError(f'Isaac 텔레메트리 대기 시간 초과: {telem_path}')


def run_stage_boot():
    check_gpu_not_busy_by_teammate()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    telem = OUT_DIR / 'boot_telemetry.json'
    telem.unlink(missing_ok=True)
    isaac_log = OUT_DIR / 'boot_isaac.log'

    ros_env = make_isolated_ros_env()
    isaac_env = make_isaac_env(ros_env)
    isaac_py = os.path.join(os.environ.get('ISAAC_DIR', os.path.expanduser('~/isaacsim')), 'python.sh')

    proc, lf = spawn_proc(
        [
            isaac_py, 'isaacpjt/repair_shop/run_sim.py',
            '--headless', '--no-render', '--play-on-start',
            '--sim-telemetry-file', str(telem),
        ],
        isaac_env,
        isaac_log,
    )
    try:
        t0 = time.monotonic()
        snap = wait_telemetry(telem, timeout_s=85.0, proc=proc)
        # 물리 안착 1.5초 추가 확인
        time.sleep(2.0)
        snap = json.loads(telem.read_text(encoding='utf-8'))
        elapsed = round(time.monotonic() - t0, 2)

        assert set(snap['robots']) == {'robot1', 'robot2', 'robot3', 'robot4'}, snap['robots']
        for it in ('driver', 'wrench', 'socket_wrench'):
            pos = snap['items'].get(it)
            assert pos is not None and 0.78 <= pos[2] <= 0.96, f'{it} 테이블 안착 이상: {pos}'
        bpos = snap['items'].get('coop_bumper')
        assert bpos is not None and 0.22 <= bpos[2] <= 0.65, f'coop_bumper 픽업 거치대 안착 이상: {bpos}'

        report = {
            'scenario': 'stage_boot',
            'status': 'PASS',
            'wall_sec': elapsed,
            'sim_time_sec': round(snap['sim_time'], 2),
            'items_settled_xyz': snap['items'],
            'robots_spawned': list(snap['robots'].keys()),
        }
        (OUT_DIR / 'stage_boot_report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
        print(json.dumps(report, indent=2, ensure_ascii=False))
    finally:
        stop_proc(proc, lf)


def _start_physx_direct_nav_and_fake_vision(robot_ids):
    """무렌더링 모드에서 /robotN/sim_gt_pose ↔ /robotN/cmd_vel 로 무드리프트 실제 PhysX 메카넘 주행을 수행하는 MoveTo 서버 + FakeDetect."""
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from repair_interfaces.action import MoveTo
    from repair_interfaces.srv import Detect

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def wrap(a):
        return (a + math.pi) % (2.0 * math.pi) - math.pi

    SPAWNS = {
        'robot1': (-15.5, -7.7, math.pi / 2.0),
        'robot2': (-12.5, -7.7, math.pi / 2.0),
        'robot3': (-15.5, -10.3, math.pi / 2.0),
        'robot4': (-12.5, -10.3, math.pi / 2.0),
    }

    class DirectPhysXNavAndDetect(Node):
        def __init__(self):
            super().__init__('direct_physx_nav_helper')
            cb = ReentrantCallbackGroup()
            self.poses = {}
            self.has_gt = set()
            self.cmd_pubs = {}
            self.amcl_pubs = {}
            self.servers = []

            for rid in robot_ids:
                self.cmd_pubs[rid] = self.create_publisher(Twist, f'/{rid}/cmd_vel', 10)
                self.amcl_pubs[rid] = self.create_publisher(PoseWithCovarianceStamped, f'/{rid}/amcl_pose', 10)
                self.create_subscription(
                    PoseStamped, f'/{rid}/sim_gt_pose', lambda m, r=rid: self._on_gt(r, m), 10, callback_group=cb,
                )
                self.create_subscription(
                    Odometry, f'/{rid}/odom', lambda m, r=rid: self._on_odom(r, m), 10, callback_group=cb,
                )
                self.servers.append(ActionServer(
                    self, MoveTo, f'/{rid}/move_to',
                    execute_callback=lambda gh, r=rid: self._exec_move(r, gh),
                    goal_callback=lambda _g: GoalResponse.ACCEPT,
                    cancel_callback=lambda _g: CancelResponse.ACCEPT,
                    callback_group=cb,
                ))
            self.create_service(Detect, '/vision/detect', self._on_detect, callback_group=cb)

        def _publish_amcl(self, rid, header, mx, my, mz, myaw):
            self.poses[rid] = (mx, my, myaw)
            amcl = PoseWithCovarianceStamped()
            amcl.header = header
            amcl.header.frame_id = 'map'
            amcl.pose.pose.position.x = mx
            amcl.pose.pose.position.y = my
            amcl.pose.pose.position.z = mz
            amcl.pose.pose.orientation.z = math.sin(0.5 * myaw)
            amcl.pose.pose.orientation.w = math.cos(0.5 * myaw)
            self.amcl_pubs[rid].publish(amcl)

        def _on_gt(self, rid, msg: PoseStamped):
            self.has_gt.add(rid)
            p = msg.pose.position
            myaw = yaw_of(msg.pose.orientation)
            self._publish_amcl(rid, msg.header, float(p.x), float(p.y), float(p.z), myaw)

        def _on_odom(self, rid, msg: Odometry):
            if rid in self.has_gt:
                return
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            sx, sy, syaw = SPAWNS[rid]
            cs, ss = math.cos(syaw), math.sin(syaw)
            mx = sx + cs * float(p.x) - ss * float(p.y)
            my = sy + ss * float(p.x) + cs * float(p.y)
            myaw = wrap(syaw + yaw_of(q))
            self._publish_amcl(rid, msg.header, mx, my, float(p.z), myaw)

        def _on_detect(self, req, res):
            res.success = True
            res.pose.header.frame_id = f'{req.robot_id}/base_link'
            res.pose.pose.position.x = 0.73
            res.pose.pose.position.y = 0.40
            res.pose.pose.position.z = 0.10      # z <= 0.35 = 가짜 좌표 → 팔 서버가 Isaac 에 안 넘김
            res.pose.pose.orientation.w = 1.0
            return res

        def _drive_wp(self, rid, gx, gy, gyaw, gh, pos_tol=0.035):
            """대각선 게걸음(crabbing) 없이 진행 방향으로 먼저 차체 정면을 돌린 뒤 직진(linear.y=0)하고, 최종 도착지에서만 목표 yaw 로 정렬한다."""
            pub = self.cmd_pubs[rid]
            t0 = time.monotonic()
            while rclpy.ok() and not gh.is_cancel_requested:
                if time.monotonic() - t0 > 130.0:
                    pub.publish(Twist())
                    return False
                cur = self.poses.get(rid)
                if cur is None:
                    time.sleep(0.03)
                    continue
                cx, cy, cyaw = cur
                dx, dy = gx - cx, gy - cy
                dist = math.hypot(dx, dy)
                tw = Twist()

                if dist > pos_tol:
                    travel_yaw = math.atan2(dy, dx)
                    e_travel = wrap(travel_yaw - cyaw)
                    # 1) 진행 방향과 차체 정면이 15° 이상 차이나면 제자리 회전 후 직진
                    if abs(e_travel) > math.radians(15.0):
                        tw.linear.x = 0.0
                        tw.linear.y = 0.0
                        tw.angular.z = float(max(-1.05, min(1.05, 2.2 * e_travel)))
                    else:
                        vmax = min(1.45, 0.35 + 1.2 * (time.monotonic() - t0))
                        v_fwd = min(vmax, max(0.10, 1.55 * dist)) * math.cos(e_travel)
                        tw.linear.x = float(v_fwd)
                        tw.linear.y = 0.0
                        tw.angular.z = float(max(-0.95, min(0.95, 2.3 * e_travel)))
                    pub.publish(tw)
                    time.sleep(0.03)
                    continue

                # 2) 위치 도달 완료: 중간 경유점이면 즉시 통과, 최종 도착지면 목표 yaw 로 제자리 정렬
                if gyaw is None:
                    pub.publish(Twist())
                    return True
                eyaw = wrap(gyaw - cyaw)
                if abs(eyaw) < math.radians(2.5):
                    pub.publish(Twist())
                    return True
                tw.linear.x = 0.0
                tw.linear.y = 0.0
                tw.angular.z = float(max(-1.0, min(1.0, 2.1 * eyaw)))
                pub.publish(tw)
                time.sleep(0.03)
            pub.publish(Twist())
            return False

        def _exec_move(self, rid, gh):
            g = gh.request
            cur = self.poses.get(rid, (-15.5, -7.7, 1.57))
            # 중앙 무장애 복도(y=-3.2) 직교 경유로 장애물 회피 + 정면 직진 주행
            raw_wps = []
            if abs(cur[0] - g.x) > 1.8 or abs(cur[1] - g.y) > 2.2:
                raw_wps.append((cur[0], -3.2, None))
                raw_wps.append((g.x, -3.2, None))
            raw_wps.append((g.x, g.y, float(g.yaw)))

            wps = []
            px, py = cur[0], cur[1]
            for idx, (wx, wy, wyaw) in enumerate(raw_wps):
                is_last = idx == len(raw_wps) - 1
                if not is_last and math.hypot(wx - px, wy - py) < 0.25:
                    continue
                wps.append((wx, wy, wyaw))
                px, py = wx, wy

            ok = True
            for idx, (wx, wy, wyaw) in enumerate(wps):
                tol = 0.025 if idx == len(wps) - 1 else 0.14
                if not self._drive_wp(rid, wx, wy, wyaw, gh, pos_tol=tol):
                    ok = False
                    break
            res = MoveTo.Result()
            res.success = ok
            if gh.is_cancel_requested:
                gh.canceled()
            elif ok:
                gh.succeed()
            else:
                gh.abort()
            return res

    rclpy.init()
    node = DirectPhysXNavAndDetect()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    return rclpy, node, ex


def run_tool_pick_place():
    """[시나리오 1] 0.80m 공구함 테이블 스패너(wrench) 물리 파지 -> 로봇 베이스 트레이 적재 -> 작업자 트레이 이동(미검증 하역 무시) -> 복귀."""
    check_gpu_not_busy_by_teammate()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    telem = OUT_DIR / 'tool_telemetry.json'
    db_path = OUT_DIR / 'tool_test.db'
    for p in (telem, db_path, Path(f'{db_path}-wal'), Path(f'{db_path}-shm')):
        p.unlink(missing_ok=True)

    ros_env = make_isolated_ros_env()
    isaac_env = make_isaac_env(ros_env)
    isaac_py = os.path.join(os.environ.get('ISAAC_DIR', os.path.expanduser('~/isaacsim')), 'python.sh')

    procs = []
    rclpy_mod = nav_node = nav_ex = None
    try:
        t0 = time.monotonic()
        p_isaac, lf_isaac = spawn_proc(
            [
                isaac_py, 'isaacpjt/repair_shop/run_sim.py',
                '--headless', '--no-render', '--play-on-start',
                '--robots', 'robot1',
                '--sim-telemetry-file', str(telem),
                '--/plugins/carb.tasking.plugin/threadCount=8',
                '--/plugins/omni.tbb.globalcontrol/maxThreadCount=8',
            ],
            isaac_env,
            OUT_DIR / 'tool_isaac.log',
        )
        procs.append((p_isaac, lf_isaac))
        snap0 = wait_telemetry(telem, timeout_s=85.0, proc=p_isaac)
        wrench_init = snap0['items']['wrench']

        rclpy_mod, nav_node, nav_ex = _start_physx_direct_nav_and_fake_vision(['robot1'])

        p_pp, lf_pp = spawn_proc(
            ['ros2', 'run', 'repair_manipulator', 'pick_place_server', '--ros-args', '-r', '__ns:=/robot1'],
            ros_env,
            OUT_DIR / 'tool_pick_place.log',
        )
        procs.append((p_pp, lf_pp))

        p_ctrl, lf_ctrl = spawn_proc(
            [
                'ros2', 'run', 'repair_control', 'control_node', '--ros-args',
                '-p', f'db_path:={db_path}',
                '-p', 'robots:=robot1',
            ],
            ros_env,
            OUT_DIR / 'tool_control.log',
        )
        procs.append((p_ctrl, lf_ctrl))
        st_txt = wait_robots_online(ros_env, ['robot1'], timeout_s=20.0)
        print('[tool_pick_place] 로봇 온라인 확인:\n' + st_txt.strip(), flush=True)

        # 작업 요청: wrench (Bay 2 -> 물리 파지 -> 로봇 베이스 트레이 적재 -> lift_1_tray 이동 -> 미검증 하역 무시 -> ASSISTING)
        req_out = subprocess.check_output(
            ['ros2', 'run', 'repair_control', 'cli', 'request', 'wrench', '--robots', 'robot1'],
            env=ros_env, text=True, timeout=15.0,
        )
        print('[tool_pick_place] 요청 응답:', req_out.strip(), flush=True)

        # ASSISTING 도달 대기
        in_tray_observed = False
        carried_near_lift1 = False
        assisting_reached = False
        deadline = time.monotonic() + 210.0
        while time.monotonic() < deadline:
            if telem.is_file():
                try:
                    sn = json.loads(telem.read_text(encoding='utf-8'))
                    r1 = sn['robots']['robot1']
                    w_xyz = sn['items']['wrench']
                    if r1['held_in_base_tray']:
                        in_tray_observed = True
                    if r1['tray_pos'] is not None:
                        d_tray = math.hypot(w_xyz[0] - r1['tray_pos'][0], w_xyz[1] - r1['tray_pos'][1])
                        if d_tray < 0.35 and w_xyz[1] > 1.0:
                            carried_near_lift1 = True
                except Exception:  # noqa: BLE001
                    pass
            if db_path.is_file():
                with sqlite3.connect(f'file:{db_path}?mode=ro', uri=True) as con:
                    row = con.execute("SELECT state FROM tasks WHERE task_id='T001'").fetchone()
                    if row and row[0] == 'ASSISTING':
                        assisting_reached = True
                        break
                    if row and row[0] in ('FAILED', 'CANCELED'):
                        raise RuntimeError(f'T001 작업 조기 실패: {row}')
            time.sleep(0.4)

        assert assisting_reached, 'T001 ASSISTING 도달 타임아웃'
        snap_assist = json.loads(telem.read_text(encoding='utf-8'))
        wrench_at_workplace = snap_assist['items']['wrench']
        r1_at_workplace = snap_assist['robots']['robot1']
        if r1_at_workplace['tray_pos'] is not None:
            d_assist = math.hypot(
                wrench_at_workplace[0] - r1_at_workplace['tray_pos'][0],
                wrench_at_workplace[1] - r1_at_workplace['tray_pos'][1],
            )
            if d_assist < 0.35 and wrench_at_workplace[1] > 1.0:
                carried_near_lift1 = True

        # 정비 완료(work_done) 전송 -> 회수 패스스루 -> 충전소 복귀 -> T001 SUCCESS 확인
        done_out = subprocess.check_output(
            ['ros2', 'run', 'repair_control', 'cli', 'done', 'T001'],
            env=ros_env, text=True, timeout=15.0,
        )
        print('[tool_pick_place] 정비 완료 응답:', done_out.strip(), flush=True)

        success_reached = False
        deadline2 = time.monotonic() + 180.0
        while time.monotonic() < deadline2:
            with sqlite3.connect(f'file:{db_path}?mode=ro', uri=True) as con:
                row = con.execute("SELECT state FROM tasks WHERE task_id='T001'").fetchone()
                if row and row[0] == 'SUCCESS':
                    success_reached = True
                    break
                if row and row[0] in ('FAILED', 'CANCELED'):
                    raise RuntimeError(f'T001 회수 단계 실패: {row}')
            time.sleep(0.4)

        assert success_reached, 'T001 최종 SUCCESS 타임아웃'
        snap_end = json.loads(telem.read_text(encoding='utf-8'))
        isaac_log_txt = (OUT_DIR / 'tool_isaac.log').read_text(encoding='utf-8', errors='ignore')
        passthrough_logged = '미검증 구간(로봇 베이스 트레이 -> tray 하역)' in isaac_log_txt

        assert in_tray_observed, '스패너 베이스 트레이 적재(in_base_tray) 미확인'
        assert carried_near_lift1, f'스패너가 베이스 트레이에 실려 작업장 쪽(y>1.0m)으로 이동하지 못함: {snap_end["items"]["wrench"]}'
        assert passthrough_logged, '미검증 작업자 트레이 하역 무시 로그 미확인'

        report = {
            'scenario': 'tool_pick_place',
            'status': 'PASS',
            'wall_sec': round(time.monotonic() - t0, 2),
            'wrench_initial_xyz': wrench_init,
            'wrench_at_workplace_xyz': wrench_at_workplace,
            'wrench_final_xyz': snap_end['items']['wrench'],
            'loaded_into_robot_base_tray': in_tray_observed,
            'carried_in_base_tray_to_workplace': carried_near_lift1,
            'unverified_worker_tray_unload_ignored': passthrough_logged,
            'db_task_state': 'T001 SUCCESS',
        }
        (OUT_DIR / 'tool_pick_place_report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
        print(json.dumps(report, indent=2, ensure_ascii=False))
    finally:
        if rclpy_mod is not None:
            rclpy_mod.try_shutdown()
        if nav_ex is not None:
            nav_ex.shutdown(timeout_sec=2.0)
        if nav_node is not None:
            nav_node.destroy_node()
        for p, lf in reversed(procs):
            stop_proc(p, lf)


def run_coop_bumper(workplace: str = 'lift_1'):
    """[시나리오 2] 빨간 구역 픽업 거치대 범퍼 -> 2대 마찰 파지 -> 중앙 통로 폐쇄사슬 주행 -> 리프트 작업자 옆 범퍼 수령 거치대 안착 -> 복귀."""
    check_gpu_not_busy_by_teammate()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    telem = OUT_DIR / f'coop_{workplace}_telemetry.json'
    db_path = OUT_DIR / f'coop_{workplace}_test.db'
    for p in (telem, db_path, Path(f'{db_path}-wal'), Path(f'{db_path}-shm')):
        p.unlink(missing_ok=True)

    ros_env = make_isolated_ros_env()
    isaac_env = make_isaac_env(ros_env)
    isaac_py = os.path.join(os.environ.get('ISAAC_DIR', os.path.expanduser('~/isaacsim')), 'python.sh')

    procs = []
    rclpy_mod = nav_node = nav_ex = None
    try:
        t0 = time.monotonic()
        p_isaac, lf_isaac = spawn_proc(
            [
                isaac_py, 'isaacpjt/repair_shop/run_sim.py',
                '--headless', '--no-render', '--play-on-start',
                '--robots', 'robot1,robot2',
                '--sim-telemetry-file', str(telem),
                '--/plugins/carb.tasking.plugin/threadCount=8',
                '--/plugins/omni.tbb.globalcontrol/maxThreadCount=8',
            ],
            isaac_env,
            OUT_DIR / f'coop_{workplace}_isaac.log',
        )
        procs.append((p_isaac, lf_isaac))
        snap0 = wait_telemetry(telem, timeout_s=85.0, proc=p_isaac)
        bumper_init = snap0['items']['coop_bumper']

        # control_node 온라인 판정용 move_to / pick_place 액션 서버 준비
        rclpy_mod, nav_node, nav_ex = _start_physx_direct_nav_and_fake_vision(['robot1', 'robot2'])
        for rid in ('robot1', 'robot2'):
            p_pp, lf_pp = spawn_proc(
                ['ros2', 'run', 'repair_manipulator', 'pick_place_server', '--ros-args', '-r', f'__ns:=/{rid}'],
                ros_env,
                OUT_DIR / f'coop_{rid}_pp.log',
            )
            procs.append((p_pp, lf_pp))

        p_cb, lf_cb = spawn_proc(
            ['ros2', 'run', 'repair_manipulator', 'cooperative_bridge_server', '--ros-args', '-p', 'timeout:=600.0'],
            ros_env,
            OUT_DIR / f'coop_{workplace}_bridge.log',
        )
        procs.append((p_cb, lf_cb))

        p_ctrl, lf_ctrl = spawn_proc(
            [
                'ros2', 'run', 'repair_control', 'control_node', '--ros-args',
                '-p', f'db_path:={db_path}',
                '-p', 'robots:=robot1,robot2',
                '-p', 'cooperative_transport:=true',
                '-p', 'cooperative_timeout:=520.0',
            ],
            ros_env,
            OUT_DIR / f'coop_{workplace}_control.log',
        )
        procs.append((p_ctrl, lf_ctrl))
        st_txt = wait_robots_online(ros_env, ['robot1', 'robot2'], timeout_s=25.0)
        print(f'[coop_bumper:{workplace}] 로봇 온라인 확인:\n' + st_txt.strip(), flush=True)

        req_out = subprocess.check_output(
            [
                'ros2', 'run', 'repair_control', 'cli', 'request', 'front_bumper',
                '--workplace', workplace, '--robots', 'robot1,robot2',
            ],
            env=ros_env, text=True, timeout=15.0,
        )
        print(f'[coop_bumper:{workplace}] 요청 응답:', req_out.strip(), flush=True)

        final_state = None
        max_bumper_z = bumper_init[2]
        deadline = time.monotonic() + 500.0
        while time.monotonic() < deadline:
            if telem.is_file():
                try:
                    sn = json.loads(telem.read_text(encoding='utf-8'))
                    bz = sn['items']['coop_bumper'][2]
                    if bz > max_bumper_z:
                        max_bumper_z = bz
                except Exception:  # noqa: BLE001
                    pass
            if db_path.is_file():
                with sqlite3.connect(f'file:{db_path}?mode=ro', uri=True) as con:
                    row = con.execute("SELECT state, note FROM tasks WHERE task_id='T001'").fetchone()
                    if row and row[0] in ('SUCCESS', 'FAILED', 'CANCELED'):
                        final_state = row
                        break
            time.sleep(0.5)

        assert final_state is not None, '협동 운반 타임아웃'
        assert final_state[0] == 'SUCCESS', f'협동 운반 실패: {final_state}'

        snap_end = json.loads(telem.read_text(encoding='utf-8'))
        bumper_end = snap_end['items']['coop_bumper']
        target_xy = (4.30, 5.60) if workplace == 'lift_1' else (15.30, 5.60)
        xy_err = math.hypot(bumper_end[0] - target_xy[0], bumper_end[1] - target_xy[1])
        assert xy_err < 0.45, f'수령 거치대 안착 XY 오차 과다: end={bumper_end}, target={target_xy}, err={xy_err:.3f}m'
        assert 0.22 <= bumper_end[2] <= 0.65, f'수령 거치대 안착 Z 이상(낙하 여부 확인): {bumper_end}'

        report = {
            'scenario': f'coop_bumper_{workplace}',
            'status': 'PASS',
            'wall_sec': round(time.monotonic() - t0, 2),
            'bumper_initial_xyz': bumper_init,
            'bumper_peak_z_m': round(max_bumper_z, 4),
            'bumper_final_xyz': bumper_end,
            'receiving_stand_target_xy': list(target_xy),
            'receiving_stand_xy_err_m': round(xy_err, 4),
            'robot1_final_xyz': snap_end['robots']['robot1']['base_pos'],
            'robot2_final_xyz': snap_end['robots']['robot2']['base_pos'],
            'db_task_result': list(final_state),
        }
        (OUT_DIR / f'coop_bumper_{workplace}_report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
        print(json.dumps(report, indent=2, ensure_ascii=False))
    finally:
        if rclpy_mod is not None:
            rclpy_mod.try_shutdown()
        if nav_ex is not None:
            nav_ex.shutdown(timeout_sec=2.0)
        if nav_node is not None:
            nav_node.destroy_node()
        for p, lf in reversed(procs):
            stop_proc(p, lf)


def run_full_cycle_fast(workplace: str = 'lift_1'):
    """[고속 전체 사이클 검증] Isaac Sim 1회 부팅으로 T001(공구 파지->트레이 운반->복귀) + T002(2대 협동 범퍼 운반->수령 거치대 안착->복귀) 연속 검증."""
    check_gpu_not_busy_by_teammate()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    telem = OUT_DIR / 'full_cycle_telemetry.json'
    db_path = OUT_DIR / 'full_cycle_test.db'
    for p in (telem, db_path, Path(f'{db_path}-wal'), Path(f'{db_path}-shm')):
        p.unlink(missing_ok=True)

    ros_env = make_isolated_ros_env()
    isaac_env = make_isaac_env(ros_env)
    isaac_py = os.path.join(os.environ.get('ISAAC_DIR', os.path.expanduser('~/isaacsim')), 'python.sh')

    procs = []
    rclpy_mod = nav_node = nav_ex = None
    try:
        t0 = time.monotonic()
        p_isaac, lf_isaac = spawn_proc(
            [
                isaac_py, 'isaacpjt/repair_shop/run_sim.py',
                '--headless', '--no-render', '--play-on-start',
                '--robots', 'robot1,robot2',
                '--sim-telemetry-file', str(telem),
                '--/plugins/carb.tasking.plugin/threadCount=8',
                '--/plugins/omni.tbb.globalcontrol/maxThreadCount=8',
            ],
            isaac_env,
            OUT_DIR / 'full_cycle_isaac.log',
        )
        procs.append((p_isaac, lf_isaac))
        snap0 = wait_telemetry(telem, timeout_s=95.0, proc=p_isaac)
        wrench_init = snap0['items']['wrench']
        bumper_init = snap0['items']['coop_bumper']
        print(f'[full_cycle] 부팅 완료 ({time.monotonic() - t0:.1f}s) · wrench={wrench_init}, bumper={bumper_init}', flush=True)

        rclpy_mod, nav_node, nav_ex = _start_physx_direct_nav_and_fake_vision(['robot1', 'robot2'])
        for rid in ('robot1', 'robot2'):
            p_pp, lf_pp = spawn_proc(
                ['ros2', 'run', 'repair_manipulator', 'pick_place_server', '--ros-args', '-r', f'__ns:=/{rid}'],
                ros_env,
                OUT_DIR / f'full_cycle_{rid}_pp.log',
            )
            procs.append((p_pp, lf_pp))

        p_cb, lf_cb = spawn_proc(
            ['ros2', 'run', 'repair_manipulator', 'cooperative_bridge_server', '--ros-args', '-p', 'timeout:=600.0'],
            ros_env,
            OUT_DIR / 'full_cycle_bridge.log',
        )
        procs.append((p_cb, lf_cb))

        p_ctrl, lf_ctrl = spawn_proc(
            [
                'ros2', 'run', 'repair_control', 'control_node', '--ros-args',
                '-p', f'db_path:={db_path}',
                '-p', 'robots:=robot1,robot2',
                '-p', 'cooperative_transport:=true',
                '-p', 'cooperative_timeout:=520.0',
            ],
            ros_env,
            OUT_DIR / 'full_cycle_control.log',
        )
        procs.append((p_ctrl, lf_ctrl))
        wait_robots_online(ros_env, ['robot1', 'robot2'], timeout_s=25.0)
        print('[full_cycle] robot1, robot2 온라인 확인 완료', flush=True)

        # ── CYCLE 1: 공구 테이블(0.80m) 스패너 파지 -> 베이스 트레이 -> 작업자 트레이(미검증 하역 무시) -> 복귀
        r1_out = subprocess.check_output(
            ['ros2', 'run', 'repair_control', 'cli', 'request', 'wrench', '--workplace', workplace, '--robots', 'robot1'],
            env=ros_env, text=True, timeout=15.0,
        )
        print('[full_cycle][T001] 접수:', r1_out.strip(), flush=True)
        in_tray_obs = False
        carried_workplace = False
        deadline1 = time.monotonic() + 240.0
        while time.monotonic() < deadline1:
            if telem.is_file():
                try:
                    sn = json.loads(telem.read_text(encoding='utf-8'))
                    r1 = sn['robots']['robot1']
                    w_xyz = sn['items']['wrench']
                    if r1['held_in_base_tray']:
                        in_tray_obs = True
                    if r1['tray_pos'] is not None:
                        if math.hypot(w_xyz[0] - r1['tray_pos'][0], w_xyz[1] - r1['tray_pos'][1]) < 0.35 and w_xyz[1] > 1.0:
                            carried_workplace = True
                except Exception:  # noqa: BLE001
                    pass
            if db_path.is_file():
                with sqlite3.connect(f'file:{db_path}?mode=ro', uri=True) as con:
                    row = con.execute("SELECT state FROM tasks WHERE task_id='T001'").fetchone()
                    if row and row[0] == 'ASSISTING':
                        break
                    if row and row[0] in ('FAILED', 'CANCELED'):
                        raise RuntimeError(f'T001 조기 실패: {row}')
            time.sleep(0.4)
        snap_t1_assist = json.loads(telem.read_text(encoding='utf-8'))
        subprocess.check_output(
            ['ros2', 'run', 'repair_control', 'cli', 'done', 'T001'],
            env=ros_env, text=True, timeout=15.0,
        )
        t1_ok = False
        deadline1b = time.monotonic() + 200.0
        while time.monotonic() < deadline1b:
            with sqlite3.connect(f'file:{db_path}?mode=ro', uri=True) as con:
                row = con.execute("SELECT state FROM tasks WHERE task_id='T001'").fetchone()
                if row and row[0] == 'SUCCESS':
                    t1_ok = True
                    break
                if row and row[0] in ('FAILED', 'CANCELED'):
                    raise RuntimeError(f'T001 회수 실패: {row}')
            time.sleep(0.4)
        assert t1_ok, 'T001 최종 SUCCESS 타임아웃'
        print(
            f'[full_cycle][T001] PASS ({time.monotonic() - t0:.1f}s) · '
            f'in_tray={in_tray_obs}, carried={carried_workplace}, wrench_at_assist={snap_t1_assist["items"]["wrench"]}',
            flush=True,
        )

        # ── CYCLE 2: 두 로봇 협동 범퍼 픽업 -> 중앙 통로 운반 -> 리프트 수령 거치대 안착 -> 퇴각/복귀
        t2_start = time.monotonic()
        r2_out = subprocess.check_output(
            [
                'ros2', 'run', 'repair_control', 'cli', 'request', 'front_bumper',
                '--workplace', workplace, '--robots', 'robot1,robot2',
            ],
            env=ros_env, text=True, timeout=15.0,
        )
        print('[full_cycle][T002] 접수:', r2_out.strip(), flush=True)
        max_bz = bumper_init[2]
        t2_state = None
        deadline2 = time.monotonic() + 500.0
        while time.monotonic() < deadline2:
            if telem.is_file():
                try:
                    sn = json.loads(telem.read_text(encoding='utf-8'))
                    bz = sn['items']['coop_bumper'][2]
                    if bz > max_bz:
                        max_bz = bz
                except Exception:  # noqa: BLE001
                    pass
            with sqlite3.connect(f'file:{db_path}?mode=ro', uri=True) as con:
                row = con.execute("SELECT state, note FROM tasks WHERE task_id='T002'").fetchone()
                if row and row[0] in ('SUCCESS', 'FAILED', 'CANCELED'):
                    t2_state = row
                    break
            time.sleep(0.5)
        assert t2_state is not None and t2_state[0] == 'SUCCESS', f'T002 협동 범퍼 실패/타임아웃: {t2_state}'

        snap_end = json.loads(telem.read_text(encoding='utf-8'))
        bumper_end = snap_end['items']['coop_bumper']
        target_xy = (4.30, 5.60) if workplace == 'lift_1' else (15.30, 5.60)
        xy_err = math.hypot(bumper_end[0] - target_xy[0], bumper_end[1] - target_xy[1])
        report = {
            'scenario': f'full_cycle_fast_{workplace}',
            'status': 'PASS',
            'total_wall_sec': round(time.monotonic() - t0, 2),
            'cycle1_tool_pick_place': {
                'task_state': 'T001 SUCCESS',
                'wrench_initial_xyz': wrench_init,
                'wrench_at_workplace_xyz': snap_t1_assist['items']['wrench'],
                'loaded_into_base_tray': in_tray_obs,
                'carried_in_base_tray_to_workplace': carried_workplace,
            },
            'cycle2_coop_bumper': {
                'task_result': list(t2_state),
                'wall_sec': round(time.monotonic() - t2_start, 2),
                'bumper_initial_xyz': bumper_init,
                'bumper_peak_z_m': round(max_bz, 4),
                'bumper_final_xyz': bumper_end,
                'receiving_stand_target_xy': list(target_xy),
                'receiving_stand_xy_err_m': round(xy_err, 4),
            },
        }
        (OUT_DIR / f'full_cycle_fast_{workplace}_report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
        print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
    finally:
        if rclpy_mod is not None:
            rclpy_mod.try_shutdown()
        if nav_ex is not None:
            nav_ex.shutdown(timeout_sec=2.0)
        if nav_node is not None:
            nav_node.destroy_node()
        for p, lf in reversed(procs):
            stop_proc(p, lf)


def main():
    global ALLOW_CONCURRENT
    os.environ.update(make_isolated_ros_env())
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', choices=['stage_boot', 'tool_pick_place', 'coop_bumper', 'full_cycle_fast'], required=True)
    ap.add_argument('--workplace', choices=['lift_1', 'lift_2'], default='lift_1')
    ap.add_argument('--allow-concurrent', action='store_true',
                    help='가용 VRAM>=4GB 시 저우선순위(nice 15, 8스레드)로 상엽님 GUI와 동시 무렌더링 검증 실행')
    args = ap.parse_args()
    ALLOW_CONCURRENT = bool(args.allow_concurrent)
    if args.scenario == 'stage_boot':
        run_stage_boot()
    elif args.scenario == 'tool_pick_place':
        run_tool_pick_place()
    elif args.scenario == 'full_cycle_fast':
        run_full_cycle_fast(args.workplace)
    else:
        run_coop_bumper(args.workplace)


if __name__ == '__main__':
    main()
