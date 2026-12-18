#!/usr/bin/env python3
"""One-command 60 Hz GUI + ROS 2 launcher and 7-step priority demo orchestrator."""

from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import threading
import time
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]

DEFAULT_ISAAC_DIR = Path('/home/dbwlghks321/Documents/Codex/2026-12-12/new-chat-2/isaacsim')
DEFAULT_VISION_PYTHON = Path('/home/dbwlghks321/3rd_project_ws/envs/seg13/bin/python')
DEFAULT_TOOLBOX_WEIGHTS = Path('/home/dbwlghks321/Downloads/shop_sets_weights_v2/toolbox_AB_seg_v2_best.pt')
DEFAULT_RETAIL_WEIGHTS = Path('/home/dbwlghks321/Downloads/shop_sets_weights_v2/retail_3cls_seg_v2_best.pt')
DEFAULT_WEIGHTS = Path(
    '/home/dbwlghks321/3rd_project_ws/data/seg13/local_root/runs/local/'
    'final_yolo26s-seg_640_e55_color/weights/best.pt'
)
DEFAULT_NAV2_PARAMS = REPO_ROOT / 'robotics/repair_navigation/params/nav2_omni_60hz.yaml'

LIFT1_BAY = (-3.5, 0.8, -0.2, 5.5)
LIFT2_BAY = (7.2, 0.8, 10.8, 5.5)
CHARGER_WAITS = {
    'robot1': (-8.5, -6.8),
    'robot2': (-6.0, -6.8),
    'robot3': (-3.5, -6.8),
}
LIFT_WAITS = {
    'lift_1': (1.5386, -0.02),
    'lift_2': (12.6873, -0.02),
}
ACTIVE_ROBOTS = ('robot1', 'robot2', 'robot3')
SUCTION_ROBOT = 'robot3'

STEP_DESCRIPTIONS = {
    1: '[1/7] 차량 1 리프트 1 입고',
    2: '[2/7] 리프트 1 공구상자 A 요청',
    3: '[3/7] 로봇 주행 중 차량 2 리프트 2 입고 및 동선 자동 대피',
    4: '[4/7] 공구상자 A 공급 완료 및 충전소 복귀',
    5: '[5/7] 리프트 2 공급 (흡착 L·S + 투핑거 공구상자 B · --no-suction 이면 공구상자 B 만)',
    6: '[6/7] 리프트 1 작업대 랜덤 재배치 및 공구상자 정리',
    7: '[7/7] 리프트 2 협동 범퍼 운반 및 충전소 복귀',
}


def in_rect(x: float, y: float, rect: tuple[float, float, float, float]) -> bool:
    """Return True if point (x, y) lies inside axis-aligned rect."""
    return rect[0] <= x <= rect[2] and rect[1] <= y <= rect[3]


def corridor_trigger_reached(robot_state: int, gt_xy: tuple[float, float] | None, moving_state: int) -> bool:
    """Trigger Step 3 car_2 enter once the assigned robot is moving into the main corridor (y > -6.0)."""
    return robot_state == moving_state and gt_xy is not None and gt_xy[1] > -6.0


# Scene states the demo can start from instead of replaying the earlier steps. Each names the item the
# scene starts with on a worker tray (world position in m, 5 mm above the tray to settle; measured in
# runs mp8 and mp13 on 2026-12-18), the handoff control starts with, and the first step it allows.
RESUME_STATES = {
    'supplied': {'item': 'toolbox_A', 'xyz': (1.6664, 2.5439, 0.455), 'handoff': 'lift_1:toolbox_A', 'first_step': 5},
    'cleaned': {'item': 'toolbox_B', 'xyz': (12.6111, 2.5958, 0.455), 'handoff': 'lift_2:toolbox_B', 'first_step': 7},
}


# Vehicles the resume states start with on the lifts, as after steps 1 and 3.
RESUME_VEHICLES = {'car_1': 'lift_1', 'car_2': 'lift_2'}


def resume_state(args) -> dict[str, Any] | None:
    """The scene state selected by --resume-supplied / --resume-cleaned, if any."""
    if getattr(args, 'resume_cleaned', False):
        return RESUME_STATES['cleaned']
    if getattr(args, 'resume_supplied', False):
        return RESUME_STATES['supplied']
    return None


def has_session_handoff(status_snapshot: dict[str, Any], workplace: str, item: str) -> bool:
    """Check whether an active workplace session currently holds an open handoff for item."""
    for session in status_snapshot.get('sessions') or []:
        if session.get('wp') == workplace and item in (session.get('handoffs') or []):
            return True
    return False


def demo_robots(suction: bool) -> tuple[str, ...]:
    """Robots the demo spawns: both grippers, plus the suction robot unless it is left out."""
    return ACTIVE_ROBOTS if suction else tuple(r for r in ACTIVE_ROBOTS if r != SUCTION_ROBOT)


def selected_steps(start_step: int, end_step: int) -> list[int]:
    """Validate and return the inclusive ordered list of requested demo steps."""
    if not (1 <= start_step <= end_step <= 7):
        raise ValueError(f'Invalid step range: start={start_step}, end={end_step} (expected 1 <= start <= end <= 7)')
    return list(range(start_step, end_step + 1))


def host_roles(layout: str, host: str, *, repo_root: Path = REPO_ROOT) -> list[str]:
    """Roles deploy.yaml assigns to this PC in the layout (sim, nav, arm, vision, control)."""
    import yaml

    config = yaml.safe_load((repo_root / 'repair_common/config/deploy.yaml').read_text(encoding='utf-8'))
    layouts = config.get('layouts') or {}
    if layout not in layouts:
        raise ValueError(f'Unknown layout: {layout} (expected one of {", ".join(layouts)})')
    if host not in layouts[layout]:
        raise ValueError(f'Layout {layout} has no host {host} (expected one of {", ".join(layouts[layout])})')
    return list((layouts[layout][host] or {}).get('roles') or [])


def parse_skip_steps(text: str) -> frozenset[int]:
    """Parse a comma-separated list of step numbers to skip (partial re-verification)."""
    try:
        skipped = frozenset(int(part) for part in text.split(',') if part.strip())
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f'invalid step list: {text}') from exc
    if not skipped <= set(range(1, 8)):
        raise argparse.ArgumentTypeError(f'steps must be 1-7: {text}')
    return skipped


def _resolve_existing(explicit: Path | None, env_key: str | None, default_path: Path, label: str, *, required: bool) -> Path:
    if explicit is not None:
        candidate = explicit.expanduser()
    elif env_key and os.environ.get(env_key):
        candidate = Path(os.environ[env_key]).expanduser()
    else:
        candidate = default_path
    if required and not candidate.exists():
        raise FileNotFoundError(f'{label} missing: {candidate}')
    return candidate


def resolve_runtime_paths(args: argparse.Namespace, *, need_launch_assets: bool = True) -> dict[str, Path]:
    """Resolve runtime directories, weight paths, and output paths with timestamped defaults.

    Only the assets of roles this PC launches must exist: Isaac for sim, the vision Python and
    weights for vision, and the Nav2 parameters for nav.
    """
    roles = host_roles(args.layout, args.host) if need_launch_assets else []
    need_sim, need_vision, need_nav = ('sim' in roles), ('vision' in roles), ('nav' in roles)
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    db_path = (args.db_path or Path(f'/tmp/final_demo_run_{stamp}.db')).expanduser()
    launch_log = (args.launch_log or Path(f'/tmp/final_demo_up_{stamp}.log')).expanduser()
    telemetry_file = (args.telemetry_file or Path(f'/tmp/final_demo_sim_telemetry_{stamp}.json')).expanduser()
    report_path = (args.report or Path(f'/tmp/final_demo_report_{stamp}.json')).expanduser()
    measurements_csv = args.measurements_csv
    if measurements_csv is None and os.environ.get('EXPERIMENT_RUN_DIR'):
        measurements_csv = Path(os.environ['EXPERIMENT_RUN_DIR']) / 'measurements.csv'
    elif measurements_csv is not None:
        measurements_csv = measurements_csv.expanduser()

    isaac_dir = _resolve_existing(args.isaac_dir, 'ISAAC_DIR', DEFAULT_ISAAC_DIR, 'ISAAC_DIR', required=need_sim)
    vision_python = _resolve_existing(
        args.vision_python, 'REPAIR_VISION_PYTHON', DEFAULT_VISION_PYTHON, 'REPAIR_VISION_PYTHON', required=need_vision
    )
    toolbox_weights = _resolve_existing(
        args.toolbox_weights, None, DEFAULT_TOOLBOX_WEIGHTS, 'toolbox_weights', required=need_vision
    )
    retail_weights = _resolve_existing(
        args.retail_weights, None, DEFAULT_RETAIL_WEIGHTS, 'retail_weights', required=need_vision
    )
    weights = _resolve_existing(args.weights, None, DEFAULT_WEIGHTS, 'weights', required=need_vision)
    nav2_params_file = _resolve_existing(
        args.nav2_params_file, None, DEFAULT_NAV2_PARAMS, 'nav2_params_file', required=need_nav
    )

    out: dict[str, Path] = {
        'db_path': db_path,
        'launch_log': launch_log,
        'telemetry_file': telemetry_file,
        'report_path': report_path,
        'isaac_dir': isaac_dir,
        'vision_python': vision_python,
        'toolbox_weights': toolbox_weights,
        'retail_weights': retail_weights,
        'weights': weights,
        'nav2_params_file': nav2_params_file,
    }
    if measurements_csv is not None:
        out['measurements_csv'] = measurements_csv
    return out


def build_launch_command(
    args: argparse.Namespace,
    *,
    db_path: Path,
    telemetry_file: Path,
    toolbox_weights: Path,
    retail_weights: Path,
    weights: Path,
    nav2_params_file: Path = DEFAULT_NAV2_PARAMS,
) -> list[str]:
    """Build the verified `ros2 launch repair_bringup up.launch.py` argv for this PC's roles in the layout."""
    isaac_flags = ['--no-cctv', '--physics-lidar', '--sim-telemetry-file', str(telemetry_file)]
    if args.render_every > 1:
        isaac_flags += ['--render-every', str(args.render_every)]
    if args.nav_camera:
        isaac_flags.append('--nav-camera')
    if args.gui_view and not args.headless:
        isaac_flags += ['--gui-view', args.gui_view]
    if args.headless:
        isaac_flags.append('--headless')
    resume = resume_state(args)
    if resume:
        isaac_flags += ['--preplace', resume['item'] + '=' + ','.join(str(v) for v in resume['xyz'])]
        for vehicle, lift in RESUME_VEHICLES.items():
            isaac_flags += ['--park-vehicle', f'{vehicle}={lift}']

    cmd = [
        'ros2', 'launch', 'repair_bringup', 'up.launch.py',
        f'layout:={args.layout}',
        f'host:={args.host}',
        f'robots:={",".join(demo_robots(args.suction))}',
        f'db_path:={db_path}',
        'sensor_odom:=false',
        'lidar_icp:=false',
        'sensor_freshness_sec:=2.5',
        'forward_vision:=false',
        'vision_slowdown:=false',
        'cooperative_transport:=true',
        f'stock_validation:={str(bool(args.stock_validation and args.suction)).lower()}',
        'toolbox_direct_approach:=true',
        'toolbox_supply_only:=true',
        'apply_demo_inventory:=true',
        f'gui:={str(bool(args.gui)).lower()}',
        f'web:={str(bool(args.web)).lower()}',
        'play_on_start:=true',
        f'device:={args.vision_device}',
        f'nav2_params_file:={nav2_params_file}',
        f'toolbox_weights:={toolbox_weights}',
        f'retail_weights:={retail_weights}',
        f'weights:={weights}',
        f'isaac_args:={shlex.join(isaac_flags)}',
    ]
    if resume:
        cmd.append(f"preloaded_handoffs:={resume['handoff']}")
        cmd.append('equipment_start:=' + ','.join(f'{v}:{l}' for v, l in RESUME_VEHICLES.items()))
    return cmd


def build_launch_env(
    args: argparse.Namespace,
    *,
    repo_root: Path,
    isaac_dir: Path,
    vision_python: Path,
    base_env: dict[str, str] | None = None,
) -> dict[str, str]:
    """Construct environment variables required by Isaac Sim + FastDDS + vision python."""
    env = dict(os.environ if base_env is None else base_env)
    if not args.headless:
        env.setdefault('DISPLAY', ':1')
    env['ROS_DOMAIN_ID'] = str(args.domain)
    env.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    whitelist = repo_root / 'fastdds_whitelist.xml'
    if whitelist.is_file():
        env.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', str(whitelist))
    env.setdefault('REPAIR_ARM_WALL_TIMEOUT', '240.0')
    env.setdefault('REPAIR_DETECT_TIMEOUT', '120.0')
    env['ISAAC_DIR'] = str(isaac_dir)
    env['REPAIR_VISION_PYTHON'] = str(vision_python)
    # The cooperative bumper segmentation runs as a subprocess of Isaac and needs ultralytics too.
    env.setdefault('COBOT3_SEG13_PYTHON', str(vision_python))
    return env


def build_parser() -> argparse.ArgumentParser:
    """Create the CLI argument parser for `./run.sh final-demo`."""
    parser = argparse.ArgumentParser(
        description='60 Hz Isaac Sim GUI + 관제 + 7단계 우선 시연 원커맨드 실행기',
    )
    parser.add_argument('--domain', type=int, default=int(os.getenv('ROS_DOMAIN_ID', '138')),
                        help='ROS_DOMAIN_ID (기본: 138)')
    parser.add_argument('--db-path', type=Path, help='격리 시연 DB 경로 (기본: /tmp/final_demo_run_<ts>.db)')
    parser.add_argument('--launch-log', type=Path, help='ros2 launch 로그 경로')
    parser.add_argument('--telemetry-file', type=Path, help='Isaac Sim telemetry JSON 경로')
    parser.add_argument('--report', type=Path, help='시연 검증 결과 JSON 리포트 경로')
    parser.add_argument('--measurements-csv', type=Path,
                        help='시계열 CSV 출력 경로 (미지정 시 $EXPERIMENT_RUN_DIR/measurements.csv)')
    parser.add_argument('--gui', action=argparse.BooleanOptionalAction, default=True,
                        help='PyQt5 관제 GUI 실행 여부 (기본: --gui)')
    parser.add_argument('--web', action=argparse.BooleanOptionalAction, default=False,
                        help='웹 관제 서버 실행 여부 (기본: --no-web)')
    parser.add_argument('--headless', action='store_true', help='Isaac Sim headless 모드')
    parser.add_argument('--layout', default='solo',
                        help='deploy.yaml 배치 (기본 solo · 멀티 PC 는 two/three, 모든 PC 가 같은 값)')
    parser.add_argument('--host', default='gpu_a',
                        help='이 PC 의 deploy.yaml 호스트 이름 (기본 gpu_a · 관제 PC 는 ops, 비전 PC 는 gpu_b)')
    parser.add_argument('--launch-only', action='store_true',
                        help='이 PC 역할만 검증 프로필로 기동하고 유지 (단계 실행은 다른 PC 한 대가 담당)')
    parser.add_argument('--render-every', type=int, default=2, metavar='N',
                        help='물리 N스텝마다 1회 렌더 (기본 2 = 물리 60 Hz · 렌더 30 Hz, 1 = 매 스텝 렌더)')
    parser.add_argument('--nav-camera', action=argparse.BooleanOptionalAction, default=True,
                        help='전방 주행 카메라 RGB 발행 (HMI 이동 중 화면, 기본: --nav-camera)')
    parser.add_argument('--gui-view', default='demo_top',
                        help="Isaac GUI 시작 시점 (sim_config.yaml gui_views 이름 · 기본 demo_top 탑뷰 · '' = Kit 기본)")
    parser.add_argument('--vision-device', default='cpu',
                        help='AI 인식(YOLO) 추론 장치 (기본 cpu · GPU 는 cuda:0)')
    parser.add_argument('--suction', action=argparse.BooleanOptionalAction, default=True,
                        help='흡착 로봇(robot3)과 재고박스 공급 포함 여부 (--no-suction: 로봇 2대 · 5단계는 공구상자 B 만)')
    parser.add_argument('--stock-validation', action=argparse.BooleanOptionalAction, default=True,
                        help='재고박스 흡착 validation 허용 여부')
    keep = parser.add_mutually_exclusive_group()
    keep.add_argument('--keep-open', dest='keep_open', action='store_true',
                      help='7단계 완료 후 GUI/Isaac 창 유지 (기본값)')
    keep.add_argument('--exit-on-complete', dest='keep_open', action='store_false',
                      help='7단계 완료 후 프로세스 그룹 정리 및 종료')
    parser.set_defaults(keep_open=True)
    parser.add_argument('--no-launch', action='store_true',
                        help='이미 떠 있는 스택에 붙어서 시나리오만 실행')
    parser.add_argument('--start-step', type=int, choices=range(1, 8), default=1, help='시작 단계 (1~7)')
    parser.add_argument('--end-step', type=int, choices=range(1, 8), default=7, help='종료 단계 (1~7)')
    parser.add_argument('--resume-supplied', action='store_true',
                        help='공구상자 A 가 리프트 1 에 이미 공급된 상태에서 시작 (차량 1·2 입고 후 5단계부터 · '
                             '--start-step 5 이상과 함께 사용)')
    parser.add_argument('--resume-cleaned', action='store_true',
                        help='리프트 1 정리와 리프트 2 공구상자 B 공급까지 끝난 상태에서 시작 (차량 1·2 입고 후 7단계 · '
                             '--start-step 7 과 함께 사용)')
    parser.add_argument('--parallel-cleanup', action='store_true',
                        help='5단계 공구상자 B 공급과 6단계 리프트 1 정리를 동시에 요청 (--no-suction 전용)')
    parser.add_argument('--skip-steps', type=parse_skip_steps, default=frozenset(), metavar='N[,N...]',
                        help='부분 재검증용: 범위 안에서 건너뛸 단계 (예: 1,3 = 차량 입고 없이 공구상자 공급만)')
    parser.add_argument('--ready-timeout', type=float, default=300.0, help='부팅·준비 대기 한도(초)')
    parser.add_argument('--settle-sec', type=float, default=3.0, help='준비 완료 후 추가 안정화 대기(초)')
    parser.add_argument('--isaac-dir', type=Path, help='ISAAC_DIR 오버라이드')
    parser.add_argument('--vision-python', type=Path, help='REPAIR_VISION_PYTHON 오버라이드')
    parser.add_argument('--toolbox-weights', type=Path, help='공구상자 YOLO-seg 가중치 경로')
    parser.add_argument('--retail-weights', type=Path, help='진열물품 YOLO-seg 가중치 경로')
    parser.add_argument('--weights', type=Path, help='기본 비전 YOLO-seg 가중치 경로')
    parser.add_argument('--nav2-params-file', type=Path, help='Nav2 YAML 경로 (기본: nav2_omni_60hz.yaml)')
    return parser


def terminate_process_group(proc: subprocess.Popen[bytes] | subprocess.Popen[str] | None) -> None:
    """Gracefully terminate the spawned process group (SIGINT -> SIGTERM -> SIGKILL)."""
    if proc is None or proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
    except OSError:
        return
    for sig, wait_s in ((signal.SIGINT, 5.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        if proc.poll() is not None:
            return
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            if proc.poll() is not None:
                return
            time.sleep(0.1)


def _tail_file(path: Path, lines: int = 40) -> str:
    if not path.is_file():
        return '(launch log not found)'
    content = path.read_text(encoding='utf-8', errors='replace').splitlines()
    return '\n'.join(content[-lines:])


def _write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')


def apply_orchestrator_env(args: argparse.Namespace, *, repo_root: Path = REPO_ROOT, environ: dict[str, str] | None = None) -> None:
    """Sync parent ROS domain and DDS settings before importing rclpy."""
    target = os.environ if environ is None else environ
    target['ROS_DOMAIN_ID'] = str(args.domain)
    target.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    whitelist = repo_root / 'fastdds_whitelist.xml'
    if whitelist.is_file():
        target.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', str(whitelist))


def run_orchestration(args: argparse.Namespace) -> int:
    """Launch stack (unless --no-launch), wait for readiness, and run the 7-step priority demo."""
    apply_orchestrator_env(args)
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from repair_common import names
    from repair_interfaces.action import CooperativeTransport
    from repair_interfaces.msg import (
        EquipmentState,
        ItemRequest,
        RobotState,
        SystemStatus,
        TaskState,
    )
    from repair_interfaces.srv import (
        Detect,
        EquipmentCommand,
        OpsCommand,
        WorkRequest,
    )
    from rosgraph_msgs.msg import Clock
    from std_srvs.srv import Trigger

    steps = [step for step in selected_steps(args.start_step, args.end_step) if step not in args.skip_steps]
    robots = demo_robots(args.suction)
    paths = resolve_runtime_paths(args, need_launch_assets=not args.no_launch)
    for key in ('db_path', 'launch_log', 'telemetry_file', 'report_path'):
        paths[key].parent.mkdir(parents=True, exist_ok=True)
    if not args.no_launch:
        for stale in (paths['db_path'], paths['launch_log'], paths['telemetry_file']):
            stale.unlink(missing_ok=True)

    stop_requested = threading.Event()

    def _on_signal(signum, _frame):
        print(f'\n[FINAL-DEMO] 시그널({signum}) 수신 → 중단 정리 중...', flush=True)
        stop_requested.set()

    prev_sigint = signal.signal(signal.SIGINT, _on_signal)
    prev_sigterm = signal.signal(signal.SIGTERM, _on_signal)

    launch_proc: subprocess.Popen[bytes] | None = None
    launch_log_handle = None

    class DemoOrchestratorNode(Node):
        def __init__(self):
            super().__init__('final_demo_orchestrator')
            self.cb = ReentrantCallbackGroup()
            self.lock = threading.RLock()
            self.status: SystemStatus | None = None
            self.sim_time: float = 0.0
            self.gt_poses: dict[str, tuple[float, float]] = {}
            self.amcl_poses: dict[str, tuple[float, float]] = {}
            self.lift_intrusions: list[tuple[float, str, str, float, float]] = []
            self.min_pair_dist: dict[tuple[str, str], float] = {}
            self.passed_waits: dict[str, set[str]] = {r: set() for r in robots}
            self.trajectory_samples: int = 0
            self.current_step_num: int = 0
            self.t0_wall: float = time.monotonic()
            self.csv_rows: list[dict[str, Any]] = []
            self._last_csv_wall: float = 0.0

            self.create_subscription(SystemStatus, names.SYSTEM_STATUS, self._on_status, 10, callback_group=self.cb)
            self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data, callback_group=self.cb)
            for rid in robots:
                self.create_subscription(
                    PoseStamped, f'/{rid}/sim_gt_pose',
                    lambda msg, r=rid: self._on_gt(r, msg), 10, callback_group=self.cb)
                self.create_subscription(
                    PoseWithCovarianceStamped, f'/{rid}/amcl_pose',
                    lambda msg, r=rid: self._on_amcl(r, msg), 10, callback_group=self.cb)

            self.cli = {
                'work': self.create_client(WorkRequest, names.WORK_REQUEST, callback_group=self.cb),
                'ops': self.create_client(OpsCommand, names.OPS_COMMAND, callback_group=self.cb),
                'equip': self.create_client(EquipmentCommand, names.EQUIPMENT_COMMAND, callback_group=self.cb),
                'detect': self.create_client(Detect, names.DETECT, callback_group=self.cb),
            }
            self.drive_ready_cli = {
                rid: self.create_client(Trigger, f'/{rid}/move_to_server/drive_ready', callback_group=self.cb)
                for rid in robots
            }
            self.coop_action = ActionClient(
                self, CooperativeTransport, names.COOPERATIVE_TRANSPORT, callback_group=self.cb
            )

        def _on_clock(self, msg: Clock) -> None:
            with self.lock:
                self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

        def _on_status(self, msg: SystemStatus) -> None:
            with self.lock:
                self.status = msg
                now = time.monotonic()
                if now - self._last_csv_wall >= 0.5 and self.current_step_num > 0:
                    self._last_csv_wall = now
                    wall_s = round(now - self.t0_wall, 3)
                    sim_s = round(self.sim_time, 3)
                    for r in msg.robots:
                        gx, gy = self.gt_poses.get(r.robot_id, (float(r.x), float(r.y)))
                        self.csv_rows.append({
                            'wall_s': wall_s,
                            'sim_s': sim_s,
                            'step': self.current_step_num,
                            'robot': r.robot_id,
                            'x_m': round(gx, 4),
                            'y_m': round(gy, 4),
                            'state': int(r.state),
                        })

        def _on_amcl(self, rid: str, msg: PoseWithCovarianceStamped) -> None:
            p = msg.pose.pose.position
            with self.lock:
                self.amcl_poses[rid] = (float(p.x), float(p.y))

        def _on_gt(self, rid: str, msg: PoseStamped) -> None:
            x, y = float(msg.pose.position.x), float(msg.pose.position.y)
            with self.lock:
                self.gt_poses[rid] = (x, y)
                self.trajectory_samples += 1
                if in_rect(x, y, LIFT1_BAY):
                    self.lift_intrusions.append((round(self.sim_time, 2), rid, 'lift_1', round(x, 3), round(y, 3)))
                if in_rect(x, y, LIFT2_BAY):
                    self.lift_intrusions.append((round(self.sim_time, 2), rid, 'lift_2', round(x, 3), round(y, 3)))
                cw = CHARGER_WAITS[rid]
                if math.hypot(x - cw[0], y - cw[1]) <= 0.25:
                    self.passed_waits[rid].add('charge_wait')
                for lname, lw in LIFT_WAITS.items():
                    if math.hypot(x - lw[0], y - lw[1]) <= 0.40:
                        self.passed_waits[rid].add(f'{lname}_wait')
                for other, (ox, oy) in self.gt_poses.items():
                    if other == rid:
                        continue
                    key = tuple(sorted((rid, other)))
                    d = math.hypot(x - ox, y - oy)
                    prev = self.min_pair_dist.get(key)
                    if prev is None or d < prev:
                        self.min_pair_dist[key] = round(d, 3)

        def metrics_summary(self) -> dict[str, Any]:
            with self.lock:
                return {
                    'sim_time': round(self.sim_time, 2),
                    'samples': self.trajectory_samples,
                    'lift_intrusions_count': len(self.lift_intrusions),
                    'lift_intrusions_head': [list(x) for x in self.lift_intrusions[:5]],
                    'min_pair_dist_m': {f'{a}-{b}': d for (a, b), d in sorted(self.min_pair_dist.items())},
                    'passed_waits': {k: sorted(v) for k, v in self.passed_waits.items()},
                    'gt_poses': {k: [round(v[0], 3), round(v[1], 3)] for k, v in self.gt_poses.items()},
                    'amcl_poses': {k: [round(v[0], 3), round(v[1], 3)] for k, v in self.amcl_poses.items()},
                }

        def snapshot_status(self) -> dict[str, Any]:
            with self.lock:
                s = self.status
                sim_t = self.sim_time
            if s is None:
                return {'status': None}
            return {
                'sim_time': round(sim_t, 2),
                'estop': s.estop,
                'robots': [
                    {'id': r.robot_id, 'state': int(r.state), 'loc': r.location,
                     'task': r.task_id, 'control': r.control, 'xy': [round(r.x, 3), round(r.y, 3)]}
                    for r in s.robots
                ],
                'tasks': [
                    {'id': t.task_id, 'state': int(t.state), 'wp': t.workplace,
                     'items': [i.item for i in t.items], 'robots': list(t.robots), 'step': t.step}
                    for t in s.tasks[-10:]
                ],
                'sessions': [
                    {'wp': x.workplace, 'state': x.state, 'done': x.maintenance_done,
                     'robots': list(x.robots), 'handoffs': list(x.handoffs)}
                    for x in s.sessions
                ],
                'equipment': [
                    {'id': e.equipment_id, 'state': int(e.state), 'pos': e.position,
                     'cmd': e.command, 'phase': e.phase, 'msg': e.message}
                    for e in s.equipment
                ],
                'inventory': {i.item: int(i.count) for i in s.inventory},
                'zone_locks': list(s.zone_locks),
                'evacuations': list(s.evacuations),
                'recent_events': [
                    f'[{e.level}:{e.category}] {e.robot_id} {e.task_id} {e.message}'
                    for e in s.events[-15:]
                ],
            }

        def check_alive(self) -> None:
            if stop_requested.is_set():
                raise KeyboardInterrupt('Interrupted by signal')
            if launch_proc is not None and launch_proc.poll() is not None:
                raise RuntimeError(f'Launch process exited prematurely (rc={launch_proc.returncode})')

        def call_srv(self, client, req, label: str, timeout: float = 15.0):
            if not client.wait_for_service(timeout_sec=min(5.0, timeout)):
                raise RuntimeError(f'service {label} unavailable')
            fut = client.call_async(req)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                self.check_alive()
                if fut.done():
                    return fut.result()
                time.sleep(0.05)
            raise RuntimeError(f'service {label} timed out')

        def wait_system_ready(self, timeout: float) -> None:
            deadline = time.monotonic() + timeout
            last_report = 0.0
            while time.monotonic() < deadline:
                self.check_alive()
                with self.lock:
                    s = self.status
                    sim_t = self.sim_time
                    gt = dict(self.gt_poses)
                robots_ok = (
                    s is not None
                    and len(s.robots) >= len(robots)
                    and all(
                        any(r.robot_id == rid and r.state in (RobotState.CHARGING, RobotState.WAITING) for r in s.robots)
                        for rid in robots
                    )
                    and all(e.state == EquipmentState.IDLE for e in s.equipment)
                )
                ready_parts = {
                    'clock': sim_t > 1.0,
                    'status': robots_ok,
                    'gt': len(gt) >= len(robots),
                    'detect': self.cli['detect'].service_is_ready(),
                    'coop': self.coop_action.wait_for_server(timeout_sec=0.1),
                    'drive_ready': False,
                }
                if all(ready_parts[k] for k in ('clock', 'status', 'gt', 'detect', 'coop')):
                    gates_ok = True
                    for rid, cli in self.drive_ready_cli.items():
                        if not cli.service_is_ready():
                            gates_ok = False
                            break
                        try:
                            resp = self.call_srv(cli, Trigger.Request(), f'{rid}/drive_ready', timeout=3.0)
                            if not resp.success:
                                gates_ok = False
                                break
                        except RuntimeError:
                            gates_ok = False
                            break
                    ready_parts['drive_ready'] = gates_ok
                if all(ready_parts.values()):
                    print(f'[READY] Isaac Sim · Nav2 DriveGate({len(robots)}대) · 비전(/vision/detect) · 협동 브리지 준비 완료',
                          flush=True)
                    return
                now = time.monotonic()
                if now - last_report >= 10.0:
                    last_report = now
                    pending = [k for k, ok in ready_parts.items() if not ok]
                    print(f'[BOOT] 시스템 준비 대기 중... 미준비={pending} (sim_time={sim_t:.1f}s)', flush=True)
                time.sleep(1.0)
            raise TimeoutError(f'시스템 준비 시간 초과 ({timeout:.0f}s)')

        def wait_equip_idle(self, eid: str, target_pos: str, timeout: float = 480.0) -> dict[str, Any]:
            deadline = time.monotonic() + timeout
            last = None
            while time.monotonic() < deadline:
                self.check_alive()
                with self.lock:
                    s = self.status
                if s is not None:
                    e = next((x for x in s.equipment if x.equipment_id == eid), None)
                    if e is not None:
                        cur = (int(e.state), e.position, e.phase, e.message)
                        if cur != last:
                            last = cur
                            print(f'  [equip {eid}] state={cur[0]} pos={cur[1]} phase={cur[2]} msg={cur[3]}', flush=True)
                        if e.state == EquipmentState.FAILED:
                            raise RuntimeError(f'{eid} FAILED at pos={e.position}: {e.message}')
                        if e.state == EquipmentState.IDLE and e.position == target_pos:
                            return {'id': eid, 'state': int(e.state), 'pos': e.position, 'msg': e.message}
                time.sleep(0.4)
            raise TimeoutError(f'Equipment {eid} -> {target_pos} timed out after {timeout:.0f}s (last={last})')

        def wait_task(self, task_id: str, timeout: float) -> dict[str, Any]:
            deadline = time.monotonic() + timeout
            last_step = None
            t0_wall = time.monotonic()
            with self.lock:
                t0_sim = self.sim_time
            while time.monotonic() < deadline:
                self.check_alive()
                with self.lock:
                    s = self.status
                    sim_now = self.sim_time
                if s is not None:
                    t = next((x for x in s.tasks if x.task_id == task_id), None)
                    if t is not None:
                        sig = (int(t.state), t.step)
                        if sig != last_step:
                            last_step = sig
                            print(f'  [wall {time.monotonic()-t0_wall:6.1f}s | sim {sim_now-t0_sim:5.1f}s] '
                                  f'{task_id} state={sig[0]} robots={list(t.robots)} step={sig[1]}', flush=True)
                        if t.state in (TaskState.SUCCESS, TaskState.FAILED, TaskState.CANCELED):
                            return {
                                'task_id': task_id,
                                'state': int(t.state),
                                'step': t.step,
                                'robots': list(t.robots),
                                'wall_s': round(time.monotonic() - t0_wall, 2),
                                'sim_s': round(sim_now - t0_sim, 2),
                            }
                time.sleep(0.4)
            raise TimeoutError(f'Task {task_id} timed out after {timeout:.0f}s (last={last_step})')

        def wait_robots_idle(self, robot_ids=robots, timeout: float = 120.0) -> None:
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                self.check_alive()
                with self.lock:
                    s = self.status
                if s is not None:
                    by_id = {r.robot_id: r for r in s.robots}
                    if all(
                        rid in by_id
                        and by_id[rid].state in (RobotState.CHARGING, RobotState.WAITING)
                        and not by_id[rid].task_id
                        for rid in robot_ids
                    ):
                        return
                time.sleep(0.4)
            raise TimeoutError(f'Robots {robot_ids} did not return idle within {timeout:.0f}s')

    if not args.no_launch:
        launch_cmd = build_launch_command(
            args,
            db_path=paths['db_path'],
            telemetry_file=paths['telemetry_file'],
            toolbox_weights=paths['toolbox_weights'],
            retail_weights=paths['retail_weights'],
            weights=paths['weights'],
            nav2_params_file=paths['nav2_params_file'],
        )
        launch_env = build_launch_env(
            args,
            repo_root=REPO_ROOT,
            isaac_dir=paths['isaac_dir'],
            vision_python=paths['vision_python'],
        )
        print(f'[FINAL-DEMO] 60 Hz 스택 기동 중... (로그: {paths["launch_log"]})', flush=True)
        launch_log_handle = paths['launch_log'].open('wb')
        launch_proc = subprocess.Popen(
            launch_cmd,
            cwd=str(REPO_ROOT),
            env=launch_env,
            stdout=launch_log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    if args.launch_only:
        if launch_proc is None:
            raise ValueError('--launch-only cannot be combined with --no-launch')
        print(f'[FINAL-DEMO] {args.layout}/{args.host} 역할 기동 유지 중 (단계 실행 없음) · 종료: Ctrl+C', flush=True)
        while not stop_requested.is_set() and launch_proc.poll() is None:
            time.sleep(0.5)
        exit_code = 0 if stop_requested.is_set() else int(launch_proc.returncode or 0)
        terminate_process_group(launch_proc)
        if launch_log_handle is not None:
            launch_log_handle.close()
        signal.signal(signal.SIGINT, prev_sigint)
        signal.signal(signal.SIGTERM, prev_sigterm)
        return exit_code

    rclpy.init()
    node = DemoOrchestratorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    report: dict[str, Any] = {
        'started_utc': datetime.now(timezone.utc).isoformat(),
        'domain': args.domain,
        'steps_requested': steps,
        'db_path': str(paths['db_path']),
        'launch_log': str(paths['launch_log']),
        'telemetry_file': str(paths['telemetry_file']),
        'step_results': {},
        'passed': False,
    }
    exit_code = 1
    try:
        node.wait_system_ready(args.ready_timeout)
        settle_end = time.monotonic() + max(0.0, args.settle_sec)
        while time.monotonic() < settle_end:
            node.check_alive()
            time.sleep(0.2)

        def record_step(step_id: int, fn):
            node.current_step_num = step_id
            print(f'\n=== {STEP_DESCRIPTIONS[step_id]} ===', flush=True)
            t0_w = time.monotonic()
            with node.lock:
                t0_s = node.sim_time
            res = fn()
            with node.lock:
                t1_s = node.sim_time
            entry = {
                'wall_s': round(time.monotonic() - t0_w, 2),
                'sim_s': round(t1_s - t0_s, 2),
                **res,
            }
            report['step_results'][str(step_id)] = entry
            print(f'=== 완료 {STEP_DESCRIPTIONS[step_id]} ({entry["wall_s"]}s wall / {entry["sim_s"]}s sim) ===', flush=True)

        # Step 1: car_1 enter lift_1
        if 1 in steps:
            def run_step1():
                res = node.call_srv(
                    node.cli['equip'],
                    EquipmentCommand.Request(equipment_id='car_1', operation='enter', target='lift_1'),
                    'equip(car_1 enter lift_1)',
                )
                if not res.accepted:
                    raise RuntimeError(f'car_1 enter lift_1 rejected: {res.message}')
                done = node.wait_equip_idle('car_1', 'lift_1', timeout=480.0)
                return {'equipment': done}

            record_step(1, run_step1)

        # Steps 2, 3, 4: toolbox_A request -> mid-transit car_2 enter & auto-evac -> completion
        if any(s in steps for s in (2, 3, 4)):
            node.current_step_num = 2
            print(f'\n=== {STEP_DESCRIPTIONS[2]} ===', flush=True)
            t0_234_w = time.monotonic()
            with node.lock:
                t0_234_s = node.sim_time

            wres = node.call_srv(
                node.cli['work'],
                WorkRequest.Request(
                    workplace='lift_1',
                    items=[ItemRequest(item='toolbox_A', count=1)],
                    robot_ids=[''],
                ),
                'work(lift_1, toolbox_A)',
            )
            print(f'  WorkRequest(lift_1, toolbox_A) -> accepted={wres.accepted} task_id={wres.task_id} msg={wres.message}',
                  flush=True)
            if not wres.accepted or not wres.task_id:
                raise RuntimeError(f'toolbox_A request rejected: {wres.message}')
            tid_toolbox_a = wres.task_id

            assigned_rid = None
            trigger_info = None
            deadline_corr = time.monotonic() + 300.0
            while time.monotonic() < deadline_corr:
                node.check_alive()
                with node.lock:
                    s = node.status
                    sim_now = node.sim_time
                    gt = dict(node.gt_poses)
                if s is not None:
                    t = next((x for x in s.tasks if x.task_id == tid_toolbox_a), None)
                    if t is not None and t.robots:
                        assigned_rid = t.robots[0]
                        r = next((x for x in s.robots if x.robot_id == assigned_rid), None)
                        xy = gt.get(assigned_rid)
                        if r is not None and corridor_trigger_reached(int(r.state), xy, RobotState.MOVING):
                            trigger_info = {
                                'robot': assigned_rid,
                                'gt_xy': [round(xy[0], 3), round(xy[1], 3)],
                                'sim_s': round(sim_now - t0_234_s, 2),
                                'wall_s': round(time.monotonic() - t0_234_w, 2),
                            }
                            break
                time.sleep(0.25)
            if trigger_info is None:
                raise TimeoutError(f'{tid_toolbox_a} robot never entered main corridor (y > -6.0)')

            report['step_results']['2'] = {
                'task_id': tid_toolbox_a,
                **trigger_info,
            }
            print(f'=== 완료 {STEP_DESCRIPTIONS[2]} ({trigger_info}) ===', flush=True)

            if 3 in steps or 4 in steps:
                node.current_step_num = 3
                print(f'\n=== {STEP_DESCRIPTIONS[3]} ===', flush=True)
                t0_3_w = time.monotonic()
                with node.lock:
                    t0_3_s = node.sim_time

                vehicle_entry = 3 in steps
                if vehicle_entry:
                    c2_res = node.call_srv(
                        node.cli['equip'],
                        EquipmentCommand.Request(equipment_id='car_2', operation='enter', target='lift_2'),
                        'equip(car_2 enter lift_2)',
                    )
                    print(f'  Equipment(car_2 enter lift_2) -> accepted={c2_res.accepted} msg={c2_res.message}',
                          flush=True)
                    if not c2_res.accepted:
                        raise RuntimeError(f'car_2 enter lift_2 rejected: {c2_res.message}')
                else:
                    print('  (--skip-steps 3: 차량 2 입고·대피 없이 공구상자 공급만 진행)', flush=True)
                    node.current_step_num = 4
                    print(f'\n=== {STEP_DESCRIPTIONS[4]} ===', flush=True)

                car2_arrived = not vehicle_entry
                saw_evac = not vehicle_entry
                saw_zone_lock = False
                evac_details: list[str] = []
                last_sig = None
                last_c2 = None
                final_234 = None
                deadline_234 = time.monotonic() + 1500.0
                while time.monotonic() < deadline_234:
                    node.check_alive()
                    with node.lock:
                        s = node.status
                        sim_now = node.sim_time
                        gt = dict(node.gt_poses)
                    if s is not None:
                        c2 = next((x for x in s.equipment if x.equipment_id == 'car_2'), None)
                        if c2 is not None:
                            c2_sig = (int(c2.state), c2.position, c2.phase, c2.message)
                            if c2_sig != last_c2:
                                last_c2 = c2_sig
                                print(f'  [wall {time.monotonic()-t0_3_w:6.1f}s | sim {sim_now-t0_3_s:5.1f}s] '
                                      f'car_2 state={c2_sig[0]} pos={c2_sig[1]} phase={c2_sig[2]}', flush=True)
                            if c2.state == EquipmentState.FAILED:
                                raise RuntimeError(f'car_2 FAILED during Step 3: {c2.message}')
                            if c2.state == EquipmentState.IDLE and c2.position == 'lift_2' and not car2_arrived:
                                car2_arrived = True
                                report['step_results']['3'] = {
                                    'wall_s': round(time.monotonic() - t0_3_w, 2),
                                    'sim_s': round(sim_now - t0_3_s, 2),
                                    'car2_arrived': True,
                                    'saw_evac': saw_evac,
                                    'saw_zone_lock': saw_zone_lock,
                                    'evacuations': evac_details,
                                }
                                print(f'=== 완료 {STEP_DESCRIPTIONS[3]} ===', flush=True)
                                node.current_step_num = 4
                                print(f'\n=== {STEP_DESCRIPTIONS[4]} ===', flush=True)

                        r = next((x for x in s.robots if x.robot_id == assigned_rid), None)
                        if s.evacuations:
                            saw_evac = True
                            for entry in s.evacuations:
                                if entry not in evac_details:
                                    evac_details.append(entry)
                        if r is not None and r.state == RobotState.YIELDING:
                            saw_evac = True
                        if any(e.category == 'evacuation' for e in s.events[-10:]):
                            saw_evac = True
                        if s.zone_locks:
                            saw_zone_lock = True

                        t = next((x for x in s.tasks if x.task_id == tid_toolbox_a), None)
                        gx, gy = gt.get(assigned_rid, (0.0, 0.0))
                        sig = (
                            int(t.state) if t else -1,
                            t.step if t else '',
                            int(r.state) if r else -1,
                            r.location if r else '',
                            tuple(s.evacuations),
                        )
                        if sig != last_sig:
                            last_sig = sig
                            print(f'  [wall {time.monotonic()-t0_3_w:6.1f}s | sim {sim_now-t0_3_s:5.1f}s] '
                                  f'{tid_toolbox_a} state={sig[0]} step={sig[1]} | {assigned_rid} '
                                  f'state={sig[2]} loc={sig[3]} xy=({gx:.2f},{gy:.2f}) | evac={list(sig[4])}', flush=True)
                        if t is not None and t.state in (TaskState.SUCCESS, TaskState.FAILED, TaskState.CANCELED):
                            final_234 = {
                                'task_id': tid_toolbox_a,
                                'state': int(t.state),
                                'step': t.step,
                                'robots': list(t.robots),
                                'wall_s': round(time.monotonic() - t0_234_w, 2),
                                'sim_s': round(sim_now - t0_234_s, 2),
                            }
                            if t.state != TaskState.SUCCESS:
                                raise RuntimeError(f'Step 4 ({tid_toolbox_a}) failed: state={t.state} step={t.step}')
                            if car2_arrived:
                                break
                    time.sleep(0.4)

                if final_234 is None or not car2_arrived:
                    raise TimeoutError(f'Step 3/4 did not finish in time (car2_arrived={car2_arrived}, final={final_234})')
                if not saw_evac:
                    raise RuntimeError('Step 3 did not observe robot evacuation')
                node.wait_robots_idle(timeout=60.0)
                if not has_session_handoff(node.snapshot_status(), 'lift_1', 'toolbox_A'):
                    raise RuntimeError('Step 4 finished without registering toolbox_A handoff in lift_1 session')
                report['step_results']['4'] = final_234
                print(f'=== 완료 {STEP_DESCRIPTIONS[4]} ({final_234["wall_s"]}s wall total) ===', flush=True)

        resume = resume_state(args)
        if resume:
            print('\n=== [준비] 이전 단계 완료 상태 확인: 차량 1·2 리프트 정차, 인계 기록 ===', flush=True)
            snapshot = node.snapshot_status()
            parked = {e['id']: e.get('pos') for e in snapshot.get('equipment') or []}
            for vehicle, lift in RESUME_VEHICLES.items():
                if parked.get(vehicle) != lift:
                    raise RuntimeError(f'resume state: {vehicle} is at {parked.get(vehicle)}, expected {lift}')
            if not has_session_handoff(node.snapshot_status(), *resume['handoff'].split(':')):
                raise RuntimeError(f"resume state: control did not start with the preloaded handoff {resume['handoff']}")
            print(f"=== 준비 완료: {resume['handoff']} 인계 상태에서 {resume['first_step']}단계부터 진행 ===", flush=True)

        def request_cleanup():
            snap = node.snapshot_status()
            if not has_session_handoff(snap, 'lift_1', 'toolbox_A'):
                raise RuntimeError(f'lift_1 session missing toolbox_A handoff before cleanup: {snap.get("sessions")}')
            r6 = node.call_srv(
                node.cli['ops'],
                OpsCommand.Request(command='CLEANUP', workplace='lift_1', items=[], robot_ids=[], params=''),
                'ops(CLEANUP, lift_1)',
            )
            print(f'  OpsCommand(CLEANUP, lift_1) -> accepted={r6.accepted} task_id={r6.task_id} '
                  f'code={r6.code} msg={r6.message}', flush=True)
            if not r6.accepted or not r6.task_id:
                raise RuntimeError(f'Step 6 CLEANUP rejected: {r6.code} {r6.message}')
            return r6.task_id

        def finish_cleanup(task_id):
            res6 = node.wait_task(task_id, timeout=1200.0)
            if res6['state'] != int(TaskState.SUCCESS):
                raise RuntimeError(f'Step 6 ({task_id}) failed: {res6}')
            node.wait_robots_idle(timeout=120.0)
            after = node.snapshot_status()
            if has_session_handoff(after, 'lift_1', 'toolbox_A'):
                raise RuntimeError(f'lift_1 session still has open toolbox_A after cleanup: {after.get("sessions")}')
            return res6

        parallel_cleanup = args.parallel_cleanup and 5 in steps and 6 in steps
        cleanup_with_step5 = {}

        # Step 5: lift_2 concurrent suction (stock_box_l) + gripper (toolbox_B), then sequential stock_box_s
        if 5 in steps and not args.suction:
            def run_step5_gripper_only():
                r5 = node.call_srv(
                    node.cli['work'],
                    WorkRequest.Request(
                        workplace='lift_2',
                        items=[ItemRequest(item='toolbox_B', count=1)],
                        robot_ids=[''],
                    ),
                    'work(lift_2, toolbox_B)',
                )
                print(f'  [5] WorkRequest(lift_2, [toolbox_B]) -> accepted={r5.accepted} '
                      f'task_id={r5.task_id} msg={r5.message}', flush=True)
                if not r5.accepted or not r5.task_id:
                    raise RuntimeError(f'Step 5 rejected: {r5.message}')
                cleanup_id = request_cleanup() if parallel_cleanup else None
                res5 = node.wait_task(r5.task_id, timeout=1500.0)
                if res5['state'] != int(TaskState.SUCCESS):
                    raise RuntimeError(f'Step 5 ({r5.task_id}) failed: {res5}')
                if cleanup_id:
                    cleanup_with_step5['cleanup'] = finish_cleanup(cleanup_id)
                node.wait_robots_idle(timeout=120.0)
                if not has_session_handoff(node.snapshot_status(), 'lift_2', 'toolbox_B'):
                    raise RuntimeError('Step 5 finished without registering toolbox_B handoff in lift_2 session')
                return {'toolbox_b': res5, 'suction': 'excluded (--no-suction)'}

            record_step(5, run_step5_gripper_only)

        if 5 in steps and args.suction:
            def run_step5():
                r5a = node.call_srv(
                    node.cli['work'],
                    WorkRequest.Request(
                        workplace='lift_2',
                        items=[ItemRequest(item='stock_box_l', count=1), ItemRequest(item='toolbox_B', count=1)],
                        robot_ids=['', ''],
                    ),
                    'work(lift_2, stock_box_l + toolbox_B)',
                )
                print(f'  [5a] WorkRequest(lift_2, [stock_box_l, toolbox_B]) -> accepted={r5a.accepted} '
                      f'task_id={r5a.task_id} msg={r5a.message}', flush=True)
                if not r5a.accepted or not r5a.task_id:
                    raise RuntimeError(f'Step 5a rejected: {r5a.message}')
                res5a = node.wait_task(r5a.task_id, timeout=1500.0)
                if res5a['state'] != int(TaskState.SUCCESS):
                    raise RuntimeError(f'Step 5a ({r5a.task_id}) failed: {res5a}')
                if len(res5a['robots']) != 2 or 'robot3' not in res5a['robots']:
                    raise RuntimeError(f'Step 5a expected suction(robot3)+gripper robot assignment, got {res5a["robots"]}')
                node.wait_robots_idle(timeout=120.0)

                r5b = node.call_srv(
                    node.cli['work'],
                    WorkRequest.Request(
                        workplace='lift_2',
                        items=[ItemRequest(item='stock_box_s', count=1)],
                        robot_ids=[''],
                    ),
                    'work(lift_2, stock_box_s)',
                )
                print(f'  [5b] WorkRequest(lift_2, [stock_box_s]) -> accepted={r5b.accepted} '
                      f'task_id={r5b.task_id} msg={r5b.message}', flush=True)
                if not r5b.accepted or not r5b.task_id:
                    raise RuntimeError(f'Step 5b rejected: {r5b.message}')
                res5b = node.wait_task(r5b.task_id, timeout=1200.0)
                if res5b['state'] != int(TaskState.SUCCESS):
                    raise RuntimeError(f'Step 5b ({r5b.task_id}) failed: {res5b}')
                node.wait_robots_idle(timeout=120.0)
                return {'concurrent_l_toolbox_b': res5a, 'sequential_s': res5b}

            record_step(5, run_step5)

        # Step 6: lift_1 workbench random shuffle + cleanup toolbox_A
        if 6 in steps and parallel_cleanup:
            record_step(6, lambda: {**cleanup_with_step5, 'requested_with_step': 5})
        elif 6 in steps:
            record_step(6, lambda: {'cleanup': finish_cleanup(request_cleanup())})

        # Step 7: lift_2 cooperative bumper transport + return to chargers
        if 7 in steps:
            def run_step7():
                # A robot can read as offline for a moment when control runs on a busy second PC, which
                # rejects the two-robot request although both are parked. Ask again a few times.
                for attempt in range(6):
                    r7 = node.call_srv(
                        node.cli['work'],
                        WorkRequest.Request(
                            workplace='lift_2',
                            items=[ItemRequest(item='front_bumper', count=1)],
                            robot_ids=[''],
                        ),
                        'work(lift_2, front_bumper)',
                    )
                    if r7.accepted or attempt == 5:
                        break
                    print(f'  WorkRequest(lift_2, [front_bumper]) 거절 → 5초 뒤 재요청: {r7.message}', flush=True)
                    time.sleep(5.0)
                print(f'  WorkRequest(lift_2, [front_bumper]) -> accepted={r7.accepted} '
                      f'task_id={r7.task_id} msg={r7.message}', flush=True)
                if not r7.accepted or not r7.task_id:
                    raise RuntimeError(f'Step 7 front_bumper rejected: {r7.message}')
                res7 = node.wait_task(r7.task_id, timeout=1900.0)
                if res7['state'] != int(TaskState.SUCCESS):
                    raise RuntimeError(f'Step 7 ({r7.task_id}) failed: {res7}')
                node.wait_robots_idle(timeout=120.0)
                snap = node.snapshot_status()
                for rid in res7['robots']:
                    rob = next((x for x in snap['robots'] if x['id'] == rid), None)
                    if rob is None or rob['state'] != int(RobotState.CHARGING):
                        raise RuntimeError(f'Step 7 robot {rid} did not return to CHARGING: {rob}')
                return {'cooperative': res7}

            record_step(7, run_step7)

        metrics = node.metrics_summary()
        report['metrics'] = metrics
        report['status'] = node.snapshot_status()
        if metrics['lift_intrusions_count'] != 0:
            raise RuntimeError(f'Lift bay intrusion detected: {metrics["lift_intrusions_head"]}')

        report['passed'] = True
        report['finished_utc'] = datetime.now(timezone.utc).isoformat()
        exit_code = 0
        print('\n[FINAL-DEMO] 모든 시연 동작(1~7단계) 검증 완료!', flush=True)
        print(json.dumps({'passed': True, 'metrics': metrics, 'step_results': report['step_results']},
                         indent=2, ensure_ascii=False), flush=True)

        if args.keep_open and launch_proc is not None and not stop_requested.is_set():
            print('[FINAL-DEMO] GUI/Isaac 창은 유지됩니다. 종료하려면 Ctrl+C를 누르세요.', flush=True)
            while not stop_requested.is_set() and launch_proc.poll() is None:
                time.sleep(0.5)

    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        report['metrics'] = node.metrics_summary()
        report['status'] = node.snapshot_status()
        report['finished_utc'] = datetime.now(timezone.utc).isoformat()
        print(f'\n[FINAL-DEMO] 실패/중단: {report["error"]}', file=sys.stderr, flush=True)
        if not args.no_launch:
            print(f'--- Launch log tail ({paths["launch_log"]}) ---\n{_tail_file(paths["launch_log"])}',
                  file=sys.stderr, flush=True)
        exit_code = 130 if isinstance(exc, KeyboardInterrupt) else 1
    finally:
        if 'measurements_csv' in paths and node.csv_rows:
            csv_path = paths['measurements_csv']
            csv_path.parent.mkdir(parents=True, exist_ok=True)
            with csv_path.open('w', newline='', encoding='utf-8') as handle:
                writer = csv.DictWriter(handle, fieldnames=('wall_s', 'sim_s', 'step', 'robot', 'x_m', 'y_m', 'state'))
                writer.writeheader()
                writer.writerows(node.csv_rows)
        _write_json(paths['report_path'], report)
        try:
            executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.try_shutdown()
        except Exception:
            pass
        terminate_process_group(launch_proc)
        if launch_log_handle is not None:
            launch_log_handle.close()
        signal.signal(signal.SIGINT, prev_sigint)
        signal.signal(signal.SIGTERM, prev_sigterm)
    return exit_code


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not 0 <= args.domain <= 232:
        parser.error('ROS domain must be 0–232')
    if args.render_every < 1:
        parser.error('--render-every must be at least 1')
    if args.launch_only and args.no_launch:
        parser.error('--launch-only cannot be combined with --no-launch')
    if args.resume_supplied and args.resume_cleaned:
        parser.error('--resume-supplied and --resume-cleaned are mutually exclusive')
    resume = resume_state(args)
    if resume and args.start_step < resume['first_step']:
        parser.error(f"this resume state requires --start-step {resume['first_step']} or later")
    if args.parallel_cleanup and args.suction:
        parser.error('--parallel-cleanup requires --no-suction')
    try:
        selected_steps(args.start_step, args.end_step)
        host_roles(args.layout, args.host)
    except ValueError as exc:
        parser.error(str(exc))
    return run_orchestration(args)


if __name__ == '__main__':
    sys.exit(main())
