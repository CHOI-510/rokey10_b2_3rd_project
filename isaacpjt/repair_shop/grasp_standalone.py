"""실제 마찰 파지 standalone 테스트 (Isaac Sim 전용 · ROS / Nav2 없음)

정차한 통합 robot1 이 스패너(repair_equipment/asset/spanner_Wrench.usda)를
접근 → 닫기 → 들기 → 잠시 유지 하고, 물체가 실제로 올라와 유지됐는지 PASS / FAIL 로 판정한다.

실행 (ROS 쪽 setup_env.sh 를 source 하지 않은 터미널 · 먼저 게인 복사본 생성은 아래 '준비' 참고)
  ISAAC=~/Documents/Codex/2026-12-12/new-chat-2/isaacsim        # Isaac 설치 위치 (run_isaac.sh 는 ~/isaacsim)
  cd ~/3rd_project_ws/src/repair_project
  $ISAAC/python.sh isaacpjt/repair_shop/grasp_standalone.py --headless
  $ISAAC/python.sh isaacpjt/repair_shop/grasp_standalone.py                  # GUI 로 보면서
  $ISAAC/python.sh isaacpjt/repair_shop/grasp_standalone.py --headless --usd isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd --no-gain-check   # 원본 게인 비교
  GUI(--headless 없음): 창이 열린 뒤 정지 상태로 대기한다 (world.reset / play 를 부르지 않음). 툴바의 Play 를 누르면 그때
    World 생성 · 물리 초기화 · 파지 시험이 시작된다. 시험 중 Pause 하면 멈춰 있고 자동으로 다시 재생하지 않는다.
    Stop 을 누르면 시험을 중단(reason=stopped_by_user)하고 자동 재생하지 않는다 (다시 하려면 스크립트를 다시 실행).
    --auto-play 를 주면 GUI 에서도 기다리지 않고 바로 시작한다. --headless 는 항상 바로 시작한다.
  종료코드: 0 = PASS · 비0 = FAIL(1) 또는 실행 불가(2: 장면 · prim · 게인 확인 실패).
    단 Isaac 의 python.sh 가 비0 종료코드를 전부 1 로 바꾸므로 FAIL / ERROR 구분은 --report JSON 의 verdict 나
    출력의 'RESULT:' 줄로 한다 (python 으로 직접 실행하면 1 / 2 그대로).

준비 (복사본이 없으면 · Isaac 불필요)
  python3 isaacpjt/repair_shop/tools/make_gripper_gain_usd.py

규칙
- teleport / attach 는 쓰지 않는다. 물체는 월드 포즈를 한 번도 쓰지 않는다 (놓는 것은 물리 시작 전에만).
  매 프레임 물체가 dynamic(kinematic 꺼짐) 인지 확인하고, 아니면 FAIL.
- 팔 · 그리퍼 움직임은 arm_motion.ArmMotion (goto / gripper / home) 을 그대로 쓴다. grasp_mode 는 physics 로 강제.
- 물체는 기본적으로 스패너 긴 축 양끝 두 받침(고정 상자) 위에 놓는다 (--support ends · 손잡이 밑과 양옆은 비움 · --support full 은 전면 받침).
  패드-받침 / 패드-물체 contact 는 단계마다 한 줄로 log 에 남는다 (세션 레이어 ContactReportAPI · --no-contact-log 로 끔).
- 로봇 ROS2 OmniGraph 는 비활성화 (ROS 확장을 켜지 않으므로).
- 팔 움직임(기본 --motion smooth): 직선 + min-jerk 궤적 · 물리 스텝(240 Hz)마다 관절 목표 보간 · 국소 Newton IK (계단 명령 떨림 제거).
- 기본으로 세션 레이어(USD 저장 안 됨)에서만 바꾸는 물리 값 두 가지 (끄려면 --arm-gains usd --finger-max-force 0):
    팔 6관절 drive = NVIDIA 5.1 공식 UR10e 샘플 값 (force) · 손가락 drive maxForce = 12 (USD/공식 1000 → 닫을 때 패드가
    물체 충돌 형상 안으로 8~12 mm 박혀 화면상 손가락이 물체를 통과 · 패드 V자 꺾임도 이 힘 때문). 끄려면 --finger-max-force 0.
  + 제어 쪽: 손가락이 물체에 막히면 목표를 막힌 각도 + 0.5° 로 유지 (--grip-margin-deg).

판정 (모두 만족해야 PASS)
  1) 손가락이 물체에 막혀 멈춤 (끝까지 닫히면 빈손 → gripper_closed_empty)
  2) 유지 구간 끝 물체 상승량 ≥ --min-rise  그리고 유지 구간 내내 ≥ --min-rise
  3) 유지 구간에서 물체가 TCP 에 대해 --max-slip 이상 미끄러지지 않음
  4) 물체가 TCP 근처 (--max-tcp-dist) 에 있음 · 로봇 몸체가 밀리지 않음 (--max-base-drift)
실패 이유: scene_open_failed · robot_prim_not_found · tcp_prim_not_found · gain_mismatch · item_settle_failed ·
  arm_init_failed · ik_fail_<단계> · timeout_<단계> · gripper_closed_empty · item_not_dynamic ·
  grasp_lost (상승 부족) · slipped (유지 중 미끄러짐) · item_far_from_tcp · base_moved · global_timeout
"""
import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))

DEFAULT_USD = os.path.join(HERE, 'assets', 'environment_setting_robot1_nav_05_gripper_gain.usd')
DEFAULT_ITEM_USD = os.path.join(REPO, 'repair_equipment', 'asset', 'spanner_Wrench.usda')
GAIN_JOINT = '/World/robot1/joints/gripper_finger_joint'
EXPECTED_GAIN = {'drive:angular:physics:stiffness': 37.51957, 'drive:angular:physics:damping': 0.00125,
                 'drive:angular:physics:maxForce': 1000.0}
ITEM_PATH = '/World/items/grasp_test'
PEDESTAL_PATH = '/World/items/grasp_test_pedestal'
SUPPORT_PREFIX = '/World/items/grasp_test_pedestal'      # 'ends' 받침은 _a / _b 로 붙는다
# 스패너 양끝 받침 (스패너 로컬 좌표 · 중심 xy 와 크기 xy m). 가운데 손잡이(x -0.04~0.16 중 잡는 곳 x=0.06) 밑과 양옆은 비운다.
#  a: 머리 쪽 (x -0.165~-0.108, y -0.014~0.088) · b: 반대쪽 끝 (x 0.12~0.164, y -0.018~0.022)
END_POSTS = {'a': ((-0.130, 0.035), (0.040, 0.060)), 'b': ((0.140, 0.002), (0.040, 0.034))}
# 스패너 로컬 좌표: 긴 방향 x · 손잡이 폭 y(-0.015..0.021) · 두께 z(0.004..0.014). 손잡이 가운데를 잡는다.
HANDLE_LOCAL = (0.06, 0.003, 0.009)


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description='Isaac 마찰 파지 standalone (ROS 없음)',
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--headless', action='store_true', help='GUI 없이 실행')
    ap.add_argument('--usd', default=DEFAULT_USD, help='통합 장면 USD (기본: 그리퍼 게인 복사본)')
    ap.add_argument('--no-gain-check', action='store_true', help='그리퍼 게인이 공식값인지 확인하지 않음 (원본 USD 비교용)')
    ap.add_argument('--item-usd', default=DEFAULT_ITEM_USD, help='물체 USD (기본 spanner_Wrench.usda)')
    ap.add_argument('--item-offset', type=float, nargs=2, default=[0.63, 0.44], metavar=('FWD', 'LEFT'),
                    help='로봇 기준 손잡이 잡을 위치 [앞 m, 왼쪽 m] (기본 sim_config 의 pick_offset 과 같음)')
    ap.add_argument('--support', choices=['ends', 'full'], default='ends',
                    help='ends = 스패너 긴 축 양끝 두 받침 (손잡이 밑 · 양옆 비움 · 기본) · full = 전면 받침대 (이전 방식)')
    ap.add_argument('--pedestal-height', type=float, default=0.10, help='받침 높이 m (0 = 바닥에 놓음)')
    ap.add_argument('--grasp-along', type=float, default=0.06,
                    help='스패너 긴 축(로컬 x) 위 파지 위치 m (기본 0.06 은 lift 때 낙하 · 메시 무게중심 x≈-0.039 쪽인 -0.02 에서 PASS 3회 · '
                         '음수는 --grasp-along=-0.02 로 쓸 것)')
    ap.add_argument('--grasp-dz', type=float, default=0.0, help='TCP 높이 보정 m (손잡이 중심 기준 · +는 위)')
    ap.add_argument('--approach-height', type=float, default=None, help='접근 높이 m (기본 sim_config arm.approach_height)')
    ap.add_argument('--lift-height', type=float, default=None, help='들어 올리는 높이 m (기본 sim_config arm.lift_height)')
    ap.add_argument('--hold-seconds', type=float, default=2.0, help='든 채 유지하는 시간 (sim 초)')
    ap.add_argument('--min-rise', type=float, default=0.05, help='PASS 에 필요한 물체 상승량 m')
    ap.add_argument('--max-slip', type=float, default=0.02, help='유지 중 TCP 기준 물체 이동 허용치 m')
    ap.add_argument('--max-tcp-dist', type=float, default=0.06, help='끝에서 물체-TCP 거리 허용치 m')
    ap.add_argument('--max-base-drift', type=float, default=0.05, help='로봇 몸체 이동 허용치 m')
    ap.add_argument('--step-timeout', type=float, default=None, help='단계별 최대 sim 초 (기본 sim_config arm.step_timeout)')
    ap.add_argument('--timeout', type=float, default=240.0, help='전체 최대 wall 초')
    ap.add_argument('--settle-seconds', type=float, default=1.5, help='물체가 받침대에 내려앉는 시간 (sim 초)')
    ap.add_argument('--report', default='', help='결과 JSON 을 저장할 경로')
    ap.add_argument('--auto-play', action='store_true',
                    help='GUI 에서도 기다리지 않고 바로 reset/play (기본: GUI 는 정지 상태로 대기하다 사용자가 Play 를 누르면 시작)')
    ap.add_argument('--debug-timeline', default='', metavar='EVENTS',
                    help='[검증용] 툴바 대신 같은 timeline API 로 누름을 흉내냄. 예: "play@10,pause@18,play@20,stop@30" (대기 시작 후 wall 초)')
    ap.add_argument('--keep-open', action='store_true', help='판정 후 GUI 를 닫지 않음')
    ap.add_argument('--trace-hang', type=float, default=0.0, metavar='SEC',
                    help='SEC 초마다 모든 스레드의 파이썬 스택을 출력 (멈춘 위치 확인용)')
    ap.add_argument('--no-contact-log', action='store_true', help='패드-받침/물체 contact 로그를 끔 (기본: 켬 · 세션 레이어 ContactReportAPI)')
    ap.add_argument('--diag-gripper', action='store_true',
                    help='[진단] 단계마다 그리퍼 6관절 각도 · 패드 안쪽 간격 · TCP 떨림 · 팔 추종오차 · contact 쌍을 report 에 기록 (판정은 그대로)')
    ap.add_argument('--ik-mode', choices=['seed', 'previous', 'cache'], default='previous',
                    help='goto 의 IK 초기값 (standalone 안에서만 · 프로덕션 ArmMotion 은 그대로). previous = 직전 해를 초기값으로 (기본 · '
                         '접근 중 13 Hz 떨림 제거) · seed = ArmMotion 원본(매 프레임 고정 초기값) · cache = 같은 목표면 첫 해 재사용(실험 · 파지 FAIL)')
    ap.add_argument('--smooth-ik', action='store_true', help='--ik-mode cache 와 같음 (이전 실험 이름)')
    ap.add_argument('--motion', choices=['smooth', 'step'], default='smooth',
                    help='smooth = 직선 + min-jerk 궤적 · 물리 스텝마다 관절 목표 보간 (기본) · step = 이전 계단 명령 (--ik-mode 적용)')
    ap.add_argument('--cart-speed', type=float, default=0.25, help='[smooth] TCP 최고 속도 m/s')
    ap.add_argument('--ang-speed', type=float, default=0.8, help='[smooth] TCP 최고 회전 속도 rad/s')
    ap.add_argument('--joint-speed', type=float, default=0.5, help='[smooth] home 이동 최고 관절 속도 rad/s')
    ap.add_argument('--grip-margin-deg', type=float, default=0.5,
                    help='손가락이 물체에 막힌 뒤 주 관절 목표를 막힌 각도 + 이 값(deg)으로 유지 (기본 0.5). 원본처럼 닫힘 한계까지 계속 '
                         '지시하면 손가락이 한계(40.11°)까지 파고들며 스패너를 밀어내 떨어뜨리는 경우가 있음(전방 장착 frontarm-1). 음수 = 원본 방식')
    ap.add_argument('--arm-gains', '--diag-arm-gains', dest='arm_gains', choices=['usd', 'official'], default='official',
                    help='official = 팔 6관절 drive 를 NVIDIA 5.1 공식 UR10e 샘플 값(force 타입)으로 세션 레이어에서만 바꿈 (기본 · USD 저장 안 됨) · '
                         'usd = 통합 USD 값 그대로 (acceleration 625 / damping 0)')
    ap.add_argument('--diag-arm-trace', action='store_true',
                    help='[진단] 단계별 팔 관절 목표 · 실제 · TCP 를 모아 떨림 지표(목표 반전/초 · 속도 반전/초 · TCP 고주파 rms)를 report 에 기록')
    ap.add_argument('--diag-continue-open', action='store_true',
                    help='[진단] open 단계가 timeout 이어도 열림 명령을 유지한 채 다음 단계로 진행해 필요 여유를 측정. '
                         '판정은 항상 FAIL(timeout_open) 로 남고 PASS 가 될 수 없음')
    ap.add_argument('--diag-free-gripper', action='store_true',
                    help='[진단] 팔을 접은 채 공중에서 열기 → 닫기 → 열기를 3초씩 유지하며 관절 각도를 기록 (verdict=DIAG · 파지 판정 아님)')
    ap.add_argument('--mimic-freq', '--diag-mimic-freq', dest='mimic_freq', type=float, default=0.0, metavar='HZ',
                    help='손가락 mimic 관절 naturalFrequency 를 세션 레이어(저장 안 됨)에서만 바꿈 (기본 0 = USD/공식 값 2500 그대로). '
                         '손가락 maxForce 1000 일 때는 물면 패드가 5~11° 꺾였고 5000 이면 약 2° · maxForce 12 로는 2500 에서도 0.5~0.7° (런타임 실측)')
    ap.add_argument('--diag-min-clearance', type=float, default=0.01,
                    help='[진단] 패드 간격에서 물체 폭을 뺀 여유 기준 m (보고용 · 판정에 쓰지 않음)')
    ap.add_argument('--item-collision', choices=['usd', 'sdf', 'decomp-fine'], default='usd',
                    help='물체 충돌 근사를 세션 레이어(저장 안 됨)에서만 바꿈. usd = asset 의 convexDecomposition 기본값 그대로 · '
                         'sdf = 메시 거리장(SDF · 해상도 256) · decomp-fine = convexDecomposition 조각 64 · 복셀 200만 · 오차 2%%')
    ap.add_argument('--finger-max-force', type=float, default=12.0, metavar='NM',
                    help='손가락 주 관절 drive maxForce 를 세션 레이어(저장 안 됨)에서만 바꿈 (기본 12 ≈ 실제 2F-140 최대 파지력 125 N · '
                         '0 = USD/공식 값 1000). 1000 이면 닫을 때 패드가 물체 충돌 형상 안으로 8~12 mm 박힌다(화면상 손가락이 물체 통과)')
    ap.add_argument('--item-solver-iters', type=int, default=0, metavar='N',
                    help='물체 rigid body 의 solver position iteration 수를 세션 레이어에서만 바꿈 (0 = USD 값 그대로)')
    ap.add_argument('--snapshot', default='', metavar='DIR',
                    help='판정 직후 그리퍼 · 물체 주변을 여러 방향에서 렌더링해 DIR 에 PNG 저장 (정면 낮게 · 닫힘축 옆 · 아래에서 위로 · 위에서)')
    ap.add_argument('--verbose', action='store_true', help='프레임 단위 상태 출력 (초당 1회)')
    return ap.parse_known_args(argv)


def start_app(options, kit_args):
    if options.trace_hang > 0:
        import faulthandler
        faulthandler.dump_traceback_later(options.trace_hang, repeat=True)
    from isaacsim import SimulationApp

    print('[grasp] SimulationApp 시작', flush=True)
    app = SimulationApp({'headless': options.headless, 'extra_args': kit_args})
    print('[grasp] SimulationApp 준비됨', flush=True)
    return app


def configure(options):
    global args, HANDLE_LOCAL, omni, Gf, Usd, UsdGeom, UsdPhysics
    import omni.usd
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    args = options
    HANDLE_LOCAL = (args.grasp_along, *HANDLE_LOCAL[1:])


if __name__ == '__main__':
    options, kit_args = parse_args()
    simulation_app = start_app(options, kit_args)
    configure(options)

import numpy as np  # noqa: E402

from arm_link import q_inv, q_mul, q_rot, world_pose, yaw_quat  # noqa: E402
import grasp_diag  # noqa: E402
from arm_motion import ArmMotion  # noqa: E402
from spawn import load_config  # noqa: E402


def min_jerk(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


def slerp(q0, q1, s):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + s * (q1 - q0)
    else:
        th = math.acos(d)
        q = (math.sin((1 - s) * th) * q0 + math.sin(s * th) * q1) / math.sin(th)
    return q / np.linalg.norm(q)


def mat_to_quat(m):
    """3x3 회전행렬 → (w, x, y, z)."""
    m = np.asarray(m, float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


# NVIDIA Isaac Sim 5.1 공식 샘플 ur10e/ur/ur_gripper.usd 의 팔 6관절 drive (force 타입 · S3 에서 받은 파일에서 읽은 값)
OFFICIAL_ARM_DRIVES = {
    'ur_shoulder_pan_joint': (17226.220703125, 0.5742073655128479, 330.0),
    'ur_shoulder_lift_joint': (21281.20703125, 0.7093734741210938, 330.0),
    'ur_elbow_joint': (471094.78125, 15.70315933227539, 150.0),
    'ur_wrist_1_joint': (182618.796875, 6.0872931480407715, 56.0),
    'ur_wrist_2_joint': (4802.0947265625, 0.16006982326507568, 56.0),
    'ur_wrist_3_joint': (238.061279296875, 0.007935375906527042, 56.0),
}


class StandaloneArmMotion(ArmMotion):
    """ArmMotion 을 상속해 standalone 안에서만 팔 명령 방식을 바꾼다 (프로덕션 ArmMotion 은 그대로).

    motion=smooth (기본)
      goto : 목표가 바뀌면 지금 명령 자세(FK)에서 목표까지 직선 + min-jerk 속도 곡선(정지→가속→감속→정지) 궤적을 만든다.
             tick(1/60 s) 마다 다음 tick 시점의 자세를 IK(직전 해 초기값)로 풀고, 물리 스텝(1/240 s)마다 관절 목표를 선형 보간한다.
             → 원본의 '1/60 s 마다 0.00625 rad 계단 + 출발/정지 순간 속도 급변' 이 없다 (팔 drive damping 이 0 이라 계단이 곧 떨림).
      home : 관절 공간 min-jerk 로 같은 방식.
    motion=step : 이전 방식 (ArmMotion._command 의 계단 명령 · ik_mode 로 IK 초기값만 선택)
      seed = ArmMotion 원본 · previous = 직전 해 초기값 · cache = 같은 목표면 첫 해 재사용(실험 · 파지 FAIL)
    grip_hold : 손가락이 물체에 막힌 뒤 유지할 주 관절 목표 (rad). None 이면 원본처럼 닫힘 한계까지 계속 지시한다.
    """

    def __init__(self, world, robot_cfg, cfg, mode, motion='smooth', cart_speed=0.25, ang_speed=0.8, joint_speed=0.5):
        super().__init__(world, robot_cfg, cfg)
        self.ik_mode = mode
        self.motion = motion
        self.cart_speed, self.ang_speed, self.joint_speed = cart_speed, ang_speed, joint_speed
        self._ik_prev = None
        self._ik_key = None
        self._ik_target = None
        self.phys_t = 0.0
        self._seg = None
        self._interp = None
        self._q_cmd = None
        self.grip_hold = None
        self.phys_trace = None
        self.trace_step = ''
        self.ik_fallbacks = 0
        self._finger_interp = None
        self._finger_cmd = None

    # ── 물리 스텝 콜백 (1/240 s) ──
    @property
    def physics_callback_name(self):
        return f'grasp_arm_{self.robot_cfg["name"]}'

    def attach_physics(self, world):
        world.add_physics_callback(self.physics_callback_name, self._on_physics)

    def _on_physics(self, step):
        self.phys_t += float(step)
        if self.robot is None:
            return
        try:
            if self._interp is not None:
                t0, t1, qa, qb = self._interp
                a = 1.0 if t1 <= t0 else min(max((self.phys_t - t0) / (t1 - t0), 0.0), 1.0)
                q = qa + a * (qb - qa)
                self.robot.set_dof_position_targets(q, dof_indices=self.arm)
                self._q_cmd = q
            if self._finger_interp is not None:
                t0, t1, fa, fb = self._finger_interp
                a = 1.0 if t1 <= t0 else min(max((self.phys_t - t0) / (t1 - t0), 0.0), 1.0)
                self._finger_cmd = fa + a * (fb - fa)
                self.robot.set_dof_position_targets(self._finger_cmd, dof_indices=self.finger)
            if self.phys_trace is not None:
                self.phys_trace.sample(self.trace_step, self.phys_t, self._positions(self.arm))
        except Exception as exc:  # noqa: BLE001 - 콜백 예외가 시뮬레이션을 멈추지 않게
            print(f'[grasp] physics callback 오류: {exc}', flush=True)

    def _lookahead(self):
        return float(self.world.get_rendering_dt() or 1 / 60)

    def _current_cmd(self):
        if self._q_cmd is None:
            self._q_cmd = self.robot.get_dof_position_targets(dof_indices=self.arm).numpy()[0].astype(float)
        return self._q_cmd

    def _plan_to(self, q_next):
        """다음 tick 동안 현재 명령에서 q_next 까지 물리 스텝마다 보간한다 (안전 상한 2 rad/s · 정상 궤적은 훨씬 느림)."""
        cur = self._current_cmd().copy()
        la = self._lookahead()
        lim = 2.0 * la
        q_next = cur + np.clip(np.asarray(q_next, float) - cur, -lim, lim)
        self._interp = (self.phys_t, self.phys_t + la, cur, q_next)

    def _tcp_from_q(self, q):
        """명령 관절각의 TCP 자세 (Lula FK · 월드). 궤적 시작점을 '실제'가 아닌 '명령'에서 이어 명령이 끊기지 않게 한다."""
        p, r = self.ik.compute_forward_kinematics('tool0', np.asarray(q, float))
        tool_q = mat_to_quat(r)
        return np.asarray(p, float) + q_rot(tool_q, self.tcp_offset), q_mul(tool_q, self.tcp_rotation)

    def _pose_error(self, q, p_des, r_des):
        p, r = self._tcp_from_q(q)
        qe = q_mul(r_des, q_inv(r))
        if qe[0] < 0:
            qe = -qe
        return np.concatenate([p_des - p, 2.0 * qe[1:]]), p, r

    def _solve_local(self, q, p_des, r_des, iters=3, lam=0.01):
        """감쇠 최소제곱 Newton 몇 번 (관절 6 · TCP 6). 반환: (관절각, (위치 오차 m, 자세 오차 rad))."""
        q = np.array(q, float)
        for _ in range(iters):
            e, p0, r0 = self._pose_error(q, p_des, r_des)
            if np.linalg.norm(e[:3]) < 1e-6 and np.linalg.norm(e[3:]) < 1e-5:
                break
            J = np.zeros((6, len(q)))
            eps = 1e-6
            for i in range(len(q)):
                qi = q.copy()
                qi[i] += eps
                p, r = self._tcp_from_q(qi)
                dr = q_mul(r, q_inv(r0))
                if dr[0] < 0:
                    dr = -dr
                J[:3, i] = (p - p0) / eps
                J[3:, i] = 2.0 * dr[1:] / eps
            q = q + J.T @ np.linalg.solve(J @ J.T + lam * lam * np.eye(6), e)
        e, _, _ = self._pose_error(q, p_des, r_des)
        return q, (float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:])))

    def home(self):
        if self.motion != 'smooth':
            return super().home()
        import arm_motion as am
        if not self._ready() or not self._within_limits(self.arm, am._HOME):
            return 'fail'
        if self._seg is None or self._seg['kind'] != 'home':
            q0 = self._current_cmd().copy()
            T = max(0.5, 1.875 * float(np.max(np.abs(am._HOME - q0))) / self.joint_speed)
            self._seg = {'kind': 'home', 'key': 'home', 't0': self.phys_t, 'T': T, 'q0': q0}
        sg = self._seg
        s = min_jerk((self.phys_t + self._lookahead() - sg['t0']) / sg['T'])
        self._plan_to(sg['q0'] + s * (am._HOME - sg['q0']))
        cur = self._positions(self.arm)
        done = self.phys_t - sg['t0'] >= sg['T'] and np.max(np.abs(am._HOME - cur)) < np.deg2rad(2)
        return 'done' if done else 'running'

    def goto(self, pos, quat):
        if self.motion == 'smooth':
            return self._goto_smooth(pos, quat)
        if self.ik_mode == 'seed':
            return super().goto(pos, quat)
        import arm_motion as am
        if not self._ready():
            return 'fail'
        pos, quat = np.asarray(pos, dtype=float), np.asarray(quat, dtype=float)
        if (pos.shape != (3,) or quat.shape != (4,) or not np.isfinite(pos).all()
                or not np.isfinite(quat).all() or np.linalg.norm(quat) < 1e-9):
            return 'fail'
        quat = quat / np.linalg.norm(quat)
        tcp = world_pose(self.robot_cfg['tcp_prim'])
        base = world_pose(self.base)
        if tcp is None or base is None:
            return 'fail'
        angle = 2 * np.arccos(np.clip(abs(np.dot(tcp[1], quat)), 0, 1))
        if np.linalg.norm(tcp[0] - pos) < 0.01 and angle < np.deg2rad(3):
            return 'done'
        key = (tuple(np.round(pos, 5)), tuple(np.round(quat, 5)))
        if self.ik_mode == 'cache' and self._ik_key == key:
            target = self._ik_target
        else:
            tool_quat = q_mul(quat, q_inv(self.tcp_rotation))
            tool_pos = pos - q_rot(tool_quat, self.tcp_offset)
            self.ik.set_robot_base_pose(*base)
            seed = self._ik_prev if (self.ik_mode == 'previous' and self._ik_prev is not None) else am._GRASP_SEED
            target, success = self.ik.compute_inverse_kinematics(
                'tool0', tool_pos, tool_quat, warm_start=seed,
                position_tolerance=0.001, orientation_tolerance=0.01)
            if not success or not self._within_limits(self.arm, target):
                return 'fail'
            target = np.array(target)
            self._ik_prev = target
            self._ik_key, self._ik_target = key, target
        self._command(self.arm, target)
        return 'running'

    def _goto_smooth(self, pos, quat):
        if not self._ready():
            return 'fail'
        pos, quat = np.asarray(pos, dtype=float), np.asarray(quat, dtype=float)
        if (pos.shape != (3,) or quat.shape != (4,) or not np.isfinite(pos).all()
                or not np.isfinite(quat).all() or np.linalg.norm(quat) < 1e-9):
            return 'fail'
        quat = quat / np.linalg.norm(quat)
        tcp = world_pose(self.robot_cfg['tcp_prim'])
        base = world_pose(self.base)
        if tcp is None or base is None:
            return 'fail'
        key = (tuple(np.round(pos, 4)), tuple(np.round(quat, 4)))
        if self._seg is None or self._seg['key'] != key:
            # 베이스 자세는 구간 시작 때 한 번만 읽는다 (매 tick 읽으면 차체의 작은 흔들림에 팔 명령이 따라 반응한다)
            self._seg_base = (np.array(base[0], float), np.array(base[1], float))
            self.ik.set_robot_base_pose(*self._seg_base)
            q0 = self._current_cmd().copy()
            p0, r0 = self._tcp_from_q(q0)
            dist = float(np.linalg.norm(pos - p0))
            ang = 2 * math.acos(min(1.0, abs(float(np.dot(r0, quat)))))
            T = max(0.4, 1.875 * dist / self.cart_speed, 1.875 * ang / self.ang_speed)
            self._seg = {'kind': 'cart', 'key': key, 't0': self.phys_t, 'T': T, 'p0': p0, 'r0': r0, 'p1': pos, 'r1': quat,
                         'fk_vs_actual_m': float(np.linalg.norm(p0 - tcp[0]))}
            if self._ik_prev is None:
                self._ik_prev = q0
        sg = self._seg
        self.ik.set_robot_base_pose(*self._seg_base)
        s = min_jerk((self.phys_t + self._lookahead() - sg['t0']) / sg['T'])
        p = sg['p0'] + s * (sg['p1'] - sg['p0'])
        r = slerp(sg['r0'], sg['r1'], s)
        tool_quat = q_mul(r, q_inv(self.tcp_rotation))
        tool_pos = p - q_rot(tool_quat, self.tcp_offset)
        # 허용오차(1 mm) 안이면 아무 데서나 멈추는 Lula IK 는 tick 마다 해가 조금씩 튀어 그 자체가 떨림이 된다.
        # → 직전 명령 관절각에서 시작하는 국소 Newton 보정(감쇠 최소제곱 · FK 수치 야코비안)으로 연속인 해를 만든다.
        target, res = self._solve_local(self._ik_prev, p, r)
        if res[0] > 0.001 or res[1] > 0.01:                 # 국소 보정이 수렴하지 않으면(특이점 등) 원본 IK 로
            self.ik_fallbacks += 1
            target, success = self.ik.compute_inverse_kinematics(
                'tool0', tool_pos, tool_quat, warm_start=self._ik_prev,
                position_tolerance=0.001, orientation_tolerance=0.01)
            if not success:
                return 'fail'
        if not self._within_limits(self.arm, target):
            return 'fail'
        self._ik_prev = np.array(target, float)
        self._plan_to(self._ik_prev)
        angle = 2 * np.arccos(np.clip(abs(np.dot(tcp[1], quat)), 0, 1))
        arrived = np.linalg.norm(tcp[0] - pos) < 0.01 and angle < np.deg2rad(3)
        return 'done' if (self.phys_t - sg['t0'] >= sg['T'] and arrived) else 'running'

    def _command(self, indices, target):
        """[smooth] 손가락 명령도 원본과 같은 속도 상한으로 하되 tick 계단 대신 물리 스텝마다 보간한다 (닫는 동안 팔이 60 Hz 로 흔들리지 않게)."""
        if self.motion != 'smooth' or indices is not self.finger:
            return super()._command(indices, target)
        prev = self._finger_cmd if self._finger_cmd is not None else \
            self.robot.get_dof_position_targets(dof_indices=indices).numpy()[0].astype(float)
        max_step = 1.5 * self.world.get_physics_dt()
        cmd = prev + np.clip(np.asarray(target, float) - prev, -max_step, max_step)
        self._finger_interp = (self.phys_t, self.phys_t + self._lookahead(), prev, cmd)

    def _finger_direct(self, target):
        self._finger_interp = None
        self._finger_cmd = np.asarray(target, float)
        self.robot.set_dof_position_targets(self._finger_cmd, dof_indices=self.finger)

    def gripper(self, close):
        if close and self.grip_hold is not None:
            if not self._ready():
                return 'fail'
            o0, c0 = float(self.opened[0]), float(self.closed[0])
            frac = (self.grip_hold - o0) / (c0 - o0)
            self._finger_direct(self.opened + frac * (self.closed - self.opened))
            return 'done'
        r = super().gripper(close)
        if r == 'done' and self.motion == 'smooth':       # 원본은 완료 시 목표를 직접 쓴다 → 보간이 덮어쓰지 않게 정리
            self._finger_direct(self.closed if close else self.opened)
        return r


class Abort(Exception):
    """장면 · prim 문제처럼 파지 판정 전에 실행 자체가 불가능한 경우 (종료코드 2)."""

    def __init__(self, reason, detail=''):
        super().__init__(reason)
        self.reason, self.detail = reason, detail


def parse_debug_events(text):
    ev = []
    for part in [p.strip() for p in text.split(',') if p.strip()]:
        name, _, at = part.partition('@')
        if name not in ('play', 'pause', 'stop') or not at:
            raise SystemExit(f'--debug-timeline 형식 오류: {part}')
        ev.append((name, float(at)))
    return sorted(ev, key=lambda e: e[1])


def log(msg):
    print(f'[grasp] {msg}', flush=True)


def stage():
    return omni.usd.get_context().get_stage()


def read_gain():
    prim = stage().GetPrimAtPath(GAIN_JOINT)
    if not prim.IsValid():
        raise Abort('robot_prim_not_found', GAIN_JOINT)
    return {k.split(':')[-1]: prim.GetAttribute(k).Get() for k in EXPECTED_GAIN}, \
        prim.GetAttribute('drive:angular:physics:type').Get()


def check_gain():
    gains, drive_type = read_gain()
    log(f'그리퍼 drive: stiffness={gains["stiffness"]} damping={gains["damping"]} '
        f'maxForce={gains["maxForce"]} type={drive_type}')
    bad = [k for k, v in EXPECTED_GAIN.items()
           if not math.isclose(float(stage().GetPrimAtPath(GAIN_JOINT).GetAttribute(k).Get()), v, rel_tol=1e-4, abs_tol=1e-9)]
    if bad and not args.no_gain_check:
        raise Abort('gain_mismatch', f'공식 값과 다른 속성 {bad} (--no-gain-check 로 건너뛸 수 있음)')
    return gains, str(drive_type)


def deactivate_ros_graphs():
    st = stage()
    names = []
    with Usd.EditContext(st, st.GetSessionLayer()):
        for prim in st.GetPrimAtPath('/World').GetChildren():
            if prim.GetTypeName() == 'OmniGraph':
                prim.SetActive(False)
                names.append(str(prim.GetPath()))
    log(f'ROS2 OmniGraph 비활성화: {names}')


def override_arm_gains(robot_prim):
    """팔 6관절 drive 를 공식 샘플 값으로 세션 레이어에서만 바꾼다 (USD 파일 저장 안 됨)."""
    st = stage()
    before = {}
    with Usd.EditContext(st, st.GetSessionLayer()):
        for name, (k, d, f) in OFFICIAL_ARM_DRIVES.items():
            prim = st.GetPrimAtPath(f'{robot_prim}/joints/{name}')
            if not prim.IsValid():
                raise Abort('robot_prim_not_found', str(prim.GetPath()))
            before[name] = {a: prim.GetAttribute(f'drive:angular:physics:{a}').Get()
                            for a in ('type', 'stiffness', 'damping', 'maxForce')}
            prim.GetAttribute('drive:angular:physics:type').Set('force')
            prim.GetAttribute('drive:angular:physics:stiffness').Set(k)
            prim.GetAttribute('drive:angular:physics:damping').Set(d)
            prim.GetAttribute('drive:angular:physics:maxForce').Set(f)
    log(f'팔 drive 를 공식 샘플 값으로 세션 override (USD 저장 안 됨 · --arm-gains usd 면 USD 값): 원래 {before["ur_shoulder_pan_joint"]}')
    return {'saved_to_usd': False, 'before': before,
            'after': {n: dict(zip(('stiffness', 'damping', 'maxForce'), v), type='force') for n, v in OFFICIAL_ARM_DRIVES.items()}}


def override_item_collision(item):
    """물체 메시들의 충돌 근사를 세션 레이어에서만 바꾼다 (asset · 장면 파일 저장 안 됨)."""
    from pxr import PhysxSchema
    st = stage()
    done = []
    with Usd.EditContext(st, st.GetSessionLayer()):
        for prim in Usd.PrimRange(item):
            if not prim.IsA(UsdGeom.Mesh) or not prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                continue
            mc = UsdPhysics.MeshCollisionAPI(prim)
            if args.item_collision == 'sdf':
                mc.CreateApproximationAttr().Set('sdf')
                PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(prim).CreateSdfResolutionAttr().Set(256)
            else:
                mc.CreateApproximationAttr().Set('convexDecomposition')
                api = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(prim)
                api.CreateMaxConvexHullsAttr().Set(64)
                api.CreateVoxelResolutionAttr().Set(2000000)
                api.CreateErrorPercentageAttr().Set(2.0)
                api.CreateHullVertexLimitAttr().Set(64)
            done.append(prim.GetName())
    log(f'물체 충돌 근사 세션 override → {args.item_collision} ({done}) · 저장 안 됨')


def snapshot_views(out_dir, test, base_path):
    """판정 직후 TCP 주변을 렌더링 (replicator · headless 가능). 반환: 저장한 파일 경로들."""
    import omni.replicator.core as rep
    from PIL import Image
    os.makedirs(out_dir, exist_ok=True)
    tcp = world_pose(test.rcfg['tcp_prim'])[0]
    base = world_pose(base_path)
    fwd = q_rot(base[1], np.array([1.0, 0, 0]))
    fwd[2] = 0
    fwd /= np.linalg.norm(fwd)
    close_ax = np.array([-math.sin(test.yaw), math.cos(test.yaw), 0.0])     # 스패너 로컬 y = 닫힘 방향
    long_ax = np.array([math.cos(test.yaw), math.sin(test.yaw), 0.0])
    look = tcp - np.array([0, 0, 0.01])
    views = {
        'front_low': (look + 0.45 * fwd + np.array([0, 0, 0.02]), look),
        'across_closing': (look + 0.30 * long_ax + np.array([0, 0, 0.03]), look),
        'along_closing': (look + 0.30 * close_ax + np.array([0, 0, 0.03]), look),
        'from_below': (look + 0.06 * long_ax + np.array([0, 0, -max(0.08, test.top - 0.02)]), look),
        'from_above': (look + 0.04 * long_ax + 0.03 * close_ax + np.array([0, 0, 0.32]), look),
    }
    saved = []
    for name, (eye, at) in views.items():
        cam = rep.create.camera(position=tuple(float(v) for v in eye), look_at=tuple(float(v) for v in at), focal_length=24.0,
                                 clipping_range=(0.005, 1000.0))      # 기본 근거리 클립이 커서 가까운 물체가 잘림
        rp = rep.create.render_product(cam, (960, 720))
        ann = rep.AnnotatorRegistry.get_annotator('rgb')
        ann.attach(rp)
        for _ in range(3):
            rep.orchestrator.step(rt_subframes=8)          # timeline 정지 = 판정 순간 상태 그대로
        path = os.path.join(out_dir, f'{name}.png')
        Image.fromarray(np.asarray(ann.get_data())[:, :, :3]).save(path)
        ann.detach()
        rp.destroy()
        saved.append(path)
        log(f'snapshot: {path}')
    return saved


def yaw_rot_xy(yaw, v):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def closing_axis_world(rcfg, grasp_quat):
    """손가락이 닫히는 방향(월드 수평 단위벡터) = 두 패드 사이 축을 TCP 프레임으로 옮겨 grasp 자세에 적용."""
    base = rcfg['prim']
    left = world_pose(f'{base}/gripper_left_inner_finger_pad')
    right = world_pose(f'{base}/gripper_right_inner_finger_pad')
    tcp = world_pose(rcfg['tcp_prim'])
    if left is None or right is None or tcp is None:
        raise Abort('tcp_prim_not_found', '손가락 패드 또는 TCP prim 없음')
    axis_tcp = q_rot(q_inv(tcp[1]), right[0] - left[0])
    axis_tcp /= np.linalg.norm(axis_tcp)
    axis = q_rot(grasp_quat, axis_tcp)
    flat = np.array([axis[0], axis[1]])
    if np.linalg.norm(flat) < 0.8:
        raise Abort('arm_init_failed', f'grasp_quat 에서 손가락 닫힘 방향이 수평이 아님: {axis.round(3)}')
    return flat / np.linalg.norm(flat)


def place_scene_objects(rcfg, cfg, base_pos, base_yaw_q, grasp_quat):
    """받침대와 스패너를 물리 시작 전에 놓는다. 이후 물체 포즈는 쓰지 않는다."""
    st = stage()
    base_yaw = 2 * math.atan2(base_yaw_q[3], base_yaw_q[0])
    fwd, left = args.item_offset
    target_xy = base_pos[:2] + yaw_rot_xy(base_yaw, (fwd, left))

    top = float(args.pedestal_height)
    if top > 0 and args.support == 'full':
        size_f, size_l = 0.26, 0.30
        cube = UsdGeom.Cube.Define(st, PEDESTAL_PATH)
        cube.CreateSizeAttr(1.0)
        cube.CreateDisplayColorAttr([Gf.Vec3f(0.55, 0.42, 0.28)])
        xf = UsdGeom.Xformable(cube.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(float(target_xy[0]), float(target_xy[1]), top / 2))
        xf.AddRotateZOp().Set(math.degrees(base_yaw))
        xf.AddScaleOp().Set(Gf.Vec3f(size_f, size_l, top))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())          # RigidBody 없음 = 고정

    axis = closing_axis_world(rcfg, grasp_quat)
    # 스패너 로컬 y 가 손가락 닫힘 방향과 나란하도록 (폭 3.6 cm 를 양쪽에서 문다)
    yaw = math.atan2(axis[1], axis[0]) - math.pi / 2
    hl = np.array(HANDLE_LOCAL)
    origin_xy = target_xy - yaw_rot_xy(yaw, hl[:2])
    item = st.DefinePrim(ITEM_PATH, 'Xform')
    item.GetReferences().AddReference(args.item_usd)
    xf = UsdGeom.Xformable(item)
    xf.AddTranslateOp().Set(Gf.Vec3d(float(origin_xy[0]), float(origin_xy[1]), top + 0.002))
    xf.AddRotateZOp().Set(math.degrees(yaw))
    if top > 0 and args.support == 'ends':
        for key, (c, sz) in END_POSTS.items():
            cxy = origin_xy + yaw_rot_xy(yaw, c)
            cube = UsdGeom.Cube.Define(st, f'{SUPPORT_PREFIX}_{key}')
            cube.CreateSizeAttr(1.0)
            cube.CreateDisplayColorAttr([Gf.Vec3f(0.55, 0.42, 0.28)])
            xf = UsdGeom.Xformable(cube.GetPrim())
            xf.AddTranslateOp().Set(Gf.Vec3d(float(cxy[0]), float(cxy[1]), top / 2))
            xf.AddRotateZOp().Set(math.degrees(yaw))
            xf.AddScaleOp().Set(Gf.Vec3f(sz[0], sz[1], top))
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())      # RigidBody 없음 = 고정
            log(f'받침 {key}: 스패너 로컬 중심 {c} 크기 {sz} 높이 {top} → 월드 xy {cxy.round(3)}')
    if args.item_collision != 'usd':
        override_item_collision(item)
    if args.item_solver_iters > 0:
        from pxr import PhysxSchema
        with Usd.EditContext(st, st.GetSessionLayer()):
            for prim in Usd.PrimRange(item):
                if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSolverPositionIterationCountAttr().Set(args.item_solver_iters)
        log(f'물체 solver position iteration 세션 override → {args.item_solver_iters} (저장 안 됨)')
    log(f'스패너 배치(물리 시작 전): 손잡이 목표 xy={target_xy.round(3)} · 받침대 {top} m({args.support}) · '
        f'닫힘 방향={axis.round(3)} · yaw={math.degrees(yaw):.1f}°')
    return yaw, top


class Test:
    """프레임마다 tick() · 단계 하나씩 진행."""

    def __init__(self, world, motion, rcfg, cfg, yaw, top):
        self.world, self.m, self.rcfg, self.cfg = world, motion, rcfg, cfg
        self.dt = 1 / 60                       # 첫 tick 의 기본값 · 이후는 world.current_time 으로 실측한 sim 시간
        self.sim_t = 0.0
        self._last_sim = None
        self.arm = cfg['arm']
        self.approach = args.approach_height if args.approach_height is not None else self.arm['approach_height']
        self.lift = args.lift_height if args.lift_height is not None else self.arm['lift_height']
        self.step_timeout = args.step_timeout if args.step_timeout is not None else self.arm['step_timeout']
        self.yaw, self.top = yaw, top
        self.frame = 0
        self.i = 0
        self.t_step = 0.0
        self.finished, self.passed, self.reason = False, False, ''
        self.log = []
        self.metrics = {}
        self.finger_hist = []
        self.hold = []
        self.base0 = None
        self.diag_on = args.diag_gripper or args.diag_free_gripper
        self.arm_trace = grasp_diag.ArmTrace() if args.diag_arm_trace else None
        self.diag = {}
        self.samples = []
        self.primary = ''
        self.pads = self.monitor = self.item_width = None
        self.mimic_spec = []
        self.quat = None
        self.grasp = None
        self.steps = [('settle', self.s_settle), ('home', self.s_home), ('open', self.s_open),
                      ('above', self.s_above), ('down', self.s_down), ('close', self.s_close),
                      ('squeeze', self.s_squeeze), ('lift', self.s_lift), ('hold', self.s_hold)]
        if args.diag_free_gripper:          # 접은 자세에서 그리퍼만 (파지 판정 아님)
            self.steps = [('settle', self.s_settle), ('home', self.s_home), ('free_open', self.s_free(False)),
                          ('free_close', self.s_free(True)), ('free_reopen', self.s_free(False))]

    # ── 공통 ──
    @property
    def t(self):
        return self.sim_t                      # 실제 시뮬레이션 시간 (s) · tick 횟수가 아님

    def item_pos(self):
        p = world_pose(ITEM_PATH)
        return None if p is None else p[0]

    def handle_world(self):
        p = world_pose(ITEM_PATH)
        return p[0] + q_rot(p[1], np.array(HANDLE_LOCAL))

    def finger(self):
        return float(self.m._positions(self.m.finger)[0])

    def finger_diag(self):
        """손가락 실제/목표 각도 (deg) · 열림/닫힘 목표 · 관절 한계."""
        try:
            idx = self.m.finger
            tgt = self.m.robot.get_dof_position_targets(dof_indices=idx).numpy()[0]
            return {'actual_deg': round(math.degrees(self.finger()), 2),
                    'target_deg': round(math.degrees(float(tgt[0])), 2),
                    'open_cmd_deg': round(math.degrees(float(self.m.opened[0])), 2),
                    'close_cmd_deg': round(math.degrees(float(self.m.closed[0])), 2),
                    'limits_deg': [round(math.degrees(float(v)), 2) for v in self.m.limits[idx[0]]],
                    'dof_indices': [int(v) for v in idx]}
        except Exception as exc:  # noqa: BLE001 - 진단 실패가 판정을 막지 않게
            return {'error': f'{type(exc).__name__}: {exc}'}

    def s_free(self, close):
        def step():
            self.m.gripper(close)
            return 'done' if self.t_step >= 3.0 else 'running'
        return step

    def snapshot(self, name):
        """[진단] 단계 끝 상태: 그리퍼 6관절 · 패드 안쪽 간격 · TCP 떨림 · 팔 추종오차 · contact."""
        if not self.diag_on or name in self.diag:
            return
        try:
            robot = self.m.robot
            names, idx = grasp_diag.gripper_dofs(robot)
            pos = np.degrees(robot.get_dof_positions(dof_indices=idx).numpy()[0])
            tgt = np.degrees(robot.get_dof_position_targets(dof_indices=idx).numpy()[0])
            rec = {'gripper_dof_deg': {n: round(float(v), 2) for n, v in zip(names, pos)},
                   'gripper_target_deg': {n: round(float(v), 2) for n, v in zip(names, tgt)}}
            gap = self.pads.gap() if self.pads else None
            low = self.pads.lowest_z() if self.pads else None
            rec['pad_inner_gap_m'] = None if gap is None else round(gap, 4)
            rec['pad_lowest_z_m'] = None if low is None else round(low, 4)
            rec['pad_lowest_minus_pedestal_top_m'] = None if low is None else round(low - self.top, 4)
            if gap is not None and self.item_width:
                rec['clearance_over_item_width_m'] = round(gap - self.item_width, 4)
                rec['clearance_ok'] = bool(gap - self.item_width >= args.diag_min_clearance)
            rows = [p for (t, p) in self.samples if t >= self.t - 1.0] or [p for (_, p) in self.samples]
            if len(rows) > 3:
                a = np.array(rows)
                rec['tcp_jitter_std_mm'] = (a.std(0) * 1000).round(2).tolist()
                rec['tcp_jitter_p2p_mm'] = float(np.ptp(a, axis=0).max() * 1000)
            arm = self.m.arm
            err = np.degrees(np.abs(robot.get_dof_position_targets(dof_indices=arm).numpy()[0]
                                    - robot.get_dof_positions(dof_indices=arm).numpy()[0]))
            rec['arm_target_error_deg_max'] = round(float(err.max()), 2)
            if getattr(self, 'rest', None) is not None and self.item_pos() is not None:
                rec['item_shift_from_rest_m'] = round(float(np.linalg.norm(self.item_pos() - self.rest)), 4)
            if self.monitor:
                rec['contacts'] = self.monitor.summary(name)
            self.diag[name] = rec
        except Exception as exc:  # noqa: BLE001 - 진단 실패가 판정을 막지 않게
            self.diag[name] = {'error': f'{type(exc).__name__}: {exc}'}

    def log_contacts(self, name):
        """단계가 끝날 때 패드-받침 · 패드-물체 · 그 밖의 gripper 접촉 이벤트 수를 한 줄로 남긴다."""
        if not self.monitor:
            return
        out = {}
        for pair, rec in self.monitor.data.get(name, {}).items():
            side = next((('L' if 'left' in p else 'R') for p in pair if 'inner_finger_pad' in p), None)
            other = next((p for p in pair if 'inner_finger_pad' not in p), pair[0])
            kind = 'support' if 'grasp_test_pedestal' in other else ('item' if 'items/grasp_test' in other else 'other')
            if side is None:
                kind = f'gripper-{kind}' if kind != 'other' else 'other'
                side = '-'
            key = f'{side}:{kind}'
            out[key] = out.get(key, 0) + rec['events']
        if out:
            log(f'  접촉[{name}] ' + ' '.join(f'{k}={v}' for k, v in sorted(out.items())))
            self.metrics.setdefault('contact_events_by_step', {})[name] = out

    def end(self, passed, reason):
        if self.primary and passed:                       # 진단으로 계속 진행했어도 PASS 로 둘 수 없다
            self.metrics['diag_continued_outcome'] = reason
            passed, reason = False, self.primary
        self.snapshot(self.steps[min(self.i, len(self.steps) - 1)][0])
        if not passed:
            self.metrics['finger_diag_at_end'] = self.finger_diag()
            self.metrics['failed_step'] = self.steps[min(self.i, len(self.steps) - 1)][0]
            self.metrics['item_z_at_end'] = None if self.item_pos() is None else float(self.item_pos()[2])
        self.finished, self.passed, self.reason = True, passed, reason

    def check_invariants(self):
        prim = stage().GetPrimAtPath(ITEM_PATH)
        rb = UsdPhysics.RigidBodyAPI(prim)
        kin = rb.GetKinematicEnabledAttr().Get() if rb else None
        enabled = rb.GetRigidBodyEnabledAttr().Get() if rb else None
        if not rb or kin or enabled is False:
            self.end(False, 'item_not_dynamic')
            self.metrics['item_not_dynamic'] = {'kinematic': kin, 'rigidBodyEnabled': enabled}
            return False
        base = world_pose(self.base_path)
        if base is not None and self.base0 is not None:
            drift = float(np.linalg.norm(base[0][:2] - self.base0))
            self.metrics['base_drift_max'] = max(self.metrics.get('base_drift_max', 0.0), drift)
            if drift > args.max_base_drift:
                self.end(False, 'base_moved')
                return False
        return True

    def fail_if(self, r, name):
        if r == 'fail':
            self.end(False, f'ik_fail_{name}')
            return True
        return False

    # ── 단계 ──
    def s_settle(self):
        p = self.item_pos()
        if p is None:
            self.end(False, 'item_settle_failed')
            return 'fail'
        if p[2] < self.top - 0.05:
            self.end(False, 'item_settle_failed')
            self.metrics['settle_detail'] = f'받침대 밖으로 떨어짐 z={p[2]:.3f}'
            return 'fail'
        if self.t_step < args.settle_seconds:
            self.prev = p
            return 'running'
        if np.linalg.norm(p - self.prev) > 1e-4 and self.t_step < args.settle_seconds + 3.0:
            self.prev = p
            return 'running'
        try:                                            # 물리 엔진이 쓰는 물체 충돌 폭 (보이는 메시 폭과 비교)
            zs = [HANDLE_LOCAL[2] + dz for dz in (-0.004, -0.002, 0.0, 0.002, 0.004)]
            self.metrics['item_collision_width_probe'] = grasp_diag.collision_width_probe(ITEM_PATH, HANDLE_LOCAL[0], zs)
        except Exception as exc:  # noqa: BLE001
            self.metrics['item_collision_width_probe_error'] = f'{type(exc).__name__}: {exc}'
        hp = self.handle_world()
        self.rest = p.copy()
        self.grasp = hp.copy()
        self.metrics['item_rest_z'] = float(p[2])
        pose = world_pose(ITEM_PATH)
        self.metrics['item_rest_tilt_deg'] = float(math.degrees(math.acos(np.clip(q_rot(pose[1], np.array([0, 0, 1.0]))[2], -1, 1))))
        self.metrics['handle_rest'] = hp.round(4).tolist()
        if abs(hp[2] - (self.top + HANDLE_LOCAL[2])) > 0.012:
            self.end(False, 'item_settle_failed')
            self.metrics['settle_detail'] = f'손잡이 높이 {hp[2]:.3f} (기대 {self.top + HANDLE_LOCAL[2]:.3f})'
            return 'fail'
        self.z0 = float(hp[2])
        base = world_pose(self.base_path)
        self.base0 = base[0][:2].copy()
        return 'done'

    def s_home(self):
        return self.m.home()

    def s_open(self):
        return self.m.gripper(False)

    def _goto(self, dz):
        target = self.grasp + np.array([0.0, 0.0, args.grasp_dz + dz])
        return self.m.goto(target, self.quat)

    def s_above(self):
        return self._goto(self.approach)

    def s_down(self):
        r = self._goto(0.0)
        if r == 'done':
            tcp = world_pose(self.rcfg['tcp_prim'])[0]
            self.metrics['tcp_error_at_grasp'] = float(np.linalg.norm(tcp - (self.grasp + [0, 0, args.grasp_dz])))
            self.metrics['finger_open'] = self.finger()
        return r

    def s_close(self):
        r = self.m.gripper(True)
        if r == 'fail':
            return 'fail'
        pos = self.finger()
        self.finger_hist.append((self.t, pos))
        closed_gap = abs(self.m.closed[0] - pos)
        gap = self.pads.gap() if self.pads else None
        # 한계 2° 이내라도 양쪽 패드가 물체와 접촉 중이면 빈손이 아니다 (손잡이 3.7 cm 는 한계 근처에서 문다).
        # 패드 간격(코너 투영)은 이 구간에서 신뢰하기 어려워 기록만 하고 판정에는 쓰지 않는다. 접촉 감시가 없으면 각도만 쓴다.
        empty = not self.pads_hold_item('close') if self.monitor else True
        if closed_gap < math.radians(2.0) and empty:
            self.metrics['finger_closed_empty'] = pos
            self.metrics['pad_gap_at_closed_m'] = gap
            self.metrics['pads_touching_item_at_closed'] = bool(self.monitor and self.pads_hold_item('close'))
            self.end(False, 'gripper_closed_empty')
            return 'fail'
        # 닫기 시작 후 0.4 초 동안 0.2° 이내로 멈췄으면 물체에 막힌 것
        if self.t_step > 0.5:
            old = [p for (t, p) in self.finger_hist if t <= self.t - 0.4]
            moved = (pos - self.metrics['finger_open']) * (1.0 if self.m.closed[0] > self.m.opened[0] else -1.0)  # 닫히는 쪽 진행만
            if old and abs(pos - old[-1]) < math.radians(0.2) and moved > math.radians(3.0):
                self.record_mimic('close_full_load')
                if args.grip_margin_deg >= 0:              # 쥐는 힘 제한: 막힌 각도 + margin 으로 목표를 낮춘다
                    sign = 1.0 if self.m.closed[0] > self.m.opened[0] else -1.0
                    self.m.grip_hold = pos + sign * math.radians(args.grip_margin_deg)
                    self.metrics['grip_hold_deg'] = round(math.degrees(self.m.grip_hold), 3)
                self.metrics['finger_stalled'] = pos
                self.metrics['finger_stroke_deg'] = math.degrees(moved)
                self.metrics['finger_to_limit_deg'] = math.degrees(closed_gap)
                self.metrics['pad_gap_at_stall_m'] = gap
                self.metrics['item_z_before_lift'] = float(self.handle_world()[2])
                return 'done'
        return 'running'

    def record_mimic(self, label):
        """손가락 링크가 mimic 관계식에서 벗어난 각도 (deg) · 패드 기울기 / 한쪽 덜 닫힘의 직접 지표."""
        if not self.mimic_spec:
            return
        try:
            err = grasp_diag.mimic_errors_deg(self.m.robot, self.mimic_spec)
            self.metrics.setdefault('mimic_error_deg', {})[label] = err     # 같은 label 이면 마지막 값
            worst = round(max(abs(v) for v in err.values()), 2) if err else 0.0
            key = f'mimic_error_max_abs_deg_{label}'
            self.metrics[key] = max(self.metrics.get(key, 0.0), worst)
        except Exception as exc:  # noqa: BLE001
            self.metrics['mimic_error_deg_error'] = f'{type(exc).__name__}: {exc}'

    def record_contact_points(self, label):
        """패드-물체 접촉점을 물체 로컬 좌표(mm)로 · 손잡이 폭 방향 = 로컬 y (보이는 메시 -15.0~20.5 mm)."""
        if not self.monitor:
            return
        pose = world_pose(ITEM_PATH)
        out = {}
        for pair, rec in self.monitor.data.get(label, {}).items():
            if 'items/grasp_test' not in ' '.join(pair) or 'last_points' not in rec:
                continue
            g = next(p for p in pair if 'items/grasp_test' not in p)
            loc = [(q_rot(q_inv(pose[1]), np.array(pt[:3]) - pose[0]) * 1000).round(1).tolist() + [round(pt[3] * 1000, 2)]
                   for pt in rec['last_points']]
            out[f'{g} <-> {next(p for p in pair if "items/grasp_test" in p).split("/")[-1]}'] = loc
        self.metrics.setdefault('contact_points_item_local_mm', {})[label] = out

    def record_penetration(self, label):
        """패드 충돌 상자 안에 들어간 물체 '보이는 메시' 꼭짓점 수 · 깊이 · 두 패드 안쪽 면 간격 (화면상 통과 여부의 수치)."""
        try:
            self.metrics.setdefault('pad_vs_item_visual', {})[label] = grasp_diag.pad_penetration(stage(), self.rcfg['prim'], ITEM_PATH)
        except Exception as exc:  # noqa: BLE001
            self.metrics['pad_vs_item_visual_error'] = f'{type(exc).__name__}: {exc}'

    def pads_hold_item(self, step):
        """이 단계에서 왼쪽 · 오른쪽 패드가 모두 스패너와 접촉했는가 (PhysX contact report)."""
        sides = set()
        for pair in self.monitor.data.get(step, {}):
            if any('inner_finger_pad' in p for p in pair) and any('items/grasp_test/' in p for p in pair):
                sides.update('L' if 'left' in p else 'R' for p in pair if 'inner_finger_pad' in p)
        return sides == {'L', 'R'}

    def s_squeeze(self):
        self.m.gripper(True)
        return 'done' if self.t_step >= 0.5 else 'running'

    def trace(self, phase):
        """lift / hold 동안 약 10 Hz 로 물체 상승 · TCP 높이 · 손가락 각도를 report 에 남긴다."""
        if self.frame % 6:
            return
        tcp = world_pose(self.rcfg['tcp_prim'])
        self.metrics.setdefault('lift_hold_trace', []).append(
            [phase, round(self.t_step, 2), round(float(self.handle_world()[2] - self.z0), 4),
             round(float(tcp[0][2] - self.z0), 4), round(math.degrees(self.finger()), 2)])

    def s_lift(self):
        self.m.gripper(True)
        self.trace('lift')
        r = self._goto(self.lift)
        if r == 'done':
            tcp = world_pose(self.rcfg['tcp_prim'])
            self.tcp_before_hold = tcp
            self.tcp_hold_start = tcp[0].copy()
            p = world_pose(ITEM_PATH)
            self.rel0 = q_rot(q_inv(tcp[1]), p[0] - tcp[0])
        return r

    def s_hold(self):
        self.m.gripper(True)
        self.trace('hold')
        if self.frame % 6 == 0:
            self.record_mimic('hold')
        self.metrics['hold_goto_last'] = self.m.goto(self.grasp + np.array([0.0, 0.0, args.grasp_dz + self.lift]), self.quat)
        tcp = world_pose(self.rcfg['tcp_prim'])
        p = world_pose(ITEM_PATH)
        rise = float(self.handle_world()[2] - self.z0)
        rel = q_rot(q_inv(tcp[1]), p[0] - tcp[0])
        slip = float(np.linalg.norm(rel - self.rel0))
        self.hold.append((rise, slip, float(np.linalg.norm(p[0] - tcp[0]))))
        if self.t_step < args.hold_seconds:
            return 'running'
        self.record_penetration('hold')
        self.record_contact_points('hold')
        rises = [h[0] for h in self.hold]
        slips = [h[1] for h in self.hold]
        self.metrics.update(rise_end=rises[-1], rise_min_during_hold=min(rises), rise_max=max(rises),
                            slip_max=max(slips), item_tcp_dist_end=self.hold[-1][2],
                            tcp_rise=float(tcp[0][2] - self.grasp[2] - args.grasp_dz))
        if min(rises) < args.min_rise:
            self.end(False, 'grasp_lost')
        elif max(slips) > args.max_slip:
            self.end(False, 'slipped')
        elif self.hold[-1][2] > args.max_tcp_dist:
            self.end(False, 'item_far_from_tcp')
        else:
            self.end(True, 'pass')
        return 'done'

    # ── 진행 ──
    def tick(self):
        self.frame += 1
        now = float(self.world.current_time)           # 물리 시간 · tick 하나가 1/60 s 라고 가정하지 않고 실측한다
        dt = now - self._last_sim if self._last_sim is not None else 1 / 60
        self.dt = dt if 0 < dt < 0.1 else 1 / 60
        self._last_sim = now
        self.sim_t += self.dt
        if self.quat is None:
            self.quat = self.q_grasp
        if self.i == 0 and self.frame == 1:
            self.base_path = self.base_path_fn()
        if not self.check_invariants():
            return
        name, fn = self.steps[self.i]
        self.m.trace_step = name
        if self.monitor:
            self.monitor.step = name
        if self.diag_on:
            tcp = world_pose(self.rcfg['tcp_prim'])
            if tcp is not None:
                self.samples.append((self.t, tcp[0].copy()))
        if self.arm_trace is not None:
            robot = self.m.robot
            tcp = world_pose(self.rcfg['tcp_prim'])
            self.arm_trace.sample(name, self.t, robot.get_dof_positions(dof_indices=self.m.arm).numpy()[0],
                                  robot.get_dof_position_targets(dof_indices=self.m.arm).numpy()[0], tcp[0])
        if self.primary and name in ('above', 'down'):
            self.m.gripper(False)                          # [진단] 열림 명령 유지
        r = fn()
        if self.finished:
            return
        if args.verbose and self.frame % 60 == 0:
            d = self.finger_diag()
            log(f'  {name} t={self.t_step:.1f}s finger={d.get("actual_deg")}°→{d.get("target_deg")}° item_z={self.item_pos()[2]:.3f}')
        if r == 'done':
            if self.arm_trace is not None:
                self.metrics.setdefault('arm_trace', {})[name] = self.arm_trace.summary(name, 1.5 * (1 / 240))
            if self.m.phys_trace is not None:
                self.metrics.setdefault('phys_trace', {})[name] = self.m.phys_trace.summary(name)
            if name in ('close', 'squeeze', 'lift'):
                self.record_mimic(name)
            if name in ('down', 'close', 'squeeze', 'lift'):
                self.record_penetration(name)
                self.record_contact_points(name)
            if getattr(self.m, '_seg', None) and 'fk_vs_actual_m' in self.m._seg:
                self.metrics.setdefault('segment_start_fk_vs_actual_m', {})[name] = round(self.m._seg['fk_vs_actual_m'], 4)
            self.log_contacts(name)
            self.snapshot(name)
            self.samples = []
            self.log.append((name, round(self.t_step, 2)))
            log(f'단계 완료 {name} ({self.t_step:.1f}s)')
            self.i += 1
            self.t_step = 0.0
            if self.i >= len(self.steps):
                self.end(False, 'diag_only' if args.diag_free_gripper else 'internal_no_verdict')
            return
        if self.fail_if(r, name):
            return
        self.t_step += self.dt
        limit = self.step_timeout if name != 'settle' else args.settle_seconds + 5.0
        if self.t_step > limit:
            if name == 'open' and args.diag_continue_open and not self.primary:
                self.primary = 'timeout_open'
                self.metrics['open_timeout_finger'] = self.finger_diag()
                self.snapshot(name)
                log('[진단] open timeout 이지만 열림 명령을 유지한 채 계속 진행 (최종 판정은 FAIL 고정)')
                self.log.append((name + '(timeout)', round(self.t_step, 2)))
                self.i += 1
                self.t_step = 0.0
                self.samples = []
                return
            self.end(False, f'timeout_{name}')


def main():
    t_start = time.monotonic()
    result = {'verdict': 'FAIL', 'reason': '', 'args': {k: v for k, v in vars(args).items()}}
    code = 2
    try:
        if not os.path.isfile(args.usd):
            raise Abort('scene_open_failed', f'USD 없음: {args.usd} (먼저 tools/make_gripper_gain_usd.py 실행)')
        if not os.path.isfile(args.item_usd):
            raise Abort('scene_open_failed', f'물체 USD 없음: {args.item_usd}')
        from isaacsim.core.api import World
        from isaacsim.core.utils.stage import open_stage

        log(f'장면 여는 중: {args.usd}')
        t0 = time.monotonic()
        if not open_stage(os.path.abspath(args.usd)):
            raise Abort('scene_open_failed', args.usd)
        log(f'장면 열기 완료 ({time.monotonic() - t0:.1f}s)')
        cfg = load_config()
        cfg['grasp_mode'] = 'physics'                 # 마찰 파지 (attach 금지)
        rcfg = dict(cfg['robots'][0])                 # robot1 = 통합 로봇
        st = stage()
        if not st.GetPrimAtPath(rcfg['prim']).IsValid():
            raise Abort('robot_prim_not_found', rcfg['prim'])
        if not st.GetPrimAtPath(rcfg['tcp_prim']).IsValid():
            raise Abort('tcp_prim_not_found', rcfg['tcp_prim'])
        gains, drive_type = check_gain()
        result['gripper_drive'] = {**{k: float(v) for k, v in gains.items()}, 'type': drive_type}
        deactivate_ros_graphs()
        if args.finger_max_force > 0:
            with Usd.EditContext(st, st.GetSessionLayer()):
                st.GetPrimAtPath(GAIN_JOINT).GetAttribute('drive:angular:physics:maxForce').Set(float(args.finger_max_force))
            result['finger_max_force_runtime_only'] = args.finger_max_force
            log(f'손가락 drive maxForce 세션 override → {args.finger_max_force} (저장 안 됨 · --finger-max-force 0 이면 USD 값)')
        if args.arm_gains == 'official':
            result['arm_gain_override_runtime_only'] = override_arm_gains(rcfg['prim'])
        result['mimic_joints'] = grasp_diag.mimic_report(st, rcfg['prim'])
        log('mimic 관절(USD custom 속성 · 5.1 스키마에는 없음): ' + json.dumps(result['mimic_joints'], ensure_ascii=False))
        if args.mimic_freq:
            grasp_diag.override_mimic_frequency(st, rcfg['prim'], args.mimic_freq)
            result['mimic_override_runtime_only'] = {'naturalFrequency_set': args.mimic_freq, 'saved_to_usd': False,
                                                     'effect': '런타임 실측: 2500 → 패드 5~11° 꺾임 · 5000 → 약 2° · 25000 → 0°'}
            log(f'mimic naturalFrequency 세션 레이어 override → {args.mimic_freq} (USD 저장 안 됨 · --mimic-freq 0 이면 USD 값)')
        pads = grasp_diag.PadGap(st, rcfg['prim'])
        monitor = None
        if not args.no_contact_log:
            try:
                monitor = grasp_diag.ContactMonitor(st, rcfg['prim'])
            except Exception as exc:  # noqa: BLE001
                result['contact_monitor_error'] = f'{type(exc).__name__}: {exc}'
                log(f'[진단] contact report 사용 불가: {exc}')

        from arm_link import robot_base_path
        base_path = robot_base_path(rcfg)
        base = world_pose(base_path)
        if base is None:
            raise Abort('robot_prim_not_found', base_path)
        quat = q_mul(yaw_quat(base[1]), np.array(cfg['arm']['grasp_quat'], dtype=float))
        yaw, top = place_scene_objects(rcfg, cfg, base[0], yaw_quat(base[1]), quat)

        import omni.timeline
        timeline = omni.timeline.get_timeline_interface()
        gui_wait = (not args.headless) and (not args.auto_play)
        debug_events = parse_debug_events(args.debug_timeline)
        t_wait = time.monotonic()

        def debug_poll():
            """[검증용] --debug-timeline 이벤트를 시각이 되면 timeline API 로 실행 (툴바 버튼과 같은 효과)."""
            now = time.monotonic() - t_wait
            while debug_events and now >= debug_events[0][1]:
                name, at = debug_events.pop(0)
                log(f'[debug-timeline] {name} @ {now:.1f}s (사용자 버튼 누름 흉내)')
                getattr(timeline, name)()

        if gui_wait:
            # World 객체만 만든다 (reset / play 를 부르지 않음 · 물리 scene 설정만 헤드리스와 같게). timeline 은 정지 그대로여야 한다.
            world = World(physics_dt=1.0 / 240.0, rendering_dt=1.0 / 60.0, stage_units_in_meters=1.0)
            simulation_app.update()
            if not timeline.is_stopped() or timeline.is_playing():
                raise Abort('timeline_started_by_init', 'World 생성이 timeline 을 시작/변경함')
            log(f'GUI 대기: 정지 상태 (playing={timeline.is_playing()} stopped={timeline.is_stopped()}). '
                '장면을 살펴본 뒤 툴바의 Play 를 누르면 파지 시험이 시작됩니다.')
            last_beat = 0.0
            while simulation_app.is_running() and not timeline.is_playing():
                simulation_app.update()
                debug_poll()
                waited = time.monotonic() - t_wait
                if waited - last_beat >= 5.0:
                    last_beat = waited
                    log(f'  대기 중 {waited:.0f}s · playing={timeline.is_playing()} stopped={timeline.is_stopped()} timeline_time={timeline.get_current_time():.3f}')
            if not simulation_app.is_running():
                raise Abort('app_closed_before_play', 'Play 를 누르기 전에 창이 닫혔습니다')
            log('Play 감지 → 물리 초기화 (reset 하지 않음)')
            result['waited_for_play_seconds'] = round(time.monotonic() - t_wait, 1)
            from isaacsim.core.simulation_manager import SimulationManager
            for _ in range(10):
                if SimulationManager.get_physics_sim_view() is not None:
                    break
                simulation_app.update()
            if SimulationManager.get_physics_sim_view() is None:
                SimulationManager.initialize_physics()
        else:
            log('World 생성 · reset')
            world = World(physics_dt=1.0 / 240.0, rendering_dt=1.0 / 60.0, stage_units_in_meters=1.0)
            world.reset()
        log('ArmMotion 초기화')
        ik_mode = 'cache' if args.smooth_ik else args.ik_mode
        result['ik_mode'] = ik_mode
        result['motion'] = {'mode': args.motion, 'cart_speed': args.cart_speed, 'ang_speed': args.ang_speed,
                            'joint_speed': args.joint_speed, 'grip_margin_deg': args.grip_margin_deg,
                            'arm_gains': args.arm_gains, 'mimic_freq': args.mimic_freq or 'usd'}
        motion = StandaloneArmMotion(world, rcfg, cfg, ik_mode, args.motion, args.cart_speed, args.ang_speed, args.joint_speed)
        if not motion._ready():
            raise Abort('arm_init_failed', 'ArmMotion 초기화 실패 (위 [arm_motion] 로그 참고)')
        if args.diag_arm_trace:
            motion.phys_trace = grasp_diag.PhysTrace()
        motion.attach_physics(world)
        test = Test(world, motion, rcfg, cfg, yaw, top)
        test.q_grasp = quat
        test.pads, test.monitor = pads, monitor
        test.mimic_spec = grasp_diag.mimic_spec(st, rcfg['prim'])
        test.item_width = grasp_diag.item_width(args.item_usd, HANDLE_LOCAL[0])
        result['item_width_along_closing_axis_m'] = round(test.item_width, 4)
        test.base_path_fn = lambda: base_path
        if not gui_wait:
            world.play()
        log('시뮬레이션 시작')

        active = 0.0                                   # 실제로 재생 중이던 wall 시간 (대기 · Pause 는 제외)
        last = time.monotonic()
        paused_logged = False
        while simulation_app.is_running() and not test.finished:
            now = time.monotonic()
            playing = timeline.is_playing() if gui_wait else True
            if playing:
                active += now - last
            last = now
            if active > args.timeout:
                test.end(False, 'global_timeout')
                break
            if gui_wait:
                debug_poll()
                if timeline.is_stopped():              # 사용자가 Stop → 중단 (자동 재생 금지)
                    log('Stop 감지 → 시험 중단 (자동으로 다시 재생하지 않음)')
                    test.end(False, 'stopped_by_user')
                    break
                if not timeline.is_playing():          # Pause → 그대로 멈춰 있음 (자동 재생 금지)
                    if not paused_logged:
                        log('Pause 감지 → 정지 유지 (Play 를 다시 눌러야 이어짐)')
                        paused_logged = True
                    simulation_app.update()
                    continue
                paused_logged = False
                simulation_app.update()
                test.tick()
                continue
            world.step(render=True)                    # tick 하나 = app.update 한 번 = 1/60 s (GUI · 실제 run_sim 과 같은 주기)
            if not world.is_playing():
                continue
            test.tick()

        if not test.finished:
            test.end(False, 'app_closed')
        if args.snapshot and test.grasp is not None and simulation_app.is_running():
            try:
                result['snapshots'] = snapshot_views(args.snapshot, test, base_path)
            except Exception as exc:  # noqa: BLE001 - 렌더 실패가 판정을 바꾸지 않게
                result['snapshot_error'] = f'{type(exc).__name__}: {exc}'
        verdict = 'PASS' if test.passed else ('DIAG' if test.reason == 'diag_only' else 'FAIL')
        result.update(verdict=verdict, reason=test.reason,
                      steps=test.log, metrics=test.metrics, sim_seconds=round(test.t, 2))
        if test.diag:
            result['diag_steps'] = test.diag
        result['motion']['ik_precise_fallbacks'] = motion.ik_fallbacks
        code = 0 if test.passed else 1
    except Abort as exc:
        result.update(verdict='ERROR', reason=exc.reason, detail=exc.detail)
        code = 2
    except Exception as exc:  # noqa: BLE001 - 어떤 예외든 원인을 남기고 종료코드 2
        import traceback
        traceback.print_exc()
        result.update(verdict='ERROR', reason='exception', detail=f'{type(exc).__name__}: {exc}')
        code = 2

    result['wall_seconds'] = round(time.monotonic() - t_start, 1)
    m = result.get('metrics', {})
    print('=' * 60, flush=True)
    print(f'[grasp] RESULT: {result["verdict"]}  reason={result["reason"]}  {result.get("detail", "")}', flush=True)
    if m:
        print('[grasp] metrics: ' + json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in m.items()},
                                              ensure_ascii=False), flush=True)
        print(f'[grasp] steps: {result.get("steps")}', flush=True)
    if args.report:
        with open(args.report, 'w', encoding='utf-8') as f:
            json.dump(result, f, ensure_ascii=False, indent=2, default=str)
        print(f'[grasp] report: {args.report}', flush=True)
    sys.stdout.flush()
    if args.keep_open and not args.headless:
        while simulation_app.is_running():
            simulation_app.update()
        simulation_app.close()
        sys.exit(code)
    # SimulationApp.close() 의 fast shutdown 이 종료코드를 0 으로 덮어쓰므로 정리 후 직접 종료한다
    os._exit(code)


if __name__ == '__main__':
    main()
