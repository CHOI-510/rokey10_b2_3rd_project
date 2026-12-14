"""손목 D455 인식 기반 물리 파지 · 놓기 standalone (Isaac Sim 5.1 · ROS / Nav2 / 학습 없음)

정차한 robot1(팔 전방 장착 USD)이
  관찰 자세 → 손목 카메라 1회 촬영(RGB · 렌더 Depth · Isaac 정답 인스턴스 마스크 = YOLO 대역)
  → intrinsics + camera optical→base TF 로 물체 3D 점군(로봇 base 좌표)
  → PCA 주축 · 축을 따라 여러 파지 후보(폭 · 깊이 · 접근 여유) → 손가락 swept 충돌 필터 · IK 필터 → TCP 파지 위치 · 방향
  → 기존 StandaloneArmMotion(grasp_standalone.py) 으로 접근 → 닫기 → 들기 → 유지 → 트레이 위 → 내리기 → 열기 → 후퇴 → 안정 확인
--mode baseline 은 인식 없이 기존 고정 파지점(로봇 기준 앞 0.63 · 왼쪽 0.44 · 기본 grasp_quat 방향)으로 같은 동작.

규칙: attach / teleport 없음 (물체 포즈는 물리 시작 전 배치 때만 쓴다). 물체 USD 실제 포즈는 판정 · 오차 비교에만 쓴다.
grasp_standalone.py 는 수정하지 않고 모듈로 import 해서 팔 제어 · 게인 · 접촉 감시를 그대로 쓴다.

  ISAAC=~/Documents/Codex/2026-12-12/new-chat-2/isaacsim
  env -u PYTHONPATH -u AMENT_PREFIX_PATH $ISAAC/python.sh perception_grasp.py --headless \
      --item spanner --mode perception --offset 0.05 -0.04 --dyaw 30 --out <run_dir>
"""
import argparse
import csv
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
RS = os.path.abspath(os.path.join(HERE, '..'))
REPO = os.path.abspath(os.path.join(RS, '..', '..'))
sys.path.insert(0, RS)

# 경로는 환경변수로 바꿀 수 있다 (팀원 PC): COBOT3_SEG13_ASSET · COBOT3_FRONT_ARM_USD
SEG13 = os.path.expanduser(os.environ.get('COBOT3_SEG13_ASSET', '~/3rd_project_ws/data/seg13/src/asset'))
FRONT_ARM = os.path.expanduser(os.environ.get('COBOT3_FRONT_ARM_USD',
                               '~/3rd_project_ws/src/repair_project/isaacpjt/repair_shop/assets/'
                               'environment_setting_robot1_nav_05_front_arm.usd'))
CAM_PRIM = '/World/robot1/d455_mount_link/WristD455/RSD455/Camera_OmniVision_OV9782_Color'
ITEM_PATH = '/World/items/grasp_test'
FIX_PREFIX = '/World/items/fixture'
TRAY_PATH = '/World/items/place_tray'
NOMINAL = (0.63, 0.44)                       # sim_config pick_offset · grasp_standalone --item-offset 기본
SPANNER_REF = (-0.02, 0.003, 0.009)          # 검증된 고정 파지점 (스패너 로컬 · frontarm PASS)
SPANNER_POSTS = {'a': ((-0.130, 0.035), (0.040, 0.060)), 'b': ((0.140, 0.002), (0.040, 0.034))}

# 품목: 파일 · 목표 최대 길이(gen_seg13 과 같은 스케일 · None = 원본) · Y-up 여부 · 질량 kg(없으면 가정값) · 받침
ITEMS = {
    'spanner': {'usd': os.path.join(REPO, 'repair_equipment', 'asset', 'spanner_Wrench.usda'), 'target': None,
                'yup': False, 'mass': None, 'support': 'spanner_posts'},
    'socket_wrench': {'usd': os.path.join(SEG13, 'socket_wrench.usda'), 'target': 0.16, 'yup': True, 'mass': 0.25,
                      'support': 'ends'},
    'drill': {'usd': os.path.join(SEG13, 'drill.usda'), 'target': 0.24, 'yup': True, 'mass': 1.3, 'support': 'table'},
    'bulb': {'usd': os.path.join(SEG13, 'Ampoule_usd', 'Ampoule.usd'), 'target': 0.10, 'yup': False, 'mass': 0.05,
             'support': 'table'},
}


def parse_own(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--usd', default=FRONT_ARM)
    ap.add_argument('--item', choices=sorted(ITEMS), default='spanner')
    ap.add_argument('--rest', choices=['flat', 'side', 'flip', 'flank'], default='flat',
                    help='물체 놓인 자세: flat(기본) · side(X +90°) · flip(X 180°) · flank(Y +90°, 드릴의 옆면)')
    ap.add_argument('--support', choices=['default', 'ends', 'table', 'flat'], default='default', help='받침 바꾸기 (default = 품목 기본)')
    ap.add_argument('--mode', choices=['perception', 'baseline'], default='perception')
    ap.add_argument('--offset', type=float, nargs=2, default=[0.0, 0.0], metavar=('FWD', 'LEFT'),
                    help='물체 기준점을 고정 파지점(앞 0.63 · 왼쪽 0.44)에서 옮길 양 m (로봇 기준)')
    ap.add_argument('--dyaw', type=float, default=0.0, help='물체 yaw 를 기본 방향에서 돌릴 각도 deg')
    ap.add_argument('--support-height', type=float, default=0.10)
    ap.add_argument('--tray', type=float, nargs=2, default=[0.63, -0.42], metavar=('FWD', 'LEFT'))
    ap.add_argument('--tray-top', type=float, default=0.10)
    # [베이스 트레이] 차체 상판 빈 자리에 런타임 트레이(바닥판+벽 4개 · 별도 강체)를 chassis_link 에 고정 조인트로 물리 장착
    ap.add_argument('--tray-mount', choices=['floor', 'base'], default='floor',
                    help='floor = 기존 바닥 고정 트레이 · base = 차체 상판 위 트레이 (FixedJoint chassis_link→트레이 · excludeFromArticulation)')
    ap.add_argument('--base-tray', type=float, nargs=2, default=[-0.20, 0.0], metavar=('FWD', 'LEFT'), help='[base] 트레이 중심 (차체 좌표 m)')
    ap.add_argument('--base-tray-yaw', type=float, default=0.0, help='[base] 트레이 yaw (차체 기준 deg)')
    ap.add_argument('--base-tray-size', type=float, nargs=2, default=[0.40, 0.52], metavar=('X', 'Y'),
                    help='[base] 바깥 치수 m (세 품목 공통 · bb1eb262 0.30x0.42 에서 payload-rim 7 mm → 확대)')
    ap.add_argument('--base-tray-rim', type=float, default=0.035, help='[base] 벽 높이 (바닥 윗면 위 m)')
    ap.add_argument('--base-tray-wall', type=float, default=0.008)
    ap.add_argument('--base-tray-plate', type=float, default=0.008)
    ap.add_argument('--base-tray-gap', type=float, default=0.002, help='[base] 차체 상판(top_link) 위 띄움 m (초기 겹침 방지)')
    ap.add_argument('--base-tray-mass', type=float, default=1.0)
    ap.add_argument('--carry-height', type=float, default=0.30, help='[base] 회전 운반 중 TCP 높이 (트레이 바닥 윗면 위 m)')
    ap.add_argument('--swing-speed', type=float, default=0.5, help='[base] 관절 공간 회전 운반 속도 rad/s (min-jerk)')
    ap.add_argument('--empty-speed', type=float, default=0.0, help='[base] 빈손 관절 이동(관찰 · 복귀) 속도 rad/s · 0 이면 --swing-speed (시험 시간 단축)')
    ap.add_argument('--place-margin', type=float, default=0.025, help='[base] 트레이 안 놓는 위치 이동 시 footprint-내벽 최소 여유 m (음수 = 이동 끔)')
    ap.add_argument('--plan-budget', type=float, default=900.0, help='[base] 운반 계획 후보 탐색 wall 시간 상한 s')
    ap.add_argument('--carry-clear', type=float, default=0.01, help='[base] 잡은 물체(인식 점군 프리즘) 대 환경/팔 최소 여유 m')
    ap.add_argument('--convex-clear', type=float, default=0.005, help='[base] convex_clearance 공구-팔 볼록 충돌체 최소 여유 m')
    ap.add_argument('--transfer-plan-only', action='store_true', help='[base] 운반 계획까지만 하고 종료 (진단)')
    ap.add_argument('--collision-audit', action='store_true', help='physics_collision.configure_physics + CollisionAudit (자기충돌 켬 · 위반 시 PASS 금지)')
    ap.add_argument('--obs-height', type=float, default=0.45, help='관찰 자세 TCP 높이 (받침 윗면 위 m)')
    ap.add_argument('--obs-xy', type=float, nargs=2, default=None, metavar=('FWD', 'LEFT'),
                    help='관찰 자세 TCP 위치 (로봇 기준 · 기본 고정 파지점)')
    ap.add_argument('--res', type=int, default=640, help='카메라 가로 해상도 (세로는 aperture 비율)')
    ap.add_argument('--insert-max', type=float, default=0.030, help='윗면에서 패드 중심까지 최대 삽입 깊이 m')
    ap.add_argument('--width-margin', type=float, default=0.012, help='후보 폭 + 2×이 값 ≤ 열린 패드 간격')
    ap.add_argument('--min-rise', type=float, default=0.05)
    ap.add_argument('--hold-seconds', type=float, default=2.0)
    ap.add_argument('--verify-seconds', type=float, default=2.0)
    ap.add_argument('--lift', type=float, default=0.15)
    ap.add_argument('--approach', type=float, default=0.12)
    ap.add_argument('--obs-yaw', type=float, default=0.0, help='관찰 자세 그리퍼 방향을 세계 z 축으로 돌릴 각도 deg (180 = 손목 카메라를 팔 반대편으로)')
    ap.add_argument('--obs-tilt', type=float, default=0.0, help='관찰을 수직 대신 어깨 쪽에서 비스듬히 (deg, 0 = 기존 수직)')
    ap.add_argument('--obs-dist', type=float, default=0.40, help='[obs-tilt] 관찰점까지 TCP 거리 m')
    ap.add_argument('--obs-joint', action='store_true', help='관찰 자세로 IK 해 + 관절 공간 직선 이동 (joint_chain 사전 간섭 검사)')
    ap.add_argument('--obs-rise', action='store_true', help='관찰 전에 홈 위치에서 관찰 높이까지 먼저 수직 상승 (책상 높이 상판 모서리 회피)')
    ap.add_argument('--arm-raise', type=float, default=0.0, help='[세션 · 하드웨어 커스텀] UR 받침대를 이 높이(m)만큼 올림 (팀 USD 미변경)')
    ap.add_argument('--start-home', action='store_true', help='시작 팔 관절을 홈으로 1회 설정 (책상 높이 작업대가 USD 기본 0 자세→홈 스윙과 겹칠 때)')
    ap.add_argument('--side-retreat-back', type=float, default=0.06, help='[base · 옆 잡기] 짧은/비스듬 퇴각 후보의 수평 빼기 거리 m')
    ap.add_argument('--release-drop', type=float, default=0.015, help='놓을 때 물체 바닥이 트레이 위 몇 m 에서 열지')
    ap.add_argument('--pad-overlap', type=float, default=0.012, help='물체 접촉 높이를 패드 최저점 위 몇 m 에 둘지')
    ap.add_argument('--pad-clear', type=float, default=0.006, help='놓을 때 패드 최저점과 트레이 윗면 최소 간격 m')
    ap.add_argument('--step-timeout', type=float, default=20.0)
    ap.add_argument('--timeout', type=float, default=300.0)
    ap.add_argument('--friction', type=float, default=0.0, help='>0 이면 물체 physics material 마찰을 세션에서만 지정 (기본 USD/PhysX 기본)')
    ap.add_argument('--com', choices=['heightmap', 'volume', 'area'], default='heightmap',
                    help='후보 점수 기준(질량중심 근사): heightmap = 2 mm 격자 높이맵 부피 중심(기본) · volume = 점별 두께 가중 · area = 윗면 점 단순 중심')
    ap.add_argument('--transport-speed', type=float, default=0.0, help='>0 이면 transport/lower 단계 TCP 최고 속도 m/s (기본 0 = 0.25 그대로)')
    ap.add_argument('--local-axis-ratio', type=float, default=2.0, help='국소 PCA 고유값 비가 이 값보다 크면 국소 축 사용')
    ap.add_argument('--refine-view', action='store_true',
                    help='[실험 · 기본 꺼짐] 1차 촬영 중심 위로 카메라를 옮겨 재촬영. 스패너에서 시야 잘림으로 COM 편향이 커져 기본값에서 뺌')
    ap.add_argument('--refine-height', type=float, default=0.42, help='2차 촬영 카메라 높이 (물체 윗면 위 m)')
    ap.add_argument('--pad-model', choices=['usd', 'rubber'], default='usd',
                    help='rubber = 패드 충돌체에 고무 패드 근사(마찰 μs 1.0/μd 0.9 · 비틀림 패치 반경 10 mm/최소 5 mm)를 세션 레이어에서만 적용')
    ap.add_argument('--pad-mu', type=float, default=1.0)
    ap.add_argument('--pad-cap', choices=['none', 'flat', 'taper'], default='none',
                    help='손가락 패드 안쪽 고무 패드 부착 (flat = 균일 두께 · taper = 위 cap-layer → 손끝 cap-layer+cap-taper 기울기 보정)')
    ap.add_argument('--cap-layer', type=float, default=0.002, help='고무 패드 기본층 두께 m')
    ap.add_argument('--cap-taper', type=float, default=0.003, help='[taper] 손끝 쪽 추가 두께 m (패드 길이 70 mm 기준 0.003 ≈ 2.5°)')
    ap.add_argument('--pad-compliant-k', type=float, default=0.0, help='패드 고무 표면 접촉 강성 N/m (0 = 기존 강체 접촉)')
    ap.add_argument('--pad-compliant-d', type=float, default=100.0, help='패드 고무 표면 접촉 댐핑 N·s/m')
    ap.add_argument('--pad-torsion', type=float, default=0.010)
    ap.add_argument('--grip', choices=['fixed', 'adaptive', 'force'], default='fixed',
                    help='adaptive = 2 cm 시험 들기 후 패드 접촉점 미끄러짐(촉각 흉내)을 보며 쥐는 여유각을 단계적으로 올림 + 운반 중 반사적 증가')
    ap.add_argument('--grip-step-deg', type=float, default=0.5)
    ap.add_argument('--grip-max-deg', type=float, default=6.0)
    ap.add_argument('--slip-thr-mm', type=float, default=1.5, help='0.5 s 창에서 패드 기준 접촉점 이동이 이보다 크면 미끄러짐')
    ap.add_argument('--grip-force-init', type=float, default=8.0, help='[force] 첫 목표 패드 법선력 N')
    ap.add_argument('--grip-force-max', type=float, default=125.0, help='[force] 최대 목표 패드 법선력 N (실제 2F-140 최대 파지력)')
    ap.add_argument('--grip-mu', type=float, default=0.7, help='[force] 무게→필요 힘 계산에 쓰는 보수적 마찰계수')
    ap.add_argument('--grip-safety', type=float, default=3.0, help='[force] 무게 기반 필요 힘 안전계수 (가속 · 회전 여유 포함)')
    ap.add_argument('--finger-stiffness', type=float, default=1000.0, help='[force] 손가락 주 관절 drive 강성 세션 override (N·m/rad)')
    ap.add_argument('--finger-force-limit', type=float, default=100.0, help='[force] 손가락 drive maxForce 세션 override N·m')
    ap.add_argument('--item-approx', choices=['decomp', 'sdf'], default='decomp', help='공구 충돌 근사 (decomp = convexDecomposition 32 · sdf = 메시 거리장 256)')
    ap.add_argument('--mass', type=float, default=0.0, help='[진단] >0 이면 가정 질량 대신 이 값 kg')
    ap.add_argument('--capture-only', action='store_true', help='관찰 · 촬영 · 계획까지만 (파지 안 함)')
    ap.add_argument('--out', required=True, help='결과 폴더 (report.json · measurements.csv · 영상)')
    ap.add_argument('--profiles', default=os.path.join(HERE, 'grasp_profiles.yaml'), help='품목별 잡는 법 설정표')
    ap.add_argument('--keep-instanced-visuals', action='store_true', help='팔 링크 visuals 인스턴스 해제를 하지 않음 (GUI 에서 팔이 원점에 그려지는 문제 재현용)')
    ap.add_argument('--flat-rect', type=float, nargs='+', default=[0.48, 1.00, 0.05, 0.80, 0.30, 0.48, 0.42, 0.80],
                    help='flat 받침: 로봇 차체 기준 고정 연속 상판 사각형들 FWD0 FWD1 LEFT0 LEFT1 [...] (같은 높이로 맞닿게 · 차체 모서리 회피 L자)')
    ap.add_argument('--mesh-selfcheck', action='store_true', help='실행 중 실제 링크 메쉬 정점으로 공구(그리퍼·카메라)-팔 거리 측정 (구 모델 가양/가음성 대조)')
    ap.add_argument('--side-via', type=float, default=0.0,
                    help='>0: 옆 잡기 전 분할 경로 — 접근 위치 위 (현재/접근 높이 중 큰 값 + 이 값 m)로 올라가 위 촬영 자세 그대로 → 제자리 손목 회전 → 접근')
    ap.add_argument('--strict-mesh', action='store_true', help='--side-strict 에서 공구-팔 여유를 실제 메쉬 정점 거리(FK)로 판정 (--mesh-selfcheck 필요) · 팔-팔/차체는 구 ≥ 0')
    ap.add_argument('--side-strict', action='store_true',
                    help='옆 잡기 후보/관찰/놓기 경로를 실제 IK 연속 해(시드 연결) + 자기충돌 구(손목 카메라 포함) 여유 + 손목2 여유로 사전 필터')
    ap.add_argument('--strict-clear', type=float, default=0.03, help='--side-strict 최소 자기충돌/차체 여유 m (구 근사 기준)')
    ap.add_argument('--strict-dq-deg', type=float, default=15.0, help='--side-strict 경로 샘플(약 1.5 cm) 사이 관절 최대 변화 deg (초과 = 해 점프/꼬임)')
    ap.add_argument('--plane-aware', action='store_true',
                    help='개선: 닫히는 동안 손끝 최저점(실측 sweep)이 받침면 위 --plane-clear 를 지키도록 파지 높이를 올리고, 옆면 겹침이 --min-overlap 미만이면 거부')
    ap.add_argument('--plane-clear', type=float, default=0.004, help='손끝-받침면 최소 여유 m')
    ap.add_argument('--min-overlap', type=float, default=0.006, help='패드-물체 옆면 최소 수직 겹침 m (물체 옆면이 수직 기둥이라는 근사)')
    ap.add_argument('--no-finger-sweep', action='store_true', help='공중에서 손가락 닫힘 sweep 측정 생략')
    ap.add_argument('--grip-fixed-n', type=float, default=0.0,
                    help='>0: 패드 법선력 목표를 이 값(N, 시뮬 접촉 보고 기준)으로 고정 · 무게/미끄럼으로 올리지 않음 (무게 · 미끄럼은 기록만)')
    ap.add_argument('--record', type=int, default=0, metavar='N',
                    help='>0: 고정 카메라 2대(로봇 사선 · 정면 낮게)로 N tick 마다 프레임 저장 + 단계 완료 스냅샷 + GIF (GUI 녹화 대용 · 느려짐)')
    ap.add_argument('--rank', choices=['com', 'overlap'], default='com',
                    help='후보 순위: com = 무게중심 근사 거리 우선(기존) · overlap = 옆면 겹침(넓은 접촉) 우선, 같은 겹침(2mm 단위)이면 COM 거리')
    ap.add_argument('--place-at', choices=['tray', 'pick', 'support'], default='tray',
                    help='놓는 곳: tray = 트레이 · pick = 집은 자리 그대로 · support = 작업대(책상) 상판 (--pick-from tray 역방향 전용)')
    ap.add_argument('--pick-from', choices=['support', 'tray'], default='support',
                    help='집는 곳: support = 작업대(책상) 상판(기존) · tray = 차체 위 베이스 트레이에서 인식·파지해 작업대(책상)에 안착')
    ap.add_argument('--round-trip', action='store_true',
                    help='왕복 실행: 1구간(작업대→베이스 트레이 안착 검증) 직후 연속 물리로 2구간(베이스 트레이 재인식·파지→작업대 안착 검증)까지 수행')
    ap.add_argument('--tray-item-offset', type=float, nargs=2, default=[0.0, 0.0], metavar=('X', 'Y'),
                    help='[--pick-from tray] 트레이 중심 기준 초기 물체 오프셋 m (트레이 로컬 축)')
    ap.add_argument('--tray-dyaw', type=float, default=0.0,
                    help='[--pick-from tray] 트레이 긴 축 정렬 대비 초기 물체 yaw 회전 deg')
    ap.add_argument('--tray-obs-xy', type=float, nargs=2, default=None, metavar=('FWD', 'LEFT'),
                    help='[--pick-from tray] 트레이 관찰 TCP 위치 (차체 기준 m · 기본 --base-tray 중심)')
    ap.add_argument('--tray-obs-height', type=float, default=0.48,
                    help='[--pick-from tray] 트레이 바닥 윗면 위 관찰 TCP 높이 m')
    ap.add_argument('--tray-obs-tilt', type=float, default=0.0,
                    help='[--pick-from tray] 트레이 관찰 기울기 deg (기본 0 = 수직 내려다보기)')
    ap.add_argument('--table-place-xy', type=float, nargs=2, default=None, metavar=('FWD', 'LEFT'),
                    help='[--place-at support] 작업대 위 놓을 목표 중심 (차체 기준 m · 기본 NOMINAL + --offset)')
    ap.add_argument('--strict-env', action='store_true',
                    help='--side-strict 에 팔/공구 메쉬 정점-정적 상자(받침 · 트레이 · 바닥) 여유 ≥ --edge-env-clear 검사 추가 (5a68a99b: forearm-받침 실제 충돌을 기존 필터가 못 봄)')
    ap.add_argument('--edge-regrasp', action='store_true',
                    help='평면 edge 재파지: 위 촬영 → 닫은 손가락으로 긴 축 끝을 상판 가장자리 밖으로 밀기(구간마다 재촬영) → 걸친 끝을 위아래로 쥐기(아래 손가락은 상판 밖) · Eppner/Hang/Babin 계열 아이디어, 학습 없음')
    ap.add_argument('--edge-overhang', type=float, default=0.07, help='[edge] 목표 돌출 길이 m (앞 끝이 가장자리 밖으로)')
    ap.add_argument('--edge-tip-clear', type=float, default=0.012, help='[edge] 손가락 끝-상판 옆면 최소 간격 m (닫힘 호 포함)')
    ap.add_argument('--edge-com-margin', type=float, default=0.05, help='[edge] 밀기 후 점군 중심(질량중심 근사)이 가장자리 안쪽에 남을 최소 거리 m')
    ap.add_argument('--edge-min-overlap', type=float, default=0.015, help='[edge] 패드-물체 겹침 최소 m (접근축 방향)')
    ap.add_argument('--edge-push-height', type=float, default=0.004, help='[edge] 밀 때 닫힌 손가락 최저점-상판 간격 m')
    ap.add_argument('--edge-max-push', type=int, default=5, help='[edge] 밀기 구간 최대 수 (구간마다 재촬영)')
    ap.add_argument('--edge-seg-max', type=float, default=0.05, help='[edge] 밀기 한 구간 최대 m (끝 밀기는 회전에 불안정 → 짧게 밀고 재촬영으로 다시 조준)')
    ap.add_argument('--edge-first-frac', type=float, default=0.6, help='[edge] 첫 밀기 = 필요 거리 × 이 값 (재촬영으로 보정)')
    ap.add_argument('--edge-env-clear', type=float, default=0.005, help='[edge] 공구/팔 메쉬 정점-상판·트레이·바닥 상자 최소 여유 m (계획 필터)')
    ap.add_argument('--edge-release-deg', type=float, default=8.0, help='[edge+tray] 놓을 때 손가락을 이 각도만 연다 (아래 손가락이 트레이 바닥에 닿지 않게)')
    ap.add_argument('--overview', action='store_true', help='[진단] 촬영 시점에 로봇 전체 · 정비소 중앙을 비추는 카메라 사진 저장')
    ap.add_argument('--autoplay', action='store_true', help='GUI 에서 Play 를 기다리지 않고 바로 시작')
    ap.add_argument('--mimic-damping', type=float, default=None, help='손끝 mimic 감쇠비 세션 override (USD 0.005) · 주파수는 --mimic-freq (grasp_standalone 인자)')
    ap.add_argument('--gui-cam-view', action=argparse.BooleanOptionalAction, default=True, help='GUI 에서 손목 D455 RGB 뷰포트 창 추가')
    ap.add_argument('--hold-open', type=float, default=0.0, help='GUI 에서 끝난 뒤 창을 이 시간(초) 더 띄워 둠')
    ap.add_argument('--spanner-080', action='store_true',
                    help='스패너 전용 0.80 m 작업대와 +0.25 m 받침대 설정')
    first, _ = ap.parse_known_args(argv)
    if first.spanner_080 and first.item != 'spanner':
        ap.error('--spanner-080 옵션은 스패너에만 사용할 수 있습니다')
    import yaml
    prof_all = yaml.safe_load(open(first.profiles, encoding='utf-8'))
    prof = dict(prof_all.get('defaults', {}))
    item_prof = prof_all.get(first.item, {}) or {}
    args_def = dict(prof.get('args', {}))
    args_def.update(item_prof.get('args', {}) or {})
    if first.spanner_080:
        args_def.update(tray_mount='base', support='flat', support_height=0.80,
                        plane_aware=True, grip_fixed_n=30.0, timeout=800.0,
                        arm_raise=0.25, pad_cap='taper', cap_layer=0.002, cap_taper=0.003,
                        mimic_damping=0.7, obs_tilt=30.0, obs_dist=0.42, obs_joint=True,
                        empty_speed=1.5, start_home=True)
    prof.update(item_prof)
    prof['args'] = args_def
    ap.set_defaults(**args_def)                       # 설정표 값 = 기본값 · 명령줄에 준 값이 우선
    own_, rest_ = ap.parse_known_args(argv)
    own_.spanner_080 = first.spanner_080
    if own_.spanner_080 and own_.pad_model != 'rubber':
        ap.error('--spanner-080 옵션에는 고무 패드가 필요합니다')
    own_.profile = prof
    return own_, rest_


def configure(argv=None, runtime_app=None):
    global own, app, omni, Gf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema
    own, rest_argv = parse_own(argv)
    if own.round_trip:
        own.tray_mount, own.pick_from, own.place_at = 'base', 'support', 'tray'
    elif own.pick_from == 'tray':
        own.tray_mount = 'base'
        if own.place_at == 'tray':
            own.place_at = 'support'
    if own.tray_mount == 'base':
        own.mesh_selfcheck = own.strict_mesh = own.strict_env = own.collision_audit = True
    if own.profile.get('mass_kg') and own.item in ITEMS and ITEMS[own.item]['mass'] is not None:
        ITEMS[own.item]['mass'] = float(own.profile['mass_kg'])
    os.makedirs(own.out, exist_ok=True)
    gs_argv = ['--usd', own.usd, '--grasp-along=-0.02']
    if own.headless:
        gs_argv.append('--headless')
    if own.spanner_080:
        gs_argv.extend(('--mimic-freq', '2500'))
    options, kit_args = gs.parse_args(gs_argv + rest_argv)
    app = runtime_app if runtime_app is not None else gs.start_app(options, kit_args)
    gs.configure(options)
    import omni.usd
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema


import grasp_standalone as gs  # noqa: E402
if __name__ == '__main__':
    configure()

import numpy as np  # noqa: E402

import grasp_diag  # noqa: E402
from arm_link import q_inv, q_mul, q_rot, world_pose, yaw_quat, robot_base_path  # noqa: E402

log = gs.log


def stage():
    return omni.usd.get_context().get_stage()


def qz(a):
    return np.array([math.cos(a / 2), 0, 0, math.sin(a / 2)])


def rotm(q):
    return grasp_diag.quat_matrix(q)


def yaw_of(q):
    return 2 * math.atan2(q[3], q[0])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ───────────────────────── 장면 배치 (물리 시작 전에만) ─────────────────────────
ENV_BOXES = []      # [계획 필터용] 장면에 놓은 정적 상자 (경로, 월드 중심, 크기, yaw rad) · 장면 정의값


def static_box(path, center, size, yaw, color=(0.55, 0.42, 0.28)):
    ENV_BOXES.append((path, tuple(float(v) for v in center), tuple(float(v) for v in size), float(yaw)))
    cube = UsdGeom.Cube.Define(stage(), path)
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    xf.AddRotateZOp().Set(math.degrees(yaw))
    xf.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())          # RigidBody 없음 = 고정
    return cube


def base_to_world(base, fwd, left, z=None):
    yaw = yaw_of(yaw_quat(base[1]))
    xy = base[0][:2] + gs.yaw_rot_xy(yaw, (fwd, left))
    return np.array([xy[0], xy[1], base[0][2] if z is None else z])


TRAY_JOINT = '/World/items/place_tray_mount'
PLAN_ONLY_BOXES = []   # [계획 전용 · USD prim 없음] 차체 상판 상자 · UR 받침 (잡은 물체 검사용)


def build_base_tray(base, rcfg):
    """[물리 장착] 차체 상판(top_link) 위 빈 자리에 트레이를 별도 강체로 만들고 FixedJoint 로 chassis_link 에 붙인다.
    - 강체: /World/items/place_tray (Xform · RigidBody · 질량 own.base_tray_mass) · 자식 Cube 충돌체 plate / rim_f,b,l,r
    - 조인트: /World/items/place_tray_mount (body0 = chassis_link · body1 = 트레이 · excludeFromArticulation = 팔 링크와 실제 접촉 생성/보고)
    - chassis_link-트레이는 조인트로 충돌 필터 · top_link 와는 gap 만큼 띄워 초기 겹침 없음.
    팀 USD 원본은 바꾸지 않는다 (세션 레이어 아님: 열린 메모리 stage 에만 정의 · 저장 안 함)."""
    st = stage()
    bpath = robot_base_path(rcfg)
    Rb = rotm(base[1])
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])

    def bbox_base(path):
        pr = st.GetPrimAtPath(path)
        rng = bc.ComputeWorldBound(pr).ComputeAlignedRange()
        lo, hi = np.array(rng.GetMin()), np.array(rng.GetMax())
        P = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        Pb = (P - base[0]) @ Rb
        return Pb.min(0), Pb.max(0)
    top_lo, top_hi = bbox_base(f"{rcfg['prim']}/top_link")
    ch_lo, ch_hi = bbox_base(bpath)
    ped_lo, ped_hi = bbox_base(f"{rcfg['prim']}/ur_base_link_inertia")
    ped_riser = f"{rcfg['prim']}/mid_mount/arm_pedestal"
    if st.GetPrimAtPath(ped_riser).IsValid():
        r_lo, r_hi = bbox_base(ped_riser)
        ped_lo, ped_hi = np.minimum(ped_lo, r_lo), np.maximum(ped_hi, r_hi)
    W, L = own.base_tray_size
    wall, plate, rim, gap = own.base_tray_wall, own.base_tray_plate, own.base_tray_rim, own.base_tray_gap
    z0_b = float(top_hi[2]) + gap                                   # 트레이 바닥판 아랫면 (차체 좌표)
    byaw = yaw_of(yaw_quat(base[1]))
    tyaw = byaw + math.radians(own.base_tray_yaw)
    org = base_to_world(base, own.base_tray[0], own.base_tray[1], float(base[0][2] + (Rb @ np.array([0, 0, z0_b]))[2]))
    # 차체 좌표 겹침 검사 (계획 전 · 트레이 바깥 사각형 vs UR 받침 · 상판 범위)
    cyw, syw = math.cos(math.radians(own.base_tray_yaw)), math.sin(math.radians(own.base_tray_yaw))
    corners = np.array([[own.base_tray[0] + cyw * x - syw * y, own.base_tray[1] + syw * x + cyw * y]
                        for x in (-W / 2, W / 2) for y in (-L / 2, L / 2)])
    ped_gap = float(max(ped_lo[0] - corners[:, 0].max(), corners[:, 0].min() - ped_hi[0],
                        ped_lo[1] - corners[:, 1].max(), corners[:, 1].min() - ped_hi[1]))
    on_top = bool((corners[:, 0] >= top_lo[0]).all() and (corners[:, 0] <= top_hi[0]).all()
                  and (corners[:, 1] >= top_lo[1]).all() and (corners[:, 1] <= top_hi[1]).all())
    tray = UsdGeom.Xform.Define(st, TRAY_PATH)
    xf = UsdGeom.Xformable(tray.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, org)))
    xf.AddRotateZOp().Set(math.degrees(tyaw))
    UsdPhysics.RigidBodyAPI.Apply(tray.GetPrim())
    UsdPhysics.MassAPI.Apply(tray.GetPrim()).CreateMassAttr(float(own.base_tray_mass))
    PhysxSchema.PhysxContactReportAPI.Apply(tray.GetPrim()).CreateThresholdAttr(0.0)
    parts = {'plate': ((0, 0, plate / 2), (W, L, plate)),
             'rim_f': ((W / 2 - wall / 2, 0, plate + rim / 2), (wall, L, rim)),
             'rim_b': ((-W / 2 + wall / 2, 0, plate + rim / 2), (wall, L, rim)),
             'rim_l': ((0, L / 2 - wall / 2, plate + rim / 2), (W - 2 * wall, wall, rim)),
             'rim_r': ((0, -L / 2 + wall / 2, plate + rim / 2), (W - 2 * wall, wall, rim))}
    for nm, (c, sz) in parts.items():
        cube = UsdGeom.Cube.Define(st, f'{TRAY_PATH}/{nm}')
        cube.CreateSizeAttr(1.0)
        cube.CreateDisplayColorAttr([Gf.Vec3f(0.25, 0.35, 0.5)])
        cx = UsdGeom.Xformable(cube.GetPrim())
        cx.AddTranslateOp().Set(Gf.Vec3d(*map(float, c)))
        cx.AddScaleOp().Set(Gf.Vec3f(*map(float, sz)))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        cw = org[:2] + gs.yaw_rot_xy(tyaw, c[:2])
        ENV_BOXES.append((f'{TRAY_PATH}/{nm}', (float(cw[0]), float(cw[1]), float(org[2] + c[2])), tuple(map(float, sz)), float(tyaw)))
    # 고정 조인트: chassis_link 프레임에서 본 트레이 원점
    cache = UsdGeom.XformCache()
    Tc = cache.GetLocalToWorldTransform(st.GetPrimAtPath(bpath))
    Tt = cache.GetLocalToWorldTransform(tray.GetPrim())
    rel = Tt * Tc.GetInverse()
    j = UsdPhysics.FixedJoint.Define(st, TRAY_JOINT)
    j.CreateBody0Rel().SetTargets([bpath])
    j.CreateBody1Rel().SetTargets([TRAY_PATH])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, rel.ExtractTranslation())))
    rq = rel.ExtractRotationQuat()
    j.CreateLocalRot0Attr(Gf.Quatf(float(rq.GetReal()), *map(float, rq.GetImaginary())))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    j.CreateExcludeFromArticulationAttr(True)
    # 계획 전용 상자: 차체 몸통(상판까지) · UR 받침 (잡은 물체만 검사 · 팔 링크는 SelfCheck 구 차체 상자로 검사)
    for nm, lo, hi in (('robot_body', ch_lo, np.maximum(ch_hi, top_hi)), ('ur_pedestal', ped_lo, ped_hi)):
        cb = 0.5 * (lo + hi)
        cw = base[0] + Rb @ cb
        PLAN_ONLY_BOXES.append((nm, cw, 0.5 * (hi - lo), byaw))
    floor_top = float(org[2] + plate)
    own.tray_top = floor_top                       # 이후 모든 놓기 계산의 '트레이 바닥 윗면' (월드 z)
    tinfo = {'rigid_body': TRAY_PATH, 'fixed_joint': TRAY_JOINT, 'joint_body0': bpath, 'exclude_from_articulation': True,
             'colliders': [f'{TRAY_PATH}/{k}' for k in parts], 'center_base_m': list(own.base_tray), 'yaw_base_deg': own.base_tray_yaw,
             'outer_size_m': [W, L], 'inner_size_m': [W - 2 * wall, L - 2 * wall], 'rim_height_m': rim, 'plate_m': plate, 'wall_m': wall,
             'mass_kg': own.base_tray_mass, 'top_link_top_base_z_m': round(float(top_hi[2]), 4), 'gap_m': gap,
             'floor_top_world_z_m': round(floor_top, 4), 'floor_top_base_z_m': round(z0_b + plate, 4),
             'gap_to_ur_pedestal_xy_m': round(ped_gap, 4), 'inside_top_footprint': on_top,
             'top_link_xy_base_m': [np.round(top_lo[:2], 4).tolist(), np.round(top_hi[:2], 4).tolist()],
             'ur_pedestal_base_m': [np.round(ped_lo, 4).tolist(), np.round(ped_hi, 4).tolist()]}
    log(f'베이스 트레이: 중심(차체) {own.base_tray} yaw {own.base_tray_yaw}° 바닥 윗면 z={floor_top:.4f} (차체 {z0_b + plate:.4f}) '
        f'UR받침 간격 {ped_gap:.3f} m 상판 안 {on_top}')
    if ped_gap < 0.02 or not on_top:
        log('경고: 트레이가 UR 받침과 2 cm 이내이거나 상판 밖')
    return org[:2], tyaw, (W, L), floor_top, tinfo


def define_item(spec):
    """물체 prim. spanner 는 grasp_standalone 과 같은 방식(직접 reference · asset 의 rigid body 사용).
    나머지는 /grasp_test(rigid body · 배치) / norm(축 · 크기) / asset(reference) 로 만들고 물리를 세션 밖 메모리 장면에만 붙인다."""
    st = stage()
    item = st.DefinePrim(ITEM_PATH, 'Xform')
    info = {}
    if own.item == 'spanner':
        item.GetReferences().AddReference(spec['usd'])
        if own.item_approx == 'sdf':                     # 세션 레이어(메모리)에서만: 에셋 convexDecomposition → SDF 메시 충돌
            paths = []
            for p in Usd.PrimRange(item, Usd.TraverseInstanceProxies()):
                if p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI):
                    paths.append(str(p.GetPath()))
            with Usd.EditContext(st, st.GetSessionLayer()):
                for q in paths:
                    pr = st.GetPrimAtPath(q)
                    UsdPhysics.MeshCollisionAPI.Apply(pr).CreateApproximationAttr().Set('sdf')
                    PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(pr).CreateSdfResolutionAttr().Set(256)
            info['spanner_sdf_colliders'] = paths
        return item, info
    norm = UsdGeom.Xform.Define(st, ITEM_PATH + '/norm').GetPrim()
    a = st.DefinePrim(ITEM_PATH + '/norm/asset')
    a.GetReferences().AddReference(spec['usd'])
    ax = UsdGeom.Xformable(a)
    ax.ClearXformOpOrder()
    rx = (math.pi / 2 if spec['yup'] else 0.0) + {'flat': 0.0, 'side': math.pi / 2, 'flip': math.pi, 'flank': 0.0}[own.rest]
    orient = Gf.Quatf(math.cos(rx / 2), math.sin(rx / 2), 0, 0)
    ry = math.pi / 2 if own.rest == 'flank' else 0.0
    if ry:
        orient = Gf.Quatf(math.cos(ry / 2), 0, math.sin(ry / 2), 0) * orient
    ax.AddOrientOp().Set(orient)
    if ry:
        # Rotated nested mesh bounds enlarge the enclosing box. Measure the
        # oriented vertices before positioning the asset on the support.
        points = item_mesh_points_local(item)
        bbox_min, bbox_max = map(Gf.Vec3d, (tuple(points.min(0)), tuple(points.max(0))))
    else:
        bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
        r = bbc.ComputeRelativeBound(a, item).ComputeAlignedRange()
        bbox_min, bbox_max = r.GetMin(), r.GetMax()
    size = bbox_max - bbox_min
    s = 1.0 if spec['target'] is None else spec['target'] / max(size)
    c = (bbox_min + bbox_max) / 2
    nx = UsdGeom.Xformable(norm)
    nx.ClearXformOpOrder()
    nx.AddScaleOp().Set(Gf.Vec3f(s, s, s))
    nx.AddTranslateOp().Set(Gf.Vec3d(-c[0], -c[1], -bbox_min[2]))     # 바닥 중심이 로컬 원점
    UsdPhysics.RigidBodyAPI.Apply(item)
    UsdPhysics.MassAPI.Apply(item).CreateMassAttr().Set(float(spec['mass']))
    n = 0
    for p in Usd.PrimRange(item):
        if p.IsA(UsdGeom.Mesh):
            UsdPhysics.CollisionAPI.Apply(p)
            if own.item_approx == 'sdf':
                UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr().Set('sdf')
                PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(p).CreateSdfResolutionAttr().Set(256)
            else:
                UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr().Set('convexDecomposition')
                api = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(p)
                api.CreateMaxConvexHullsAttr().Set(32)
                api.CreateVoxelResolutionAttr().Set(500000)
            n += 1
    info.update(scale=s, raw_size=[float(v) for v in size], rest_rx_deg=math.degrees(rx), rest_ry_deg=math.degrees(ry), colliders=n,
                mass_kg_assumed=spec['mass'], size_m=[float(v) * s for v in (size if not spec['yup'] else size)])
    return item, info


def apply_friction(item):
    if own.friction <= 0:
        return None
    st = stage()
    mat = UsdShade.Material.Define(st, ITEM_PATH + '_material')
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr().Set(own.friction)
    pm.CreateDynamicFrictionAttr().Set(own.friction)
    for p in Usd.PrimRange(item):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdShade.MaterialBindingAPI.Apply(p).Bind(mat, UsdShade.Tokens.strongerThanDescendants, 'physics')
    return own.friction


def item_mesh_points_local(item):
    """물체 아래 모든 Mesh 정점(충돌 형상 포함)을 물체 prim 좌표로 (걸침 검사용 · 실제 형상)."""
    cache = UsdGeom.XformCache()
    inv = cache.GetLocalToWorldTransform(item).GetInverse()
    out = []
    for p in Usd.PrimRange(item, Usd.TraverseInstanceProxies()):
        if p.IsA(UsdGeom.Mesh):
            pts = UsdGeom.Mesh(p).GetPointsAttr().Get()
            if not pts:
                continue
            M = cache.GetLocalToWorldTransform(p) * inv
            P = np.array(pts, float)
            P = np.c_[P, np.ones(len(P))] @ np.array(M)
            out.append(P[:, :3])
    return np.vstack(out) if out else np.zeros((0, 3))


def support_report(points_base_xy, rects):
    """점들(차체 좌표 xy)이 상판 사각형 합집합 안에 있는지: 최소 여유(음수 = 밖) · 밖 점 비율."""
    m = np.full(len(points_base_xy), -9.0)
    for (f0, f1, l0, l1) in rects:
        b = points_base_xy
        m = np.maximum(m, np.minimum.reduce([b[:, 0] - f0, f1 - b[:, 0], b[:, 1] - l0, l1 - b[:, 1]]))
    return {'min_margin_m': round(float(m.min()), 4) if len(m) else None, 'outside_frac': round(float((m < 0).mean()), 4) if len(m) else None,
            'n_points': int(len(m))}


def place_scene(rcfg, base, grasp_quat, *, carry_only=False):
    """물체 · 받침 · 트레이를 놓는다 (물리 시작 전 한 번 · 이후 물체 포즈는 쓰지 않음)."""
    st = stage()
    spec = dict(ITEMS[own.item])
    if own.support != 'default':
        spec['support'] = own.support
    axis = gs.closing_axis_world(rcfg, grasp_quat)
    yaw0 = math.atan2(axis[1], axis[0]) - math.pi / 2          # 물체 로컬 y ∥ 손가락 닫힘 방향 (grasp_standalone 과 같음)
    yaw = yaw0 + math.radians(own.dyaw)
    top = own.support_height
    target = base_to_world(base, NOMINAL[0] + own.offset[0], NOMINAL[1] + own.offset[1], 0)[:2]
    table_target = base_to_world(base, *(own.table_place_xy if own.table_place_xy else (NOMINAL[0] + own.offset[0], NOMINAL[1] + own.offset[1])), 0)[:2]
    if own.mass > 0:
        spec['mass'] = own.mass
    item, info = define_item(spec)
    if own.item == 'spanner':
        ref = np.array(SPANNER_REF)
        origin_xy = target - gs.yaw_rot_xy(yaw, ref[:2])
        z0 = top + 0.002
    else:
        ref = np.zeros(3)
        origin_xy = target
        z0 = top + 0.002
    xf = UsdGeom.Xformable(item)
    tx_op = xf.AddTranslateOp()
    tx_op.Set(Gf.Vec3d(float(origin_xy[0]), float(origin_xy[1]), z0))
    rz_op = xf.AddRotateZOp()
    rz_op.Set(math.degrees(yaw))
    # 받침
    fixtures = []
    if spec['support'] == 'spanner_posts':
        for k, (c, sz) in SPANNER_POSTS.items():
            cxy = origin_xy + gs.yaw_rot_xy(yaw, c)
            static_box(f'{FIX_PREFIX}_{k}', (cxy[0], cxy[1], top / 2), (sz[0], sz[1], top), yaw)
            fixtures.append(k)
    else:
        bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
        r = bbc.ComputeRelativeBound(item, item).ComputeAlignedRange()
        mn, mx = r.GetMin(), r.GetMax()
        info['local_bbox_m'] = [[float(v) for v in mn], [float(v) for v in mx]]
        L = mx[0] - mn[0]
        if spec['support'] == 'ends':
            for k, (x0, x1) in {'a': (mn[0], mn[0] + 0.15 * L), 'b': (mx[0] - 0.15 * L, mx[0])}.items():
                c = ((x0 + x1) / 2, (mn[1] + mx[1]) / 2)
                cxy = origin_xy + gs.yaw_rot_xy(yaw, c)
                static_box(f'{FIX_PREFIX}_{k}', (cxy[0], cxy[1], top / 2), (x1 - x0, mx[1] - mn[1] + 0.01, top), yaw)
                fixtures.append(k)
        elif spec['support'] == 'flat':
            # 로봇 차체 기준 고정 연속 상판 (서랍 상판 근사): 물체 위치 · yaw 와 무관
            rects = [own.flat_rect[i:i + 4] for i in range(0, len(own.flat_rect), 4)]
            byaw = yaw_of(yaw_quat(base[1]))
            for k, (f0, f1, l0, l1) in enumerate(rects):
                pc = base_to_world(base, 0.5 * (f0 + f1), 0.5 * (l0 + l1), 0)[:2]
                static_box(f'{FIX_PREFIX}_flat{k}', (pc[0], pc[1], top / 2), (f1 - f0, l1 - l0, top), byaw, (0.42, 0.40, 0.36))
                fixtures.append(f'flat{k}')
            # 걸침(overhang) 검사: 물체 local bbox 꼭짓점 → 차체 좌표 → 상판 경계까지 여유 (음수 = 상판 밖)
            Rb2 = rotm(base[1])[:2, :2]
            cs = []
            for x in (mn[0], mx[0]):
                for y in (mn[1], mx[1]):
                    w = origin_xy + gs.yaw_rot_xy(yaw, (x, y))
                    b = Rb2.T @ (w - base[0][:2])
                    cs.append(b)
            cs = np.array(cs)
            def inside(b):
                return max(min(b[0] - f0, f1 - b[0], b[1] - l0, l1 - b[1]) for (f0, f1, l0, l1) in rects)
            # bbox 꼭짓점 + 변 위 점들 (L자 오목 모서리 대비)
            pts = [cs[i] + t * (cs[j] - cs[i]) for i, j in ((0, 1), (1, 3), (3, 2), (2, 0)) for t in np.linspace(0, 1, 11)]
            marg = float(min(inside(b) for b in pts))
            info['flat_rect_base_m'] = rects
            info['flat_overhang_note'] = 'bbox 근사(보수적) · 실제 판정은 flat_support_mesh'
            # 실제 메시 점 기준 걸침
            Pm = item_mesh_points_local(item)
            if len(Pm):
                Rz = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
                wxy = origin_xy + Pm[:, :2] @ Rz.T
                bxy = (wxy - base[0][:2]) @ Rb2
                info['flat_support_mesh'] = support_report(bxy, rects)
            # 상판-차체 침범 · 상판-트레이 간섭 (차체 좌표 사각형 교차)
            chassis = (-0.469, 0.469, -0.398, 0.398)          # SelfCheck 차체 bbox (base 좌표, 2026-12-13 실측)
            tr = (own.tray[0] - 0.15, own.tray[0] + 0.15, own.tray[1] - 0.18, own.tray[1] + 0.18)
            if own.tray_mount == 'base':
                tr = (own.base_tray[0] - own.base_tray_size[0] / 2, own.base_tray[0] + own.base_tray_size[0] / 2,
                      own.base_tray[1] - own.base_tray_size[1] / 2, own.base_tray[1] + own.base_tray_size[1] / 2)

            def ov(a, b):
                return max(0.0, min(a[1], b[1]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[2], b[2]))
            info['flat_overlap_chassis_m2'] = round(sum(ov(r, chassis) for r in rects), 5)
            info['flat_overlap_tray_m2'] = round(sum(ov(r, tr) for r in rects), 5)
            info['flat_item_footprint_base_m'] = np.round(cs, 4).tolist()
            info['flat_overhang_margin_m'] = round(marg, 4)
            if marg < 0:
                log(f'경고: 물체가 상판 밖으로 {-marg*100:.1f} cm 걸침')
        else:
            static_box(f'{FIX_PREFIX}_table', (origin_xy[0], origin_xy[1], top / 2), (0.34, 0.34, top), yaw)
            fixtures.append('table')
    if carry_only:
        tc, tyaw, tw, tl, tt = np.zeros(2), 0., 0., 0., 0.
    elif own.tray_mount == 'base':
        tc, tyaw, (tw, tl), tt, tinfo = build_base_tray(base, rcfg)
        info['base_tray'] = tinfo
    else:
        # 트레이 (고정 · 바닥판 + 테두리 4개)
        tyaw = yaw_of(yaw_quat(base[1]))
        tc = base_to_world(base, *own.tray, 0)[:2]
        tw, tl, rim_h, rim_t = 0.30, 0.36, 0.025, 0.012
        tt = own.tray_top
        static_box(TRAY_PATH + '/plate', (tc[0], tc[1], tt / 2), (tw, tl, tt), tyaw, (0.25, 0.35, 0.5))
        for k, (dx, dy, sx, sy) in {'f': (tw / 2, 0, rim_t, tl), 'b': (-tw / 2, 0, rim_t, tl),
                                    'l': (0, tl / 2, tw, rim_t), 'r': (0, -tl / 2, tw, rim_t)}.items():
            cxy = tc + gs.yaw_rot_xy(tyaw, (dx, dy))
            static_box(f'{TRAY_PATH}/rim_{k}', (cxy[0], cxy[1], tt + rim_h / 2), (sx, sy, rim_h), tyaw, (0.25, 0.35, 0.5))
    if own.item == 'spanner':
        gs.args.item_collision = 'usd'
    if own.pick_from == 'tray':
        # [--pick-from tray] 초기 물체를 작업대 대신 베이스 트레이 안쪽에 배치 (받침 상판은 놓을 목표면으로 그대로 유지)
        bbc_t = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
        rt = bbc_t.ComputeRelativeBound(item, item).ComputeAlignedRange()
        mnt, mxt = rt.GetMin(), rt.GetMax()
        c_loc = np.array([0.5 * (mnt[0] + mxt[0]), 0.5 * (mnt[1] + mxt[1])], float)
        tray_ax = tyaw + (math.pi / 2 if tl >= tw else 0.0)
        local_y_longer = (mxt[1] - mnt[1]) > (mxt[0] - mnt[0])
        yaw = (tray_ax - math.pi / 2 if local_y_longer else tray_ax) + math.radians(own.tray_dyaw)
        tray_target = tc + gs.yaw_rot_xy(tyaw, own.tray_item_offset)
        origin_xy = tray_target - gs.yaw_rot_xy(yaw, c_loc)
        z0 = tt + 0.004
        tx_op.Set(Gf.Vec3d(float(origin_xy[0]), float(origin_xy[1]), z0))
        rz_op.Set(math.degrees(yaw))
        target = tray_target
    fr = apply_friction(item)
    info.update(yaw_deg=math.degrees(yaw), yaw0_deg=math.degrees(yaw0), target_xy=target.tolist(),
                table_place_xy=table_target.tolist(), pick_from_initial=own.pick_from, support=spec['support'],
                fixtures=fixtures, support_top=top, tray_center_xy=tc.tolist(), tray_yaw_deg=math.degrees(tyaw),
                tray_size=[tw, tl], tray_top=tt, friction_override=fr, ref_local=ref.tolist(),
                nominal_fixed_xy=base_to_world(base, NOMINAL[0], NOMINAL[1], 0)[:2].tolist(),
                base_at_placement=[float(v) for v in base[0]], base_yaw_at_placement_deg=math.degrees(yaw_of(yaw_quat(base[1]))))
    log(f'배치({own.pick_from}→{own.place_at}): {own.item} rest={own.rest} 초기 xy={np.round(target, 3)} yaw={math.degrees(yaw):.1f}° '
        f'작업대 목표 xy={np.round(table_target, 3)} 받침={spec["support"]}')
    return info, yaw0


# ───────────────────────── 인식 (손목 카메라) ─────────────────────────
class WristCamera:
    def __init__(self, cam_prim, width):
        import omni.replicator.core as rep
        self.rep = rep
        cam = UsdGeom.Camera(stage().GetPrimAtPath(cam_prim))
        self.f = float(cam.GetFocalLengthAttr().Get())
        self.hap = float(cam.GetHorizontalApertureAttr().Get())
        self.vap = float(cam.GetVerticalApertureAttr().Get())
        self.W = int(width)
        self.H = int(round(width * self.vap / self.hap))
        self.path = cam_prim
        self.rp = rep.create.render_product(cam_prim, (self.W, self.H))
        self.ann = {}
        for name in ('rgb', 'distance_to_image_plane', 'instance_id_segmentation'):
            a = rep.AnnotatorRegistry.get_annotator(name, init_params={'colorize': False} if 'segmentation' in name else None)
            a.attach(self.rp)
            self.ann[name] = a
        self.fx = self.W * self.f / self.hap
        self.fy = self.fx                         # Kit 은 정사각 픽셀 · 세로 aperture 는 해상도 비율로 맞춘다
        self.cx, self.cy = self.W / 2.0, self.H / 2.0

    def K(self):
        return [[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1]]

    def grab(self):
        rgb = np.asarray(self.ann['rgb'].get_data())
        depth = np.asarray(self.ann['distance_to_image_plane'].get_data(), dtype=np.float32)
        seg = self.ann['instance_id_segmentation'].get_data()
        return rgb, depth, seg

    def close(self):
        for a in self.ann.values():
            a.detach()
        self.rp.destroy()


def optical_pose_world(cam_prim):
    """USD 카메라(-Z 시선 · +Y 위) → optical(+Z 시선 · +X 오른쪽 · +Y 아래) 월드 자세 (R 3x3, t)."""
    p, q = world_pose(cam_prim)
    R = rotm(q) @ np.diag([1.0, -1.0, -1.0])
    return R, np.asarray(p, float)


def item_mask(seg):
    data = np.asarray(seg['data'])
    labels = seg['info'].get('idToLabels', {})
    ids = [int(k) for k, v in labels.items() if str(v).startswith(ITEM_PATH + '/') or str(v) == ITEM_PATH]
    m = np.isin(data, ids) if ids else np.zeros(data.shape, bool)
    return m, {int(k): str(v) for k, v in labels.items() if int(k) in ids}


def erode(m, it=1):
    out = m.copy()
    for _ in range(it):
        o = out.copy()
        o[1:, :] &= out[:-1, :]
        o[:-1, :] &= out[1:, :]
        o[:, 1:] &= out[:, :-1]
        o[:, :-1] &= out[:, 1:]
        out = o
    return out


def backproject(depth, cam, R_bo, t_bo, sel):
    """depth(H,W · optical z m) 에서 sel 픽셀 → base 좌표 점 (N,3)."""
    v, u = np.nonzero(sel)
    d = depth[v, u].astype(float)
    ok = np.isfinite(d) & (d > 0.05) & (d < 5.0)
    u, v, d = u[ok], v[ok], d[ok]
    x = (u + 0.5 - cam.cx) * d / cam.fx
    y = (v + 0.5 - cam.cy) * d / cam.fy
    P = np.stack([x, y, d], 1)
    return P @ R_bo.T + t_bo, (u, v)


class GripperModel:
    """열린 손가락 패드 충돌 꼭짓점을 TCP 프레임으로 (실측) · 손가락 swept 상자 · 패드 치수."""

    def __init__(self, rcfg, pads, grasp_quat):
        tcp = world_pose(rcfg['tcp_prim'])
        Rt = rotm(tcp[1])
        self.boxes = {}
        allp = []
        for side, (path, local) in pads.pads.items():
            pose = world_pose(path)
            w = pose[0] + local @ rotm(pose[1]).T
            t = (w - tcp[0]) @ Rt                      # TCP 프레임
            self.boxes[side] = (t.min(0), t.max(0))
            allp.append(t)
        allp = np.vstack(allp)
        L, Rr = [np.mean(self.boxes[s], axis=0) for s in ('left', 'right')]
        self.close_ax = (Rr - L) / np.linalg.norm(Rr - L)         # TCP 프레임 닫힘 축
        self.app_ax = q_rot(q_inv(grasp_quat), np.array([0, 0, -1.0]))   # TCP 프레임에서 손끝 방향(월드 -z)
        self.width_ax = np.cross(self.app_ax, self.close_ax)
        B = np.stack([self.close_ax, self.width_ax, self.app_ax])
        self.pad = {}
        for s in ('left', 'right'):
            pts = np.array([[a, b, c] for a in self.boxes[s][0][:1].tolist() + self.boxes[s][1][:1].tolist()
                            for b in (self.boxes[s][0][1], self.boxes[s][1][1])
                            for c in (self.boxes[s][0][2], self.boxes[s][1][2])])
            # 축 정렬 상자 꼭짓점 대신 실제 패드 꼭짓점 투영 범위
            idx = 0 if s == 'left' else 1
            pp = allp[: len(pads.pads['left'][1])] if s == 'left' else allp[len(pads.pads['left'][1]):]
            proj = pp @ B.T
            self.pad[s] = (proj.min(0), proj.max(0))
        lo = np.minimum(self.pad['left'][0], self.pad['right'][0])
        hi = np.maximum(self.pad['left'][1], self.pad['right'][1])
        self.open_gap = float(self.pad['right'][0][0] - self.pad['left'][1][0])      # 닫힘 축 안쪽 간격
        self.pad_w = float(hi[1] - lo[1])
        self.pad_app = (float(lo[2]), float(hi[2]))                                 # 손끝 방향 범위 (+ = 손끝)
        self.pad_center_app = 0.5 * (lo[2] + hi[2])
        # 물체 접촉점(파지 높이)을 패드 최저점에서 pad_overlap 위에 둔다 (검증된 고정 파지: 손잡이 중간 높이 ≈ TCP 높이 · 패드 하단부)
        self.contact_app = max(self.pad_center_app, self.pad_app[1] - own.pad_overlap)
        self.B = B

    def pad_low_now(self, rcfg, pads):
        """지금 손가락 상태에서 패드 최저점의 TCP 아래 거리 (월드 수직 · m). 2F-140 은 닫히면 패드가 호를 그리며 내려온다."""
        tcp = world_pose(rcfg['tcp_prim'])
        low = -1.0
        for side, (path, local) in pads.pads.items():
            pose = world_pose(path)
            w = pose[0] + local @ rotm(pose[1]).T
            low = max(low, float(tcp[0][2] - w[:, 2].min()))
        return low

    def summary(self):
        return {'open_inner_gap_m': round(self.open_gap, 4), 'pad_width_m': round(self.pad_w, 4),
                'pad_approach_range_m': [round(v, 4) for v in self.pad_app], 'pad_center_along_approach_m': round(self.pad_center_app, 4),
                'contact_along_approach_m': round(self.contact_app, 4),
                'pad_close_ranges_m': {s: [round(float(self.pad[s][0][0]), 4), round(float(self.pad[s][1][0]), 4)] for s in self.pad}}


def plan_grasp(Pi, Pbg, gm, ik_check, base_R, args_):
    """Pi: 물체 점(base) · Pbg: 물체 아닌 점(base). 반환 (선택 후보, 전체 후보 리스트, 공통 정보)."""
    c = Pi[:, :2].mean(0)
    X = Pi[:, :2] - c
    w_, V = np.linalg.eigh(X.T @ X / len(X))
    u = V[:, 1]
    v = np.array([-u[1], u[0]])
    su, sv = X @ u, X @ v
    z = Pi[:, 2]
    z_top_all = float(np.percentile(z, 98))
    # 물체가 놓인 면 높이: 물체 둘레 3 cm 띠의 배경 점 중 물체 최저점보다 낮은 가장 높은 z 무리
    zmin_item = float(np.percentile(z, 1))
    d_bg = Pbg[:, :2] - c
    bu, bv = d_bg @ u, d_bg @ v
    ring = (bu > su.min() - 0.04) & (bu < su.max() + 0.04) & (bv > sv.min() - 0.04) & (bv < sv.max() + 0.04)
    zr = Pbg[ring, 2]
    zr = zr[zr < zmin_item + 0.004]
    z_support = None
    if len(zr) > 20:
        hist, edges = np.histogram(zr, bins=np.arange(zr.min() - 0.0025, zr.max() + 0.005, 0.005))
        good = np.nonzero(hist >= 20)[0]
        if len(good):
            k = good[-1]
            z_support = float(np.median(zr[(zr >= edges[k]) & (zr < edges[k + 1])]))
    # 개선: 물체 경계 섞인 깊이 픽셀을 피해 물체 점에서 xy 1.5~6 cm 떨어진 배경 점의 최빈 높이 (평면 받침에서 6 mm 높게 잡히던 편향)
    z_support_far = None
    try:
        from scipy.spatial import cKDTree
        cand_bg = Pbg[ring]
        if len(cand_bg):
            dist, _ = cKDTree(Pi[:, :2]).query(cand_bg[:, :2])
            far = cand_bg[(dist > 0.015) & (dist < 0.06)]
            far = far[far[:, 2] < zmin_item + 0.004]
            if len(far) > 50:
                hist, edges = np.histogram(far[:, 2], bins=np.arange(far[:, 2].min() - 0.001, far[:, 2].max() + 0.002, 0.002))
                k = int(np.argmax(hist))
                sel = far[(far[:, 2] >= edges[k] - 0.002) & (far[:, 2] < edges[k + 1] + 0.002), 2]
                z_support_far = float(np.median(sel))
    except Exception:  # noqa: BLE001
        pass
    if getattr(args_, 'plane_aware', False) and z_support_far is not None:
        z_support = z_support_far
    z_bottom = z_support if z_support is not None else zmin_item
    info = {'centroid_xy': c.tolist(), 'axis_u': u.tolist(), 'eig': w_.tolist(), 'length_m': float(su.max() - su.min()),
            'width_m': float(sv.max() - sv.min()), 'z_top_m': z_top_all, 'z_item_min_m': zmin_item, 'z_support_m': z_support,
            'z_bottom_used_m': z_bottom, 'z_support_far_m': z_support_far, 'n_item_points': int(len(Pi)), 'n_bg_points': int(len(Pbg)), 'n_ring_low_points': int(len(zr))}
    # 질량중심 근사: 윗면 점마다 (윗면 높이 - 바닥) 두께를 가중치로 한 주축 위치 (두꺼운 머리 쪽으로 이동 · 균일 밀도 가정)
    hgt = np.clip(z - z_bottom, 0.002, None)
    if args_.com == 'heightmap':
        # 2 mm 격자 높이맵: 칸마다 윗면 최고 z - 바닥 = 기둥 높이 → 부피 중심 (픽셀 밀도 · 옆면 점 편향 제거)
        g = 0.002
        iu, iv = np.floor(su / g).astype(int), np.floor(sv / g).astype(int)
        key = (iu - iu.min()) * 100000 + (iv - iv.min())
        order = np.argsort(key)
        k_sorted = key[order]
        starts = np.r_[0, np.nonzero(np.diff(k_sorted))[0] + 1]
        zmax = np.maximum.reduceat(z[order], starts)
        cu = (iu[order][starts] + 0.5) * g
        col = np.clip(zmax - z_bottom, 0.0, None)
        s_com = float(np.sum(cu * col) / max(np.sum(col), 1e-9))
        info['heightmap_cells'] = int(len(starts))
        info['heightmap_volume_m3'] = float(np.sum(col) * g * g)
    elif args_.com == 'volume':
        s_com = float(np.sum(su * hgt) / np.sum(hgt))
    else:
        s_com = 0.0
    info['s_com_m'] = round(s_com, 4)
    info['com_mode'] = args_.com
    hw = 0.5 * gm.pad_w
    cands = []
    step = 0.005
    v_g = v
    for s in np.arange(su.min() + hw * 0.6, su.max() - hw * 0.6 + 1e-9, step):
        v = v_g
        sl = np.abs(su - s) < hw
        if sl.sum() < 12:
            continue
        # 국소 주축: 후보 주변 ±3 cm 점의 PCA (가늘고 긴 부분이면 그 축 · 아니면 전역 축) → 닫힘 방향을 손잡이에 수직으로
        p0 = c + s * u + 0.5 * (sv[sl].max() + sv[sl].min()) * v
        win = np.linalg.norm(Pi[:, :2] - p0, axis=1) < 0.03
        ul, ratio = u, 0.0
        if win.sum() > 30:
            Xl = Pi[win, :2] - Pi[win, :2].mean(0)
            wl, Vl = np.linalg.eigh(Xl.T @ Xl / len(Xl))
            ratio = float(wl[1] / max(wl[0], 1e-12))
            if ratio > args_.local_axis_ratio:
                ul = Vl[:, 1] if float(np.dot(Vl[:, 1], u)) >= 0 else -Vl[:, 1]
        vl = np.array([-ul[1], ul[0]])
        dl = Pi[:, :2] - p0
        sl = (np.abs(dl @ ul) < hw) & (np.abs(dl @ vl) < 0.5 * gm.open_gap + 0.02)
        if sl.sum() < 12:
            continue
        vs = dl[sl] @ vl
        zt = float(np.percentile(z[sl], 95))
        width = float(vs.max() - vs.min()) + 0.002
        vc = 0.5 * (vs.max() + vs.min())
        height = zt - z_bottom
        insert = min(0.5 * height, args_.insert_max)
        zc = zt - insert                                          # 패드 중심이 올 높이
        p = p0 + vc * vl
        v = vl
        cand = {'s_m': round(float(s), 4), 'v_center_m': round(float(vc), 4), 'width_m': round(width, 4), 'height_m': round(height, 4),
                'z_top_m': round(zt, 4), 'pad_center_z_m': round(zc, 4), 'insert_m': round(insert, 4),
                'dist_to_centroid_m': round(abs(float(s) - s_com), 4), 'local_axis_ratio': round(ratio, 1),
                'local_axis_vs_global_deg': round(math.degrees(math.acos(min(1.0, abs(float(np.dot(ul, u)))))), 1), 'xy_base': [round(float(p[0]), 4), round(float(p[1]), 4)],
                'reject': []}
        sw = getattr(gm, 'sweep', None)
        if sw is not None and len(sw):
            # 닫히는 동안(열림 → 물체 폭 접촉) 손끝 최저점 · 접촉 순간 패드 최저점 (공중 sweep 실측)
            closing = sw[sw[:, 0] >= width - 1e-4]
            if not len(closing):
                closing = sw[:1]
            tip_low = float(closing[:, 2].max())
            pad_low_c = float(closing[-1, 1])
            pad_len = gm.pad_app[1] - gm.pad_app[0]

            def plane_metrics(zc_):
                tcp_z = zc_ + gm.contact_app
                tip_clear = tcp_z - tip_low - z_bottom
                pad_bot = tcp_z - pad_low_c
                overlap = min(zt, pad_bot + pad_len) - max(z_bottom, pad_bot)
                return tip_clear, overlap
            tc0, ov0 = plane_metrics(zc)
            cand.update(plane_tip_clear_default_m=round(tc0, 4), side_overlap_default_m=round(ov0, 4),
                        sweep_tip_low_m=round(tip_low, 4), sweep_pad_low_contact_m=round(pad_low_c, 4))
            if args_.plane_aware:
                if tc0 < args_.plane_clear:
                    zc = zc + (args_.plane_clear - tc0)
                tc1, ov1 = plane_metrics(zc)
                cand.update(pad_center_z_m=round(zc, 4), plane_tip_clear_m=round(tc1, 4), side_overlap_m=round(ov1, 4),
                            raised_by_m=round(max(0.0, args_.plane_clear - tc0), 4))
                if ov1 < args_.min_overlap:
                    cand['reject'].append('plane_no_side_overlap')
        if width + 2 * args_.width_margin > gm.open_gap:
            cand['reject'].append('too_wide')
        if width < 0.004:
            cand['reject'].append('too_thin')
        cands.append((cand, p, v, zc))
    # 손가락 swept 충돌: 열린 손가락 패드 상자(여유 4 mm · 위로 6 cm 손가락 몸체)를 접근 높이 → 파지 높이까지 내리며
    # 물체 점(잡을 slice 의 패드 사이 제외)과 배경 점이 들어오는지 본다. 위에서 본 점군이라 아래로 숨은 면은 모른다(한계).
    margin = 0.004
    if args_.plane_aware and getattr(gm, 'sweep', None) is not None:
        Pbg = Pbg[Pbg[:, 2] > z_bottom + 0.003]          # 받침면 자체는 sweep 손끝 여유로 판정 · 나머지 장애물만 swept 검사
        info['bg_plane_points_excluded'] = True
    for cand, p, v, zc in cands:
        if cand['reject']:
            continue
        clear = []
        best = None
        for sign in (1.0, -1.0):
            cax = sign * np.array([v[0], v[1], 0.0])            # 닫힘 축(base xy)
            wax = np.array([-cax[1], cax[0], 0.0])
            ctr = np.array([p[0], p[1], zc])
            res = {}
            for name, P in (('item', Pi), ('bg', Pbg)):
                d = P - ctr
                a_c, a_w, a_z = d @ cax, d @ wax, -d[:, 2]     # a_z: 손끝 방향(+ = 아래)
                hit = np.zeros(len(P), bool)
                for side in ('left', 'right'):
                    lo, hi = gm.pad[side][0].copy(), gm.pad[side][1].copy()
                    lo_c = lo[0] - gm.pad_center_app * 0 - margin
                    hi_c = hi[0] + margin
                    # 패드 중심을 TCP 기준이 아니라 파지 중심 기준으로: 손끝 범위는 pad_app - pad_center_app
                    z_lo = lo[2] - gm.contact_app - margin
                    z_hi = hi[2] - gm.contact_app + margin
                    in_c = (a_c > lo_c) & (a_c < hi_c)
                    in_w = (a_w > lo[1] - margin) & (a_w < hi[1] + margin)
                    # 내려오는 동안 swept: 손가락 끝(z_hi) 위로 접근 높이 + 손가락 몸체 6 cm 까지 전부
                    in_z = (a_z < z_hi) & (a_z > z_lo - args_.approach - 0.06)
                    hit |= in_c & in_w & in_z
                res[name] = int(hit.sum())
            clear.append((sign, res))
            if res['item'] <= 2 and res['bg'] <= 2 and best is None:
                best = sign
        cand['finger_hits'] = {('+' if s > 0 else '-'): r for s, r in clear}
        if best is None:
            cand['reject'].append('finger_collision')
            continue
        cand['_sign'] = best
    # 점수: 무게중심 근사(윗면 점 중심)에서 가까울수록 · 폭 여유 · 삽입 깊이 충분
    ok = [x for x in cands if not x[0]['reject']]
    if getattr(args_, 'rank', 'com') == 'overlap':
        ok.sort(key=lambda x: (-round(x[0].get('side_overlap_m', x[0].get('side_overlap_default_m', 0.0)) / 0.002), x[0]['dist_to_centroid_m']))
    else:
        ok.sort(key=lambda x: x[0]['dist_to_centroid_m'] + 0.3 * max(0.0, x[0]['width_m'] + 2 * args_.width_margin - 0.8 * gm.open_gap)
                - 0.2 * min(x[0]['insert_m'], 0.02))
    info['rank'] = getattr(args_, 'rank', 'com')
    chosen = None
    for cand, p, v, zc in ok:
        cax = cand['_sign'] * np.array([v[0], v[1]])
        r = ik_check(p, zc, cax)
        cand['ik'] = r
        if r['ok']:
            chosen = (cand, p, cax, zc)
            break
        cand['reject'].append('ik_fail')
    for cand, *_ in cands:
        cand.pop('_sign', None)
    return chosen, [x[0] for x in cands], info


def deinstance_link_visuals(st, robot_prim):
    """[화면 표시 전용 · 세션 레이어] 팔 링크 visuals 가 instanceable 이면 렌더러가 링크 움직임을 반영하지 않아
    팔이 원점에 그려진다 (물리 · 충돌은 정상). visuals 만 인스턴스를 풀어 그림이 실제 링크를 따라가게 한다. USD 저장 안 됨."""
    paths = [str(p.GetPath()) for p in Usd.PrimRange(st.GetPrimAtPath(robot_prim))
             if p.IsInstance() and p.GetName() == 'visuals']
    with Usd.EditContext(st, st.GetSessionLayer()):
        for q in paths:
            st.GetPrimAtPath(q).SetInstanceable(False)
    return paths


def apply_rubber_pads(st, robot_prim):
    """패드 충돌 상자에 고무 패드 근사를 세션 레이어에서만 적용 (USD 저장 안 됨).
    기본 USD: 패드 physics material 없음(PhysX 기본 μ 0.5) · torsionalPatchRadius 0 → 패드 면 안 회전을 막는 비틀림 마찰이 거의 없다."""
    mat_path = '/World/items/pad_rubber_material'
    done = []
    with Usd.EditContext(st, st.GetSessionLayer()):
        mat = UsdShade.Material.Define(st, mat_path)
        pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pm.CreateStaticFrictionAttr().Set(own.pad_mu)
        pm.CreateDynamicFrictionAttr().Set(0.9 * own.pad_mu)
        pxm = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
        pxm.CreateFrictionCombineModeAttr().Set('max')
        if own.pad_compliant_k > 0:                  # 고무 패드 표면: 강체 상자 대신 눌리는 접촉(스프링-댐퍼) → 2° 기울어도 면 접촉
            pxm.CreateCompliantContactStiffnessAttr().Set(float(own.pad_compliant_k))
            pxm.CreateCompliantContactDampingAttr().Set(float(own.pad_compliant_d))
        paths = []
        for side in ('left', 'right'):
            pad = st.GetPrimAtPath(f'{robot_prim}/gripper_{side}_inner_finger_pad')
            for p in Usd.PrimRange(pad, Usd.TraverseInstanceProxies()):
                if p.HasAPI(UsdPhysics.CollisionAPI):
                    paths.append(p.GetPath())
        for side in ('left', 'right'):                  # instance proxy 는 편집 불가 → 패드 아래 인스턴스 해제
            for p in list(Usd.PrimRange(st.GetPrimAtPath(f'{robot_prim}/gripper_{side}_inner_finger_pad'))):
                pass
            for path in paths:
                anc = st.GetPrimAtPath(path).GetParent()
                while anc and anc.IsValid() and not anc.IsInstance():
                    anc = anc.GetParent()
                if anc and anc.IsValid():
                    anc.SetInstanceable(False)
        for path in paths:
            tgt = st.GetPrimAtPath(path)
            api = PhysxSchema.PhysxCollisionAPI.Apply(tgt)
            api.CreateTorsionalPatchRadiusAttr().Set(own.pad_torsion)
            api.CreateMinTorsionalPatchRadiusAttr().Set(own.pad_torsion / 2)
            UsdShade.MaterialBindingAPI.Apply(tgt).Bind(mat, UsdShade.Tokens.strongerThanDescendants, 'physics')
            done.append(str(path))
    log(f'고무 패드 근사 세션 적용: μ={own.pad_mu} torsion={own.pad_torsion} compliant k={own.pad_compliant_k} d={own.pad_compliant_d} → {done}')
    return {'prims': done, 'static_mu': own.pad_mu, 'dynamic_mu': 0.9 * own.pad_mu, 'combine': 'max',
            'compliant_stiffness_N_per_m': own.pad_compliant_k or None, 'compliant_damping_Ns_per_m': own.pad_compliant_d if own.pad_compliant_k > 0 else None,
            'torsional_patch_radius_m': own.pad_torsion, 'min_torsional_patch_radius_m': own.pad_torsion / 2, 'saved_to_usd': False}


def _cap_torsion(prim):
    """골무 충돌체에도 기존 패드와 같은 비틀림 패치 반경 (고무 면 접촉의 회전 마찰) · 빠지면 접촉 축 둘레 회전 저항 ≈ 0."""
    api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    api.CreateTorsionalPatchRadiusAttr().Set(own.pad_torsion)
    api.CreateMinTorsionalPatchRadiusAttr().Set(own.pad_torsion / 2)


def attach_rubber_caps(st, robot_prim):
    """2F-140 손가락 패드 안쪽 면에 공용 고무 패드를 부착한다 · 세션 레이어(USD 저장 안 됨).
    - flat : 패드 면 전체 균일 두께(--cap-layer) 직육면체.
    - taper: 상단 --cap-layer → 손끝 --cap-layer + --cap-taper 사다리꼴 단면 메시(convexHull).
             2F-140 파지 시 4절 링크 mimic 처짐으로 패드 하단이 벌어지는 기울기(~2.5°)를 보정한다.
    패드 아래 끝은 넘지 않으며(손끝-상판 간격 계산 불변), 충돌체는 패드 collisions 아래에 배치해 PadGap·접촉 감시에 자동 포함된다."""
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    info = {}
    boxes = {}
    for side in ('left', 'right'):
        pad = st.GetPrimAtPath(f'{robot_prim}/gripper_{side}_inner_finger_pad')
        box = next((p for p in Usd.PrimRange(pad, Usd.TraverseInstanceProxies())
                    if '/collisions/' in str(p.GetPath()) and p.IsA(UsdGeom.Cube) and 'rubber_cap' not in str(p.GetPath())), None)
        if box is None:
            raise RuntimeError(f'pad box not found: {side}')
        h = float(UsdGeom.Cube(box).GetSizeAttr().Get()) / 2
        M = cache.GetLocalToWorldTransform(box)
        corners = np.array([list(M.Transform(Gf.Vec3d(sx * h, sy * h, sz * h))) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        boxes[side] = (pad, corners)
    gbase = world_pose(f'{robot_prim}/gripper_robotiq_base_link')
    mat = UsdShade.Material(st.GetPrimAtPath('/World/items/pad_rubber_material'))
    with Usd.EditContext(st, st.GetSessionLayer()):
        for side in ('left', 'right'):
            pad, C = boxes[side]
            other = boxes['right' if side == 'left' else 'left'][1].mean(0)
            c = C.mean(0)
            e = [C[1] - C[0], C[2] - C[0], C[4] - C[0]]        # 상자 세 모서리 (월드)
            L = [float(np.linalg.norm(v)) for v in e]
            U = [v / n for v, n in zip(e, L)]
            inward = other - c
            i_in = int(np.argmax([abs(float(np.dot(u, inward))) for u in U]))
            rest = [i for i in range(3) if i != i_in]
            i_tip = max(rest, key=lambda i: L[i])
            i_w = [i for i in rest if i != i_tip][0]
            u_in = U[i_in] * np.sign(float(np.dot(U[i_in], inward)))
            u_tip = U[i_tip] * (1.0 if float(np.dot(U[i_tip], c - gbase[0])) > 0 else -1.0)   # 그리퍼 베이스에서 먼 쪽 = 손끝
            u_w = np.cross(u_in, u_tip)
            col_parent = f'{pad.GetPath()}/collisions'
            if own.pad_cap == 'taper':
                # 사다리꼴 단면 메시: 손끝(안쪽 cap_layer + cap_taper) → 상단(안쪽 cap_layer)
                tip_t = own.cap_layer + own.cap_taper
                face0 = c + u_in * (0.5 * L[i_in]) + u_tip * (0.5 * L[i_tip])          # 패드 안쪽 면 · 손끝 쪽 모서리 중심
                sec = [(0.0, 0.0), (tip_t, 0.0), (own.cap_layer, -L[i_tip]), (0.0, -L[i_tip])]   # (안쪽, 손끝 방향)
                Pw = np.array([face0 + u_in * a + u_tip * b + u_w * (sw * 0.5 * L[i_w]) for sw in (-1, 1) for a, b in sec])
                idx = [0, 1, 2, 3, 7, 6, 5, 4, 0, 4, 5, 1, 1, 5, 6, 2, 2, 6, 7, 3, 3, 7, 4, 0]
                for kind, parent in (('col', col_parent), ('vis', str(pad.GetPath()))):
                    path = f'{parent}/rubber_cap_taper' if kind == 'col' else f'{parent}/rubber_cap_taper_visual'
                    inv = cache.GetLocalToWorldTransform(st.GetPrimAtPath(parent)).GetInverse()
                    mesh = UsdGeom.Mesh.Define(st, path)
                    mesh.CreatePointsAttr([Gf.Vec3f(*inv.Transform(Gf.Vec3d(*map(float, q)))) for q in Pw])
                    mesh.CreateFaceVertexCountsAttr([4] * 6)
                    mesh.CreateFaceVertexIndicesAttr(idx)
                    if kind == 'col':
                        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
                        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr().Set('convexHull')
                        mesh.CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
                        _cap_torsion(mesh.GetPrim())
                        if mat:
                            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat, UsdShade.Tokens.strongerThanDescendants, 'physics')
                    else:
                        mesh.CreateDisplayColorAttr().Set([Gf.Vec3f(0.04, 0.04, 0.045)])
                        mesh.CreateDoubleSidedAttr().Set(True)
            elif own.pad_cap == 'flat':
                t, ln = own.cap_layer, L[i_tip]
                ctr = c + u_in * (0.5 * L[i_in] + 0.5 * t)
                W = Gf.Matrix4d(1.0)
                rows = [u_in * t, u_tip * ln, u_w * L[i_w]]       # Cube size 1 → 각 축 길이 (행 벡터 규약)
                for r in range(3):
                    W.SetRow(r, Gf.Vec4d(float(rows[r][0]), float(rows[r][1]), float(rows[r][2]), 0.0))
                W.SetRow(3, Gf.Vec4d(float(ctr[0]), float(ctr[1]), float(ctr[2]), 1.0))
                for kind, parent in (('col', col_parent), ('vis', str(pad.GetPath()))):
                    path = f'{parent}/rubber_cap_layer' if kind == 'col' else f'{parent}/rubber_cap_layer_visual'
                    par = st.GetPrimAtPath(parent)
                    local = W * cache.GetLocalToWorldTransform(par).GetInverse()
                    cube = UsdGeom.Cube.Define(st, path)
                    cube.CreateSizeAttr(1.0)
                    xf = UsdGeom.Xformable(cube)
                    xf.ClearXformOpOrder()
                    xf.AddTransformOp().Set(local)
                    if kind == 'col':
                        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
                        cube.CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
                        _cap_torsion(cube.GetPrim())
                        if mat:
                            UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat, UsdShade.Tokens.strongerThanDescendants, 'physics')
                    else:
                        cube.CreateDisplayColorAttr().Set([Gf.Vec3f(0.04, 0.04, 0.045)])
            info[side] = {'pad_box_m': [round(L[i_in], 4), round(L[i_tip], 4), round(L[i_w], 4)]}
    info.update(kind=own.pad_cap, layer_m=own.cap_layer,
                taper_extra_m=own.cap_taper if own.pad_cap == 'taper' else None,
                torsional_patch_radius_m=own.pad_torsion, saved_to_usd=False)
    log(f'고무 패드 부착(세션): {info}')
    return info


# ───────────────────────── 접촉 분류 ─────────────────────────
class Monitor(grasp_diag.ContactMonitor):
    def __init__(self, st, robot_prim):
        super().__init__(st, robot_prim)
        with Usd.EditContext(st, st.GetSessionLayer()):
            for prim in st.GetPrimAtPath(robot_prim).GetChildren():
                if prim.GetName().startswith('ur_') and prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
        self.latest = {}          # 'L'/'R' → (호출 번호, 월드 접촉점 N×3) : 패드-물체 (촉각 센서 흉내)
        self.ncall = 0
        self.force = {}            # 측별 법선력 N (2026-12-13 부터 · 이전 run 은 |임펄스| 합 = 법선+마찰)
        self.force_detail = {}     # 측별 (호출, 법선 N, 접선 N, |임펄스| 합 N, 최소 separation m, 접촉점 수)
        self.lift_force = {}
        self.item_contacts = {}    # 단계 → {'item-대상': {events, max_impulse}}
        from omni.physx import get_physx_simulation_interface
        self._sub2 = get_physx_simulation_interface().subscribe_contact_report_events(self._tactile)

    def _tactile(self, headers, contact_data):
        from pxr import PhysicsSchemaTools
        self.ncall += 1
        for h in headers:
            try:
                a0 = self._short(str(PhysicsSchemaTools.intToSdfPath(h.collider0)))
                a1 = self._short(str(PhysicsSchemaTools.intToSdfPath(h.collider1)))
                ks = (self.kind(a0), self.kind(a1))
                if 'item' in ks and not any('finger' in a for a in (a0, a1)):
                    # [판정] 물체-환경/차체/받침/트레이 접촉 (손가락 제외) · 단계별 집계
                    oth = a1 if ks[0] == 'item' else a0
                    cs0 = contact_data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]
                    jmax = max((abs(c.impulse[0] * c.normal[0] + c.impulse[1] * c.normal[1] + c.impulse[2] * c.normal[2]) for c in cs0), default=0.0)
                    key = f'item-{"/".join(oth.split("/")[:3]) if not oth.startswith("R:") else oth}'   # 상대 prim 경로 앞 3단 (상판/고정물/트레이 구분)
                    d = self.item_contacts.setdefault(getattr(self, 'step', '?'), {}).setdefault(key, {'events': 0, 'max_impulse': 0.0})
                    d['events'] += 1
                    d['max_impulse'] = round(max(d['max_impulse'], float(jmax)), 5)
                pad = next((a for a in (a0, a1) if 'inner_finger_pad' in a), None)
                other = a1 if pad == a0 else a0
                if pad is None or not pad.startswith('R:') or self.kind(other) != 'item':
                    continue
                cs = contact_data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]
                pts = [(c.position[0], c.position[1], c.position[2]) for c in cs]
                J = np.array([[c.impulse[0], c.impulse[1], c.impulse[2]] for c in cs], float).reshape(-1, 3)
                Nn = np.array([[c.normal[0], c.normal[1], c.normal[2]] for c in cs], float).reshape(-1, 3)
                jn = np.abs(np.sum(J * Nn, axis=1))                       # 점별 법선 임펄스
                jt = np.linalg.norm(J - np.sum(J * Nn, axis=1, keepdims=True) * Nn, axis=1)
                sep = [float(c.separation) for c in cs]
                imp = float(np.linalg.norm(J, axis=1).sum())
                if pts:
                    side = 'L' if 'left' in pad else 'R'
                    # 한 패드에 충돌체가 여럿(고무 골무 층 · 립 등)이면 같은 콜백의 접촉 쌍을 합산 (덮어쓰면 작은 쌍 하나만 힘으로 읽힘)
                    multi_cap = own.spanner_080 or own.pad_cap != 'none'
                    same = multi_cap and side in self.latest and self.latest[side][0] == self.ncall
                    if same:
                        pts = [tuple(x) for x in self.latest[side][1]] + pts
                    self.latest[side] = (self.ncall, np.array(pts, float))
                    # [시뮬 접촉 보고] 법선력 N = Σ|J·n| / 물리 dt(1/240 s) · 접선(마찰)력 · 최소 separation(음수 = 침투 m)
                    prev_f = self.force[side][1] if same and side in self.force else 0.0
                    self.force[side] = (self.ncall, prev_f + float(jn.sum()) * 240.0)
                    w = jn / max(float(jn.sum()), 1e-12)
                    nmean = (Nn * w[:, None]).sum(0) if jn.sum() > 0 else Nn.mean(0)
                    P = np.array(pts, float)
                    fd = (self.ncall, float(jn.sum()) * 240.0, float(jt.sum()) * 240.0, imp * 240.0,
                          min(sep) if sep else 0.0, len(cs), float(abs(nmean[2])), float(P[:, 2].min()), float(P[:, 2].mean()))
                    if same and side in self.force_detail and self.force_detail[side][0] == self.ncall:   # 같은 콜백 쌍 합산
                        o = self.force_detail[side]
                        fd = (self.ncall, o[1] + fd[1], o[2] + fd[2], o[3] + fd[3], min(o[4], fd[4]), o[5] + fd[5],
                              fd[6] if fd[1] >= o[1] else o[6], fd[7], fd[8])
                    self.force_detail[side] = fd
                    fz = sum(c.impulse[2] for c in cs) * 240.0
                    if same and side in self.lift_force and self.lift_force[side][0] == self.ncall:
                        fz = self.lift_force[side][2] + fz
                    self.lift_force[side] = (self.ncall, abs(fz), fz) if multi_cap else (self.ncall, abs(fz))          # 수직 성분 = 패드가 떠받치는 하중 (손목 힘센서 흉내)
            except Exception:  # noqa: BLE001
                continue

    @staticmethod
    def kind(path):
        if path.startswith('R:'):
            return 'robot'
        if path == ITEM_PATH.removeprefix('/World/') or path.startswith(ITEM_PATH.removeprefix('/World/') + '/'):
            return 'item'
        if path.startswith(FIX_PREFIX.removeprefix('/World/')):
            return 'fixture'
        if path.startswith(TRAY_PATH.removeprefix('/World/')):
            return 'tray'
        return 'env'

    def classify(self, step):
        out = {}
        for pair, rec in self.data.get(step, {}).items():
            k = tuple(sorted(self.kind(p) for p in pair))
            key = '-'.join(k)
            if 'robot' in k and k != ('robot', 'robot'):
                link = next(p for p in pair if p.startswith('R:')).split('/')[0][2:]
                other = next((p for p in pair if not p.startswith('R:')), pair[0])
                if self.kind(other) != 'item':
                    # 충격량 0 = contact offset 안 근접(실제 힘 없음) → NEAR 로 따로
                    tag = 'COLLISION' if rec['max_impulse'] > 0 else 'NEAR'
                    key = f'{tag} robot:{link}-{self.kind(other)}'
            o = out.setdefault(key, {'events': 0, 'max_impulse': 0.0})
            o['events'] += rec['events']
            o['max_impulse'] = round(max(o['max_impulse'], rec['max_impulse']), 4)
        return out


# ───────────────────────── 손가락 충돌 형상 (닫힘 sweep 실측) ─────────────────────────
class FingerGeom:
    """손가락 링크 실제 충돌 형상 정점(Cube 꼭짓점 · Mesh 점, 링크 좌표) → 매 순간 TCP 기준 손끝 방향 최저점 · 닫힘축 간격."""
    LINKS = ('inner_finger', 'inner_finger_pad', 'outer_finger')

    def __init__(self, robot_prim):
        from pxr import Gf
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        self.robot = robot_prim
        self.corners = {}
        for side in ('left', 'right'):
            for ln in self.LINKS:
                link = stage().GetPrimAtPath(f'{robot_prim}/gripper_{side}_{ln}')
                if not link.IsValid():
                    continue
                inv = cache.GetLocalToWorldTransform(link).GetInverse()
                pts = []
                for prim in Usd.PrimRange(link, Usd.TraverseInstanceProxies()):   # collisions 는 instanceable · PadGap 과 같은 방식
                    if '/collisions/' not in str(prim.GetPath()):
                        continue
                    if prim.IsA(UsdGeom.Mesh):
                        local = [tuple(v) for v in (UsdGeom.Mesh(prim).GetPointsAttr().Get() or [])]
                    elif prim.IsA(UsdGeom.Cube):
                        h = float(UsdGeom.Cube(prim).GetSizeAttr().Get()) / 2
                        local = [(sx * h, sy * h, sz * h) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
                    else:
                        continue
                    m = cache.GetLocalToWorldTransform(prim) * inv
                    pts += [tuple(m.Transform(Gf.Vec3d(*v))) for v in local]
                if pts:
                    arr = np.array(pts, float)
                    if len(arr) > 800:
                        arr = arr[np.linspace(0, len(arr) - 1, 800).astype(int)]
                    self.corners[(side, ln)] = arr

    def world(self, side, ln):
        pose = world_pose(f'{self.robot}/gripper_{side}_{ln}')
        return pose[0] + self.corners[(side, ln)] @ rotm(pose[1]).T

    def sample(self, tcp, app_w, close_w):
        """반환: (닫힘축 패드 안쪽 간격 m, 패드 최저 m, 손가락 전체 최저 m) · 최저 = TCP 에서 손끝 방향 거리."""
        lows, pad_low = [], -9.0
        for (side, ln) in self.corners:
            w = self.world(side, ln)
            d = (w - tcp) @ app_w
            lows.append(float(d.max()))
            if ln == 'inner_finger_pad':
                pad_low = max(pad_low, float(d.max()))
        L = (self.world('left', 'inner_finger_pad') - tcp) @ close_w
        R = (self.world('right', 'inner_finger_pad') - tcp) @ close_w
        gap = float(min(R.min() - L.max(), L.min() - R.max())) if False else float(max(R.min() - L.max(), L.min() - R.max()))
        return gap, pad_low, max(lows)


class MeshSelfCheck:
    """[판정 · 구 모델 대조용] 실제 링크 메쉬 정점(시각+충돌, 링크 로컬 고정)을 현재 시뮬 링크 포즈로 옮겨
    공구 묶음(그리퍼 · 손목 D455) 대 팔 링크(shoulder/upper_arm/forearm) 최소 정점 간 거리.
    정점-정점 거리는 실제 표면 거리보다 크거나 같고(희소 정점), 겹침(관통)은 양수로 나올 수 있음 → 관통 여부는 별도로
    '상대 메쉬 볼록 껍질 안에 든 정점 수'로 표시."""
    ARM = ('ur_shoulder_link', 'ur_upper_arm_link', 'ur_forearm_link')

    def __init__(self, st, robot_prim, max_pts=6000):
        from scipy.spatial import ConvexHull  # noqa: F401
        self.robot = robot_prim
        self.local = {}
        rp = st.GetPrimAtPath(robot_prim)
        names = [c.GetName() for c in rp.GetChildren()]
        self.tool = [n for n in names if n.startswith('gripper_') or 'd455' in n]
        # [베이스 트레이] 환경 검사용 손목 링크 (기존 공구-팔 쌍 ARM 은 그대로 · 2026-12-13 Codex 지적: 손목 링크 누락)
        self.WRISTS = ('ur_wrist_1_link', 'ur_wrist_2_link', 'ur_wrist_3_link') if own.tray_mount == 'base' else ()
        cache = UsdGeom.XformCache()
        for n in list(self.ARM) + list(self.WRISTS) + self.tool:
            prim = st.GetPrimAtPath(f'{robot_prim}/{n}')
            if not prim or not prim.IsValid():
                continue
            inv = cache.GetLocalToWorldTransform(prim).GetInverse()
            pts = []
            for q in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
                if q.IsA(UsdGeom.Cube) and own.tray_mount == 'base':      # 상자 충돌체/시각체 (브래킷 판 · 카메라 하우징): 면 위 5×5 격자
                    h = float(UsdGeom.Cube(q).GetSizeAttr().Get()) / 2
                    g = np.linspace(-h, h, 5)
                    F = []
                    for ax in range(3):
                        for sgn in (-h, h):
                            for u in g:
                                for v in g:
                                    pt = [0.0, 0.0, 0.0]
                                    pt[ax], pt[(ax + 1) % 3], pt[(ax + 2) % 3] = sgn, u, v
                                    F.append(pt)
                    M = cache.GetLocalToWorldTransform(q) * inv
                    A = np.array(F, float)
                    pts.append((np.c_[A, np.ones(len(A))] @ np.array(M))[:, :3])
                    continue
                if q.IsA(UsdGeom.Mesh):
                    P = q and UsdGeom.Mesh(q).GetPointsAttr().Get()
                    if not P:
                        continue
                    M = cache.GetLocalToWorldTransform(q) * inv
                    A = np.array(P, float)
                    A = (np.c_[A, np.ones(len(A))] @ np.array(M))[:, :3]
                    pts.append(A)
            if pts:
                A = np.vstack(pts)
                if len(A) > max_pts:
                    A = A[np.random.default_rng(0).choice(len(A), max_pts, replace=False)]
                self.local[n] = A

        # 계획용: 공구 정점을 tool0 기준으로 고정 (초기화 시점 손가락 상태 = 열림) · 너무 많으면 균일 추림
        t0 = world_pose(f'{robot_prim}/ur_tool0')
        R0 = rotm(t0[1])
        T = np.vstack([self.world(n) for n in self.tool if n in self.local])
        if len(T) > 15000:
            T = T[np.random.default_rng(1).choice(len(T), 15000, replace=False)]
        self.tool_in_t0 = (T - t0[0]) @ R0
        from scipy.spatial import cKDTree
        self._trees = {a: cKDTree(self.local[a]) for a in self.ARM if a in self.local}

    def world(self, n):
        pw = world_pose(f'{self.robot}/{n}')
        return pw[0] + self.local[n] @ rotm(pw[1]).T

    def clearance_q(self, ik, q):
        """[계획] 관절각 q 에서 FK 로 공구 정점(tool0 고정)을 각 팔 링크 로컬로 옮겨 최소 정점 거리 (실제 메쉬 · 구 근사 아님)."""
        q = np.asarray(q, float)
        p0, Rt = ik.compute_forward_kinematics('tool0', q)
        Tw = np.asarray(p0) + self.tool_in_t0 @ np.asarray(Rt).T
        best, pair = 9.0, None
        for a, tree in self._trees.items():
            pa, Ra = ik.compute_forward_kinematics(a.replace('ur_', '', 1), q)
            Tl = (Tw - np.asarray(pa)) @ np.asarray(Ra)
            d, _ = tree.query(Tl)
            if float(d.min()) < best:
                best, pair = float(d.min()), f'tool-{a}'
        return best, pair

    def clearance(self):
        from scipy.spatial import cKDTree, Delaunay
        tool = np.vstack([self.world(n) for n in self.tool if n in self.local])
        best, pair, inside = 9.0, None, {}
        for a in self.ARM:
            if a not in self.local:
                continue
            W = self.world(a)
            d, _ = cKDTree(W).query(tool)
            if float(d.min()) < best:
                best, pair = float(d.min()), f'tool-{a}'
            try:                                  # 팔 링크 볼록 껍질 안에 든 공구 정점 수 (관통 지표 · 볼록 근사라 과대 가능)
                inside[a] = int((Delaunay(W[::max(1, len(W) // 1500)]).find_simplex(tool) >= 0).sum())
            except Exception:  # noqa: BLE001
                inside[a] = None
        return {'mesh_min_vertex_dist_m': round(best, 4), 'mesh_pair': pair, 'tool_pts_inside_arm_hull': inside}


class SelfCheck:
    """UR10e Lula 충돌 구(링크별) + 그리퍼 · 손목 카메라 구(실측) + 차체 상자로 자기 충돌 여유를 계산.
    PhysX 는 같은 articulation 링크끼리 충돌을 보고하지 않으므로(자기 충돌 꺼짐) 팔-카메라 · 팔-차체 겹침이 감지되지 않았다.
    계획(IK 해 검사)과 실행 감시(실제 관절각) 둘 다에 쓴다."""
    ARM = ('shoulder_link', 'upper_arm_link', 'forearm_link', 'wrist_1_link', 'wrist_2_link', 'wrist_3_link')
    TOOL = {'d455_mount_link': 0.035, 'd455_camera_optical_frame': 0.035, 'gripper_robotiq_base_link': 0.055,
            'gripper_left_outer_finger': 0.03, 'gripper_right_outer_finger': 0.03,
            'gripper_left_inner_finger': 0.028, 'gripper_right_inner_finger': 0.028}
    # 검사 쌍 (인접 링크 제외)
    PAIRS = [('tool', 'shoulder_link'), ('tool', 'upper_arm_link'), ('tool', 'forearm_link'),
             ('wrist_3_link', 'upper_arm_link'), ('wrist_3_link', 'shoulder_link'),
             ('wrist_2_link', 'upper_arm_link'), ('wrist_2_link', 'shoulder_link'), ('wrist_1_link', 'shoulder_link')]
    BASE_CHECK = ('forearm_link', 'wrist_1_link', 'wrist_2_link', 'wrist_3_link', 'tool')

    def __init__(self, m, robot_prim, base_path):
        import yaml
        from isaacsim.robot_motion.motion_generation import interface_config_loader
        cfg = interface_config_loader.load_supported_motion_policy_config('UR10e', 'RMPflow')
        desc = yaml.safe_load(open(cfg['robot_description_path']))
        self.m = m
        self.sph = {}
        for ent in desc['collision_spheres']:
            for link, lst in ent.items():
                self.sph[link] = (np.array([e['center'] for e in lst], float), np.array([e['radius'] for e in lst], float))
        # 공구(그리퍼 · 카메라) 구: tool0 기준 실측 위치
        t0p, t0q = world_pose(robot_prim + '/ur_tool0')
        R0 = rotm(t0q)
        c, r = [], []
        for n, rad in self.TOOL.items():
            pw = world_pose(f'{robot_prim}/{n}')
            if pw is None:
                continue
            c.append(R0.T @ (pw[0] - t0p))
            r.append(rad)
        self.tool = (np.array(c), np.array(r))
        # 차체 상자 (base 좌표 · 팔/그리퍼 제외 링크의 bbox)
        from pxr import UsdGeom as G
        bc = G.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
        base = world_pose(base_path)
        Rb = rotm(base[1])
        pts = []
        for n in ('chassis_link', 'top_link', 'front_cover_link', 'rear_cover_link', 'left_side_cover_link', 'right_side_cover_link'):
            pr = stage().GetPrimAtPath(f'{robot_prim}/{n}')
            if not pr.IsValid():
                continue
            rng = bc.ComputeWorldBound(pr).ComputeAlignedRange()
            if rng.IsEmpty():
                continue
            lo, hi = np.array(rng.GetMin()), np.array(rng.GetMax())
            for cx in (lo[0], hi[0]):
                for cy in (lo[1], hi[1]):
                    for cz in (lo[2], hi[2]):
                        pts.append(Rb.T @ (np.array([cx, cy, cz]) - base[0]))
        pts = np.array(pts)
        self.base_box = (pts.min(0), pts.max(0)) if len(pts) else None
        ppts = []
        for n in ('ur_base_link_inertia', 'mid_mount/arm_pedestal'):
            pr = stage().GetPrimAtPath(f'{robot_prim}/{n}')
            if not pr.IsValid():
                continue
            rng = bc.ComputeWorldBound(pr).ComputeAlignedRange()
            if rng.IsEmpty():
                continue
            lo, hi = np.array(rng.GetMin()), np.array(rng.GetMax())
            for cx in (lo[0], hi[0]):
                for cy in (lo[1], hi[1]):
                    for cz in (lo[2], hi[2]):
                        ppts.append(Rb.T @ (np.array([cx, cy, cz]) - base[0]))
        ppts = np.array(ppts)
        self.ped_box = (ppts.min(0), ppts.max(0)) if len(ppts) else None

    def spheres(self, q):
        """관절각 q → {그룹: (월드 중심 N×3, 반지름)} (Lula FK · 호출 전 ik.set_robot_base_pose 필요)."""
        out = {}
        ik = self.m.ik
        for link in self.ARM:
            if link not in self.sph:
                continue
            p, R = ik.compute_forward_kinematics(link, np.asarray(q, float))
            c, r = self.sph[link]
            out[link] = (np.asarray(p) + c @ np.asarray(R).T, r)
        p, R = ik.compute_forward_kinematics('tool0', np.asarray(q, float))
        out['tool'] = (np.asarray(p) + self.tool[0] @ np.asarray(R).T, self.tool[1])
        return out

    def clearance(self, q, base_pose):
        """최소 여유(m, 음수 = 겹침)와 그 쌍 · 자세 지표."""
        sp = self.spheres(q)
        best, pair = 9.0, ''
        tool_min = None
        nontool = None
        for a, b in self.PAIRS:
            if a not in sp or b not in sp:
                continue
            ca, ra = sp[a]
            cb, rb = sp[b]
            d = np.linalg.norm(ca[:, None, :] - cb[None, :, :], axis=2) - ra[:, None] - rb[None, :]
            v = float(d.min())
            if 'tool' in (a, b):                       # 손목 공구 묶음(그리퍼 + 손목 D455 카메라 구체) 대 팔 링크
                tool_min = v if tool_min is None else min(tool_min, v)
            else:
                nontool = v if nontool is None else min(nontool, v)
            if v < best:
                best, pair = v, f'{a}-{b}'
        bmin = 9.0
        Rb = rotm(base_pose[1])
        for btag, box in (('base', self.base_box), ('pedestal', getattr(self, 'ped_box', None))):
            if box is None:
                continue
            lo, hi = box
            for g in self.BASE_CHECK:
                if g not in sp:
                    continue
                c, r = sp[g]
                cl = (c - base_pose[0]) @ Rb
                dvec = np.maximum(np.maximum(lo - cl, cl - hi), 0)
                inside = np.all((cl > lo) & (cl < hi), axis=1)
                d = np.linalg.norm(dvec, axis=1) - r
                d[inside] = -r[inside]
                v = float(d.min())
                if v < bmin:
                    bmin = v
                if v < best:
                    best, pair = v, f'{g}-{btag}'
        # 자세: 팔꿈치(forearm 원점)가 어깨-손목 선보다 위인가 (elbow-up) · 손목2 특이점 여유
        ik = self.m.ik
        ps = np.asarray(ik.compute_forward_kinematics('upper_arm_link', np.asarray(q, float))[0])
        pe = np.asarray(ik.compute_forward_kinematics('forearm_link', np.asarray(q, float))[0])
        pw = np.asarray(ik.compute_forward_kinematics('wrist_1_link', np.asarray(q, float))[0])
        elbow_up = float(pe[2] - 0.5 * (ps[2] + pw[2]))
        return {'min_clear_m': round(best, 4), 'pair': pair, 'base_clear_m': round(bmin, 4),
                'elbow_above_mid_m': round(elbow_up, 3), 'wrist2_deg': round(math.degrees(float(q[4])), 1),
                'tool_cam_vs_arm_m': None if tool_min is None else round(tool_min, 4),
                'nontool_min_m': None if nontool is None else round(nontool, 4),
                'q_deg': [round(math.degrees(float(x)), 1) for x in q]}   # 실제 관절각 (shoulder_pan, shoulder_lift, elbow, wrist1, wrist2, wrist3)


# ───────────────────────── 시험 진행 ─────────────────────────
class Run:
    def __init__(self, world, m, rcfg, cfg, base_path, gq0, place_info, monitor, pads, home_q=None, audit=None, carry_only=False):
        import arm_motion as am
        self.home_q = np.array(am._HOME, float) if home_q is None else np.asarray(home_q, float).copy()
        self.world, self.m, self.rcfg, self.cfg = world, m, rcfg, cfg
        self.base_path, self.gq0, self.pi, self.monitor, self.pads = base_path, gq0, place_info, monitor, pads
        self.audit = audit
        self.carry_only = carry_only
        self.pick_from = own.pick_from
        self.place_target = own.place_at
        self.leg = 1
        self.sim_t = 0.0
        self._last = None
        self.frame = 0
        self.i, self.t_step = 0, 0.0
        self.finished, self.passed, self.reason = False, False, ''
        self.metrics = {'steps_done': [], 'direction': 'round_trip' if own.round_trip else f'{self.pick_from}_to_{self.place_target}'}
        self.rows = []
        self.grasp = None        # (world p_tcp, quat)
        self.quat = gq0
        self.cam = None
        steps = [('settle', self.s_settle), ('home', self.s_home), ('open', self.s_open)]
        if not own.no_finger_sweep:
            steps += [('sweep', self.s_sweep), ('reopen', self.s_open)]
        steps += self._build_leg_steps('')
        self.steps = steps

    def _build_leg_steps(self, pfx=''):
        steps = []
        if own.mode == 'perception':
            steps += [(pfx + 'observe', self.s_observe), (pfx + 'capture', self.s_capture)]
            if own.refine_view:          # 1차 촬영 중심 바로 위로 카메라를 옮겨 다시 촬영 (원근 · 옆면 편향 감소)
                steps = steps[:-1] + [(pfx + 'capture_coarse', self.s_capture), (pfx + 'observe_refine', self.s_observe),
                                      (pfx + 'capture', self.s_capture)]
            if own.profile.get('region') == 'side_seg':     # 설정표: 옆 촬영으로 부위 찾기 (드릴만)
                steps += [(pfx + 'observe_side', self.s_observe), (pfx + 'capture_side', self.s_capture),
                          (pfx + 'view_back', self.s_home_reset), (pfx + 'view_top', self.s_view_back)]
        else:
            steps += [(pfx + 'fixed_target', self.s_fixed)]
        if not own.capture_only:
            if own.profile.get('approach') == 'side' and own.side_via > 0:
                steps += [(pfx + 'via_up', self.s_via_up), (pfx + 'via_rot', self.s_via_rot)]
            if own.edge_regrasp:
                steps += [(pfx + 'edge_open', self.s_open)]
            steps += [(pfx + 'above', self.s_above)]
            if own.profile.get('approach') == 'side' or own.edge_regrasp:
                steps += [(pfx + 'pre', self.s_pre)]
            steps += [(pfx + 'down', self.s_down), (pfx + 'close', self.s_close), (pfx + 'squeeze', self.s_squeeze)]
            if own.grip in ('adaptive', 'force'):
                steps += [(pfx + 'probe', self.s_probe)]
            if self.carry_only:
                steps += [('lift', self.s_lift), ('hold', self.s_hold)]
            elif own.tray_mount == 'base':
                if not ((self.pick_from == 'support' and self.place_target == 'tray') or
                        (self.pick_from == 'tray' and self.place_target == 'support')):
                    raise gs.Abort('bad_args', '--tray-mount base 는 support↔tray 양방향 운반 전용')
                steps += [(pfx + 'lift', self.s_lift), (pfx + 'hold', self.s_hold), (pfx + 'raise', self.s_raise),
                          (pfx + 'swing', self.s_swing), (pfx + 'lower', self.s_lower), (pfx + 'release', self.s_release),
                          (pfx + 'retreat', self.s_retreat), (pfx + 'retreat_up', self.s_retreat_up),
                          (pfx + 'swing_back', self.s_swing_back), (pfx + 'verify', self.s_verify)]
            else:
                steps += [(pfx + 'lift', self.s_lift), (pfx + 'hold', self.s_hold), (pfx + 'transport', self.s_transport),
                          (pfx + 'lower', self.s_lower), (pfx + 'release', self.s_release), (pfx + 'retreat', self.s_retreat),
                          (pfx + 'verify', self.s_verify)]
        return steps

    def _cur_step(self):
        return self.steps[min(self.i, len(self.steps) - 1)][0]

    @staticmethod
    def _base_step(name):
        return name[3:] if name.startswith('rt_') else name

    def pick_surface_z(self):
        return float(own.tray_top if self.pick_from == 'tray' else own.support_height)

    def place_surface_z(self):
        return float(own.support_height if self.place_target in ('support', 'pick') else own.tray_top)

    def table_place_center_xy(self):
        return np.array(self.pi.get('table_place_xy', self.pi['target_xy']), float)

    def place_center_xy(self):
        if self.place_target == 'support':
            return self.table_place_center_xy()
        if self.place_target == 'pick':
            return np.array(self.grasp_world[:2], float)
        return np.array(self.pi['tray_center_xy'], float)

    # 공통
    def item_pose(self):
        return world_pose(ITEM_PATH)

    def tcp(self):
        return world_pose(self.rcfg['tcp_prim'])

    def finger(self):
        return float(self.m._positions(self.m.finger)[0])

    def end(self, ok, reason):
        if not self.finished:
            self.metrics['failed_step'] = None if ok else self.steps[min(self.i, len(self.steps) - 1)][0]
            self.finished, self.passed, self.reason = True, ok, reason

    def sample(self):
        if self.frame % 6:
            return
        ip, tp = self.item_pose(), self.tcp()
        self.rows.append({'series': f'{own.item}:{own.mode}', 'step': self.steps[min(self.i, len(self.steps) - 1)][0],
                          'sim_s': round(self.sim_t, 3), 'item_z_m': round(float(ip[0][2]), 4),
                          'item_rise_m': round(float(ip[0][2] - self.rest_z), 4) if hasattr(self, 'rest_z') else '',
                          'tcp_z_m': round(float(tp[0][2]), 4),
                          'item_tcp_dist_m': round(float(np.linalg.norm(ip[0] - tp[0])), 4),
                          'finger_deg': round(math.degrees(self.finger()), 2),
                          # 물체 로컬 z 축과 월드 z 사이 각 (0 = 처음처럼 바로 · 180 = 뒤집힘) · 물체 xy · 패드 접촉 여부
                          'item_tilt_deg': round(math.degrees(math.acos(float(np.clip(q_rot(ip[1], np.array([0, 0, 1.0]))[2], -1, 1)))), 2),
                          'item_x_m': round(float(ip[0][0]), 4), 'item_y_m': round(float(ip[0][1]), 4),
                          # TCP xy · 공구 접근축(tool z)과 월드 아래(-z) 사이 각: 들기 중 수평 끌림/공구 기울어짐 진단
                          'tcp_x_m': round(float(tp[0][0]), 4), 'tcp_y_m': round(float(tp[0][1]), 4),
                          'tool_tilt_deg': round(math.degrees(math.acos(float(np.clip(-q_rot(tp[1], np.array([0, 0, 1.0]))[2], -1, 1)))), 2)})

    def goto(self, p):
        return self.m.goto(p, self.quat)

    # 단계
    def s_settle(self):
        if own.start_home and not getattr(self, '_start_home_done', False):
            # [장면 초기화] USD 기본 팔 자세(관절 0 = 정면 수평 뻗음)에서 홈으로 가는 스윙이 높은 작업대 상판과 겹칠 수 있음.
            # 실제 운용은 팔을 접은(홈) 상태로 작업대에 도착하므로 시작 관절만 홈으로 1회 초기화(물체 텔레포트 아님 · 이후 전부 물리 구동).
            self._start_home_done = True
            q = self.home_q.copy()
            r = self.m.robot
            r.set_dof_positions(q[None, :], dof_indices=self.m.arm)
            r.set_dof_velocities(np.zeros((1, len(q))), dof_indices=self.m.arm)
            r.set_dof_position_targets(q[None, :], dof_indices=self.m.arm)
            self.m._q_cmd, self.m._interp, self.m._seg = q.copy(), None, None
            self.metrics['start_pose'] = 'home_runtime_init'
            log('시작 팔 자세를 홈으로 초기화 (USD 기본 0 자세 대신 · 로봇 관절만)')
        p = self.item_pose()
        if p is None:
            self.end(False, 'item_missing')
            return 'fail'
        if self.t_step < 1.5:
            self.prev = p[0]
            return 'running'
        if np.linalg.norm(p[0] - self.prev) > 1e-4 and self.t_step < 6.0:
            self.prev = p[0]
            return 'running'
        if p[0][2] < self.pick_surface_z() - 0.05:
            self.end(False, 'item_settle_failed')
            return 'fail'
        self.rest_pose = (p[0].copy(), p[1].copy())
        self.rest_z = float(p[0][2])
        self.metrics['item_rest_world_xy'] = np.round(p[0][:2], 5).tolist()
        if self.pick_from == 'support' and (own.support == 'flat' or ITEMS[own.item].get('support') == 'flat'):
            # settle 뒤 실제 월드 footprint (메시 정점 · 판정 전용) 로 완전 지지 재확인
            Pm = getattr(self, '_mesh_local', None)
            if Pm is None:
                Pm = self._mesh_local = item_mesh_points_local(stage().GetPrimAtPath(ITEM_PATH))
            if len(Pm):
                W = p[0] + Pm @ rotm(p[1]).T
                bnow_ = world_pose(self.base_path)
                bxy = (W[:, :2] - bnow_[0][:2]) @ rotm(bnow_[1])[:2, :2]
                rects = [own.flat_rect[i:i + 4] for i in range(0, len(own.flat_rect), 4)]
                self.metrics['flat_support_settled'] = support_report(bxy, rects)
                self.metrics['item_lowest_above_support_mm'] = round(float(W[:, 2].min() - own.support_height) * 1000, 2)
        bnow = world_pose(self.base_path)
        self.base0 = bnow[0].copy()
        self.metrics['base_shift_since_placement_m'] = round(float(np.linalg.norm(bnow[0][:2] - np.array(self.pi['base_at_placement'][:2]))), 4)
        self.metrics['base_yaw_change_since_placement_deg'] = round(math.degrees(wrap(yaw_of(yaw_quat(bnow[1])) - math.radians(self.pi['base_yaw_at_placement_deg']))), 3)
        try:                                   # [판정 · 비교 전용] PhysX 가 계산한 실제 질량중심 (물체 로컬)
            from isaacsim.core.prims import RigidPrim
            rp = RigidPrim(ITEM_PATH)
            com_pos, _ = rp.get_coms()
            self.gt_com_local = np.asarray(com_pos, float).reshape(-1, 3)[0]
            self.metrics['gt_com_local_m'] = self.gt_com_local.round(4).tolist()
            self.metrics['gt_mass_kg'] = float(np.asarray(rp.get_masses()).reshape(-1)[0])
        except Exception as exc:  # noqa: BLE001
            self.metrics['gt_com_error'] = f'{type(exc).__name__}: {exc}'
        tilt = math.degrees(math.acos(np.clip(q_rot(p[1], np.array([0, 0, 1.0]))[2], -1, 1)))
        self.metrics.update(item_rest_pos=p[0].round(4).tolist(), item_rest_yaw_deg=round(math.degrees(yaw_of(p[1])), 2),
                            item_rest_tilt_deg=round(tilt, 2))
        return 'done'

    def s_home(self):
        if own.spanner_080:
            return self.goto_joint(self.home_q, 'home')
        return self.m.home()

    def s_home_reset(self):
        """관절 공간 홈 복귀 후 국소 IK 시작해(직전 관절각)를 홈으로 초기화 (옆 관찰 자세의 손목 꼬임을 이어받지 않게)."""
        r = self.m.home()
        if r == 'done':
            self.m._ik_prev = None
            self.m._seg = None
        return r

    def s_open(self):
        self.m.grip_hold = None
        r = self.m.gripper(False)
        if r == 'done' and getattr(self, 'gm', None) is None:
            self.gm = GripperModel(self.rcfg, self.pads, self.gq0)        # 열린 손가락 패드 치수 (TCP 프레임 · 실측)
            self.metrics['gripper_model'] = self.gm.summary()
            self.sc = SelfCheck(self.m, self.rcfg['prim'], self.base_path)
            try:                                                           # PhysX 자기충돌 설정 기록 (꺼져 있으면 '로봇 접촉 0'은 자기충돌 증거 아님)
                from pxr import PhysxSchema
                for pr in Usd.PrimRange(stage().GetPrimAtPath(self.rcfg['prim'])):
                    if pr.HasAPI(PhysxSchema.PhysxArticulationAPI):
                        self.metrics['physx_self_collision_enabled'] = PhysxSchema.PhysxArticulationAPI(pr).GetEnabledSelfCollisionsAttr().Get()
                        self.metrics['physx_articulation_root'] = str(pr.GetPath())
                        break
            except Exception as exc:  # noqa: BLE001
                self.metrics['physx_self_collision_error'] = str(exc)
            if own.collision_audit:
                try:
                    from convex_clearance import WristClearance
                    self.wcl = WristClearance(stage(), self.rcfg['prim'])
                    self.metrics['convex_clearance_model'] = {'tool_shapes': len(self.wcl.tool), 'arm_links': {k: len(v) for k, v in self.wcl.arm.items()},
                                                              'limit_m': own.convex_clear}
                except Exception as exc:  # noqa: BLE001
                    self.metrics['convex_clearance_error'] = f'{type(exc).__name__}: {exc}'
                    log(f'convex_clearance 실패: {exc}')
                    if own.tray_mount == 'base':          # 필수 계획 검사 없음 = 진행 금지
                        self.end(False, 'convex_clearance_init_failed')
                        return 'fail'
            if own.mesh_selfcheck:
                try:
                    self.msc = MeshSelfCheck(stage(), self.rcfg['prim'])
                    self.metrics['mesh_selfcheck_links'] = {k: int(len(v)) for k, v in self.msc.local.items()}
                except Exception as exc:  # noqa: BLE001
                    self.metrics['mesh_selfcheck_error'] = f'{type(exc).__name__}: {exc}'
            self.m.ik.set_robot_base_pose(*world_pose(self.m.base))     # Lula 기준 = UR base_link (차체 원점 아님)
            qa = self.q_actual()
            err = {}
            for ln in ('tool0', 'forearm_link', 'wrist_1_link', 'upper_arm_link'):
                pf = np.asarray(self.m.ik.compute_forward_kinematics(ln, qa)[0])
                pw = world_pose(f"{self.rcfg['prim']}/ur_{ln}")
                if pw is not None:
                    err[ln] = round(float(np.linalg.norm(pf - pw[0])), 4)
            self.metrics['self_check_fk_vs_world_m'] = err       # 구 모델 좌표 검증 (크면 모델 불신)
            self.metrics['self_check_model'] = {'tool_spheres': len(self.sc.tool[1]),
                                                'base_box_base_frame': [np.round(v, 3).tolist() for v in self.sc.base_box] if self.sc.base_box else None}
        return r

    def s_sweep(self):
        """[측정] 공중에서 손가락을 끝까지 닫으며 (간격, 패드 최저, 손가락 전체 최저) 기록 → 평면 여유 계산 표."""
        if not hasattr(self, 'fg'):
            self.fg = FingerGeom(self.rcfg['prim'])
            self.sweep_rows = []
        tcp = world_pose(self.rcfg['tcp_prim'])
        Rt = rotm(tcp[1])
        gap, pl, tl = self.fg.sample(tcp[0], Rt @ self.gm.app_ax, Rt @ self.gm.close_ax)
        self.sweep_rows.append((round(math.degrees(self.finger()), 3), round(gap, 5), round(pl, 5), round(tl, 5)))
        r = self.m.gripper(True)
        if r == 'done' or self.t_step > 4.0:
            rows = sorted(self.sweep_rows, key=lambda x: -x[1])
            self.gm.sweep = np.array([[g, p_, t_] for _, g, p_, t_ in rows])
            self.metrics['sweep_check'] = {'open_pad_low_sweep_m': rows[0][2], 'open_pad_low_gripper_model_m': round(self.gm.pad_app[1], 5),
                                           'open_gap_sweep_m': rows[0][1], 'open_gap_gripper_model_m': round(self.gm.open_gap, 5)}
            self.metrics['finger_sweep'] = {'n': len(rows), 'cols': ['finger_deg', 'pad_gap_m', 'pad_low_m', 'finger_low_m'],
                                            'rows_every_5': [list(x) for x in rows[::5]],
                                            'open': list(rows[0]), 'closed': list(rows[-1]),
                                            'colliders': [f'{a}/{b}' for a, b in self.fg.corners]}
            self.m.grip_hold = None
            return 'done'
        return 'running'

    def s_observe(self):
        sj = getattr(self, '_side_joint', None)
        bstep = self._base_step(self._cur_step())
        if own.tray_mount == 'base' and sj and sj.get('q_view') is not None and bstep == 'observe_side':
            r = self.goto_joint_seq(sj['q_view'], self._cur_step())        # 계획 joint_chain 과 같은 관절 직선(또는 홈 경유 2구간)
        elif own.obs_joint:
            # 관찰 자세를 IK 해 + 관절 공간 직선으로 이동 (joint_chain 으로 자기/차체/환경 간섭 사전 검사)
            # 높은 작업대 관찰점 및 뒤쪽 베이스 트레이 관찰점까지 360° 다중 시드로 안전 경로를 탐색한다.
            if not hasattr(self, '_obs_jq'):
                import arm_motion as am
                p, qo = self._obs_p(), self._obs_quat()
                q0 = self.m._current_cmd().copy()
                tries, best = [], None
                look = getattr(self, '_obs_look', None)
                d = (look - p) if look is not None else np.array([0.0, 0.0, -1.0])
                d = d / max(1e-9, float(np.linalg.norm(d)))
                seen = []
                # 관찰 방향(접근축) 둘레 회전 4가지 × 전방/측방/후방(트레이) pan 시드
                for oyaw in (0, 180, 90, -90):
                    h = math.radians(oyaw) / 2
                    qv = q_mul(np.array([math.cos(h), d[0] * math.sin(h), d[1] * math.sin(h), d[2] * math.sin(h)]), qo)
                    for dpan in (0, 45, -45, 90, -90, 135, -135, 180):
                        for w1 in (0, 90, -90):
                            seed = self.home_q.copy()
                            seed[0] += math.radians(dpan); seed[3] += math.radians(w1)
                            if not self.m._within_limits(self.m.arm, seed):
                                continue
                            sol, ok = self.ik_sol(p, qv, seed)
                            if not ok or not self.m._within_limits(self.m.arm, sol) or any(np.abs(sol - s0).max() < 1e-3 for s0, _ in seen):
                                continue
                            seen.append((sol, qv))
                            J = self.joint_chain(q0, sol, 'observe')
                            tries.append({'oyaw': oyaw, 'dpan': dpan, 'w1': w1, 'ok': J['ok'], 'why': J.get('why'), 'min_clear_m': J.get('min_clear_m'),
                                          'pair': J.get('pair'), 'travel_deg': J.get('travel_deg'), 'q_deg': np.degrees(sol).round(1).tolist()})
                            if J['ok'] and (best is None or J['travel_deg'] < best[0]):
                                best = (J['travel_deg'], sol, qv, None)
                if best is None and seen:
                    t0v = time.monotonic()
                    for sol, qv in sorted(seen, key=lambda x: float(np.abs(x[0] - q0).max()))[:4]:
                        V, q_via = self.via_search(q0, sol, None, t0v, n=20, budget_s=15.0)
                        if q_via is not None and (best is None or V['travel_deg'] < best[0]):
                            best = (V['travel_deg'], sol, qv, q_via)
                            break
                if best is not None:
                    self._obs_q = best[2]               # 이후 capture 의 데카르트 유지도 같은 방향
                    self._obs_via_q = best[3]
                self.metrics['observe_joint_plan'] = {'n_ik_ok': len(tries), 'tries': tries[:24],
                                                      'via_deg': None if (best is None or best[3] is None) else np.degrees(best[3]).round(1).tolist(),
                                                      'chosen_deg': None if best is None else np.degrees(best[1]).round(1).tolist()}
                if best is None:
                    self.end(False, 'observe_no_joint_path')
                    return 'fail'
                self._obs_jq = best[1]
            if getattr(self, '_obs_via_q', None) is not None and not getattr(self, '_obs_via_done', False):
                if self.goto_joint(self._obs_via_q, self._cur_step() + '_a') == 'done':
                    self._obs_via_done = True
                return 'running'
            r = self.goto_joint(self._obs_jq, self._cur_step())
        else:
            if own.obs_rise and not getattr(self, '_obs_risen', False):
                # 높은 작업대 상판 모서리 회피: 홈에서 관찰점까지 직선 이동 전, 먼저 제자리에서 관찰 높이까지 수직 상승
                if not hasattr(self, '_obs_rise_p'):
                    tp, _ = self.tcp()
                    self._obs_rise_p = np.array([tp[0], tp[1], float(self._obs_p()[2])])
                    self.metrics['obs_rise_tcp'] = np.round(self._obs_rise_p, 4).tolist()
                if self.m.goto(self._obs_rise_p, self.gq0) == 'done':
                    self._obs_risen = True
                return 'running'
            r = self.m.goto(self._obs_p(), self._obs_quat())
        if r == 'done':
            if not hasattr(self, '_still'):
                self._still = self.sim_t
            if self.sim_t - self._still < 0.6:       # 정지 확인 후 촬영
                return 'running'
        return r

    def s_capture(self):
        self.m.goto(self._obs_p(), self._obs_quat())
        if self.cam is None:
            self.cam = WristCamera(CAM_PRIM, own.res)
            self._cap_t = self.t_step
            return 'running'
        if self.t_step - self._cap_t < 0.25:          # render product 준비 (몇 프레임)
            return 'running'
        rgb, depth, seg = self.cam.grab()
        if rgb is None or np.asarray(rgb).size == 0 or depth.size == 0:
            if self.t_step > 3.0:
                self.end(False, 'camera_no_data')
                return 'fail'
            return 'running'
        if own.overview and not getattr(self, '_ov_done', False):
            self._ov_done = True
            self.overview_shots()
        bstep = self._base_step(self._cur_step())
        if bstep == 'capture_coarse':
            return self.coarse(np.asarray(rgb), depth, seg)
        if bstep == 'capture_side':
            return self.perceive_side(np.asarray(rgb), depth, seg)
        return self.perceive(np.asarray(rgb), depth, seg)

    def overview_shots(self):
        """[진단] 고정 카메라 2대: 로봇 주변 · 정비소 원점 (렌더링에서 링크 위치가 USD 와 같은지 확인)."""
        from PIL import Image
        from pxr import Gf
        base = world_pose(self.base_path)[0]
        shots = {'robot': (base + np.array([1.6, 1.6, 1.4]), base + np.array([0, 0, 0.4])),
                 'origin': (np.array([6.0, 6.0, 6.0]), np.array([0.0, 0.0, 0.0])),
                 'top': (np.array([base[0] * 0.5, base[1] * 0.5, 25.0]), np.array([base[0] * 0.5 + 0.01, base[1] * 0.5, 0.0]))}
        for name, (eye, at) in shots.items():
            path = f'/World/_overview_{name}'
            cam = UsdGeom.Camera.Define(stage(), path)
            cam.CreateFocalLengthAttr(18.0)
            cam.CreateHorizontalApertureAttr(20.955)
            cam.CreateVerticalApertureAttr(15.29)
            m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*at), Gf.Vec3d(0, 0, 1)).GetInverse()
            xf = UsdGeom.Xformable(cam.GetPrim())
            xf.ClearXformOpOrder()
            xf.AddTransformOp().Set(m)
            c = WristCamera(path, 960)
            for _ in range(8):
                app.update()
            rgb = np.asarray(c.grab()[0])
            if rgb.size:
                Image.fromarray(rgb[:, :, :3].astype(np.uint8)).save(os.path.join(own.out, f'overview_{name}.png'))
            c.close()
        links = {n: np.round(world_pose(self.rcfg['prim'] + '/' + n)[0], 3).tolist() for n in ('chassis_link', 'ur_base_link', 'ur_forearm_link', 'gripper_center')}
        log(f'overview 링크 월드 위치(USD/Fabric 조회): {links}')

    def rec_setup(self):
        """[증거] 고정 카메라 (렌더 전용 · 판단에 쓰지 않음)."""
        import omni.replicator.core as rep_
        from pxr import Gf
        base = world_pose(self.base_path)
        Rb = rotm(base[1])
        tgt = base[0] + Rb @ np.array([NOMINAL[0], NOMINAL[1] - 0.1, 0.18])
        views = {'oblique': base[0] + Rb @ np.array([1.35, 1.15, 0.75]), 'front_low': base[0] + Rb @ np.array([1.45, 0.25, 0.22])}
        tgts = {}
        if own.tray_mount == 'base':          # 집는 곳 + 차체 위 트레이를 함께 보는 시점 · 트레이 근접 시점
            views['base_overview'] = base[0] + Rb @ np.array([0.35, 1.75, 1.45])
            tgts['base_overview'] = base[0] + Rb @ np.array([0.20, 0.15, 0.30])
            views['tray_close'] = base[0] + Rb @ np.array([own.base_tray[0] - 0.55, own.base_tray[1] + 0.75, 0.95])
            tgts['tray_close'] = base[0] + Rb @ np.array([own.base_tray[0], own.base_tray[1], 0.30])
        self.rec_cams = {}
        for name, eye in views.items():
            tgt_ = tgts.get(name, tgt)
            path = f'/World/_rec_{name}'
            cam = UsdGeom.Camera.Define(stage(), path)
            cam.CreateFocalLengthAttr(16.0)
            cam.CreateHorizontalApertureAttr(20.955)
            cam.CreateVerticalApertureAttr(15.29)
            m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*tgt_), Gf.Vec3d(0, 0, 1)).GetInverse()
            xf = UsdGeom.Xformable(cam.GetPrim())
            xf.ClearXformOpOrder()
            xf.AddTransformOp().Set(m)
            rp = rep_.create.render_product(path, (640, 480))
            a = rep_.AnnotatorRegistry.get_annotator('rgb')
            a.attach(rp)
            self.rec_cams[name] = a
        self.rec_dir = os.path.join(own.out, 'frames')
        os.makedirs(self.rec_dir, exist_ok=True)
        self.rec_n = 0

    def rec_grab(self, tag):
        from PIL import Image
        for name, a in self.rec_cams.items():
            d = np.asarray(a.get_data())
            if d.size:
                Image.fromarray(d[:, :, :3].astype(np.uint8)).save(os.path.join(self.rec_dir, f'{name}_{self.rec_n:05d}_{tag}.png'))
        self.rec_n += 1

    def coarse(self, rgb, depth, seg):
        """1차 촬영: 물체 점 중심만 구해 카메라 광학 중심이 그 위 refine_height 에 오도록 TCP 목표를 바꾼다 (자세는 그대로)."""
        from PIL import Image
        cam = self.cam
        R_wo, t_wo = optical_pose_world(CAM_PRIM)
        mask, _ = item_mask(seg)
        Image.fromarray(rgb[:, :, :3].astype(np.uint8)).save(os.path.join(own.out, 'coarse_rgb.png'))
        cam.close()
        self.cam = None
        if mask.sum() < 50:
            self.end(False, 'item_not_visible_coarse')
            return 'fail'
        Pw, _ = backproject(depth, cam, R_wo, t_wo, erode(mask, 1))       # 월드 좌표 (R=I 변환 없이 바로)
        c = Pw.mean(0)
        tcp = world_pose(self.rcfg['tcp_prim'])[0]
        cam_off = t_wo - tcp                                              # TCP → 카메라 (자세 같으면 일정)
        target_cam = np.array([c[0], c[1], np.percentile(Pw[:, 2], 98) + own.refine_height])
        self._obs_target = target_cam - cam_off
        self._still = None
        del self._still
        self.metrics['coarse_view'] = {'mask_pixels': int(mask.sum()), 'centroid_world': c.round(4).tolist(),
                                       'refine_tcp_world': self._obs_target.round(4).tolist(), 'cam_offset_from_tcp': cam_off.round(4).tolist()}
        return 'done'

    def _obs_quat(self):
        """관찰 자세 방향: 기본 = 홈 그리퍼 방향. --obs-yaw 면 세계 z 축으로 돌림 (손목 카메라를 팔 반대쪽으로 → 뻗은 자세에서 마운트-forearm 접촉 회피)."""
        self._obs_p()
        q = getattr(self, '_obs_q', None)
        if q is not None:
            return q
        if own.obs_yaw:
            a = math.radians(own.obs_yaw)
            return q_mul(np.array([math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)]), self.gq0)
        return self.gq0

    def _obs_p(self):
        """관찰 TCP 목표 (한 번만 계산 · 매 tick 차체 포즈로 다시 계산하면 미세 흔들림마다 궤적이 재시작된다)."""
        if getattr(self, '_obs_target', None) is None:
            base = world_pose(self.base_path)
            if self.pick_from == 'tray':
                oxy = own.tray_obs_xy if own.tray_obs_xy else tuple(own.base_tray)
                surf, obs_h, tilt = own.tray_top, own.tray_obs_height, own.tray_obs_tilt
            else:
                oxy = own.obs_xy if own.obs_xy else (NOMINAL[0], NOMINAL[1])
                surf, obs_h, tilt = own.support_height, own.obs_height, own.obs_tilt
            self._obs_target = base_to_world(base, oxy[0], oxy[1], surf + obs_h)
            if tilt:
                # 비스듬히 보기: 관찰점 P 를 어깨 쪽 위에서 tilt 만큼 기울여 봄 (수직 관찰 시 손목-forearm 접힘 회피).
                # TCP = P + D(-u sinθ + z cosθ) · 접근축은 P 를 향함.
                P = base_to_world(base, oxy[0], oxy[1], surf)
                sh = world_pose(f"{self.rcfg['prim']}/ur_shoulder_link")[0]
                u = P[:2] - sh[:2]
                u = u / max(1e-6, float(np.linalg.norm(u)))
                th = math.radians(tilt)
                self._obs_target = P + own.obs_dist * np.array([-u[0] * math.sin(th), -u[1] * math.sin(th), math.cos(th)])
                ax = np.array([-u[1], u[0], 0.0])                  # z × u (수평 · u 에 수직)
                h = -th / 2
                self._obs_q = q_mul(np.array([math.cos(h), ax[0] * math.sin(h), ax[1] * math.sin(h), 0.0]), self.gq0)
                self._obs_look = P
                self.metrics['obs_tilt'] = {'tilt_deg': tilt, 'dist_m': own.obs_dist, 'look_at_world': np.round(P, 4).tolist(),
                                            'tcp_world': np.round(self._obs_target, 4).tolist()}
        return self._obs_target

    def perceive(self, rgb, depth, seg):
        from PIL import Image
        cam = self.cam
        R_wo, t_wo = optical_pose_world(CAM_PRIM)
        base = world_pose(self.base_path)
        Rb = rotm(base[1])
        R_bo, t_bo = Rb.T @ R_wo, Rb.T @ (t_wo - base[0])      # camera optical → base TF
        mask, ids = item_mask(seg)
        n_mask = int(mask.sum())
        fpfx = 'rt_' if getattr(self, 'leg', 1) == 2 else ''
        Image.fromarray(rgb[:, :, :3].astype(np.uint8)).save(os.path.join(own.out, f'{fpfx}wrist_rgb.png'))
        dv = np.where(np.isfinite(depth), depth, 0)
        dn = np.clip(dv / max(1e-6, np.percentile(dv[dv > 0], 99) if (dv > 0).any() else 1), 0, 1)
        Image.fromarray((255 * (1 - dn)).astype(np.uint8)).save(os.path.join(own.out, f'{fpfx}wrist_depth.png'))
        Image.fromarray((mask * 255).astype(np.uint8)).save(os.path.join(own.out, f'{fpfx}wrist_mask.png'))
        np.savez_compressed(os.path.join(own.out, f'{fpfx}wrist_capture.npz'), depth=depth.astype(np.float32), mask=mask,
                            K=np.array(cam.K()), R_base_optical=R_bo, t_base_optical=t_bo)
        self.metrics['camera'] = {'prim': CAM_PRIM, 'resolution': [cam.W, cam.H], 'K': cam.K(), 'focal_mm': cam.f,
                                  'h_aperture_mm': cam.hap, 'hfov_deg': round(math.degrees(2 * math.atan(cam.W / 2 / cam.fx)), 2),
                                  'T_base_optical': {'R': R_bo.round(5).tolist(), 't': t_bo.round(5).tolist()},
                                  'mask_pixels': n_mask, 'mask_ids': ids,
                                  'depth_valid_frac_in_mask': float(np.isfinite(depth[mask]).mean()) if n_mask else 0.0}
        cam.close()
        self.cam = None
        border = bool(mask[0, :].any() or mask[-1, :].any() or mask[:, 0].any() or mask[:, -1].any())
        self.metrics['camera']['mask_touches_image_border'] = border      # True = 물체 일부가 시야 밖 (COM 추정 편향 위험)
        if n_mask < 50:
            self.end(False, 'item_not_visible')
            return 'fail'
        Pi, _ = backproject(depth, cam, R_bo, t_bo, erode(mask, 1))
        bg = ~mask & np.isfinite(depth)
        bg = erode(bg, 1)
        Pbg, _ = backproject(depth, cam, R_bo, t_bo, bg)
        if len(Pbg) > 120000:
            Pbg = Pbg[np.random.default_rng(0).choice(len(Pbg), 120000, replace=False)]
        # 정답 비교용 (계획에는 쓰지 않음): 점군 중심 vs 물체 실제 포즈
        gm = self.gm

        def ik_check(p_b, zc_b, cax_b):
            pw, q = self.target_from_base(p_b, zc_b, cax_b)
            res = {'ok': True, 'poses': []}
            for dz in (own.approach, 0.0, own.lift):
                ok = self.ik_ok(pw + np.array([0, 0, dz]), q)
                res['poses'].append(bool(ok))
                res['ok'] &= bool(ok)
            return res

        chosen, cands, info = plan_grasp(Pi, Pbg, gm, ik_check, Rb, own)
        self.metrics['perception'] = info
        self._Pi_world = base[0] + Pi @ Rb.T          # [베이스 트레이 운반 계획] 잡은 물체 형상 = 인식 점군 (정답 포즈 아님)
        if own.edge_regrasp:
            return self.edge_perceive(Pi, info, base, Rb, R_wo, t_wo)
        if own.profile.get('region') == 'side_seg':
            return self.side_setup(Pi, info, rgb, mask, R_bo, t_bo, base, Rb)
        if own.profile.get('region') == 'template':
            return self.template_grasp(Pi, info, rgb, mask, R_bo, t_bo, base, Rb)
        self.metrics['candidates'] = cands
        self.metrics['n_candidates'] = len(cands)
        self.metrics['n_candidates_ok'] = sum(1 for c in cands if not c['reject'])
        self.save_overlay(rgb, mask, cands, chosen, R_bo, t_bo)
        if chosen is None:
            reasons = {}
            for c in cands:
                for r in c['reject']:
                    reasons[r] = reasons.get(r, 0) + 1
            self.metrics['reject_counts'] = reasons
            self.end(False, 'no_feasible_grasp')
            return 'fail'
        cand, p_b, cax_b, zc_b = chosen
        pw, q = self.target_from_base(p_b, zc_b, cax_b)
        self.grasp_world, self.quat = pw, q
        self.z_bottom_world = base[0][2] + info['z_bottom_used_m']            # 물체 바닥(놓기 높이 계산용 · 인식값)
        self.metrics['chosen'] = cand
        self.metrics['grasp_tcp_world'] = pw.round(4).tolist()
        self.metrics['grasp_yaw_deg'] = round(math.degrees(yaw_of(q)), 2)
        self.compare_gt(pw, cax_b, Rb, base, info)
        return 'done'

    # ── 옆 촬영 + 세그로 부위 찾기 (설정표 region: side_seg) ──
    def rear_axis(self, Pi, info, rule):
        """위 촬영 점군: 긴 축 u 중 '뒤쪽' 방향 (설정표 규칙: rear_is_higher = 양 끝 4 cm 윗면이 높은 쪽이 뒤)."""
        c, u = np.array(info['centroid_xy']), np.array(info['axis_u'])
        su = (Pi[:, :2] - c) @ u
        end_p, end_n = su > su.max() - 0.04, su < su.min() + 0.04
        hi_pos = float(np.percentile(Pi[end_p, 2], 90)) if end_p.any() else 0.0
        hi_neg = float(np.percentile(Pi[end_n, 2], 90)) if end_n.any() else 0.0
        rear = u if (hi_pos >= hi_neg) == bool(rule.get('rear_is_higher', True)) else -u
        return c, rear, (hi_pos, hi_neg)

    def side_above_p(self, pg, aw):
        p = np.asarray(pg, float) - own.approach * np.asarray(aw, float)
        z = max(float(pg[2]) + 0.10, float(own.tray_top) + 0.52) if self.pick_from == 'tray' else float(pg[2]) + 0.10
        return np.array([p[0], p[1], z])

    def side_strict_select(self, pw_c, a0, cw, rule, zb, base):
        """[--side-strict] 4 방향 × 관찰 기울기 × 거리 후보를 관찰 경로 · 잡기 경로 · 놓기(운반) 경로 전부 연속 IK + 자기충돌(카메라 포함) 여유로 걸러,
        통과한 것 중 최소 여유가 가장 큰 후보를 고른다. 실제 물체 포즈는 쓰지 않음."""
        tp, tq = self.tcp()
        q_now = self.q_actual()
        self._top_pose_q = (tp.copy(), tq.copy(), q_now.copy())       # 실제 실행은 옆 촬영 뒤 이 위 촬영 자세로 돌아와 접근 시작
        self._side_joint_q0 = q_now.copy()
        wm = rule.get('wrist_margin_deg', 15)
        out, best = [], None
        zb_w = base[0][2] + zb
        for aw, cws in ((a0, cw), (a0, -cw), (-a0, cw), (-a0, -cw)):
            q, pg = self.side_pose(pw_c, aw, cws)
            above = self.side_above_p(pg, aw)
            gpos = [(tp, tq), (above, q), (pg - own.approach * aw, q), (pg, q), (pg + [0, 0, own.lift], q)]
            E = self.endpoint_check(gpos[1:], q_now)
            if own.side_via > 0:                   # 분할 경로: 위로 올림(위 촬영 자세 유지) → 제자리 손목 회전 → 옆 접근 위치로
                via = np.array([above[0], above[1], max(tp[2], above[2]) + own.side_via])
                gpos = [(tp, tq), (via, tq), (via, q)] + gpos[1:]
            envs = 'all' if own.strict_env else None
            qa_j = None
            if own.tray_mount == 'base':
                # [base] 위 촬영 → 옆 접근 위 자세의 큰 재배향은 관절 공간 직선 (실행도 같은 goto_joint) · 이후 접근은 연속 IK 직선
                qa_j, jtr = self.joint_reorient(q_now, above, q, 'grasp_reorient', wm)
                if qa_j is not None:
                    G = self.strict_chain(gpos[1:], self._q_end(qa_j), 'grasp', wm, env=envs)
                else:
                    G = {'label': 'grasp', 'ok': False, 'why': 'reorient_' + str(jtr[0]['why'] if jtr else 'no_ik'), 'min_clear_m': 9.0}
                G['reorient_trials'] = jtr
            else:
                G = self.strict_chain(gpos, q_now, 'grasp', wm, env=envs)
            G['endpoints'] = E
            # 놓기 경로: place_tcp 와 같은 규칙으로 목표 계산 (상태 임시 설정 후 원복)
            sv = {k: getattr(self, k, None) for k in ('grasp_world', 'z_bottom_world', 'side_dir', '_place')}
            self.grasp_world, self.z_bottom_world, self.side_dir, self._place = pg, zb_w, aw, None
            mt = dict(self.metrics)
            pl = self.place_tcp().copy()
            self.metrics.clear(); self.metrics.update(mt)
            for k, v in sv.items():
                setattr(self, k, v)
            lift_p = pg + [0, 0, own.lift]
            tr = np.array([pl[0], pl[1], max(pl[2] + own.approach, pg[2] + own.lift)])
            back = pl - own.approach * aw
            if own.tray_mount == 'base':          # 베이스 트레이: 바닥 트레이용 직선 운반은 해당 없음 → plan_base_transfer(관절 swing) 가 검사
                T = {'label': 'transfer', 'ok': bool(G['ok']), 'why': 'deferred_to_plan_base_transfer', 'min_clear_m': 9.0}
            else:
                T = (self.strict_chain([(lift_p, q), (tr, q), (pl, q), (back, q), (back + [0, 0, own.approach], q)], G['_q_end'], 'transfer' if own.place_at == 'tray' else 'place_back', wm, env=envs)
                     if G['ok'] else {'label': 'transfer', 'ok': None, 'why': 'not_checked(grasp_fail)'})
            if not G['ok'] or not T['ok']:
                out.append({'approach_world': aw.round(3).tolist(), 'closing_world': cws.round(3).tolist(),
                            'grasp': {k: (round(v_, 4) if isinstance(v_, float) else v_) for k, v_ in G.items() if not k.startswith('_')},
                            'transfer': {k: (round(v_, 4) if isinstance(v_, float) else v_) for k, v_ in T.items() if not k.startswith('_')},
                            'ok_all': False})
                continue
            vt_cached = None
            if own.tray_mount == 'base':
                qh = self.home_q.copy()
                if own.obs_joint:
                    vt_cached = self.joint_chain(qh, q_now, 'view_top', wrist_margin_deg=0.0)
                else:
                    hp, hq = self.m._tcp_from_q(qh)
                    vt_cached = self.strict_chain([(hp, hq), (tp, tq)], qh, 'view_top', 0.0, env=envs)
            found_dir = False
            for tilt in rule.get('view_tilt_deg', [35, 50, 20]):
                if found_dir:
                    break
                tr_ = math.radians(tilt)
                v = math.cos(tr_) * aw + np.array([0, 0, -math.sin(tr_)])
                qa, _ = self.side_pose(pw_c, v, cws)
                qb, _ = self.side_pose(pw_c, v, -cws)
                da, db = (abs(float(np.dot(x, self.gq0))) for x in (qa, qb))
                qv = qa if da >= db else qb
                for D in rule.get('view_dist', [0.40, 0.48, 0.34, 0.28]):
                    pv = pw_c - v * (D + self.gm.pad_center_app)
                    qv_j = None
                    if own.tray_mount == 'base':
                        qv_j, vtr = self.joint_reorient(q_now, pv, qv, 'view', 0.0)
                        V = {'label': 'view', 'ok': qv_j is not None, 'why': None if qv_j is not None else 'reorient_' + str(vtr[0]['why'] if vtr else 'no_ik'),
                             'min_clear_m': min([t['min_clear_m'] for t in vtr] or [9.0]), 'trials': vtr}
                        if qv_j is not None:
                            V['_q_end'] = self._q_end(qv_j)
                    else:
                        V = self.strict_chain([(tp, tq), (pv, qv)], q_now, 'view', 0.0, env=envs)
                    rec = {'approach_world': aw.round(3).tolist(), 'closing_world': cws.round(3).tolist(), 'tilt_deg': tilt, 'view_dist': D}
                    chains = [('view', V), ('grasp', G), ('transfer', T)]
                    if own.tray_mount == 'base':
                        qh = self.home_q.copy()
                        if V['ok']:
                            VB = self.joint_chain(V['_q_end'], qh, 'view_home', wrist_margin_deg=0.0)
                            VT = vt_cached if VB['ok'] else {'label': 'view_top', 'ok': None, 'why': 'not_checked(view_home_fail)', 'min_clear_m': 9.0}
                        else:
                            VB = VT = {'label': 'view_home', 'ok': None, 'why': 'not_checked(view_fail)', 'min_clear_m': 9.0}
                        chains += [('view_home', VB), ('view_top', VT)]
                    for nm, rr in chains:
                        rec[nm] = {k: (round(v_, 4) if isinstance(v_, float) else v_) for k, v_ in rr.items() if not k.startswith('_')}
                    ok_all = bool(all(rr.get('ok') for _, rr in chains))
                    rec['ok_all'] = ok_all
                    out.append(rec)
                    if ok_all:
                        found_dir = True
                        score = min(V['min_clear_m'], G['min_clear_m'], T['min_clear_m'])
                        if best is None or score > best[0]:
                            best = (score, (aw, cws, q, pg, tilt, D, pv, qv))
                            self._side_joint = {'q_above': qa_j, 'q_view': qv_j}
                        break
        self.metrics['side_strict_trials'] = out
        self.metrics['side_strict_n_ok'] = int(sum(r['ok_all'] for r in out))
        if best is None:
            return False, False, None
        self.metrics['side_strict_chosen_min_clear_m'] = round(best[0], 4)
        return True, True, best[1]

    def side_pose(self, pw_c, aw, cws):
        gm = self.gm
        B_t = np.stack([gm.app_ax, gm.close_ax, np.cross(gm.app_ax, gm.close_ax)], 1)
        B_w = np.stack([aw, cws, np.cross(aw, cws)], 1)
        return gs.mat_to_quat(B_w @ B_t.T), pw_c - aw * gm.pad_center_app

    def side_setup(self, Pi, info, rgb, mask, R_bo, t_bo, base, Rb):
        """위 촬영으로 위치 · 긴 축 · 앞뒤만 정하고, 긴 축에 수직인 수평 방향에서 다시 찍을 관찰 자세를 고른다."""
        rule = own.profile.get('side', {})
        c, rear, his = self.rear_axis(Pi, info, rule)
        zb = info['z_bottom_used_m']
        h = float(np.percentile(Pi[:, 2], 98)) - zb                       # 위 촬영 높이
        cw = np.r_[Rb[:2, :2] @ rear, 0.0]
        pw_c = base[0] + Rb @ np.array([c[0], c[1], zb + 0.5 * h])
        a0 = np.array([-cw[1], cw[0], 0.0])
        ur_xy = world_pose(self.m.base)[0][:2]
        if np.dot(a0[:2], pw_c[:2] - ur_xy) < 0:
            a0 = -a0
        trials = []
        ok_v = ok_g = False
        if own.side_strict:
            ok_v, ok_g, sel = self.side_strict_select(pw_c, a0, cw, rule, zb, base)
            if sel is not None:
                aw, cws, q, pg, tilt, D, pv, qv = sel
            trials = self.metrics.get('side_strict_trials', [])
        for aw, cws in (() if own.side_strict else ((a0, cw), (a0, -cw), (-a0, cw), (-a0, -cw))):
            q, pg = self.side_pose(pw_c, aw, cws)
            offs = [-own.approach * aw + [0, 0, 0.10], -own.approach * aw, np.zeros(3), np.array([0, 0, own.lift])]
            ok_g = all(self.ik_ok(pg + np.asarray(o, float), q, rule.get('wrist_margin_deg', 15)) for o in offs)
            if not ok_g:
                trials.append({'approach_world': aw.round(3).tolist(), 'closing_world': cws.round(3).tolist(), 'ik_grasp_mid': False})
                continue
            for tilt in rule.get('view_tilt_deg', [35, 50, 20]):            # 수평에서 아래로 기울여 봄 (3D 높이로 분석하므로 무방)
                tr = math.radians(tilt)
                v = math.cos(tr) * aw + np.array([0, 0, -math.sin(tr)])
                # 관찰 자세의 닫힘 방향 ± 중 위 촬영 자세와 회전 차이가 작은 쪽 (손목 꼬임 방지 · 촬영엔 무관)
                qa, _ = self.side_pose(pw_c, v, cws)
                qb, _ = self.side_pose(pw_c, v, -cws)
                da, db = (abs(float(np.dot(x, self.gq0))) for x in (qa, qb))
                qv = qa if da >= db else qb
                for D in rule.get('view_dist', [0.40, 0.48, 0.34]):
                    pv = pw_c - v * (D + self.gm.pad_center_app)
                    ok_v = self.ik_ok(pv, qv)
                    trials.append({'approach_world': aw.round(3).tolist(), 'closing_world': cws.round(3).tolist(), 'tilt_deg': tilt,
                                   'view_dist': D, 'ik_view': bool(ok_v), 'ik_grasp_mid': True})
                    if ok_v:
                        break
                if ok_v:
                    break
            if ok_v:
                break
        self.metrics['side_view_trials'] = trials
        self.save_overlay(rgb, mask, [], ({}, np.array([c[0], c[1], zb + 0.5 * h]), rear, zb + 0.5 * h), R_bo, t_bo)
        if not (ok_v and ok_g):
            self.end(False, 'side_view_ik_fail')
            return 'fail'
        self._side = dict(c_w=pw_c, rear_w=cw, aw=aw, cws=cws, q=q, tilt=tilt, zb_w=base[0][2] + zb, h=h)
        self.metrics['side_setup'] = {'rear_axis_base': rear.round(4).tolist(), 'top_end_z_pos_neg': [round(x, 4) for x in his],
                                      'height_top_view_m': round(h, 4), 'view_tcp_world': pv.round(4).tolist(), 'view_dist_m': D, 'view_tilt_deg': tilt}
        self._top_obs = self._obs_target.copy()
        self._obs_target, self._obs_q = pv, qv
        if hasattr(self, '_still'):
            del self._still
        return 'done'

    def perceive_side(self, rgb, depth, seg):
        """옆 사진 세그 실루엣 (뒤축 s · 높이 z) 에서 위아래보다 좁아지는 '목' 구간 = 손잡이. 모델 수치 없음."""
        from PIL import Image
        cam, sd, rule = self.cam, self._side, own.profile.get('side', {})
        R_wo, t_wo = optical_pose_world(CAM_PRIM)
        mask, ids = item_mask(seg)
        fpfx = 'rt_' if getattr(self, 'leg', 1) == 2 else ''
        Image.fromarray(rgb[:, :, :3].astype(np.uint8)).save(os.path.join(own.out, f'{fpfx}side_rgb.png'))
        Image.fromarray((mask * 255).astype(np.uint8)).save(os.path.join(own.out, f'{fpfx}side_mask.png'))
        np.savez_compressed(os.path.join(own.out, f'{fpfx}side_capture.npz'), depth=depth.astype(np.float32), mask=mask,
                            K=np.array(cam.K()), R_world_optical=R_wo, t_world_optical=t_wo)
        cam.close()
        self.cam = None
        border = bool(mask[0, :].any() or mask[-1, :].any() or mask[:, 0].any() or mask[:, -1].any())
        if mask.sum() < 50:
            self.end(False, 'item_not_visible_side')
            return 'fail'
        Pw, _ = backproject(depth, cam, R_wo, t_wo, erode(mask, 1))
        s = (Pw[:, :2] - sd['c_w'][:2]) @ sd['rear_w'][:2]
        z = Pw[:, 2] - sd['zb_w']
        dz = 0.005
        H = float(np.percentile(z, 99.5))
        prof = []
        for z0 in np.arange(0.0, H, dz):
            sel = (z >= z0) & (z < z0 + dz)
            if sel.sum() < 15:
                continue
            lo, hi = np.percentile(s[sel], [2, 98])
            prof.append((z0 + dz / 2, float(lo), float(hi), float(hi - lo)))
        prof = np.array(prof)
        if len(prof) < 6:
            self.end(False, 'side_profile_too_small')
            return 'fail'
        zc, ext = prof[:, 0], prof[:, 3]
        # 목: 아래(받침/배터리)와 위(몸체) 양쪽에 더 넓은 층이 있는 층 중 가장 좁은 곳
        need = rule.get('min_wider', 0.02)
        neck = []
        for k in range(len(prof)):
            below, above = ext[zc < zc[k] - 0.01], ext[zc > zc[k] + 0.01]
            if len(below) and len(above) and below.max() > ext[k] + need and above.max() > ext[k] + need:
                neck.append(k)
        if not neck:
            self.metrics['side_profile'] = prof.round(4).tolist()
            self.end(False, 'side_no_handle_neck')
            return 'fail'
        runs, cur = [], [neck[0]]                     # 목 층이 가장 길게 이어진 구간 = 손잡이 (한 층 노이즈에 강함)
        for k in neck[1:]:
            if zc[k] - zc[cur[-1]] <= 1.5 * dz:
                cur.append(k)
            else:
                runs.append(cur)
                cur = [k]
        runs.append(cur)
        run = max(runs, key=len)
        self.metrics['side_neck_runs_z'] = [[round(float(zc[r[0]]), 4), round(float(zc[r[-1]]), 4)] for r in runs]
        z_h = float(np.mean(zc[run]))
        s_h = float(np.median((prof[run, 1] + prof[run, 2]) / 2))
        w_h = float(np.percentile(ext[run], 90))
        pw_c = sd['c_w'] + s_h * sd['rear_w']
        pw_c[2] = sd['zb_w'] + z_h
        self.metrics['side_perception'] = {'mask_pixels': int(mask.sum()), 'mask_ids': ids, 'mask_touches_image_border': border,
                                           'profile_z_lo_hi_ext': prof.round(4).tolist(), 'handle_band_z_m': [round(float(zc[run[0]]), 4), round(float(zc[run[-1]]), 4)],
                                           'handle_center_s_m': round(s_h, 4), 'handle_center_z_m': round(z_h, 4), 'handle_extent_m': round(w_h, 4)}
        self.save_side_plot(prof, run)
        if w_h > self.gm.open_gap - rule.get('open_margin', 0.02):       # 열린 손가락 사이에 들어가야 함
            self.end(False, 'side_handle_too_wide')
            return 'fail'
        aw, cws, q = sd['aw'], sd['cws'], sd['q']
        q, pw = self.side_pose(pw_c, aw, cws)
        offs = [-own.approach * aw + [0, 0, 0.10], -own.approach * aw, np.zeros(3), np.array([0, 0, own.lift])]
        poses = [bool(self.ik_ok(pw + np.asarray(o, float), q, rule.get('wrist_margin_deg', 15))) for o in offs]
        self.metrics['chosen'] = {'grasp_center_world': pw_c.round(4).tolist(), 'approach_world': aw.round(3).tolist(),
                                  'closing_world': cws.round(3).tolist(), 'ik_poses': poses}
        if not own.side_strict and not all(poses):
            self.end(False, 'side_grasp_ik_fail')
            return 'fail'
        if own.side_strict:                       # 옆 촬영으로 바뀐 최종 잡기점으로 잡기 · 놓기 경로를 다시 엄격 검사 (실패면 닿기 전에 중단 · 이유 보존)
            tp, tq, q_top = self._top_pose_q
            ab = self.side_above_p(pw, aw)
            gp = [(tp, tq), (ab, q), (pw - own.approach * aw, q), (pw, q), (pw + [0, 0, own.lift], q)]
            if own.side_via > 0:
                via = np.array([ab[0], ab[1], max(float(tp[2]), float(ab[2])) + own.side_via])
                gp = [(tp, tq), (via, tq), (via, q)] + gp[1:]
            if own.tray_mount == 'base':
                # [base] 최종 잡기점으로 바뀐 위 접근 자세도 관절 직선 재배향 (실행 s_above = goto_joint 같은 경로)
                prev_qa = self._q_end((getattr(self, '_side_joint', None) or {}).get('q_above'))
                qa_j, jtr = self.joint_reorient(q_top, ab, q, 'grasp_final_reorient', rule.get('wrist_margin_deg', 15), extra_seed=prev_qa)
                if qa_j is not None:
                    G = self.strict_chain(gp[1:], self._q_end(qa_j), 'grasp_final', rule.get('wrist_margin_deg', 15), env='all')
                    self._side_joint = dict(getattr(self, '_side_joint', None) or {}, q_above=qa_j)
                else:
                    G = {'label': 'grasp_final', 'ok': False, 'why': 'reorient_' + str(jtr[0]['why'] if jtr else 'no_ik')}
                G['reorient_trials'] = jtr
            else:
                G = self.strict_chain(gp, q_top, 'grasp_final', rule.get('wrist_margin_deg', 15))
            self.metrics['side_strict_final'] = {'grasp': {k: v for k, v in G.items() if not k.startswith('_')}}
            if not G['ok']:
                self.end(False, f'side_strict_grasp_{G["why"]}')
                return 'fail'
            self.grasp_world, self.z_bottom_world, self.side_dir, self._place = pw, sd['zb_w'], aw, None
            pl = self.place_tcp().copy()
            tr = np.array([pl[0], pl[1], max(pl[2] + own.approach, pw[2] + own.lift)])
            back = pl - own.approach * aw
            T = {'ok': True, 'why': 'deferred_to_plan_base_transfer'} if own.tray_mount == 'base' else self.strict_chain([(pw + [0, 0, own.lift], q), (tr, q), (pl, q), (back, q), (back + [0, 0, own.approach], q)],
                                  G['_q_end'], 'transfer_final', rule.get('wrist_margin_deg', 15))
            self.metrics['side_strict_final']['transfer'] = {k: v for k, v in T.items() if not k.startswith('_')}
            if not T['ok']:
                self.end(False, f'side_strict_transfer_{T["why"]}')
                return 'fail'
        self.side_dir = aw
        self.grasp_world, self.quat = pw, q
        self.z_bottom_world = sd['zb_w']
        self.metrics['grasp_tcp_world'] = pw.round(4).tolist()
        ip, iq = self.item_pose()                                           # [비교 전용] 물체 실제 포즈
        loc = rotm(iq).T @ (pw_c - ip)
        ref = own.profile.get('gt_handle_local')                            # 평가용 참값 (계획에는 안 씀)
        self.metrics['gt_comparison'] = {'grasp_center_item_local_m': loc.round(4).tolist(), 'gt_handle_local_m': ref,
                                         'err_m': round(float(np.linalg.norm(loc - np.array(ref))), 4) if ref else None}
        return 'done'

    def save_side_plot(self, prof, run):
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(figsize=(4, 4))
            ax.hlines(prof[:, 0], prof[:, 1], prof[:, 2], color='0.6', lw=3, label='silhouette per 5mm layer')
            ax.hlines(prof[run, 0], prof[run, 1], prof[run, 2], color='tab:red', lw=3, label='handle (neck)')
            ax.set_xlabel('rear-axis s [m]')
            ax.set_ylabel('height above bottom [m]')
            ax.set_aspect('equal')
            ax.legend(fontsize=7)
            fig.tight_layout()
            fpfx = 'rt_' if getattr(self, 'leg', 1) == 2 else ''
            fig.savefig(os.path.join(own.out, f'{fpfx}side_profile.png'), dpi=120)
            plt.close(fig)
        except Exception as exc:  # noqa: BLE001
            log(f'side plot 실패: {exc}')

    def template_grasp(self, Pi, info, rgb, mask, R_bo, t_bo, base, Rb):
        """모델 기준 고정 부위(설정표 template) 를 인식한 위치 · 방향에 붙인다. approach=side 면 수평 접근 자세."""
        tp = own.profile['template']
        c = np.array(info['centroid_xy'])
        u = np.array(info['axis_u'])
        su = (Pi[:, :2] - c) @ u
        top = Pi[:, 2]
        end_p, end_n = su > su.max() - 0.04, su < su.min() + 0.04       # 양 끝 4 cm (드릴: 앞 척 끝 15 cm · 뒤 끝 17 cm 높이)
        hi_pos = float(np.percentile(top[end_p], 90)) if end_p.any() else 0.0
        hi_neg = float(np.percentile(top[end_n], 90)) if end_n.any() else 0.0
        rear = u if (hi_pos >= hi_neg) == bool(tp.get('rear_is_higher', True)) else -u      # 뒤쪽(+) 방향
        s_r = (Pi[:, :2] - c) @ rear
        if 'handle_from_rear_end' in tp:                          # 위에서 확실히 보이는 뒤쪽 끝을 기준 (앞 끝 · 중앙은 원근 · 가림에 약함)
            p_xy = c + (float(np.percentile(s_r, 99)) - tp['handle_from_rear_end']) * rear
        else:
            mid = 0.5 * (s_r.max() + s_r.min())
            p_xy = c + (mid + tp['handle_along']) * rear
        z_c = info['z_bottom_used_m'] + tp['handle_height']
        p_b = np.array([p_xy[0], p_xy[1], z_c])
        # 월드: 닫힘 축 = 긴 축(앞뒤로 쥠) · 접근 = 수평으로 긴 축에 수직 · 로봇에서 멀어지는 쪽
        cw = np.r_[Rb[:2, :2] @ rear, 0.0]
        pw_c = base[0] + Rb @ p_b
        gm = self.gm
        side = own.profile.get('approach') == 'side'
        a0 = np.array([-cw[1], cw[0], 0.0])
        ur_xy = world_pose(self.m.base)[0][:2]
        if np.dot(a0[:2], pw_c[:2] - ur_xy) < 0:
            a0 = -a0                                              # 로봇에서 멀어지는 쪽을 먼저
        trials = []
        res = {'ok': False}
        for aw, cws in ((a0, cw), (a0, -cw), (-a0, cw), (-a0, -cw)) if side else ((a0, cw),):
            if side:
                B_t = np.stack([gm.app_ax, gm.close_ax, np.cross(gm.app_ax, gm.close_ax)], 1)
                B_w = np.stack([aw, cws, np.cross(aw, cws)], 1)
                q = gs.mat_to_quat(B_w @ B_t.T)
                pw = pw_c - aw * gm.pad_center_app                # 패드 중심이 손잡이 중심에 오도록
                offs = [-own.approach * aw + [0, 0, 0.10], -own.approach * aw, np.zeros(3), np.array([0, 0, own.lift])]
            else:
                q = self.target_from_base(p_b, z_c, Rb[:2, :2].T @ cw[:2])[1]
                pw = pw_c + np.array([0, 0, gm.contact_app])
                offs = [np.array([0, 0, own.approach]), np.zeros(3), np.array([0, 0, own.lift])]
            poses = [bool(self.ik_ok(pw + np.asarray(o, float), q)) for o in offs]
            res = {'ok': all(poses), 'poses': poses}
            trials.append({'approach_world': aw.round(3).tolist(), 'closing_world': cws.round(3).tolist(), 'ik_poses': poses})
            if res['ok']:
                break
        if side:
            self.side_dir = aw
        self.metrics['template_ik_trials'] = trials
        cand = {'template': tp, 'rear_axis_base': rear.round(4).tolist(), 'top_mean_z_pos_neg': [round(hi_pos, 4), round(hi_neg, 4)],
                'grasp_center_base': p_b.round(4).tolist(), 'approach_world': aw.round(3).tolist(), 'ik': res}
        self.metrics['chosen'] = cand
        self.save_overlay(rgb, mask, [], (cand, p_b, rear, z_c), R_bo, t_bo)
        if not res['ok']:
            self.end(False, 'template_ik_fail')
            return 'fail'
        self.grasp_world, self.quat = pw, q
        self.z_bottom_world = base[0][2] + info['z_bottom_used_m']
        self.metrics['grasp_tcp_world'] = pw.round(4).tolist()
        ip, iq = self.item_pose()
        loc = rotm(iq).T @ (pw_c - ip)
        self.metrics['gt_comparison'] = {'grasp_center_item_local_m': loc.round(4).tolist(),
                                         'template_target_local_m': [0.0, tp['handle_along'], tp['handle_height']],
                                         'err_m': round(float(np.linalg.norm(loc - np.array([0.0, tp['handle_along'], tp['handle_height']]))), 4)}
        return 'done'

    # ── [--edge-regrasp] 평면 → 가장자리로 밀기 → 걸친 끝 위아래 파지 ──
    def env_boxes(self):
        """정적 상자 (월드 중심 · 크기 · yaw): 받침(상판/표/양끝) · 트레이 바닥판/테두리 · 바닥. 장면 정의값이며 물체 포즈는 쓰지 않음."""
        if getattr(self, '_env_boxes', None) is None:
            bx = []
            for path, c, sz, yaw in ENV_BOXES:
                nm = path.split('/')[-1] if not path.startswith(TRAY_PATH) else 'tray_' + path.split('/')[-1]
                bx.append((nm, np.array(c), 0.5 * np.array(sz), yaw))
            bx.append(('floor', np.array([0.0, 0.0, -1.0]), np.array([1e3, 1e3, 1.0]), 0.0))
            self._env_boxes = bx
        return self._env_boxes

    def box_signed_dist(self, W, names):
        """월드 점들 → 각 상자까지 부호 거리 최소 (음수 = 상자 안 · 침투 깊이)."""
        best, bn = 9.0, None
        for nm, c, h, yaw in self.env_boxes():
            if names != 'all' and not any(x in nm for x in names):
                continue
            cy, sy = math.cos(yaw), math.sin(yaw)
            D = W - c
            P = np.c_[cy * D[:, 0] + sy * D[:, 1], -sy * D[:, 0] + cy * D[:, 1], D[:, 2]]
            q = np.abs(P) - h
            out = np.linalg.norm(np.maximum(q, 0.0), axis=1)
            d = np.where((q <= 0).all(1), q.max(1), out)
            if float(d.min()) < best:
                best, bn = float(d.min()), nm
        return best, bn

    def env_clear_q(self, q, names):
        """[계획] 관절각 q 의 FK 로 공구(열린 손가락 · 손목 D455) + 팔 링크 메쉬 정점 → 정적 상자 최소 거리."""
        ik = self.m.ik
        p0, Rt = ik.compute_forward_kinematics('tool0', np.asarray(q, float))
        sets = {'tool': np.asarray(p0) + self.msc.tool_in_t0 @ np.asarray(Rt).T}
        for a in tuple(self.msc.ARM) + tuple(getattr(self.msc, 'WRISTS', ())):
            if a in self.msc.local:
                pa, Ra = ik.compute_forward_kinematics(a.replace('ur_', '', 1), np.asarray(q, float))
                sets[a] = np.asarray(pa) + self.msc.local[a] @ np.asarray(Ra).T
        best, bb, bl = 9.0, None, None
        for ln, W in sets.items():
            d, b = self.box_signed_dist(W, names)
            if d < best:
                best, bb, bl = d, b, ln
        return best, bb, bl

    def free_edges(self):
        """상판 사각형 변을 1 cm 간격으로 보고 바깥 3 cm 가 비어 있는(다른 사각형 · 차체+0.10 m 밖) 연속 구간(≥ 0.10 m) → (이름, 바깥 법선 d, 오프셋 e = d·p, 구간)."""
        rects = [own.flat_rect[i:i + 4] for i in range(0, len(own.flat_rect), 4)]
        ch = (-0.469 - 0.10, 0.469 + 0.10, -0.398 - 0.10, 0.398 + 0.10)
        out = []
        for k, (f0, f1, l0, l1) in enumerate(rects):
            for nm, d, a, b in ((f'r{k}_fwd_max', (1, 0), (f1, l0), (f1, l1)), (f'r{k}_fwd_min', (-1, 0), (f0, l0), (f0, l1)),
                                (f'r{k}_left_max', (0, 1), (f0, l1), (f1, l1)), (f'r{k}_left_min', (0, -1), (f0, l0), (f1, l0))):
                d, a, b = np.array(d, float), np.array(a, float), np.array(b, float)
                n = max(2, int(np.linalg.norm(b - a) / 0.01) + 1)
                ts = np.linspace(0, 1, n)
                free = []
                for t in ts:
                    p = a + t * (b - a) + 0.03 * d
                    in_r = any(r[0] <= p[0] <= r[1] and r[2] <= p[1] <= r[3] for r in rects)
                    in_c = ch[0] <= p[0] <= ch[1] and ch[2] <= p[1] <= ch[3]
                    free.append(not in_r and not in_c)
                run = []
                for t, f in list(zip(ts, free)) + [(None, False)]:
                    if f:
                        run.append(t)
                    elif run:
                        pa, pb = a + run[0] * (b - a), a + run[-1] * (b - a)
                        if np.linalg.norm(pb - pa) >= 0.10:
                            out.append({'name': f'{nm}[{run[0]:.2f}-{run[-1]:.2f}]', 'd': d, 'e': float(d @ a), 'seg': (pa, pb)})
                        run = []
        return out

    def edge_perceive(self, Pi, info, base, Rb, R_wo, t_wo):
        """촬영마다: 긴 축 · 앞/뒤 끝 · 돌출 길이 · 점군 중심 여유를 재고, 더 밀지 · 쥘지를 정한다 (실제 물체 포즈 안 씀)."""
        k = getattr(self, '_edge_k', 0)
        self._edge_k = k + 1
        for f in ('wrist_rgb.png', 'wrist_mask.png', 'wrist_depth.png', 'wrist_capture.npz'):
            src = os.path.join(own.out, f)
            if os.path.exists(src):
                import shutil
                shutil.copyfile(src, os.path.join(own.out, f.replace('wrist_', f'edge{k}_wrist_')))
        tcp_now = self.tcp()[0]
        if k == 0:
            self._cam_off = t_wo - tcp_now
            self._obs_z0 = float(self._obs_p()[2])
        xy = Pi[:, :2]
        c = xy.mean(0)
        u = np.array(info['axis_u'], float)
        z_plate = float(info['z_support_m'] if info.get('z_support_m') is not None else info['z_bottom_used_m'])
        rec = {'k': k, 'n_points': int(len(Pi)), 'centroid_base': c.round(4).tolist(), 'axis_u': u.round(3).tolist(),
               'length_m': round(info['length_m'], 4), 'z_plate_base_m': round(z_plate, 4)}
        ed = getattr(self, '_edge', None)
        if ed is None:                                       # 처음: 긴 축이 법선과 나란한 비어 있는 변 중 밀 거리가 가장 짧은 것
            evals = []
            for E in self.free_edges():
                d = E['d']
                al = float(u @ d)
                dd = d if True else d
                lead = float((xy @ dd).max())
                need = E['e'] + own.edge_overhang - lead
                t = np.array([-d[1], d[0]])
                lat = xy @ t
                a, b = E['seg']
                lo_, hi_ = sorted((float(a @ t), float(b @ t)))
                lat_ok = lo_ + 0.03 <= lat.min() and lat.max() <= hi_ - 0.03
                com_after = E['e'] - (float(c @ d) + max(need, 0.0))
                ok = abs(al) >= 0.8 and lat_ok and com_after >= own.edge_com_margin and need > -0.5
                evals.append({'edge': E['name'], 'axis_dot_normal': round(al, 3), 'push_needed_m': round(need, 4),
                              'lateral_ok': bool(lat_ok), 'com_margin_after_m': round(com_after, 4), 'ok': bool(ok)})
                if ok and (ed is None or need < ed['need0']):
                    ed = dict(E, need0=need)
            rec['edge_candidates'] = evals
            if ed is None:
                self.metrics.setdefault('edge_plan', []).append(rec)
                self.end(False, 'edge_no_feasible_edge')
                return 'fail'
            self._edge = ed
            rec['edge_chosen'] = ed['name']
        d, e = ed['d'], ed['e']
        t = np.array([-d[1], d[0]])
        pd = xy @ d
        lead, rear = float(pd.max()), float(pd.min())
        overhang = lead - e
        com_m = e - float(c @ d)
        rec.update(edge=ed['name'], lead_overhang_m=round(overhang, 4), rear_to_edge_m=round(e - rear, 4),
                   centroid_inside_edge_m=round(com_m, 4), outside_point_frac=round(float((pd > e).mean()), 3))
        # 판정 전용: 실제 물체 기울기/높이 (재관측 시 지지 상태 확인 · 계획에 안 씀)
        ipw = self.item_pose()
        rec['gt_item_tilt_deg'] = round(math.degrees(math.acos(float(np.clip(q_rot(ipw[1], np.array([0, 0, 1.0]))[2], -1, 1)))), 2)
        rec['gt_item_z_above_rest_mm'] = round((float(ipw[0][2]) - self.rest_z) * 1000, 2)
        remain = e + own.edge_overhang - lead
        if com_m < own.edge_com_margin:
            rec['decision'] = 'stop_com_margin'
            self.metrics.setdefault('edge_plan', []).append(rec)
            self.end(False, 'edge_com_margin_violated')
            return 'fail'
        if remain > 0.01 and k < own.edge_max_push:
            push = remain * (own.edge_first_frac if k == 0 else 1.0)
            push = min(push, own.edge_seg_max, com_m - own.edge_com_margin)
            ok, why = self.edge_plan_push(xy, c, d, t, rear, push, z_plate, base, Rb, rec)
            self.metrics.setdefault('edge_plan', []).append(rec)
            if not ok:
                self.end(False, f'edge_push_{why}')
                return 'fail'
            return 'done'
        rec['decision'] = 'grasp'
        ok, why = self.edge_plan_grasp(Pi, d, t, e, lead, z_plate, base, Rb, rec)
        self.metrics.setdefault('edge_plan', []).append(rec)
        if not ok:
            self.end(False, f'edge_grasp_{why}')
            return 'fail'
        return 'done'

    def edge_plan_push(self, xy, c, d, t, rear, push, z_plate, base, Rb, rec):
        """뒤 끝을 점군 중심의 옆 위치에서 d 방향으로 push m 민다. 닫은 손가락(닫힘축 ⟂ d)을 상판 위 edge_push_height 에."""
        half = 0.5 * self.gm.pad_w + 0.01
        lat = float(c @ t)
        P0 = (rear - half - 0.025) * d + lat * t
        P1 = P0 + (0.025 + push) * d
        sw = getattr(self.gm, 'sweep', None)
        f_low = float(sw[-1][2]) if sw is not None else 0.20
        z_tcp_b = z_plate + f_low + own.edge_push_height
        _, q = self.target_from_base(P0, 0.0, t)
        w0 = base[0] + Rb @ np.array([P0[0], P0[1], z_tcp_b])
        w1 = base[0] + Rb @ np.array([P1[0], P1[1], z_tcp_b])
        up = np.array([0, 0, 0.10])
        tp, tq = self.tcp()
        ch = self.strict_chain([(tp, tq), (w0 + up, q), (w0, q), (w1, q), (w1 + up, q)], self.q_actual(), 'push', 15.0,
                               env=['tray', 'floor'])
        rec.update(decision='push', push_m=round(push, 4), push_start_base=P0.round(4).tolist(), push_end_base=P1.round(4).tolist(),
                   push_tcp_z_world=round(float(w0[2]), 4), finger_low_closed_m=round(f_low, 4),
                   push_chain={kk: (round(v, 4) if isinstance(v, float) else v) for kk, v in ch.items() if not kk.startswith('_')})
        if not ch['ok']:
            return False, ch['why']
        self._push = (w0, w1, q)
        # 다음 촬영: 예상 중심 위 (카메라 오프셋 · 높이는 첫 촬영과 같게)
        cp = c + push * d
        cw = base[0] + Rb @ np.array([cp[0], cp[1], 0.0])
        n = self._edge_k
        steps = [(f'push{n}_close', self.s_push_close), (f'push{n}_above', lambda: self.s_push_go(0)),
                 (f'push{n}_down', lambda: self.s_push_go(1)), (f'push{n}_move', lambda: self.s_push_go(2)),
                 (f'push{n}_up', lambda: self.s_push_go(3)), (f'reobserve{n}', self.s_reobserve), (f'recapture{n}', self.s_capture)]
        self._reobs_target = np.array([cw[0], cw[1], self._obs_z0 + self._cam_off[2]]) - self._cam_off
        self._reobs_target[2] = self._obs_z0
        self.steps[self.i + 1:self.i + 1] = steps
        return True, None

    def s_push_close(self):
        self.m.grip_hold = None
        return self.m.gripper(True)

    def s_push_go(self, ph):
        w0, w1, q = self._push
        up = np.array([0, 0, 0.10])
        tgt = [w0 + up, w0, w1, w1 + up][ph]
        if ph == 2:
            if self.t_step == 0.0:
                self._spd = self.m.cart_speed
                self.m.cart_speed = 0.05
            r = self.m.goto(tgt, q)
            if r == 'done':
                self.m.cart_speed = self._spd
            return r
        return self.m.goto(tgt, q)

    def s_reobserve(self):
        r = self.m.goto(self._reobs_target, self.gq0)
        if r == 'done':
            if self.t_step < 0.01 or not hasattr(self, '_ro_t') or self._ro_t[0] != self.i:
                self._ro_t = (self.i, self.sim_t)
            if self.sim_t - self._ro_t[1] < 0.6:
                return 'running'
            self._obs_target = self._reobs_target.copy()        # s_capture 가 같은 자세를 유지하도록
        return r

    def edge_plan_grasp(self, Pi, d, t, e, lead, z_plate, base, Rb, rec):
        """걸친 끝을 위아래로 쥘 TCP: 접근 = -d (수평 · 바깥에서 안쪽), 닫힘 = 수직. 손가락 끝(닫힘 호 포함)은 상판 옆면에서 edge_tip_clear 밖."""
        gm = self.gm
        sw = getattr(gm, 'sweep', None)
        xy = Pi[:, :2]
        pd = xy @ d
        zone = Pi[pd > e + 0.003]
        if len(zone) < 20:
            return False, 'overhang_not_visible'
        z_top = float(np.percentile(zone[:, 2], 90))
        th = z_top - z_plate
        if sw is not None:
            gaps = sw[:, 0][::-1]
            pad_low_th = float(np.interp(th, gaps, sw[:, 1][::-1]))
            f_low_th = float(np.interp(th, gaps, sw[:, 2][::-1]))
            f_low_open = float(sw[0][2])
        else:
            pad_low_th, f_low_th, f_low_open = gm.pad_app[1], gm.pad_app[1] + 0.01, gm.pad_app[1] + 0.01
        pad_len = gm.pad_app[1] - gm.pad_app[0]
        tip_app = max(f_low_th, f_low_open)
        tcp_d = e + own.edge_tip_clear + tip_app
        pin = tcp_d - pad_low_th                      # 패드 손끝쪽 가장자리 (d 좌표)
        pout = min(lead, pin + pad_len)
        overlap = pout - pin
        sel = Pi[(pd >= pin) & (pd <= pout)]
        rec.update(item_thickness_m=round(th, 4), pad_low_closed_at_th_m=round(pad_low_th, 4), finger_tip_app_m=round(tip_app, 4),
                   pad_len_m=round(pad_len, 4), pad_overlap_m=round(overlap, 4), tcp_d_minus_edge_m=round(tcp_d - e, 4))
        if overlap < own.edge_min_overlap or len(sel) < 10:
            return False, f'overlap_{overlap*1000:.0f}mm'
        lat = float(np.median(sel[:, :2] @ t))
        zc = 0.5 * (z_plate + float(np.percentile(sel[:, 2], 90)))
        tcp_b = tcp_d * d + lat * t
        tw = base[0] + Rb @ np.array([tcp_b[0], tcp_b[1], zc])
        dw = Rb @ np.array([d[0], d[1], 0.0])
        aw = -dw
        cxy_w = base[0] + Rb @ np.array([*xy.mean(0), 0.0])
        trials, best = [], None
        q_now = self.q_actual()
        tp, tq = self.tcp()
        allb = 'all'
        for cz in (1.0, -1.0):
            cws = np.array([0, 0, cz])
            q, _ = self.side_pose(tw, aw, cws)
            above = tw + own.approach * dw + [0, 0, 0.10]
            pre = tw + own.approach * dw
            G = self.strict_chain([(tp, tq), (above, q), (pre, q), (tw, q), (tw + [0, 0, own.lift], q)], q_now, 'edge_grasp', 15.0, env=allb)
            rr = {'closing_world_z': cz, 'grasp': {kk: (round(v, 4) if isinstance(v, float) else v) for kk, v in G.items() if not kk.startswith('_')}}
            T = None
            if G['ok'] and own.tray_mount == 'base':      # 베이스 트레이: 바닥 트레이 직선 운반 대신 plan_base_transfer(관절 swing) 가 검사
                T = {'label': 'edge_place_base', 'ok': True, 'why': 'deferred_to_plan_base_transfer'}
                rr['place'] = dict(T)
            elif G['ok']:
                sv = {kk: getattr(self, kk, None) for kk in ('grasp_world', 'z_bottom_world', 'side_dir', '_place', 'edge_item_off')}
                self.grasp_world, self.z_bottom_world, self.side_dir, self._place = tw, base[0][2] + z_plate, aw, None
                self.edge_item_off = cxy_w[:2] - tw[:2]
                mt = dict(self.metrics)
                pl = self.place_tcp().copy()
                self.metrics.clear(); self.metrics.update(mt)
                for kk, v in sv.items():
                    setattr(self, kk, v)
                lift_p = tw + [0, 0, own.lift]
                trp = np.array([pl[0], pl[1], max(pl[2] + own.approach, tw[2] + own.lift)])
                back = pl + own.approach * dw
                T = self.strict_chain([(lift_p, q), (trp, q), (pl, q), (back, q), (back + [0, 0, own.approach], q)], G['_q_end'],
                                      'edge_place_' + own.place_at, 15.0, env=allb)
                rr['place'] = {kk: (round(v, 4) if isinstance(v, float) else v) for kk, v in T.items() if not kk.startswith('_')}
                rr['place_tcp_world'] = pl.round(4).tolist()
            trials.append(rr)
            if G['ok']:
                score = (1 if T['ok'] else 0, min(G['min_clear_m'], G.get('env_min_m', 9.0)))
                if best is None or score > best[0]:
                    best = (score, q, cz, T)
        rec['grasp_trials'] = trials
        if best is None:
            return False, 'chain_' + str(trials[0]['grasp'].get('why'))
        _, q, cz, T = best
        self.grasp_world, self.quat, self.side_dir = tw, q, aw
        self.z_bottom_world = base[0][2] + z_plate
        self.edge_item_off = cxy_w[:2] - tw[:2]
        self._edge_place_check = T
        ipw = self.item_pose()                                   # 판정 전용 (제자리 놓기 비교 기준)
        self.metrics['edge_item_xy_before_grasp'] = np.round(ipw[0][:2], 5).tolist()
        self.metrics['grasp_tcp_world'] = tw.round(4).tolist()
        self.metrics['edge_grasp'] = {'tcp_base': [round(float(v), 4) for v in tcp_b] + [round(zc, 4)], 'closing_world_z': cz,
                                      'approach_world': aw.round(3).tolist(), 'place_chain_ok': T['ok'], 'place_chain_why': T.get('why')}
        return True, None

    def target_from_base(self, p_b, zc_b, cax_b):
        """base 좌표 파지 중심(패드 중심 높이) · 닫힘 축 → 월드 TCP 위치 · 자세."""
        base = world_pose(self.base_path)
        Rb = rotm(base[1])
        c0 = gs.closing_axis_world(self.rcfg, self.gq0)                     # 기본 자세 닫힘 축 (월드 xy)
        cw = Rb[:2, :2] @ np.asarray(cax_b, float)
        d = wrap(math.atan2(cw[1], cw[0]) - math.atan2(c0[1], c0[0]))
        if abs(d) > math.pi / 2:                                           # 닫힘 축은 ±π 대칭 → 손목 회전이 작은 쪽
            d = wrap(d + math.pi)
        q = q_mul(qz(d), self.gq0)
        pc = base[0] + Rb @ np.array([p_b[0], p_b[1], zc_b])
        # 패드 중심이 TCP 에서 손끝 방향으로 pad_center_app 만큼 떨어져 있다 → TCP 를 그만큼 위로
        pw = pc + np.array([0, 0, self.gm.contact_app])
        return pw, q

    def ik_sol(self, p, q, seed):
        tool_q = q_mul(q, q_inv(self.m.tcp_rotation))
        tool_p = p - q_rot(tool_q, self.m.tcp_offset)
        sol, ok = self.m.ik.compute_inverse_kinematics('tool0', tool_p, tool_q, warm_start=np.asarray(seed, float),
                                                       position_tolerance=0.001, orientation_tolerance=0.01)
        return np.asarray(sol, float), bool(ok)

    def strict_chain(self, poses, seed, label, wrist_margin_deg=15.0, env=None, carry=None, carry_thr=None):
        """[계획 필터] 직선 경로(TCP 위치 선형 · 자세 slerp)를 ~1.5 cm 로 쪼개 이전 해를 시드로 IK 를 이어 풀고,
        각 샘플에서 관절 한계 · 손목2 여유 · 자기충돌 구(그리퍼+손목 카메라+팔) · 차체 상자 여유 · 관절 점프를 검사."""
        base_ur = world_pose(self.m.base)
        self.m.ik.set_robot_base_pose(*base_ur)
        base = world_pose(self.base_path)
        q_prev = np.asarray(seed, float)
        res = {'label': label, 'ok': True, 'why': None, 'min_clear_m': 9.0, 'pair': None, 'tool_cam_min_m': 9.0,
               'dq_max_deg': 0.0, 'wrist2_min_abs_sin': 1.0, 'elbow_min_m': 9.0, 'n': 0}
        cur = None
        for si, (p1, q1) in enumerate(poses):
            res['seg'] = si                        # 실패 시 어느 구간(0 = 시작 자세, i = poses[i-1]→poses[i])
            p1 = np.asarray(p1, float)
            if cur is None:
                segs = [(p1, q1)]
            else:
                p0, q0 = cur
                n = max(1, int(math.ceil(np.linalg.norm(p1 - p0) / 0.015)))
                segs = [(p0 + (p1 - p0) * (k / n), gs.slerp(q0, q1, k / n)) for k in range(1, n + 1)]
            for (pp, qq) in segs:
                sol, ok = self.ik_sol(pp, qq, q_prev)
                res['n'] += 1
                if not ok:
                    res.update(ok=False, why='ik_fail')
                    return res
                if not self.m._within_limits(self.m.arm, sol):
                    res.update(ok=False, why='joint_limit')
                    return res
                dq = float(np.degrees(np.abs(sol - q_prev).max())) if cur is not None else 0.0
                res['dq_max_deg'] = max(res['dq_max_deg'], round(dq, 2))
                w = abs(math.sin(float(sol[4])))
                res['wrist2_min_abs_sin'] = round(min(res['wrist2_min_abs_sin'], w), 3)
                c = self.sc.clearance(sol, base)
                if c['min_clear_m'] < res['min_clear_m']:
                    res['min_clear_m'], res['pair'] = c['min_clear_m'], c['pair']
                if c.get('tool_cam_vs_arm_m') is not None:
                    res['tool_cam_min_m'] = min(res['tool_cam_min_m'], c['tool_cam_vs_arm_m'])
                res['elbow_min_m'] = min(res['elbow_min_m'], c['elbow_above_mid_m'])
                if cur is not None and dq > own.strict_dq_deg:
                    res.update(ok=False, why='joint_jump')
                    return res
                if w < math.sin(math.radians(wrist_margin_deg)):
                    res.update(ok=False, why='wrist_singular')
                    return res
                if own.strict_mesh and getattr(self, 'msc', None) is not None:
                    md, mp = self.msc.clearance_q(self.m.ik, sol) if not self.convex_replaces_kdtree() else (9.0, 'replaced_by_convex')
                    res['mesh_min_m'] = round(min(res.get('mesh_min_m', 9.0), md), 4)
                    if md < res.get('_mesh_seen', 9.0):
                        res['_mesh_seen'] = md
                        res['mesh_pair'] = mp
                    # 공구-팔은 실제 메쉬 거리, 팔-팔(비공구)·차체는 구 근사 ≥ 0 으로 판정
                    if md < own.strict_clear:
                        res.update(ok=False, why='mesh_tool_arm_clear')
                        return res
                    if (c.get('nontool_min_m') is not None and c['nontool_min_m'] < 0) or c['base_clear_m'] < 0:
                        res.update(ok=False, why='sphere_arm_or_base_clear')
                        return res
                elif c['min_clear_m'] < own.strict_clear:
                    res.update(ok=False, why='self_or_base_clear')
                    return res
                if c['elbow_above_mid_m'] <= 0:
                    res.update(ok=False, why='elbow_down')
                    return res
                if env is not None:
                    ed, eb, el = self.env_clear_q(sol, env)
                    if ed < res.get('env_min_m', 9.0):
                        res.update(env_min_m=round(ed, 4), env_box=eb, env_link=el)
                    if ed < own.edge_env_clear:
                        res.update(ok=False, why=f'env_clear:{el}-{eb}')
                        return res
                why = self.extra_checks(sol, res, carry, carry_thr)
                if why:
                    res.update(ok=False, why=why)
                    return res
                q_prev = sol
            cur = (p1, q1)
        res['q_end_deg'] = np.degrees(q_prev).round(1).tolist()
        res['_q_end'] = q_prev
        return res

    def extra_checks(self, sol, res, carry=None, carry_thr=None):
        """[베이스 트레이 추가 검사 · 기존 정책과 병행] (1) convex_clearance 공구-팔 볼록 충돌체 하한 (wrist1/2 · 카메라 하우징 · 브래킷 포함)
        (2) 잡은 물체(인식 점군 프리즘 · tool0 고정 가정) 대 정적 상자(트레이 · 받침 · 차체 · UR 받침 · 바닥) + 팔/손목 메쉬."""
        wc = getattr(self, 'wcl', None)
        if wc is not None:
            d, pair = wc.clearance_q(self.m.ik, np.asarray(sol, float), max(own.convex_clear, 0.05))
            if d < res.get('convex_min_m', 9.0):
                res['convex_min_m'] = round(float(d), 4)
                res['convex_pair'] = [p.split('/')[-3] + '/' + p.split('/')[-1] if p.count('/') >= 3 else p for p in pair] if pair else None
            if d < own.convex_clear:
                return 'convex_tool_arm_clear'
        if carry is not None:
            thr = own.carry_clear if carry_thr is None else carry_thr
            cd, cb = self.carry_clear_q(sol, carry)
            if cd < res.get('carry_min_m', 9.0):
                res['carry_min_m'], res['carry_box'] = round(float(cd), 4), cb
            if cd < thr:
                return f'carry_clear:item-{cb}'
        return None

    def convex_replaces_kdtree(self):
        """[베이스 트레이] WristClearance(볼록 충돌체 GJK · wrist1/2 · 하우징 · 브래킷)가 있으면 같은 목적의 legacy 정점 KDTree 공구-팔 검사는 생략."""
        return own.tray_mount == 'base' and getattr(self, 'wcl', None) is not None

    def carry_clear_q(self, q, rel):
        """잡은 물체 점(tool0 좌표) → 관절각 q 의 월드 점 → 정적 상자 + 계획 전용 상자 + 팔/손목 메쉬 최소 거리."""
        ik = self.m.ik
        p0, R0 = ik.compute_forward_kinematics('tool0', np.asarray(q, float))
        W = np.asarray(p0) + rel @ np.asarray(R0).T
        best, bn = self.box_signed_dist(W, 'all')
        for nm, c, h, yaw in PLAN_ONLY_BOXES:
            cy, sy = math.cos(yaw), math.sin(yaw)
            D = W - c
            P = np.c_[cy * D[:, 0] + sy * D[:, 1], -sy * D[:, 0] + cy * D[:, 1], D[:, 2]]
            qq = np.abs(P) - h
            d = np.where((qq <= 0).all(1), qq.max(1), np.linalg.norm(np.maximum(qq, 0.0), axis=1))
            if float(d.min()) < best:
                best, bn = float(d.min()), nm
        msc = getattr(self, 'msc', None)
        if msc is not None:
            from scipy.spatial import cKDTree
            if not hasattr(self, '_carry_trees'):
                self._carry_trees = {a: cKDTree(msc.local[a]) for a in tuple(msc.ARM) + tuple(msc.WRISTS) if a in msc.local}
            for a, tree in self._carry_trees.items():
                if a == 'ur_wrist_3_link':          # 공구 플랜지 바로 뒤 · 물체와 사이에 그리퍼가 있음 (구 모델로 따로)
                    continue
                pa, Ra = ik.compute_forward_kinematics(a.replace('ur_', '', 1), np.asarray(q, float))
                dd, _ = tree.query((W - np.asarray(pa)) @ np.asarray(Ra))
                if float(dd.min()) < best:
                    best, bn = float(dd.min()), a
        return best, bn

    def carried_points(self, q_grasp):
        """[계획 · 인식만] 위 촬영 물체 점군 + 그 점들을 인식한 물체 바닥 높이로 내린 점 (프리즘 근사) → 계획 파지 자세의 tool0 좌표."""
        P = getattr(self, '_Pi_world', None)
        if P is None or not len(P):
            return None
        zb = float(getattr(self, 'z_bottom_world', P[:, 2].min()))
        P2 = P.copy()
        P2[:, 2] = zb
        A = np.vstack([P, P2])
        if len(A) > 2000:
            A = A[np.random.default_rng(2).choice(len(A), 2000, replace=False)]
        p0, R0 = self.m.ik.compute_forward_kinematics('tool0', np.asarray(q_grasp, float))
        return (A - np.asarray(p0)) @ np.asarray(R0)

    def joint_chain(self, q0, q1, label, wrist_margin_deg=10.0, carry=None, carry_thr=None, step_deg=1.0):
        """[계획 필터] 관절 공간 직선(실행 = min-jerk 같은 경로) q0→q1 을 최대 관절 변화 step_deg 마다 샘플:
        관절 한계 · 손목2 · 구(자기/차체) · 공구-팔 메쉬 · 팔꿈치 · 환경 상자(트레이 포함) · convex 공구-팔 · 잡은 물체."""
        base = world_pose(self.base_path)
        self.m.ik.set_robot_base_pose(*world_pose(self.m.base))
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        n = max(1, int(math.ceil(float(np.degrees(np.abs(q1 - q0).max())) / step_deg)))
        res = {'label': label, 'ok': True, 'why': None, 'min_clear_m': 9.0, 'pair': None, 'n': n + 1,
               'travel_deg': round(float(np.degrees(np.abs(q1 - q0).max())), 1), 'wrist2_min_abs_sin': 1.0, 'elbow_min_m': 9.0}
        for k in range(n + 1):
            sol = q0 + (q1 - q0) * (k / n)
            res['at'] = round(k / n, 3)
            if not self.m._within_limits(self.m.arm, sol):
                res.update(ok=False, why='joint_limit')
                return res
            w = abs(math.sin(float(sol[4])))
            res['wrist2_min_abs_sin'] = round(min(res['wrist2_min_abs_sin'], w), 3)
            if w < math.sin(math.radians(wrist_margin_deg)):
                res.update(ok=False, why='wrist_singular')
                return res
            c = self.sc.clearance(sol, base)
            if c['min_clear_m'] < res['min_clear_m']:
                res['min_clear_m'], res['pair'] = c['min_clear_m'], c['pair']
            res['elbow_min_m'] = min(res['elbow_min_m'], c['elbow_above_mid_m'])
            if getattr(self, 'msc', None) is not None:
                md, mp = self.msc.clearance_q(self.m.ik, sol) if not self.convex_replaces_kdtree() else (9.0, 'replaced_by_convex')
                if md < res.get('mesh_min_m', 9.0):
                    res['mesh_min_m'], res['mesh_pair'] = round(md, 4), mp
                if md < own.strict_clear:
                    res.update(ok=False, why='mesh_tool_arm_clear')
                    return res
                if (c.get('nontool_min_m') is not None and c['nontool_min_m'] < 0) or c['base_clear_m'] < 0:
                    res.update(ok=False, why='sphere_arm_or_base_clear')
                    return res
            elif c['min_clear_m'] < own.strict_clear:
                res.update(ok=False, why='self_or_base_clear')
                return res
            if c['elbow_above_mid_m'] <= 0:
                res.update(ok=False, why='elbow_down')
                return res
            ed, eb, el = self.env_clear_q(sol, 'all')
            if ed < res.get('env_min_m', 9.0):
                res.update(env_min_m=round(ed, 4), env_box=eb, env_link=el)
            if ed < own.edge_env_clear:
                res.update(ok=False, why=f'env_clear:{el}-{eb}')
                return res
            why = self.extra_checks(sol, res, carry, carry_thr)
            if why:
                res.update(ok=False, why=why)
                return res
        res['q_end_deg'] = np.degrees(q1).round(1).tolist()
        res['_q_end'] = q1
        return res

    def endpoint_check(self, poses, seed):
        """[계획 진단] 경로 없이 각 끝 자세만: 앞 끝 자세 해를 시드로 IK → 한계 · 손목2 · 자기충돌(카메라 포함) 여유."""
        self.m.ik.set_robot_base_pose(*world_pose(self.m.base))
        base = world_pose(self.base_path)
        out, q_prev = [], np.asarray(seed, float)
        for (p, q) in poses:
            sol, ok = self.ik_sol(np.asarray(p, float), q, q_prev)
            if not ok:
                out.append({'ik': False})
                continue
            c = self.sc.clearance(sol, base)
            md = self.msc.clearance_q(self.m.ik, sol) if getattr(self, 'msc', None) is not None else (None, None)
            out.append({'ik': True, 'limits': bool(self.m._within_limits(self.m.arm, sol)), 'min_clear_m': c['min_clear_m'], 'pair': c['pair'],
                        'mesh_tool_arm_m': None if md[0] is None else round(md[0], 4), 'mesh_pair': md[1],
                        'nontool_min_m': c.get('nontool_min_m'), 'base_clear_m': c['base_clear_m'],
                        'tool_cam_m': c.get('tool_cam_vs_arm_m'), 'wrist2_deg': c['wrist2_deg'], 'elbow_m': c['elbow_above_mid_m'],
                        'q_deg': c['q_deg']})
            q_prev = sol
        return out

    def ik_ok(self, p, q, wrist_margin_deg=0.0):
        try:
            base = world_pose(self.m.base)
            self.m.ik.set_robot_base_pose(*base)
            tool_q = q_mul(q, q_inv(self.m.tcp_rotation))
            tool_p = p - q_rot(tool_q, self.m.tcp_offset)
            import arm_motion as am
            Rb_ur = rotm(base[1])
            d_loc = Rb_ur.T @ (np.asarray(p, float) - base[0])
            pan_est = math.atan2(float(d_loc[1]), float(d_loc[0]))
            seeds = [self.q_actual(), am._GRASP_SEED]
            for dp in (0.0, math.pi / 2, -math.pi / 2, math.pi):
                sd = self.home_q.copy()
                sd[0] = wrap(pan_est + dp)
                seeds.append(sd)
            for ws in seeds:
                if not self.m._within_limits(self.m.arm, ws):
                    continue
                sol, ok = self.m.ik.compute_inverse_kinematics('tool0', tool_p, tool_q, warm_start=ws,
                                                               position_tolerance=0.001, orientation_tolerance=0.01)
                if not (ok and self.m._within_limits(self.m.arm, np.asarray(sol))):
                    continue
                if wrist_margin_deg > 0 and abs(math.sin(float(sol[4]))) < math.sin(math.radians(wrist_margin_deg)):
                    continue                  # 손목 특이점(wrist_2 ≈ 0/180°) 근처 제외
                return True
            return False
        except Exception as exc:  # noqa: BLE001
            log(f'ik 검사 오류: {exc}')
            return False

    def compare_gt(self, pw, cax_b, Rb, base, info):
        """[판정 · 비교 전용] 실제 물체 포즈 기준 인식 오차."""
        ip, iq = self.item_pose()
        Ri = rotm(iq)
        # [비교 전용] 인식 받침면 높이 오차 (월드 = base z + base 좌표 z · 차체 수평 가정)
        psurf = self.pick_surface_z()
        self.metrics['support_z_err_m'] = {k: (round(float(base[0][2] + info[k] - psurf), 4) if info.get(k) is not None else None)
                                           for k in ('z_support_m', 'z_support_far_m', 'z_bottom_used_m')}
        loc = Ri.T @ (pw - np.array([0, 0, self.gm.contact_app]) - ip)
        c_w = base[0][:2] + Rb[:2, :2] @ np.array(info['centroid_xy'])
        u_w = Rb[:2, :2] @ np.array(info['axis_u'])
        gt_x = Ri[:2, 0] / max(1e-9, np.linalg.norm(Ri[:2, 0]))
        ang = math.degrees(math.acos(min(1.0, abs(float(np.dot(u_w, gt_x))))))
        cw = Rb[:2, :2] @ np.asarray(cax_b, float)
        gt_y = Ri[:2, 1] / max(1e-9, np.linalg.norm(Ri[:2, 1]))
        out_c = math.degrees(math.acos(min(1.0, abs(float(np.dot(cw / np.linalg.norm(cw), gt_y))))))
        out = {'grasp_center_item_local_m': loc.round(4).tolist(), 'pca_axis_vs_item_x_deg': round(ang, 2),
               'closing_axis_vs_item_y_deg': round(out_c, 2),
               'centroid_vs_item_origin_xy_m': round(float(np.linalg.norm(c_w - ip[:2])), 4)}
        if own.item == 'spanner':
            out['grasp_vs_fixed_ref_local_m'] = (loc - np.array(SPANNER_REF)).round(4).tolist()
        if getattr(self, 'gt_com_local', None) is not None:
            # 추정 질량중심(주축 위 s_com) 을 월드로 → 물체 로컬에서 실제 COM 과 비교
            s_w = c_w + float(info.get('s_com_m', 0.0)) * u_w
            com_est_loc = Ri.T @ (np.array([s_w[0], s_w[1], ip[2]]) - ip)
            out['com_est_local_xy_m'] = com_est_loc[:2].round(4).tolist()
            out['com_est_err_xy_m'] = round(float(np.linalg.norm(com_est_loc[:2] - self.gt_com_local[:2])), 4)
            out['grasp_to_gt_com_xy_m'] = round(float(np.linalg.norm(loc[:2] - self.gt_com_local[:2])), 4)
        self.metrics['gt_comparison'] = out

    def save_overlay(self, rgb, mask, cands, chosen, R_bo, t_bo):
        try:
            from PIL import Image, ImageDraw
            im = Image.fromarray(rgb[:, :, :3].astype(np.uint8)).convert('RGB')
            ov = np.asarray(im).copy()
            ov[mask] = (0.5 * ov[mask] + 0.5 * np.array([0, 255, 0])).astype(np.uint8)
            im = Image.fromarray(ov)
            dr = ImageDraw.Draw(im)
            R_ob, t_ob = R_bo.T, -R_bo.T @ t_bo

            def proj(pb):
                po = R_ob @ pb + t_ob
                return (self_cam_fx * po[0] / po[2] + self_cam_cx, self_cam_fx * po[1] / po[2] + self_cam_cy)
            cam = self.metrics['camera']['K']
            self_cam_fx, self_cam_cx, self_cam_cy = cam[0][0], cam[0][2], cam[1][2]
            for c in cands:
                x, y = proj(np.array([c['xy_base'][0], c['xy_base'][1], c['z_top_m']]))
                col = (255, 60, 60) if c['reject'] else (255, 255, 0)
                dr.ellipse([x - 2, y - 2, x + 2, y + 2], outline=col)
            if chosen:
                cand, p, cax, zc = chosen
                a = proj(np.array([p[0] - 0.04 * cax[0], p[1] - 0.04 * cax[1], zc]))
                b = proj(np.array([p[0] + 0.04 * cax[0], p[1] + 0.04 * cax[1], zc]))
                dr.line([a, b], fill=(0, 128, 255), width=3)
            fpfx = 'rt_' if getattr(self, 'leg', 1) == 2 else ''
            im.save(os.path.join(own.out, f'{fpfx}wrist_overlay.png'))
        except Exception as exc:  # noqa: BLE001
            self.metrics['overlay_error'] = f'{type(exc).__name__}: {exc}'

    def s_fixed(self):
        """baseline: 인식 없이 고정 파지점 · 기본 방향 (물체가 기본 배치일 때 검증된 손잡이 지점과 같은 곳)."""
        # 고정점 = 배치 시점(물리 시작 전) 차체 기준 앞 0.63 · 왼쪽 0.44 의 월드 점 (기본 배치에서 검증된 손잡이 지점과 일치)
        # 높이 = 검증 run(final2-front) 의 손잡이 안착 높이 0.1075 = 받침 0.10 + 0.0075
        z = own.support_height + 0.0075 if own.item == 'spanner' else own.support_height + 0.02
        xy = self.pi['nominal_fixed_xy']
        self.grasp_world = np.array([xy[0], xy[1], z])
        self.quat = self.gq0
        self.z_bottom_world = own.support_height
        self.metrics['grasp_tcp_world'] = self.grasp_world.round(4).tolist()
        ip, iq = self.item_pose()
        self.metrics['gt_comparison'] = {'grasp_center_item_local_m': (rotm(iq).T @ (self.grasp_world - ip)).round(4).tolist()}
        return 'done'

    def s_view_back(self):
        """옆 촬영 뒤 위 촬영 자세로 복귀 (기울인 자세에서 바로 접근하면 국소 IK 가 막힘)."""
        if own.obs_joint and hasattr(self, '_top_pose_q'):
            return self.goto_joint(self._top_pose_q[2], 'observe')
        r = self.goto_q(self._top_obs, self.gq0)
        if self.t_step > 6.0 and not getattr(self, '_vb_dbg', False):
            self._vb_dbg = True
            tp, tq = self.tcp()
            ang = math.degrees(2 * math.acos(min(1.0, abs(float(np.dot(tq, self.gq0))))))
            log(f'view_back 디버그: tcp={np.round(tp,4)} 목표={np.round(self._top_obs,4)} 자세오차={ang:.1f}° '
                f'관절={np.round(np.degrees(self.m._current_cmd()),1)} fallbacks={getattr(self.m, "ik_fallbacks", None)}')
        return r

    def goto_q(self, p, q):
        return self.m.goto(p, q)

    # ── [--tray-mount base] 차체 위 트레이로 회전 운반 ──
    def plan_base_transfer(self):
        """[계획 · 실행 전] 접근(above/pre/down/lift) → 위로(raise) → 관절 공간 회전(swing) → 내리기(lower) → 퇴각(retreat/up) → 홈(swing_back)
        전 구간을 연속 IK / 관절 직선 샘플로 검사 (구 · 볼록 공구-팔 · 환경 상자: 실제로 붙인 트레이 · 받침 · 바닥 · 차체 + 잡은 물체 점군).
        물체 형상은 인식 점군만 쓴다. 놓는 방향은 물체 긴 축을 트레이 긴 축에 맞추는 yaw 를 먼저 시도."""
        import arm_motion as am
        t0w = time.monotonic()
        tp, tq = self.tcp()
        q_now = self.q_actual()
        pg, q = np.asarray(self.grasp_world, float), self.quat
        side = getattr(self, 'side_dir', None)
        if side is not None:
            appr = [(self.side_above_p(pg, side), q), (pg - own.approach * side, q), (pg, q), (pg + [0, 0, own.lift], q)]
        else:
            appr = [(pg + [0, 0, own.approach], q), (pg, q), (pg + [0, 0, own.lift], q)]
        out = {'t_plan_s': None, 'candidates': []}
        self._top_grasp_q_above = None
        sj = getattr(self, '_side_joint', None)
        if side is not None and sj and sj.get('q_above') is not None:      # 옆 잡기: 위 자세까지는 관절 직선(또는 홈 경유 · side_strict 가 검사 · 실행 동일)
            J0 = self.joint_chain_seq(q_now, sj['q_above'], 'base_grasp_reorient')
            G = self.strict_chain(appr, self._q_end(sj['q_above']), 'base_grasp', 15.0, env='all') if J0['ok'] else J0
            G['reorient'] = {k: v for k, v in J0.items() if not k.startswith('_')}
        else:
            G = self.strict_chain([(tp, tq)] + appr, q_now, 'base_grasp', 15.0, env='all')
            if not G['ok']:
                # 관찰 자세와 파지 yaw 차이가 클 때(특히 트레이 위 파지): above 까지는 관절 직선 재배향 후 수직 접근
                qa_top, jtr_top = self.joint_reorient(q_now, appr[0][0], q, 'base_grasp_reorient', 15.0)
                if qa_top is not None:
                    G2 = self.strict_chain(appr, self._q_end(qa_top), 'base_grasp', 15.0, env='all')
                    G2['reorient_trials'] = jtr_top
                    if G2['ok']:
                        G = G2
                        self._top_grasp_q_above = qa_top
        out['grasp'] = {k: v for k, v in G.items() if not k.startswith('_')}
        if not G['ok']:
            return self._bt_fail(out, 'grasp_' + str(G['why']), t0w)
        q_lift = G['_q_end']
        sol_g, okg = self.ik_sol(pg, q, q_lift)
        rel = self.carried_points(sol_g if okg else q_lift)
        out['carried_points'] = 0 if rel is None else int(len(rel))
        dest_surf = self.place_surface_z()
        b_est = max(0.0, float(pg[2] - getattr(self, 'z_bottom_world', pg[2])))
        low_est = float(getattr(self, 'pad_low_closed', self.gm.pad_app[1]))
        pl_z_est = dest_surf + max(b_est + own.release_drop, low_est + own.pad_clear)
        carry_z = max(own.tray_top + own.carry_height, float(getattr(self, 'z_bottom_world', 0.0)) + 0.10,
                      pl_z_est + max(0.10, own.approach))
        lift_p = pg + [0, 0, own.lift]
        raise_p = np.array([lift_p[0], lift_p[1], max(lift_p[2], carry_z)])
        R = self.strict_chain([(lift_p, q), (raise_p, q)], q_lift, 'raise', 15.0, env='all', carry=rel)
        out['raise'] = {k: v for k, v in R.items() if not k.startswith('_')}
        if not R['ok']:
            return self._bt_fail(out, 'raise_' + str(R['why']), t0w)
        q_raise = R['_q_end']
        # 놓는 yaw 후보: 트레이 놓기는 트레이 긴 축 정렬, 작업대 놓기는 차체 정면/측면 축 정렬 + 0/±90/180
        pinfo = self.metrics.get('perception', {})
        base = world_pose(self.base_path)
        Rb = rotm(base[1])
        tyaw = yaw_of(yaw_quat(base[1])) if self.place_target == 'support' else math.radians(self.pi['tray_yaw_deg'])
        if self.place_target == 'support':
            ref_ax = tyaw + math.pi / 2
        else:
            ref_ax = math.atan2(math.cos(tyaw), -math.sin(tyaw)) if self.pi['tray_size'][1] >= self.pi['tray_size'][0] else tyaw
        cands = []
        if side is not None:
            cands += [-math.pi / 2, math.pi / 2] if self.place_target == 'support' else [math.pi / 2, -math.pi / 2]
        if pinfo.get('axis_u') is not None:
            u = Rb[:2, :2] @ np.array(pinfo['axis_u'][:2], float)
            a = wrap(ref_ax - math.atan2(u[1], u[0]))
            for ca in (a, wrap(a + math.pi)):
                if all(abs(wrap(ca - c)) > math.radians(5) for c in cands):
                    cands.append(ca)
        for a in (0.0, math.pi / 2, -math.pi / 2, math.pi):
            if all(abs(wrap(a - c)) > math.radians(5) for c in cands):
                cands.append(a)
        urb = world_pose(self.m.base)
        best = None
        shifts = self.place_shifts(pg, cands, tyaw, urb)
        out['place_shifts'] = [{'dpsi_deg': round(math.degrees(a), 1), 'shift_xy_m': np.round(sh, 4).tolist(), 'tag': tg} for a, sh, tg in shifts]
        via_keys = set()
        for dpsi, shift, stag, use_via in [x + (False,) for x in shifts] + [x + (True,) for x in shifts]:   # 1단계 경유 없이 전 후보 → 2단계 경유 탐색
            if best is not None:
                break
            if time.monotonic() - t0w > own.plan_budget:
                out['stopped'] = 'plan_budget'
                break
            log(f"경로 계획 중 (화면 정지 정상): 놓는 yaw {math.degrees(dpsi):.1f}° · {stag} · {'경유' if use_via else '직접'} · 경과 {time.monotonic() - t0w:.0f}/{own.plan_budget:.0f} s")
            vkey = (round(dpsi, 4), round(float(shift[0]), 4), round(float(shift[1]), 4))
            if use_via and vkey not in via_keys:
                continue                                 # 1단계에서 경유로 피할 수 있는 실패(at<0.7)가 없던 후보
            qp = q_mul(qz(dpsi), q)
            sd = None if side is None else np.array([*gs.yaw_rot_xy(dpsi, side[:2]), side[2]])
            # 물체 footprint 중심 (인식 점군 · 트레이 축 bbox 중심) 의 TCP 기준 수평 오프셋을 dpsi 만큼 돌린 값
            off = None
            if getattr(self, '_Pi_world', None) is not None:
                dxy = self._Pi_world[:, :2] - pg[:2]
                dxy = np.array([gs.yaw_rot_xy(dpsi, v) for v in dxy])
                lt = np.array([gs.yaw_rot_xy(-tyaw, v) for v in dxy])            # 트레이 축
                ctr = 0.5 * (lt.min(0) + lt.max(0))
                off = np.asarray(gs.yaw_rot_xy(tyaw, ctr), float)
            if off is not None:
                off = off - shift                      # 트레이 안 놓는 위치 이동 (footprint 가 내벽 안 margin 이내인 것만 후보)
            self._place_item_off = off
            sv = (getattr(self, 'side_dir', None), getattr(self, '_place', None))
            mt = dict(self.metrics)
            self.side_dir, self._place = sd, None
            pl = self.place_tcp().copy()
            self.metrics.clear(); self.metrics.update(mt)
            self.side_dir, self._place = sv
            above_p = np.array([pl[0], pl[1], carry_z])
            rec = {'dpsi_deg': round(math.degrees(dpsi), 1), 'shift_xy_m': np.round(shift, 4).tolist(), 'shift_tag': stag, 'pass': 'via' if use_via else 'direct', 'place_tcp': pl.round(4).tolist(),
                   'item_off_xy_m': None if off is None else np.round(off, 4).tolist()}
            # 회전 시드: 어깨 pan 을 목표 방향으로 (±2π 대안) · wrist3 ±dpsi
            d_now = raise_p[:2] - urb[0][:2]
            d_tgt = above_p[:2] - urb[0][:2]
            dpan = wrap(math.atan2(d_tgt[1], d_tgt[0]) - math.atan2(d_now[1], d_now[0]))
            sols = []
            for pan in (dpan, dpan + 2 * math.pi, dpan - 2 * math.pi):
                for w3 in (dpsi, -dpsi, 0.0):
                    for w1 in (0.0, math.pi / 2, -math.pi / 2):          # 손목1 ±90° 시드: 손목2 부호 유지 해 찾기
                        sd_ = q_raise.copy()
                        sd_[0] += pan
                        sd_[5] += w3
                        sd_[3] += w1
                        if not self.m._within_limits(self.m.arm, sd_):
                            continue
                        sol, ok = self.ik_sol(above_p, qp, sd_)
                        if ok and self.m._within_limits(self.m.arm, sol) and all(np.abs(sol - x).max() > 1e-2 for x in sols):
                            sols.append(sol)
            for hp in (0.0, math.pi / 4, math.pi / 2, -math.pi / 4, math.pi, -math.pi * 0.75):
                for w1 in (0.0, math.pi / 2, -math.pi / 2):
                    sd_ = self.home_q.copy()
                    sd_[0] += hp
                    sd_[3] += w1
                    if not self.m._within_limits(self.m.arm, sd_):
                        continue
                    sol, ok = self.ik_sol(above_p, qp, sd_)
                    if ok and self.m._within_limits(self.m.arm, sol) and all(np.abs(sol - x).max() > 1e-2 for x in sols):
                        sols.append(sol)
            rec['n_ik'] = len(sols)
            # 손목2 부호가 들기 자세와 다른 해는 어떤 관절 경로도 손목 특이점(sin≈0)을 지나므로 제외 (기록만)
            sgn = np.sign(math.sin(float(q_raise[4])))
            rec['n_ik_wrist2_flip'] = int(sum(1 for x in sols if np.sign(math.sin(float(x[4]))) != sgn))
            sols = [x for x in sols if np.sign(math.sin(float(x[4]))) == sgn]
            trials = []
            n_via = 0
            for sol in sorted(sols, key=lambda x: float(np.abs(x - q_raise).max())):
                S = self.joint_chain(q_raise, sol, 'swing', carry=rel)
                tr = {'swing': {k: v for k, v in S.items() if not k.startswith('_')}}
                q_via = None
                if not S['ok']:
                    # 경유: 어깨 pan · wrist3 만 먼저 돌려(들기 자세 모양 유지) → 그다음 트레이 위 해로 (두 관절 직선 · 실행 동일)
                    qv = q_raise.copy()
                    qv[0], qv[5] = sol[0], sol[5]
                    Sa = self.joint_chain(q_raise, qv, 'swing_a', carry=rel)
                    Sb = self.joint_chain(qv, sol, 'swing_b', carry=rel) if Sa['ok'] else {'ok': None, 'why': 'not_checked', 'travel_deg': 0.0, 'min_clear_m': 9.0}
                    tr['swing_via'] = {'a': {k: v for k, v in Sa.items() if not k.startswith('_')}, 'b': {k: v for k, v in Sb.items() if not k.startswith('_')}}
                    if Sa['ok'] and Sb['ok']:
                        q_via = qv
                        S = {'ok': True, 'travel_deg': Sa['travel_deg'] + Sb['travel_deg'], 'min_clear_m': min(Sa['min_clear_m'], Sb['min_clear_m'])}
                    elif not use_via and S.get('at', 1.0) < 0.7:
                        via_keys.add(vkey)
                    elif use_via and S.get('at', 1.0) < 0.7 and n_via < 2:        # 끝 자세 근처(at ≥ 0.7) 실패는 경유점으로 못 피함 → 탐색 생략
                        n_via += 1
                        V, q_via = self.via_search(q_raise, sol, rel, t0w)
                        tr['via_search'] = V
                        if q_via is not None:
                            S = {'ok': True, 'travel_deg': V['travel_deg'], 'min_clear_m': V['min_clear_m']}
                if S['ok']:
                    L = self.strict_chain([(above_p, qp), (pl, qp)], sol, 'lower', 15.0, env='all', carry=rel,
                                          carry_thr=min(own.carry_clear, 0.5 * own.release_drop))
                    tr['lower'] = {k: v for k, v in L.items() if not k.startswith('_')}
                    if L['ok']:
                        Rt, rp, rtag, rtry = self._plan_retreat(pl, qp, sd, carry_z, L['_q_end'])
                        tr['retreat'] = rtry[-1]
                        tr['retreat_tries'] = rtry
                        if Rt['ok']:
                            H = self.joint_chain(Rt['_q_end'], self.home_q, 'swing_back')
                            tr['swing_back'] = {k: v for k, v in H.items() if not k.startswith('_')}
                            q_bv = None
                            if not H['ok']:
                                VH, q_bv = self.via_search(Rt['_q_end'], self.home_q, None, t0w)
                                tr['swing_back_via'] = VH
                                if q_bv is not None:
                                    H = {'ok': True, 'travel_deg': VH['travel_deg'], 'min_clear_m': VH['min_clear_m']}
                            if H['ok']:
                                cost = S['travel_deg'] + H['travel_deg']
                                score = min(x for x in (S['min_clear_m'], L['min_clear_m'], Rt['min_clear_m'], H['min_clear_m']))
                                tr['ok_all'] = True
                                if best is None or cost < best[0]:
                                    best = (cost, dict(dpsi=dpsi, qp=qp, sd=sd, pl=pl, above=above_p, q_above=sol, off=off, q_via=q_via, q_back_via=q_bv, shift=shift,
                                                       retreat_up=rp[-1][0], retreat_path=[np.array(p) for p, _ in rp[1:-1]], retreat_tag=rtag,
                                                       q_home=self.home_q.copy(), raise_p=raise_p, min_sphere_clear_m=score))
                trials.append(tr)
                if tr.get('ok_all'):
                    break
                if 'lower' in tr and str(tr['lower'].get('why', '')).startswith('carry_clear'):
                    break                                   # 내리기 물체-테두리 간섭은 같은 놓는 자세면 해와 무관 → 다음 yaw 로 (계획 시간 절약)
            rec['trials'] = trials
            out['candidates'].append(rec)
            if best is not None:
                break
        if best is None:
            # 대안: 어깨 pan 만 돌림(들기 자세 모양 · 방향 유지) → 같은 방향으로 연속 IK 직선 안쪽 이동 → 내리기 (손목 재구성 없음)
            pc = self.plan_pan_cart(q_raise, raise_p, carry_z, rel, side, q, pg, tyaw)
            out['pan_cart'] = pc['trials']
            if pc['best'] is not None:
                best = pc['best']
        if best is None:
            return self._bt_fail(out, 'no_transfer_path', t0w)
        self._bt = best[1]
        self._place_item_off = best[1]['off']
        out['chosen'] = {'dpsi_deg': round(math.degrees(best[1]['dpsi']), 1), 'swing_plus_home_travel_deg': round(best[0], 1),
                         'shift_xy_m': None if best[1].get('shift') is None else np.round(best[1]['shift'], 4).tolist(),
                         'swing_back_via': None if best[1].get('q_back_via') is None else np.degrees(best[1]['q_back_via']).round(1).tolist(),
                         'mode': 'pan_then_cartesian' if best[1].get('cart_in') else ('joint_via' if best[1].get('q_via') is not None else 'joint_direct'),
                         'swing_via': None if best[1].get('q_via') is None else np.degrees(best[1]['q_via']).round(1).tolist(),
                         'q_above_deg': np.degrees(best[1]['q_above']).round(1).tolist(), 'place_tcp': best[1]['pl'].round(4).tolist(),
                         'carry_z_m': round(carry_z, 4)}
        out['t_plan_s'] = round(time.monotonic() - t0w, 2)
        self.metrics['base_transfer_plan'] = out
        log(f"베이스 트레이 운반 계획 OK: dpsi={out['chosen']['dpsi_deg']}° 회전+복귀 {best[0]:.0f}° 계획 {out['t_plan_s']} s")
        if own.transfer_plan_only:
            self.end(False, 'transfer_plan_only_ok')
            return False
        return True

    def place_shifts(self, pg, cands, tyaw, urb):
        """[계획] (dpsi, 목표면 안 이동 xy(월드), 태그) 후보.
        - place_target == 'tray': 트레이 내벽 안쪽 --place-margin 이상 남는 범위에서 중앙 → 먼 쪽 이동.
        - place_target == 'support': 작업대(flat_rect 또는 table) 안쪽 --place-margin 이상 남는 범위에서 목표점 → 주변 격자."""
        if self.place_target == 'support':
            base = world_pose(self.base_path)
            Rb2 = rotm(base[1])[:2, :2]
            tc = self.table_place_center_xy()
            is_flat = (own.support == 'flat' or ITEMS[own.item].get('support') == 'flat')
            rects = [own.flat_rect[i:i + 4] for i in range(0, len(own.flat_rect), 4)] if is_flat else None
            cand_local = [('center', (0.0, 0.0)), ('fwd-', (-0.08, 0.0)), ('fwd+', (0.08, 0.0)),
                          ('left-', (0.0, -0.08)), ('left+', (0.0, 0.08)),
                          ('diag--', (-0.08, -0.08)), ('diag-+', (-0.08, 0.08))]
            res = []
            for a in cands:
                if getattr(self, '_Pi_world', None) is not None and rects is not None and own.place_margin >= 0:
                    dxy = np.array([gs.yaw_rot_xy(a, v) for v in self._Pi_world[:, :2] - pg[:2]])
                    lt = np.array([gs.yaw_rot_xy(-tyaw, v) for v in dxy])
                    off0 = np.asarray(gs.yaw_rot_xy(tyaw, 0.5 * (lt.min(0) + lt.max(0))), float)
                    for tag, lv in cand_local:
                        w = np.asarray(gs.yaw_rot_xy(tyaw, lv), float)
                        pts_w = (tc - off0 + w) + dxy
                        pts_b = (pts_w - base[0][:2]) @ Rb2
                        if (support_report(pts_b, rects)['min_margin_m'] or -1.0) >= own.place_margin:
                            res.append((a, w, tag))
                else:
                    res.append((a, np.zeros(2), 'center'))
            return res if res else [(a, np.zeros(2), 'center') for a in cands]
        out = [(a, np.zeros(2), 'center') for a in cands]
        if getattr(self, '_Pi_world', None) is None or own.place_margin < 0:
            return out
        ti = self.pi.get('base_tray') or {}
        inner = ti.get('inner_size_m', [self.pi['tray_size'][0] - 0.016, self.pi['tray_size'][1] - 0.016])
        tc = np.array(self.pi['tray_center_xy'], float)
        u = np.asarray(gs.yaw_rot_xy(-tyaw, tc - urb[0][:2]), float)      # 트레이 축에서 팔(UR 베이스) → 트레이 방향
        extra = []
        for a in cands:
            dxy = np.array([gs.yaw_rot_xy(a, v) for v in self._Pi_world[:, :2] - pg[:2]])
            lt = np.array([gs.yaw_rot_xy(-tyaw, v) for v in dxy])
            half = 0.5 * (lt.max(0) - lt.min(0))
            smax = np.maximum(0.0, 0.5 * np.asarray(inner, float) - half - own.place_margin)
            far = np.sign(u) * smax                                          # 축별로 팔에서 먼 쪽 끝
            for tag, v in (('far', far), ('far_x', [far[0], 0.0]), ('far_y', [0.0, far[1]]),
                           ('far_x_side+', [far[0], smax[1]]), ('far_x_side-', [far[0], -smax[1]])):
                v = np.asarray(v, float)
                if np.abs(v).max() < 0.01:
                    continue
                w = np.asarray(gs.yaw_rot_xy(tyaw, v), float)
                if all(not (abs(wrap(a - b)) < 1e-6 and np.abs(w - sh).max() < 0.005) for b, sh, _ in out + extra):
                    extra.append((a, w, tag))
        res = []
        for a in cands:                                  # dpsi 별로 [중앙 → 먼 쪽 이동] (첫 dpsi 중앙은 기존과 같은 첫 후보)
            res += [x for x in out if x[0] == a] + [x for x in extra if x[0] == a]
        return res

    def via_search(self, qa, qb, rel, t0w, n=28, budget_s=60.0):
        """[계획] qa→qv→qb 두 관절 직선 경유점 탐색 (고정 seed 난수 · 같은 검사 · 실행도 같은 두 직선).
        경유점 = 중점 + 관절 1~5 섭동 (±40°) · 손목2 는 양 끝과 같은 부호 유지."""
        rng = np.random.default_rng(20261213)
        t0w = time.monotonic()                          # 탐색 1회당 시간 제한
        qa, qb = np.asarray(qa, float), np.asarray(qb, float)
        mid = 0.5 * (qa + qb)
        sgn = np.sign(math.sin(float(qa[4])))
        rec = {'n_tried': 0, 'fail_a': {}, 'fail_b': {}, 'ok': False}
        for i in range(n):
            if time.monotonic() - t0w > budget_s:
                rec['stopped'] = 'plan_budget'
                break
            qv = mid.copy()
            qv[1:] += np.radians(rng.uniform(-40, 40, 5))
            if np.sign(math.sin(float(qv[4]))) != sgn or abs(math.sin(float(qv[4]))) < math.sin(math.radians(15)):
                continue
            if not self.m._within_limits(self.m.arm, qv):
                continue
            rec['n_tried'] += 1
            Sa = self.joint_chain(qa, qv, 'via_a', carry=rel)
            if not Sa['ok']:
                rec['fail_a'][str(Sa['why'])] = rec['fail_a'].get(str(Sa['why']), 0) + 1
                continue
            Sb = self.joint_chain(qv, qb, 'via_b', carry=rel)
            if not Sb['ok']:
                rec['fail_b'][str(Sb['why'])] = rec['fail_b'].get(str(Sb['why']), 0) + 1
                continue
            rec.update(ok=True, i=i, q_via_deg=np.degrees(qv).round(1).tolist(), travel_deg=Sa['travel_deg'] + Sb['travel_deg'],
                       min_clear_m=min(Sa['min_clear_m'], Sb['min_clear_m']),
                       convex_min_m=min(Sa.get('convex_min_m', 9.0), Sb.get('convex_min_m', 9.0)),
                       carry_min_m=min(Sa.get('carry_min_m', 9.0), Sb.get('carry_min_m', 9.0)),
                       env_min_m=min(Sa.get('env_min_m', 9.0), Sb.get('env_min_m', 9.0)))
            return rec, qv
        return rec, None

    def plan_pan_cart(self, q_raise, raise_p, carry_z, rel, side, q, pg, tyaw):
        import arm_motion as am
        urb = world_pose(self.m.base)
        tc = self.place_center_xy()
        d_now = raise_p[:2] - urb[0][:2]
        d_tgt = tc - urb[0][:2]
        pan0 = wrap(math.atan2(d_tgt[1], d_tgt[0]) - math.atan2(d_now[1], d_now[0]))
        trials, best = [], None
        for extra in (0.0, 15.0, -15.0, 30.0, -30.0, 45.0, -45.0):
            for k2 in (0.0, 2 * math.pi, -2 * math.pi):
                pan = pan0 + math.radians(extra) + k2
                qv = q_raise.copy()
                qv[0] += pan
                if not self.m._within_limits(self.m.arm, qv):
                    continue
                rec = {'extra_deg': extra, 'pan_deg': round(math.degrees(pan), 1)}
                Sa = self.joint_chain(q_raise, qv, 'swing_pan', carry=rel)
                rec['pan'] = {kk: vv for kk, vv in Sa.items() if not kk.startswith('_')}
                if not Sa['ok']:
                    trials.append(rec)
                    continue
                dpsi = wrap(pan)
                pv, rv = self.m._tcp_from_q(qv)
                sd = None if side is None else np.array([*gs.yaw_rot_xy(dpsi, side[:2]), side[2]])
                off = None
                if getattr(self, '_Pi_world', None) is not None:
                    dxy = np.array([gs.yaw_rot_xy(dpsi, v) for v in self._Pi_world[:, :2] - pg[:2]])
                    lt = np.array([gs.yaw_rot_xy(-tyaw, v) for v in dxy])
                    off = np.asarray(gs.yaw_rot_xy(tyaw, 0.5 * (lt.min(0) + lt.max(0))), float)
                sv = (getattr(self, 'side_dir', None), getattr(self, '_place', None), getattr(self, '_place_item_off', None))
                mt = dict(self.metrics)
                self.side_dir, self._place, self._place_item_off = sd, None, off
                pl = self.place_tcp().copy()
                self.metrics.clear(); self.metrics.update(mt)
                self.side_dir, self._place, self._place_item_off = sv
                above_p = np.array([pl[0], pl[1], carry_z])
                rec.update(dpsi_deg=round(math.degrees(dpsi), 1), place_tcp=pl.round(4).tolist())
                C = self.strict_chain([(pv, rv), (above_p, rv)], qv, 'swing_in', 15.0, env='all', carry=rel)
                rec['swing_in'] = {kk: vv for kk, vv in C.items() if not kk.startswith('_')}
                if C['ok']:
                    L = self.strict_chain([(above_p, rv), (pl, rv)], C['_q_end'], 'lower', 15.0, env='all', carry=rel,
                                          carry_thr=min(own.carry_clear, 0.5 * own.release_drop))
                    rec['lower'] = {kk: vv for kk, vv in L.items() if not kk.startswith('_')}
                    if L['ok']:
                        Rt, rp, rtag, rtry = self._plan_retreat(pl, rv, sd, carry_z, L['_q_end'])
                        rec['retreat'] = rtry[-1]
                        rec['retreat_tries'] = rtry
                        if Rt['ok']:
                            H = self.joint_chain(Rt['_q_end'], self.home_q, 'swing_back')
                            rec['swing_back'] = {kk: vv for kk, vv in H.items() if not kk.startswith('_')}
                            if H['ok']:
                                cost = Sa['travel_deg'] + H['travel_deg']
                                rec['ok_all'] = True
                                trials.append(rec)
                                best = (cost, dict(dpsi=dpsi, qp=rv, sd=sd, pl=pl, above=above_p, q_above=C['_q_end'], off=off, q_via=qv,
                                                   cart_in=True, retreat_up=rp[-1][0], retreat_path=[np.array(p) for p, _ in rp[1:-1]], retreat_tag=rtag, q_home=self.home_q.copy(), raise_p=raise_p,
                                                   min_sphere_clear_m=min(Sa['min_clear_m'], C['min_clear_m'], L['min_clear_m'], Rt['min_clear_m'], H['min_clear_m'])))
                                return {'trials': trials, 'best': best}
                trials.append(rec)
        return {'trials': trials, 'best': None}

    def _plan_retreat(self, pl, q, sd, carry_z, q_start):
        """놓은 뒤 퇴각 경로 후보를 차례로 검사 (첫 통과 사용).
        위 잡기: 수직 위. 옆 잡기: back_wide(≥17 cm) → back(approach) → short(--side-retreat-back) → diag(45° 비스듬히)."""
        if sd is not None:
            rps = []
            for bd, tag in [(max(own.approach, 0.17), 'back_wide'), (own.approach, 'back'), (own.side_retreat_back, 'short')]:
                back = pl - bd * sd
                rps.append((tag, [(pl, q), (back, q), (back + [0, 0, own.approach], q), (np.array([back[0], back[1], max(carry_z, back[2] + own.approach)]), q)]))
            b1 = pl - own.side_retreat_back * sd
            b2 = b1 - own.side_retreat_back * sd + [0, 0, own.side_retreat_back]
            rps.append(('diag', [(pl, q), (b1, q), (b2, q), (np.array([b2[0], b2[1], max(carry_z, b2[2] + own.approach)]), q)]))
        else:
            rps = [('up', [(pl, q), (pl + [0, 0, own.approach], q), (np.array([pl[0], pl[1], max(carry_z, pl[2] + own.approach)]), q)])]
        rtry = []
        for rtag, rp in rps:
            Rt = self.strict_chain(rp, q_start, 'retreat', 15.0, env='all')
            rtry.append({'tag': rtag, **{kk: vv for kk, vv in Rt.items() if not kk.startswith('_')}})
            if Rt['ok']:
                break
        return Rt, rp, rtag, rtry

    def _bt_fail(self, out, why, t0w):
        out['t_plan_s'] = round(time.monotonic() - t0w, 2)
        out['why'] = why
        self.metrics['base_transfer_plan'] = out
        log(f'베이스 트레이 운반 계획 실패: {why} ({out["t_plan_s"]} s)')
        self.end(False, f'base_transfer_blocked_{why}' if not own.transfer_plan_only else f'transfer_plan_only_fail_{why}')
        return False

    @staticmethod
    def _q_end(q_or_seq):
        return q_or_seq[-1] if isinstance(q_or_seq, list) else q_or_seq

    def joint_chain_seq(self, q0, q_or_seq, label, wm=10.0):
        seq = q_or_seq if isinstance(q_or_seq, list) else [q_or_seq]
        cur = np.asarray(q0, float)
        tot_deg, min_c = 0.0, 9.0
        last = {'ok': True}
        for k, qt in enumerate(seq):
            wmk = 0.0 if (len(seq) > 1 and k == 0) else wm
            J = self.joint_chain(cur, qt, f'{label}_{k}' if len(seq) > 1 else label, wrist_margin_deg=wmk)
            if not J['ok']:
                return J
            tot_deg += J['travel_deg']
            min_c = min(min_c, J['min_clear_m'])
            cur = np.asarray(qt, float)
            last = J
        res = dict(last, travel_deg=round(tot_deg, 1), min_clear_m=round(min_c, 4))
        res['_q_end'] = cur
        return res

    def joint_targets(self, p, q, seed, extra_seed=None):
        """[계획] 목표 TCP 자세의 IK 해 여러 개 (현재 시드 주변 + 전방/후방/우측·좌측 pan 시드) → 관절 이동량 작은 순."""
        import arm_motion as am
        seed = np.asarray(seed, float)
        seeds = []
        if extra_seed is not None:
            seeds.append(np.asarray(extra_seed, float).copy())
        seeds.append(seed.copy())
        for j, dv in ((3, math.pi / 2), (3, -math.pi / 2), (4, math.pi / 2), (4, -math.pi / 2), (5, math.pi), (5, -math.pi),
                      (5, math.pi / 2), (5, -math.pi / 2)):
            sd = seed.copy()
            sd[j] += dv
            seeds.append(sd)
        local_sols = []
        for sd in seeds:
            if not self.m._within_limits(self.m.arm, sd):
                continue
            sol, ok = self.ik_sol(np.asarray(p, float), q, sd)
            if ok and self.m._within_limits(self.m.arm, sol) and all(np.abs(sol - x).max() > 1e-2 for x in local_sols):
                local_sols.append(sol)
        local_sols.sort(key=lambda x: float(np.abs(x - seed).max()))
        pan_seeds = []
        for dpan in (150, -150, 135, -135, 180, -180, 90, -90, 45, -45):
            for slift, el, w1 in ((-122, 146, -25), (-25, 150, -130), (-95, 130, 55), (-95, 130, -35)):
                for w3 in (0, 180, -180):
                    pan_seeds.append(np.radians([dpan, slift, el, w1, 105, w3]))
        pan_sols = []
        for sd in pan_seeds:
            if not self.m._within_limits(self.m.arm, sd):
                continue
            sol, ok = self.ik_sol(np.asarray(p, float), q, sd)
            if (ok and self.m._within_limits(self.m.arm, sol)
                    and all(np.abs(sol - x).max() > 1e-2 for x in local_sols + pan_sols)):
                pan_sols.append(sol)
        pan_sols.sort(key=lambda x: float(np.abs(x - seed).max()))
        return local_sols[:5] + pan_sols[:7]

    def joint_reorient(self, q0, p, q, label, wm=10.0, extra_seed=None):
        """q0 → (p, q) 의 IK 해들 중 관절 직선(반대편 pan 은 홈 경유 2구간 우선) 경로가 통과하는 첫 해."""
        import arm_motion as am
        tries = []
        sols = self.joint_targets(p, q, q0, extra_seed=extra_seed)
        near = [s for s in sols if abs(float(s[0] - q0[0])) <= math.radians(110)][:6]
        far = [s for s in sols if abs(float(s[0] - q0[0])) > math.radians(110)][:6]
        for sol in near:
            J = self.joint_chain(q0, sol, label, wrist_margin_deg=wm)
            tries.append({k: v for k, v in J.items() if not k.startswith('_')})
            if J['ok']:
                return sol, tries
        qh = self.home_q.copy()
        if (far or near) and float(np.abs(q0 - qh).max()) > 1e-2:
            ckey = tuple(np.round(q0, 4).tolist())
            cache = getattr(self, '_home_chain_cache', None)
            if cache is None:
                cache = self._home_chain_cache = {}
            if ckey not in cache:
                cache[ckey] = self.joint_chain(q0, qh, label + '_to_home', wrist_margin_deg=0.0)
            Ja = cache[ckey]
            if Ja['ok']:
                for sol in far + near:
                    Jb = self.joint_chain(qh, sol, label + '_from_home', wrist_margin_deg=wm)
                    rec = {k: v for k, v in Jb.items() if not k.startswith('_')}
                    rec['via_home'] = True
                    rec['min_clear_m'] = round(min(Ja['min_clear_m'], Jb['min_clear_m']), 4)
                    rec['travel_deg'] = round(Ja['travel_deg'] + Jb['travel_deg'], 1)
                    tries.append(rec)
                    if Jb['ok']:
                        return [qh, sol], tries
        return None, tries

    def goto_joint_seq(self, q_or_seq, key):
        if not isinstance(q_or_seq, list):
            return self.goto_joint(q_or_seq, key)
        if getattr(self, '_jseq_key', None) != key:
            self._jseq_key = key
            self._jseq_idx = 0
        idx = self._jseq_idx
        if idx >= len(q_or_seq):
            return 'done'
        r = self.goto_joint(q_or_seq[idx], f'{key}_{idx}')
        if r == 'done':
            self._jseq_idx = idx + 1
            return 'done' if self._jseq_idx >= len(q_or_seq) else 'running'
        return r

    def goto_joint(self, qt, key):
        """관절 공간 min-jerk 직선 (계획 joint_chain 과 같은 경로) · 끝나면 국소 IK 시작해를 qt 로."""
        m = self.m
        qt = np.asarray(qt, float)
        if m._seg is None or m._seg.get('key') != key:
            q0 = m._current_cmd().copy()
            bkey = self._base_step(key)
            spd = own.empty_speed if (own.empty_speed > 0 and bkey.startswith(('swing_back', 'observe', 'above'))) else own.swing_speed
            T = max(0.5, 1.875 * float(np.max(np.abs(qt - q0))) / spd)
            m._seg = {'kind': 'joint', 'key': key, 't0': m.phys_t, 'T': T, 'q0': q0}
        sg = m._seg
        sv = gs.min_jerk((m.phys_t + m._lookahead() - sg['t0']) / sg['T'])
        m._plan_to(sg['q0'] + sv * (qt - sg['q0']))
        cur = m._positions(m.arm)
        if m.phys_t - sg['t0'] >= sg['T'] and float(np.max(np.abs(qt - cur))) < math.radians(1.0):
            m._ik_prev = qt.copy()
            return 'done'
        return 'running'

    def s_raise(self):
        if own.transport_speed > 0 and self.t_step == 0.0:
            self.m.cart_speed = own.transport_speed
            self.m.ang_speed = min(self.m.ang_speed, 2.0 * own.transport_speed)
        self.reflex('raise')
        self.m.gripper(True)
        if not self.carried_check('raise'):
            return 'fail'
        return self.goto(self._bt['raise_p'])

    def s_swing(self):
        self.reflex('swing')
        self.m.gripper(True)
        if not self.carried_check('swing'):
            return 'fail'
        if self._bt.get('q_via') is not None and not getattr(self, '_swing_a_done', False):
            if self.goto_joint(self._bt['q_via'], 'swing_a') == 'done':
                self._swing_a_done = True
                self.metrics['swing_via_used'] = True
            return 'running'
        if self._bt.get('cart_in'):                   # pan 회전 뒤 같은 방향으로 연속 IK 직선 안쪽 이동 (계획 swing_in 과 동일)
            self.quat = self._bt['qp']
            r = self.goto(self._bt['above'])
        else:
            r = self.goto_joint(self._bt['q_above'], 'swing')
        if r == 'done':                               # 이후 Cartesian 단계(lower · retreat)는 회전된 방향/접근 방향을 쓴다
            self.quat = self._bt['qp']
            if self._bt['sd'] is not None:
                self.side_dir = self._bt['sd']
            self._place = None
            self.side_dir_place = self._bt['sd']
            pl = self.place_tcp()
            self.metrics['base_place_tcp_replan_dxyz_m'] = np.round(pl - self._bt['pl'], 5).tolist()
            self.m._seg = None
        return r

    def s_retreat_up(self):
        tp, _ = self.tcp()
        if not hasattr(self, '_rup'):
            self._rup = np.array([tp[0], tp[1], max(float(tp[2]), float(self._bt['retreat_up'][2]))])
        return self.goto(self._rup)

    def s_swing_back(self):
        if self._bt.get('q_back_via') is not None and not getattr(self, '_back_via_done', False):
            if self.goto_joint(self._bt['q_back_via'], 'swing_back_a') == 'done':
                self._back_via_done = True
            return 'running'
        return self.goto_joint(self._bt['q_home'], 'swing_back')

    def s_above(self):
        if own.tray_mount == 'base' and not self.carry_only and not getattr(self, '_bt_done', False):
            self._bt_done = True
            if not self.plan_base_transfer():
                return 'fail'
        sj = getattr(self, '_side_joint', None)
        if own.tray_mount == 'base' and sj and sj.get('q_above') is not None and getattr(self, 'side_dir', None) is not None:
            if not hasattr(self, '_above_q0'):
                self._above_q0 = self.m._current_cmd().copy()
                self.metrics['above_joint_start_vs_plan_deg'] = round(float(np.degrees(np.abs(self._above_q0 - self._side_joint_q0).max())), 2) if hasattr(self, '_side_joint_q0') else None
            return self.goto_joint_seq(sj['q_above'], self._cur_step())
        if own.tray_mount == 'base' and getattr(self, '_top_grasp_q_above', None) is not None:
            return self.goto_joint_seq(self._top_grasp_q_above, self._cur_step())
        if getattr(self, 'side_dir', None) is not None:          # 옆 접근: 손잡이 앞 0.12 m 의 위 (트레이 파지 시 고고도 진입)
            return self.goto(self.side_above_p(self.grasp_world, self.side_dir))
        return self.goto(self.grasp_world + [0, 0, own.approach])

    def via_point(self):
        above = self.grasp_world - own.approach * self.side_dir + [0, 0, 0.10]
        if not hasattr(self, '_via_q0'):
            tp, tq = self.tcp()
            self._via_q0 = tq.copy()
            self._via_p = np.array([above[0], above[1], max(float(tp[2]), float(above[2])) + own.side_via])
        return self._via_p

    def s_via_up(self):
        """분할 경로 1: 위 촬영 자세(방향) 그대로 접근 위치 위 높은 곳으로."""
        p = self.via_point()
        return self.goto_q(p, self._via_q0)

    def s_via_rot(self):
        """분할 경로 2: 그 자리에서 손목만 옆 잡기 방향으로 회전."""
        return self.goto_q(self.via_point(), self.quat)

    def s_pre(self):
        """옆 접근: 손잡이 높이에서 접근 방향 뒤로 0.12 m (그다음 down 에서 수평으로 밀어 넣는다)."""
        return self.goto(self.grasp_world - own.approach * self.side_dir)

    def s_down(self):
        self.tip_clear_now('down')
        r = self.goto(self.grasp_world)
        if self.t_step > 5.0 and not getattr(self, '_dn_dbg', False):
            self._dn_dbg = True
            tp, tq = self.tcp()
            ang = math.degrees(2 * math.acos(min(1.0, abs(float(np.dot(tq, self.quat))))))
            log(f'down 디버그: tcp={np.round(tp,4)} 목표={np.round(self.grasp_world,4)} 오차={np.linalg.norm(tp-self.grasp_world)*1000:.1f}mm 자세오차={ang:.1f}° '
                f'관절={np.round(np.degrees(self.m._current_cmd()),1)} r={r}')
        if r == 'done':
            self.metrics['tcp_error_at_grasp_m'] = round(float(np.linalg.norm(self.tcp()[0] - self.grasp_world)), 4)
            self.finger_open = self.finger()
            self.fh = []
        return r

    def pads_touch_item(self, step):
        sides = set()
        for pair in self.monitor.data.get(step, {}):
            if any('inner_finger_pad' in p for p in pair) and any(Monitor.kind(p) == 'item' for p in pair):
                sides.update('L' if 'left' in p else 'R' for p in pair if 'inner_finger_pad' in p)
        return sides

    def tip_clear_now(self, key):
        """[판정 전용] 지금 손가락 충돌형상 최저점 - 집는 받침 윗면(배치값) m · 단계별 최소."""
        if not hasattr(self, 'fg'):
            return
        z_tip = min(float(self.fg.world(sd, ln)[:, 2].min()) for (sd, ln) in self.fg.corners)   # 손가락 충돌형상 정점 최저 z
        c = round(float(z_tip - self.pick_surface_z()), 4)
        d = self.metrics.setdefault('tip_clear_vs_support_m', {})
        if key not in d or c < d[key]:
            d[key] = c

    def s_close(self):
        self.tip_clear_now('close')
        self.m.gripper(True)
        pos = self.finger()
        self.fh.append((self.sim_t, pos))
        sign = 1.0 if self.m.closed[0] > self.m.opened[0] else -1.0
        cstep = self._cur_step()
        if abs(self.m.closed[0] - pos) < math.radians(2.0) and self.pads_touch_item(cstep) != {'L', 'R'}:
            self.metrics['finger_closed_deg'] = round(math.degrees(pos), 2)
            self.end(False, 'gripper_closed_empty')
            return 'fail'
        if own.grip == 'force' and self.pad_force() > 0.5 and self.pads_touch_item(cstep) == {'L', 'R'}:
            # 힘 제어: 양쪽 패드가 닿는 순간 그 각도를 기준으로 고정 (강성 1000 으로 계속 닫으면 순간 큰 힘)
            self.stall_pos, self.grip_sign = pos, sign
            self.margin_deg = 0.0
            self.f_target, self.tau = (own.grip_fixed_n or own.grip_force_init), 0.5
            self.m.grip_hold = pos + sign * self.tau / own.finger_stiffness
            self.metrics.update(finger_stalled_deg=round(math.degrees(pos), 2), pads_touching_item=['L', 'R'],
                                contact_force_at_touch_N=round(self.pad_force(), 2))
            return 'done'
        if self.t_step > 0.5:
            old = [p for (t, p) in self.fh if t <= self.sim_t - 0.4]
            moved = (pos - self.finger_open) * sign
            if old and abs(pos - old[-1]) < math.radians(0.2) and moved > math.radians(3.0):
                self.stall_pos, self.grip_sign = pos, sign
                self.margin_deg = gs.args.grip_margin_deg
                self.m.grip_hold = pos + sign * math.radians(gs.args.grip_margin_deg)
                if own.grip == 'force':
                    self.f_target = own.grip_fixed_n or own.grip_force_init
                    self.tau = 0.5
                    self.m.grip_hold = pos + sign * self.tau / own.finger_stiffness
                self.metrics.update(finger_stalled_deg=round(math.degrees(pos), 2),
                                    pads_touching_item=sorted(self.pads_touch_item(cstep)))
                return 'done'
        return 'running'

    def s_squeeze(self):
        self.m.gripper(True)
        if own.grip == 'force':
            self.ft_ref = getattr(self, 'ft_ref', [])
            self.ft_ref.append(self.wrist_ft())
            F = self.pad_force()
            settled = self.t_step >= 0.5 and abs(F - self.f_target) < 0.2 * self.f_target
            if not settled and self.t_step < 3.0:          # 힘이 목표에 안정된 뒤 기준 하중을 잰다 (무게 과대 추정 방지)
                self.ft_ref = self.ft_ref[-15:]
                return 'running'
            self.metrics['squeeze_force_settled_N'] = round(F, 2)
        if self.t_step >= 0.5:
            self.pad_low_closed = self.gm.pad_low_now(self.rcfg, self.pads)
            if hasattr(self, 'fg'):
                self.finger_vlow_closed = float(self.tcp()[0][2] - min(float(self.fg.world(sd, ln)[:, 2].min()) for (sd, ln) in self.fg.corners))
                self.metrics['finger_low_below_tcp_closed_vertical_m'] = round(self.finger_vlow_closed, 4)
            self.metrics['pad_low_below_tcp_closed_m'] = round(self.pad_low_closed, 4)
            return 'done'
        return 'running'

    def tactile(self):
        """패드 좌표계에서 패드-물체 접촉점 중심 (m) · 측별. 최근 콜백에 없으면 None (접촉 끊김)."""
        out = {}
        for side, name in (('L', 'left'), ('R', 'right')):
            rec = self.monitor.latest.get(side)
            if rec is None or self.monitor.ncall - rec[0] > 3:
                out[side] = None
                continue
            pose = world_pose(f"{self.rcfg['prim']}/gripper_{name}_inner_finger_pad")
            out[side] = rotm(pose[1]).T @ (rec[1].mean(0) - pose[0])
        return out

    def slip_mm(self, window=0.5):
        """최근 window 초 동안 측별 접촉점 이동의 최댓값 mm (접촉 끊김 = 99)."""
        h = [x for x in self.tact_hist if x[0] >= self.sim_t - window]
        if len(h) < 3:
            return 0.0
        worst = 0.0
        for side in ('L', 'R'):
            a, b = h[0][1].get(side), h[-1][1].get(side)
            if a is None or b is None:
                return 99.0
            worst = max(worst, float(np.linalg.norm(b - a)) * 1000)
        return worst

    def set_margin(self, deg, why):
        if own.grip == 'force':
            if own.grip_fixed_n > 0:                       # 고정 힘 조건: 미끄럼은 기록만
                self.metrics.setdefault('slip_events_logged_only', []).append([round(self.sim_t, 2), why])
                self._last_reflex = self.sim_t
                return False
            if self.f_target >= own.grip_force_max - 1e-6:
                return False
            self.f_target = min(own.grip_force_max, self.f_target * 1.5)
            self.margin_deg = deg
            self.metrics.setdefault('grip_events', []).append([round(self.sim_t, 2), why, round(self.f_target, 1)])
            log(f'  목표 쥐는 힘 증가 → {self.f_target:.1f} N ({why})')
            return True
        deg = min(deg, own.grip_max_deg)
        if deg <= self.margin_deg + 1e-9:
            return False
        self.margin_deg = deg
        self.m.grip_hold = self.stall_pos + self.grip_sign * math.radians(deg)
        self.metrics.setdefault('grip_events', []).append([round(self.sim_t, 2), why, round(deg, 2)])
        log(f'  쥐는 힘 증가 → 여유각 {deg:.1f}° ({why})')
        return True

    def wrist_ft(self):
        """손목 힘센서 흉내: 그리퍼 몸체로 들어오는 관절의 6축 힘 (N · 관절 프레임). 링크는 이름에 gripper·base 가 든 첫 링크."""
        r = self.m.robot
        if not hasattr(self, '_ft_link'):
            names = list(r.link_names)
            cand = [i for i, n in enumerate(names) if 'gripper' in n and 'base' in n] or \
                   [i for i, n in enumerate(names) if 'wrist_3' in n]
            self._ft_link = cand[0] if cand else len(names) - 1
            self.metrics['wrist_ft_link'] = names[self._ft_link]
        f, _ = r.get_link_incoming_joint_force(link_indices=[self._ft_link])
        f = np.asarray(f.numpy() if hasattr(f, 'numpy') else f, float).reshape(-1)[:3]
        pose = world_pose(f"{self.rcfg['prim']}/{self.metrics['wrist_ft_link']}")
        return rotm(pose[1]) @ f                                  # 월드 좌표 (수직 성분 = 무게 · 쥐는 힘은 수평)

    def pad_force(self):
        """측별 패드 접촉 힘 N (최근 콜백) 의 작은 쪽. 접촉 없으면 0."""
        f = []
        for side in ('L', 'R'):
            rec = self.monitor.force.get(side)
            f.append(0.0 if rec is None or self.monitor.ncall - rec[0] > 3 else rec[1])
        return min(f)

    def force_servo(self):
        """목표 패드 힘에 맞게 손가락 목표 각(= 토크/강성) 을 조절한다 (실제 그리퍼의 힘 설정 흉내 · 매 tick)."""
        self.fhist = getattr(self, 'fhist', [])
        self.fhist.append(self.pad_force())
        if len(self.fhist) < 6 or self.frame % 6:
            return
        F = float(np.median(self.fhist[-6:]))
        k = own.finger_stiffness
        tau = self.tau
        if F > 0.2:
            tau = tau * min(2.0, max(0.5, self.f_target / F)) ** 0.5
        else:
            tau = tau * 1.5
        self.tau = float(min(max(tau, 0.05), own.finger_force_limit))
        self.m.grip_hold = self.stall_pos + self.grip_sign * self.tau / k
        self.metrics['pad_force_last_N'] = round(F, 2)

    def s_probe(self):
        """2 cm 를 천천히 들고 0.5 s 씩 미끄러짐을 본다. 미끄러지면 여유각 +step (최대 grip_max) 후 다시 본다."""
        self.m.gripper(True)
        self.tact_hist = getattr(self, 'tact_hist', [])
        self.tact_hist.append((self.sim_t, self.tactile()))
        if not hasattr(self, '_probe'):
            self._probe = {'phase': 'up', 't': self.sim_t, 'speed': self.m.cart_speed}
            self.m.cart_speed = 0.05
        pr = self._probe
        if pr['phase'] == 'up':
            if self.goto(self.grasp_world + [0, 0, 0.02]) == 'done':
                pr.update(phase='watch', t=self.sim_t)
            return 'running'
        self.goto(self.grasp_world + [0, 0, 0.02])
        if self.sim_t - pr['t'] < (1.0 if own.grip == 'force' else 0.5):
            return 'running'
        slip = self.slip_mm()
        if own.grip == 'force':
            # 무게 측정: 2 cm 들고 있는 동안 패드가 위로 떠받치는 힘 합 → 필요 쥐는 힘 = 안전계수 × 무게 / (2 μ)
            f_now = self.wrist_ft()
            f0 = np.median(np.array(self.ft_ref[-10:]), axis=0)
            self.lw = getattr(self, 'lw', [])
            self.lw.append(abs(float(f_now[2] - f0[2])))             # 받침에서 떨어진 뒤 늘어난 수직 하중 = 물체 무게
            if getattr(self, 'W_meas', None) is None:              # 무게는 처음 들었을 때 한 번만 (쥐는 힘을 바꾸기 전)
                self.W_meas = self.lw[-1]
            W = self.W_meas
            need = own.grip_safety * W / (2 * own.grip_mu)
            self.metrics['probe_weight_N'] = round(W, 2)
            self.metrics['probe_weight_kg_est'] = round(W / 9.81, 3)
            if own.grip_fixed_n <= 0 and need > self.f_target * 1.05 and self.f_target < own.grip_force_max:
                self.f_target = min(own.grip_force_max, need)
                self.metrics.setdefault('grip_events', []).append([round(self.sim_t, 2), f'weight {W:.1f}N', round(self.f_target, 1)])
                log(f'  무게 {W:.1f} N → 목표 쥐는 힘 {self.f_target:.1f} N')
                pr['t'] = self.sim_t + 0.3
                return 'running'
        self.metrics.setdefault('probe_slip_mm', []).append([round(self.margin_deg, 2), round(slip, 2),
                                                            round(getattr(self, 'f_target', 0.0), 1), round(self.pad_force(), 1)])
        if slip > own.slip_thr_mm and self.set_margin(self.margin_deg + own.grip_step_deg, f'probe slip {slip:.1f}mm'):
            pr['t'] = self.sim_t + 0.3              # 힘 바뀐 뒤 0.3 s 기다렸다 다시 0.5 s 관찰
            return 'running'
        self.m.cart_speed = pr['speed']
        self.metrics['grip_margin_final_deg'] = round(self.margin_deg, 2)
        if own.grip == 'force':
            self.metrics['grip_force_target_after_probe_N'] = round(self.f_target, 1)
        self.metrics['probe_final_slip_mm'] = round(slip, 2)
        if own.tray_mount == 'base':
            rise = float(self.item_pose()[0][2] - self.rest_z)
            self.metrics['probe_item_rise_m'] = round(rise, 4)
            # 옆 잡기(유연 패드·테이퍼 손잡이)는 probe 중 패드 압축·목 안착으로 1~5 mm 만 뜨고 lift 에서 13+ cm 상승하므로 양 패드 실접촉으로 빈손 여부만 조기 판정 (실제 들림 합격 판정은 lift/hold min_rise≥50 mm 가 그대로 수행)
            if getattr(self, 'side_dir', None) is not None:
                if self.pads_touch_item(self._cur_step()) != {'L', 'R'} and rise < 0.002:
                    self.end(False, 'probe_no_physical_lift')
                    return 'fail'
            elif rise < 0.01:
                self.end(False, 'probe_no_physical_lift')
                return 'fail'
        return 'done'

    def reflex(self, name):
        """들기 · 유지 중에도 패드 접촉점이 미끄러지면 즉시 목표 힘을 올린다 (운반 중과 같은 반사)."""
        if own.grip not in ('adaptive', 'force') or not hasattr(self, 'stall_pos'):
            return
        self.tact_hist = getattr(self, 'tact_hist', [])
        self.tact_hist.append((self.sim_t, self.tactile()))
        sl = self.slip_mm(0.25)
        if own.slip_thr_mm < sl < 99 and self.sim_t - getattr(self, '_last_reflex', -1) > 0.4:
            if self.set_margin(self.margin_deg + own.grip_step_deg, f'{name} slip {sl:.1f}mm'):
                self._last_reflex = self.sim_t

    def s_lift(self):
        self.reflex('lift')
        self.m.gripper(True)
        r = self.goto(self.grasp_world + [0, 0, own.lift])
        if r == 'done':
            tp, ip = self.tcp(), self.item_pose()
            self.rel0 = q_rot(q_inv(tp[1]), ip[0] - tp[0])
            self.relq0 = q_mul(q_inv(tp[1]), ip[1])
            self.hold = []
        return r

    def s_hold(self):
        self.reflex('hold')
        self.m.gripper(True)
        self.goto(self.grasp_world + [0, 0, own.lift])
        tp, ip = self.tcp(), self.item_pose()
        rise = float(ip[0][2] - self.rest_z)
        slip = float(np.linalg.norm(q_rot(q_inv(tp[1]), ip[0] - tp[0]) - self.rel0))
        self.hold.append((self.t_step, rise, slip))
        if rise < own.min_rise and self.t_step > 0.2:
            self.metrics.update(rise_at_fail_m=round(rise, 4))
            self.end(False, 'grasp_lost')
            return 'fail'
        if self.t_step < own.hold_seconds:
            return 'running'
        rs = [h[1] for h in self.hold]
        self.metrics.update(lift_rise_min_m=round(min(rs), 4), lift_rise_end_m=round(rs[-1], 4),
                            hold_seconds=round(self.hold[-1][0], 2), hold_slip_max_m=round(max(h[2] for h in self.hold), 4),
                            pick_success=max(h[2] for h in self.hold) <= 0.02)
        if max(h[2] for h in self.hold) > 0.02:
            self.end(False, 'slipped')
            return 'fail'
        return 'done'

    def carried_check(self, name):
        """운반 중 확인. 낙하 = 상승량 < 3 cm 또는 물체-TCP 거리 > 15 cm. 손 안 회전(각도)과 원점 이동은 지표로만 남긴다."""
        if own.grip in ('adaptive', 'force'):
            self.tact_hist = getattr(self, 'tact_hist', [])
            self.tact_hist.append((self.sim_t, self.tactile()))
            sl = self.slip_mm(0.25)
            if sl > own.slip_thr_mm and sl < 99 and self.sim_t - getattr(self, '_last_reflex', -1) > 0.4:
                if self.set_margin(self.margin_deg + own.grip_step_deg, f'{name} slip {sl:.1f}mm'):
                    self._last_reflex = self.sim_t
        tp, ip = self.tcp(), self.item_pose()
        slip = float(np.linalg.norm(q_rot(q_inv(tp[1]), ip[0] - tp[0]) - self.rel0))
        rq = q_mul(q_inv(tp[1]), ip[1])
        if not hasattr(self, 'relq0'):
            self.relq0 = rq
        dq = q_mul(rq, q_inv(self.relq0))
        ang = math.degrees(2 * math.acos(min(1.0, abs(float(dq[0])))))
        k = f'{name}_slip_max_m'
        self.metrics[k] = round(max(self.metrics.get(k, 0.0), slip), 4)
        self.metrics['in_hand_rotation_max_deg'] = round(max(self.metrics.get('in_hand_rotation_max_deg', 0.0), ang), 1)
        rise = float(ip[0][2] - self.rest_z)
        dist = float(np.linalg.norm(ip[0] - tp[0]))
        if not hasattr(self, '_dist0'):
            self._dist0 = float(np.linalg.norm(q_rot(q_inv(tp[1]), ip[0] - tp[0]) if not hasattr(self, 'rel0') else self.rel0))
        # [edge 한정] 낙하 = 원점-TCP 거리 > max(0.15, 들기 시점 거리 + 5 cm) (edge 는 원점에서 ~0.15 m 떨어진 끝을 쥠 · f90ce668 오판 수정)
        lim = max(0.15, self._dist0 + 0.05) if own.edge_regrasp else 0.15      # 일반 파지: 기존 0.15 m 고정 그대로 (실제 낙하 9ca1b5c5/52fbfeed 첫 판정 154.8/162.7 mm)
        if (rise < 0.03 and name not in ('lower', 'swing', 'transport')) or dist > lim:     # lower/swing 은 트레이로 내려가므로 거리만 (높은 작업대에서 낮은 트레이로 이동 대응)
            self.metrics.update(drop_at=name, drop_rise_m=round(rise, 4), drop_item_tcp_dist_m=round(dist, 4), drop_dist_at_lift_m=round(self._dist0, 4))
            self.end(False, 'dropped')
            return False
        return True

    def place_tcp(self):
        """놓을 TCP 높이: 물체 바닥이 트레이 위 release_drop 에 오는 높이와, 패드 최저점이 트레이 위 pad_clear 에 오는 높이 중 큰 값."""
        if getattr(self, '_place', None) is None and own.edge_regrasp and getattr(self, 'edge_item_off', None) is not None:
            b = self.grasp_world[2] - self.z_bottom_world
            if own.place_at == 'pick':          # 같은 가장자리 자리: 아래 손가락은 상판 밖이므로 물체 바닥 기준만
                tc, surf = np.array(self.grasp_world[:2]), own.support_height
                z = surf + b + own.release_drop
                lim = 'object'
            else:                               # 트레이: 물체 중심이 트레이 중심에 오게 (TCP 는 물체 끝) · 아래 손가락 최저(수직)가 바닥 위 pad_clear
                off = self.edge_item_off
                if own.tray_mount == 'base' and getattr(self, '_place_item_off', None) is not None:
                    off = self._place_item_off          # [base] 놓는 yaw(dpsi) 로 돌린 인식 점군 footprint 중심
                tc, surf = np.array(self.pi['tray_center_xy']) - off, own.tray_top
                vlow = getattr(self, 'finger_vlow_closed', 0.03)
                z_obj, z_f = surf + b + own.release_drop, surf + vlow + own.pad_clear
                z, lim = max(z_obj, z_f), ('finger' if z_f > z_obj else 'object')
            self._place = np.array([tc[0], tc[1], z])
            self.metrics.update(place_xy_rule='edge_' + own.place_at, place_tcp_z_m=round(float(z), 4), place_limited_by=lim,
                                release_item_bottom_above_surface_m=round(float(z - b - surf), 4),
                                release_item_bottom_above_tray_m=round(float(z - b - own.tray_top), 4))
        if getattr(self, '_place', None) is None:
            tc = self.place_center_xy()
            surf = self.place_surface_z()
            b = self.grasp_world[2] - self.z_bottom_world                  # TCP 에서 물체 바닥까지 (인식/고정값)
            z_obj = surf + b + own.release_drop
            low = getattr(self, 'pad_low_closed', self.gm.pad_app[1])         # 닫은 상태 실측 (없으면 열린 상태 값)
            z_pad = surf + low + own.pad_clear
            if getattr(self, 'side_dir', None) is not None and self.place_target == 'tray' and own.tray_mount != 'base':
                tc = tc + own.profile.get('place_shift_app', 0.0) * self.side_dir[:2]
            if own.tray_mount == 'base' and getattr(self, '_place_item_off', None) is not None:
                tc = tc - self._place_item_off          # [base] 인식 점군 footprint 중심을 목표 중심에 · TCP 아님
            self._place = np.array([tc[0], tc[1], max(z_obj, z_pad)])
            self.metrics.update(place_xy_rule=('pick_same_xy' if self.place_target == 'pick' else 'support_table_center' if self.place_target == 'support' else 'tray_center+side_shift' if getattr(self, 'side_dir', None) is not None else 'tray_center'),
                                place_item_off_xy_m=None if getattr(self, '_place_item_off', None) is None else np.round(self._place_item_off, 4).tolist(),
                                place_tcp_z_m=round(float(self._place[2]), 4), place_limited_by='pad' if z_pad > z_obj else 'object',
                                release_item_bottom_above_tray_m=round(float(self._place[2] - b - own.tray_top), 4),
                                release_item_bottom_above_surface_m=round(float(self._place[2] - b - surf), 4),
                                release_pad_low_above_surface_m=round(float(self._place[2] - low - surf), 4))
        return self._place

    def s_transport(self):
        T = getattr(self, '_edge_place_check', None)
        if own.edge_regrasp and T is not None and not T['ok']:
            # 계획 필터가 놓기 경로를 막음: 안전 기준을 낮추지 않고 lift/hold 결과만 남기고 종료
            self.metrics['edge_place_blocked'] = {kk: (round(v, 4) if isinstance(v, float) else v) for kk, v in T.items() if not kk.startswith('_')}
            self.end(False, f"edge_place_blocked_{T.get('why')}")
            return 'fail'
        if own.transport_speed > 0 and self.t_step == 0.0:
            self.m.cart_speed = own.transport_speed
            self.m.ang_speed = min(self.m.ang_speed, 2.0 * own.transport_speed)
        self.m.gripper(True)
        if not self.carried_check('transport'):
            return 'fail'
        p = self.place_tcp()
        return self.goto(np.array([p[0], p[1], max(p[2] + own.approach, self.grasp_world[2] + own.lift)]))

    def s_lower(self):
        if own.transport_speed > 0 and self.t_step == 0.0:     # [base] 경로는 transport 단계가 없으므로 여기서 하강 속도 제한 적용
            self.m.cart_speed = own.transport_speed
            self.m.ang_speed = min(self.m.ang_speed, 2.0 * own.transport_speed)
            self.metrics['lower_cart_speed_mps'] = own.transport_speed
        self.m.gripper(True)
        if not self.carried_check('lower'):
            return 'fail'
        r = self.goto(self.place_tcp())
        if self.t_step > 6.0 and not getattr(self, '_lw_dbg', False):
            self._lw_dbg = True
            tp, tq = self.tcp()
            links = {n: np.round(world_pose(self.rcfg['prim'] + '/' + n)[0], 3).tolist() for n in ('ur_forearm_link', 'ur_wrist_1_link', 'ur_wrist_2_link')}
            ang = math.degrees(2 * math.acos(min(1.0, abs(float(np.dot(tq, self.quat))))))
            log(f'lower 디버그: tcp={np.round(tp,4)} 목표={np.round(self.place_tcp(),4)} 자세오차={ang:.1f}° 트레이중심={self.pi["tray_center_xy"]} 링크={links}')
        return r

    def s_release(self):
        if own.edge_regrasp and own.place_at == 'tray' and hasattr(self, 'stall_pos'):
            # 부분 열기: 아래 손가락이 물체 밑에 있으므로 완전히 열면 트레이 바닥으로 내려간다
            self.m.grip_hold = self.stall_pos - self.grip_sign * math.radians(own.edge_release_deg)
            self.m.gripper(True)
            if self.t_step > 1.0:
                self.metrics['release_finger_deg'] = round(math.degrees(self.finger()), 2)
                self.metrics['release_mode'] = f'partial_open_{own.edge_release_deg}deg'
                return 'done'
            return 'running'
        self.m.grip_hold = None
        r = self.m.gripper(False)
        if r == 'done' or self.t_step > 4.0:
            self.m.cart_speed = gs.args.cart_speed
            self.m.ang_speed = gs.args.ang_speed
            self.metrics['release_finger_deg'] = round(math.degrees(self.finger()), 2)
            return 'done'
        return 'running'

    def s_retreat(self):
        rpath = (getattr(self, '_bt', None) or {}).get('retreat_path')
        if own.tray_mount == 'base' and rpath:            # [base] 계획에서 검사한 퇴각 경유점 그대로 (back/short/diag)
            i = getattr(self, '_ret_i', 0)
            if i >= len(rpath):
                return 'done'
            r = self.goto(rpath[i])
            if r == 'done':
                self._ret_i = i + 1
                self.metrics['retreat_tag'] = self._bt.get('retreat_tag')
                return 'done' if self._ret_i >= len(rpath) else 'running'
            return r
        if getattr(self, 'side_dir', None) is not None:      # 옆 잡기: 손가락 위가 몸체 → 들어온 방향으로 수평으로 먼저 빼고, 그다음 위로
            back = self.place_tcp() - own.approach * self.side_dir
            if not getattr(self, '_ret_h', False):
                r = self.goto(back)
                if r == 'done':
                    self._ret_h = True
                    return 'running'
                return r
            return self.goto(back + [0, 0, own.approach])
        return self.goto(self.place_tcp() + [0, 0, own.approach])

    def tray_track(self, name):
        """[측정] 베이스 트레이 실제 포즈 (차체 좌표) : 처음 대비 최대 이동/기울기 · 단계별."""
        tp = world_pose(TRAY_PATH)
        bp = world_pose(self.base_path)
        if tp is None or bp is None:
            return
        Rb = rotm(bp[1])
        pb = Rb.T @ (tp[0] - bp[0])
        zb = Rb.T @ q_rot(tp[1], np.array([0, 0, 1.0]))
        if not hasattr(self, '_tray0'):
            self._tray0 = (pb.copy(), zb.copy())
            self.metrics['base_tray_initial_base_frame_m'] = np.round(pb, 5).tolist()
        d = float(np.linalg.norm(pb - self._tray0[0]))
        ang = math.degrees(math.acos(float(np.clip(np.dot(zb, self._tray0[1]), -1, 1))))
        tm = self.metrics.setdefault('base_tray_motion', {})
        r = tm.setdefault(name, {'max_shift_mm': 0.0, 'max_tilt_deg': 0.0})
        r['max_shift_mm'] = round(max(r['max_shift_mm'], d * 1000), 3)
        r['max_tilt_deg'] = round(max(r['max_tilt_deg'], ang), 3)

    def base_place_judge(self, ip):
        """[판정 · 정답 포즈 사용 허용] 베이스 트레이 안착: 실제 트레이 포즈 기준 물체 메쉬 전체 footprint 가 안쪽 치수 안 ·
        최저점이 바닥 윗면 아래로 2 mm 넘게 안 들어감 · 물체-트레이 접촉 있음(바닥/벽) · 다른 환경 접촉 없음 · 2 s 동안 이동 ≤ 5 mm · 휴지 대비 기울기 ≤ 10°."""
        tp = world_pose(TRAY_PATH)
        ti = self.pi.get('base_tray', {}) if isinstance(self.pi.get('base_tray'), dict) else {}
        inner = ti.get('inner_size_m', [self.pi['tray_size'][0] - 0.016, self.pi['tray_size'][1] - 0.016])
        Pm = getattr(self, '_mesh_local', None)
        if Pm is None:
            Pm = self._mesh_local = item_mesh_points_local(stage().GetPrimAtPath(ITEM_PATH))
        W = ip[0] + Pm @ rotm(ip[1]).T
        Rt = rotm(tp[1])
        L = (W - tp[0]) @ Rt                                     # 트레이 로컬 (원점 = 바닥판 아랫면 중심)
        floor_local = own.base_tray_plate
        mx = float(np.max(np.abs(L[:, 0]) - inner[0] / 2))
        my = float(np.max(np.abs(L[:, 1]) - inner[1] / 2))
        low = float(L[:, 2].min() - floor_local)
        ic = self.monitor.item_contacts.get(self._cur_step(), {})
        tray_c = {k: v for k, v in ic.items() if 'place_tray' in k}
        other_c = {k: v for k, v in ic.items() if 'place_tray' not in k}
        last = [p for (t, p) in self.vhist if t >= self.t_step - 2.0]
        hold_move = float(max(np.linalg.norm(p - last[0]) for p in last)) if last else 9.0
        z0 = q_rot(self.rest_pose[1], np.array([0, 0, 1.0]))
        z1 = q_rot(ip[1], np.array([0, 0, 1.0]))
        tilt_rest = math.degrees(math.acos(float(np.clip(np.dot(z0, z1), -1, 1))))
        tray_tilt = math.degrees(math.acos(float(np.clip(q_rot(tp[1], np.array([0, 0, 1.0]))[2], -1, 1))))
        J = {'footprint_margin_x_m': round(-mx, 4), 'footprint_margin_y_m': round(-my, 4), 'item_lowest_above_tray_floor_mm': round(low * 1000, 2),
             'item_tray_contacts_verify': tray_c, 'item_other_contacts_verify': other_c, 'hold_2s_move_mm': round(hold_move * 1000, 2),
             'tilt_vs_rest_deg': round(tilt_rest, 2), 'tray_world_tilt_deg': round(tray_tilt, 3), 'n_mesh_pts': int(len(Pm)),
             'tray_pose_world': [np.round(tp[0], 4).tolist(), np.round(tp[1], 5).tolist()]}
        fails = []
        if mx > 0 or my > 0:
            fails.append('footprint_outside_inner')
        if low < -0.002:
            fails.append('item_below_floor')
        if not tray_c:
            fails.append('no_item_tray_contact')
        if other_c:
            fails.append('item_other_contact')
        if hold_move > 0.005:
            fails.append('hold_moved')
        if tilt_rest > 10.0:
            fails.append('tilt_gt_10deg')
        J['fails'] = fails
        self.metrics['base_place_judge'] = J
        return not fails, (fails[0] if fails else None)

    def support_place_judge(self, ip):
        """[판정 · 정답 포즈 사용 허용] 작업대(책상) 상판 안착: 물체 메쉬 전체 footprint 가 상판 사각형 안(걸침 0) ·
        최저점이 상판 윗면 아래로 2 mm 넘게 안 들어감 · 물체-상판(fixture) 실접촉 있음 · 다른 환경 접촉 없음 ·
        2 s 동안 이동 ≤ 5 mm · 휴지 대비 기울기 ≤ 10°."""
        Pm = getattr(self, '_mesh_local', None)
        if Pm is None:
            Pm = self._mesh_local = item_mesh_points_local(stage().GetPrimAtPath(ITEM_PATH))
        W = ip[0] + Pm @ rotm(ip[1]).T
        base = self.pi.get('support_pose') or world_pose(self.base_path)
        Rb2 = rotm(base[1])[:2, :2]
        is_flat = (own.support == 'flat' or ITEMS[own.item].get('support') == 'flat')
        if is_flat:
            rects = [own.flat_rect[i:i + 4] for i in range(0, len(own.flat_rect), 4)]
            rep = support_report((W[:, :2] - base[0][:2]) @ Rb2, rects)
            min_margin = float(rep['min_margin_m']) if rep['min_margin_m'] is not None else -1.0
        else:
            tc = self.table_place_center_xy()
            byaw = yaw_of(yaw_quat(base[1]))
            lt = np.array([gs.yaw_rot_xy(-byaw, v) for v in W[:, :2] - tc])
            min_margin = float(0.17 - np.max(np.abs(lt)))
            rep = {'min_margin_m': round(min_margin, 4), 'outside_frac': round(float((np.max(np.abs(lt), axis=1) > 0.17).mean()), 4), 'n_points': int(len(W))}
        low = float(W[:, 2].min() - own.support_height)
        ic = self.monitor.item_contacts.get(self._cur_step(), {})
        sup_c = {k: v for k, v in ic.items() if 'fixture' in k}
        other_c = {k: v for k, v in ic.items() if 'fixture' not in k}
        last = [p for (t, p) in self.vhist if t >= self.t_step - 2.0]
        hold_move = float(max(np.linalg.norm(p - last[0]) for p in last)) if last else 9.0
        z0 = q_rot(self.rest_pose[1], np.array([0, 0, 1.0]))
        z1 = q_rot(ip[1], np.array([0, 0, 1.0]))
        tilt_rest = math.degrees(math.acos(float(np.clip(np.dot(z0, z1), -1, 1))))
        J = {'footprint_report': rep, 'min_margin_m': round(min_margin, 4), 'item_lowest_above_support_mm': round(low * 1000, 2),
             'item_support_contacts_verify': sup_c, 'item_other_contacts_verify': other_c, 'hold_2s_move_mm': round(hold_move * 1000, 2),
             'tilt_vs_rest_deg': round(tilt_rest, 2), 'n_mesh_pts': int(len(Pm))}
        fails = []
        if min_margin < 0.0:
            fails.append('footprint_outside_support')
        if low < -0.002:
            fails.append('item_below_support')
        if not sup_c:
            fails.append('no_item_support_contact')
        if other_c:
            fails.append('item_other_contact')
        if hold_move > 0.005:
            fails.append('hold_moved')
        if tilt_rest > 10.0:
            fails.append('tilt_gt_10deg')
        J['fails'] = fails
        self.metrics['support_place_judge'] = J
        return not fails, (fails[0] if fails else None)

    def _start_round_trip_leg2(self, ip):
        """[왕복 2구간 전환] 1구간(작업대→트레이) 안착 통과 직후, 연속 물리로 2구간(트레이→작업대) 단계를 이어 붙인다."""
        self.metrics['leg1_support_to_tray'] = {k: self.metrics.get(k) for k in (
            'chosen', 'gt_comparison', 'lift_rise_min_m', 'hold_seconds', 'in_hand_rotation_max_deg',
            'base_transfer_plan', 'base_place_judge', 'place_item_tray_local_xy_m', 'place_item_tilt_deg')}
        self.metrics.pop('in_hand_rotation_max_deg', None)
        self.leg = 2
        self.pick_from = 'tray'
        self.place_target = 'support'
        if self.audit is not None:
            self.audit.pick_from = 'tray'
        self.rest_pose = (ip[0].copy(), ip[1].copy())
        self.rest_z = float(ip[0][2])
        self.m.cart_speed = gs.args.cart_speed
        self.m.ang_speed = gs.args.ang_speed
        self.m.grip_hold = None
        self.m._seg = None
        self.m._ik_prev = None
        self.quat = self.gq0
        for attr in ('_obs_target', '_obs_q', '_obs_look', '_obs_jq', '_obs_via_q', '_obs_via_done',
                     '_obs_risen', '_obs_rise_p', '_still', '_top_obs', '_top_pose_q', '_side',
                     '_side_joint', '_side_joint_q0', '_top_grasp_q_above', '_above_q0', '_bt',
                     '_bt_done', '_place', '_place_item_off', '_probe', 'W_meas', 'lw', 'ft_ref',
                     'fhist', 'tact_hist', 'stall_pos', 'tau', 'rel0', 'relq0', '_dist0', 'hold',
                     '_swing_a_done', '_back_via_done', '_rup', '_ret_i', '_ret_h', 'vhist',
                     '_jseq_key', '_jseq_idx',
                     '_Rp0', '_rel0', '_Rrel0', '_lw_dbg', '_dn_dbg', '_vb_dbg', 'side_dir', 'side_dir_place'):
            if hasattr(self, attr):
                delattr(self, attr)
        self.steps += [('rt_reopen', self.s_open)] + self._build_leg_steps('rt_')
        log('왕복 1구간(작업대→베이스 트레이) PASS → 2구간(베이스 트레이 재인식·파지 → 작업대 안착) 시작')

    def s_verify(self):
        ip = self.item_pose()
        self.vhist = getattr(self, 'vhist', [])
        self.vhist.append((self.t_step, ip[0].copy()))
        if self.t_step < (max(own.verify_seconds, 2.0) + 0.1 if own.tray_mount == 'base' else own.verify_seconds):
            return 'running'
        last = [p for (t, p) in self.vhist if t >= self.t_step - 0.5]
        speed = float(np.linalg.norm(last[-1] - last[0]) / 0.5)
        base = world_pose(self.base_path)
        tyaw = yaw_of(yaw_quat(base[1]))
        pad_touch = bool(self.pads_touch_item(self._cur_step()))
        tilt = math.degrees(math.acos(np.clip(q_rot(ip[1], np.array([0, 0, 1.0]))[2], -1, 1)))
        if self.place_target == 'support':
            base = self.pi.get('support_pose') or base
            is_flat = (own.support == 'flat' or ITEMS[own.item].get('support') == 'flat')
            Rb2 = rotm(base[1])[:2, :2]
            if is_flat:
                rects = [own.flat_rect[i:i + 4] for i in range(0, len(own.flat_rect), 4)]
                bxy = ((ip[0][:2] - base[0][:2]) @ Rb2).reshape(1, 2)
                inside = (support_report(bxy, rects)['min_margin_m'] or -1.0) > 0.0
            else:
                d_sup = gs.yaw_rot_xy(-tyaw, ip[0][:2] - self.table_place_center_xy())
                inside = abs(d_sup[0]) < 0.17 and abs(d_sup[1]) < 0.17
            z_ok = own.support_height - 0.01 < ip[0][2] < own.support_height + 0.30
            d_tbl = ip[0][:2] - self.table_place_center_xy()
            self.metrics.update(place_item_support_offset_xy_m=np.round(d_tbl, 4).tolist(), place_item_z_m=round(float(ip[0][2]), 4),
                                place_speed_mps=round(speed, 4), place_inside_support=bool(inside), place_pad_touch_after_release=pad_touch,
                                place_item_tilt_deg=round(tilt, 1))
            ok = inside and z_ok and speed < 0.01 and not pad_touch
            oks, whys = self.support_place_judge(ip)
            if ok and not oks:
                self.metrics['place_success'] = False
                self.metrics['place_at'] = self.place_target
                self.end(False, f'support_place_{whys}')
                return 'done'
            self.metrics['place_success'] = bool(ok)
            self.metrics['place_at'] = self.place_target
            self.end(ok, 'pass' if ok else ('place_outside_support' if not inside else
                                            ('place_unstable' if speed >= 0.01 else ('fingers_still_touching' if pad_touch else 'place_z_bad'))))
            return 'done'
        d = ip[0][:2] - np.array(self.pi['tray_center_xy'])
        loc = gs.yaw_rot_xy(-tyaw, d)
        inside = abs(loc[0]) < self.pi['tray_size'][0] / 2 and abs(loc[1]) < self.pi['tray_size'][1] / 2
        z_ok = own.tray_top - 0.01 < ip[0][2] < own.tray_top + 0.25
        if self.place_target == 'pick':
            # 같은 상판 제자리: 처음 놓인 위치(판정용 실제 포즈)에서 xy 3 cm 이내 · 상판 위
            p0 = np.array(self.metrics.get('edge_item_xy_before_grasp') if own.edge_regrasp else self.metrics.get('item_rest_world_xy', ip[0][:2]))
            dxy = float(np.linalg.norm(ip[0][:2] - p0))
            self.metrics['place_back_dxy_m'] = round(dxy, 4)
            inside = dxy < 0.03
            z_ok = own.support_height - 0.01 < ip[0][2] < own.support_height + 0.25
        self.metrics.update(place_item_tray_local_xy_m=np.round(loc, 4).tolist(), place_item_z_m=round(float(ip[0][2]), 4),
                            place_speed_mps=round(speed, 4), place_inside_tray=bool(inside), place_pad_touch_after_release=pad_touch,
                            place_item_tilt_deg=round(tilt, 1))
        ok = inside and z_ok and speed < 0.01 and not pad_touch
        if own.tray_mount == 'base':
            okb, whyb = self.base_place_judge(ip)
            if ok and not okb:
                self.metrics['place_success'] = False
                self.metrics['place_at'] = self.place_target
                self.end(False, f'base_place_{whyb}')
                return 'done'
        self.metrics['place_success'] = bool(ok)
        self.metrics['place_at'] = self.place_target
        if ok and own.round_trip and self.leg == 1:
            self._start_round_trip_leg2(ip)
            return 'done'
        self.end(ok, 'pass' if ok else (('place_outside_tray' if self.place_target == 'tray' else 'place_back_moved') if not inside else
                                        ('place_unstable' if speed >= 0.01 else ('fingers_still_touching' if pad_touch else 'place_z_bad'))))
        return 'done'

    def force_log(self, name):
        """[측정] 매 tick: 명령(목표 N · 손가락 위치 오프셋) 과 시뮬 접촉 보고(측별 법선/접선 N · 침투) · 물체-TCP 상대 이동 · TCP 가속.
        명령 단위와 측정 단위를 섞지 않는다: drive 는 위치 목표(rad) + 강성/최대힘(USD drive 단위), 측정은 PhysX 접촉 임펄스/dt."""
        mon = self.monitor
        row = {'sim_s': round(self.sim_t, 4), 'step': name,
               'cmd_target_contact_N': round(float(getattr(self, 'f_target', float('nan'))), 3),
               'cmd_finger_offset_deg': round(math.degrees(self.m.grip_hold - self.stall_pos), 4) if (getattr(self.m, 'grip_hold', None) is not None and hasattr(self, 'stall_pos')) else '',
               'finger_deg': round(math.degrees(self.finger()), 4)}
        for sd in ('L', 'R'):
            rec = mon.force_detail.get(sd)
            fresh = rec is not None and mon.ncall - rec[0] <= 1
            row[f'Fn_{sd}_N'] = round(rec[1], 3) if fresh else 0.0
            row[f'Ft_{sd}_N'] = round(rec[2], 3) if fresh else 0.0    # PhysX 보고 임펄스가 법선만이면 항상 0 → N/A 로 해석
            row[f'sep_min_{sd}_mm'] = round(rec[4] * 1000, 3) if fresh else ''
            row[f'npts_{sd}'] = rec[5] if fresh else 0
            # 접촉 법선 수직 성분 |n_z| (0 = 수평으로 누름 · 클수록 쐐기처럼 위/아래로 밀어냄) · 접촉점 높이 (받침 윗면 기준 mm)
            row[f'nz_{sd}'] = round(rec[6], 3) if fresh else ''
            psurf_f = self.pick_surface_z()
            row[f'cz_min_{sd}_mm'] = round((rec[7] - psurf_f) * 1000, 2) if fresh else ''
            row[f'cz_mean_{sd}_mm'] = round((rec[8] - psurf_f) * 1000, 2) if fresh else ''
        tp, tq = self.tcp()
        ip, iq = self.item_pose()
        # 패드 평행성: 각 패드 자세를 TCP 기준으로 (squeeze 시작 대비 회전각) + 좌우 패드 상대 회전각
        Rt = rotm(tq)
        Rp = {}
        for sd, nm in (('L', 'left'), ('R', 'right')):
            pp = world_pose(f"{self.rcfg['prim']}/gripper_{nm}_inner_finger_pad")
            Rp[sd] = Rt.T @ rotm(pp[1])
        if not hasattr(self, '_Rp0') and name == 'squeeze':
            self._Rp0 = {k: v.copy() for k, v in Rp.items()}
        def _ang(R):
            return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))
        if hasattr(self, '_Rp0'):
            for sd in ('L', 'R'):
                row[f'pad_tilt_{sd}_deg'] = round(_ang(Rp[sd] @ self._Rp0[sd].T), 3)
            row['pad_LR_rel_deg'] = round(_ang((Rp['L'] @ self._Rp0['L'].T) @ (Rp['R'] @ self._Rp0['R'].T).T), 3)
        rel = rotm(tq).T @ (ip - tp)
        Rrel = rotm(tq).T @ rotm(iq)                                # 물체 자세 (TCP 기준)
        if not hasattr(self, '_rel0') and name == 'squeeze':
            self._rel0 = rel.copy()
            self._Rrel0 = Rrel.copy()
        if hasattr(self, '_Rrel0'):
            dR = Rrel @ self._Rrel0.T                                # TCP 기준 물체 회전 변화
            ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2))))
            ax = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]])
            ax = ax / (np.linalg.norm(ax) + 1e-12)
            row['item_rot_tcp_deg'] = round(ang, 3)
            row['rot_axis_close'] = round(float(ax @ self.gm.close_ax), 3)     # 회전축 성분: 닫힘 · 패드 폭 · 손끝
            row['rot_axis_width'] = round(float(ax @ self.gm.width_ax), 3)
            row['rot_axis_app'] = round(float(ax @ self.gm.app_ax), 3)
        row['item_rel_tcp_shift_mm'] = round(float(np.linalg.norm(rel - self._rel0)) * 1000, 3) if hasattr(self, '_rel0') else ''
        # 기준 명시: item_rel_tcp_shift_mm = squeeze 시작 대비 누적. 아래 step_* = 각 단계 첫 틱 대비 (방향 포함, TCP 축 성분)
        if hasattr(self, '_rel0'):
            d0 = (rel - self._rel0) * 1000
            row['cum_d_close_mm'] = round(float(d0 @ self.gm.close_ax), 3)
            row['cum_d_width_mm'] = round(float(d0 @ self.gm.width_ax), 3)
            row['cum_d_app_mm'] = round(float(d0 @ self.gm.app_ax), 3)
        if getattr(self, '_step_ref_name', None) != name:
            self._step_ref_name = name
            self._rel_s0 = rel.copy()
            self._Rrel_s0 = Rrel.copy()
        ds = (rel - self._rel_s0) * 1000
        row['step_d_close_mm'] = round(float(ds @ self.gm.close_ax), 3)
        row['step_d_width_mm'] = round(float(ds @ self.gm.width_ax), 3)
        row['step_d_app_mm'] = round(float(ds @ self.gm.app_ax), 3)
        row['step_shift_mm'] = round(float(np.linalg.norm(ds)), 3)
        dRs = Rrel @ self._Rrel_s0.T
        row['step_rot_deg'] = round(math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dRs) - 1) / 2)))), 3)
        h = getattr(self, '_tcp_hist', [])
        h.append((self.sim_t, tp.copy()))
        self._tcp_hist = h[-3:]
        if len(self._tcp_hist) == 3:
            (t0, p0), (t1, p1), (t2, p2) = self._tcp_hist
            if t2 > t1 > t0:
                a = 2 * ((p2 - p1) / (t2 - t1) - (p1 - p0) / (t1 - t0)) / (t2 - t0)
                row['tcp_acc_mps2'] = round(float(np.linalg.norm(a)), 3)
        self.ftrace = getattr(self, 'ftrace', [])
        self.ftrace.append(row)

    def q_actual(self):
        return self.m.robot.get_dof_positions(dof_indices=self.m.arm).numpy()[0].astype(float)

    def self_monitor(self, name):
        """[실행 감시] 실제 관절각으로 자기 충돌 여유 · 자세 기록 (단계별 최저값)."""
        base = world_pose(self.base_path)
        self.m.ik.set_robot_base_pose(*world_pose(self.m.base))        # FK 기준 = UR base_link · 차체 상자는 차체 포즈 기준
        qa = self.q_actual()
        c = self.sc.clearance(qa, base)
        try:                                                # 관절 한계 여유 (USD/articulation 한계 기준, deg)
            if not hasattr(self, '_qlim'):
                self._qlim = np.asarray(self.m.limits[self.m.arm], float)          # arm_motion 이 articulation 에서 읽은 한계 (rad)
                self.metrics['joint_limits_deg'] = np.degrees(self._qlim).round(1).tolist()
            mg = np.minimum(qa - self._qlim[:, 0], self._qlim[:, 1] - qa)
            c['joint_limit_margin_min_deg'] = round(float(np.degrees(mg.min())), 1)
            c['joint_limit_margin_joint'] = int(np.argmin(mg))
            if c['joint_limit_margin_min_deg'] < self.metrics.get('joint_limit_margin_min_deg', 1e9):
                self.metrics['joint_limit_margin_min_deg'] = c['joint_limit_margin_min_deg']
                self.metrics['joint_limit_margin_at'] = [name, c['joint_limit_margin_joint']]
        except Exception as exc:  # noqa: BLE001
            self.metrics['joint_limit_error'] = f'{type(exc).__name__}: {exc}'
        if getattr(self, 'msc', None) is not None and (self.frame % 12 == 0 or c['min_clear_m'] < 0.05):
            try:
                mc = self.msc.clearance()
                c.update(mc)
                cmp_ = self.metrics.setdefault('sphere_vs_mesh', [])
                if len(cmp_) < 400:
                    cmp_.append([name, round(self.sim_t, 2), c['min_clear_m'], c.get('tool_cam_vs_arm_m'), mc['mesh_min_vertex_dist_m'],
                                 mc['mesh_pair'], sum(v or 0 for v in mc['tool_pts_inside_arm_hull'].values())])
                ms = self.metrics.setdefault('mesh_clear_by_step', {})
                if name not in ms or mc['mesh_min_vertex_dist_m'] < ms[name]['mesh_min_vertex_dist_m']:
                    ms[name] = dict(mc, sphere_min_clear_m=c['min_clear_m'], q_deg=c.get('q_deg'))
            except Exception as exc:  # noqa: BLE001
                self.metrics['mesh_selfcheck_error'] = f'{type(exc).__name__}: {exc}'
        st = self.metrics.setdefault('self_clearance_by_step', {})
        old = st.get(name)
        if old is None or c['min_clear_m'] < old['min_clear_m']:
            st[name] = c
        if old is not None and c['elbow_above_mid_m'] < old.get('elbow_min_m', 9):
            st[name]['elbow_min_m'] = c['elbow_above_mid_m']
        if c['min_clear_m'] < self.metrics.get('self_clear_min_m', 9):
            self.metrics['self_clear_min_m'] = c['min_clear_m']
            self.metrics['self_clear_min_at'] = [name, c['pair']]

    def tick(self):
        self.frame += 1
        now = float(self.world.current_time)
        dt = now - self._last if self._last is not None else 1 / 60
        self._last = now
        self.sim_t += dt if 0 < dt < 0.1 else 1 / 60
        name, fn = self.steps[self.i]
        self.m.trace_step = name
        if self.monitor:
            self.monitor.step = name
        prim = stage().GetPrimAtPath(ITEM_PATH)
        rb = UsdPhysics.RigidBodyAPI(prim)
        if not rb or rb.GetKinematicEnabledAttr().Get():
            self.end(False, 'item_not_dynamic')
            return
        if hasattr(self, 'base0'):
            drift = float(np.linalg.norm(world_pose(self.base_path)[0][:2] - self.base0[:2]))
            self.metrics['base_drift_max_m'] = round(max(self.metrics.get('base_drift_max_m', 0.0), drift), 4)
            if drift > 0.05:
                self.end(False, 'base_moved')
                return
        if hasattr(self, 'rest_z'):
            self.sample()
        bstep = self._base_step(name)
        if bstep in ('close', 'squeeze', 'probe', 'lift', 'hold', 'transport', 'raise', 'swing', 'lower', 'release'):
            self.force_log(name)
        if own.tray_mount == 'base' and not self.carry_only and self.frame % 4 == 0:
            self.tray_track(name)
        if own.record > 0:
            if not hasattr(self, 'rec_cams') and name not in ('settle',):
                self.rec_setup()
            elif hasattr(self, 'rec_cams') and self.frame % own.record == 0:
                self.rec_grab(name)
        if getattr(self, 'sc', None) is not None and self.frame % 4 == 0:
            self.self_monitor(name)
        if own.grip == 'force' and hasattr(self, 'tau') and bstep in ('squeeze', 'probe', 'lift', 'hold', 'transport', 'raise', 'swing', 'lower'):
            self.force_servo()
        r = fn()
        if self.finished:
            return
        if r == 'done':
            self.metrics['steps_done'].append([name, round(self.t_step, 2)])
            log(f'단계 완료 {name} ({self.t_step:.1f}s)')
            if own.record > 0 and hasattr(self, 'rec_cams'):
                self.rec_grab(f'done-{name}')
            self.i += 1
            self.t_step = 0.0
            if self.i >= len(self.steps):
                self.end(own.capture_only, 'capture_only' if own.capture_only else 'internal_no_verdict')
            return
        if r == 'fail':
            self.end(False, f'ik_fail_{name}')
            return
        self.t_step += dt if 0 < dt < 0.1 else 1 / 60
        lim = own.step_timeout if bstep != 'settle' else 8.0
        seg = getattr(self.m, '_seg', None)
        if seg and seg.get('kind') == 'joint' and bstep in ('swing', 'swing_back', 'above', 'observe', 'observe_side'):   # 관절 min-jerk 계획 시간 + 여유 (느린 회전 속도에서 계획대로 끝날 수 있게)
            lim = max(lim, float(seg.get('T', 0.0)) * (2.0 if bstep == 'swing' else 1.0) + 5.0)
        if self.t_step > lim:
            self.end(False, f'timeout_{name}')


def summarize_force(rows):
    """단계별 측정 요약: 측별 법선력 중앙값 · 최대(peak) · 마지막 tick, 목표(명령) 마지막 값, 최대 침투, 최대 상대 이동, 최대 TCP 가속.
    peak / 단일 tick / 목표를 분리 (목표와 측정이 다르면 제어가 목표를 따라가지 못한 것)."""
    out = {}
    steps = []
    for r in rows:
        if r['step'] not in steps:
            steps.append(r['step'])
    for st in steps:
        rr = [r for r in rows if r['step'] == st]
        d = {'n_ticks': len(rr)}
        for sd in ('L', 'R'):
            fn = np.array([r[f'Fn_{sd}_N'] for r in rr], float)
            ft = np.array([r[f'Ft_{sd}_N'] for r in rr], float)
            fz = fn[fn > 0]
            d[f'Fn_{sd}_median_N'] = round(float(np.median(fz)), 2) if len(fz) else 0.0
            d[f'Fn_{sd}_peak_N'] = round(float(fn.max()), 2) if len(fn) else 0.0
            d[f'Fn_{sd}_last_N'] = round(float(fn[-1]), 2) if len(fn) else 0.0
            d[f'Ft_{sd}_median_N'] = round(float(np.median(ft[fn > 0])), 2) if len(fz) else 0.0
            d[f'contact_frac_{sd}'] = round(float((fn > 0).mean()), 3) if len(fn) else 0.0
            nz = [r[f'nz_{sd}'] for r in rr if r.get(f'nz_{sd}', '') != '']
            d[f'nz_{sd}_median'] = round(float(np.median(nz)), 3) if nz else None
            cz = [r[f'cz_mean_{sd}_mm'] for r in rr if r.get(f'cz_mean_{sd}_mm', '') != '']
            d[f'cz_mean_{sd}_mm_median'] = round(float(np.median(cz)), 2) if cz else None
            sp = [r[f'sep_min_{sd}_mm'] for r in rr if r[f'sep_min_{sd}_mm'] != '']
            d[f'sep_min_{sd}_mm'] = round(float(min(sp)), 2) if sp else None
        tg = [r['cmd_target_contact_N'] for r in rr if r['cmd_target_contact_N'] == r['cmd_target_contact_N']]
        d['cmd_target_last_N'] = tg[-1] if tg else None
        sh = [r['item_rel_tcp_shift_mm'] for r in rr if r['item_rel_tcp_shift_mm'] != '']
        d['item_rel_tcp_shift_max_mm'] = round(float(max(sh)), 2) if sh else None
        pt = [max(r.get('pad_tilt_L_deg', 0) or 0, r.get('pad_tilt_R_deg', 0) or 0) for r in rr if r.get('pad_tilt_L_deg', '') != '']
        d['pad_tilt_max_deg'] = round(float(max(pt)), 2) if pt else None
        ro = [r['item_rot_tcp_deg'] for r in rr if r.get('item_rot_tcp_deg', '') != '']
        d['item_rot_tcp_max_deg'] = round(float(max(ro)), 2) if ro else None
        for k in ('step_shift_mm', 'step_rot_deg'):
            v = [r[k] for r in rr if r.get(k, '') != '']
            d[k + '_max'] = round(float(max(v)), 3) if v else None
        if rr and rr[-1].get('step_d_close_mm', '') != '':
            d['step_d_last_mm'] = [rr[-1]['step_d_close_mm'], rr[-1]['step_d_width_mm'], rr[-1]['step_d_app_mm']]   # (close, width, app) 단계 시작 대비
        if rr and rr[-1].get('cum_d_close_mm', '') != '':
            d['cum_d_last_mm'] = [rr[-1]['cum_d_close_mm'], rr[-1]['cum_d_width_mm'], rr[-1]['cum_d_app_mm']]      # squeeze 시작 대비
        ac = [r['tcp_acc_mps2'] for r in rr if r.get('tcp_acc_mps2', '') != '']
        d['tcp_acc_p95_mps2'] = round(float(np.percentile(ac, 95)), 2) if ac else None
        out[st] = d
    return out


def build_arm_pedestal(st, root, dz):
    """[세션 · 하드웨어 커스텀 근사] 협동로봇 받침대(robot riser/pedestal) — 산업·연구 현장 일반 구성:
    하부 베이스 플레이트(강판, 볼트 4) + 알루미늄 압출 프로파일 기둥(T-슬롯) + 삼각 보강 리브(거싯) 4
    + 상부 어댑터 플랜지(UR10e 베이스 Ø190 mm 대응 Ø200 mm 원판). 충돌: 플레이트·기둥·리브·플랜지 (T-슬롯·볼트는 표시만).
    UR 베이스 밑면과 3 mm 간격 (자기충돌 감사 오검출 방지)."""
    steel, alu, dark, slot = (0.24, 0.25, 0.27), (0.74, 0.76, 0.79), (0.13, 0.13, 0.15), (0.30, 0.31, 0.33)
    plate_t, flange_t, gap = 0.015, 0.015, 0.003
    col_w, base_w = 0.14, 0.24
    z_top = dz - gap
    z_col0, z_col1 = plate_t, z_top - flange_t
    UsdGeom.Xform.Define(st, root)
    parts = []

    def box(name, c, size, color, coll=True):
        g = UsdGeom.Cube.Define(st, f'{root}/{name}')
        g.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(g.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(*c))
        xf.AddScaleOp().Set(Gf.Vec3d(*size))
        g.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if coll:
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())
        parts.append(name)

    def cyl(name, c, r, h, color, coll=True):
        g = UsdGeom.Cylinder.Define(st, f'{root}/{name}')
        g.CreateRadiusAttr(r); g.CreateHeightAttr(h); g.CreateAxisAttr('Z')
        UsdGeom.Xformable(g.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(*c))
        g.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if coll:
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())
        parts.append(name)

    box('base_plate', (0, 0, plate_t / 2), (base_w, base_w, plate_t), steel)
    for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        cyl(f'base_bolt_{k}', (sx * 0.1, sy * 0.1, plate_t + 0.004), 0.008, 0.008, dark, coll=False)
    hcol = z_col1 - z_col0
    box('column', (0, 0, (z_col0 + z_col1) / 2), (col_w, col_w, hcol), alu)
    for f, (ax, sgn) in enumerate((('x', 1), ('x', -1), ('y', 1), ('y', -1))):     # T-슬롯 홈 (각 면 2줄, 표시만)
        for o in (-0.035, 0.035):
            c = (sgn * (col_w / 2 + 0.0005), o, (z_col0 + z_col1) / 2) if ax == 'x' else (o, sgn * (col_w / 2 + 0.0005), (z_col0 + z_col1) / 2)
            sz = (0.002, 0.008, hcol * 0.98) if ax == 'x' else (0.008, 0.002, hcol * 0.98)
            box(f'tslot_{f}_{"a" if o < 0 else "b"}', c, sz, slot, coll=False)
    gl, gh, gt = (base_w - col_w) / 2 - 0.005, min(0.09, hcol * 0.5), 0.01          # 삼각 거싯: 기둥 면 중앙 → 플레이트 쪽
    for f, ang in enumerate((0.0, 90.0, 180.0, 270.0)):
        m = UsdGeom.Mesh.Define(st, f'{root}/gusset_{f}')
        x0 = col_w / 2
        pts = [(x0, -gt / 2, z_col0), (x0 + gl, -gt / 2, z_col0), (x0, -gt / 2, z_col0 + gh),
               (x0, gt / 2, z_col0), (x0 + gl, gt / 2, z_col0), (x0, gt / 2, z_col0 + gh)]
        m.CreatePointsAttr([Gf.Vec3f(*q) for q in pts])
        m.CreateFaceVertexCountsAttr([3, 3, 4, 4, 4])
        m.CreateFaceVertexIndicesAttr([0, 2, 1, 3, 4, 5, 0, 1, 4, 3, 1, 2, 5, 4, 0, 3, 5, 2])
        UsdGeom.Xformable(m.GetPrim()).AddRotateZOp().Set(ang)
        m.CreateDisplayColorAttr([Gf.Vec3f(*steel)]); m.CreateDoubleSidedAttr(True)
        UsdPhysics.CollisionAPI.Apply(m.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr('convexHull')
        parts.append(f'gusset_{f}')
    cyl('top_flange', (0, 0, z_top - flange_t / 2), 0.10, flange_t, dark)
    for k in range(4):                                                              # UR 베이스 고정 볼트 (표시만)
        a = math.radians(45 + 90 * k)
        cyl(f'flange_bolt_{k}', (0.085 * math.cos(a), 0.085 * math.sin(a), z_top + 0.0), 0.005, 0.002, slot, coll=False)
    return {'path': root, 'kind': 'robot riser: 베이스 플레이트 + 압출 프로파일 기둥(T-슬롯) + 거싯 4 + 어댑터 플랜지',
            'base_plate_m': [base_w, base_w, plate_t], 'column_m': [col_w, col_w, round(hcol, 4)], 'gusset_m': [round(gl, 3), round(gh, 3), gt],
            'top_flange_d_m': 0.20, 'top_gap_to_ur_m': gap, 'parts': parts}


def raise_arm_mount(st, robot_prim, dz):
    """[세션 한정 · 하드웨어 커스텀 근사] UR 받침대를 dz m 높임.
    UR 은 mid_mount 강체에 ur_base_joint(고정)로 달려 있음 → ur_base_joint localPos0.z += dz,
    ur_base_link 에서 관절 그래프로 이어진 모든 강체(팔·그리퍼·D455) xformOp:translate z += dz (초기 자세 일치),
    mid_mount 위에 받침 기둥 충돌체/시각(dz - 5 mm, 0.18 m 각) 추가. 팀 USD 저장 안 함."""
    from collections import defaultdict, deque
    jdir = st.GetPrimAtPath(f'{robot_prim}/joints')
    adj = defaultdict(list)
    ubj = None
    for jp in Usd.PrimRange(jdir):
        if not jp.IsA(UsdPhysics.Joint):
            continue
        j = UsdPhysics.Joint(jp)
        b0 = [str(t) for t in j.GetBody0Rel().GetTargets()]
        b1 = [str(t) for t in j.GetBody1Rel().GetTargets()]
        if b0 and b1:
            adj[b0[0]].append(b1[0]); adj[b1[0]].append(b0[0])
        if jp.GetName() == 'ur_base_joint':
            ubj = jp
    start, stop = f'{robot_prim}/ur_base_link', f'{robot_prim}/mid_mount'
    if ubj is None or not st.GetPrimAtPath(stop):
        raise SystemExit('ur_base_joint / mid_mount 없음 · --arm-raise 적용 불가')
    seen, dq = {start}, deque([start])
    while dq:
        a = dq.popleft()
        for b in adj[a]:
            if b != stop and b not in seen:
                seen.add(b); dq.append(b)
    moved = []
    # 강체 초기 위치는 루트 레이어(메모리 · 저장 안 함)에 기록한다:
    # 세션 레이어(최강 의견)에 쓰면 PhysX→USD 동기화 쓰기가 가려져 화면과 world_pose 가 초기 자세에 고정된다.
    with Usd.EditContext(st, st.GetRootLayer()):
        for path in sorted(seen):
            pr = st.GetPrimAtPath(path)
            t = pr.GetAttribute('xformOp:translate')
            if t and t.Get() is not None:
                v = t.Get()
                t.Set(type(v)(v[0], v[1], v[2] + dz))
                moved.append(path.split('/')[-1])
                continue
            m = pr.GetAttribute('xformOp:transform')
            if m and m.Get() is not None:
                M = Gf.Matrix4d(m.Get())
                tr = M.ExtractTranslation()
                M.SetTranslateOnly(Gf.Vec3d(tr[0], tr[1], tr[2] + dz))
                m.Set(M)
                moved.append(path.split('/')[-1])
    with Usd.EditContext(st, st.GetSessionLayer()):
        a = ubj.GetAttribute('physics:localPos0')
        v = a.Get()
        a.Set(Gf.Vec3f(float(v[0]), float(v[1]), float(v[2]) + dz))
        ped = build_arm_pedestal(st, f'{stop}/arm_pedestal', dz)
    return {'dz_m': dz, 'moved_bodies': len(moved), 'moved_sample': moved[:8], 'ur_base_joint_localPos0_z': float(v[2]) + dz,
            'pedestal': ped, 'saved_to_usd': False}


def main():
    t0 = time.monotonic()
    result = {'verdict': 'ERROR', 'reason': '', 'args': {k: v for k, v in vars(own).items() if k != 'profile'}, 'profile': own.profile, 'gs_args': {k: v for k, v in vars(gs.args).items()}}
    code = 2
    run = None
    try:
        if own.profile.get('graspable') is False:
            raise gs.Abort('excluded_by_profile', own.profile.get('exclude_reason', ''))
        for p in (own.usd, ITEMS[own.item]['usd']):
            if not os.path.isfile(p):
                raise gs.Abort('scene_open_failed', p)
        from isaacsim.core.api import World
        from isaacsim.core.utils.stage import open_stage
        if not open_stage(os.path.abspath(own.usd)):
            raise gs.Abort('scene_open_failed', own.usd)
        cfg = gs.load_config()
        cfg['grasp_mode'] = 'physics'
        rcfg = dict(cfg['robots'][0])
        st = stage()
        gains, dtype = gs.check_gain()
        gs.deactivate_ros_graphs()
        with Usd.EditContext(st, st.GetSessionLayer()):
            st.GetPrimAtPath(gs.GAIN_JOINT).GetAttribute('drive:angular:physics:maxForce').Set(float(gs.args.finger_max_force))
        gs.override_arm_gains(rcfg['prim'])
        if own.grip == 'force':
            with Usd.EditContext(st, st.GetSessionLayer()):
                j = st.GetPrimAtPath(gs.GAIN_JOINT)
                j.GetAttribute('drive:angular:physics:stiffness').Set(float(own.finger_stiffness))
                j.GetAttribute('drive:angular:physics:maxForce').Set(float(own.finger_force_limit))
            result['finger_drive_force_mode_runtime_only'] = {'stiffness': own.finger_stiffness, 'maxForce': own.finger_force_limit,
                                                               'saved_to_usd': False}
        if own.arm_raise:
            result['arm_raise_runtime_only'] = raise_arm_mount(st, rcfg['prim'], own.arm_raise)
            log(f"UR 받침대 세션 상향 {own.arm_raise} m: {result['arm_raise_runtime_only']['moved_bodies']} 강체 이동 + 받침 기둥")
        if not own.keep_instanced_visuals:
            result['deinstanced_visuals_runtime_only'] = deinstance_link_visuals(st, rcfg['prim'])
        if gs.args.mimic_freq or own.mimic_damping is not None:     # 손끝(inner finger) mimic 제약 강성/감쇠 · 세션만 (실제 2F-140 은 4절 링크로 단단)
            before = grasp_diag.mimic_report(st, rcfg['prim'])
            with Usd.EditContext(st, st.GetSessionLayer()):
                for name in before:
                    jp = st.GetPrimAtPath(f"{rcfg['prim']}/joints/{name}")
                    if gs.args.mimic_freq:
                        jp.GetAttribute(grasp_diag.MIMIC_ATTR).Set(float(gs.args.mimic_freq))
                    if own.mimic_damping is not None:
                        jp.GetAttribute('physxMimicJoint:rotX:dampingRatio').Set(float(own.mimic_damping))
            result['mimic_override_runtime_only'] = {'before': before, 'after': grasp_diag.mimic_report(st, rcfg['prim']), 'saved_to_usd': False}
            log(f"손끝 mimic 세션 override: freq={gs.args.mimic_freq or 'USD'} damping={own.mimic_damping}")
        if own.pad_model == 'rubber':
            result['pad_model_runtime_only'] = apply_rubber_pads(st, rcfg['prim'])
        if own.pad_cap in ('flat', 'taper'):
            if own.pad_model != 'rubber':
                raise SystemExit('--pad-cap 은 --pad-model rubber(기본) 와 함께 써야 합니다')
            result['rubber_cap_runtime_only'] = attach_rubber_caps(st, rcfg['prim'])
        pads = grasp_diag.PadGap(st, rcfg['prim'])
        monitor = Monitor(st, rcfg['prim'])
        base_path = robot_base_path(rcfg)
        base = world_pose(base_path)
        gq0 = q_mul(yaw_quat(base[1]), np.array(cfg['arm']['grasp_quat'], dtype=float))
        place_info, yaw0 = place_scene(rcfg, base, gq0)
        with Usd.EditContext(st, st.GetSessionLayer()):                    # 물체 쪽 접촉 보고 (물체-환경 충돌 판정용)
            for pr in Usd.PrimRange(st.GetPrimAtPath(ITEM_PATH)):
                if pr.HasAPI(UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxContactReportAPI.Apply(pr).CreateThresholdAttr(0.0)
        result['placement'] = place_info
        audit = floor = None
        nstep = 0
        if own.collision_audit:                  # [Codex physics_collision] 자기충돌 켬 + 카메라/브래킷 충돌체 + 조립 접면만 필터 · 전 구간 접촉 감사
            import physics_collision as pcol
            result['collision_coverage'] = pcol.configure_physics(st, rcfg['prim'], ITEM_PATH)
            floor = pcol.FloorClearance(st, rcfg['prim'], ITEM_PATH) if hasattr(pcol, 'FloorClearance') else None
        import arm_motion as am
        home_q = np.array(am._HOME, float)
        if own.spanner_080:
            home_q[0] = math.pi
        if own.start_home:
            with Usd.EditContext(st, st.GetSessionLayer()):
                for jn, qr in zip(gs.OFFICIAL_ARM_DRIVES, home_q):
                    jp = st.GetPrimAtPath(f"{rcfg['prim']}/joints/{jn}")
                    if jp.IsValid():
                        deg = float(math.degrees(qr))
                        js = PhysxSchema.JointStateAPI.Apply(jp, 'angular')
                        js.CreatePositionAttr().Set(deg)
                        js.CreateVelocityAttr().Set(0.0)
                        tp_attr = jp.GetAttribute('drive:angular:physics:targetPosition')
                        if tp_attr:
                            tp_attr.Set(deg)
        world = World(physics_dt=1.0 / 240.0, rendering_dt=1.0 / 60.0, stage_units_in_meters=1.0)
        world.reset()
        m = gs.StandaloneArmMotion(world, rcfg, cfg, 'previous', 'smooth', gs.args.cart_speed, gs.args.ang_speed, gs.args.joint_speed)
        if not m._ready():
            raise gs.Abort('arm_init_failed', '')
        m.attach_physics(world)
        if own.start_home:
            qh0 = home_q.copy()
            m.robot.set_dof_positions(qh0[None, :], dof_indices=m.arm)
            m.robot.set_dof_velocities(np.zeros((1, len(qh0))), dof_indices=m.arm)
            m.robot.set_dof_position_targets(qh0[None, :], dof_indices=m.arm)
            m._q_cmd, m._interp, m._seg = qh0.copy(), None, None
            monitor.data.clear()
            monitor.item_contacts.clear()
        if own.collision_audit:
            import physics_collision as pcol
            audit = pcol.CollisionAudit(st, rcfg['prim'], ITEM_PATH, pick_from=own.pick_from)
        run = Run(world, m, rcfg, cfg, base_path, gq0, place_info, monitor, pads, home_q=home_q, audit=audit)
        if own.spanner_080:
            run.metrics['start_pose'] = 'home_before_physics'
            run.metrics['start_arm_deg'] = np.rad2deg(m._positions(m.arm).astype(float)).round(2).tolist()
            log(f"시작 팔 관절 (deg): {run.metrics['start_arm_deg']}")
        if not own.headless:                      # GUI: 뷰포트를 로봇 · 베이스 트레이 · 픽업 상판이 함께 보이게
            try:
                from isaacsim.core.utils.viewports import set_camera_view
                bp, bq = world_pose(base_path)
                Rb_ = rotm(bq)
                set_camera_view(eye=(bp + Rb_ @ np.array([0.9, -1.6, 1.3])).tolist(),
                                target=(bp + Rb_ @ np.array([0.35, 0.0, 0.35])).tolist())
            except Exception as e:
                log(f'GUI 뷰포트 설정 실패(무시): {e}')
        if not own.headless and own.gui_cam_view:  # GUI: 손목 D455 컬러 카메라 뷰포트 창 하나 더
            try:
                from omni.kit.viewport.utility import create_viewport_window
                vw = create_viewport_window('Wrist D455 RGB', width=640, height=400, position_x=40, position_y=60)
                vw.viewport_api.camera_path = CAM_PRIM
                result['gui_wrist_viewport'] = CAM_PRIM
            except Exception as e:
                log(f'손목 카메라 뷰포트 추가 실패(무시): {e}')
        if own.headless or own.autoplay:          # --autoplay: GUI 로 보면서도 Play 대기 없이 바로 시작
            world.play()
        else:                                     # GUI: 사용자가 Play 를 눌러 시작 (그 전에는 렌더만)
            world.pause()
            log('GUI: 타임라인 정지 상태 · Play 를 누르면 시작합니다')
        active = None
        while app.is_running() and not run.finished:
            if active is None and world.is_playing():
                active = time.monotonic()
            if active is not None and time.monotonic() - active > own.timeout:
                run.end(False, 'global_timeout')
                break
            if audit is not None:
                audit.step = run.steps[min(run.i, len(run.steps) - 1)][0]
            world.step(render=True)
            nstep += 1
            if floor is not None and nstep % 4 == 0 and world.is_playing():
                fm = floor.sample(audit.step)
                if fm is not None and fm < 0 and not run.finished:      # 실제 충돌 형상 최저점이 Floor 윗면 아래 = 관통 (증거는 summary)
                    run.end(False, 'floor_clearance_negative')
                    break
            if audit is not None and not run.finished:
                if getattr(audit, 'unexpected_event_count', 0) > 0:      # 첫 비의도 실제 접촉에서 즉시 정지
                    run.end(False, 'collision_audit_unexpected')
                    break
                if own.tray_mount == 'base' and getattr(audit, 'callback_errors', 0) > 0:
                    run.end(False, 'collision_audit_callback_error')
                    break
            if world.is_playing():
                run.tick()
        result['verdict'] = 'PASS' if run.passed else 'FAIL'
        result['reason'] = run.reason
        if floor is not None:
            result['floor_clearance'] = floor.summary()
        if audit is not None:
            result['collision_audit'] = audit.summary()
            nu = len(result['collision_audit'].get('unexpected', []))
            result['collision_audit_unexpected_n'] = nu
            if nu and run.passed:                  # 실제 PhysX 비의도 접촉 = PASS 금지
                result['verdict'] = 'FAIL'
                result['reason_before_audit'] = run.reason
                result['reason'] = 'collision_audit_unexpected'
                run.passed = False
        result['metrics'] = run.metrics
        result['contacts_by_step'] = {s: monitor.classify(s) for s in monitor.data}
        coll = {}
        for s, d in result['contacts_by_step'].items():
            for k, v in d.items():
                if k.startswith('COLLISION'):
                    coll.setdefault(s, {})[k] = v
        result['collisions'] = coll
        result['item_contacts_by_step'] = monitor.item_contacts
        log(f'[pgrasp] item contacts: {json.dumps(monitor.item_contacts)}')
        result['sim_seconds'] = round(run.sim_t, 2)
        code = 0 if run.passed else 1
    except gs.Abort as exc:
        result.update(verdict='ERROR', reason=exc.reason, detail=exc.detail)
    except Exception as exc:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        result.update(verdict='ERROR', reason='exception', detail=f'{type(exc).__name__}: {exc}')
        if run is not None:
            result['metrics'] = run.metrics
    result['wall_seconds'] = round(time.monotonic() - t0, 1)
    if run is not None and getattr(run, 'ftrace', None):
        cols = []
        for r in run.ftrace:
            for k in r:
                if k not in cols:
                    cols.append(k)
        with open(os.path.join(own.out, 'force_trace.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            w.writerows(run.ftrace)
        run.metrics['force_summary'] = summarize_force(run.ftrace)
        result['metrics'] = run.metrics
    if run is not None and run.rows:
        with open(os.path.join(own.out, 'trace.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(run.rows[0].keys()))
            w.writeheader()
            w.writerows(run.rows)
        rd = os.environ.get('EXPERIMENT_RUN_DIR')
        if rd:
            with open(os.path.join(rd, 'measurements.csv'), 'w', newline='') as f:
                cols = ['sim_s', 'item_rise_m', 'tcp_z_m', 'item_tcp_dist_m', 'finger_deg', 'series']
                w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
                w.writeheader()
                w.writerows([r for r in run.rows if r['item_rise_m'] != ''])
    if run is not None and getattr(run, 'rec_dir', None):
        try:
            from PIL import Image
            import glob
            for name in ('oblique', 'front_low'):
                fr = sorted(glob.glob(os.path.join(run.rec_dir, f'{name}_*.png')))
                if fr:
                    ims = [Image.open(x).convert('P', palette=Image.ADAPTIVE) for x in fr[::2]]
                    ims[0].save(os.path.join(own.out, f'record_{name}.gif'), save_all=True, append_images=ims[1:], duration=100, loop=0)
        except Exception as exc:  # noqa: BLE001
            log(f'GIF 실패: {exc}')
    with open(os.path.join(own.out, 'result.json'), 'w', encoding='utf-8') as f:
        json.dump(result, f, ensure_ascii=False, indent=1, default=str)
    m_ = result.get('metrics', {})
    print('=' * 60, flush=True)
    print(f'[pgrasp] RESULT: {result["verdict"]} reason={result["reason"]} {result.get("detail", "")}', flush=True)
    print('[pgrasp] key: ' + json.dumps({k: m_.get(k) for k in ('steps_done', 'chosen', 'gt_comparison', 'lift_rise_min_m',
                                                              'hold_seconds', 'place_success', 'failed_step')},
                                        ensure_ascii=False, default=str), flush=True)
    print(f'[pgrasp] collisions: {json.dumps(result.get("collisions", {}), ensure_ascii=False)}', flush=True)
    sys.stdout.flush()
    if own.hold_open > 0 and not own.headless:
        t_end = time.monotonic() + own.hold_open
        while app.is_running() and time.monotonic() < t_end:
            app.update()
    os._exit(code)


if __name__ == '__main__':
    main()
