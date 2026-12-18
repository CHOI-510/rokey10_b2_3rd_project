"""토픽 · 서비스 · 액션 이름과 품목 ID의 유일한 출처.

코드에 문자열을 직접 쓰지 말고 항상 여기서 import 한다.
로봇별 이름(MOVE_TO 등)은 namespace 기준 상대 이름이다.
  - 로봇 namespace 안에서 뜨는 노드: 그대로 사용 (예: 'move_to' → /robot1/move_to)
  - 관제처럼 밖에서 부를 때: ns(robot_id, MOVE_TO) → '/robot1/move_to'
"""

# ── 전역 (관제 ↔ GUI, 관제 ↔ 비전, 관제 ↔ 협동 브리지)
SYSTEM_STATUS = '/control/status'        # SystemStatus.msg        관제 → GUI
WORK_REQUEST = '/work/request'           # WorkRequest.srv         GUI → 관제
WORK_DONE = '/work/done'                 # WorkDone.srv            GUI → 관제
TASK_CANCEL = '/work/cancel'             # TaskCancel.srv          GUI → 관제
SUMMON = '/robot/summon'                 # Summon.srv              GUI → 관제
INVENTORY_ADJUST = '/inventory/adjust'   # InventoryAdjust.srv     GUI → 관제
ESTOP = '/control/estop'                 # std_srvs/SetBool        GUI → 관제
DETECT_WORKBENCH_TOOLBOX = '/vision/detect_workbench_toolbox'
DETECT_RETAIL_TOP = '/vision/detect_retail_top'  # Detect · fitted top center and long axis at the pickup dock
DETECT = '/vision/detect'                # Detect.srv              관제 → 비전
EQUIPMENT_COMMAND = '/equipment/command'  # EquipmentCommand.srv   GUI → 관제 (리프트 · 차량)
COOPERATIVE_TRANSPORT = '/cooperative_transport'
COOP_CMD = '/coop_cmd'                   # std_msgs/String         협동 브리지 → Isaac
COOP_RESULT = '/coop_result'             # std_msgs/String         Isaac → 협동 브리지

WORKBENCH_SHUFFLE_ENV = 'REPAIR_WORKBENCH_SHUFFLE'
WORKBENCH_SHUFFLE_SERVICE = '/sim/workbench_shuffle'  # std_srvs/Trigger · 작업장 이름을 뒤에 붙인다

OPS_COMMAND = '/ops/command'             # OpsCommand.srv         GUI · 웹 · CLI → 관제
INVENTORY_APPLY_DEMO = '/inventory/apply_demo'   # std_srvs/Trigger  CLI → 관제 (시연 재고 1회 반영)
SIM_ITEM_STATE = '/sim/item_state'       # std_msgs/String        관제 → Isaac (에셋 전환 · "<item> <state>")

# ── 로봇별 (namespace 상대 이름)
MANIP_TASK = 'manip_task'                # ManipTask.action        관제 → 팔 번역 서버
NAV_CAM_RGB = 'nav_cam/rgb'              # 주행 카메라 (전방 장착) · Image
NAV_CAM_DEPTH = 'nav_cam/depth'
NAV_CAM_INFO = 'nav_cam/camera_info'
NAV_CAM_DETECTIONS = 'nav_cam/detections'
NAV_CAM_ANNOTATED = 'nav_cam/annotated'
NAV_CAM_FRAME = 'nav_camera_optical_frame'
MOVE_TO = 'move_to'                      # MoveTo.action           관제 → 주행
PICK_PLACE = 'pick_place'                # PickPlace.action        관제 → 팔
ROBOT_POSE = 'amcl_pose'                 # PoseWithCovarianceStamped  주행 → 관제 (표준)
NAV2_ACTION = 'navigate_to_pose'         # Nav2 표준 (move_to_server 만 사용)
NAV2_THROUGH_ACTION = 'navigate_through_poses'  # 충전소 복귀 경유지
ARM_CMD = 'arm_cmd'                      # std_msgs/String     팔 서버 → Isaac  "<id> pick <item>" | "<id> place <preset>"
ARM_RESULT = 'arm_result'                # std_msgs/String     Isaac → 팔 서버  "<id> ok" | "<id> fail <이유>"

# ── 장비별 (namespace 상대 이름, optional)
VEHICLE_ROUTES = 'vehicle_routes'        # std_msgs/String · Isaac 차량 경로 및 치수
EQUIPMENT_TASK = 'equipment_task'        # EquipmentTask.action    관제 → 장비 (/lift_1/equipment_task 등)
EQUIP_CMD = 'equip_cmd'                  # std_msgs/String  장비 bridge → Isaac  "<id> <op> [target]" | "<id> stop"
EQUIP_RESULT = 'equip_result'            # std_msgs/String  Isaac → 장비 bridge  "<id> ok" | "<id> fail <이유>" | "<id> phase <text>"

# ── Isaac 표준 토픽 (참고 · Isaac 쪽은 이 이름으로 OmniGraph 구성)
ISAAC_CMD_VEL = 'cmd_vel'
ISAAC_SCAN = 'scan'
ISAAC_ODOM = 'odom'
ISAAC_JOINT_STATES = 'joint_states'
ISAAC_JOINT_COMMAND = 'joint_command'
ISAAC_WRIST_RGB = 'wrist_cam/rgb'
ISAAC_WRIST_DEPTH = 'wrist_cam/depth'
ISAAC_WRIST_INFO = 'wrist_cam/camera_info'
ISAAC_WRIST_OBSERVE = 'wrist_cam/observe'   # std_msgs/Bool · 비전 → Isaac · Detect 처리 중에만
TOOLBOX_RGB = 'wrist_cam/toolbox_rgb'
TOOLBOX_DEPTH = 'wrist_cam/toolbox_depth'
TOOLBOX_INFO = 'wrist_cam/toolbox_info'
TOOLBOX_OBSERVE = 'wrist_cam/toolbox_observe'
TOOLBOX_STATUS = 'wrist_cam/toolbox_status'
ISAAC_WRIST_OPTICAL = 'd455_camera_optical_frame'

# ── 품목 ID
PART_A = 'part_A'
DRIVER = 'driver'
WRENCH = 'wrench'
SOCKET_WRENCH = 'socket_wrench'
WASTE = 'waste'
FRONT_BUMPER = 'front_bumper'
TOOL_SET_A = 'toolbox_A'
TOOL_SET_B = 'toolbox_B'
BULB_BOX = 'bulb_box'
ENGINE_OIL = 'engine_oil'
WASHER_FLUID = 'washer_fluid'
STOCK_BOX_S = 'stock_box_s'   # 흡착 로봇 전용
STOCK_BOX_L = 'stock_box_l'   # 흡착 로봇 전용


def ns(robot_id: str, name: str) -> str:
    """로봇 namespace 를 붙인 절대 이름."""
    return f'/{robot_id}/{name}'


def base_frame(robot_id: str) -> str:
    """Detect 결과 pose 의 frame_id.

    TF 규칙(12/11 확정): TF 토픽은 /robotN/tf, 프레임 이름엔 접두사 없음(base_link).
    여기 값은 '어느 로봇 기준인지' 표시용 — 비전 진짜 구현 때 TF 조회는 /robotN/tf 의 base_link 로 한다.
    """
    return f'{robot_id}/base_link'

OPERATOR_RECOVERY = "/control/operator_recovery"
