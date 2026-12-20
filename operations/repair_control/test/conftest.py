"""관제 로직 테스트 준비.

- ROS 빌드 전에도 돌 수 있게: repair_interfaces / rclpy 가 import 안 되면 가짜 모듈로 대신한다.
  (빌드 + source 한 상태면 진짜 메시지로 돈다)
- yaml 은 레포의 repair_common/config 를 바로 읽는다.
"""
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
for package in ('operations/repair_control', 'repair_common', 'operations/repair_database'):
    p = os.path.join(REPO, package)
    if p not in sys.path:
        sys.path.insert(0, p)
os.environ.setdefault('REPAIR_CONFIG_DIR', os.path.join(REPO, 'repair_common', 'config'))


def _install_stubs():
    class Msg:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    class RobotState(Msg):
        CHARGING, MOVING, DETECTING, PICKING, PLACING, WAITING, BLOCKED, FAILED, ESTOP, YIELDING, OFFLINE, WAIT_OPERATOR = range(12)

    class TaskState(Msg):
        PREPARING, WORKING, ASSISTING, SUCCESS, FAILED, ALLOCATING, CANCELED = range(7)

    class LocationState(Msg):
        EMPTY, OCCUPIED, BLOCKED = range(3)

    class EquipmentState(Msg):
        IDLE, BUSY, FAILED, OFFLINE = range(4)

    class BayState(Msg):
        EMPTY, PARKED, IN_SERVICE, MOVING = range(4)

    goal_status = type('GoalStatus', (), {'STATUS_SUCCEEDED': 4, 'STATUS_CANCELED': 5, 'STATUS_ABORTED': 6})
    try:
        from action_msgs.msg import GoalStatus  # noqa: F401
    except ImportError:
        mod('action_msgs')
        mod('action_msgs.msg', GoalStatus=goal_status)
    for package, name in (('rosgraph_msgs', 'Clock'), ('std_msgs', 'String')):
        try:
            __import__(f'{package}.msg')
        except ImportError:
            mod(package)
            mod(f'{package}.msg', **{name: Msg})
    mod('repair_interfaces')
    mod('repair_interfaces.msg', RobotState=RobotState, TaskState=TaskState, LocationState=LocationState,
        EquipmentState=EquipmentState, BayState=BayState, ItemRequest=Msg, InventoryItem=Msg, SystemStatus=Msg, EventEntry=Msg,
        QueueEntry=Msg, SessionState=Msg, Capability=Msg)
    mod('repair_interfaces.action', MoveTo=Msg, PickPlace=Msg, EquipmentTask=Msg, ManipTask=Msg)
    mod('repair_interfaces.srv', Detect=Msg, WorkRequest=Msg, WorkDone=Msg, Summon=Msg, InventoryAdjust=Msg, TaskCancel=Msg,
        EquipmentCommand=Msg, OpsCommand=Msg)
    if 'rclpy' not in sys.modules:
        try:
            import rclpy  # noqa: F401
        except ImportError:
            mod('rclpy')
            mod('rclpy.action', ActionClient=Msg)
            mod('rclpy.qos', qos_profile_sensor_data=object())
            mod('rclpy.clock', Clock=Msg, ClockType=types.SimpleNamespace(STEADY_TIME=3))


try:
    # 레포 안의 repair_interfaces/ 폴더(빌드 전 소스)도 import 는 되므로, 실제 생성된 메시지가 있는지로 판단
    from repair_interfaces.msg import EventEntry, RobotState  # noqa: F401
    from repair_interfaces.srv import EquipmentCommand, TaskCancel  # noqa: F401
    import rclpy.action  # noqa: F401
    if not hasattr(RobotState, 'WAIT_OPERATOR'):
        raise ImportError('overlay predates the operator recovery message')
except ImportError:
    for k in [k for k in sys.modules if k == 'repair_interfaces' or k.startswith('repair_interfaces.')]:
        del sys.modules[k]
    _install_stubs()
