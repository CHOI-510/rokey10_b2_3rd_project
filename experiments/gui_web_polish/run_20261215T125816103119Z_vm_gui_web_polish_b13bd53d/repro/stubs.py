"""ROS 없이 repair_gui 를 띄우기 위한 가짜 모듈 (오프스크린 캡처 전용 · 레포에 안 들어감)."""
import re, sys, types
from pathlib import Path
REPO = Path(__file__).resolve().parents[4]

def _msgclass(path):
    consts = {}
    for line in path.read_text().splitlines():
        m = re.match(r'\s*\w+\s+([A-Z_][A-Z0-9_]*)\s*=\s*(\S+)', line)
        if m:
            consts[m.group(1)] = int(m.group(2)) if m.group(2).isdigit() else m.group(2)
    class M(types.SimpleNamespace):
        pass
    for k, v in consts.items():
        setattr(M, k, v)
    M.__name__ = path.stem
    return M

def install():
    msg = types.ModuleType('repair_interfaces.msg'); srv = types.ModuleType('repair_interfaces.srv')
    for p in (REPO / 'repair_interfaces/msg').glob('*.msg'):
        setattr(msg, p.stem, _msgclass(p))
    for p in (REPO / 'repair_interfaces/srv').glob('*.srv'):
        c = types.SimpleNamespace(Request=lambda **k: types.SimpleNamespace(items=[], robot_ids=[], **k))
        setattr(srv, p.stem, c)
    ri = types.ModuleType('repair_interfaces'); ri.msg, ri.srv = msg, srv
    sys.modules.update({'repair_interfaces': ri, 'repair_interfaces.msg': msg, 'repair_interfaces.srv': srv})
    rclpy = types.ModuleType('rclpy')
    class Node:
        def __init__(self, *a, **k): pass
        def create_subscription(self, *a, **k): return object()
        def destroy_subscription(self, *a): pass
        def create_client(self, *a, **k): return types.SimpleNamespace(service_is_ready=lambda: False)
    nodem = types.ModuleType('rclpy.node'); nodem.Node = Node
    ex = types.ModuleType('rclpy.executors'); ex.ExternalShutdownException = Exception; ex.SingleThreadedExecutor = object
    qos = types.ModuleType('rclpy.qos'); qos.QoSProfile = lambda **k: None
    qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=0)
    rclpy.node, rclpy.executors, rclpy.qos, rclpy.ok = nodem, ex, qos, (lambda: True)
    sm = types.ModuleType('sensor_msgs.msg'); sm.Image = object
    ss = types.ModuleType('std_srvs.srv'); ss.SetBool = types.SimpleNamespace(Request=lambda **k: k)
    sys.modules.update({'rclpy': rclpy, 'rclpy.node': nodem, 'rclpy.executors': ex, 'rclpy.qos': qos,
                        'sensor_msgs': types.ModuleType('sensor_msgs'), 'sensor_msgs.msg': sm,
                        'std_srvs': types.ModuleType('std_srvs'), 'std_srvs.srv': ss})
    sys.path[:0] = [str(REPO / 'repair_gui'), str(REPO / 'repair_common')]
