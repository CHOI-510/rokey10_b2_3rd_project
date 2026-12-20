"""/work/request 실제 콜백(ControlNode.on_work_request) · ROS 모듈만 가짜로 두고 별도 프로세스에서 호출한다."""
import os
import subprocess
import sys

CODE = r'''
import sys, types
from unittest.mock import MagicMock
import conftest, fakes
for name in ('rclpy', 'rclpy.action', 'rclpy.callback_groups', 'rclpy.executors', 'rclpy.node', 'rclpy.qos', 'rclpy.time',
             'rclpy.duration', 'rclpy.parameter', 'action_msgs', 'action_msgs.msg', 'std_srvs', 'std_srvs.srv', 'std_msgs',
             'std_msgs.msg', 'geometry_msgs', 'geometry_msgs.msg', 'nav_msgs', 'nav_msgs.msg', 'sensor_msgs', 'sensor_msgs.msg',
             'tf2_msgs', 'tf2_msgs.msg', 'tf2_ros'):
    sys.modules[name] = MagicMock()
sys.modules['rclpy.node'].Node = object
for name in ('msg', 'srv', 'action'):
    real = sys.modules.get(f'repair_interfaces.{name}')
    m = MagicMock()
    if real is not None:
        m.__dict__.update({k: v for k, v in vars(real).items() if not k.startswith('__')})
    sys.modules[f'repair_interfaces.{name}'] = m
from repair_control.control_node import ControlNode
from repair_database.db import RepairDB
NS = types.SimpleNamespace
n = fakes.FakeNode(db=RepairDB(':memory:'))
n.capabilities.profile = 'fake_slots'
n.real_mode, n.equipment, n.stock_validation = False, None, False
n._validate = types.MethodType(ControlNode._validate, n)
n.stock_supply_error = types.MethodType(ControlNode.stock_supply_error, n)
got = []
n.ops.bumper_request = lambda wp, ids: got.append((wp, ids)) or (True, 'T9', 'OK', 'ok')
def ask(items, robots=()):
    req = NS(items=[NS(item=i, count=c) for i, c in items], workplace='', robot_ids=list(robots))
    return ControlNode.on_work_request(n, req, NS(accepted=None, task_id='', message=''))
r = ask([('front_bumper', 1)], ['robot2', 'robot1'])
assert (r.accepted, r.task_id, got) == (True, 'T9', [('lift_1', ['robot2', 'robot1'])]), (vars(r), got)
for bad in ([('front_bumper', 2)], [('front_bumper', 1), ('driver', 1)]):
    r = ask(bad)
    assert r.accepted is False and '단독' in r.message, vars(r)
assert len(got) == 1 and not n.tasks.tasks
r = ask([('driver', 1)])                                   # 폐기 품목은 거절
assert r.accepted is False and not n.tasks.tasks, vars(r)
r = ask([('toolbox_A', 1), ('stock_box_l', 1)])
assert r.accepted is False and '공구상자 A/B만' in r.message and not n.tasks.tasks, vars(r)
for bad_retail in ([('bulb_box', 2)], [('bulb_box', 1), ('engine_oil', 1)]):
    r = ask(bad_retail)
    assert r.accepted is False and ('한 개씩' in r.message or '1종씩' in r.message) and not n.tasks.tasks, vars(r)
for bad_suction in ([('stock_box_l', 2), ('stock_box_s', 1)], [('stock_box_l', 3)], [('stock_box_s', 4)]):
    r = ask(bad_suction)
    assert r.accepted is False and '1회 적재 가능 조합' in r.message and not n.tasks.tasks, vars(r)
n.inventory.adjust('stock_box_l', 2)
n.inventory.adjust('stock_box_s', 2)
r = ask([('stock_box_l', 1), ('stock_box_s', 2)])
assert r.accepted and len(n.tasks.tasks) == 1, vars(r)
suction_task = n.tasks.get(r.task_id)
assert suction_task.robot_ids == ['robot3'] and suction_task.items == ['stock_box_l', 'stock_box_s', 'stock_box_s'], suction_task
assert fakes.wait_until(lambda: suction_task.state in (2, 3)), (suction_task.state, suction_task.step)
if suction_task.state == 2:
    suction_task.done_event.set()
    assert fakes.wait_until(lambda: suction_task.state == 3), (suction_task.state, suction_task.step)
n.inventory.adjust('toolbox_A', 1)
r = ask([('toolbox_A', 1)], [])                             # 일반 요청은 그대로
assert r.accepted and len(n.tasks.tasks) == 2, vars(r)
assert fakes.wait_until(lambda: n.tasks.get(r.task_id).state in (2, 3)), n.tasks.get(r.task_id).step
print('ENTRY_OK')
'''


def test_work_request_routes_bumper_to_shared_path_and_keeps_normal_requests():
    here = os.path.dirname(os.path.abspath(__file__))
    p = subprocess.run([sys.executable, '-c', CODE], cwd=here, capture_output=True, text=True, timeout=60)
    assert 'ENTRY_OK' in p.stdout, p.stdout + p.stderr
