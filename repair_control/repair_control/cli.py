"""관제 CLI — GUI 없이 상태 확인 · 요청 · 통합 smoke test.

  ros2 run repair_control cli status
  ros2 run repair_control cli request part_A driver [--workplace lift_1] [--robots robot3,]
  ros2 run repair_control cli done T001
  ros2 run repair_control cli cancel T001
  ros2 run repair_control cli summon robot3 lift_1_wait
  ros2 run repair_control cli estop on | off
  ros2 run repair_control cli stock part_A 3          # 재고 +3 (음수면 출고)
  ros2 run repair_control cli ops REQUEST --workplace lift_1 --items bulb_box   # SUMMON REQUEST WAIT CLEANUP ASSIST RETURN_HOME
  ros2 run repair_control cli inventory apply-demo     # 시연 재고 1회 반영 (자동 덮어쓰기 없음)
  ros2 run repair_control cli smoke [--timeout 300]   # 요청 → 정비 완료 → SUCCESS 까지 자동, 실패 시 exit 1
  ros2 run repair_control cli equip lift_1 raise      # 장비 조작 (equipment.yaml)
  ros2 run repair_control cli equip vehicle enter lift_2
  ros2 run repair_control cli equip lift_1 stop
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from repair_interfaces.msg import EquipmentState, ItemRequest, RobotState, SystemStatus, TaskState
from repair_interfaces.srv import (EquipmentCommand, InventoryAdjust, OpsCommand, Summon, TaskCancel, WorkDone,
                                   WorkRequest, RobotRecovery)
from std_srvs.srv import SetBool, Trigger

from repair_common import names
from repair_common.config_loader import load_robots

ROBOT_STATE = {v: k for k, v in vars(RobotState).items() if k.isupper() and isinstance(v, int)}
TASK_STATE = {v: k for k, v in vars(TaskState).items() if k.isupper() and isinstance(v, int)}
EQUIP_STATE = {v: k for k, v in vars(EquipmentState).items() if k.isupper() and isinstance(v, int)}


class Cli(Node):
    def __init__(self):
        super().__init__('repair_cli')
        self.status = None
        self.create_subscription(SystemStatus, names.SYSTEM_STATUS, self._on_status, 10)

    def _on_status(self, msg):
        self.status = msg

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_status(self, timeout=10.0):
        end = time.monotonic() + timeout
        while self.status is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.status is None:
            raise RuntimeError(f'{names.SYSTEM_STATUS} 수신 없음 — 관제가 실행 중인지, DOMAIN_ID 가 같은지 확인')
        return self.status

    def call(self, srv_type, name, req, timeout=10.0):
        cli = self.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{name} 서비스 없음 — 관제가 실행 중인지 확인')
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done():
            raise RuntimeError(f'{name} 응답 없음')
        return fut.result()


def print_status(s):
    print(f'비상정지: {"ON" if s.estop else "off"}')
    print('\n[로봇]')
    robot_cfg = load_robots()['robots']
    for r in s.robots:
        hardware = robot_cfg.get(r.robot_id, {}).get('hardware')
        label = f'{r.robot_id} · {hardware}' if hardware else r.robot_id
        print(f'  {label:<8} {ROBOT_STATE.get(r.state, r.state):<10} {r.battery:5.1f}%  '
              f'장소 {r.location or "-":<16} map ({r.x:6.2f}, {r.y:6.2f}, {r.yaw:6.2f} rad)  '
              f'제어권 {r.control or "-":<14} 작업 {r.task_id or "-"}')
    print('\n[작업]')
    for t in s.tasks or []:
        items = ','.join(i.item for i in t.items)
        print(f'  {t.task_id}  {TASK_STATE.get(t.state, t.state):<10} {t.workplace:<7} {items:<16} '
              f'{",".join(t.robots):<16} {t.step}')
    if not s.tasks:
        print('  (없음)')
    print(f'\n[통계] 끝난 작업 {s.tasks_done} · 성공 {s.tasks_success} · 실패 {s.tasks_failed} · '
          f'성공률 {s.success_rate * 100:.0f}% · 평균 {s.avg_task_sec:.0f}s')
    print('\n[알림]')
    for e in list(s.events)[-8:]:
        tag = ' '.join(x for x in (e.robot_id, e.task_id) if x)
        print(f'  {time.strftime("%H:%M:%S", time.localtime(e.stamp))} {e.level:<5} {tag:<14} {e.message}')
    print('\n[장비]')
    for e in getattr(s, 'equipment', []):
        print(f'  {e.equipment_id:<9} {EQUIP_STATE.get(e.state, e.state):<8} {e.position:<14} '
              f'{e.command} {e.phase or e.message}')
    print('\n[재고]')
    for i in s.inventory:
        warn = '  ← 부족' if i.count <= i.min_count else ''
        print(f'  {i.item:<10} {i.location:<10} {i.count:3d} (최소 {i.min_count}){warn}')


def smoke(cli, timeout):
    """fake_all 위에서 한 사이클이 끝까지 도는지. 통합 날 단계 ⑤에서도 그대로 쓴다."""
    cli.wait_status()
    req = WorkRequest.Request()
    req.items = [ItemRequest(item=names.PART_A, count=1), ItemRequest(item=names.DRIVER, count=1)]
    res = cli.call(WorkRequest, names.WORK_REQUEST, req)
    if not res.accepted:
        print(f'[smoke] 요청 거절: {res.message}')
        return 1
    tid = res.task_id
    print(f'[smoke] {res.message}')
    done_sent, last, end = False, '', time.monotonic() + timeout
    while time.monotonic() < end:
        cli.spin_for(0.5)
        task = next((t for t in cli.status.tasks if t.task_id == tid), None)
        if task is None:
            continue
        line = f'{TASK_STATE.get(task.state, task.state)} · {task.step}'
        if line != last:
            print(f'[smoke] {line}')
            last = line
        if task.state == TaskState.ASSISTING and not done_sent:
            r = cli.call(WorkDone, names.WORK_DONE, WorkDone.Request(task_id=tid))
            print(f'[smoke] 정비 완료 전송: {r.message}')
            done_sent = True
        if task.state == TaskState.SUCCESS:
            print('[smoke] 통과 ✔')
            return 0
        if task.state in (TaskState.FAILED, TaskState.CANCELED):
            print('[smoke] 실패 ✘')
            return 1
    print(f'[smoke] 시간 초과 ({timeout}s) ✘')
    return 1


def main(argv=None):
    p = argparse.ArgumentParser(prog='cli', description='정비소 로봇 관제 CLI')
    sub = p.add_subparsers(dest='cmd', required=True)
    sub.add_parser('status')
    r = sub.add_parser('request')
    r.add_argument('items', nargs='+')
    r.add_argument('--workplace', default='')
    r.add_argument('--robots', default='', help='items 순서대로 쉼표 구분, 비우면 자동 (예: robot3,)')
    d = sub.add_parser('done')
    d.add_argument('task_id')
    c = sub.add_parser('cancel')
    c.add_argument('task_id')
    s = sub.add_parser('summon')
    s.add_argument('robot_id')
    s.add_argument('location')
    rc = sub.add_parser('recover', help='FAILED 로봇을 작업자 확인 후 지정 장소로 이동')
    rc.add_argument('robot_id')
    rc.add_argument('location')
    rc.add_argument('--confirm-physical-safe', action='store_true',
                    help='베이스 정지 · 팔 안전 자세 · 적재물/보닛 상태 확인')
    e = sub.add_parser('estop')
    e.add_argument('onoff', choices=['on', 'off'])
    k = sub.add_parser('stock')
    k.add_argument('item')
    k.add_argument('delta', type=int)
    q = sub.add_parser('equip')
    q.add_argument('equipment_id')
    q.add_argument('operation')
    q.add_argument('target', nargs='?', default='')
    o = sub.add_parser('ops')
    o.add_argument('command')
    o.add_argument('--workplace', default='')
    o.add_argument('--items', default='')
    o.add_argument('--robots', default='')
    iv = sub.add_parser('inventory')
    iv.add_argument('action', choices=['apply-demo'])
    m = sub.add_parser('smoke')
    m.add_argument('--timeout', type=float, default=300.0)
    args = p.parse_args(argv if argv is not None else rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    cli = Cli()
    code = 0
    try:
        if args.cmd == 'status':
            print_status(cli.wait_status())
        elif args.cmd == 'request':
            req = WorkRequest.Request()
            req.items = [ItemRequest(item=i, count=1) for i in args.items]
            req.workplace = args.workplace
            req.robot_ids = args.robots.split(',') if args.robots else []
            res = cli.call(WorkRequest, names.WORK_REQUEST, req)
            print(res.message)
            code = 0 if res.accepted else 1
        elif args.cmd == 'done':
            res = cli.call(WorkDone, names.WORK_DONE, WorkDone.Request(task_id=args.task_id))
            print(res.message)
            code = 0 if res.accepted else 1
        elif args.cmd == 'cancel':
            res = cli.call(TaskCancel, names.TASK_CANCEL, TaskCancel.Request(task_id=args.task_id))
            print(res.message)
            code = 0 if res.accepted else 1
        elif args.cmd == 'summon':
            res = cli.call(Summon, names.SUMMON, Summon.Request(robot_id=args.robot_id, location=args.location))
            print(res.message)
            code = 0 if res.accepted else 1
        elif args.cmd == 'recover':
            req = RobotRecovery.Request(robot_id=args.robot_id, location=args.location,
                                        physical_safe=args.confirm_physical_safe)
            res = cli.call(RobotRecovery, names.ROBOT_RECOVERY, req)
            print(res.message)
            code = 0 if res.accepted else 1
        elif args.cmd == 'estop':
            res = cli.call(SetBool, names.ESTOP, SetBool.Request(data=args.onoff == 'on'))
            print(res.message)
        elif args.cmd == 'stock':
            res = cli.call(InventoryAdjust, names.INVENTORY_ADJUST,
                           InventoryAdjust.Request(item=args.item, delta=args.delta))
            print(res.message)
            code = 0 if res.accepted else 1
        elif args.cmd == 'ops':
            req = OpsCommand.Request(command=args.command, workplace=args.workplace,
                                     items=[i for i in args.items.split(',') if i],
                                     robot_ids=[r for r in args.robots.split(',') if r])
            res = cli.call(OpsCommand, names.OPS_COMMAND, req)
            print(f'{res.code} {res.task_id} {res.message}')
            code = 0 if res.accepted else 1
        elif args.cmd == 'inventory':
            res = cli.call(Trigger, names.INVENTORY_APPLY_DEMO, Trigger.Request())
            print(res.message)
            code = 0 if res.success else 1
        elif args.cmd == 'equip':
            res = cli.call(EquipmentCommand, names.EQUIPMENT_COMMAND,
                           EquipmentCommand.Request(equipment_id=args.equipment_id, operation=args.operation,
                                                    target=args.target))
            print(res.message)
            code = 0 if res.accepted else 1
        elif args.cmd == 'smoke':
            code = smoke(cli, args.timeout)
    except RuntimeError as ex:
        print(f'오류: {ex}')
        code = 2
    finally:
        cli.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
