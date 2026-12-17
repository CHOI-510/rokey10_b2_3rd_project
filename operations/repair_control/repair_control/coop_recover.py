"""협동 범퍼 작업이 끝나지 않은 채 관제가 꺼졌을 때, 현장을 확인하고 닫는다 (관제를 끈 상태에서 실행).

  ros2 run repair_control coop_recover                          # 보기만 · 아무것도 바꾸지 않음
  ros2 run repair_control coop_recover --confirm --by 은정       # 확인 완료 → CANCELED 로 닫음
  ros2 run repair_control coop_recover --confirm --by 은정 --bumper-at-rack   # 범퍼가 보관대에 그대로 → 재고 +1

작업 행 · 단계 이력은 지우지 않는다. 로봇 동작은 다시 보내지 않는다.
"""
import argparse
import glob
import os
import sys

from repair_common import names
from repair_database.db import RepairDB, default_path

CHECKLIST = """확인할 것 (모두 맞을 때만 --confirm):
  1. 두 로봇이 멈췄고 범퍼를 들고 있지 않다
  2. 두 팔이 접혀 있고, 두 로봇이 각자 충전소에 있다 (관제는 충전소에서 시작한다고 가정한다)
  3. 범퍼가 통로에 떨어져 있지 않다
  4. Isaac 협동 실행기가 이 작업을 더 실행하고 있지 않다"""


def open_by(path) -> list:
    """이 PC에서 DB 파일을 열고 있는 다른 프로세스 pid (관제가 켜져 있는지 확인용)."""
    real, me, out = os.path.realpath(path), str(os.getpid()), set()
    for fd in glob.glob('/proc/[0-9]*/fd/*'):
        pid = fd.split('/')[2]
        try:
            if pid != me and os.path.realpath(os.readlink(fd)) == real:
                out.add(pid)
        except OSError:
            continue
    return sorted(out, key=int)


def main(argv=None):
    p = argparse.ArgumentParser(prog='coop_recover', description=__doc__.splitlines()[0])
    p.add_argument('--db', default=default_path())
    p.add_argument('--confirm', action='store_true', help='현장 확인을 마쳤을 때만')
    p.add_argument('--by', default='', help='확인한 사람 (기록에 남음)')
    p.add_argument('--bumper-at-rack', action='store_true', help='범퍼가 보관대에 그대로 있음 → 재고 +1')
    args = p.parse_args(argv)
    path = os.path.expanduser(args.db)
    if not os.path.exists(path):
        print(f'DB 없음: {path}')
        return 2
    users = open_by(path)
    if users:
        print(f'DB 를 쓰는 프로그램이 켜져 있습니다 (pid {", ".join(users)}) · 관제를 끈 뒤 다시 실행하세요')
        return 2
    db = RepairDB(path)
    try:
        pending = db.unfinished_for_item(names.FRONT_BUMPER)
        if not pending:
            print('복구할 협동 작업 없음 · 관제를 그대로 켜면 됩니다')
            return 0
        for t in db.tasks(1000):
            if t['task_id'] in pending:
                print(f'{t["task_id"]} · 작업장 {t["workplace"]} · 로봇 {t["robots"]}')
        if not args.confirm:
            print(CHECKLIST)
            return 1
        if not args.by.strip():
            print('--by 에 확인한 사람을 적어 주세요')
            return 2
        closed = db.recover_item_tasks(names.FRONT_BUMPER, f'작업자 확인 후 복구 · {args.by.strip()}',
                                       restock=args.bumper_at_rack)
        print(f'{", ".join(closed)} 닫음 (CANCELED · 이력 보존)' + (' · 범퍼 재고 복원' if args.bumper_at_rack else ''))
        return 0
    finally:
        db.close()


if __name__ == '__main__':
    sys.exit(main())
