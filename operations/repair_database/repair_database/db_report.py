"""DB 리포트 — 발표 · 트러블슈팅용 숫자 (ROS 노드 없이 DB 파일 조회).

  ros2 run repair_database db_report                     # ~/.ros/repair.db
  ros2 run repair_database db_report --db 경로 --csv out  # out/ 에 tasks · steps · events · equipment · waits · task_robots CSV
  ros2 run repair_database db_report --robot robot2        # robot2 가 참여한 작업
관제가 켜져 있어도 같이 돌려도 된다 (WAL · busy_timeout). 예전 DB 파일은 열 때 스키마가 올라간다.
"""
import argparse
import csv
import datetime
import os

from .db import RepairDB, default_path


def _t(ts):
    return datetime.datetime.fromtimestamp(ts).strftime('%m-%d %H:%M:%S') if ts else '-'


def main(argv=None):
    p = argparse.ArgumentParser(description='정비소 로봇 DB 리포트')
    p.add_argument('--db', default=default_path())
    p.add_argument('--csv', default='', help='CSV 로 내보낼 폴더')
    p.add_argument('-n', type=int, default=15, help='최근 작업 수')
    p.add_argument('--robot', default='', help='이 로봇이 참여한 작업만 따로 (예: robot2)')
    a = p.parse_args(argv)
    if not os.path.exists(a.db):
        print(f'DB 없음: {a.db}')
        return
    db = RepairDB(a.db)
    st = db.stats()
    print(f'[요약] 끝난 작업 {st["total"]}건 · 성공 {st["success"]} · 실패 {st["failed"]} · 취소 {st["canceled"]}')
    print(f'       성공률 {st["success_rate"] * 100:.1f}% (취소 제외) · 평균 소요 {st["avg_total_sec"]:.1f}s '
          f'(운반 {st["avg_deliver_sec"]:.1f}s)')
    fails = db.failed_steps()
    if fails:
        print('\n[실패한 단계]')
        for f in fails:
            print(f'  {f["n"]:3d}회  {f["step"]}')
    eq = db.equipment_stats()
    if eq:
        print('\n[장비]')
        for e in eq:
            avg = f'{e["avg_sec"]:.1f}s' if e['avg_sec'] is not None else '-'
            print(f'  {e["equipment_id"]:<9} {e["operation"]:<6} {e["n"]:3d}회 · 성공 {e["success"] or 0} · 평균 {avg}')
    waits = db.wait_stats()
    if waits:
        print('\n[장소 대기 · 병목 (합계 큰 순)]')
        for w in waits:
            print(f'  {w["location"]:<16} {w["n"]:3d}회 · 평균 {w["avg_sec"]:.1f}s · 최대 {w["max_sec"]:.1f}s '
                  f'· 합계 {w["total_sec"]:.0f}s')
        for r in db.robot_wait_stats():
            print(f'  {r["robot_id"]:<16} 대기 {r["n"]}회 · 합계 {r["total_sec"]:.0f}s')
    if a.robot:
        rows = db.tasks_by_robot(a.robot, a.n)
        print(f'\n[{a.robot} 참여 작업 {len(rows)}건]')
        for t in rows:
            print(f'  {t["task_id"]}  {t["state"]:<9} {_t(t["requested_at"])}  {t["items"]}')
    print(f'\n[최근 작업 {a.n}건]')
    for t in db.tasks(a.n):
        dur = f'{t["finished_at"] - t["requested_at"]:.0f}s' if t['finished_at'] else '진행 중'
        print(f'  {t["task_id"]}  {t["state"]:<9} {_t(t["requested_at"])}  {dur:>7}  '
              f'{t["workplace"]:<7} {t["items"]:<16} {t["robots"]:<20} {t["note"] or ""}')
    if a.csv:
        os.makedirs(a.csv, exist_ok=True)
        for name, rows in (('tasks', db._all('SELECT * FROM tasks ORDER BY seq')),
                           ('steps', db._all('SELECT * FROM task_steps ORDER BY id')),
                           ('events', db._all('SELECT * FROM events ORDER BY id')),
                           ('equipment', db._all('SELECT * FROM equipment_log ORDER BY id')),
                           ('waits', db._all('SELECT *, ended_at - started_at AS wait_sec FROM waits ORDER BY id')),
                           ('task_robots', db._all('SELECT * FROM task_robots ORDER BY task_id, robot_id'))):
            path = os.path.join(a.csv, f'{name}.csv')
            with open(path, 'w', newline='', encoding='utf-8-sig') as f:
                if rows:
                    w = csv.DictWriter(f, fieldnames=list(rows[0]))
                    w.writeheader()
                    w.writerows(rows)
            print(f'CSV → {path}')
    db.close()


if __name__ == '__main__':
    main()
