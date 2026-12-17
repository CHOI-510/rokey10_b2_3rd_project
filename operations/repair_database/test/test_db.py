"""SQLite 재고 영속화와 저널 모드."""
import sqlite3
from contextlib import closing

from repair_database.db import RepairDB


def test_inventory_survives_restart(tmp_path):
    path = tmp_path / 'repair.db'
    config = {'inventory': {'part_A': {'count': 5, 'location': 'stock', 'min': 1}}}

    with closing(RepairDB(str(path))) as db:
        assert db.load_inventory(config)['inventory']['part_A']['count'] == 5
        db.save_inventory('part_A', 3)

    with closing(RepairDB(str(path))) as db:
        assert db.load_inventory(config)['inventory']['part_A']['count'] == 3
    with closing(sqlite3.connect(path)) as connection:
        assert connection.execute('PRAGMA journal_mode').fetchone() == ('wal',)


def test_equipment_log_stats(tmp_path):
    with closing(RepairDB(str(tmp_path / 'repair.db'))) as db:
        db.equipment_done('lift_1', 'raise', '', 'SUCCESS', '', 10.0, 14.0)
        db.equipment_done('lift_1', 'raise', '', 'SUCCESS', '', 20.0, 26.0)
        db.equipment_done('lift_1', 'raise', '', 'FAILED', 'timeout', 30.0, 90.0)
        db.equipment_done('car_1', 'enter', 'lift_1', 'SUCCESS', '', 0.0, 8.0)
        st = {(s['equipment_id'], s['operation']): s for s in db.equipment_stats()}
        assert st[('lift_1', 'raise')]['n'] == 3 and st[('lift_1', 'raise')]['success'] == 2
        assert st[('lift_1', 'raise')]['avg_sec'] == 5.0                     # 실패는 평균에서 제외
        assert st[('car_1', 'enter')]['avg_sec'] == 8.0


# ── feat-20: 트랜잭션 · 링크 테이블 · 대기 · 마이그레이션 · 안정성
import os                                                                          # noqa: E402
import threading                                                                   # noqa: E402

import pytest                                                                      # noqa: E402

from repair_database import db_report                                              # noqa: E402
from repair_database.db import SCHEMA_VERSION, open_db                             # noqa: E402


class _Task:
    def __init__(self, tid, items, robots, workplace='lift_1'):
        self.id, self.items, self.robot_ids, self.workplace = tid, list(items), list(robots), workplace


_CFG = {'inventory': {'part_A': {'count': 5, 'location': 'stock'}, 'driver': {'count': 2, 'location': 'tool_rack'}}}


def _inv(db):
    return db.load_inventory(_CFG)['inventory']


def test_task_and_stock_commit_together(tmp_path):
    with closing(RepairDB(str(tmp_path / 'repair.db'))) as db:
        _inv(db)
        db.task_created(_Task('T001', ['part_A', 'driver'], ['robot1', 'robot2']), 1, stock={'part_A': 4, 'driver': 1})
        inv = _inv(db)
        assert (inv['part_A']['count'], inv['driver']['count']) == (4, 1)
        assert [t['task_id'] for t in db.tasks()] == ['T001']


def test_transaction_rolls_back_task_stock_and_links(tmp_path):
    with closing(RepairDB(str(tmp_path / 'repair.db'))) as db:
        _inv(db)
        with pytest.raises(RuntimeError):
            with db.transaction():
                db.task_created(_Task('T001', ['part_A'], ['robot1']), 1, stock={'part_A': 4})
                raise RuntimeError('중간에 죽음')
        assert db.tasks() == []
        assert _inv(db)['part_A']['count'] == 5
        assert db._all('SELECT * FROM task_items') == [] and db._all('SELECT * FROM task_robots') == []


def test_duplicate_task_id_is_refused_not_overwritten(tmp_path):
    with closing(RepairDB(str(tmp_path / 'repair.db'))) as db:
        t = _Task('T001', ['part_A'], ['robot1'])
        db.task_created(t, 1)
        db.task_finished(t, 'SUCCESS')
        with pytest.raises(sqlite3.IntegrityError):
            db.task_created(_Task('T001', ['driver'], ['robot2']), 1)
        assert db.tasks()[0]['state'] == 'SUCCESS' and db.tasks()[0]['items'] == 'part_A'


def test_link_tables_and_queries(tmp_path):
    with closing(RepairDB(str(tmp_path / 'repair.db'))) as db:
        t1 = _Task('T001', ['part_A', 'driver'], ['robot1', 'robot2'])
        db.task_created(t1, 1)
        t1.robot_ids.append('robot3')                                     # 회수 때 새로 배정
        db.task_finished(t1, 'SUCCESS')
        db.task_created(_Task('T002', ['part_A'], ['robot2']), 2)
        assert [t['task_id'] for t in db.tasks_by_robot('robot2')] == ['T002', 'T001']
        assert [t['task_id'] for t in db.tasks_by_robot('robot3')] == ['T001']
        assert [t['task_id'] for t in db.tasks_by_item('driver')] == ['T001']


def test_old_db_is_migrated_once(tmp_path):
    path = str(tmp_path / 'old.db')
    with closing(sqlite3.connect(path)) as con:                          # 12/11 까지의 파일 (user_version 0)
        con.execute('CREATE TABLE tasks (task_id TEXT PRIMARY KEY, seq INTEGER, workplace TEXT, items TEXT, '
                    'robots TEXT, state TEXT, requested_at REAL, assisting_at REAL, finished_at REAL, note TEXT)')
        con.execute("INSERT INTO tasks VALUES ('T001',1,'lift_1','part_A,driver','robot1,robot4','SUCCESS',0,1,2,'')")
        con.commit()
    with closing(RepairDB(path)) as db:
        assert db.schema_version == SCHEMA_VERSION
        assert [t['task_id'] for t in db.tasks_by_robot('robot4')] == ['T001']
        assert len(db._all('SELECT * FROM task_items')) == 2
    with closing(RepairDB(path)) as db:                                  # 두 번째 열기: 그대로
        assert len(db._all('SELECT * FROM task_items')) == 2


def test_abort_unfinished_closes_tasks_and_waits(tmp_path):
    with closing(RepairDB(str(tmp_path / 'repair.db'))) as db:
        db.task_created(_Task('T001', ['part_A'], ['robot1']), 1)
        open_wait = db.wait_started('T001', 'robot2', 'stock', 'robot1')
        assert db.abort_unfinished() == ['T001']
        assert db.tasks()[0]['state'] == 'CANCELED'
        w = db._all('SELECT * FROM waits WHERE id=?', (open_wait,))[0]
        assert w['outcome'] == 'aborted' and w['ended_at'] is not None
        db.wait_ended(open_wait, 'acquired')                             # 이미 닫힌 건 다시 안 바뀜
        assert db._all('SELECT outcome FROM waits')[0]['outcome'] == 'aborted'
        assert db.wait_stats() == []                                     # aborted 는 병목 통계에서 뺌


def test_wait_stats_order(tmp_path):
    with closing(RepairDB(str(tmp_path / 'repair.db'))) as db:
        for loc, sec in (('stock', 4.0), ('stock', 2.0), ('lift_1_tray', 1.0)):
            wid = db.wait_started('T001', 'robot2', loc, 'robot1')
            db._exec('UPDATE waits SET started_at=0, ended_at=?, outcome=? WHERE id=?', (sec, 'acquired', wid))
        st = db.wait_stats()
        assert st[0]['location'] == 'stock' and st[0]['n'] == 2 and st[0]['avg_sec'] == 3.0 and st[0]['max_sec'] == 4.0


def test_record_write_failure_reports_instead_of_raising(tmp_path):
    seen = []
    with closing(RepairDB(str(tmp_path / 'repair.db'), on_error=seen.append)) as db:
        db._exec('DROP TABLE task_steps')                                # 쓰기가 실패하는 상황 흉내
        assert db.step('T001', 'robot1', '이동', True, 0, 1) is None   # 예외 없음
        assert db.write_errors == 1 and seen and 'step' in seen[0]


def test_writes_after_close_are_ignored(tmp_path):
    db = RepairDB(str(tmp_path / 'repair.db'))
    db.close()
    db.event('info', '종료 중 남은 스레드')                              # 예외 없음
    db.step('T001', 'robot1', '이동', True, 0, 1)
    db.close()                                                           # 두 번 닫아도 됨
    assert db.write_errors == 0


def test_concurrent_record_writes(tmp_path):
    with closing(RepairDB(str(tmp_path / 'repair.db'))) as db:
        def worker(i):
            for k in range(100):
                db.event('info', f'{i}-{k}')
                db.step(f'T{i}', f'robot{i}', '이동', True, k, k + 1)
        ths = [threading.Thread(target=worker, args=(i,)) for i in range(8)]
        for th in ths:
            th.start()
        for th in ths:
            th.join()
        assert db.write_errors == 0
        assert db._all('SELECT COUNT(*) AS n FROM events')[0]['n'] == 800
        assert db._all('SELECT COUNT(*) AS n FROM task_steps')[0]['n'] == 800


def test_report_runs_while_control_is_writing(tmp_path, capsys):
    path = str(tmp_path / 'repair.db')
    with closing(RepairDB(path)) as live:                                # 관제가 연 상태
        t = _Task('T001', ['part_A'], ['robot1'])
        live.task_created(t, 1)
        live.wait_ended(live.wait_started('T001', 'robot2', 'stock', 'robot1'))
        live.task_finished(t, 'SUCCESS')
        db_report.main(['--db', path, '--robot', 'robot1', '--csv', str(tmp_path / 'out')])
        live.event('info', '리포트 도중에도 쓰기 가능')
    out = capsys.readouterr().out
    assert '장소 대기' in out and 'robot1 참여 작업 1건' in out
    assert {'tasks.csv', 'waits.csv', 'task_robots.csv'} <= set(os.listdir(tmp_path / 'out'))


def test_open_db_moves_corrupt_file_aside(tmp_path):
    path = tmp_path / 'repair.db'
    path.write_bytes(b'this is not a sqlite file' * 100)
    db, warning = open_db(str(path))
    with closing(db):
        assert '손상' in warning and db.path == str(path)
        db.event('info', '새 파일에 기록')
        assert len(db.recent_events()) == 1
    assert any(p.name.startswith('repair.db.corrupt-') for p in tmp_path.iterdir())


def test_open_db_falls_back_to_memory(tmp_path):
    blocker = tmp_path / 'file'
    blocker.write_text('x')                                              # 폴더 자리에 파일 → 만들 수 없음
    db, warning = open_db(str(blocker / 'repair.db'))
    with closing(db):
        assert db.path == ':memory:' and '메모리' in warning
        db.event('info', '메모리에는 기록됨')


def test_open_db_ok_has_no_warning(tmp_path):
    db, warning = open_db(str(tmp_path / 'repair.db'))
    with closing(db):
        assert warning == '' and db.quick_check() == 'ok' and db.schema_version == SCHEMA_VERSION


# ── 신규 품목 7종: 기존 DB 반영 · 예전 ID 재고 복구
_NEW_ITEMS = ('toolbox_A', 'toolbox_B', 'bulb_box', 'engine_oil', 'washer_fluid', 'stock_box_s', 'stock_box_l')


def test_existing_db_gets_new_items_without_touching_old_counts(tmp_path):
    from repair_common.config_loader import load_inventory
    path = str(tmp_path / 'repair.db')
    with closing(RepairDB(path)) as db:                       # 7종 추가 전 DB (part_A 를 이미 2개 출고)
        db.load_inventory({'inventory': {'part_A': {'count': 5, 'location': 'stock', 'min': 2}}})
        db.save_inventory('part_A', 3)
    yaml_cfg = load_inventory()
    with closing(RepairDB(path)) as db:
        inv = db.load_inventory(yaml_cfg)['inventory']
        archived = db._all("SELECT count FROM inventory WHERE item='part_A'")
    assert 'part_A' not in inv
    assert archived[0]['count'] == 3                         # 기존 DB 값 보존
    for item in _NEW_ITEMS:
        assert inv[item]['count'] == yaml_cfg['inventory'][item]['count']
        assert inv[item]['location'] == yaml_cfg['inventory'][item]['location']


def test_legacy_and_new_tool_rows_merge_once(tmp_path):
    """새 ID 행을 yaml 수량(0)으로 먼저 만든 DB 에 예전 ID 재고가 남아 있으면 그 수량을 살리고 예전 행은 지운다."""
    path = str(tmp_path / 'repair.db')
    with closing(RepairDB(path)) as db:
        db.load_inventory({'inventory': {'tool_set_a': {'count': 2, 'location': 'tool_rack'},
                                         'tool_set_b': {'count': 1, 'location': 'tool_rack'},
                                         'toolbox_A': {'count': 0, 'location': 'tool_rack'},
                                         'toolbox_B': {'count': 3, 'location': 'tool_rack'}}})
    cfg = {'inventory': {'toolbox_A': {'count': 0, 'location': 'tool_rack'},
                         'toolbox_B': {'count': 0, 'location': 'tool_rack'}}}
    with closing(RepairDB(path)) as db:
        inv = db.load_inventory(cfg)['inventory']
        assert inv['toolbox_A']['count'] == 2 and inv['toolbox_B']['count'] == 3   # 두 번 세지 않음 (큰 값)
        assert 'tool_set_a' not in inv and 'tool_set_b' not in inv
        assert db.load_inventory(cfg)['inventory'] == inv                          # 다시 열어도 그대로


def test_simulation_reset_clears_records_and_restores_initial_inventory(tmp_path):
    with closing(RepairDB(str(tmp_path / 'reset.db'))) as db:
        db.load_inventory(_CFG)
        db.save_inventory('part_A', 1)
        db.task_created(_Task('T001', ['part_A'], ['robot1']), 1)
        db.event('info', 'old event')
        db.equipment_done('lift_1', 'raise', '', 'SUCCESS', '', 1., 2.)
        db.reset_simulation_records(_CFG)
        assert db.tasks() == []
        assert db.recent_events(10) == []
        assert db.equipment_stats() == []
        assert db.load_inventory(_CFG)['inventory']['part_A']['count'] == 5
        assert db.next_task_seq() == 1


def test_simulation_reset_rejects_missing_inventory_without_deleting_records(tmp_path):
    with closing(RepairDB(str(tmp_path / 'reset.db'))) as db:
        db.task_created(_Task('T001', ['part_A'], ['robot1']), 1)
        with pytest.raises(ValueError):
            db.reset_simulation_records({})
        assert len(db.tasks()) == 1
