"""DB 화면 조회: 읽기 전용 · 표 목록/행 · 차트 요약 · 없는 테이블/파일에도 안 죽음."""
import sys
import time
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from repair_database.db import RepairDB  # noqa: E402

from repair_gui.db_query import DbReader  # noqa: E402


def _db(tmp_path):
    path = str(tmp_path / 'r.db')
    db = RepairDB(path)
    db.load_inventory({'inventory': {'toolbox_A': {'location': 'tool_rack', 'count': 2, 'min': 1},
                                     'engine_oil': {'location': 'retail_shelf', 'count': 0, 'min': 3}}})
    t = NS(id='T001', workplace='lift_1', items=['toolbox_A'], robot_ids=['robot1'])
    db.task_created(t, 1)
    now = time.time()
    db.step('T001', 'robot1', 'move', True, now - 10, now - 4)
    db.step('T001', 'robot1', 'pick', False, now - 4, now - 2)
    db.task_finished(t, 'SUCCESS', '완료')
    db.event('warn', '배터리 낮음', 'robot1', 'T001', 'inventory')
    db.equipment_done('lift_1', 'raise', '', 'SUCCESS', '', now - 3, now)
    return path, db


def test_tables_rows_and_summary(tmp_path):
    path, db = _db(tmp_path)
    r = DbReader(path)
    names = dict(r.tables())
    assert names['tasks'] == 1 and 'inventory' in names and 'handoffs' in names
    cols, rows = r.rows('task_steps')
    assert 'step' in cols and rows[0][cols.index('step')] == 'pick'        # 최신 행 먼저
    s = r.summary()
    assert s['task_states'] == {'SUCCESS': 1}
    assert ('engine_oil', 0, 3) in s['inventory']
    assert s['robot_tasks'] == [('robot1', 1)]
    assert s['failed_steps'] == [('pick', 1)] and s['step_avg'][0][0] == 'move'
    assert s['events'] == {'warn': 1} and s['equipment'] == [('lift_1', 1, 0)]


def test_read_only_and_bad_input(tmp_path):
    path, db = _db(tmp_path)
    r = DbReader(path)
    assert r.rows('tasks; DROP TABLE tasks') == ([], [])                    # 목록에 없는 이름은 거절
    import sqlite3
    try:
        r._con().execute("DELETE FROM tasks")
        raise AssertionError('쓰기가 되면 안 됨')
    except sqlite3.OperationalError:
        pass
    missing = DbReader(str(tmp_path / 'none.db'))
    assert missing.tables() == [] and missing.summary()['task_states'] == {}
