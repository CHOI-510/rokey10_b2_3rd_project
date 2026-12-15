"""관리자 GUI DB 화면용 읽기 전용 조회 (Qt · ROS 없이 시험 가능).

관제와 같은 PC(PC B)의 SQLite 파일을 **읽기 전용**(mode=ro)으로 연다 → 관제 기록에 영향 없음.
테이블이 없거나(예전 DB) 열이 없으면 그 차트만 빈 값으로 돌려준다.
"""
import os
import sqlite3

MAX_ROWS = 500


def default_path() -> str:
    return os.path.expanduser('~/.ros/repair.db')


class DbReader:
    def __init__(self, path: str = None):
        self.path = path or default_path()

    def _con(self):
        if not os.path.exists(self.path):
            raise FileNotFoundError(self.path)
        con = sqlite3.connect(f'file:{self.path}?mode=ro', uri=True, timeout=1.0)
        con.row_factory = sqlite3.Row
        return con

    def _q(self, sql, args=()):
        try:
            with self._con() as con:
                return [tuple(r) for r in con.execute(sql, args).fetchall()]
        except (sqlite3.Error, FileNotFoundError):
            return []

    # ── 표 보기
    def tables(self):
        """[(테이블, 행 수)] · sqlite 내부 테이블 제외."""
        names = [r[0] for r in self._q("SELECT name FROM sqlite_master WHERE type='table' "
                                       "AND name NOT LIKE 'sqlite_%' ORDER BY name")]
        return [(n, (self._q(f'SELECT COUNT(*) FROM "{n}"') or [(0,)])[0][0]) for n in names]

    def rows(self, table: str, limit: int = MAX_ROWS):
        """→ (열 이름, 최신 행부터 최대 limit 개). 테이블 이름은 sqlite_master 에 있는 것만 허용."""
        if table not in {t for t, _ in self.tables()}:
            return [], []
        try:
            with self._con() as con:
                cur = con.execute(f'SELECT * FROM "{table}" ORDER BY rowid DESC LIMIT ?', (int(limit),))
                return [d[0] for d in cur.description], [tuple(r) for r in cur.fetchall()]
        except sqlite3.Error:
            return [], []

    # ── 차트용 요약
    def summary(self) -> dict:
        q = self._q
        states = dict(q("SELECT COALESCE(state, '?'), COUNT(*) FROM tasks GROUP BY state"))
        done = q("SELECT COUNT(*), AVG(finished_at - requested_at) FROM tasks WHERE state='SUCCESS'")
        return {
            'task_states': states,                                                  # 원형: 작업 결과
            'avg_success_sec': (done[0][1] if done and done[0][1] else 0.0),
            'inventory': q('SELECT item, count, min_count FROM inventory ORDER BY item'),   # 막대: 재고 vs 최소
            'robot_tasks': q('SELECT robot_id, COUNT(*) FROM task_robots GROUP BY robot_id ORDER BY robot_id'),
            'failed_steps': q('SELECT step, COUNT(*) AS n FROM task_steps WHERE ok=0 '
                              'GROUP BY step ORDER BY n DESC LIMIT 8'),
            'step_avg': q('SELECT step, AVG(ended_at - started_at) AS s FROM task_steps '
                          'WHERE ok=1 AND ended_at IS NOT NULL GROUP BY step ORDER BY s DESC LIMIT 8'),
            'waits': q('SELECT location, AVG(ended_at - started_at) AS s FROM waits '
                       'WHERE ended_at IS NOT NULL GROUP BY location ORDER BY s DESC LIMIT 8'),
            'events': dict(q('SELECT level, COUNT(*) FROM events GROUP BY level')),
            'equipment': q("SELECT equipment_id, SUM(result='SUCCESS'), SUM(result!='SUCCESS') "
                           'FROM equipment_log GROUP BY equipment_id ORDER BY equipment_id'),
            'handoffs': dict(q('SELECT kind, COUNT(*) FROM handoffs GROUP BY kind')),
        }
