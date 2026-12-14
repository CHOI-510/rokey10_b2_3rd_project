"""SQLite 기록 · 재고 영속화 (관제 PC 의 파일 하나).

고정값(장소 · 로봇 · 품목)은 yaml 에 두고, 여기는 '바뀌는 값'만:
  inventory     재고 — 관제를 다시 켜도 유지. 비어 있으면 inventory.yaml 로 시작
  tasks         작업 이력 — 요청 · 정비 시작 · 종료 시각, 결과
  task_items    작업별 품목 (tasks.items 쉼표 문자열을 행으로)
  task_robots   작업별 참여 로봇 (운반 + 회수 때 새로 배정된 로봇 · "robot2 가 참여한 작업" 조회)
  task_steps    단계별 소요시간 · 성공 여부 (어디서 실패했는지)
  waits         장소 예약 대기 (누가 · 어디서 · 누구 때문에 · 몇 초) — 다중 로봇 병목 측정
  events        알림 로그 (재시도 · 대기 · 비상정지 · 실패 …)
  equipment_log 장비 명령 이력 (리프트 · 지게차 · 차량 · 결과 · 소요시간)
  rmf_requests  move_backend:=rmf 의 요청 원장 (request_ledger.py · 재시작 뒤 격리 근거)
  equipment_locks 장비가 잠근 동선 구역 (구동 전에 저장 · 정지를 아는 결과에서만 삭제 · 재시작 때 복원)

쓰기 규칙
  - 연결 하나를 RLock 으로 감싼다 (관제는 멀티스레드 · check_same_thread=False · WAL · busy_timeout).
  - 묶어야 하는 쓰기는 transaction() — 작업 등록 + 재고 차감, 재시작 정리, 마이그레이션.
  - '기록' 쓰기(단계 · 대기 · 알림 · 장비 · 작업 상태 · 재고 저장)는 실패해도 예외를 던지지 않는다.
    로봇 작업이 DB 문제로 실패 처리되면 안 되기 때문. 대신 on_error 로 알리고 write_errors 를 센다.
  - close() 뒤의 기록 쓰기는 조용히 무시한다 (종료 중에 남은 스레드가 쓰는 경우).
  - 스키마 버전은 PRAGMA user_version. 예전 파일은 열 때 자동으로 올린다.

열기: open_db(path) — 깨진 파일은 옆으로 옮기고 새로 시작, 열 수 없으면 메모리 DB 로 (관제는 계속 돈다).
발표용 숫자: ros2 run repair_database db_report
"""
import contextlib
import functools
import os
import sqlite3
import threading
import time

# R2 and A03 used v5 for different admission tables.
SCHEMA_VERSION = 8

SCHEMA = """
CREATE TABLE IF NOT EXISTS inventory (
    item TEXT PRIMARY KEY, location TEXT, count INTEGER NOT NULL, min_count INTEGER NOT NULL DEFAULT 0,
    updated_at REAL);
CREATE TABLE IF NOT EXISTS tasks (
    task_id TEXT PRIMARY KEY, seq INTEGER, workplace TEXT, items TEXT, robots TEXT, state TEXT,
    requested_at REAL, assisting_at REAL, finished_at REAL, note TEXT);
CREATE TABLE IF NOT EXISTS task_steps (
    id INTEGER PRIMARY KEY AUTOINCREMENT, task_id TEXT, robot_id TEXT, step TEXT, ok INTEGER,
    started_at REAL, ended_at REAL);
CREATE TABLE IF NOT EXISTS events (
    id INTEGER PRIMARY KEY AUTOINCREMENT, ts REAL, level TEXT, robot_id TEXT, task_id TEXT, message TEXT);
CREATE TABLE IF NOT EXISTS equipment_log (
    id INTEGER PRIMARY KEY AUTOINCREMENT, equipment_id TEXT, operation TEXT, target TEXT,
    result TEXT, message TEXT, started_at REAL, ended_at REAL);
CREATE TABLE IF NOT EXISTS task_items (
    task_id TEXT NOT NULL, idx INTEGER NOT NULL, item TEXT NOT NULL,
    PRIMARY KEY (task_id, idx));
CREATE TABLE IF NOT EXISTS task_robots (
    task_id TEXT NOT NULL, robot_id TEXT NOT NULL,
    PRIMARY KEY (task_id, robot_id));
CREATE TABLE IF NOT EXISTS waits (
    id INTEGER PRIMARY KEY AUTOINCREMENT, task_id TEXT, robot_id TEXT, location TEXT, holder TEXT,
    started_at REAL, ended_at REAL, outcome TEXT);
CREATE TABLE IF NOT EXISTS rmf_requests (
    request_id TEXT PRIMARY KEY, payload_hash TEXT NOT NULL, request_type TEXT NOT NULL, scope TEXT NOT NULL,
    wire_request_id TEXT NOT NULL UNIQUE, robot_id TEXT NOT NULL, destination TEXT NOT NULL,
    created_at REAL NOT NULL, submitted_at REAL, updated_at REAL NOT NULL, phase TEXT NOT NULL,
    booking_id TEXT, final_status TEXT, response_json TEXT, error TEXT, released_at REAL, task_id TEXT);
CREATE TABLE IF NOT EXISTS rmf_execution_grants (
    wire_request_id TEXT PRIMARY KEY, x REAL NOT NULL, y REAL NOT NULL,
    bounds_json TEXT, consumed_at REAL);
CREATE TABLE IF NOT EXISTS work_requests (
    request_id TEXT PRIMARY KEY, payload TEXT NOT NULL, task_id TEXT, message TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS equipment_locks (
    equipment_id TEXT NOT NULL, zone TEXT NOT NULL, locked_at REAL, PRIMARY KEY (equipment_id, zone));
CREATE INDEX IF NOT EXISTS idx_tasks_seq ON tasks(seq);
CREATE INDEX IF NOT EXISTS idx_tasks_open ON tasks(finished_at);
CREATE INDEX IF NOT EXISTS idx_steps_task ON task_steps(task_id);
CREATE INDEX IF NOT EXISTS idx_events_task ON events(task_id);
CREATE INDEX IF NOT EXISTS idx_task_items_item ON task_items(item);
CREATE INDEX IF NOT EXISTS idx_task_robots_robot ON task_robots(robot_id);
CREATE INDEX IF NOT EXISTS idx_waits_location ON waits(location);
"""

BUSY_TIMEOUT_MS = 5000


def default_path() -> str:
    return os.path.expanduser('~/.ros/repair.db')


def _record(fn):
    """기록 쓰기: 실패해도 예외 대신 on_error · write_errors. 닫힌 뒤에는 무시."""
    @functools.wraps(fn)
    def wrapper(self, *a, **kw):
        if self._closed:
            return None
        try:
            return fn(self, *a, **kw)
        except (sqlite3.Error, ValueError) as ex:      # ValueError: 닫히는 중인 연결
            self._report(f'{fn.__name__}: {ex}')
            return None
    return wrapper


class RepairDB:
    def __init__(self, path: str = None, on_error=None):
        path = path or default_path()
        if path != ':memory:':
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.path = path
        self.on_error = on_error              # f(msg) — 기록 쓰기 실패 알림 (관제: ROS 로거)
        self.write_errors = 0
        self.last_error = ''
        self._closed = False
        self._lock = threading.RLock()        # transaction() 안에서 같은 스레드가 다시 잡을 수 있게
        self._con = sqlite3.connect(path, check_same_thread=False, isolation_level=None,
                                    timeout=BUSY_TIMEOUT_MS / 1000)
        self._con.row_factory = sqlite3.Row
        with self._lock:
            self._con.execute(f'PRAGMA busy_timeout={BUSY_TIMEOUT_MS}')
            if path != ':memory:':
                self._con.execute('PRAGMA journal_mode=WAL')
                self._con.execute('PRAGMA synchronous=FULL')     # 작업 접수와 장비 인터락을 전원 차단에도 보존
            self._migrate()
            # Additive v8 extension. Older v8 readers can still open the database.
            self._con.execute("""CREATE TABLE IF NOT EXISTS arm_command_holds (
                robot_id TEXT PRIMARY KEY, command_id TEXT NOT NULL, task_id TEXT NOT NULL,
                location TEXT NOT NULL)""")

    # ── 기본
    def _exec(self, sql, args=()):
        with self._lock:
            return self._con.execute(sql, args)

    def _all(self, sql, args=()):
        with self._lock:
            return [dict(r) for r in self._con.execute(sql, args).fetchall()]

    def _report(self, msg):
        self.write_errors += 1
        self.last_error = msg
        if self.on_error:
            try:
                self.on_error(f'DB 기록 실패 · {msg}')
            except Exception:
                pass

    @contextlib.contextmanager
    def transaction(self):
        """with db.transaction(): ... — 안의 쓰기가 전부 되거나 전부 안 된다. 다른 스레드는 끝날 때까지 기다린다.
        안쪽에서 또 부르면 바깥 트랜잭션에 합쳐진다 (바깥이 실패하면 같이 되돌려짐)."""
        with self._lock:
            if self._con.in_transaction:
                yield
                return
            self._con.execute('BEGIN IMMEDIATE')
            try:
                yield
                self._con.execute('COMMIT')
            except BaseException:
                if self._con.in_transaction:
                    self._con.execute('ROLLBACK')
                raise

    @property
    def schema_version(self) -> int:
        return self._all('PRAGMA user_version')[0]['user_version']

    def _migrate(self):
        """스키마를 SCHEMA_VERSION 으로 올린다. 이미 최신이면 아무것도 안 한다.
        v0/v1 (2026-12-11 까지의 파일): task_items · task_robots · waits · 인덱스 추가, 쉼표 문자열에서 채움."""
        ver = self.schema_version
        if ver >= SCHEMA_VERSION:
            return
        self._con.executescript(SCHEMA)          # CREATE … IF NOT EXISTS 만 있어서 여러 번 해도 안전
        with self.transaction():
            if 'task_id' not in [c['name'] for c in self._all('PRAGMA table_info(rmf_requests)')]:   # v3
                self._con.execute('ALTER TABLE rmf_requests ADD COLUMN task_id TEXT')
            if 'bounds_json' not in [c['name'] for c in self._all('PRAGMA table_info(rmf_execution_grants)')]:
                self._con.execute('ALTER TABLE rmf_execution_grants ADD COLUMN bounds_json TEXT')
            for t in self._all('SELECT task_id, items, robots FROM tasks WHERE task_id NOT IN '
                               '(SELECT DISTINCT task_id FROM task_items)'):
                self._write_links(t['task_id'], _split(t['items']), _split(t['robots']))
            self._con.execute(f'PRAGMA user_version={SCHEMA_VERSION}')

    def _write_links(self, task_id, items, robots):
        for i, item in enumerate(items):
            self._exec('INSERT OR REPLACE INTO task_items VALUES (?,?,?)', (task_id, i, item))
        for r in robots:
            self._exec('INSERT OR IGNORE INTO task_robots VALUES (?,?)', (task_id, r))

    def quick_check(self) -> str:
        """'ok' 또는 문제 설명 (파일 손상 확인용)."""
        rows = self._all('PRAGMA quick_check')
        return rows[0][next(iter(rows[0]))] if rows else 'ok'

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            try:
                if self.path != ':memory:':
                    self._con.execute('PRAGMA wal_checkpoint(TRUNCATE)')   # -wal 파일을 본 파일에 합치고 비움
            except sqlite3.Error:
                pass
            self._con.close()

    def arm_holds(self):
        return self._all('SELECT robot_id, command_id, task_id, location FROM arm_command_holds')

    def claim_arm(self, robot_id, command_id, task_id, location):
        if self.path == ':memory:':
            raise ValueError('Arm requires persistent command ownership')
        self._exec('INSERT INTO arm_command_holds VALUES (?,?,?,?)',
                   (robot_id, command_id, task_id, location))

    def release_arm(self, robot_id, command_id):
        return self._exec('DELETE FROM arm_command_holds WHERE robot_id=? AND command_id=?',
                          (robot_id, command_id)).rowcount == 1

    # ── 재고
    def load_inventory(self, yaml_cfg: dict) -> dict:
        """DB 에 재고가 있으면 그걸, 없으면 inventory.yaml 로 채우고 돌려준다. yaml 에 새로 생긴 품목은 추가.
        수량은 DB 값 유지, 위치 · 최소 수량은 yaml 값으로 갱신."""
        now = time.time()
        with self.transaction():
            rows = {r['item'] for r in self._all('SELECT item FROM inventory')}
            for item, d in (yaml_cfg.get('inventory') or {}).items():
                if item not in rows:
                    self._exec('INSERT INTO inventory VALUES (?,?,?,?,?)',
                               (item, d.get('location', ''), int(d['count']), int(d.get('min', 0)), now))
                else:
                    self._exec('UPDATE inventory SET location=?, min_count=? WHERE item=?',
                               (d.get('location', ''), int(d.get('min', 0)), item))
        return {'inventory': {r['item']: {'location': r['location'], 'count': r['count'], 'min': r['min_count']}
                              for r in self._all('SELECT * FROM inventory ORDER BY item')}}

    @_record
    def save_inventory(self, item: str, count: int):
        self._exec('UPDATE inventory SET count=?, updated_at=? WHERE item=?', (int(count), time.time(), item))

    # ── 작업
    def next_task_seq(self) -> int:
        row = self._all('SELECT MAX(seq) AS m FROM tasks')[0]
        return (row['m'] or 0) + 1

    def work_request(self, request_id):
        rows = self._all('SELECT payload, task_id, message FROM work_requests WHERE request_id=?', (request_id,))
        return rows[0] if rows else None

    def record_work_request(self, request_id, payload, message, task_id=None):
        self._exec('INSERT INTO work_requests (request_id, payload, task_id, message) VALUES (?,?,?,?)',
                   (request_id, payload, task_id, message))

    def task_created(self, task, seq: int, stock: dict = None, admission=None):
        """작업 등록. stock={품목: 차감 후 수량} 을 주면 재고 저장까지 같은 트랜잭션.
        기록 쓰기가 아니다: 실패하면 예외 → 관제가 요청을 거절한다 (반쪽 기록 없음).
        같은 task_id 가 이미 있으면 덮어쓰지 않고 IntegrityError."""
        now = time.time()
        with self.transaction():
            self._exec('INSERT INTO tasks VALUES (?,?,?,?,?,?,?,?,?,?)',
                       (task.id, seq, task.workplace, ','.join(task.items), ','.join(task.robot_ids),
                        'WORKING', now, None, None, ''))
            self._write_links(task.id, task.items, task.robot_ids)
            if admission is not None:
                self.record_work_request(*admission, task_id=task.id)
            for item, count in (stock or {}).items():
                self._exec('UPDATE inventory SET count=?, updated_at=? WHERE item=?', (int(count), now, item))

    @_record
    def task_assisting(self, task):
        self._exec('UPDATE tasks SET state=?, assisting_at=? WHERE task_id=? AND finished_at IS NULL', ('ASSISTING', time.time(), task.id))

    @_record
    def task_finished(self, task, state_name: str, note: str = ''):
        self.finish_task(task, state_name, note)

    def finish_task(self, task, state_name: str, note: str, stock=None):
        """협동 작업은 종료와 확인된 재입고를 함께 기록하고 실패를 호출자에게 알린다."""
        now = time.time()
        with self.transaction():
            updated = self._exec(
                'UPDATE tasks SET state=?, finished_at=?, robots=?, note=? WHERE task_id=? AND finished_at IS NULL',
                (state_name, now, ','.join(task.robot_ids), note, task.id))
            if updated.rowcount:
                self._write_links(task.id, [], task.robot_ids)
                for item, count in (stock or {}).items():
                    self._exec('UPDATE inventory SET count=?, updated_at=? WHERE item=?', (count, now, item))
                return True
            return bool(self._all('SELECT 1 FROM tasks WHERE task_id=? AND state=? AND finished_at IS NOT NULL',
                                  (task.id, state_name)))

    def unfinished_for_item(self, item):
        return [r['task_id'] for r in self._all(
            'SELECT t.task_id FROM tasks t JOIN task_items i USING (task_id) '
            'WHERE t.finished_at IS NULL AND i.item=? ORDER BY t.seq', (item,))]

    def abort_unfinished(self, note: str = '관제 재시작으로 중단') -> list:
        """지난 실행에서 끝나지 않은 채 남은 것을 닫는다 → 닫은 task_id 목록. 관제 시작 때 한 번.
        - 작업: CANCELED(note) — 통계에 포함되고 작업 번호는 이어진다
        - 대기(waits): outcome='aborted' (끝 시각 = 지금)"""
        now = time.time()
        with self.transaction():
            rows = self._all('SELECT task_id FROM tasks WHERE finished_at IS NULL ORDER BY seq')
            if rows:
                self._exec('UPDATE tasks SET state=?, finished_at=?, note=? WHERE finished_at IS NULL',
                           ('CANCELED', now, note))
            self._exec("UPDATE waits SET ended_at=?, outcome='aborted' WHERE ended_at IS NULL", (now,))
        return [r['task_id'] for r in rows]

    @_record
    def step(self, task_id, robot_id, step, ok, started_at, ended_at):
        self._exec('INSERT INTO task_steps (task_id, robot_id, step, ok, started_at, ended_at) VALUES (?,?,?,?,?,?)',
                   (task_id, robot_id, step, int(bool(ok)), started_at, ended_at))

    def tasks(self, n=50):
        return self._all('SELECT * FROM tasks ORDER BY seq DESC LIMIT ?', (n,))

    def tasks_by_robot(self, robot_id, n=50):
        return self._all('SELECT t.* FROM tasks t JOIN task_robots r USING (task_id) '
                         'WHERE r.robot_id=? ORDER BY t.seq DESC LIMIT ?', (robot_id, n))

    def tasks_by_item(self, item, n=50):
        return self._all('SELECT DISTINCT t.* FROM tasks t JOIN task_items i USING (task_id) '
                         'WHERE i.item=? ORDER BY t.seq DESC LIMIT ?', (item, n))

    def failed_steps(self):
        return self._all("""SELECT step, COUNT(*) AS n FROM task_steps WHERE ok=0
                            GROUP BY step ORDER BY n DESC""")

    # ── 장소 대기 (다중 로봇 검증)
    @_record
    def wait_started(self, task_id, robot_id, location, holder):
        """→ wait id (기록 실패 시 None)."""
        return self._exec('INSERT INTO waits (task_id, robot_id, location, holder, started_at) VALUES (?,?,?,?,?)',
                          (task_id, robot_id, location, holder, time.time())).lastrowid

    @_record
    def wait_ended(self, wait_id, outcome='acquired'):
        """outcome: acquired (자리 얻음) | canceled (기다리다 취소) | failed (대기 칸 이동 실패 등)
        재시작 정리에서 닫힌 것은 aborted."""
        self._exec('UPDATE waits SET ended_at=?, outcome=? WHERE id=? AND ended_at IS NULL',
                   (time.time(), outcome, wait_id))

    def wait_stats(self):
        """장소별 대기 횟수 · 평균 · 최대 · 합계 (끝난 대기만 · 합계 큰 순 = 병목 순)."""
        return self._all("""SELECT location, COUNT(*) AS n, AVG(ended_at - started_at) AS avg_sec,
                                   MAX(ended_at - started_at) AS max_sec, SUM(ended_at - started_at) AS total_sec
                            FROM waits WHERE ended_at IS NOT NULL AND outcome != 'aborted'
                            GROUP BY location ORDER BY total_sec DESC""")

    def robot_wait_stats(self):
        return self._all("""SELECT robot_id, COUNT(*) AS n, SUM(ended_at - started_at) AS total_sec
                            FROM waits WHERE ended_at IS NOT NULL AND outcome != 'aborted'
                            GROUP BY robot_id ORDER BY robot_id""")

    # ── 알림
    @_record
    def event(self, level, message, robot_id='', task_id=''):
        self._exec('INSERT INTO events (ts, level, robot_id, task_id, message) VALUES (?,?,?,?,?)',
                   (time.time(), level, robot_id, task_id, message))

    def recent_events(self, n=30):
        return list(reversed(self._all('SELECT * FROM events ORDER BY id DESC LIMIT ?', (n,))))

    # ── 통계 (발표 · 상태판)
    def stats(self) -> dict:
        r = self._all("""SELECT COUNT(*) AS total,
                                SUM(state='SUCCESS') AS success,
                                SUM(state='FAILED') AS failed,
                                SUM(state='CANCELED') AS canceled,
                                AVG(CASE WHEN state='SUCCESS' THEN finished_at - requested_at END) AS avg_total,
                                AVG(CASE WHEN assisting_at IS NOT NULL THEN assisting_at - requested_at END) AS avg_deliver
                         FROM tasks WHERE finished_at IS NOT NULL""")[0]
        done = (r['success'] or 0) + (r['failed'] or 0)
        return {
            'total': r['total'] or 0, 'success': r['success'] or 0, 'failed': r['failed'] or 0,
            'canceled': r['canceled'] or 0,
            'success_rate': (r['success'] or 0) / done if done else 0.0,
            'avg_total_sec': r['avg_total'] or 0.0, 'avg_deliver_sec': r['avg_deliver'] or 0.0,
        }

    # ── 장비
    @_record
    def equipment_done(self, equipment_id, operation, target, result, message, started_at, ended_at):
        """result: SUCCESS | FAILED | STOPPED"""
        self._exec('INSERT INTO equipment_log (equipment_id, operation, target, result, message, started_at, ended_at) '
                   'VALUES (?,?,?,?,?,?,?)', (equipment_id, operation, target, result, message, started_at, ended_at))

    def save_equipment_locks(self, equipment_id, zones):
        """구동 '전' 기록. 실패하면 예외 → 관제가 명령을 거절한다."""
        with self.transaction():
            for zone in zones:
                self._exec('INSERT OR IGNORE INTO equipment_locks VALUES (?,?,?)', (equipment_id, zone, time.time()))

    @_record
    def clear_equipment_locks(self, equipment_id):
        self._exec('DELETE FROM equipment_locks WHERE equipment_id=?', (equipment_id,))
        return True

    def equipment_locks(self) -> list:
        return self._all('SELECT equipment_id, zone FROM equipment_locks ORDER BY equipment_id, zone')

    def equipment_stats(self):
        """장비 · 명령별 횟수 · 성공 · 평균 소요 (성공만)."""
        return self._all("""SELECT equipment_id, operation, COUNT(*) AS n, SUM(result='SUCCESS') AS success,
                                   AVG(CASE WHEN result='SUCCESS' THEN ended_at - started_at END) AS avg_sec
                            FROM equipment_log GROUP BY equipment_id, operation ORDER BY equipment_id, operation""")


def open_db(path: str = None, on_error=None):
    """관제용 열기 → (db, 경고 메시지 또는 '').
    - 손상된 파일: <path>.corrupt-<시각> 으로 옮기고(-wal · -shm 포함) 새 파일로 시작
    - 열 수 없음(권한 · 디스크): 메모리 DB 로 시작 — 관제는 돌지만 기록은 남지 않는다"""
    path = path or default_path()
    try:
        db = RepairDB(path, on_error)
        status = db.quick_check()
        if status == 'ok':
            return db, ''
        db.close()
        raise sqlite3.DatabaseError(f'quick_check: {status}')
    except sqlite3.DatabaseError as ex:
        if path == ':memory:' or not os.path.exists(path) or 'unable to open' in str(ex):
            return RepairDB(':memory:', on_error), f'DB 열기 실패({ex}) → 메모리 DB 사용 · 이번 실행 기록은 남지 않음'
        moved = f'{path}.corrupt-{time.strftime("%Y%m%d-%H%M%S")}'
        for suffix in ('', '-wal', '-shm'):
            if os.path.exists(path + suffix):
                os.replace(path + suffix, moved + suffix)
        try:
            return RepairDB(path, on_error), f'DB 파일 손상({ex}) → {moved} 로 옮기고 새로 시작 · 재고는 inventory.yaml 값'
        except (sqlite3.Error, OSError) as ex2:
            return RepairDB(':memory:', on_error), f'DB 다시 만들기 실패({ex2}) → 메모리 DB 사용'
    except OSError as ex:
        return RepairDB(':memory:', on_error), f'DB 경로 사용 불가({ex}) → 메모리 DB 사용 · 이번 실행 기록은 남지 않음'


def _split(csv_text):
    return [x for x in (csv_text or '').split(',') if x]
