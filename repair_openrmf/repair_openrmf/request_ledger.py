"""RMF 요청 원장: 보내기 전에 기록하고, 정지 확인 전에는 닫지 않는다.

repair_rmf agent/l3-task-management 1c7210e 의 tools/l3/task_management/request_ledger.py (구현 17aca59) 를
관제 DB 안으로 옮긴 것. 상태 전이는 같고, 로봇 · 목적지 · released_at(정지 확인)을 더했다.
  new → submitting → accepted | uncertain | terminal   (claim 이후 같은 요청은 다시 보내지 않는다)
쓰기 실패는 삼키지 않는다: 기록 못 하면 보내지 않는다.

식별자 (서로 바꿔 쓰지 않는다)
  task_id          관제 작업 (T001). 소환은 ''
  request_id       이동 1회의 논리 키 task:robot:장소:순번 · 같은 키에 다른 payload 는 거절
  wire_request_id  /task_api_requests 에 실은 UUID
  booking_id       RMF 가 만든 작업 id (관측된 것만)
"""
import hashlib
import json
import time
import uuid


SCHEMA = """
CREATE TABLE IF NOT EXISTS rmf_requests (
    request_id TEXT PRIMARY KEY, payload_hash TEXT NOT NULL, request_type TEXT NOT NULL, scope TEXT NOT NULL,
    wire_request_id TEXT NOT NULL UNIQUE, robot_id TEXT NOT NULL, destination TEXT NOT NULL,
    created_at REAL NOT NULL, submitted_at REAL, updated_at REAL NOT NULL, phase TEXT NOT NULL,
    booking_id TEXT, final_status TEXT, response_json TEXT, error TEXT, released_at REAL, task_id TEXT);
CREATE TABLE IF NOT EXISTS rmf_execution_grants (
    wire_request_id TEXT PRIMARY KEY, x REAL NOT NULL, y REAL NOT NULL,
    bounds_json TEXT, consumed_at REAL);
"""


class RequestLedger:
    def __init__(self, db):
        self.db = db
        with db.transaction():
            for statement in SCHEMA.strip().rstrip(';').split(';'):
                db._exec(statement)
            for table, column in (('rmf_requests', 'task_id'),
                                  ('rmf_execution_grants', 'bounds_json')):
                if column not in [row['name'] for row in db._all(f'PRAGMA table_info({table})')]:
                    db._exec(f'ALTER TABLE {table} ADD COLUMN {column} TEXT')
        db._exec('PRAGMA synchronous=FULL')      # 전송 전 기록이 전원 차단에도 남아야 한다

    def get(self, key):
        rows = self.db._all('SELECT * FROM rmf_requests WHERE request_id=?', (key,))
        return rows[0] if rows else None

    def register(self, key, payload, scope, robot_id, destination, task_id=''):
        """처음이면 new 로 만든다. 같은 키의 내용 · 배포가 다르면 False."""
        canonical = json.dumps(payload, sort_keys=True, separators=(',', ':'), allow_nan=False)
        digest = hashlib.sha256(canonical.encode()).hexdigest()
        now = time.time()
        with self.db.transaction():
            self.db._exec(
                "INSERT INTO rmf_requests (request_id, payload_hash, request_type, scope, wire_request_id, "
                "robot_id, destination, created_at, updated_at, phase, task_id) VALUES (?,?,?,?,?,?,?,?,?,'new',?) "
                "ON CONFLICT(request_id) DO NOTHING",
                (key, digest, payload['type'], scope, f'repair-control-{uuid.uuid4()}', robot_id, destination,
                 now, now, task_id))
        row = self.get(key)
        return (row['payload_hash'], row['scope'], row['robot_id'], row['destination'], row['task_id'] or '') == (
            digest, scope, robot_id, destination, task_id)

    def claim(self, key, target=None, bounds=None) -> bool:
        """단일 전송 권한. True 를 받은 쪽만 한 번 publish 한다. 그 로봇에 닫히지 않은 다른 요청이 있으면 False."""
        now = time.time()
        with self.db.transaction():                      # BEGIN IMMEDIATE · 다른 프로세스와도 직렬화
            if self.db._all('SELECT 1 FROM rmf_requests o JOIN rmf_requests m ON m.request_id=? '
                            'WHERE o.request_id<>m.request_id AND o.scope=m.scope AND o.robot_id=m.robot_id '
                            'AND o.released_at IS NULL AND o.phase<>\'new\'', (key,)):
                return False
            claimed = self.db._exec(
                "UPDATE rmf_requests SET phase='submitting', submitted_at=?, updated_at=?, "
                "error='submission_in_doubt' WHERE request_id=? AND phase='new'", (now, now, key)).rowcount == 1
            if claimed and target is not None:
                self.db._exec(
                    'INSERT INTO rmf_execution_grants (wire_request_id,x,y,bounds_json) '
                    'SELECT wire_request_id,?,?,? FROM rmf_requests WHERE request_id=?',
                    (*target, json.dumps(bounds) if bounds is not None else None, key))
            return claimed

    def uncertain(self, key, reason):
        self.db._exec("UPDATE rmf_requests SET phase='uncertain', error=?, updated_at=? "
                      "WHERE request_id=? AND phase IN ('submitting','uncertain')", (reason, time.time(), key))

    def acknowledge(self, key, reply):
        booking = ((reply.get('state') or {}).get('booking') or {}).get('id')
        if reply.get('success') is False:
            phase, booking, final, error = 'terminal', None, 'rejected', 'rmf_rejected'
        elif reply.get('success') is True and isinstance(booking, str) and booking:
            phase, final, error = 'accepted', None, None
        else:
            self.uncertain(key, 'missing_booking_or_ambiguous_response')
            return
        with self.db.transaction():
            if (phase == 'terminal' and self.db._all(
                    'SELECT 1 FROM rmf_execution_grants g JOIN rmf_requests r USING(wire_request_id) '
                    'WHERE r.request_id=? AND g.consumed_at IS NOT NULL', (key,))):
                self.uncertain(key, 'rejection_after_execution')
                return
            if booking and self.db._all(
                    'SELECT 1 FROM rmf_requests AS other JOIN rmf_requests AS current ON current.request_id=? '
                    'WHERE other.scope=current.scope AND other.request_id<>current.request_id AND other.booking_id=?',
                    (key, booking)):
                self.uncertain(key, 'booking_conflict')
                return
            self.db._exec(
                "UPDATE rmf_requests SET phase=?, booking_id=?, final_status=?, error=?, response_json=?, "
                "updated_at=? WHERE request_id=? AND phase IN ('submitting','uncertain')",
                (phase, booking, final, error, json.dumps(reply), time.time(), key))

    def assign(self, key, robot_id) -> bool:
        """L3-B: robot 미정('*') dispatch 행에 RMF 가 배정한 로봇을 기록. 그 로봇에 다른 미종결 요청이 있으면 False."""
        with self.db.transaction():
            row = self.get(key)
            if row is None or row['robot_id'] != '*' or row['released_at'] is not None:
                return False
            if self.db._all("SELECT 1 FROM rmf_requests WHERE scope=? AND robot_id=? AND released_at IS NULL "
                            "AND phase<>'new'", (row['scope'], robot_id)):
                return False
            return self.db._exec("UPDATE rmf_requests SET robot_id=?, updated_at=? WHERE request_id=? AND robot_id='*'",
                                 (robot_id, time.time(), key)).rowcount == 1

    def release(self, key, final_status):
        """작업 종결 + 정지까지 확인(또는 전송 전 · 확정 거절). 이 뒤에만 다음 요청의 근거가 사라진다."""
        now = time.time()
        updated = self.db._exec(
            "UPDATE rmf_requests SET phase='terminal', final_status=?, released_at=?, updated_at=? "
            "WHERE request_id=? AND released_at IS NULL AND (final_status IS NULL OR final_status=?)",
            (final_status, now, now, key, final_status))
        if updated.rowcount:
            return True
        row = self.get(key)
        return bool(row and row['released_at'] is not None and row['final_status'] == final_status)

    def by_booking(self, scope, booking_id):
        rows = self.db._all('SELECT * FROM rmf_requests WHERE scope=? AND booking_id=?', (scope, booking_id))
        return rows[0] if rows else None

    def released_count(self, prefix) -> int:
        return len(self.db._all('SELECT 1 FROM rmf_requests WHERE substr(request_id,1,?)=? '
                                'AND released_at IS NOT NULL', (len(prefix), prefix)))

    def unresolved(self, scope) -> list:
        return self.db._all('SELECT * FROM rmf_requests WHERE scope=? AND released_at IS NULL '
                            'ORDER BY created_at', (scope,))

    def last_bookings(self, scope):
        """Most recently submitted known Booking per robot, including open Bookings."""
        rows = self.db._all('SELECT * FROM rmf_requests WHERE scope=? AND booking_id IS NOT NULL '
                            'ORDER BY submitted_at, rowid', (scope,))
        return {row['robot_id']: row for row in rows}
