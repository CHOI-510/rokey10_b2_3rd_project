"""작업자 · 관리자 GUI (PC B) — 1차 통합용 기본 화면.

보는 것: /control/status (로봇 · 작업 · 재고)
하는 것: 작업 지시(자동 배정 / 로봇 지정) · 정비 완료 · 작업 취소 · 로봇 소환 · 재고 조정 · 비상정지
        장비 조작 (리프트 1 · 2 올리기/내리기 · 지게차 부르기/꺼내기/내려놓기/복귀 · 차량 입고/출고 · equipment.yaml)
모든 요청은 관제 서비스로만 보낸다. 로봇 노드를 직접 부르지 않는다.

ROS 는 백그라운드 스레드에서 spin, 화면은 QTimer 로 300 ms 마다 최신 상태를 그린다.
관리자용 화면 (PC B). 작업자용 태블릿 화면은 repair_web (웹 + rosbridge).
"""
import hashlib
import json
import signal
import sqlite3
import sys
import threading
import time
from collections import deque
from contextlib import closing
from pathlib import Path
from uuid import uuid4

import rclpy
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from repair_interfaces.msg import BayState, EquipmentState, ItemRequest, RobotState, SystemStatus, TaskState
from repair_interfaces.srv import (EquipmentCommand, IdempotentWorkRequest, InventoryAdjust, Summon,
                                   TaskCancel, WorkDone, WorkRequest)
from std_srvs.srv import SetBool

from repair_common import names
from repair_common.config_loader import load_equipment, load_locations, load_robots

ROBOT_STATE = {
    RobotState.CHARGING: ('충전 대기', '#2e9d5b'), RobotState.MOVING: ('이동', '#2f6fb2'),
    RobotState.DETECTING: ('인식', '#7a52c7'), RobotState.PICKING: ('집기', '#2f6fb2'),
    RobotState.PLACING: ('놓기', '#2f6fb2'), RobotState.WAITING: ('대기', '#d79a1e'),
    RobotState.BLOCKED: ('막힘', '#d79a1e'), RobotState.FAILED: ('실패', '#c8423b'),
    RobotState.ESTOP: ('비상정지', '#c8423b'),
    RobotState.YIELDING: ('양보 중', '#d79a1e'), RobotState.OFFLINE: ('연결 없음', '#6b7a8c'),
}
EQUIP_STATE = {
    EquipmentState.IDLE: ('대기', '#2e9d5b'), EquipmentState.BUSY: ('동작 중', '#2f6fb2'),
    EquipmentState.FAILED: ('실패', '#c8423b'), EquipmentState.OFFLINE: ('연결 없음', '#6b7a8c'),
}
BAY_STATE = {
    BayState.EMPTY: ('공실', '#6b7a8c'), BayState.PARKED: ('만실 · 대기', '#2e9d5b'),
    BayState.IN_SERVICE: ('만실 · 정비 중', '#d79a1e'), BayState.MOVING: ('입출고 중', '#2f6fb2'),
}
POS_LABEL = {'lowered': '내려감', 'raised': '올라감', 'moving': '움직이는 중', 'unknown': '확인 필요'}
OP_LABEL = {'raise': '올리기', 'lower': '내리기', 'goto': '부르기', 'pick': '꺼내기', 'place': '내려놓기',
            'home': '복귀', 'enter': '입고', 'exit': '출고'}
TASK_STATE = {
    TaskState.PREPARING: ('접수', '#6b7a8c'), TaskState.WORKING: ('진행', '#2f6fb2'),
    TaskState.ASSISTING: ('정비 중', '#d79a1e'), TaskState.SUCCESS: ('완료', '#2e9d5b'),
    TaskState.FAILED: ('실패', '#c8423b'), TaskState.ALLOCATING: ('배정 대기', '#d79a1e'),
    TaskState.CANCELED: ('취소', '#6b7a8c'),
}


def move_banner(equipment, eq_cfg, routes, zones):
    """움직이는 차량 · 지게차 → 경고 문구 목록 (웹 app.js moveBanner 와 같은 규칙)."""
    def zl(ids):
        return ' · '.join((zones.get(z) or {}).get('label', z) for z in ids or [])
    out = []
    for e in equipment:
        if e.state != EquipmentState.BUSY:
            continue
        c = eq_cfg.get(e.equipment_id) or {}
        name = c.get('label', e.equipment_id)
        op, _, target = (e.command or '').partition(' ')
        if c.get('kind') == 'vehicle' and op in ('enter', 'exit'):
            lift = target if op == 'enter' else e.position
            where = (eq_cfg.get(lift) or {}).get('label', lift)
            area = zl((routes.get('vehicle') or {}).get(lift))
            out.append(f'🚗 {name} {where} {"입고" if op == "enter" else "출고"} 중 — {area or "차량 동선"} 접근 금지')
        elif c.get('kind') == 'forklift':
            what = {'goto': '부르기', 'pick': '꺼내기', 'place': '내려놓기', 'home': '복귀'}.get(op, op or '이동')
            out.append(f'🚜 {name} {what}{f"({target})" if target else ""} 중 — {zl(routes.get("forklift")) or "지게차 구역"} 접근 금지')
    return out


class PendingWork:
    """Keep the admission key for an unacknowledged form submission."""
    def __init__(self, path):
        self.path = Path(path)

    def request(self, req):
        payload = json.dumps([[(item.item, item.count) for item in req.items],
                              req.workplace, list(req.robot_ids)], separators=(',', ':'))
        key = hashlib.sha256(payload.encode()).hexdigest()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute('CREATE TABLE IF NOT EXISTS pending_work (payload TEXT PRIMARY KEY, request_id TEXT)')
            db.execute('INSERT OR IGNORE INTO pending_work VALUES (?,?)', (key, uuid4().hex))
            request_id, = db.execute('SELECT request_id FROM pending_work WHERE payload=?', (key,)).fetchone()
        return key, IdempotentWorkRequest.Request(
            request_id=request_id, items=req.items, workplace=req.workplace, robot_ids=req.robot_ids)

    def acknowledge(self, key, request_id):
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute('DELETE FROM pending_work WHERE payload=? AND request_id=?', (key, request_id))


class GuiNode(Node):
    def __init__(self):
        super().__init__('worker_gui')
        self.status = None
        data = QtCore.QStandardPaths.writableLocation(QtCore.QStandardPaths.GenericDataLocation)
        self.pending_work = PendingWork(Path(data) / 'repair' / 'pending_work.db')
        self.messages = deque(maxlen=50)          # 서비스 응답 → 화면 스레드로 전달
        self.popups = deque(maxlen=10)            # 거절된 장비 명령 → 팝업 (로봇이 동선에 있음 등)
        self.create_subscription(SystemStatus, names.SYSTEM_STATUS, self._on_status, 10)
        self.cli = {
            'work': self.create_client(IdempotentWorkRequest, names.WORK_REQUEST_IDEMPOTENT),
            'done': self.create_client(WorkDone, names.WORK_DONE),
            'cancel': self.create_client(TaskCancel, names.TASK_CANCEL),
            'summon': self.create_client(Summon, names.SUMMON),
            'inv': self.create_client(InventoryAdjust, names.INVENTORY_ADJUST),
            'estop': self.create_client(SetBool, names.ESTOP),
            'equip': self.create_client(EquipmentCommand, names.EQUIPMENT_COMMAND),
        }

    def _on_status(self, msg):
        self.status = msg

    def call(self, key, req):
        cli = self.cli[key]
        if not cli.service_is_ready():
            self.messages.append('관제 연결 안 됨')
            return
        try:
            pending_key = None
            if key == 'work':
                pending_key, req = self.pending_work.request(req)
            fut = cli.call_async(req)
        except Exception as error:
            self.messages.append(f'요청 전송 오류: {error}')
            return

        def reply(future):
            try:
                res = future.result()
                if pending_key is not None:
                    self.pending_work.acknowledge(pending_key, req.request_id)
                self._on_reply(key, res)
            except Exception as error:
                self.messages.append(f'응답 확인 실패: {error}')

        fut.add_done_callback(reply)

    def _on_reply(self, key, res):
        msg = getattr(res, 'message', '응답 없음')
        self.messages.append(msg)
        if key == 'equip' and not getattr(res, 'accepted', True):
            self.popups.append(msg)


def _cell(text, color=None, bold=False):
    it = QtWidgets.QTableWidgetItem(str(text))
    it.setFlags(it.flags() & ~QtCore.Qt.ItemIsEditable)
    if color:
        it.setForeground(QtGui.QColor(color))
    if bold:
        f = it.font()
        f.setBold(True)
        it.setFont(f)
    return it


def _table(headers, fit=False):
    t = QtWidgets.QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.horizontalHeader().setStretchLastSection(True)
    if fit:                                      # 상태판: 가로 스크롤 없이 칸 너비에 맞춤
        t.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
    t.verticalHeader().setVisible(False)
    t.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
    t.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
    return t


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, node: GuiNode):
        super().__init__()
        self.node = node
        self.locs = load_locations()
        self.robot_ids = list(load_robots()['robots'])
        eq = load_equipment()
        self.eq_cfg, self.routes = eq.get('equipment') or {}, eq.get('routes') or {}
        self.setWindowTitle('정비소 로봇 관제 · B2')
        self.resize(1500, 840)

        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        v = QtWidgets.QVBoxLayout(root)

        # ── 상단 바
        top = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel('정비소 어시스턴트 로봇 관제')
        title.setStyleSheet('font-size:20px;font-weight:700;')
        self.conn = QtWidgets.QLabel('● 연결 대기')
        self.estop_btn = QtWidgets.QPushButton('비상정지')
        self.estop_btn.setCheckable(True)
        self.estop_btn.setMinimumHeight(40)
        self.estop_btn.setStyleSheet('QPushButton{background:#c8423b;color:white;font-weight:700;padding:0 24px}'
                                     'QPushButton:checked{background:#7a1f1a}')
        self.estop_btn.toggled.connect(self.on_estop)
        top.addWidget(title)
        top.addStretch()
        top.addWidget(self.conn)
        top.addWidget(self.estop_btn)
        v.addLayout(top)

        # ── 차량 · 지게차 이동 중 경고 띠 (사람 · 로봇 모두 동선에서 비켜야 함)
        self.move_banner = QtWidgets.QLabel()
        self.move_banner.setAlignment(QtCore.Qt.AlignCenter)
        self.move_banner.setStyleSheet('background:qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #ffc928,stop:1 #ffb000);'
                                       'color:#3a2a00;font-size:16px;font-weight:800;padding:8px;'
                                       'border:2px solid #3a2a00;border-radius:6px')
        self.move_banner.hide()
        v.addWidget(self.move_banner)

        grid = QtWidgets.QHBoxLayout()
        v.addLayout(grid, 1)

        # ── 조작: 작업 지시 · 소환 · 장비 조작 (화면 오른쪽에 놓임)
        left = QtWidgets.QVBoxLayout()
        grid.addLayout(left, 1)

        g = QtWidgets.QGroupBox('작업 지시')
        f = QtWidgets.QFormLayout(g)
        self.workplace = QtWidgets.QComboBox()
        self.workplace.addItems(list(self.locs['workplaces']))
        f.addRow('정비구역', self.workplace)
        self.item_rows = []
        for item, c in self.locs['items'].items():
            if c['pick_from'] == 'workplace':
                continue
            chk = QtWidgets.QCheckBox(c.get('name', item))
            rob = QtWidgets.QComboBox()
            rob.addItems(['자동 배정'] + self.robot_ids)
            f.addRow(chk, rob)
            self.item_rows.append((item, chk, rob))
        btn = QtWidgets.QPushButton('작업 요청')
        btn.setMinimumHeight(36)
        btn.clicked.connect(self.on_request)
        f.addRow(btn)
        left.addWidget(g)

        g = QtWidgets.QGroupBox('로봇 소환')
        f = QtWidgets.QFormLayout(g)
        self.summon_robot = QtWidgets.QComboBox()
        self.summon_robot.addItems(self.robot_ids)
        self.summon_loc = QtWidgets.QComboBox()
        self.summon_loc.addItems(list(self.locs['locations']))
        f.addRow('로봇', self.summon_robot)
        f.addRow('장소', self.summon_loc)
        btn = QtWidgets.QPushButton('소환')
        btn.clicked.connect(self.on_summon)
        f.addRow(btn)
        left.addWidget(g)

        g = QtWidgets.QGroupBox('장비 조작')
        f = QtWidgets.QFormLayout(g)
        for eid, c in (load_equipment().get('equipment') or {}).items():
            row = QtWidgets.QHBoxLayout()
            ops = c.get('ops') or {}
            for op in ops:                               # 명령마다 equipment.yaml 의 ops[명령] 만 선택지로
                cb = None
                if ops[op]:
                    cb = QtWidgets.QComboBox()
                    cb.addItems(ops[op])
                    row.addWidget(cb, 1)
                b = QtWidgets.QPushButton(OP_LABEL.get(op, op))
                b.clicked.connect(lambda _, e=eid, o=op, cb=cb, need=bool(ops[op]):
                                  self.on_equipment(e, o, cb.currentText() if (cb and need) else ''))
                row.addWidget(b, 1)
            b = QtWidgets.QPushButton('정지')
            b.setStyleSheet('color:#c8423b')
            b.clicked.connect(lambda _, e=eid: self.on_equipment(e, 'stop', ''))
            row.addWidget(b, 1)
            f.addRow(c.get('label', eid), row)
        left.addWidget(g)
        left.addStretch()

        # ── 가운데: 작업 현황
        mid = QtWidgets.QVBoxLayout()
        grid.addLayout(mid, 2)
        g = QtWidgets.QGroupBox('작업 현황')
        gl = QtWidgets.QVBoxLayout(g)
        self.task_table = _table(['작업', '구역', '품목', '로봇', '상태', '진행 단계'])
        gl.addWidget(self.task_table)
        row = QtWidgets.QHBoxLayout()
        btn = QtWidgets.QPushButton('선택 작업 정비 완료 → 회수 시작')
        btn.setMinimumHeight(36)
        btn.clicked.connect(self.on_done)
        row.addWidget(btn, 3)
        btn = QtWidgets.QPushButton('작업 취소')
        btn.setMinimumHeight(36)
        btn.clicked.connect(self.on_cancel)
        row.addWidget(btn, 1)
        gl.addLayout(row)
        mid.addWidget(g)

        # ── 상태판: 로봇 상태 · 정비구역 · 장비 상태 · 재고 (화면 왼쪽에 놓임)
        right = QtWidgets.QVBoxLayout()
        grid.addLayout(right, 2)
        g = QtWidgets.QGroupBox('로봇 상태')
        gl = QtWidgets.QVBoxLayout(g)
        self.robot_table = _table(['로봇', '상태', '배터리', '위치', '작업'], fit=True)
        self.robot_table.setMinimumHeight(185)                 # 4 ~ 5 줄이 스크롤 없이 보이게
        gl.addWidget(self.robot_table)
        right.addWidget(g, 1)

        g = QtWidgets.QGroupBox('정비구역')
        gl = QtWidgets.QVBoxLayout(g)
        self.bay_table = _table(['구역', '상태', '차량', '리프트', '작업'], fit=True)
        gl.addWidget(self.bay_table)
        right.addWidget(g, 1)

        g = QtWidgets.QGroupBox('장비 상태')
        gl = QtWidgets.QVBoxLayout(g)
        self.equip_table = _table(['장비', '상태', '위치', '화물', '명령 · 단계'], fit=True)
        self.equip_table.setMinimumHeight(185)                 # 4 ~ 5 줄이 스크롤 없이 보이게
        gl.addWidget(self.equip_table)
        right.addWidget(g, 1)

        g = QtWidgets.QGroupBox('재고')
        gl = QtWidgets.QVBoxLayout(g)
        self.inv_table = _table(['품목', '보관 위치', '수량', '최소'], fit=True)
        gl.addWidget(self.inv_table)
        row = QtWidgets.QHBoxLayout()
        for label, d in (('입고 +1', 1), ('출고 -1', -1)):
            b = QtWidgets.QPushButton(label)
            b.clicked.connect(lambda _, d=d: self.on_inventory(d))
            row.addWidget(b)
        gl.addLayout(row)
        right.addWidget(g, 1)

        g = QtWidgets.QGroupBox('알림 · 통계')
        gl = QtWidgets.QVBoxLayout(g)
        self.stats = QtWidgets.QLabel('-')
        self.stats.setStyleSheet('font-weight:700')
        self.alerts = QtWidgets.QListWidget()
        gl.addWidget(self.stats)
        gl.addWidget(self.alerts)
        mid.addWidget(g)

        # 배치: 왼쪽 = 보기 (로봇 · 정비구역 · 장비 · 재고) · 가운데 = 작업 현황 · 알림 · 오른쪽 = 누르기 (지시 · 소환 · 장비 조작)
        for lay in (left, mid, right):
            grid.removeItem(lay)
        for lay, stretch in ((right, 5), (mid, 4), (left, 0)):   # 조작 칸은 버튼 최소 폭만, 남는 폭은 상태판 · 현황에
            grid.addLayout(lay, stretch)

        self.statusBar().showMessage('준비')
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(300)

    # ── 요청
    def on_request(self):
        req = WorkRequest.Request()
        req.workplace = self.workplace.currentText()
        for item, chk, rob in self.item_rows:
            if chk.isChecked():
                req.items.append(ItemRequest(item=item, count=1))
                req.robot_ids.append('' if rob.currentIndex() == 0 else rob.currentText())
        if not req.items:
            self.statusBar().showMessage('품목을 선택하세요')
            return
        self.node.call('work', req)

    def on_done(self):
        row = self.task_table.currentRow()
        if row < 0:
            self.statusBar().showMessage('작업을 선택하세요')
            return
        self.node.call('done', WorkDone.Request(task_id=self.task_table.item(row, 0).text()))

    def on_cancel(self):
        row = self.task_table.currentRow()
        if row < 0:
            self.statusBar().showMessage('작업을 선택하세요')
            return
        tid = self.task_table.item(row, 0).text()
        if QtWidgets.QMessageBox.question(self, '작업 취소', f'{tid} 를 취소할까요?') == QtWidgets.QMessageBox.Yes:
            self.node.call('cancel', TaskCancel.Request(task_id=tid))

    def on_summon(self):
        self.node.call('summon', Summon.Request(robot_id=self.summon_robot.currentText(),
                                                location=self.summon_loc.currentText()))

    def on_inventory(self, delta):
        row = self.inv_table.currentRow()
        if row < 0:
            self.statusBar().showMessage('품목을 선택하세요')
            return
        self.node.call('inv', InventoryAdjust.Request(item=self.inv_table.item(row, 0).text(), delta=delta))

    def on_equipment(self, eid, op, target):
        self.node.call('equip', EquipmentCommand.Request(equipment_id=eid, operation=op, target=target))

    def on_estop(self, on):
        self.node.call('estop', SetBool.Request(data=on))

    # ── 화면 갱신
    def refresh(self):
        while self.node.messages:
            self.statusBar().showMessage(self.node.messages.popleft(), 5000)
        while self.node.popups:                  # 모달 대신 show() → 화면 갱신 타이머가 멈추지 않게
            box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Warning, '장비 명령 거절',
                                        self.node.popups.popleft(), QtWidgets.QMessageBox.Ok, self)
            box.setAttribute(QtCore.Qt.WA_DeleteOnClose)
            box.show()
        s = self.node.status
        if s is None:
            return
        lines = move_banner(getattr(s, 'equipment', []), self.eq_cfg, self.routes, self.locs.get('zones') or {})
        self.move_banner.setText('\n'.join(lines))
        self.move_banner.setVisible(bool(lines))
        self.conn.setText('● 관제 연결됨')
        self.conn.setStyleSheet('color:#2e9d5b;font-weight:700')

        self.robot_table.setRowCount(len(s.robots))
        for i, r in enumerate(s.robots):
            text, color = ROBOT_STATE.get(r.state, (str(r.state), None))
            bat_color = '#c8423b' if r.battery < 40 else None
            for j, c in enumerate([_cell(r.robot_id, bold=True), _cell(text, color, True),
                                   _cell(f'{r.battery:.0f}%', bat_color), _cell(r.location),
                                   _cell(r.task_id or '-')]):
                self.robot_table.setItem(i, j, c)

        equip = list(getattr(s, 'equipment', []))
        self.equip_table.setRowCount(len(equip))
        for i, e in enumerate(equip):
            text, color = EQUIP_STATE.get(e.state, (str(e.state), None))
            detail = ' · '.join(x for x in (e.command, e.phase if e.state == EquipmentState.BUSY else e.message) if x)
            for j, c in enumerate([_cell(e.label or e.equipment_id, bold=True), _cell(text, color, True),
                                   _cell(e.position or '-'), _cell('적재' if e.holding else '-'),
                                   _cell(detail or '-')]):
                self.equip_table.setItem(i, j, c)

        bays = list(getattr(s, 'bays', []))
        self.bay_table.setRowCount(len(bays))
        for i, b in enumerate(bays):
            text, color = BAY_STATE.get(b.state, (str(b.state), None))
            for j, c in enumerate([_cell(b.workplace, bold=True), _cell(text, color, True), _cell(b.vehicle_id or '-'),
                                   _cell(POS_LABEL.get(b.lift_position, b.lift_position or '-')),
                                   _cell(b.task_id or '-')]):
                self.bay_table.setItem(i, j, c)

        sel = self.task_table.currentRow()
        tasks = list(reversed(s.tasks))
        self.task_table.setRowCount(len(tasks))
        for i, t in enumerate(tasks):
            text, color = TASK_STATE.get(t.state, (str(t.state), None))
            for j, c in enumerate([_cell(t.task_id, bold=True), _cell(t.workplace),
                                   _cell(', '.join(x.item for x in t.items)), _cell(', '.join(t.robots)),
                                   _cell(text, color, True), _cell(t.step)]):
                self.task_table.setItem(i, j, c)
        if 0 <= sel < len(tasks):
            self.task_table.selectRow(sel)

        sel = self.inv_table.currentRow()
        self.inv_table.setRowCount(len(s.inventory))
        for i, it in enumerate(s.inventory):
            low = '#c8423b' if it.count <= it.min_count else None
            for j, c in enumerate([_cell(it.item, bold=True), _cell(it.location),
                                   _cell(it.count, low, True), _cell(it.min_count)]):
                self.inv_table.setItem(i, j, c)
        if 0 <= sel < len(s.inventory):
            self.inv_table.selectRow(sel)

        self.stats.setText(f'끝난 작업 {s.tasks_done} · 성공 {s.tasks_success} · 실패 {s.tasks_failed} · '
                           f'성공률 {s.success_rate * 100:.0f}% · 평균 {s.avg_task_sec:.0f}s')
        events = list(s.events)
        key = (len(events), events[-1].stamp if events else 0)
        if key != getattr(self, '_alert_key', None):
            self._alert_key = key
            self.alerts.clear()
            colors = {'warn': '#b7791f', 'error': '#c8423b'}
            for e in reversed(events):
                tag = ' '.join(x for x in (e.robot_id, e.task_id) if x)
                it = QtWidgets.QListWidgetItem(
                    f'{time.strftime("%H:%M:%S", time.localtime(e.stamp))}  {tag}  {e.message}')
                if e.level in colors:
                    it.setForeground(QtGui.QColor(colors[e.level]))
                self.alerts.addItem(it)

        if self.estop_btn.isChecked() != s.estop:
            self.estop_btn.blockSignals(True)
            self.estop_btn.setChecked(s.estop)
            self.estop_btn.blockSignals(False)


def _spin(ex):
    try:
        ex.spin()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass                                    # 종료 신호 → 조용히 끝냄


def main():
    rclpy.init()
    node = GuiNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=_spin, args=(ex,), daemon=True).start()

    app = QtWidgets.QApplication(sys.argv)
    # Ctrl+C · launch 종료(SIGINT/SIGTERM) 를 Qt 가 삼키지 않게 → 창 닫기
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    watchdog = QtCore.QTimer()                  # 파이썬이 신호를 처리할 틈 + ROS 가 먼저 꺼진 경우 감지
    watchdog.timeout.connect(lambda: None if rclpy.ok() else app.quit())
    watchdog.start(200)

    win = MainWindow(node)
    win.show()
    code = app.exec_()
    ex.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
