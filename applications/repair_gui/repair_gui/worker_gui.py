"""관리자 GUI (PC B) — 관제 상태판 · 조작판.

보는 것: /control/status (로봇 · 카메라 · 작업 · 정비구역 · 장비 · 재고 · 세션 · 대기열 · 협동 · 대피 · 구역 잠금 · 로그)
하는 것: 작업 요청(자동 배정 / 로봇 지정) · 운영 명령 · 정비 완료 · 작업 취소 · 로봇 소환 · 재고 조정 · 장비 조작 · 비상정지
모든 요청은 관제 서비스로만 보낸다. 로봇 노드를 직접 부르지 않는다.

화면: 위 = 상단 바(요약 · 연결 · 비상정지) + 차량 경고 띠
      가운데 = 로봇 카드(robot1~3 카메라 포함) → 아래 탭(작업 · 정비구역/장비 · 재고 · 운영 상태) + 로그
      오른쪽 = 조작 탭(작업 요청 · 운영 명령 · 소환 · 장비)
카메라: 관제가 robot.camera 로 정한 것만 구독(이동 = nav_cam · 팔 작업 = wrist_cam) · 충전 · 대기면 구독 해제.
로그: status.events(최근 100개)를 GUI 에서 누적(최대 2000) · 수준 · 로봇 · 구분 · 검색 · 일시정지.
ROS 는 백그라운드 스레드에서 spin, 화면은 QTimer 로 300 ms 마다 최신 상태를 그린다.
작업자용 태블릿 화면은 repair_web (웹 + rosbridge).
"""
import json
import signal
import sys
import threading
import time
from collections import deque

import rclpy
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from repair_interfaces.msg import BayState, EquipmentState, ItemRequest, RobotState, SystemStatus, TaskState
from repair_interfaces.srv import (EquipmentCommand, InventoryAdjust, OpsCommand, Summon, TaskCancel, WorkDone,
                                   WorkRequest)
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool

from repair_common import names
from repair_common.config_loader import load_cctv, load_equipment, load_locations, load_robots

from . import ops_view, ui_scale
from .db_view import DbDashboard
from .map_widget import ShopMap
from .ui_scale import css, px

# ── 색 (한 곳에서만 정의)
C_OK, C_BLUE, C_PURPLE, C_WARN, C_BAD, C_MUTED = '#1f8a4c', '#2563b8', '#6d4bc2', '#b7791f', '#c2382f', '#6b7a8c'
C_BG, C_CARD, C_LINE, C_TEXT, C_SUB = '#f3f5f8', '#ffffff', '#dde3ea', '#1d2633', '#5b6778'

ROBOT_STATE = {
    RobotState.CHARGING: ('충전 대기', C_OK), RobotState.MOVING: ('이동', C_BLUE),
    RobotState.DETECTING: ('인식', C_PURPLE), RobotState.PICKING: ('집기', C_BLUE),
    RobotState.PLACING: ('놓기', C_BLUE), RobotState.WAITING: ('대기', C_WARN),
    RobotState.BLOCKED: ('막힘', C_WARN), RobotState.FAILED: ('실패', C_BAD),
    RobotState.ESTOP: ('비상정지', C_BAD),
    RobotState.WAIT_OPERATOR: ('작업자 확인 필요', C_WARN),
    RobotState.YIELDING: ('양보 중', C_WARN), RobotState.OFFLINE: ('연결 없음', C_MUTED),
}
EQUIP_STATE = {
    EquipmentState.IDLE: ('대기', C_OK), EquipmentState.BUSY: ('동작 중', C_BLUE),
    EquipmentState.FAILED: ('실패', C_BAD), EquipmentState.OFFLINE: ('연결 없음', C_MUTED),
}
BAY_STATE = {
    BayState.EMPTY: ('공실', C_MUTED), BayState.PARKED: ('만실 · 대기', C_OK),
    BayState.IN_SERVICE: ('만실 · 정비 중', C_WARN), BayState.MOVING: ('입출고 중', C_BLUE),
}
POS_LABEL = {'lowered': '내려감', 'raised': '올라감', 'moving': '움직이는 중', 'unknown': '확인 필요'}
OP_LABEL = {'raise': '올리기', 'lower': '내리기', 'enter': '입고', 'exit': '출고', 'confirm': '위치 확인'}
TASK_STATE = {
    TaskState.PREPARING: ('접수', C_MUTED), TaskState.WORKING: ('진행', C_BLUE),
    TaskState.ASSISTING: ('정비 중', C_WARN), TaskState.SUCCESS: ('완료', C_OK),
    TaskState.FAILED: ('실패', C_BAD), TaskState.ALLOCATING: ('배정 대기', C_WARN),
    TaskState.CANCELED: ('취소', C_MUTED),
}
LEVEL_COLOR = {'warn': C_WARN, 'error': C_BAD}
CAM_W, CAM_H = 640, 403            # 로봇 카메라 영상 비율 (nav_cam · wrist_cam)
CAM_CROP = 0.15                    # 이만큼까지는 잘라서 칸을 채우고, 넘으면 여백을 두고 전부 보여 준다
CAM_LABEL = {'nav_cam': '주행 카메라', 'wrist_cam': '손목 카메라'}

# 크기는 기준 px 로 적는다 · 화면에 쓸 때 ui_scale.css() 가 키운다
STYLE = f"""
QMainWindow, QWidget#root {{ background:{C_BG}; }}
QWidget {{ color:{C_TEXT}; font-size:13px; }}
QFrame#card {{ background:{C_CARD}; border:1px solid {C_LINE}; border-radius:10px; }}
QLabel#h1 {{ font-size:19px; font-weight:800; }}
QLabel#sub {{ color:{C_SUB}; }}
QLabel#chip {{ background:#e9eef5; border-radius:10px; padding:3px 10px; color:{C_SUB}; font-weight:600; }}
QLabel#cam {{ background:#0f141b; color:#8fa1b8; border-radius:6px; }}
QTabWidget::pane {{ border:1px solid {C_LINE}; border-radius:8px; background:{C_CARD}; top:-1px; }}
QTabBar::tab {{ background:transparent; padding:8px 12px; color:{C_SUB}; font-weight:600; border:none; }}
QTabBar::tab:selected {{ color:{C_BLUE}; border-bottom:2px solid {C_BLUE}; }}
QGroupBox {{ border:1px solid {C_LINE}; border-radius:8px; margin-top:14px; padding:10px 8px 8px 8px;
             background:{C_CARD}; font-weight:700; }}
QGroupBox::title {{ subcontrol-origin:margin; left:10px; padding:0 4px; color:{C_SUB}; }}
QPushButton {{ background:#ffffff; border:1px solid #c9d1dc; border-radius:6px; padding:8px 10px; font-weight:600; }}
QPushButton:hover {{ background:#eef3fa; border-color:{C_BLUE}; }}
QPushButton:pressed {{ background:#dbe6f5; }}
QPushButton:disabled {{ color:#a7b0bc; background:#f4f6f9; border-color:#e1e6ec; }}
QPushButton#primary {{ background:{C_BLUE}; color:white; border:none; font-weight:700; }}
QPushButton#primary:hover {{ background:#1d4f94; }}
QPushButton#danger {{ color:{C_BAD}; }}
QPushButton#pagebtn {{ border-radius:15px; padding:7px 16px; font-weight:700; color:{C_SUB}; }}
QPushButton#pagebtn:checked {{ background:{C_TEXT}; color:white; border-color:{C_TEXT}; }}
QPushButton#estop {{ background:{C_BAD}; color:white; border:none; font-weight:800; font-size:15px;
                     padding:10px 28px; border-radius:8px; }}
QPushButton#estop:checked {{ background:#6e1a15; }}
QComboBox, QLineEdit {{ background:white; border:1px solid #c9d1dc; border-radius:6px; padding:5px 8px; }}
QComboBox::drop-down {{ border:none; width:20px; }}
QCheckBox {{ spacing:8px; }}
QCheckBox::indicator {{ width:16px; height:16px; border:2px solid #8fa1b8; border-radius:4px; background:white; }}
QCheckBox::indicator:checked {{ background:{C_BLUE}; border-color:{C_BLUE}; }}
QCheckBox::indicator:disabled {{ border-color:#d5dbe3; background:#f4f6f9; }}
QTableWidget {{ background:white; border:none; gridline-color:#edf0f4; selection-background-color:#dbe6f5;
                selection-color:{C_TEXT}; }}
QHeaderView::section {{ background:#f6f8fb; border:none; border-bottom:1px solid {C_LINE}; padding:5px;
                        color:{C_SUB}; font-weight:700; }}
QListWidget {{ background:white; border:1px solid {C_LINE}; border-radius:8px; font-family:'Noto Sans Mono CJK KR',
               'DejaVu Sans Mono', monospace; font-size:12px; }}
QProgressBar {{ border:none; background:#e9eef5; border-radius:4px; height:8px; text-align:center; }}
QStatusBar {{ color:{C_SUB}; }}
"""


def robots_for(item_cfg, robot_cfg):
    """그 품목을 지정 배정할 수 있는 로봇 ID (locations.yaml items.requires = robots.yaml hardware).
    관제 Allocator.matches 와 같은 규칙 · requires 가 없으면 전부 (웹 app.js robotsFor 와 같음)."""
    need = item_cfg.get('requires')
    return [rid for rid, rc in robot_cfg.items() if not need or rc.get('hardware') == need]


def move_banner(equipment, eq_cfg, routes, zones):
    """움직이는 차량 → 경고 문구 목록 (웹 app.js moveBanner 와 같은 규칙)."""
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
    return out


class GuiNode(Node):
    def __init__(self):
        super().__init__('worker_gui')
        self.status = None
        self.messages = deque(maxlen=50)          # 서비스 응답 → 화면 스레드로 전달
        self.popups = deque(maxlen=10)            # 거절된 장비 · 운영 명령 → 팝업 (로봇이 동선에 있음 등)
        self.create_subscription(SystemStatus, names.SYSTEM_STATUS, self._on_status, 10)
        # DB 화면은 관제와 같은 PC 의 SQLite 를 읽기 전용으로 (pc_b.launch.py 의 db_path 와 같게)
        self.db_path = str(self.declare_parameter('db_path', '').value or '') if hasattr(self, 'declare_parameter') else ''
        self.cam_subs = {}                         # robot_id → (topic, subscription) · 작동 중인 로봇만
        self.cam_frames = {}                       # topic → 최신 Image
        self.cli = {
            'work': self.create_client(WorkRequest, names.WORK_REQUEST),
            'done': self.create_client(WorkDone, names.WORK_DONE),
            'cancel': self.create_client(TaskCancel, names.TASK_CANCEL),
            'summon': self.create_client(Summon, names.SUMMON),
            'inv': self.create_client(InventoryAdjust, names.INVENTORY_ADJUST),
            'estop': self.create_client(SetBool, names.ESTOP),
            'equip': self.create_client(EquipmentCommand, names.EQUIPMENT_COMMAND),
            'ops': self.create_client(OpsCommand, names.OPS_COMMAND),
            'recovery': self.create_client(OpsCommand, names.OPERATOR_RECOVERY),
        }

    def _on_status(self, msg):
        self.status = msg

    def call(self, key, req):
        cli = self.cli[key]
        if not cli.service_is_ready():
            self.messages.append('관제 연결 안 됨')
            return
        fut = cli.call_async(req)
        fut.add_done_callback(lambda f: self._on_reply(key, f.result()))

    def watch_cameras(self, plan: dict):
        """plan = {robot_id: topic | ''}. 바뀐 로봇만 구독을 바꾸고, '' 이면 해제 (대역폭)."""
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=1)
        for rid, topic in plan.items():
            cur = self.cam_subs.get(rid)
            if (cur[0] if cur else '') == topic:
                continue
            if cur:
                self.destroy_subscription(cur[1])
                self.cam_frames.pop(cur[0], None)
                del self.cam_subs[rid]
            if topic:
                sub = self.create_subscription(Image, topic, lambda m, t=topic: self.cam_frames.__setitem__(t, m), qos)
                self.cam_subs[rid] = (topic, sub)

    def _on_reply(self, key, res):
        msg = getattr(res, 'message', '응답 없음')
        self.messages.append(msg)
        if key in ('equip', 'ops', 'recovery') and not getattr(res, 'accepted', True):
            self.popups.append(msg)


# ── 작은 위젯 도우미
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


def _table(headers):
    t = QtWidgets.QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(headers)
    h = t.horizontalHeader()
    h.setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
    h.setHighlightSections(False)
    t.verticalHeader().setVisible(False)
    t.verticalHeader().setDefaultSectionSize(px(30))
    t.setShowGrid(False)
    t.setAlternatingRowColors(True)
    t.setStyleSheet('alternate-background-color:#f8fafc;')
    t.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
    t.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
    return t


def _fill(table, rows):
    """rows = [[QTableWidgetItem, ...], ...] · 선택 줄 유지."""
    sel = table.currentRow()
    table.setRowCount(len(rows))
    for i, row in enumerate(rows):
        for j, c in enumerate(row):
            table.setItem(i, j, c)
    if 0 <= sel < len(rows):
        table.selectRow(sel)


def _card(layout_cls=QtWidgets.QVBoxLayout):
    f = QtWidgets.QFrame()
    f.setObjectName('card')
    lay = layout_cls(f)
    lay.setContentsMargins(12, 10, 12, 12)
    return f, lay


def _badge(label: QtWidgets.QLabel, text, color):
    label.setText(text)
    label.setStyleSheet(css(f'background:{color};color:white;border-radius:10px;padding:3px 10px;font-weight:700;'))


def _btn(text, slot, kind=''):
    b = QtWidgets.QPushButton(text)
    if kind:
        b.setObjectName(kind)
    b.clicked.connect(slot)
    return b


def fit_frame(pix, size):
    """카메라 칸에 맞춘 영상. 비율이 조금만 다르면 가운데를 잘라 여백 없이 채운다."""
    if pix.isNull() or size.isEmpty():
        return pix
    a, b = pix.width() / pix.height(), size.width() / size.height()
    if 1 - min(a, b) / max(a, b) > CAM_CROP:
        return pix.scaled(size, QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation)
    big = pix.scaled(size, QtCore.Qt.KeepAspectRatioByExpanding, QtCore.Qt.SmoothTransformation)
    return big.copy((big.width() - size.width()) // 2, (big.height() - size.height()) // 2,
                    size.width(), size.height())


class RobotCard(QtWidgets.QFrame):
    """로봇 한 대: 이름 · 상태 · 배터리 · 위치 · 작업 · 제어권 · 카메라."""

    def __init__(self, rid, hardware, with_camera):
        super().__init__()
        self.setObjectName('card')
        self.rid = rid
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(12, 10, 12, 12)
        lay.setSpacing(6)
        top = QtWidgets.QHBoxLayout()
        name = QtWidgets.QLabel(css(f'<b style="font-size:16px">{rid}</b>  <span style="color:{C_SUB}">{hardware or ""}</span>'))
        self.state = QtWidgets.QLabel()
        top.addWidget(name)
        top.addStretch()
        top.addWidget(self.state)
        lay.addLayout(top)
        row = QtWidgets.QHBoxLayout()
        self.bat = QtWidgets.QProgressBar()
        self.bat.setRange(0, 100)
        self.bat.setTextVisible(False)
        self.bat.setFixedHeight(px(9))
        self.bat_txt = QtWidgets.QLabel('-')
        self.bat_txt.setFixedWidth(px(42))
        row.addWidget(self.bat, 1)
        row.addWidget(self.bat_txt)
        lay.addLayout(row)
        self.info = QtWidgets.QLabel('-')
        self.info.setObjectName('sub')
        self.info.setTextFormat(QtCore.Qt.RichText)
        self.info.setWordWrap(True)
        lay.addWidget(self.info)
        self.cam = None
        if with_camera:
            self.cam = QtWidgets.QLabel('카메라 꺼짐')
            self.cam.setObjectName('cam')
            self.cam.setAlignment(QtCore.Qt.AlignCenter)
            self.cam.setMinimumSize(200, 110)
            self.cam.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
            lay.addWidget(self.cam, 1)

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._limit_height()

    def _limit_height(self):
        """카메라 칸이 영상보다 길어지지 않게 (위아래 검은 여백 방지)."""
        if self.cam is not None:
            w = self.width() - 24
            h = max(110, round(w * CAM_H / CAM_W))
            self.cam.setMaximumHeight(h)
            rest = sum(x.sizeHint().height() for x in (self.state, self.bat_txt)) + self.info.heightForWidth(w)
            self.setMaximumHeight(h + rest + 22 + 4 * self.layout().spacing())      # 남는 높이는 아래 표 · 로그로

    def update_robot(self, r):
        if r is None:
            _badge(self.state, '상태 없음', C_MUTED)
            self.info.setText('관제 상태에 없음')
            return
        text, color = ROBOT_STATE.get(r.state, (str(r.state), C_MUTED))
        _badge(self.state, text, color)
        self.bat.setValue(int(r.battery))
        bc = C_BAD if r.battery < 40 else (C_WARN if r.battery < 60 else C_OK)
        self.bat.setStyleSheet(f'QProgressBar::chunk{{background:{bc};border-radius:4px;}}')
        self.bat_txt.setText(f'{r.battery:.0f}%')
        ctrl = getattr(r, 'control', '') or '-'
        role = getattr(r, 'role', '')
        self.info.setText(f'위치 <b>{r.location or "-"}</b> · 작업 <b>{r.task_id or "없음"}</b><br>'
                          f'제어권 {ctrl}{" · 역할 " + role if role else ""}')
        self._limit_height()

    def show_frame(self, topic, camera, frame, robot_state_text):
        if self.cam is None:
            return
        if not topic:
            self.cam.setPixmap(QtGui.QPixmap())
            self.cam.setText(f'카메라 꺼짐\n({robot_state_text})')
            return
        if frame is None or frame.encoding not in ('rgb8', 'bgr8'):
            self.cam.setPixmap(QtGui.QPixmap())
            self.cam.setText(f'{CAM_LABEL.get(camera, camera)} 수신 대기\n{topic}')
            return
        img = QtGui.QImage(bytes(frame.data), frame.width, frame.height, frame.step, QtGui.QImage.Format_RGB888)
        if frame.encoding == 'bgr8':
            img = img.rgbSwapped()
        pix = fit_frame(QtGui.QPixmap.fromImage(img), self.cam.size())
        p = QtGui.QPainter(pix)                     # 어떤 카메라인지 왼쪽 위에 표시
        f = p.font()
        f.setPixelSize(px(12))
        p.setFont(f)
        label = f'● {CAM_LABEL.get(camera, camera)}'
        fm = p.fontMetrics()
        w = fm.horizontalAdvance(label) + 12
        base = 4 + (px(20) + fm.ascent() - fm.descent()) // 2
        p.fillRect(4, 4, w, px(20), QtGui.QColor(0, 0, 0, 160))
        p.setPen(QtGui.QColor('#ff6b5e'))
        p.drawText(10, base, '●')
        p.setPen(QtGui.QColor('white'))
        p.drawText(10 + p.fontMetrics().horizontalAdvance('● '), base, CAM_LABEL.get(camera, camera))
        p.end()
        self.cam.setPixmap(pix)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, node: GuiNode):
        super().__init__()
        self.node = node
        self.locs = load_locations()
        self.robot_cfg = load_robots()['robots']
        self.robot_ids = list(self.robot_cfg)
        eq = load_equipment()
        self.eq_cfg, self.routes = eq.get('equipment') or {}, eq.get('routes') or {}
        self.log = ops_view.EventLog()
        self.setWindowTitle('정비소 로봇 관제 · B2')
        screen = QtWidgets.QApplication.primaryScreen().size()
        ui_scale.setup(screen.width(), screen.height())
        self.resize(min(screen.width(), px(1420)), min(screen.height(), px(800)))
        self.setStyleSheet(css(STYLE) + f'''
QComboBox::down-arrow {{ image:url({ui_scale.icon('down', C_SUB)}); width:{px(12)}px; height:{px(12)}px; }}
QCheckBox::indicator:checked {{ image:url({ui_scale.icon('check', 'white')}); }}
''')

        root = QtWidgets.QWidget()
        root.setObjectName('root')
        self.setCentralWidget(root)
        v = QtWidgets.QVBoxLayout(root)
        v.setContentsMargins(12, 10, 12, 6)
        v.setSpacing(8)
        v.addLayout(self._top_bar())

        self.move_banner = QtWidgets.QLabel()          # 차량 이동 중 경고 띠
        self.move_banner.setAlignment(QtCore.Qt.AlignCenter)
        self.move_banner.setStyleSheet(css('background:qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #ffc928,stop:1 #ffb000);'
                                       'color:#3a2a00;font-size:15px;font-weight:800;padding:7px;'
                                       'border:2px solid #3a2a00;border-radius:8px'))
        self.move_banner.hide()
        v.addWidget(self.move_banner)

        self.pages = QtWidgets.QStackedWidget()
        v.addWidget(self.pages, 1)
        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        split.setChildrenCollapsible(False)
        self.pages.addWidget(split)
        self.db_page = DbDashboard(node.db_path or None,
                                   {k: c.get('name', k) for k, c in (self.locs.get('items') or {}).items()})
        self.pages.addWidget(self.db_page)

        # 가운데: 로봇 카드 → (탭 | 로그)
        center = QtWidgets.QWidget()
        cl = QtWidgets.QVBoxLayout(center)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.setSpacing(8)
        cards = QtWidgets.QHBoxLayout()
        cards.setSpacing(8)
        self.cards = {}
        for rid in self.robot_ids:
            c = RobotCard(rid, self.robot_cfg[rid].get('hardware'), rid in ops_view.CAMERA_ROBOTS)
            self.cards[rid] = c
            cards.addWidget(c, 1)
        cl.addLayout(cards, 6)
        low = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        low.setChildrenCollapsible(False)
        low.addWidget(self._status_tabs())
        low.addWidget(self._log_panel())
        low.setSizes([560, 520])
        cl.addWidget(low, 5)
        split.addWidget(center)

        split.addWidget(self._control_tabs())
        split.setStretchFactor(0, 1)
        split.setSizes([px(890), px(385)])

        self.statusBar().showMessage('준비')
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(300)

    # ── 화면 구성
    def _open_cctv(self):
        existing = getattr(self, '_cctv_dialog', None)
        if existing is not None:
            existing.raise_()
            existing.activateWindow()
            return
        cameras = load_cctv().get('cameras', [])
        dialog = self._cctv_dialog = QtWidgets.QDialog(self)
        dialog.setWindowTitle('정비소 CCTV')
        dialog.setAttribute(QtCore.Qt.WA_DeleteOnClose)
        layout = QtWidgets.QGridLayout(dialog)
        feeds = {}
        for i, camera in enumerate(cameras):
            box = QtWidgets.QGroupBox(camera['label'])
            panel = QtWidgets.QVBoxLayout(box)
            view = QtWidgets.QLabel('영상 수신 대기')
            view.setAlignment(QtCore.Qt.AlignCenter)
            view.setMinimumSize(px(280), px(158))
            panel.addWidget(view)
            layout.addWidget(box, i // 2, i % 2)
            feeds[camera['id']] = (camera['topic'], view)

        self.node.watch_cameras({cid: topic for cid, (topic, _) in feeds.items()})

        def refresh():
            for topic, view in feeds.values():
                frame = self.node.cam_frames.get(topic)
                if frame is None or frame.encoding != 'rgb8':
                    continue
                img = QtGui.QImage(bytes(frame.data), frame.width, frame.height, frame.step,
                                   QtGui.QImage.Format_RGB888)
                if not img.isNull():
                    view.setPixmap(fit_frame(QtGui.QPixmap.fromImage(img), view.size()))

        def close():
            timer.stop()
            self.node.watch_cameras(dict.fromkeys(feeds, ''))
            self._cctv_dialog = None

        timer = QtCore.QTimer(dialog)
        timer.timeout.connect(refresh)
        timer.start(100)
        dialog.finished.connect(close)
        dialog.show()

    def _top_bar(self):
        top = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel('정비소 어시스턴트 로봇 관제')
        title.setObjectName('h1')
        top.addWidget(title)
        top.addSpacing(12)
        self.chips = {}
        for key in ('robots', 'tasks', 'rate', 'avg', 'mode'):
            c = QtWidgets.QLabel('-')
            c.setObjectName('chip')
            self.chips[key] = c
            top.addWidget(c)
        top.addStretch()
        self.page_btns = []
        for i, text in enumerate(('관제', 'DB · 통계')):        # 화면 전환 (카메라 없는 표 · 차트 화면)
            b = QtWidgets.QPushButton(text)
            b.setCheckable(True)
            b.setChecked(i == 0)
            b.setObjectName('pagebtn')
            b.clicked.connect(lambda _, i=i: self.show_page(i))
            self.page_btns.append(b)
            top.addWidget(b)
        cctv = QtWidgets.QPushButton('CCTV')
        cctv.clicked.connect(self._open_cctv)
        top.addWidget(cctv)
        top.addSpacing(10)
        self.conn = QtWidgets.QLabel('● 연결 대기')
        self.conn.setStyleSheet(f'color:{C_MUTED};font-weight:700')
        top.addWidget(self.conn)
        top.addSpacing(10)
        self.estop_btn = QtWidgets.QPushButton('비상정지')
        self.estop_btn.setObjectName('estop')
        self.estop_btn.setCheckable(True)
        self.estop_btn.toggled.connect(self.on_estop)
        top.addWidget(self.estop_btn)
        return top

    def _status_tabs(self):
        tabs = QtWidgets.QTabWidget()
        # 지도 (RMF lane · 닫힌 lane · 구역 잠금 · 대피 자리 · 로봇)
        map_json = self.node.declare_parameter('map_json', '').value
        self.shop_map = ShopMap(layout=json.loads(map_json) if map_json else None, robot_color=lambda r: ROBOT_STATE.get(r.state, ('', C_MUTED))[1])
        tabs.addTab(self.shop_map, '지도')
        # 작업
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        self.task_table = _table(['작업', '구역', '품목', '로봇', '상태', '진행 단계'])
        hh = self.task_table.horizontalHeader()
        for i in range(5):
            hh.setSectionResizeMode(i, QtWidgets.QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(5, QtWidgets.QHeaderView.Stretch)
        lay.addWidget(self.task_table)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(_btn('선택 작업 정비 완료 → 회수 시작', self.on_done, 'primary'), 3)
        row.addWidget(_btn('작업 취소', self.on_cancel, 'danger'), 1)
        lay.addLayout(row)
        tabs.addTab(w, '작업')
        recovery = QtWidgets.QWidget()
        recovery_layout = QtWidgets.QVBoxLayout(recovery)
        self.recovery_label = QtWidgets.QLabel('대기 중인 복구 요청 없음')
        recovery_layout.addWidget(self.recovery_label)
        self.recovery_table = _table(['로봇', '작업', '품목', '위치', '실패 단계', '원인', '조치'])
        self.recovery_table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        recovery_layout.addWidget(self.recovery_table)
        actions = QtWidgets.QHBoxLayout()
        for action, label in (
            ('complete', '수동 작업 완료 및 계속 진행'),
            ('retry', '실패 단계 재시도'),
            ('cancel', '기존 작업 취소 및 복구'),
        ):
            actions.addWidget(_btn(label, lambda _checked=False, action=action: self.on_recovery(action)))
        recovery_layout.addLayout(actions)
        self.recovery_tab = tabs.addTab(recovery, '작업자 확인')
        self.status_tabs = tabs
        self.shown_recoveries = []
        self.recovery_tokens = set()
        # 정비구역 · 장비
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        self.bay_table = _table(['정비구역', '상태', '차량', '리프트', '작업'])
        self.equip_table = _table(['장비', '상태', '위치', '명령 · 단계'])
        for title, t in (('정비구역', self.bay_table), ('장비', self.equip_table)):
            lab = QtWidgets.QLabel(f'<b>{title}</b>')
            lay.addWidget(lab)
            lay.addWidget(t, 1)
        tabs.addTab(w, '정비구역 · 장비')
        # 재고
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        self.inv_table = _table(['품목', '보관 위치', '수량', '최소'])
        lay.addWidget(self.inv_table)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(_btn('－ 출고 1', lambda: self.on_inventory(-1)))
        row.addWidget(_btn('＋ 입고 1', lambda: self.on_inventory(1), 'primary'))
        lay.addLayout(row)
        self.inv_tab_index = tabs.addTab(w, '재고')
        # 운영 상태 (세션 · 대기열 · 협동 · 대피 · 구역 잠금 · 미준비)
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        self.session_table = _table(['세션 구역', '상태', '정비 완료', '로봇', '인계 품목'])
        self.queue_table = _table(['대기 작업', '명령', '구역', '사유'])
        self.ops_state = QtWidgets.QLabel('-')
        self.ops_state.setWordWrap(True)
        self.ops_state.setTextFormat(QtCore.Qt.RichText)
        self.ops_state.setAlignment(QtCore.Qt.AlignTop | QtCore.Qt.AlignLeft)
        for title, t in (('작업장 세션', self.session_table), ('대기열', self.queue_table)):
            lay.addWidget(QtWidgets.QLabel(f'<b>{title}</b>'))
            t.setMinimumHeight(px(110))
            lay.addWidget(t, 1)
        lay.addWidget(self.ops_state)
        self.ops_tab_index = tabs.addTab(self._scroll(w), '운영 상태')
        self.status_tabs = tabs
        return tabs

    def _log_panel(self):
        f, lay = _card()
        head = QtWidgets.QHBoxLayout()
        lab = QtWidgets.QLabel('<b>로그</b>')
        self.log_count = QtWidgets.QLabel('0')
        self.log_count.setObjectName('sub')
        head.addWidget(lab)
        head.addWidget(self.log_count)
        head.addStretch()
        self.f_pause = QtWidgets.QCheckBox('일시정지')
        head.addWidget(self.f_pause)
        head.addWidget(_btn('지우기', self.on_clear_log))
        lay.addLayout(head)
        fr = QtWidgets.QHBoxLayout()
        self.f_level = QtWidgets.QComboBox()
        self.f_level.addItems(['전체 수준', 'warn', 'error'])
        self.f_robot = QtWidgets.QComboBox()
        self.f_robot.addItem('전체 로봇')
        self.f_cat = QtWidgets.QComboBox()
        self.f_cat.addItem('전체 구분')
        self.f_text = QtWidgets.QLineEdit()
        self.f_text.setPlaceholderText('검색 (메시지 · 작업 ID)')
        for wdg in (self.f_level, self.f_robot, self.f_cat):
            fr.addWidget(wdg)
        fr.addWidget(self.f_text, 1)
        lay.addLayout(fr)
        self.alerts = QtWidgets.QListWidget()
        self.alerts.setUniformItemSizes(True)
        lay.addWidget(self.alerts, 1)
        return f

    def _control_tabs(self):
        tabs = QtWidgets.QTabWidget()
        tabs.setMinimumWidth(px(370))
        tabs.setMaximumWidth(px(400))

        # 작업 요청
        w = QtWidgets.QWidget()
        f = QtWidgets.QFormLayout(w)
        f.setVerticalSpacing(8)
        self.workplace = QtWidgets.QComboBox()
        self.workplace.addItems(list(self.locs['workplaces']))
        self.workplace.currentTextChanged.connect(self._on_workplace_changed)
        f.addRow('<b>정비구역</b>', self.workplace)
        self.item_rows = []
        for item, c in self.locs['items'].items():
            if c['pick_from'] == 'workplace' or c.get('legacy') or c.get('supply_skill') == 'coop_transport':
                continue                              # 시험용 · 범퍼는 운영 명령 쪽
            chk = QtWidgets.QCheckBox(c.get('name', item))
            rob = QtWidgets.QComboBox()
            rob.addItems(['자동 배정'] + robots_for(c, self.robot_cfg))   # 품목 requires 에 맞는 로봇만
            chk.setMinimumHeight(px(33))          # 옆 선택 칸과 높이 맞춤
            chk.stateChanged.connect(self._on_item_selection_changed)
            f.addRow(chk, rob)
            self.item_rows.append((item, chk, rob))
        self.item_gate_hint = QtWidgets.QLabel(
            '공구상자 A·B는 동시 선택 가능 · 진열물품/재고박스는 1회 1개 단건 요청 (연속 요청 시 다중 로봇 병렬 주행)'
        )
        self.item_gate_hint.setObjectName('sub')
        self.item_gate_hint.setWordWrap(True)
        f.addRow(self.item_gate_hint)
        b = _btn('작업 요청', self.on_request, 'primary')
        b.setMinimumHeight(px(48))
        f.addRow(b)
        tabs.addTab(self._scroll(w), '작업 요청')

        # 운영 명령
        w = QtWidgets.QWidget()
        gl = QtWidgets.QGridLayout(w)
        gl.setSpacing(8)
        gl.addWidget(QtWidgets.QLabel('작업 요청 탭의 정비구역 기준'), 0, 0, 1, 2)
        self.ops_btns = []
        for i, (label, cmd, items, need) in enumerate(ops_view.OPS_BUTTONS):
            b = _btn(label, lambda _, c=cmd, it=items: self.on_ops(c, list(it)))
            b.setMinimumHeight(px(48))
            gl.addWidget(b, 1 + i // 2, i % 2)
            self.ops_btns.append((b, need, label))
        r = 1 + (len(ops_view.OPS_BUTTONS) + 1) // 2
        b = _btn('정비 완료 (세션)', lambda: self.node.call('done', self._done_req(self.workplace.currentText())),
                 'primary')
        b.setMinimumHeight(px(48))
        gl.addWidget(b, r, 0, 1, 2)
        self.ops_hint = QtWidgets.QLabel('')
        self.ops_hint.setObjectName('sub')
        self.ops_hint.setWordWrap(True)
        gl.addWidget(self.ops_hint, r + 1, 0, 1, 2)
        gl.setRowStretch(r + 2, 1)
        tabs.addTab(w, '운영 명령')

        # 소환
        w = QtWidgets.QWidget()
        f = QtWidgets.QFormLayout(w)
        self.summon_robot = QtWidgets.QComboBox()
        self.summon_robot.addItems(self.robot_ids)
        self.summon_loc = QtWidgets.QComboBox()
        self.summon_loc.addItems(list(self.locs['locations']))
        self.summon_loc.setEditable(True)                # 장소가 많아서 입력으로 찾기
        self.summon_loc.setInsertPolicy(QtWidgets.QComboBox.NoInsert)
        f.addRow('로봇', self.summon_robot)
        f.addRow('장소', self.summon_loc)
        b = _btn('소환', self.on_summon, 'primary')
        b.setMinimumHeight(px(48))
        f.addRow(b)
        b = _btn('격리 해제 (작업자가 보닛 닫힘 · 흡착 해제 확인)', self.on_release, 'danger')
        b.setToolTip('보닛 유지 중 실패 등으로 격리된 로봇은 소환이 막힌다 · 실행부 안전을 눈으로 확인한 뒤 누른다')
        f.addRow(b)
        tabs.addTab(w, '소환')

        # 장비
        w = QtWidgets.QWidget()
        f = QtWidgets.QVBoxLayout(w)
        for eid, c in self.eq_cfg.items():
            g = QtWidgets.QGroupBox(c.get('label', eid))
            row = QtWidgets.QGridLayout(g)
            ops = c.get('ops') or {}
            col = 0
            for op in ops:                               # 명령마다 equipment.yaml 의 ops[명령] 만 선택지로
                cb = None
                if ops[op]:
                    cb = QtWidgets.QComboBox()
                    cb.addItems(ops[op])
                    row.addWidget(cb, 0, col)
                b = _btn(OP_LABEL.get(op, op), lambda _, e=eid, o=op, cb=cb, need=bool(ops[op]):
                         self.on_equipment(e, o, cb.currentText() if (cb and need) else ''))
                row.addWidget(b, 1 if cb else 0, col)
                col += 1
            row.addWidget(_btn('정지', lambda _, e=eid: self.on_equipment(e, 'stop', ''), 'danger'), 0, col)
            f.addWidget(g)
        f.addStretch()
        tabs.addTab(self._scroll(w), '장비')
        self.control_tabs = tabs
        return tabs

    def show_page(self, i):
        self.pages.setCurrentIndex(i)
        for k, b in enumerate(self.page_btns):
            b.setChecked(k == i)
        if i == 1:
            self.db_page.reload()

    @staticmethod
    def _scroll(w):
        s = QtWidgets.QScrollArea()
        s.setWidgetResizable(True)
        s.setFrameShape(QtWidgets.QFrame.NoFrame)
        w.setObjectName('pane')
        w.setStyleSheet(f'QWidget#pane{{background:{C_CARD};}}')
        s.setWidget(w)
        return s

    def _on_workplace_changed(self, *_):
        if self.node.status is not None:
            self._refresh_ops(self.node.status)

    def _on_item_selection_changed(self, *_):
        caps = ops_view.caps_map(self.node.status.capabilities) if self.node.status is not None else {}
        self._apply_item_gates(caps)

    def _apply_item_gates(self, caps: dict):
        cap_states = {}
        for item, chk, _ in self.item_rows:
            sk = self.locs['items'][item].get('supply_skill')
            need = 'feature.cooperative_transport' if sk == 'coop_transport' else f'skill.{sk}' if sk else ''
            item_need = f'supply.{item}'
            ok, why = ops_view.button_state(item_need if item_need in caps else need, caps)
            cap_states[item] = (ok, why)
            if not ok and chk.isChecked():
                chk.blockSignals(True)
                chk.setChecked(False)
                chk.blockSignals(False)
        checked = [item for item, chk, _ in self.item_rows if chk.isChecked()]
        for item, chk, rob in self.item_rows:
            cap_ok, cap_why = cap_states[item]
            if not cap_ok:
                chk.setEnabled(False)
                rob.setEnabled(False)
                chk.setToolTip(cap_why)
                continue
            sel_ok, sel_why = ops_view.item_selection_gate(item, checked)
            chk.setEnabled(sel_ok)
            rob.setEnabled(sel_ok)
            chk.setToolTip(sel_why or cap_why)

    # ── 요청
    def on_request(self):
        req = WorkRequest.Request()
        req.workplace = self.workplace.currentText()
        for item, chk, rob in self.item_rows:
            if chk.isEnabled() and chk.isChecked():
                req.items.append(ItemRequest(item=item, count=1))
                req.robot_ids.append('' if rob.currentIndex() == 0 else rob.currentText())
        if not req.items:
            self.statusBar().showMessage('품목을 선택하세요')
            return
        self.node.call('work', req)
        for _, chk, _ in self.item_rows:
            if chk.isChecked():
                chk.blockSignals(True)
                chk.setChecked(False)
                chk.blockSignals(False)
        self._on_item_selection_changed()

    def _selected_task(self):
        row = self.task_table.currentRow()
        if row < 0:
            self.statusBar().showMessage('작업을 선택하세요')
            return None
        return self.task_table.item(row, 0).text()

    def on_done(self):
        tid = self._selected_task()
        if tid:
            self.node.call('done', WorkDone.Request(task_id=tid))

    def on_cancel(self):
        tid = self._selected_task()
        if tid and QtWidgets.QMessageBox.question(self, '작업 취소', f'{tid} 를 취소할까요?') == QtWidgets.QMessageBox.Yes:
            self.node.call('cancel', TaskCancel.Request(task_id=tid))

    def on_summon(self):
        loc = self.summon_loc.currentText()
        if loc not in self.locs['locations']:
            self.statusBar().showMessage(f'없는 장소: {loc}')
            return
        self.node.call('summon', Summon.Request(robot_id=self.summon_robot.currentText(), location=loc))

    def on_release(self):
        rid = self.summon_robot.currentText()
        if QtWidgets.QMessageBox.question(self, '격리 해제', f'{rid}: 실행부 안전(보닛 닫힘 · 흡착 해제)을 확인했나요?') \
                == QtWidgets.QMessageBox.Yes:
            req = OpsCommand.Request()
            req.command, req.workplace, req.items, req.robot_ids = 'RELEASE', self.workplace.currentText(), [], [rid]
            self.node.call('ops', req)

    def on_recovery(self, action):
        row = self.recovery_table.currentRow()
        if not 0 <= row < len(self.shown_recoveries):
            self.statusBar().showMessage('복구할 실패 단계를 선택하세요', 5000)
            return
        entry = self.shown_recoveries[row]
        if ((action == 'complete' and not entry.manual_allowed)
                or (action == 'retry' and not entry.retry_allowed)):
            self.statusBar().showMessage('이 단계에서는 선택한 조치를 사용할 수 없습니다', 5000)
            return
        if action == 'cancel':
            prompt = '작업을 취소하고 로봇과 예약을 현 위치에 유지할까요?'
        elif action == 'retry':
            prompt = '재시도 전 물체가 원래 위치에 있고, 팔이 수납돼 있으며, 주변이 안전한가요?'
        else:
            prompt = (entry.instruction + '\n\n'
                      + '로봇팔이 수납됐고 주변에 사람·장애물이 없음을 확인했나요?')
        if QtWidgets.QMessageBox.question(self, '작업자 확인', prompt) != QtWidgets.QMessageBox.Yes:
            return
        req = OpsCommand.Request(command=action, robot_ids=[entry.robot_id], items=[entry.token], params='confirmed')
        self.node.call('recovery', req)

    def on_inventory(self, delta):
        row = self.inv_table.currentRow()
        if row < 0:
            self.statusBar().showMessage('품목을 선택하세요')
            return
        self.node.call('inv', InventoryAdjust.Request(item=self.inv_table.item(row, 0).text(), delta=delta))

    def on_equipment(self, eid, op, target):
        self.node.call('equip', EquipmentCommand.Request(equipment_id=eid, operation=op, target=target))

    def _done_req(self, workplace):
        req = WorkDone.Request()
        req.task_id = workplace                      # 작업장 ID → 세션 정비 완료
        return req

    def on_ops(self, command, items):
        req = OpsCommand.Request()
        req.command, req.workplace, req.items = command, self.workplace.currentText(), items
        self.node.call('ops', req)

    def on_estop(self, on):
        self.node.call('estop', SetBool.Request(data=on))

    def on_clear_log(self):
        self.log = ops_view.EventLog()
        self.alerts.clear()
        self._alert_key = None

    # ── 화면 갱신
    def refresh(self):
        while self.node.messages:
            self.statusBar().showMessage(self.node.messages.popleft(), 6000)
        while self.node.popups:                  # 모달 대신 show() → 화면 갱신 타이머가 멈추지 않게
            box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Warning, '명령 거절',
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
        self.conn.setStyleSheet(f'color:{C_OK};font-weight:700')

        self._refresh_summary(s)
        self.shop_map.update_status(s)
        self._refresh_robots(s)
        self._refresh_tables(s)
        self._refresh_ops(s)
        self._refresh_log(s)

        if self.estop_btn.isChecked() != s.estop:
            self.estop_btn.blockSignals(True)
            self.estop_btn.setChecked(s.estop)
            self.estop_btn.blockSignals(False)

    def _refresh_summary(self, s):
        alive = sum(r.state not in (RobotState.FAILED, RobotState.ESTOP, RobotState.OFFLINE) for r in s.robots)
        running = sum(t.state in (TaskState.PREPARING, TaskState.ALLOCATING, TaskState.WORKING, TaskState.ASSISTING)
                      for t in s.tasks)
        self.chips['robots'].setText(f'가동 로봇 {alive}/{len(s.robots)}')
        self.chips['tasks'].setText(f'진행 작업 {running} · 대기열 {len(getattr(s, "queue", []))}')
        self.chips['rate'].setText(f'성공 {s.tasks_success}/{s.tasks_done} · {s.success_rate * 100:.0f}%')
        self.chips['avg'].setText(f'평균 {s.avg_task_sec:.0f}s')
        locks = list(getattr(s, 'zone_locks', []))
        self.chips['mode'].setText(f'구역 잠금 {len(locks)} · 대피 {len(getattr(s, "evacuations", []))}')

    def _refresh_robots(self, s):
        by_id = {r.robot_id: r for r in s.robots}
        plan = ops_view.camera_plan(s.robots)
        self.node.watch_cameras(plan)
        for rid, card in self.cards.items():
            r = by_id.get(rid)
            card.setVisible(r is not None or rid in ops_view.CAMERA_ROBOTS)   # 안 띄운 robot4 등은 숨김
            card.update_robot(r)
            topic = plan.get(rid, '')
            state_text = ROBOT_STATE.get(r.state, ('-',))[0] if r else '상태 없음'
            card.show_frame(topic, getattr(r, 'camera', '') if r else '', self.node.cam_frames.get(topic), state_text)

    def _refresh_tables(self, s):
        entries = list(getattr(s, 'operator_recoveries', []))
        tokens = {entry.token for entry in entries}
        if tokens - self.recovery_tokens:
            self.status_tabs.setCurrentIndex(self.recovery_tab)
        self.recovery_tokens = tokens
        selected = self.recovery_table.currentRow()
        selected_token = self.shown_recoveries[selected].token if 0 <= selected < len(self.shown_recoveries) else ''
        self.shown_recoveries = entries
        self.recovery_label.setText('작업자 확인이 필요합니다' if entries else '대기 중인 복구 요청 없음')
        _fill(self.recovery_table, [
            [_cell(value) for value in (e.robot_id, e.task_id, e.item, e.location, e.stage, e.reason, e.instruction)]
            for e in entries])
        self.recovery_table.clearSelection()
        self.recovery_table.setCurrentItem(None)
        for index, entry in enumerate(entries):
            if entry.token == selected_token:
                self.recovery_table.selectRow(index)
                break
        _fill(self.task_table, [
            [_cell(t.task_id, bold=True), _cell(t.workplace), _cell(', '.join(x.item for x in t.items)),
             _cell(', '.join(t.robots) or '-'), _cell(*TASK_STATE.get(t.state, (str(t.state), None)), True),
             _cell(t.step)] for t in reversed(s.tasks)])
        _fill(self.bay_table, [
            [_cell(b.workplace, bold=True), _cell(*BAY_STATE.get(b.state, (str(b.state), None)), True),
             _cell(b.vehicle_id or '-'), _cell(POS_LABEL.get(b.lift_position, b.lift_position or '-')),
             _cell(b.task_id or '-')] for b in getattr(s, 'bays', [])])
        rows = []
        for e in getattr(s, 'equipment', []):
            detail = ' · '.join(x for x in (e.command, e.phase if e.state == EquipmentState.BUSY else e.message) if x)
            rows.append([_cell(e.label or e.equipment_id, bold=True),
                         _cell(*EQUIP_STATE.get(e.state, (str(e.state), None)), True),
                         _cell(e.position or '-'), _cell(detail or '-')])
        _fill(self.equip_table, rows)
        low = 0
        rows = []
        for it in s.inventory:
            short = it.count <= it.min_count
            low += short
            name = (self.locs['items'].get(it.item) or {}).get('name', it.item)
            rows.append([_cell(it.item, bold=True), _cell(it.location),
                         _cell(f'{it.count}  ({name})', C_BAD if short else None, True), _cell(it.min_count)])
        _fill(self.inv_table, rows)
        self.status_tabs.setTabText(self.inv_tab_index, f'재고 ⚠ {low}' if low else '재고')

    def _refresh_ops(self, s):
        caps = ops_view.caps_map(s.capabilities)
        off = []
        wp = self.workplace.currentText()
        for b, need, label in self.ops_btns:
            if need == 'feature.cleanup':
                ok, why = ops_view.cleanup_button_state(caps, getattr(s, 'sessions', ()), wp)
            else:
                ok, why = ops_view.button_state(need, caps)
            b.setEnabled(ok)
            b.setToolTip(why)
            if not ok:
                off.append(label)
        self.ops_hint.setText(f'비활성 명령: {", ".join(off)}' if off else '모든 기능 사용 가능')
        self._apply_item_gates(caps)
        _fill(self.session_table, [
            [_cell(x.workplace, bold=True), _cell(x.state), _cell('예' if x.maintenance_done else '-'),
             _cell(', '.join(x.robots) or '-'), _cell(', '.join(x.handoffs) or '-')] for x in s.sessions])
        _fill(self.queue_table, [[_cell(q.task_id, bold=True), _cell(q.command), _cell(q.workplace),
                                  _cell(q.reason, C_WARN)] for q in s.queue])

        def block(title, items, color=C_TEXT):
            body = '<br>'.join(f'· {x}' for x in items) if items else f'<span style="color:{C_MUTED}">없음</span>'
            return f'<p style="margin:4px 0"><b style="color:{color}">{title}</b><br>{body}</p>'
        prov = [loc.name for loc in s.locations if getattr(loc, 'provisional', False)]
        html = (block('협동 페어', list(s.coop_pairs)) + block('대피 중', list(s.evacuations), C_WARN)
                + block('구역 잠금', list(s.zone_locks), C_BLUE)
                + block('미준비 기능', [c.name for c in s.capabilities if not c.enabled], C_MUTED)
                + block('임시(provisional) 좌표', [', '.join(prov)] if prov else [], C_MUTED))
        if html != self.ops_state.text():
            self.ops_state.setText(html)
        busy = len(s.queue) + len(s.evacuations) + len(s.zone_locks)
        self.status_tabs.setTabText(self.ops_tab_index, f'운영 상태 ● {busy}' if busy else '운영 상태')

    def _refresh_log(self, s):
        """status.events 를 누적 · 수준/로봇/구분/검색 필터 · 일시정지(목록과 스크롤 유지)."""
        self.log.add(list(s.events))
        if self.f_pause.isChecked():
            return
        events = self.log.rows
        _combo_fill(self.f_robot, {e.robot_id for e in events})
        _combo_fill(self.f_cat, {e.category for e in events})
        lv = '' if self.f_level.currentIndex() == 0 else self.f_level.currentText()
        rb = '' if self.f_robot.currentIndex() == 0 else self.f_robot.currentText()
        ct = '' if self.f_cat.currentIndex() == 0 else self.f_cat.currentText()
        tx = self.f_text.text()
        key = (len(events), events[-1].stamp if events else 0, lv, rb, ct, tx)
        if key == getattr(self, '_alert_key', None):
            return
        self._alert_key = key
        rows = ops_view.filter_events(events, lv, rb, ct, tx)
        self.log_count.setText(f'{len(rows)} / {len(events)}건')
        bar = self.alerts.verticalScrollBar()
        pos = bar.value()
        self.alerts.clear()
        for e in rows:
            tag = ' '.join(x for x in (e.robot_id, e.task_id) if x)
            cat = f'[{e.category}]' if e.category else ''
            lvl = {'warn': '⚠', 'error': '✖'}.get(e.level, '·')
            it = QtWidgets.QListWidgetItem(
                f'{time.strftime("%H:%M:%S", time.localtime(e.stamp))} {lvl} {cat:<12} {tag:<14} {e.message}')
            it.setToolTip(e.message)              # 칸이 좁아 잘리면 마우스를 올려 전체를 본다
            if e.level in LEVEL_COLOR:
                it.setForeground(QtGui.QColor(LEVEL_COLOR[e.level]))
            self.alerts.addItem(it)
        bar.setValue(pos)


def _combo_fill(box, values):
    have = {box.itemText(i) for i in range(box.count())}
    for v in sorted(x for x in values if x and x not in have):
        box.addItem(v)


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
    app.setFont(QtGui.QFont('Noto Sans CJK KR', 10))
    # Ctrl+C · launch 종료(SIGINT/SIGTERM) 를 Qt 가 삼키지 않게 → 창 닫기
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    watchdog = QtCore.QTimer()                  # 파이썬이 신호를 처리할 틈 + ROS 가 먼저 꺼진 경우 감지
    watchdog.timeout.connect(lambda: None if rclpy.ok() else app.quit())
    watchdog.start(200)

    win = MainWindow(node)
    win.showMaximized()
    code = app.exec_()
    ex.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
