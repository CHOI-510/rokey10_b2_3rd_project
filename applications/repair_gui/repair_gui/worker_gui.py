"""관리자 통합 관제 HMI (PC B) — 스마트 정비소 디지털 트윈 상황판 · 통합 조작 콘솔.

보는 것: /control/status (로봇 · 카메라 · 디지털 트윈 지도 · 작업 · 정비구역 · 장비 · 재고 · 세션 · 대기열 · 협동 · 구역 잠금 · 로그)
하는 것: 차량 입출고/리프트 조작 · 부품 공급 요청(공구상자 / 진열 1회 1개 / 흡착 L·S 다중 조합) ·
        2대 협동 앞 범퍼 공급 · 작업장 정리(소모품 폐기 + 공구상자 회수) · 작업 취소 · 로봇 소환 · 재고 조정 · 비상정지
모든 요청은 관제 서비스로만 보낸다. 로봇 노드를 직접 부르지 않는다.
--hmi-recorder 옵션 활성화 시 /clock(sim_time) 1.0x 동기화 녹화 및 /hmi/record_cmd 조작 드라이버가 동작한다.
"""
import argparse
from collections import deque
import json
import math
import os
import signal
import sys
import threading
import time

import rclpy
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from repair_interfaces.msg import BayState, EquipmentState, ItemRequest, RobotState, SystemStatus, TaskState
from repair_interfaces.srv import (EquipmentCommand, InventoryAdjust, OpsCommand, Summon, TaskCancel, WorkDone,
                                   WorkRequest)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool

from repair_common import names
from repair_common.config_loader import ConfigLoader, load_cctv, load_equipment, load_locations, load_robots
from repair_common.stock_approach import suction_fits_trip

from . import ops_view, ui_scale
from .db_view import DbDashboard
from .map_widget import ShopMap
from .ui_scale import css, px

# ── 색상 팔레트 (인더스트리얼 슬레이트 · 고대비 상태색)
C_OK, C_BLUE, C_PURPLE, C_WARN, C_BAD, C_MUTED = '#16a34a', '#2563eb', '#7c3aed', '#d97706', '#dc2626', '#64748b'
C_BG, C_CARD, C_LINE, C_TEXT, C_SUB = '#eef2f6', '#ffffff', '#d5dde7', '#0f172a', '#475569'
C_NAVY = '#0f172a'

ROBOT_TITLE = {
    'robot1': ('투핑거 1', '2-Finger Gripper'),
    'robot2': ('투핑거 2', '2-Finger Gripper'),
    'robot3': ('흡착 로봇', 'Vacuum Suction'),
}
BAY_TITLE = {
    'lift_1': '리프트 1 · 왼쪽',
    'lift_2': '리프트 2 · 오른쪽',
}
LOC_TITLE = {
    'charge_A': '충전소 A', 'charge_B': '충전소 B', 'charge_C': '충전소 C', 'charge_D': '충전소 D',
    'charge_A_wait': '충전소 A 진입로', 'charge_B_wait': '충전소 B 진입로', 'charge_C_wait': '충전소 C 진입로',
    'lift_1_tray': '리프트 1 작업대', 'lift_1_wait': '리프트 1 대기점',
    'lift_2_tray': '리프트 2 작업대', 'lift_2_wait': '리프트 2 대기점',
    'tool_rack': '공구 보관대 1', 'tool_rack_2': '공구 보관대 2', 'toolbox_scan': '공구 보관대',
    'retail_shelf': '소모품 진열대', 'retail_shelf_scan': '소모품 진열대',
    'retail_shelf_wait': '진열대 대기점', 'retail_shelf_search_start': '소모품 진열대',
    'stock': '재고 창고 (L·S)', 'stock2': '재고 창고 북측', 'stock_wait': '재고 창고 대기점',
    'coop_stage_leader': '범퍼 보관대', 'coop_stage_follower': '범퍼 보관대',
    'bumper_rack_park_1': '범퍼 수령대', 'bumper_rack_park_2': '범퍼 수령대',
    'refuge_west': '서측 안전 대피소', 'refuge_east': '동측 안전 대피소',
}
CTRL_TITLE = {
    'nav2': '자율주행', 'NAVIGATION': '자율주행',
    'isaac_arm': '매니퓰레이터 제어', 'MANIPULATION': '매니퓰레이터 제어',
    'coop': '2대 협동 제어', 'COOPERATIVE': '2대 협동 제어',
    'QUARANTINED': '안전 격리', 'idle': '대기', '': '대기',
}
CAT_TITLE = {
    'task': ('작업', '#2563eb'),
    'equip': ('설비', '#0d9488'),
    'nav': ('주행', '#7c3aed'),
    'zone': ('동선', '#d97706'),
    'control': ('제어', '#475569'),
    'rmf': ('교통', '#0284c7'),
}
ROLE_TITLE = {'leader': '리더', 'follower': '팔로워'}


def _humanize_log_text(msg: str) -> str:
    """관제 내부 식별자·영문 토큰을 깔끔한 한글 관제 용어로 정돈."""
    out = str(msg or '').strip()
    replacements = (
        ('EncounterCoordinator:', '교행 회피 제어 ·'),
        ('(FollowPathLateral)', '(측방 회피 주행)'),
        ('FollowPathLateral', '측방 회피 주행'),
        ('MANIPULATION', '매니퓰레이터 제어'),
        ('NAVIGATION', '자율주행 제어'),
        ('BUMPER_SUPPLY', '협동 범퍼 공급'),
        ('CLEANUP', '정비구역 정리'),
        ('lift_1_tray', '리프트 1 작업대'),
        ('lift_2_tray', '리프트 2 작업대'),
        ('lift_1', '리프트 1'),
        ('lift_2', '리프트 2'),
        ('parking_1', '외부 대기장 1'),
        ('parking_2', '외부 대기장 2'),
        ('car_1', '차량 1'),
        ('car_2', '차량 2'),
        ('robot1', '투핑거 1'),
        ('robot2', '투핑거 2'),
        ('robot3', '흡착 로봇'),
        ('toolbox_A', '공구상자 A'),
        ('toolbox_B', '공구상자 B'),
        ('bulb_box', '전구박스'),
        ('engine_oil', '엔진오일통'),
        ('washer_fluid', '워셔액통'),
        ('stock_box_l', '재고박스 대(L)'),
        ('stock_box_s', '재고박스 소(S)'),
        ('front_bumper', '앞 범퍼'),
    )
    for src, dst in replacements:
        out = out.replace(src, dst)
    return out
ROBOT_STATE = {
    RobotState.CHARGING: ('충전 대기', C_OK),
    RobotState.MOVING: ('주행 이동', C_BLUE),
    RobotState.DETECTING: ('비전 인식', C_PURPLE),
    RobotState.PICKING: ('파지 · 적재', C_BLUE),
    RobotState.PLACING: ('하역 · 배치', C_BLUE),
    RobotState.WAITING: ('대기 중', C_WARN),
    RobotState.BLOCKED: ('경로 대기', C_WARN),
    RobotState.FAILED: ('오류 정지', C_BAD),
    RobotState.ESTOP: ('비상정지', C_BAD),
    RobotState.WAIT_OPERATOR: ('작업자 확인', C_WARN),
    RobotState.YIELDING: ('교행 양보', C_WARN),
    RobotState.OFFLINE: ('연결 없음', C_MUTED),
}
EQUIP_STATE = {
    EquipmentState.IDLE: ('대기', C_OK),
    EquipmentState.BUSY: ('동작 중', C_BLUE),
    EquipmentState.FAILED: ('실패', C_BAD),
    EquipmentState.OFFLINE: ('연결 없음', C_MUTED),
}
BAY_STATE = {
    BayState.EMPTY: ('공실', C_MUTED),
    BayState.PARKED: ('차량 정차', C_OK),
    BayState.IN_SERVICE: ('정비 진행 중', C_WARN),
    BayState.MOVING: ('차량 입출고 중', C_BLUE),
}
POS_LABEL = {'lowered': '하강(기본)', 'raised': '상승', 'moving': '동작 중', 'unknown': '확인 필요'}
OP_LABEL = {'raise': '올리기', 'lower': '내리기', 'enter': '입고', 'exit': '출고', 'confirm': '위치 확인'}
TASK_STATE = {
    TaskState.PREPARING: ('접수', C_MUTED),
    TaskState.WORKING: ('진행 중', C_BLUE),
    TaskState.ASSISTING: ('정비 지원', C_WARN),
    TaskState.SUCCESS: ('완료', C_OK),
    TaskState.FAILED: ('실패', C_BAD),
    TaskState.ALLOCATING: ('배정 대기', C_WARN),
    TaskState.CANCELED: ('취소', C_MUTED),
}
LEVEL_COLOR = {'warn': C_WARN, 'error': C_BAD}
CAM_W, CAM_H = 640, 380
CAM_CROP = 0.16
CAM_LABEL = {'nav_cam': '주행 카메라', 'wrist_cam': '손목 카메라'}

STYLE = f"""
QMainWindow, QWidget#root {{ background:{C_BG}; }}
QWidget {{ color:{C_TEXT}; font-size:12px; }}
QFrame#topbar {{ background:{C_NAVY}; border-radius:10px; }}
QLabel#brand {{ color:#ffffff; font-size:16px; font-weight:800; }}
QLabel#topchip {{ background:#1e293b; border:1px solid #334155; border-radius:8px;
                  padding:4px 9px; color:#e2e8f0; font-weight:700; font-size:11px; }}
QFrame#card {{ background:{C_CARD}; border:1px solid {C_LINE}; border-radius:10px; }}
QFrame#subbox {{ background:#f8fafc; border:1px solid #e2e8f0; border-radius:8px; }}
QLabel#sec_title {{ font-size:13px; font-weight:800; color:{C_TEXT}; }}
QLabel#sub {{ color:{C_SUB}; font-size:11px; }}
QLabel#cam {{ background:#0b1120; color:#94a3b8; border-radius:7px; border:1px solid #1e293b; }}
QTabWidget::pane {{ border:1px solid {C_LINE}; border-radius:9px; background:{C_CARD}; top:-1px; }}
QTabBar::tab {{ background:transparent; padding:7px 11px; color:{C_SUB}; font-weight:700; border:none; }}
QTabBar::tab:selected {{ color:{C_BLUE}; border-bottom:2px solid {C_BLUE}; }}
QGroupBox {{ border:1px solid {C_LINE}; border-radius:8px; margin-top:11px; padding:8px 8px 7px 8px;
             background:{C_CARD}; font-weight:700; }}
QGroupBox::title {{ subcontrol-origin:margin; left:9px; padding:0 4px; color:{C_SUB}; }}
QPushButton {{ background:#ffffff; border:1px solid #cbd5e1; border-radius:6px; padding:5px 9px; font-weight:700; }}
QPushButton:hover {{ background:#eff6ff; border-color:{C_BLUE}; }}
QPushButton:pressed {{ background:#dbeafe; }}
QPushButton:disabled {{ color:#94a3b8; background:#f1f5f9; border-color:#e2e8f0; }}
QPushButton#primary {{ background:{C_BLUE}; color:white; border:none; font-weight:800; }}
QPushButton#primary:hover {{ background:#1d4ed8; }}
QPushButton#primary:disabled {{ background:#93c5fd; color:#f8fafc; }}
QPushButton#coop {{ background:{C_PURPLE}; color:white; border:none; font-weight:800; }}
QPushButton#coop:hover {{ background:#6d28d9; }}
QPushButton#coop:disabled {{ background:#c4b5fd; color:#f8fafc; }}
QPushButton#cleanup {{ background:#0d9488; color:white; border:none; font-weight:800; }}
QPushButton#cleanup:hover {{ background:#0f766e; }}
QPushButton#cleanup:disabled {{ background:#cbd5e1; color:#64748b; }}
QPushButton#baybtn {{ background:#f8fafc; border:2px solid #cbd5e1; border-radius:8px;
                      padding:6px 8px; text-align:left; font-weight:800; color:{C_TEXT}; }}
QPushButton#baybtn:checked {{ background:#eff6ff; border:2px solid {C_BLUE}; color:#1e40af; }}
QPushButton#vehbtn {{ background:#ffffff; border:1px solid #93c5fd; border-radius:6px;
                      padding:4px 8px; color:#1d4ed8; font-weight:700; }}
QPushButton#vehbtn:hover {{ background:#dbeafe; }}
QPushButton#vehbtn:disabled {{ border-color:#e2e8f0; color:#94a3b8; background:#f8fafc; }}
QPushButton#stepbtn {{ background:#f1f5f9; border:1px solid #cbd5e1; border-radius:5px;
                       padding:2px 6px; font-weight:800; min-width:22px; }}
QPushButton#danger {{ color:{C_BAD}; border-color:#fca5a5; }}
QPushButton#topbtn {{ background:#1e293b; color:#cbd5e1; border:1px solid #334155;
                      border-radius:7px; padding:5px 12px; font-weight:700; }}
QPushButton#topbtn:checked {{ background:{C_BLUE}; color:#ffffff; border-color:#60a5fa; }}
QPushButton#estop {{ background:{C_BAD}; color:white; border:none; font-weight:800; font-size:13px;
                     padding:6px 18px; border-radius:7px; }}
QPushButton#estop:checked {{ background:#7f1d1d; }}
QComboBox, QLineEdit, QSpinBox {{ background:white; border:1px solid #cbd5e1; border-radius:5px; padding:3px 6px; }}
QComboBox::drop-down {{ border:none; width:18px; }}
QCheckBox {{ spacing:6px; font-weight:600; }}
QCheckBox::indicator {{ width:15px; height:15px; border:2px solid #94a3b8; border-radius:4px; background:white; }}
QCheckBox::indicator:checked {{ background:{C_BLUE}; border-color:{C_BLUE}; }}
QCheckBox::indicator:disabled {{ border-color:#cbd5e1; background:#f1f5f9; }}
QTableWidget {{ background:white; border:1px solid #e2e8f0; border-radius:6px; gridline-color:#f1f5f9;
                selection-background-color:#dbeafe; selection-color:{C_TEXT}; font-size:11px; }}
QHeaderView::section {{ background:#f8fafc; border:none; border-bottom:1px solid {C_LINE}; padding:4px 5px;
                        color:{C_SUB}; font-weight:700; font-size:11px; }}
QListWidget {{ background:#0f172a; color:#e2e8f0; border:1px solid #1e293b; border-radius:7px;
               font-family:'Noto Sans Mono CJK KR', 'DejaVu Sans Mono', monospace; font-size:11px; padding:3px; }}
QProgressBar {{ border:none; background:#e2e8f0; border-radius:4px; height:7px; text-align:center; }}
QStatusBar {{ color:{C_SUB}; font-weight:600; }}
"""


def robots_for(item_cfg, robot_cfg):
    """그 품목을 지정 배정할 수 있는 로봇 ID."""
    need = item_cfg.get('requires')
    return [rid for rid, rc in robot_cfg.items() if not need or rc.get('hardware') == need]


def move_banner(equipment, eq_cfg, routes, zones):
    """움직이는 차량 → 경고 문구 목록."""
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
            where = BAY_TITLE.get(lift, (eq_cfg.get(lift) or {}).get('label', lift))
            area = zl((routes.get('vehicle') or {}).get(lift))
            out.append(f'차량 안전 인터록 작동 중: {name} → {where} {"입고" if op == "enter" else "출고"} 주행 중 '
                       f'({area or "차량 동선"} 구역 잠금)')
    return out


class GuiNode(Node):
    def __init__(self):
        super().__init__('worker_gui')
        self.status = None
        self.sim_time: float | None = None
        self.messages = deque(maxlen=50)
        self.popups = deque(maxlen=10)
        self.create_subscription(SystemStatus, names.SYSTEM_STATUS, self._on_status, 10)
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.db_path = str(self.declare_parameter('db_path', '').value or '') if hasattr(self, 'declare_parameter') else ''
        self.cam_subs = {}
        self.cam_frames = {}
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

    def _on_clock(self, msg: Clock):
        self.sim_time = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def call(self, key, req):
        cli = self.cli[key]
        if not cli.service_is_ready():
            self.messages.append('관제 서비스 연결 대기 중')
            return
        fut = cli.call_async(req)
        fut.add_done_callback(lambda f: self._on_reply(key, f.result()))

    def watch_cameras(self, plan: dict):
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
    t.verticalHeader().setDefaultSectionSize(px(25))
    t.setShowGrid(False)
    t.setAlternatingRowColors(True)
    t.setStyleSheet('alternate-background-color:#f8fafc;')
    t.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
    t.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
    return t


def _fill(table, rows):
    sel = table.currentRow()
    table.setRowCount(len(rows))
    for i, row in enumerate(rows):
        for j, c in enumerate(row):
            table.setItem(i, j, c)
    if 0 <= sel < len(rows):
        table.selectRow(sel)


def _card(layout_cls=QtWidgets.QVBoxLayout, margins=(10, 8, 10, 10)):
    f = QtWidgets.QFrame()
    f.setObjectName('card')
    lay = layout_cls(f)
    lay.setContentsMargins(*margins)
    return f, lay


def _badge(label: QtWidgets.QLabel, text, color):
    label.setText(text)
    label.setStyleSheet(css(f'background:{color};color:white;border-radius:9px;padding:2px 9px;font-weight:800;font-size:11px;'))


def _btn(text, slot, kind=''):
    b = QtWidgets.QPushButton(text)
    if kind:
        b.setObjectName(kind)
    b.clicked.connect(slot)
    return b


def fit_frame(pix, size):
    if pix.isNull() or size.isEmpty():
        return pix
    a, b = pix.width() / pix.height(), size.width() / size.height()
    if 1 - min(a, b) / max(a, b) > CAM_CROP:
        return pix.scaled(size, QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation)
    big = pix.scaled(size, QtCore.Qt.KeepAspectRatioByExpanding, QtCore.Qt.SmoothTransformation)
    return big.copy((big.width() - size.width()) // 2, (big.height() - size.height()) // 2,
                    size.width(), size.height())


class RobotCard(QtWidgets.QFrame):
    """로봇 1대 실시간 상태 · 텔레메트리 · 온보드 카메라 HUD."""

    def __init__(self, rid, hardware, with_camera):
        super().__init__()
        self.setObjectName('card')
        self.rid = rid
        self._last_robot = None
        kor_name, hw_label = ROBOT_TITLE.get(rid, (rid, hardware or ''))
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(10, 8, 10, 9)
        lay.setSpacing(5)

        top = QtWidgets.QHBoxLayout()
        title_html = (f'<b style="font-size:{px(14)}px">{kor_name}</b> '
                      f'<span style="color:{C_SUB};font-size:{px(11)}px">({rid} · {hw_label})</span>')
        name = QtWidgets.QLabel(title_html)
        self.state = QtWidgets.QLabel()
        top.addWidget(name)
        top.addStretch()
        top.addWidget(self.state)
        lay.addLayout(top)

        row = QtWidgets.QHBoxLayout()
        self.bat = QtWidgets.QProgressBar()
        self.bat.setRange(0, 100)
        self.bat.setTextVisible(False)
        self.bat.setFixedHeight(px(7))
        self.bat_txt = QtWidgets.QLabel('-')
        self.bat_txt.setStyleSheet(f'color:{C_SUB};font-weight:700;font-size:{px(11)}px;')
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
            self.cam = QtWidgets.QLabel()
            self.cam.setObjectName('cam')
            self.cam.setAlignment(QtCore.Qt.AlignCenter)
            self.cam.setMinimumSize(190, 118)
            self.cam.setMaximumHeight(px(178))
            self.cam.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
            lay.addWidget(self.cam, 1)

    def update_robot(self, r):
        self._last_robot = r
        if r is None:
            _badge(self.state, '연결 대기', C_MUTED)
            self.info.setText('관제 텔레메트리 수신 대기')
            return
        text, color = ROBOT_STATE.get(r.state, (str(r.state), C_MUTED))
        _badge(self.state, text, color)
        self.bat.setValue(int(r.battery))
        bc = C_BAD if r.battery < 40 else (C_WARN if r.battery < 60 else C_OK)
        self.bat.setStyleSheet(f'QProgressBar::chunk{{background:{bc};border-radius:3px;}}')
        self.bat_txt.setText(f'{r.battery:.0f}%')
        raw_ctrl = getattr(r, 'control', '') or ''
        ctrl_kor = CTRL_TITLE.get(raw_ctrl, raw_ctrl or '대기')
        raw_role = getattr(r, 'role', '') or ''
        role_kor = ROLE_TITLE.get(raw_role, raw_role)
        role_txt = f' · 역할 <b>{role_kor}</b>' if role_kor else ''
        loc_kor = LOC_TITLE.get(r.location or '', r.location or '이동 중')
        self.info.setText(
            f'위치 <b>{loc_kor}</b> · 작업 <b>{r.task_id or "대기"}</b> · 모드 <b>{ctrl_kor}</b>{role_txt}'
        )

    def _draw_standby_hud(self, status_line: str, sub_line: str, live_dot_color: str = '#22c55e'):
        if self.cam is None:
            return
        sz = self.cam.size()
        w, h = max(200, sz.width()), max(118, sz.height())
        pix = QtGui.QPixmap(w, h)
        pix.fill(QtGui.QColor('#0f172a'))
        p = QtGui.QPainter(pix)
        p.setRenderHint(QtGui.QPainter.Antialiasing)

        # 상단 상태 배지
        f_b = QtGui.QFont(self.font())
        f_b.setPixelSize(max(10, px(11)))
        f_b.setBold(True)
        p.setFont(f_b)
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QColor(30, 41, 59, 220))
        p.drawRoundedRect(10, 10, min(w - 20, px(170)), px(22), 6, 6)
        p.setPen(QtGui.QColor(live_dot_color))
        p.drawText(18, 10 + px(15), '●')
        p.setPen(QtGui.QColor('#e2e8f0'))
        p.drawText(31, 10 + px(15), status_line)

        # 중앙 깔끔한 한글 대기/주행 안내 (원시 좌표 노출 없음)
        r = self._last_robot
        loc_kor = LOC_TITLE.get(getattr(r, 'location', '') or '', '목표 지점') if r is not None else '대기 위치'
        f_m = QtGui.QFont(self.font())
        f_m.setPixelSize(max(10, px(11)))
        p.setFont(f_m)
        p.setPen(QtGui.QColor('#cbd5e1'))
        main_msg = (f'{loc_kor} 방향 자율주행 제어 중'
                    if 'AUTONOMOUS' in status_line
                    else f'{loc_kor} 정박 중 · 출동 준비 완료')
        p.drawText(QtCore.QRectF(10, h * 0.45, w - 20, px(18)), QtCore.Qt.AlignCenter, main_msg)
        f_s = QtGui.QFont(self.font())
        f_s.setPixelSize(max(9, px(10)))
        p.setFont(f_s)
        p.setPen(QtGui.QColor('#64748b'))
        p.drawText(QtCore.QRectF(10, h * 0.64, w - 20, px(18)), QtCore.Qt.AlignCenter, sub_line)
        p.end()
        self.cam.setPixmap(pix)

    def show_frame(self, topic, camera, frame, robot_state_text):
        if self.cam is None:
            return
        if not topic:
            self._draw_standby_hud(f'STANDBY · {robot_state_text}', '온보드 카메라 절전 대기 (작업 시 자동 전환)', '#22c55e')
            return
        if frame is None or frame.encoding not in ('rgb8', 'bgr8'):
            if camera == 'nav_cam':
                self._draw_standby_hud(f'AUTONOMOUS · {robot_state_text}', 'LiDAR · Nav2 자율주행 센서 가동 중', '#38bdf8')
            else:
                self._draw_standby_hud(f'{CAM_LABEL.get(camera, camera)} 전환 중', '비전 스트림 동기화 대기', '#f59e0b')
            return
        img = QtGui.QImage(bytes(frame.data), frame.width, frame.height, frame.step, QtGui.QImage.Format_RGB888)
        if frame.encoding == 'bgr8':
            img = img.rgbSwapped()
        pix = fit_frame(QtGui.QPixmap.fromImage(img), self.cam.size())
        p = QtGui.QPainter(pix)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        f = p.font()
        f.setPixelSize(max(10, px(11)))
        f.setBold(True)
        p.setFont(f)
        cam_txt = CAM_LABEL.get(camera, camera)
        label = f'● LIVE · {cam_txt}'
        fm = p.fontMetrics()
        bw = fm.horizontalAdvance(label) + 16
        bh = px(21)
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QColor(15, 23, 42, 190))
        p.drawRoundedRect(6, 6, bw, bh, 5, 5)
        base = 6 + (bh + fm.ascent() - fm.descent()) // 2
        p.setPen(QtGui.QColor('#ef4444'))
        p.drawText(12, base, '●')
        p.setPen(QtGui.QColor('#ffffff'))
        p.drawText(12 + fm.horizontalAdvance('● '), base, f'LIVE · {cam_txt}')
        p.end()
        self.cam.setPixmap(pix)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, node: GuiNode, *, fixed_hmi_size: tuple[int, int] | None = None):
        super().__init__()
        self.node = node
        self.locs = load_locations()
        self.robot_cfg = load_robots()['robots']
        self.robot_ids = list(self.robot_cfg)
        eq = load_equipment()
        self.eq_cfg, self.routes = eq.get('equipment') or {}, eq.get('routes') or {}
        self.log = ops_view.EventLog()
        self.setWindowTitle('ROKEY B2 · 스마트 정비소 통합 관제 시스템')

        if fixed_hmi_size is not None:
            os.environ['REPAIR_GUI_SCALE'] = '0.74'
            ui_scale.setup(fixed_hmi_size[0], fixed_hmi_size[1])
            self.setFixedSize(fixed_hmi_size[0], fixed_hmi_size[1])
        else:
            screen = QtWidgets.QApplication.primaryScreen().size()
            if 'REPAIR_GUI_SCALE' not in os.environ:
                os.environ['REPAIR_GUI_SCALE'] = '0.78'
            ui_scale.setup(screen.width(), screen.height())
            self.resize(min(screen.width(), 1640), min(screen.height(), 920))

        self.setStyleSheet(css(STYLE) + f'''
QComboBox::down-arrow {{ image:url({ui_scale.icon('down', C_SUB)}); width:{px(11)}px; height:{px(11)}px; }}
QCheckBox::indicator:checked {{ image:url({ui_scale.icon('check', 'white')}); }}
''')

        root = QtWidgets.QWidget()
        root.setObjectName('root')
        self.setCentralWidget(root)
        v = QtWidgets.QVBoxLayout(root)
        v.setContentsMargins(10, 8, 10, 4)
        v.setSpacing(6)
        v.addWidget(self._top_bar())

        self.move_banner = QtWidgets.QLabel()
        self.move_banner.setAlignment(QtCore.Qt.AlignCenter)
        self.move_banner.setStyleSheet(css(
            'background:qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #f59e0b,stop:1 #d97706);'
            'color:#ffffff;font-size:13px;font-weight:800;padding:5px 10px;'
            'border:1px solid #b45309;border-radius:7px;'
        ))
        self.move_banner.hide()
        v.addWidget(self.move_banner)

        self.pages = QtWidgets.QStackedWidget()
        v.addWidget(self.pages, 1)

        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        split.setChildrenCollapsible(False)
        self.pages.addWidget(split)
        self.db_page = DbDashboard(
            node.db_path or None,
            {k: c.get('name', k) for k, c in (self.locs.get('items') or {}).items()},
        )
        self.pages.addWidget(self.db_page)

        # 좌·중앙 영역: 상단 3대 로봇 카드 + 하단 (디지털 트윈 지도 | 운영 모니터 탭)
        center = QtWidgets.QWidget()
        cl = QtWidgets.QVBoxLayout(center)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.setSpacing(6)

        cards = QtWidgets.QHBoxLayout()
        cards.setSpacing(6)
        self.cards = {}
        for rid in self.robot_ids:
            c = RobotCard(rid, self.robot_cfg[rid].get('hardware'), rid in ops_view.CAMERA_ROBOTS)
            self.cards[rid] = c
            cards.addWidget(c, 1)
        cl.addLayout(cards, 4)

        low = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        low.setChildrenCollapsible(False)
        low.addWidget(self._map_card())
        low.addWidget(self._status_tabs())
        low.setSizes([610, 520])
        cl.addWidget(low, 5)
        split.addWidget(center)

        # 우측 영역: 통합 조작 콘솔
        split.addWidget(self._control_panel())
        split.setStretchFactor(0, 1)
        split.setSizes([1150, 420])

        self.statusBar().showMessage('통합 관제 준비 완료')
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(250)

    def _top_bar(self):
        bar = QtWidgets.QFrame()
        bar.setObjectName('topbar')
        top = QtWidgets.QHBoxLayout(bar)
        top.setContentsMargins(12, 7, 12, 7)
        top.setSpacing(7)

        title = QtWidgets.QLabel('ROKEY B2 · 스마트 정비소 통합 관제')
        title.setObjectName('brand')
        top.addWidget(title)
        top.addSpacing(6)

        self.chips = {}
        for key in ('robots', 'bay1', 'bay2', 'tasks', 'mode', 'sim'):
            c = QtWidgets.QLabel('-')
            c.setObjectName('topchip')
            self.chips[key] = c
            top.addWidget(c)

        top.addStretch()
        self.page_btns = []
        for i, text in enumerate(('통합 관제', 'DB · 통계')):
            b = QtWidgets.QPushButton(text)
            b.setCheckable(True)
            b.setChecked(i == 0)
            b.setObjectName('topbtn')
            b.clicked.connect(lambda _, i=i: self.show_page(i))
            self.page_btns.append(b)
            top.addWidget(b)

        cctv = QtWidgets.QPushButton('CCTV')
        cctv.setObjectName('topbtn')
        cctv.clicked.connect(self._open_cctv)
        top.addWidget(cctv)

        self.conn = QtWidgets.QLabel('● 연결 대기')
        self.conn.setStyleSheet('color:#94a3b8;font-weight:800;padding:0 4px;')
        top.addWidget(self.conn)

        self.estop_btn = QtWidgets.QPushButton('비상정지')
        self.estop_btn.setObjectName('estop')
        self.estop_btn.setCheckable(True)
        self.estop_btn.toggled.connect(self.on_estop)
        top.addWidget(self.estop_btn)
        return bar

    def _map_card(self):
        f, lay = _card(margins=(10, 7, 10, 8))
        lay.setSpacing(4)
        head = QtWidgets.QHBoxLayout()
        t = QtWidgets.QLabel('디지털 트윈 실시간 정비소 지도')
        t.setObjectName('sec_title')
        sub = QtWidgets.QLabel('리프트 1(왼쪽) · 리프트 2(오른쪽) · 실시간 동선/교행')
        sub.setObjectName('sub')
        head.addWidget(t)
        head.addStretch()
        head.addWidget(sub)
        lay.addLayout(head)

        map_json = self.node.declare_parameter('map_json', '').value
        self.shop_map = ShopMap(
            layout=json.loads(map_json) if map_json else None,
            robot_color=lambda r: ROBOT_STATE.get(r.state, ('', C_MUTED))[1],
        )
        lay.addWidget(self.shop_map, 1)
        return f

    def _status_tabs(self):
        tabs = QtWidgets.QTabWidget()

        # Tab 0: 종합 현황 (작업 + 트레이 인계 요약 + 실시간 이벤트 로그 — 기본 표시)
        overview = QtWidgets.QWidget()
        ov_lay = QtWidgets.QVBoxLayout(overview)
        ov_lay.setContentsMargins(8, 7, 8, 8)
        ov_lay.setSpacing(5)

        th = QtWidgets.QHBoxLayout()
        tl = QtWidgets.QLabel('실시간 작업 현황')
        tl.setObjectName('sec_title')
        th.addWidget(tl)
        th.addStretch()
        th.addWidget(_btn('정비 완료 → 회수', self.on_done))
        th.addWidget(_btn('작업 취소', self.on_cancel, 'danger'))
        ov_lay.addLayout(th)

        self.task_table = _table(['ID', '정비구역', '품목', '로봇', '상태', '진행 단계'])
        hh = self.task_table.horizontalHeader()
        for i in range(5):
            hh.setSectionResizeMode(i, QtWidgets.QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(5, QtWidgets.QHeaderView.Stretch)
        self.task_table.setMinimumHeight(px(120))
        ov_lay.addWidget(self.task_table, 3)

        self.handoff_summary = QtWidgets.QLabel('인계 트레이 현황: 리프트 1 (없음)  |  리프트 2 (없음)')
        self.handoff_summary.setStyleSheet(
            'background:#fffbeb;border:1px solid #fde68a;border-radius:6px;padding:4px 8px;'
            'color:#92400e;font-weight:700;font-size:11px;'
        )
        ov_lay.addWidget(self.handoff_summary)

        # 실시간 로그 영역 (깔끔한 정형 관제 이벤트 피드)
        lh = QtWidgets.QHBoxLayout()
        ll = QtWidgets.QLabel('실시간 관제 로그')
        ll.setObjectName('sec_title')
        self.log_count = QtWidgets.QLabel('0건')
        self.log_count.setObjectName('sub')
        lh.addWidget(ll)
        lh.addWidget(self.log_count)
        lh.addStretch()
        self.f_level = QtWidgets.QComboBox()
        self.f_level.addItems(['전체', 'warn', 'error'])
        self.f_robot = QtWidgets.QComboBox()
        self.f_robot.addItem('전체 로봇')
        self.f_cat = QtWidgets.QComboBox()
        self.f_cat.addItem('전체 구분')
        self.f_text = QtWidgets.QLineEdit()
        self.f_pause = QtWidgets.QCheckBox('일시정지')
        for hidden_w in (self.f_level, self.f_robot, self.f_cat, self.f_text):
            hidden_w.hide()
        lh.addWidget(self.f_pause)
        lh.addWidget(_btn('초기화', self.on_clear_log))
        ov_lay.addLayout(lh)

        self.log_table = _table(['시각', '구분', '대상', '관제 이벤트'])
        lhh = self.log_table.horizontalHeader()
        for col_idx in range(3):
            lhh.setSectionResizeMode(col_idx, QtWidgets.QHeaderView.ResizeToContents)
        lhh.setSectionResizeMode(3, QtWidgets.QHeaderView.Stretch)
        self.alerts = QtWidgets.QListWidget()
        self.alerts.hide()
        ov_lay.addWidget(self.log_table, 3)
        tabs.addTab(overview, '종합 현황')

        # Tab 1: 정비구역 · 설비 · 로봇 표
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(8, 7, 8, 8)
        self.bay_table = _table(['정비구역', '상태', '입고 차량', '리프트', '진행 작업'])
        self.equip_table = _table(['설비', '상태', '현재 위치', '명령 · 단계'])
        self.robot_table = _table(['로봇', '상태', '위치', '작업', '배터리'])
        for title, t in (('정비구역 상태', self.bay_table), ('차량 · 리프트 설비', self.equip_table), ('로봇 요약', self.robot_table)):
            lay.addWidget(QtWidgets.QLabel(f'<b>{title}</b>'))
            lay.addWidget(t, 1)
        tabs.addTab(w, '설비 · 로봇')

        # Tab 2: 재고 원장
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(8, 7, 8, 8)
        self.inv_table = _table(['품목 코드', '보관 위치', '현재 수량', '최소 수량'])
        lay.addWidget(self.inv_table, 1)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(_btn('－ 출고 1', lambda: self.on_inventory(-1)))
        row.addWidget(_btn('＋ 입고 1', lambda: self.on_inventory(1), 'primary'))
        lay.addLayout(row)
        self.inv_tab_index = tabs.addTab(w, '재고')

        # Tab 3: 세션 · 대기열 · 잠금
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(8, 7, 8, 8)
        self.session_table = _table(['구역', '세션 상태', '정비 완료', '로봇', '인계 품목'])
        self.queue_table = _table(['대기 작업', '명령', '구역', '대기 사유'])
        self.ops_state = QtWidgets.QLabel('-')
        self.ops_state.setWordWrap(True)
        self.ops_state.setTextFormat(QtCore.Qt.RichText)
        for title, t in (('작업장 세션', self.session_table), ('작업 대기열', self.queue_table)):
            lay.addWidget(QtWidgets.QLabel(f'<b>{title}</b>'))
            t.setMinimumHeight(px(90))
            lay.addWidget(t, 1)
        lay.addWidget(self.ops_state)
        self.ops_tab_index = tabs.addTab(self._scroll(w), '운영 상태')

        # Tab 4: 작업자 수동 복구 (#140)
        recovery = QtWidgets.QWidget()
        recovery_layout = QtWidgets.QVBoxLayout(recovery)
        recovery_layout.setContentsMargins(8, 7, 8, 8)
        self.recovery_label = QtWidgets.QLabel('대기 중인 작업자 복구 요청 없음')
        recovery_layout.addWidget(self.recovery_label)
        self.recovery_table = _table(['로봇', '작업', '품목', '위치', '단계', '원인', '안내'])
        self.recovery_table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        recovery_layout.addWidget(self.recovery_table, 1)
        actions = QtWidgets.QHBoxLayout()
        for action, label in (
            ('complete', '수동 완료 · 계속'),
            ('retry', '단계 재시도'),
            ('cancel', '작업 취소 · 유지'),
        ):
            actions.addWidget(_btn(label, lambda _checked=False, action=action: self.on_recovery(action)))
        recovery_layout.addLayout(actions)
        self.recovery_tab = tabs.addTab(recovery, '복구 확인')

        self.status_tabs = tabs
        self.shown_recoveries = []
        self.recovery_tokens = set()
        return tabs

    def _control_panel(self):
        """우측 관리자 통합 조작 콘솔 (정비구역 빠른 선택 + 통합 제어 탭 + 고급 설비/소환 탭)."""
        outer, olay = _card(margins=(10, 8, 10, 8))
        outer.setMinimumWidth(px(395))
        outer.setMaximumWidth(px(445))
        olay.setSpacing(6)

        head = QtWidgets.QHBoxLayout()
        ht = QtWidgets.QLabel('관리자 통합 조작 콘솔')
        ht.setObjectName('sec_title')
        head.addWidget(ht)
        head.addStretch()
        olay.addLayout(head)

        # 상단 고정: 대상 정비구역 선택 카드 (리프트 1 왼쪽 / 리프트 2 오른쪽)
        self.workplace = QtWidgets.QComboBox()
        self.workplace.addItems(list(self.locs['workplaces']))
        self.workplace.hide()

        bay_row = QtWidgets.QHBoxLayout()
        bay_row.setSpacing(6)
        self.bay_select_btns = {}
        for wp in self.locs['workplaces']:
            b = QtWidgets.QPushButton(f'{BAY_TITLE.get(wp, wp)}\n공실 · 대기 중')
            b.setObjectName('baybtn')
            b.setCheckable(True)
            b.setChecked(wp == self.workplace.currentText())
            b.clicked.connect(lambda _=False, target_wp=wp: self.set_workplace(target_wp))
            self.bay_select_btns[wp] = b
            bay_row.addWidget(b, 1)
        olay.addLayout(bay_row)
        self.workplace.currentTextChanged.connect(self._sync_bay_buttons)

        # 하단 조작 탭
        tabs = QtWidgets.QTabWidget()
        self.control_tabs = tabs
        olay.addWidget(tabs, 1)

        # ── Tab 0: 통합 작업 · 설비 제어 (전 시나리오 원스톱 화면)
        main_tab = QtWidgets.QWidget()
        ml = QtWidgets.QVBoxLayout(main_tab)
        ml.setContentsMargins(7, 7, 7, 7)
        ml.setSpacing(6)

        # 1) 차량 입출고 빠른 제어 박스
        veh_box = QtWidgets.QFrame()
        veh_box.setObjectName('subbox')
        vl = QtWidgets.QVBoxLayout(veh_box)
        vl.setContentsMargins(8, 6, 8, 6)
        vl.setSpacing(4)
        vh_lbl = QtWidgets.QLabel('<b>차량 입출고 제어</b> <span style="color:#64748b">(동선 안전 인터록 적용)</span>')
        vl.addWidget(vh_lbl)
        self.quick_vehicle_btns = {}
        self.vehicle_state_labels = {}
        for vid, park_spot in (('car_1', 'parking_1'), ('car_2', 'parking_2')):
            if vid not in self.eq_cfg:
                continue
            r_lay = QtWidgets.QHBoxLayout()
            r_lay.setSpacing(4)
            v_title = QtWidgets.QLabel(f'<b>{self.eq_cfg[vid].get("label", vid)}</b>')
            v_title.setMinimumWidth(px(48))
            st_lbl = QtWidgets.QLabel('대기')
            st_lbl.setObjectName('sub')
            st_lbl.setMinimumWidth(px(66))
            self.vehicle_state_labels[vid] = st_lbl
            r_lay.addWidget(v_title)
            r_lay.addWidget(st_lbl, 1)

            b_l1 = _btn('리프트1 입고', lambda _=False, v=vid: self.on_equipment(v, 'enter', 'lift_1'), 'vehbtn')
            b_l2 = _btn('리프트2 입고', lambda _=False, v=vid: self.on_equipment(v, 'enter', 'lift_2'), 'vehbtn')
            b_ex = _btn('출고', lambda _=False, v=vid, p=park_spot: self.on_equipment(v, 'exit', p))
            self.quick_vehicle_btns[(vid, 'enter', 'lift_1')] = b_l1
            self.quick_vehicle_btns[(vid, 'enter', 'lift_2')] = b_l2
            self.quick_vehicle_btns[(vid, 'exit', park_spot)] = b_ex
            r_lay.addWidget(b_l1)
            r_lay.addWidget(b_l2)
            r_lay.addWidget(b_ex)
            vl.addLayout(r_lay)
        ml.addWidget(veh_box)

        # 2) 단독 부품 · 공구 · 흡착 박스 공급 선택 박스
        sup_box = QtWidgets.QFrame()
        sup_box.setObjectName('subbox')
        sl = QtWidgets.QVBoxLayout(sup_box)
        sl.setContentsMargins(8, 6, 8, 7)
        sl.setSpacing(3)

        self.item_rows = []
        self.item_widgets = {}
        self.suction_capacity = ConfigLoader().load('manipulation/skills.yaml').get(
            'suction_trip_capacity', [['L', 'L'], ['L', 'S', 'S'], ['S', 'S', 'S']]
        )

        group_titles = {
            'toolboxes': ('공구상자 공급', '투핑거 그리퍼 · 선반 회수형'),
            'retail_single': ('진열 소모품 공급', '1회 1개 제한 · 작업자 폐기'),
            'suction_boxes': ('흡착 재고박스 다중 공급', '조합: L×2 · L1+S2 · S×3'),
        }
        seen_groups = set()
        for item, c in self.locs['items'].items():
            if c['pick_from'] == 'workplace' or c.get('legacy') or c.get('supply_skill') == 'coop_transport':
                continue
            grp = c.get('request_group') or 'other'
            if grp not in seen_groups and grp in group_titles:
                seen_groups.add(grp)
                gt, gsub = group_titles[grp]
                hdr = QtWidgets.QLabel(
                    f'<b style="color:#1e293b">{gt}</b> '
                    f'<span style="color:#64748b;font-size:{px(10)}px">({gsub})</span>'
                )
                if len(seen_groups) > 1:
                    sl.addSpacing(2)
                sl.addWidget(hdr)

            row_lay = QtWidgets.QHBoxLayout()
            row_lay.setSpacing(4)
            chk = QtWidgets.QCheckBox(c.get('name', item))
            rob = QtWidgets.QComboBox()
            rob.addItems(['자동 배정'] + robots_for(c, self.robot_cfg))
            rob.setMaximumWidth(px(95))
            qty = None
            minus_btn = None
            plus_btn = None

            if grp == 'suction_boxes':
                kind = 'L' if item == 'stock_box_l' else 'S'
                max_qty = max(list(tpl).count(kind) for tpl in self.suction_capacity)
                qty = QtWidgets.QSpinBox()
                qty.setRange(0, max_qty)
                qty.setValue(0)
                qty.setFixedWidth(px(44))
                qty.setAlignment(QtCore.Qt.AlignCenter)
                minus_btn = _btn('－', lambda _=False, q=qty: q.setValue(max(0, q.value() - 1)), 'stepbtn')
                plus_btn = _btn('＋', lambda _=False, q=qty: q.setValue(min(q.maximum(), q.value() + 1)), 'stepbtn')
                row_lay.addWidget(chk, 1)
                row_lay.addWidget(minus_btn)
                row_lay.addWidget(qty)
                row_lay.addWidget(plus_btn)
                row_lay.addWidget(rob)
                qty.valueChanged.connect(
                    lambda v, c_=chk: c_.setChecked(v > 0) if c_.isChecked() != (v > 0) else self._refresh_request_selection()
                )
            else:
                row_lay.addWidget(chk, 1)
                row_lay.addWidget(rob)

            sl.addLayout(row_lay)
            self.item_rows.append((item, chk, rob, qty))
            self.item_widgets[item] = {'chk': chk, 'rob': rob, 'qty': qty, 'minus': minus_btn, 'plus': plus_btn}
            chk.toggled.connect(
                lambda on, q=qty: (
                    q.setValue(1 if on else 0) if (q is not None and (q.value() > 0) != on) else None
                ) or self._refresh_request_selection()
            )

        self.suction_combo_lbl = QtWidgets.QLabel('흡착 박스 선택 대기 (L×2, L×1+S×2, S×3 가능)')
        self.suction_combo_lbl.setObjectName('sub')
        sl.addWidget(self.suction_combo_lbl)

        self.request_btn = _btn('선택 품목 공급 작업 요청', self.on_request, 'primary')
        self.request_btn.setMinimumHeight(px(34))
        sl.addWidget(self.request_btn)
        ml.addWidget(sup_box)

        # 3) 협동 범퍼 공급 & 작업장 정리(CLEANUP) 박스
        ops_box = QtWidgets.QFrame()
        ops_box.setObjectName('subbox')
        opl = QtWidgets.QVBoxLayout(ops_box)
        opl.setContentsMargins(8, 6, 8, 6)
        opl.setSpacing(5)
        opl.addWidget(QtWidgets.QLabel('<b>협동 대형 운반 · 정비구역 정리</b>'))

        self.ops_btns = []
        self.ops_btn_by_key = {}

        btn_bumper = _btn('2대 협동 앞 범퍼 공급 요청 (Nav2 + 60Hz)', lambda: self.on_ops('REQUEST', ['front_bumper']), 'coop')
        btn_bumper.setMinimumHeight(px(33))
        opl.addWidget(btn_bumper)
        self.ops_btns.append((btn_bumper, 'feature.cooperative_transport', '범퍼 공급'))
        self.ops_btn_by_key['front_bumper'] = btn_bumper

        btn_cleanup = _btn('선택 정비구역 정리 · 공구상자 회수 (CLEANUP)', lambda: self.on_ops('CLEANUP', []), 'cleanup')
        btn_cleanup.setMinimumHeight(px(33))
        opl.addWidget(btn_cleanup)
        self.ops_btns.append((btn_cleanup, 'feature.cleanup', '정리'))
        self.ops_btn_by_key['CLEANUP'] = btn_cleanup

        quick_row = QtWidgets.QHBoxLayout()
        quick_row.setSpacing(4)
        for label, cmd, items, need in (
            ('작업 대기', 'WAIT', (), ''),
            ('충전소 복귀', 'RETURN_HOME', (), ''),
        ):
            b = _btn(label, lambda _=False, c=cmd, it=items: self.on_ops(c, list(it)))
            quick_row.addWidget(b, 1)
            self.ops_btns.append((b, need, label))
            self.ops_btn_by_key[cmd] = b
        b_done = _btn('세션 완료', lambda: self.node.call('done', self._done_req(self.workplace.currentText())))
        quick_row.addWidget(b_done, 1)
        opl.addLayout(quick_row)

        self.ops_hint = QtWidgets.QLabel('')
        self.ops_hint.setObjectName('sub')
        self.ops_hint.setWordWrap(True)
        opl.addWidget(self.ops_hint)
        ml.addWidget(ops_box)
        ml.addStretch(1)
        tabs.addTab(main_tab, '통합 작업 제어')

        # ── Tab 1: 설비 상세 · 로봇 소환 · 보조 기능
        adv_tab = QtWidgets.QWidget()
        al = QtWidgets.QVBoxLayout(adv_tab)
        al.setContentsMargins(8, 7, 8, 8)
        al.setSpacing(6)

        for eid, c in self.eq_cfg.items():
            g = QtWidgets.QGroupBox(c.get('label', eid))
            row = QtWidgets.QGridLayout(g)
            ops = c.get('ops') or {}
            col = 0
            for op in ops:
                cb = None
                if ops[op]:
                    cb = QtWidgets.QComboBox()
                    cb.addItems(ops[op])
                    row.addWidget(cb, 0, col)
                b = _btn(
                    OP_LABEL.get(op, op),
                    lambda _=False, e=eid, o=op, cb=cb, need=bool(ops[op]):
                        self.on_equipment(e, o, cb.currentText() if (cb and need) else ''),
                )
                row.addWidget(b, 1 if cb else 0, col)
                col += 1
            row.addWidget(_btn('정지', lambda _=False, e=eid: self.on_equipment(e, 'stop', ''), 'danger'), 0, col)
            al.addWidget(g)

        sum_grp = QtWidgets.QGroupBox('로봇 수동 소환 · 격리 해제')
        sf = QtWidgets.QFormLayout(sum_grp)
        self.summon_robot = QtWidgets.QComboBox()
        self.summon_robot.addItems(self.robot_ids)
        self.summon_loc = QtWidgets.QComboBox()
        self.summon_loc.addItems(list(self.locs['locations']))
        self.summon_loc.setEditable(True)
        self.summon_loc.setInsertPolicy(QtWidgets.QComboBox.NoInsert)
        sf.addRow('대상 로봇', self.summon_robot)
        sf.addRow('이동 장소', self.summon_loc)
        s_row = QtWidgets.QHBoxLayout()
        s_row.addWidget(_btn('지정 장소 소환', self.on_summon, 'primary'))
        s_row.addWidget(_btn('격리 해제', self.on_release, 'danger'))
        sf.addRow(s_row)
        al.addWidget(sum_grp)

        assist_grp = QtWidgets.QGroupBox('정비 보조 작업')
        asl = QtWidgets.QHBoxLayout(assist_grp)
        for label, cmd, items, need in (
            ('워셔액 보충', 'ASSIST', ('WASHER_REFILL',), 'feature.assist'),
            ('엔진오일 보충', 'ASSIST', ('ENGINE_OIL_REFILL',), 'feature.assist'),
        ):
            b = _btn(label, lambda _=False, c=cmd, it=items: self.on_ops(c, list(it)))
            asl.addWidget(b)
            self.ops_btns.append((b, need, label))
        al.addWidget(assist_grp)
        al.addStretch(1)
        tabs.addTab(self._scroll(adv_tab), '설비 · 소환')

        return outer

    def set_workplace(self, wp: str):
        idx = self.workplace.findText(wp)
        if idx >= 0:
            self.workplace.setCurrentIndex(idx)
        self._sync_bay_buttons(wp)
        if self.node.status is not None:
            self._refresh_ops(self.node.status)

    def _sync_bay_buttons(self, current_wp: str):
        for wp, btn in self.bay_select_btns.items():
            btn.blockSignals(True)
            btn.setChecked(wp == current_wp)
            btn.blockSignals(False)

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

    # ── 서비스 호출 핸들러
    def on_request(self):
        req = WorkRequest.Request()
        req.workplace = self.workplace.currentText()
        for item, chk, rob, qty in self.item_rows:
            if chk.isEnabled() and chk.isChecked():
                count = max(1, qty.value()) if qty is not None else 1
                req.items.append(ItemRequest(item=item, count=count))
                req.robot_ids.append('' if rob.currentIndex() == 0 else rob.currentText())
        if not req.items:
            self.statusBar().showMessage('공급할 품목을 먼저 선택하세요', 4000)
            return
        self.node.call('work', req)
        # 요청 전송 후 선택 초기화 (연속 요청 편의성)
        for _item, chk, _rob, qty in self.item_rows:
            if qty is not None:
                qty.setValue(0)
            chk.setChecked(False)
        self._refresh_request_selection()

    def _selected_task(self):
        row = self.task_table.currentRow()
        if row < 0:
            self.statusBar().showMessage('목록에서 작업을 선택하세요')
            return None
        return self.task_table.item(row, 0).text()

    def on_done(self):
        tid = self._selected_task()
        if tid:
            self.node.call('done', WorkDone.Request(task_id=tid))

    def on_cancel(self):
        tid = self._selected_task()
        if tid and QtWidgets.QMessageBox.question(self, '작업 취소', f'{tid} 작업을 취소할까요?') == QtWidgets.QMessageBox.Yes:
            self.node.call('cancel', TaskCancel.Request(task_id=tid))

    def on_summon(self):
        loc = self.summon_loc.currentText()
        if loc not in self.locs['locations']:
            self.statusBar().showMessage(f'등록되지 않은 장소: {loc}')
            return
        self.node.call('summon', Summon.Request(robot_id=self.summon_robot.currentText(), location=loc))

    def on_release(self):
        rid = self.summon_robot.currentText()
        if QtWidgets.QMessageBox.question(
            self, '격리 해제', f'{rid}: 실행부 안전(보닛 닫힘 · 흡착 해제)을 확인했나요?'
        ) == QtWidgets.QMessageBox.Yes:
            req = OpsCommand.Request()
            req.command, req.workplace, req.items, req.robot_ids = 'RELEASE', self.workplace.currentText(), [], [rid]
            self.node.call('ops', req)

    def on_recovery(self, action):
        row = self.recovery_table.currentRow()
        if not 0 <= row < len(self.shown_recoveries):
            self.statusBar().showMessage('복구할 항목을 선택하세요', 5000)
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
            prompt = entry.instruction + '\n\n로봇팔이 수납됐고 주변에 사람·장애물이 없음을 확인했나요?'
        if QtWidgets.QMessageBox.question(self, '작업자 확인', prompt) != QtWidgets.QMessageBox.Yes:
            return
        req = OpsCommand.Request(command=action, robot_ids=[entry.robot_id], items=[entry.token], params='confirmed')
        self.node.call('recovery', req)

    def on_inventory(self, delta):
        row = self.inv_table.currentRow()
        if row < 0:
            self.statusBar().showMessage('재고 표에서 품목을 선택하세요')
            return
        self.node.call('inv', InventoryAdjust.Request(item=self.inv_table.item(row, 0).text(), delta=delta))

    def on_equipment(self, eid, op, target):
        self.node.call('equip', EquipmentCommand.Request(equipment_id=eid, operation=op, target=target))

    def _done_req(self, workplace):
        req = WorkDone.Request()
        req.task_id = workplace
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
        self.log_table.setRowCount(0)
        self._alert_key = None

    # ── 화면 실시간 갱신
    def refresh(self):
        while self.node.messages:
            self.statusBar().showMessage(self.node.messages.popleft(), 6000)
        while self.node.popups:
            box = QtWidgets.QMessageBox(
                QtWidgets.QMessageBox.Warning, '관제 명령 거절',
                self.node.popups.popleft(), QtWidgets.QMessageBox.Ok, self,
            )
            box.setAttribute(QtCore.Qt.WA_DeleteOnClose)
            box.show()

        if self.node.sim_time is not None:
            self.chips['sim'].setText(f'SIM {self.node.sim_time:6.1f}s')
        else:
            self.chips['sim'].setText('SIM 대기')

        s = self.node.status
        if s is None:
            return
        lines = move_banner(getattr(s, 'equipment', []), self.eq_cfg, self.routes, self.locs.get('zones') or {})
        self.move_banner.setText('\n'.join(lines))
        self.move_banner.setVisible(bool(lines))
        self.conn.setText('● 관제 연결됨')
        self.conn.setStyleSheet('color:#4ade80;font-weight:800;padding:0 4px;')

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
        running = sum(
            t.state in (TaskState.PREPARING, TaskState.ALLOCATING, TaskState.WORKING, TaskState.ASSISTING)
            for t in s.tasks
        )
        self.chips['robots'].setText(f'가동 로봇 {alive}/{len(s.robots)}')
        self.chips['tasks'].setText(f'진행 {running} · 완료 {s.tasks_success}/{s.tasks_done}')
        locks = list(getattr(s, 'zone_locks', []))
        self.chips['mode'].setText(f'잠금 {len(locks)} · 대피 {len(getattr(s, "evacuations", []))}')

        bay_by_wp = {b.workplace: b for b in getattr(s, 'bays', [])}
        handoff_by_wp = {sess.workplace: list(sess.handoffs) for sess in getattr(s, 'sessions', [])}
        for key, wp, short_kor in (('bay1', 'lift_1', '리프트1(좌)'), ('bay2', 'lift_2', '리프트2(우)')):
            b = bay_by_wp.get(wp)
            if b is None:
                self.chips[key].setText(f'{short_kor}: -')
                continue
            b_txt = BAY_STATE.get(b.state, (str(b.state),))[0]
            car_kor = (b.vehicle_id or '').replace('car_1', '차량1').replace('car_2', '차량2')
            self.chips[key].setText(f'{short_kor}: {car_kor or b_txt}')
            if wp in self.bay_select_btns:
                ho = handoff_by_wp.get(wp) or []
                ho_txt = f' · 인계 {len(ho)}종' if ho else ''
                sub = f'{car_kor + " 정차" if car_kor and b.state != BayState.MOVING else b_txt}{ho_txt}'
                self.bay_select_btns[wp].setText(f'{BAY_TITLE.get(wp, wp)}\n{sub}')

        # 트레이 인계 요약 줄
        parts = []
        for wp in ('lift_1', 'lift_2'):
            items = handoff_by_wp.get(wp) or []
            names_kor = [(self.locs['items'].get(i) or {}).get('name', i) for i in items]
            parts.append(f'{BAY_TITLE.get(wp, wp)}: {", ".join(names_kor) if names_kor else "없음"}')
        self.handoff_summary.setText('인계 트레이  |  ' + '   ·   '.join(parts))

        # 빠른 차량 제어 상태 갱신
        eq_by_id = {e.equipment_id: e for e in getattr(s, 'equipment', [])}
        busy_lifts = {
            b.workplace for b in getattr(s, 'bays', [])
            if b.state in (BayState.PARKED, BayState.IN_SERVICE, BayState.MOVING) and b.vehicle_id
        }
        any_vehicle_moving = any(
            e.equipment_id.startswith('car_') and e.state == EquipmentState.BUSY
            for e in getattr(s, 'equipment', [])
        )
        for vid, park_spot in (('car_1', 'parking_1'), ('car_2', 'parking_2')):
            e = eq_by_id.get(vid)
            if e is None:
                continue
            pos_kor = (e.position or '-').replace('parking_1', '외부대기1').replace('parking_2', '외부대기2') \
                .replace('lift_1', '리프트1').replace('lift_2', '리프트2')
            if vid in self.vehicle_state_labels:
                if e.state == EquipmentState.BUSY:
                    self.vehicle_state_labels[vid].setText(f'주행 중 ({pos_kor})')
                else:
                    self.vehicle_state_labels[vid].setText(pos_kor)
            at_outside = e.state == EquipmentState.IDLE and (e.position or '').startswith('parking')
            at_lift = e.state == EquipmentState.IDLE and (e.position or '').startswith('lift_')
            for lift_id in ('lift_1', 'lift_2'):
                btn = self.quick_vehicle_btns.get((vid, 'enter', lift_id))
                if btn is not None:
                    btn.setEnabled(bool(at_outside and not any_vehicle_moving and lift_id not in busy_lifts))
            ex_btn = self.quick_vehicle_btns.get((vid, 'exit', park_spot))
            if ex_btn is not None:
                ex_btn.setEnabled(bool(at_lift and not any_vehicle_moving))

    def _refresh_robots(self, s):
        by_id = {r.robot_id: r for r in s.robots}
        plan = ops_view.camera_plan(s.robots)
        self.node.watch_cameras(plan)
        table_rows = []
        for rid, card in self.cards.items():
            r = by_id.get(rid)
            card.setVisible(r is not None or rid in ops_view.CAMERA_ROBOTS)
            card.update_robot(r)
            topic = plan.get(rid, '')
            state_text, state_col = ROBOT_STATE.get(r.state, ('연결 없음', C_MUTED)) if r else ('연결 없음', C_MUTED)
            card.show_frame(topic, getattr(r, 'camera', '') if r else '', self.node.cam_frames.get(topic), state_text)
            table_rows.append([
                _cell(rid, bold=True),
                _cell(state_text, state_col, True),
                _cell(r.location if r else '-'),
                _cell(r.task_id if r and r.task_id else '-'),
                _cell(f'{r.battery:.0f}%' if r else '-'),
            ])
        for r in s.robots:
            if r.robot_id not in self.cards:
                st_txt, st_col = ROBOT_STATE.get(r.state, (str(r.state), C_MUTED))
                table_rows.append([
                    _cell(r.robot_id, bold=True),
                    _cell(st_txt, st_col, True),
                    _cell(r.location or '-'),
                    _cell(r.task_id or '-'),
                    _cell(f'{r.battery:.0f}%'),
                ])
        _fill(self.robot_table, table_rows)

    def _refresh_tables(self, s):
        entries = list(getattr(s, 'operator_recoveries', []))
        tokens = {entry.token for entry in entries}
        if tokens - self.recovery_tokens:
            self.status_tabs.setCurrentIndex(self.recovery_tab)
        self.recovery_tokens = tokens
        selected = self.recovery_table.currentRow()
        selected_token = self.shown_recoveries[selected].token if 0 <= selected < len(self.shown_recoveries) else ''
        self.shown_recoveries = entries
        self.recovery_label.setText('작업자 수동 복구 확인이 필요합니다' if entries else '대기 중인 작업자 복구 요청 없음')
        _fill(self.recovery_table, [
            [_cell(value) for value in (e.robot_id, e.task_id, e.item, e.location, e.stage, e.reason, e.instruction)]
            for e in entries
        ])
        self.recovery_table.clearSelection()
        self.recovery_table.setCurrentItem(None)
        for index, entry in enumerate(entries):
            if entry.token == selected_token:
                self.recovery_table.selectRow(index)
                break

        def fmt_items(items_msg):
            parts = []
            for x in items_msg:
                nm = (self.locs['items'].get(x.item) or {}).get('name', x.item)
                parts.append(f'{nm}×{x.count}' if getattr(x, 'count', 1) > 1 else nm)
            return ', '.join(parts)

        def fmt_robots(rids):
            return ', '.join(ROBOT_TITLE.get(rid, (rid,))[0] for rid in rids) if rids else '-'

        _fill(self.task_table, [
            [
                _cell(t.task_id, bold=True),
                _cell(BAY_TITLE.get(t.workplace, t.workplace)),
                _cell(fmt_items(t.items)),
                _cell(fmt_robots(t.robots)),
                _cell(*TASK_STATE.get(t.state, (str(t.state), None)), True),
                _cell(_humanize_log_text(t.step)),
            ]
            for t in reversed(s.tasks)
        ])
        _fill(self.bay_table, [
            [
                _cell(BAY_TITLE.get(b.workplace, b.workplace), bold=True),
                _cell(*BAY_STATE.get(b.state, (str(b.state), None)), True),
                _cell(b.vehicle_id or '-'),
                _cell(POS_LABEL.get(b.lift_position, b.lift_position or '-')),
                _cell(b.task_id or '-'),
            ]
            for b in getattr(s, 'bays', [])
        ])
        rows = []
        for e in getattr(s, 'equipment', []):
            detail = ' · '.join(x for x in (e.command, e.phase if e.state == EquipmentState.BUSY else e.message) if x)
            rows.append([
                _cell(e.label or e.equipment_id, bold=True),
                _cell(*EQUIP_STATE.get(e.state, (str(e.state), None)), True),
                _cell(e.position or '-'),
                _cell(detail or '-'),
            ])
        _fill(self.equip_table, rows)

        low = 0
        rows = []
        for it in s.inventory:
            short = it.count <= it.min_count
            low += short
            name = (self.locs['items'].get(it.item) or {}).get('name', it.item)
            rows.append([
                _cell(it.item, bold=True),
                _cell(it.location),
                _cell(f'{it.count} ({name})', C_BAD if short else None, True),
                _cell(it.min_count),
            ])
        _fill(self.inv_table, rows)
        self.status_tabs.setTabText(self.inv_tab_index, f'재고 ⚠ {low}' if low else '재고')

    def _refresh_request_selection(self):
        status = self.node.status
        caps = ops_view.caps_map(status.capabilities) if status is not None else {}
        items = self.locs['items']
        selected = [item for item, chk, _, _ in self.item_rows if chk.isChecked()]
        group = items[selected[0]].get('request_group') if selected else None
        suction_selected = [
            item for item, chk, _, qty in self.item_rows
            if chk.isChecked() and qty is not None
            for _ in range(max(1, qty.value()))
        ]
        l_cnt = suction_selected.count('stock_box_l')
        s_cnt = suction_selected.count('stock_box_s')
        if l_cnt or s_cnt:
            valid = suction_fits_trip(suction_selected, self.suction_capacity)
            self.suction_combo_lbl.setText(
                f'흡착 적재 선택: 대(L)×{l_cnt} + 소(S)×{s_cnt} — {"1회 적재 가능" if valid else "용량 초과"}'
            )
            self.suction_combo_lbl.setStyleSheet(f'color:{C_OK if valid else C_BAD};font-weight:700;font-size:11px;')
        else:
            self.suction_combo_lbl.setText('흡착 박스 선택 대기 (L×2, L×1+S×2, S×3 가능)')
            self.suction_combo_lbl.setStyleSheet(f'color:{C_SUB};font-size:11px;')

        for item, chk, robot, qty in self.item_rows:
            skill = items[item].get('supply_skill')
            need = f'supply.{item}' if f'supply.{item}' in caps else f'skill.{skill}'
            ready, reason = ops_view.button_state(need, caps)
            item_group = items[item].get('request_group')
            if group == 'retail_single':
                compatible = item in selected
            elif group == 'suction_boxes':
                compatible = item_group == 'suction_boxes' and (
                    item in selected or suction_fits_trip(suction_selected + [item], self.suction_capacity)
                )
            else:
                compatible = not selected or item in selected or (group and item_group == group)
            chk.setEnabled(bool(ready and compatible))
            robot.setEnabled(chk.isEnabled())
            iw = self.item_widgets.get(item) or {}
            if qty is not None:
                en = bool(ready and (not selected or group == 'suction_boxes'))
                qty.setEnabled(en)
                kind = 'L' if item == 'stock_box_l' else 'S'
                other = [x for x in suction_selected if x != item]
                max_for_item = (
                    max((list(tpl).count(kind) for tpl in self.suction_capacity
                         if suction_fits_trip(other + [item], [tpl])), default=0)
                    if other else max(list(tpl).count(kind) for tpl in self.suction_capacity)
                )
                qty.setMaximum(max_for_item)
                if iw.get('minus') is not None:
                    iw['minus'].setEnabled(en and qty.value() > 0)
                if iw.get('plus') is not None:
                    iw['plus'].setEnabled(en and qty.value() < max_for_item)
            hint = (
                '흡착 재고박스는 1회 적재 가능 조합(L×2, L×1+S×2, S×3)만 선택할 수 있습니다.'
                if item_group == 'suction_boxes'
                else '진열물품은 한 번에 한 개씩 요청하세요.' if item_group == 'retail_single'
                else '같은 품목 그룹끼리만 함께 요청하세요.'
            )
            chk.setToolTip(reason or (hint if not compatible else ''))

    def _refresh_ops(self, s):
        caps = ops_view.caps_map(s.capabilities)
        off = []
        cur_wp = self.workplace.currentText()
        handoffs = [item for session in s.sessions if session.workplace == cur_wp for item in session.handoffs]
        for b, need, label in self.ops_btns:
            ok, why = ops_view.button_state(need, caps)
            if need == 'feature.cleanup' and not handoffs:
                ok, why = False, f'{BAY_TITLE.get(cur_wp, cur_wp)}에 정리할 인계 품목이 없습니다.'
            if need == 'feature.cooperative_transport' and cur_wp != 'lift_1':
                ok, why = False, '협동 앞 범퍼 수령 거치대는 리프트 1(왼쪽) 전용입니다.'
            b.setEnabled(ok)
            b.setToolTip(why)
            if not ok:
                off.append(label)
        self.ops_hint.setText(f'비활성 항목: {", ".join(off)}' if off else '모든 운영 명령 즉시 실행 가능')
        self._refresh_request_selection()
        _fill(self.session_table, [
            [
                _cell(BAY_TITLE.get(x.workplace, x.workplace), bold=True),
                _cell(x.state),
                _cell('예' if x.maintenance_done else '-'),
                _cell(', '.join(x.robots) or '-'),
                _cell(', '.join(x.handoffs) or '-'),
            ]
            for x in s.sessions
        ])
        _fill(self.queue_table, [
            [_cell(q.task_id, bold=True), _cell(q.command), _cell(q.workplace), _cell(q.reason, C_WARN)]
            for q in s.queue
        ])

        def block(title, items, color=C_TEXT):
            body = '<br>'.join(f'· {x}' for x in items) if items else f'<span style="color:{C_MUTED}">없음</span>'
            return f'<p style="margin:4px 0"><b style="color:{color}">{title}</b><br>{body}</p>'

        prov = [loc.name for loc in s.locations if getattr(loc, 'provisional', False)]
        html = (
            block('협동 운반 페어', list(s.coop_pairs))
            + block('자동 대피 중', list(s.evacuations), C_WARN)
            + block('동선 구역 잠금', list(s.zone_locks), C_BLUE)
            + block('미준비 기능', [c.name for c in s.capabilities if not c.enabled], C_MUTED)
            + block('임시(provisional) 좌표', [', '.join(prov)] if prov else [], C_MUTED)
        )
        if html != self.ops_state.text():
            self.ops_state.setText(html)
        busy = len(s.queue) + len(s.evacuations) + len(s.zone_locks)
        self.status_tabs.setTabText(self.ops_tab_index, f'운영 상태 ● {busy}' if busy else '운영 상태')

    def _refresh_log(self, s):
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
        self.log_count.setText(f'최근 {min(len(rows), 80)}건')
        table_rows = []
        for e in rows[:80]:
            ts = time.strftime('%H:%M:%S', time.localtime(e.stamp))
            cat_kor, cat_col = CAT_TITLE.get(e.category or '', ('관제', C_SUB))
            if e.level == 'error':
                cat_col = C_BAD
            elif e.level == 'warn':
                cat_col = C_WARN
            rob_kor = ROBOT_TITLE.get(e.robot_id or '', (e.robot_id or '',))[0]
            subj = ' · '.join(x for x in (rob_kor, getattr(e, 'task_id', '') or '') if x) or '시스템'
            clean_msg = _humanize_log_text(e.message)
            msg_col = C_BAD if e.level == 'error' else (C_WARN if e.level == 'warn' else C_TEXT)
            table_rows.append([
                _cell(ts, C_SUB),
                _cell(cat_kor, cat_col, True),
                _cell(subj, C_TEXT, bool(rob_kor)),
                _cell(clean_msg, msg_col, e.level in ('warn', 'error')),
            ])
        _fill(self.log_table, table_rows)


def _combo_fill(box, values):
    have = {box.itemText(i) for i in range(box.count())}
    for v in sorted(x for x in values if x and x not in have):
        box.addItem(v)


def _spin(ex):
    try:
        ex.spin()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--hmi-recorder', action='store_true')
    known, ros_argv = parser.parse_known_args(sys.argv[1:])

    rclpy.init(args=ros_argv)
    node = GuiNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=_spin, args=(ex,), daemon=True).start()

    app = QtWidgets.QApplication([sys.argv[0]])
    app.setFont(QtGui.QFont('Noto Sans CJK KR', 10))
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    watchdog = QtCore.QTimer()
    watchdog.timeout.connect(lambda: None if rclpy.ok() else app.quit())
    watchdog.start(200)

    fixed_sz = (1600, 900) if known.hmi_recorder else None
    win = MainWindow(node, fixed_hmi_size=fixed_sz)

    driver = None
    if known.hmi_recorder:
        from .hmi_recorder import HmiOperatorDriver, HmiVideoRecorder

        rec = HmiVideoRecorder(win, lambda: node.sim_time, video_fps=15.0, resolution=(1600, 900))
        driver = HmiOperatorDriver(node, win, rec)
        win.show()
    else:
        win.showMaximized()

    code = app.exec_()
    if driver is not None and driver._rec.is_recording:
        driver._rec.finish(save=False)
    ex.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
