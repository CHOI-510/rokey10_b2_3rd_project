"""관리자 GUI 스마트 정비소 관제 지도 (불필요한 원시 좌표·경유점 제거 · 관제 상황판 전용 스키매틱 맵).

표시 요소:
  - 정비소 건축 외벽 · 차량 출입 게이트 · 주 주행 통로 및 작업장 진입 동선
  - 주요 스테이션 블록 (리프트 1 좌측 · 리프트 2 우측 · 충전소 A/B/C · 공구 보관대 · 소모품 진열대 · 재고 창고 · 범퍼 거치대)
  - 실시간 차량 정차/입출고 상태 및 작업 트레이 인계 품목 배지
  - 동선 안전 통제 구역 하이라이트 및 단일 요약 배지 (텍스트 겹침 없음)
  - 3대 로봇(투핑거 1 · 투핑거 2 · 흡착) 위치 · 진행 방향 · 한글 이름표
"""
import math

from PyQt5 import QtCore, QtGui, QtWidgets
from repair_interfaces.msg import BayState, EquipmentState

from repair_common import map_layout

from .ui_scale import px

ROBOT_KOR = {
    'robot1': '투핑거 1',
    'robot2': '투핑거 2',
    'robot3': '흡착',
}

HOLDER_KOR = {
    'car_1': '차량 1',
    'car_2': '차량 2',
    'robot1': '투핑거 1',
    'robot2': '투핑거 2',
    'robot3': '흡착 로봇',
}

ITEM_KOR_SHORT = {
    'toolbox_A': '공구A',
    'toolbox_B': '공구B',
    'bulb_box': '전구',
    'engine_oil': '오일',
    'washer_fluid': '워셔액',
    'stock_box_l': '박스L',
    'stock_box_s': '박스S',
    'front_bumper': '앞범퍼',
}

DISPLAY_BOUNDS = (-10.5, -9.4, 19.4, 7.4)

# 주요 설비 구역 블록 ([xmin, ymin, xmax, ymax], 한글 명칭, 배경색, 테두리색, 글자색)
FACILITY_BLOCKS = (
    ([-8.7, 2.7, -5.7, 4.6], '범퍼 보관대', '#f5f3ff', '#c4b5fd', '#5b21b6'),
    ([-9.7, -2.7, -7.8, 2.3], '재고 창고\n(L · S)', '#f0f9ff', '#7dd3fc', '#0369a1'),
    ([3.7, -7.6, 7.7, -5.9], '공구 보관대', '#fffbeb', '#fcd34d', '#b45309'),
    ([10.3, -7.8, 14.5, -6.2], '소모품 진열대', '#fdf2f8', '#f9a8d4', '#be185d'),
    ([3.2, 1.8, 5.5, 3.4], '범퍼\n수령대', '#f5f3ff', '#c4b5fd', '#5b21b6'),
)

CHARGE_SLOTS = (
    (-8.5, -8.35, 'A'),
    (-6.0, -8.35, 'B'),
    (-3.5, -8.35, 'C'),
)

LIFT_BAYS = {
    'lift_1': {'rect': [-3.6, 1.7, -0.1, 6.1], 'title': '리프트 1 (좌)', 'tray': (1.54, 2.50)},
    'lift_2': {'rect': [7.4, 1.7, 10.9, 6.1], 'title': '리프트 2 (우)', 'tray': (12.59, 2.50)},
}

# 깔끔한 스키매틱 주행 가이드 중심선 (원시 경유점 점 표시 없이 통로 구조만 표현)
GUIDE_LANES = (
    ((-8.5, -2.85), (18.4, -2.85)),   # 주 주행 대로 (동-서)
    ((-8.5, -6.60), (12.5, -6.60)),   # 남측 스테이션 연결로
    ((-7.2, -6.60), (-7.2, 2.70)),    # 서측 창고 · 범퍼 통로
    ((1.54, -2.85), (1.54, 1.90)),    # 리프트 1 트레이 진입로
    ((12.59, -2.85), (12.59, 1.90)),  # 리프트 2 트레이 진입로
    ((5.7, -6.60), (5.7, -2.85)),     # 공구 보관대 연결로
    ((12.4, -6.60), (12.4, -2.85)),   # 소모품 진열대 연결로
)


class ShopMap(QtWidgets.QWidget):
    def __init__(self, layout=None, robot_color=None, parent=None):
        super().__init__(parent)
        self.m = layout or map_layout.build()
        self.robot_color = robot_color or (lambda r: '#2563eb')
        self.robots, self.zone_locks, self.occupied = [], [], {}
        self.bays, self.equipment, self.sessions = [], [], []
        self.big = None
        self.setToolTip('더블클릭: 확대 상황판 열기')
        self.setMinimumSize(400, 250)
        self.setMouseTracking(True)

    def mouseDoubleClickEvent(self, _):
        if getattr(self, 'big', None) is None:
            self.big = ShopMap(self.m, self.robot_color)
            self.big.setWindowTitle('스마트 정비소 관제 상황판')
            self.big.resize(1240, 780)
        self.big.robots = self.robots
        self.big.zone_locks = self.zone_locks
        self.big.occupied = self.occupied
        self.big.bays = self.bays
        self.big.equipment = self.equipment
        self.big.sessions = self.sessions
        self.big.show()
        self.big.raise_()

    def update_status(self, s):
        self.robots = list(getattr(s, 'robots', []))
        self.zone_locks = list(getattr(s, 'zone_locks', []))
        self.occupied = {
            loc.name: loc.robot_id
            for loc in getattr(s, 'locations', [])
            if getattr(loc, 'robot_id', '')
        }
        self.bays = list(getattr(s, 'bays', []))
        self.equipment = list(getattr(s, 'equipment', []))
        self.sessions = list(getattr(s, 'sessions', []))
        self.update()
        if getattr(self, 'big', None) is not None and self.big.isVisible():
            self.big.update_status(s)

    def _tf(self):
        x0, y0, x1, y1 = DISPLAY_BOUNDS
        w = max(self.width() - 20, 10)
        h = max(self.height() - 16 - px(26), 10)
        s = min(w / (x1 - x0), h / (y1 - y0))
        ox = 10 + (w - s * (x1 - x0)) / 2
        oy = 8 + (h - s * (y1 - y0)) / 2
        return lambda x, y: QtCore.QPointF(ox + (x - x0) * s, oy + (y1 - y) * s), s

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('#f1f5f9'))
        tf, _ = self._tf()
        locked = map_layout.locked(self.zone_locks)

        f_tiny = QtGui.QFont(self.font())
        f_tiny.setPixelSize(max(9, px(9)))
        f_small = QtGui.QFont(self.font())
        f_small.setPixelSize(max(10, px(10)))
        f_bold = QtGui.QFont(self.font())
        f_bold.setPixelSize(max(10, px(10)))
        f_bold.setBold(True)

        # 1. 정비소 실내 바닥 플로어
        shop_rect = QtCore.QRectF(tf(-10.0, 7.0), tf(18.0, -9.0)).normalized()
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QColor('#ffffff'))
        p.drawRoundedRect(shop_rect, 8, 8)

        # 2. 주 주행 통로 밴드 + 깔끔한 스키매틱 차선 가이드
        main_road = QtCore.QRectF(tf(-9.6, -1.45), tf(18.6, -4.25)).normalized()
        p.setBrush(QtGui.QColor('#f1f5f9'))
        p.drawRoundedRect(main_road, 4, 4)

        lane_pen = QtGui.QPen(QtGui.QColor('#cbd5e1'), 1.5, QtCore.Qt.DashLine)
        lane_pen.setDashPattern([4, 4])
        p.setPen(lane_pen)
        for p0, p1 in GUIDE_LANES:
            p.drawLine(tf(*p0), tf(*p1))

        # 3. 동선 통제(구역 잠금) 하이라이트 — 텍스트 중복 없이 부드러운 영역 표시만
        lock_holders = set()
        for z, c in self.m['zones'].items():
            if z not in locked or not c['rect']:
                continue
            holder_raw = locked[z].split(':')[0]
            lock_holders.add(HOLDER_KOR.get(holder_raw, holder_raw))
            rx0, ry0, rx1, ry1 = c['rect']
            a = tf(max(-9.9, min(18.8, rx0)), max(-8.9, min(6.9, ry0)))
            b = tf(max(-9.9, min(18.8, rx1)), max(-8.9, min(6.9, ry1)))
            zr = QtCore.QRectF(a, b).normalized()
            p.setPen(QtGui.QPen(QtGui.QColor(239, 68, 68, 130), 1.2, QtCore.Qt.DashLine))
            p.setBrush(QtGui.QColor(254, 202, 202, 52))
            p.drawRoundedRect(zr, 5, 5)

        # 정비소 외벽 테두리 (우측 출입 게이트 개방)
        p.setPen(QtGui.QPen(QtGui.QColor('#64748b'), 2.0))
        p.drawLine(tf(-10.0, -9.0), tf(18.0, -9.0))
        p.drawLine(tf(-10.0, 7.0), tf(18.0, 7.0))
        p.drawLine(tf(-10.0, -9.0), tf(-10.0, 7.0))
        p.drawLine(tf(18.0, 7.0), tf(18.0, -1.4))
        p.drawLine(tf(18.0, -4.3), tf(18.0, -9.0))

        # 우측 차량 출입 게이트
        gate_rect = QtCore.QRectF(tf(17.5, -1.45), tf(19.2, -4.25)).normalized()
        p.setPen(QtGui.QPen(QtGui.QColor('#38bdf8'), 1.3))
        p.setBrush(QtGui.QColor('#e0f2fe'))
        p.drawRoundedRect(gate_rect, 4, 4)
        p.setFont(f_tiny)
        p.setPen(QtGui.QColor('#0369a1'))
        p.drawText(gate_rect, QtCore.Qt.AlignCenter, '출입\n게이트')

        # 4. 설비 구역 블록 (선반 · 보관대)
        p.setFont(f_tiny)
        for rect_m, title, fill_hex, line_hex, txt_hex in FACILITY_BLOCKS:
            r = QtCore.QRectF(tf(rect_m[0], rect_m[1]), tf(rect_m[2], rect_m[3])).normalized()
            p.setPen(QtGui.QPen(QtGui.QColor(line_hex), 1.3))
            p.setBrush(QtGui.QColor(fill_hex))
            p.drawRoundedRect(r, 5, 5)
            p.setPen(QtGui.QColor(txt_hex))
            p.drawText(r, QtCore.Qt.AlignCenter, title)

        # 충전 스테이션 블록 (A · B · C 슬롯 구분)
        chg_outer = QtCore.QRectF(tf(-9.4, -7.55), tf(-2.6, -8.92)).normalized()
        p.setPen(QtGui.QPen(QtGui.QColor('#86efac'), 1.3))
        p.setBrush(QtGui.QColor('#f0fdf4'))
        p.drawRoundedRect(chg_outer, 5, 5)
        for sx, sy, sname in CHARGE_SLOTS:
            q = tf(sx, sy)
            sr = QtCore.QRectF(q.x() - px(13), q.y() - px(8), px(26), px(16))
            p.setPen(QtGui.QPen(QtGui.QColor('#22c55e'), 1.0))
            p.setBrush(QtGui.QColor('#dcfce7'))
            p.drawRoundedRect(sr, 3, 3)
            p.setPen(QtGui.QColor('#15803d'))
            p.drawText(sr, QtCore.Qt.AlignCenter, f'충전{sname}')

        # 5. 리프트 1(좌) · 리프트 2(우) 정비구역 및 차량 / 작업 트레이
        bay_by_id = {b.workplace: b for b in self.bays}
        handoff_by_wp = {s.workplace: list(s.handoffs) for s in self.sessions}
        for wp, cfg in LIFT_BAYS.items():
            rm = cfg['rect']
            r = QtCore.QRectF(tf(rm[0], rm[1]), tf(rm[2], rm[3])).normalized()
            bay = bay_by_id.get(wp)
            has_car = bay is not None and bay.state in (BayState.PARKED, BayState.IN_SERVICE) and bay.vehicle_id
            moving_car = bay is not None and bay.state == BayState.MOVING
            if has_car:
                p.setPen(QtGui.QPen(QtGui.QColor('#3b82f6'), 1.6))
                p.setBrush(QtGui.QColor('#eff6ff'))
            elif moving_car:
                p.setPen(QtGui.QPen(QtGui.QColor('#f59e0b'), 1.6, QtCore.Qt.DashLine))
                p.setBrush(QtGui.QColor('#fffbeb'))
            else:
                p.setPen(QtGui.QPen(QtGui.QColor('#cbd5e1'), 1.4))
                p.setBrush(QtGui.QColor('#f8fafc'))
            p.drawRoundedRect(r, 6, 6)

            p.setFont(f_bold)
            p.setPen(QtGui.QColor('#1e293b'))
            head_rect = QtCore.QRectF(r.left() + 2, r.top() + 3, r.width() - 4, px(14))
            p.drawText(head_rect, QtCore.Qt.AlignCenter, cfg['title'])

            if has_car:
                car_r = QtCore.QRectF(
                    r.left() + r.width() * 0.17,
                    r.top() + px(19),
                    r.width() * 0.66,
                    max(px(22), r.height() - px(25)),
                )
                _draw_vehicle_topdown(p, car_r, bay.vehicle_id, '#1d4ed8', f_tiny)
            else:
                p.setFont(f_tiny)
                p.setPen(QtGui.QColor('#b45309') if moving_car else QtGui.QColor('#94a3b8'))
                p.drawText(r.adjusted(2, px(16), -2, -2), QtCore.Qt.AlignCenter, '입고 중' if moving_car else '대기')

            # 작업 트레이 블록 + 인계 품목 요약 태그
            tx, ty = cfg['tray']
            tr = QtCore.QRectF(tf(tx - 0.60, ty + 0.50), tf(tx + 0.60, ty - 0.50)).normalized()
            p.setPen(QtGui.QPen(QtGui.QColor('#f59e0b'), 1.3))
            p.setBrush(QtGui.QColor('#fef3c7'))
            p.drawRoundedRect(tr, 4, 4)
            p.setFont(f_tiny)
            p.setPen(QtGui.QColor('#92400e'))
            p.drawText(tr, QtCore.Qt.AlignCenter, '트레이')

            items = handoff_by_wp.get(wp) or []
            if items:
                short_items = '·'.join(ITEM_KOR_SHORT.get(i, i) for i in items[:3])
                if len(items) > 3:
                    short_items += f'+{len(items) - 3}'
                fm = p.fontMetrics()
                bw = fm.horizontalAdvance(short_items) + 12
                bh = fm.height() + 4
                br = QtCore.QRectF(tr.center().x() - bw / 2, tr.top() - bh - 3, bw, bh)
                p.setPen(QtGui.QPen(QtGui.QColor('#d97706'), 1.0))
                p.setBrush(QtGui.QColor('#fffbeb'))
                p.drawRoundedRect(br, 4, 4)
                p.setPen(QtGui.QColor('#b45309'))
                p.drawText(br, QtCore.Qt.AlignCenter, short_items)

        # 6. 입출고 주행 중인 차량 아이콘 및 유도 화살표
        for eq in self.equipment:
            if eq.state != EquipmentState.BUSY:
                continue
            op, _, target = (eq.command or '').partition(' ')
            if op in ('enter', 'exit') and eq.equipment_id.startswith('car_'):
                lift = target if op == 'enter' else eq.position
                cx = 5.5 if lift == 'lift_1' else 13.8
                cy = -2.85
                qc = tf(cx, cy)
                car_box = QtCore.QRectF(qc.x() - px(26), qc.y() - px(11), px(52), px(22))
                _draw_vehicle_topdown(p, car_box, eq.equipment_id, '#d97706', f_tiny, horizontal=True)
                if lift in LIFT_BAYS:
                    bx = 0.5 * (LIFT_BAYS[lift]['rect'][0] + LIFT_BAYS[lift]['rect'][2])
                    turn_pt = tf(bx, cy)
                    target_pt = tf(bx, 1.7)
                    p.setPen(QtGui.QPen(QtGui.QColor('#f59e0b'), 2.0, QtCore.Qt.DotLine))
                    p.drawLine(QtCore.QPointF(car_box.left(), qc.y()), turn_pt)
                    p.drawLine(turn_pt, target_pt)
                    _arrow(p, turn_pt, target_pt, '#d97706')

        # 7. 단일 동선 통제 요약 배지 (지도 우상단 — 겹침 없음)
        if lock_holders:
            badge_txt = f'동선 안전 통제 · {", ".join(sorted(lock_holders))}'
            p.setFont(f_tiny)
            fm = p.fontMetrics()
            bw = fm.horizontalAdvance(badge_txt) + 16
            bh = fm.height() + 6
            br = QtCore.QRectF(shop_rect.right() - bw - 8, shop_rect.top() + 7, bw, bh)
            p.setPen(QtGui.QPen(QtGui.QColor('#ef4444'), 1.2))
            p.setBrush(QtGui.QColor(254, 242, 242, 240))
            p.drawRoundedRect(br, 6, 6)
            p.setPen(QtGui.QColor('#b91c1c'))
            p.drawText(br, QtCore.Qt.AlignCenter, badge_txt)

        # 8. 로봇 3대 실시간 마커 (원시 좌표 없이 방향 + 깔끔한 한글 콜아웃만)
        rr = max(10, px(11))
        label_boxes = []
        for r in self.robots:
            q = tf(r.x, r.y)
            col = QtGui.QColor(self.robot_color(r))
            if getattr(r, 'task_id', ''):
                halo = QtGui.QColor(col)
                halo.setAlpha(50)
                p.setPen(QtCore.Qt.NoPen)
                p.setBrush(halo)
                p.drawEllipse(q, rr + 5, rr + 5)

            p.setPen(QtGui.QPen(QtGui.QColor('#ffffff'), 2.0))
            p.setBrush(col)
            p.drawEllipse(q, rr, rr)

            yaw = float(r.yaw or 0.0)
            d = QtCore.QPointF(rr * 0.88 * math.cos(yaw), -rr * 0.88 * math.sin(yaw))
            p.setPen(QtGui.QPen(QtGui.QColor('#ffffff'), 2.2))
            p.drawLine(q, q + d)

            p.setFont(f_bold)
            p.setPen(QtGui.QColor('#ffffff'))
            idx_txt = r.robot_id[-1] if r.robot_id else '?'
            p.drawText(QtCore.QRectF(q.x() - rr, q.y() - rr, 2 * rr, 2 * rr), QtCore.Qt.AlignCenter, idx_txt)

            kor = ROBOT_KOR.get(r.robot_id, r.robot_id)
            p.setFont(f_tiny)
            fm = p.fontMetrics()
            tw = fm.horizontalAdvance(kor) + 10
            th = fm.height() + 3
            candidates = (
                QtCore.QRectF(q.x() - tw / 2, q.y() + rr + 3, tw, th),
                QtCore.QRectF(q.x() + rr + 4, q.y() - th / 2, tw, th),
                QtCore.QRectF(q.x() - tw / 2, q.y() - rr - th - 3, tw, th),
                QtCore.QRectF(q.x() - rr - tw - 4, q.y() - th / 2, tw, th),
            )
            chosen = next((c for c in candidates if not any(c.intersects(u) for u in label_boxes)), candidates[0])
            label_boxes.append(chosen)
            p.setPen(QtGui.QPen(col.darker(115), 1.0))
            p.setBrush(QtGui.QColor(255, 255, 255, 238))
            p.drawRoundedRect(chosen, 4, 4)
            p.setPen(QtGui.QColor('#0f172a'))
            p.drawText(chosen, QtCore.Qt.AlignCenter, kor)

        # 9. 하단 심플 범례
        p.setFont(f_small)
        y = self.height() - 6
        x = 12
        for color, text, dash in (
            ('#16a34a', '충전 대기', False),
            ('#2563eb', '주행 · 작업', False),
            ('#d97706', '교행 양보 · 대기', False),
            ('#ef4444', '동선 통제', True),
            ('#1d4ed8', '입고 차량', False),
        ):
            p.setPen(QtGui.QPen(QtGui.QColor(color), 2.4, QtCore.Qt.DashLine if dash else QtCore.Qt.SolidLine))
            p.drawLine(x, y - 4, x + 15, y - 4)
            p.setPen(QtGui.QColor('#475569'))
            p.drawText(x + 19, y, text)
            x += 28 + p.fontMetrics().horizontalAdvance(text)
        p.end()


def _draw_vehicle_topdown(p: QtGui.QPainter, rect: QtCore.QRectF, label: str, color_hex: str,
                          font: QtGui.QFont, horizontal: bool = False):
    base = QtGui.QColor(color_hex)
    p.setPen(QtGui.QPen(base.darker(125), 1.4))
    p.setBrush(base)
    p.drawRoundedRect(rect, 5, 5)
    p.setPen(QtCore.Qt.NoPen)
    p.setBrush(QtGui.QColor(255, 255, 255, 65))
    if horizontal:
        g_rect = QtCore.QRectF(rect.left() + 4, rect.top() + 3, rect.width() * 0.24, rect.height() - 6)
    else:
        g_rect = QtCore.QRectF(rect.left() + 3, rect.top() + 4, rect.width() - 6, rect.height() * 0.20)
    p.drawRoundedRect(g_rect, 2, 2)
    p.setFont(font)
    p.setPen(QtGui.QColor('#ffffff'))
    kor_lbl = label.replace('car_1', '차량 1').replace('car_2', '차량 2')
    p.drawText(rect, QtCore.Qt.AlignCenter, kor_lbl)


def _arrow(p, qa, qb, color):
    dx, dy = qb.x() - qa.x(), qb.y() - qa.y()
    d = math.hypot(dx, dy)
    if d < 12:
        return
    ux, uy = dx / d, dy / d
    mid = QtCore.QPointF(qa.x() + dx / 2 + ux * 3, qa.y() + dy / 2 + uy * 3)
    left = QtCore.QPointF(mid.x() - ux * 7 - uy * 4.0, mid.y() - uy * 7 + ux * 4.0)
    right = QtCore.QPointF(mid.x() - ux * 7 + uy * 4.0, mid.y() - uy * 7 - ux * 4.0)
    p.setPen(QtCore.Qt.NoPen)
    p.setBrush(QtGui.QColor(color))
    p.drawPolygon(QtGui.QPolygonF([mid, left, right]))
