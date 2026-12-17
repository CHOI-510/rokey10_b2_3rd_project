"""관리자 GUI 정비소 지도: RMF lane · 닫힌 lane · 구역 잠금 · 대피 자리 · 로봇 위치 (QPainter · 의존성 없음).

데이터는 repair_common.map_layout.build() (locations.yaml + rmf_topology.yaml) 와 /control/status 만 쓴다.
"""
import math

from PyQt5 import QtCore, QtGui, QtWidgets

from repair_common import map_layout

from .ui_scale import px

KIND_STYLE = {   # 종류 → (채움, 테두리, 반지름 px, 이름 표시)
    'charge': ('#e6f5ec', '#1f8a4c', 6, True), 'tray': ('#fff6d6', '#d29a00', 6, True),
    'place': ('#e3ebf7', '#2563b8', 6, True), 'stage': ('#efe9fb', '#6d4bc2', 4, False),
    'wait': ('#ffffff', '#9fb0c8', 3, False), 'park': ('#ffffff', '#9fb0c8', 3, False),
    'refuge': ('#fff1e0', '#d97706', 5, True), 'transit': ('#cfd8e3', '#cfd8e3', 2, False),
}

SHORT = {'retail_shelf_search_start': 'search_start'}      # 긴 이름은 지도에서만 줄인다


class ShopMap(QtWidgets.QWidget):
    def __init__(self, layout=None, robot_color=None, parent=None):
        super().__init__(parent)
        self.m = layout or map_layout.build()
        self.robot_color = robot_color or (lambda r: '#2563b8')
        self.robots, self.zone_locks, self.occupied = [], [], {}
        self.show_labels = True
        self.big = None
        self.setToolTip('더블클릭: 큰 창으로 보기')
        self.setMinimumSize(420, 260)
        self.setMouseTracking(True)

    def mouseDoubleClickEvent(self, _):
        """더블클릭 → 큰 창으로 (같은 상태를 받아 함께 갱신)."""
        if getattr(self, 'big', None) is None:
            self.big = ShopMap(self.m, self.robot_color)
            self.big.setWindowTitle('정비소 지도 · RMF lane · 구역')
            self.big.resize(1200, 760)
        self.big.robots, self.big.zone_locks, self.big.occupied = self.robots, self.zone_locks, self.occupied
        self.big.show()
        self.big.raise_()

    def update_status(self, s):
        self.robots = list(s.robots)
        self.zone_locks = list(getattr(s, 'zone_locks', []))
        self.occupied = {loc.name: loc.robot_id for loc in getattr(s, 'locations', []) if getattr(loc, 'robot_id', '')}
        self.update()
        if getattr(self, 'big', None) is not None and self.big.isVisible():
            self.big.update_status(s)

    # 좌표 변환 (map m → 위젯 px · y 위쪽이 +)
    def _tf(self):
        x0, y0, x1, y1 = self.m['bounds']
        pad = 1.2
        x0, y0, x1, y1 = x0 - pad, y0 - pad, x1 + pad, y1 + pad
        w, h = max(self.width() - 16, 10), max(self.height() - 16 - px(44), 10)      # 아래 = 이름 · 범례 자리
        s = min(w / (x1 - x0), h / (y1 - y0))
        ox = 8 + (w - s * (x1 - x0)) / 2
        oy = 8 + (h - s * (y1 - y0)) / 2
        return lambda x, y: QtCore.QPointF(ox + (x - x0) * s, oy + (y1 - y) * s), s

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('#f7f9fc'))
        tf, s = self._tf()
        m, pts = self.m, self.m['points']
        locked = map_layout.locked(self.zone_locks)
        closed = map_layout.closed_edges(m, self.zone_locks)
        oneway = set(m.get('oneway') or [])
        small = QtGui.QFont(self.font())
        small.setPixelSize(px(10))

        taken = []                                       # 이미 글자가 있는 자리
        # 구역 (잠김 = 빨강 · 평소 = 옅은 회색 점선)
        for z, c in m['zones'].items():
            if not c['rect']:
                continue
            a, b = tf(c['rect'][0], c['rect'][1]), tf(c['rect'][2], c['rect'][3])
            r = QtCore.QRectF(a, b).normalized()
            if z in locked:
                p.setPen(QtGui.QPen(QtGui.QColor('#c2382f'), 1.5))
                p.setBrush(QtGui.QColor(194, 56, 47, 45))
            else:
                p.setPen(QtGui.QPen(QtGui.QColor('#b8c3d1'), 1, QtCore.Qt.DashLine))
                p.setBrush(QtGui.QColor(150, 165, 185, 18))
            p.drawRoundedRect(r, 4, 4)
            if z in locked:                              # 이름은 잠긴 구역만 (겹침 방지)
                p.setFont(small)
                p.setPen(QtGui.QColor('#c2382f'))
                text = f'{c["label"]} · {locked[z]}'
                fm = p.fontMetrics()
                w = fm.horizontalAdvance(text) + 8
                if w <= r.width():
                    box = QtCore.QRectF(r.left(), r.top() + 2, w, fm.height())
                else:                                    # 좁은 구역은 위쪽에 오른쪽 맞춤으로 쓴다
                    box = QtCore.QRectF(max(2.0, r.right() - w), r.top() - fm.height() - 2, w, fm.height())
                taken.append(box)
                p.drawText(box, QtCore.Qt.AlignCenter, text)

        # lane (닫힘 = 빨간 점선)
        for k, (a, b) in enumerate(m['edges']):
            if k in closed:
                pen = QtGui.QPen(QtGui.QColor('#c2382f'), 2.4, QtCore.Qt.DashLine)
            else:
                pen = QtGui.QPen(QtGui.QColor('#c4cfdc'), 2)
            pen.setCapStyle(QtCore.Qt.RoundCap)
            p.setPen(pen)
            qa, qb = tf(*pts[a]), tf(*pts[b])
            p.drawLine(qa, qb)
            if k in oneway:                              # 일방통행: 가운데 화살표 (a → b)
                _arrow(p, qa, qb, pen.color())

        # 장소
        p.setFont(small)
        names, dots = [], [tf(*xy) for xy in pts.values()] + [tf(r.x, r.y) for r in self.robots]
        for n, (x, y) in pts.items():
            fill, line, rad, label = KIND_STYLE.get(m['kind'].get(n, 'place'), KIND_STYLE['place'])
            q = tf(x, y)
            occ = n in self.occupied
            p.setPen(QtGui.QPen(QtGui.QColor(line), 2 if occ else 1))
            p.setBrush(QtGui.QColor(fill))
            p.drawEllipse(q, rad, rad)
            if label and self.show_labels:
                names.append((q, rad, SHORT.get(n, n)))
        _draw_names(p, names, dots, taken)

        # 로봇
        bold = QtGui.QFont(self.font())
        bold.setPixelSize(px(12))
        bold.setBold(True)
        p.setFont(bold)
        rr = px(11)
        for r in self.robots:
            q = tf(r.x, r.y)
            col = QtGui.QColor(self.robot_color(r))
            p.setPen(QtGui.QPen(QtGui.QColor('white'), 2))
            p.setBrush(col)
            p.drawEllipse(q, rr, rr)
            p.setPen(QtGui.QPen(QtGui.QColor('white'), 2))       # 진행 방향
            d = QtCore.QPointF(rr * .82 * math.cos(r.yaw or 0.0), -rr * .82 * math.sin(r.yaw or 0.0))
            p.drawLine(q, q + d)
            p.setPen(QtGui.QColor('white'))
            p.drawText(QtCore.QRectF(q.x() - rr, q.y() - rr, 2 * rr, 2 * rr), QtCore.Qt.AlignCenter, r.robot_id[-1])
        # 범례
        p.setFont(small)
        y = self.height() - 8
        x = 10
        for color, text, dash in (('#c4cfdc', 'RMF lane', False), ('#c2382f', '닫힌 lane', True),
                                  ('#d97706', '대피 자리', False)):
            p.setPen(QtGui.QPen(QtGui.QColor(color), 2, QtCore.Qt.DashLine if dash else QtCore.Qt.SolidLine))
            p.drawLine(x, y - 4, x + 18, y - 4)
            p.setPen(QtGui.QColor('#5b6778'))
            p.drawText(x + 22, y, text)
            x += 30 + p.fontMetrics().horizontalAdvance(text)
        p.end()


def _draw_names(p, names, dots, taken):
    """장소 이름: 다른 이름 · 장소 점과 겹치지 않는 첫 자리에 쓴다 (아래 → 오른쪽 → 더 아래 → 위)."""
    fm, used = p.fontMetrics(), list(taken)
    p.setPen(QtGui.QColor('#4a5668'))
    for q, rad, n in sorted(names, key=lambda t: t[0].x()):
        w, h = fm.horizontalAdvance(n) + 6, fm.height()
        below = q.y() + rad + 2
        spots = [(q.x() - w / 2, below), (q.x() + rad + 2, q.y() - h / 2), (q.x() - w / 2, below + h),
                 (q.x() - w / 2, q.y() - rad - 2 - h), (q.x() - w / 2, below + 2 * h), (q.x() - w / 2, below + 3 * h)]
        boxes = [QtCore.QRectF(max(2.0, x), y, w, h) for x, y in spots]
        free = [b for b in boxes if not any(b.intersects(u) for u in used)]
        clear = [b for b in free if not any(b.contains(d) for d in dots)]
        box = (clear or free or boxes)[0]
        used.append(box)
        p.drawText(box, QtCore.Qt.AlignCenter, n)


def _arrow(p, qa, qb, color):
    dx, dy = qb.x() - qa.x(), qb.y() - qa.y()
    d = math.hypot(dx, dy)
    if d < 14:
        return
    ux, uy = dx / d, dy / d
    mid = QtCore.QPointF(qa.x() + dx / 2 + ux * 4, qa.y() + dy / 2 + uy * 4)
    left = QtCore.QPointF(mid.x() - ux * 8 - uy * 4.5, mid.y() - uy * 8 + ux * 4.5)
    right = QtCore.QPointF(mid.x() - ux * 8 + uy * 4.5, mid.y() - uy * 8 - ux * 4.5)
    p.setPen(QtCore.Qt.NoPen)
    p.setBrush(QtGui.QColor(color).darker(140))
    p.drawPolygon(QtGui.QPolygonF([mid, left, right]))
