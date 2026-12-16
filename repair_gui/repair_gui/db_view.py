"""관리자 GUI 'DB · 통계' 화면: 요약 수치 · 차트(원형 · 막대) · 테이블 보기 (카메라 없음 · 읽기 전용).

차트는 QPainter 로 직접 그린다 (QtCharts 같은 추가 패키지 없음).
"""
import csv
import time

from PyQt5 import QtCore, QtGui, QtWidgets

from .db_query import DbReader
from .ui_scale import css, px

PALETTE = ['#2563b8', '#1f8a4c', '#c2382f', '#b7791f', '#6d4bc2', '#0e8a9a', '#8a5a00', '#6b7a8c']
STATE_COLOR = {'SUCCESS': '#1f8a4c', 'FAILED': '#c2382f', 'CANCELED': '#6b7a8c', 'WORKING': '#2563b8',
               'ASSISTING': '#b7791f', 'PREPARING': '#9aa7b8', 'ALLOCATING': '#d29a00'}
STATE_LABEL = {'SUCCESS': '완료', 'FAILED': '실패', 'CANCELED': '취소', 'WORKING': '진행',
               'ASSISTING': '정비 중', 'PREPARING': '접수', 'ALLOCATING': '배정 대기'}


class _Chart(QtWidgets.QFrame):
    def __init__(self, title):
        super().__init__()
        self.setObjectName('card')
        self.title = title
        self.setMinimumHeight(px(210))

    def _frame(self, p):
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        f = QtGui.QFont(self.font())
        f.setBold(True)
        f.setPixelSize(px(13))
        p.setFont(f)
        p.setPen(QtGui.QColor('#1d2633'))
        p.drawText(14, px(24), self.title)
        f.setBold(False)
        f.setPixelSize(px(11))
        p.setFont(f)
        return QtCore.QRectF(14, px(36), self.width() - 28, self.height() - px(48))

    @staticmethod
    def _empty(p, r):
        p.setPen(QtGui.QColor('#9aa7b8'))
        p.drawText(r, QtCore.Qt.AlignCenter, '기록 없음')


class DonutChart(_Chart):
    """[(라벨, 값, 색)] → 원형(도넛) + 범례."""

    def __init__(self, title):
        super().__init__(title)
        self.data, self.center = [], ''

    def set_data(self, data, center=''):
        self.data, self.center = [d for d in data if d[1] > 0], center
        self.update()

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        r = self._frame(p)
        total = sum(v for _, v, _ in self.data)
        if not total:
            self._empty(p, r)
            return
        d = min(r.height(), r.width() * 0.5) - 6
        box = QtCore.QRectF(r.left() + 6, r.top() + (r.height() - d) / 2, d, d)
        start = 90 * 16
        for _, v, c in self.data:
            span = -int(round(360 * 16 * v / total))
            p.setPen(QtCore.Qt.NoPen)
            p.setBrush(QtGui.QColor(c))
            p.drawPie(box, start, span)
            start += span
        hole = box.adjusted(d * 0.22, d * 0.22, -d * 0.22, -d * 0.22)
        p.setBrush(QtGui.QColor('white'))
        p.drawEllipse(hole)
        f = p.font()
        f.setPixelSize(px(16))
        f.setBold(True)
        p.setFont(f)
        p.setPen(QtGui.QColor('#1d2633'))
        p.drawText(hole, QtCore.Qt.AlignCenter, self.center or str(total))
        f.setPixelSize(px(11))
        f.setBold(False)
        p.setFont(f)
        x, y = box.right() + px(18), r.top() + px(8)
        for label, v, c in self.data:
            p.setBrush(QtGui.QColor(c))
            p.setPen(QtCore.Qt.NoPen)
            p.drawRoundedRect(QtCore.QRectF(x, y - px(9), px(10), px(10)), 2, 2)
            p.setPen(QtGui.QColor('#3a4656'))
            p.drawText(QtCore.QPointF(x + px(16), y), f'{label}  {v}  ({100 * v / total:.0f}%)')
            y += px(19)


class BarChart(_Chart):
    """가로 막대. [(라벨, 값, 표시 문자열, 색, 기준선 | None)] · 기준선(예: 최소 재고)은 세로 점선."""

    def __init__(self, title, unit=''):
        super().__init__(title)
        self.data, self.unit = [], unit

    def set_data(self, data):
        self.data = data
        self.setMinimumHeight(max(px(210), px(52) + px(24) * len(data)))
        self.update()

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        r = self._frame(p)
        if not self.data:
            self._empty(p, r)
            return
        top = max([v for _, v, *_ in self.data] + [m for *_, m in self.data if m] + [1e-9])
        lw = min(px(130), r.width() * 0.32)
        bw = r.width() - lw - px(60)
        row = min(px(24), r.height() / len(self.data))
        for i, (label, v, text, color, mark) in enumerate(self.data):
            y = r.top() + i * row
            p.setPen(QtGui.QColor('#3a4656'))
            p.drawText(QtCore.QRectF(r.left(), y, lw - 8, row), QtCore.Qt.AlignVCenter | QtCore.Qt.AlignRight,
                       p.fontMetrics().elidedText(label, QtCore.Qt.ElideMiddle, int(lw - 8)))
            p.setPen(QtCore.Qt.NoPen)
            p.setBrush(QtGui.QColor('#eef2f7'))
            p.drawRoundedRect(QtCore.QRectF(r.left() + lw, y + row * 0.22, bw, row * 0.56), 3, 3)
            p.setBrush(QtGui.QColor(color))
            p.drawRoundedRect(QtCore.QRectF(r.left() + lw, y + row * 0.22, max(2.0, bw * v / top), row * 0.56), 3, 3)
            if mark:
                mx = r.left() + lw + bw * mark / top
                p.setPen(QtGui.QPen(QtGui.QColor('#c2382f'), 1.5, QtCore.Qt.DashLine))
                p.drawLine(QtCore.QPointF(mx, y + 2), QtCore.QPointF(mx, y + row - 2))
            p.setPen(QtGui.QColor('#1d2633'))
            p.drawText(QtCore.QRectF(r.left() + lw + bw + 6, y, px(54), row), QtCore.Qt.AlignVCenter, text)


class Kpi(QtWidgets.QFrame):
    def __init__(self, title):
        super().__init__()
        self.setObjectName('card')
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(14, 10, 14, 10)
        self.v = QtWidgets.QLabel('-')
        self.v.setStyleSheet(css('font-size:24px;font-weight:800;'))
        t = QtWidgets.QLabel(title)
        t.setObjectName('sub')
        lay.addWidget(self.v)
        lay.addWidget(t)

    def set(self, text, color='#1d2633'):
        self.v.setText(text)
        self.v.setStyleSheet(css(f'font-size:24px;font-weight:800;color:{color};'))


class DbDashboard(QtWidgets.QWidget):
    def __init__(self, db_path=None, item_names=None):
        super().__init__()
        self.reader = DbReader(db_path)
        self.item_names = item_names or {}
        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)

        head = QtWidgets.QHBoxLayout()
        self.path_lbl = QtWidgets.QLabel(f'DB: {self.reader.path} (읽기 전용)')
        self.path_lbl.setObjectName('sub')
        self.updated = QtWidgets.QLabel('')
        self.updated.setObjectName('sub')
        self.auto = QtWidgets.QCheckBox('5초마다 새로고침')
        self.auto.setChecked(True)
        refresh = QtWidgets.QPushButton('새로고침')
        refresh.clicked.connect(self.reload)
        head.addWidget(self.path_lbl)
        head.addStretch()
        head.addWidget(self.updated)
        head.addWidget(self.auto)
        head.addWidget(refresh)
        outer.addLayout(head)

        split = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        outer.addWidget(split, 1)

        top = QtWidgets.QWidget()
        g = QtWidgets.QGridLayout(top)
        g.setContentsMargins(0, 0, 0, 0)
        g.setSpacing(8)
        self.kpi = {k: Kpi(t) for k, t in (('total', '전체 작업'), ('rate', '성공률 (취소 제외)'),
                                           ('avg', '성공 평균 소요'), ('err', '오류 · 경고 이벤트'),
                                           ('low', '최소 이하 재고'))}
        for i, w in enumerate(self.kpi.values()):
            g.addWidget(w, 0, i)
        self.c_states = DonutChart('작업 결과')
        self.c_inv = BarChart('재고 (빨간 점선 = 최소)')
        self.c_robots = BarChart('로봇별 참여 작업')
        self.c_fail = BarChart('실패 단계 TOP')
        self.c_step = BarChart('단계별 평균 소요 (성공)', 's')
        self.c_wait = BarChart('장소별 평균 대기', 's')
        self.c_equip = DonutChart('장비 명령 결과')
        for c, (r, col, rs, cs) in ((self.c_states, (1, 0, 1, 2)), (self.c_inv, (1, 2, 2, 3)),
                                    (self.c_robots, (2, 0, 1, 2)), (self.c_fail, (3, 0, 1, 2)),
                                    (self.c_equip, (3, 2, 1, 3)), (self.c_step, (4, 0, 1, 2)),
                                    (self.c_wait, (4, 2, 1, 3))):
            g.addWidget(c, r, col, rs, cs)
        sc = QtWidgets.QScrollArea()
        sc.setWidgetResizable(True)
        sc.setFrameShape(QtWidgets.QFrame.NoFrame)
        sc.setWidget(top)
        split.addWidget(sc)

        # 테이블 보기 (엑셀 시트처럼)
        bottom = QtWidgets.QFrame()
        bottom.setObjectName('card')
        bl = QtWidgets.QVBoxLayout(bottom)
        bar = QtWidgets.QHBoxLayout()
        bar.addWidget(QtWidgets.QLabel('<b>테이블</b>'))
        self.table_box = QtWidgets.QComboBox()
        self.table_box.setMinimumWidth(px(220))
        self.table_box.currentIndexChanged.connect(lambda _: self._load_table())
        self.filter = QtWidgets.QLineEdit()
        self.filter.setPlaceholderText('행 필터 (아무 칸이나 포함)')
        self.filter.textChanged.connect(self._apply_filter)
        export = QtWidgets.QPushButton('CSV 저장')
        export.clicked.connect(self._export)
        self.row_lbl = QtWidgets.QLabel('')
        self.row_lbl.setObjectName('sub')
        bar.addWidget(self.table_box)
        bar.addWidget(self.filter, 1)
        bar.addWidget(self.row_lbl)
        bar.addWidget(export)
        bl.addLayout(bar)
        self.grid = QtWidgets.QTableWidget()
        self.grid.setAlternatingRowColors(True)
        self.grid.setStyleSheet('alternate-background-color:#f8fafc;')
        self.grid.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.grid.verticalHeader().setDefaultSectionSize(px(28))
        self.grid.setSortingEnabled(True)
        bl.addWidget(self.grid, 1)
        split.addWidget(bottom)
        split.setSizes([560, 360])

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(lambda: self.auto.isChecked() and self.isVisible() and self.reload())
        self.timer.start(5000)

    # ── 데이터
    def reload(self):
        s = self.reader.summary()
        st = s['task_states']
        total = sum(st.values())
        ok, bad = st.get('SUCCESS', 0), st.get('FAILED', 0)
        self.kpi['total'].set(str(total))
        self.kpi['rate'].set(f'{100 * ok / (ok + bad):.0f}%' if ok + bad else '-', '#1f8a4c' if ok >= bad else '#c2382f')
        self.kpi['avg'].set(f'{s["avg_success_sec"]:.0f}s' if s['avg_success_sec'] else '-')
        ev = s['events']
        self.kpi['err'].set(f'{ev.get("error", 0)} · {ev.get("warn", 0)}', '#c2382f' if ev.get('error') else '#1d2633')
        low = [i for i, c, m in s['inventory'] if c <= m]
        self.kpi['low'].set(str(len(low)), '#c2382f' if low else '#1f8a4c')

        self.c_states.set_data([(STATE_LABEL.get(k, k), v, STATE_COLOR.get(k, '#9aa7b8')) for k, v in st.items()],
                               f'{total}건')
        self.c_inv.set_data([(self.item_names.get(i, i), c, str(c), '#c2382f' if c <= m else '#2563b8', m or None)
                             for i, c, m in s['inventory']])
        self.c_robots.set_data([(r, n, str(n), PALETTE[k % len(PALETTE)], None)
                                for k, (r, n) in enumerate(s['robot_tasks'])])
        self.c_fail.set_data([(step, n, str(n), '#c2382f', None) for step, n in s['failed_steps']])
        self.c_step.set_data([(step, v, f'{v:.1f}s', '#0e8a9a', None) for step, v in s['step_avg'] if v is not None])
        self.c_wait.set_data([(loc, v, f'{v:.1f}s', '#b7791f', None) for loc, v in s['waits'] if v is not None])
        okn = sum(o or 0 for _, o, _ in s['equipment'])
        badn = sum(b or 0 for *_, b in s['equipment'])
        self.c_equip.set_data([('성공', okn, '#1f8a4c'), ('실패 · 정지', badn, '#c2382f')], f'{okn + badn}건')

        cur = self.table_box.currentData()
        self.table_box.blockSignals(True)
        self.table_box.clear()
        for name, n in self.reader.tables():
            self.table_box.addItem(f'{name}  ({n})', name)
        i = self.table_box.findData(cur) if cur else self.table_box.findData('tasks')
        self.table_box.setCurrentIndex(max(i, 0))
        self.table_box.blockSignals(False)
        self._load_table()
        self.updated.setText(time.strftime('갱신 %H:%M:%S'))

    def _load_table(self):
        name = self.table_box.currentData()
        cols, rows = self.reader.rows(name) if name else ([], [])
        self.grid.setSortingEnabled(False)
        self.grid.clear()
        self.grid.setColumnCount(len(cols))
        self.grid.setHorizontalHeaderLabels(cols)
        self.grid.setRowCount(len(rows))
        for i, row in enumerate(rows):
            for j, v in enumerate(row):
                text = _fmt(cols[j], v)
                it = QtWidgets.QTableWidgetItem(text)
                if isinstance(v, (int, float)) and not _is_time(cols[j]):
                    it.setData(QtCore.Qt.DisplayRole, v)
                self.grid.setItem(i, j, it)
        self.grid.setSortingEnabled(True)
        self.grid.resizeColumnsToContents()
        for j in range(self.grid.columnCount()):
            self.grid.setColumnWidth(j, min(self.grid.columnWidth(j), 320))
        self._cols, self._rows = cols, rows
        self._apply_filter(self.filter.text())

    def _apply_filter(self, text):
        q = text.strip().lower()
        shown = 0
        for i in range(self.grid.rowCount()):
            hit = not q or any(q in (self.grid.item(i, j).text().lower() if self.grid.item(i, j) else '')
                               for j in range(self.grid.columnCount()))
            self.grid.setRowHidden(i, not hit)
            shown += hit
        self.row_lbl.setText(f'{shown} / {self.grid.rowCount()}행 (최신 500행까지)')

    def _export(self):
        name = self.table_box.currentData()
        if not name:
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, 'CSV 저장', f'{name}.csv', 'CSV (*.csv)')
        if path:
            with open(path, 'w', newline='', encoding='utf-8-sig') as f:
                w = csv.writer(f)
                w.writerow(self._cols)
                w.writerows(self._rows)


def _is_time(col):
    return col == 'ts' or col.endswith('_at')


def _fmt(col, v):
    if v is None:
        return ''
    if _is_time(col) and isinstance(v, (int, float)) and v > 1e9:
        return time.strftime('%m-%d %H:%M:%S', time.localtime(v))
    if isinstance(v, float):
        return f'{v:.2f}'
    return str(v)
