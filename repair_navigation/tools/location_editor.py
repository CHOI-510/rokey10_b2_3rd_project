#!/usr/bin/env python3
"""Offline PyQt editor for Nav2 map locations."""

import argparse
import copy
import math
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
from datetime import datetime

import yaml
from PyQt5 import QtCore, QtGui, QtWidgets


REPO = Path(__file__).resolve().parents[2]
FIELDS = ('x', 'y', 'yaw')
SHOP_MAP = REPO / 'repair_navigation/maps/shop.yaml'

# Map label anchors from world_layout.yaml, confirmed against the saved team
# environment_setting_robot1_nav_05.usd. These are facility poses, not MoveTo goals.
SHOP_FACILITIES = (
    ('부품 창고', -18.0, 6.0),                 # LargeWarehouse
    ('부품 보관함', -7.0, 10.5),               # PartsRack
    ('부품 이송대', -10.0, 2.5),               # TransferStation
    ('공구 보관함', 1.683466, -10.116982),      # ToolTable
    ('쓰레기통·폐부품 회수 구역', 18.8, 8.0),    # ScrapStorage
    ('정비 구역 1', -2.0, 7.0),                # Station1
    ('정비 구역 2', 9.0, 7.0),                 # Station2
    ('작업대·트레이 1', 1.5, 5.6),             # Tray1
    ('작업대·트레이 2', 12.5, 5.6),            # Tray2
    ('충전소 A', -15.5, -7.7),                 # ChargingArea/Robot1
    ('충전소 B', -12.5, -7.7),                 # ChargingArea/Robot2
    ('충전소 C', -15.5, -10.3),                # ChargingArea/Robot3
    ('충전소 D', -12.5, -10.3),                # ChargingArea/Robot4
)


class MapImage:
    def __init__(self, metadata_path):
        metadata = yaml.safe_load(metadata_path.read_text(encoding='utf-8'))
        self.facilities = SHOP_FACILITIES if metadata_path.resolve() == SHOP_MAP.resolve() else ()
        self.resolution = float(metadata['resolution'])
        self.x, self.y, self.yaw = map(float, metadata['origin'])
        if not all(map(math.isfinite, (self.resolution, self.x, self.y, self.yaw))) or self.resolution <= 0:
            raise ValueError('지도 origin 또는 resolution이 올바르지 않습니다.')
        self.image = QtGui.QImage(str(metadata_path.parent / metadata['image']))
        if self.image.isNull():
            raise ValueError('지도 이미지를 열 수 없습니다.')
        self.c, self.s = math.cos(self.yaw), math.sin(self.yaw)

    def to_map(self, u, v):
        east = u * self.resolution
        north = (self.image.height() - v) * self.resolution
        return self.x + self.c * east - self.s * north, self.y + self.s * east + self.c * north

    def to_image(self, x, y):
        dx, dy = x - self.x, y - self.y
        east = self.c * dx + self.s * dy
        north = -self.s * dx + self.c * dy
        return QtCore.QPointF(east / self.resolution, self.image.height() - north / self.resolution)


def scalars_contain(value, name):
    if isinstance(value, dict):
        return any(scalars_contain(child, name) for child in value.values())
    if isinstance(value, list):
        return any(scalars_contain(child, name) for child in value)
    return value == name


class LocationsFile:
    def __init__(self, path):
        self.path = path
        self.load()

    def load(self):
        self.original = self.path.read_text(encoding='utf-8')
        self.document = yaml.safe_load(self.original)
        self.saved = self.document['locations']
        if not isinstance(self.saved, dict):
            raise ValueError('locations는 YAML 매핑이어야 합니다.')
        self.locations = copy.deepcopy(self.saved)

    @property
    def changed(self):
        return self.saved != self.locations

    def referenced(self, name):
        if any(scalars_contain(entry, name) for key, entry in self.locations.items() if key != name):
            return True
        if any(scalars_contain(value, name) for key, value in self.document.items() if key != 'locations'):
            return True
        return any(
            path.is_file() and scalars_contain(yaml.safe_load(path.read_text(encoding='utf-8')), name)
            for path in (self.path.with_name('robots.yaml'), self.path.with_name('equipment.yaml'))
        )

    def rendered(self):
        # Edit only changed scalars/entries so comments and other sections stay intact.
        source = self.original
        tree = yaml.compose(source)
        section = next(value for key, value in tree.value if key.value == 'locations')
        if not isinstance(section, yaml.MappingNode) or (section.flow_style and section.value):
            raise ValueError('locations는 블록 매핑이어야 합니다.')
        edits = []
        last = section.start_mark.index
        indent = section.start_mark.column
        for key, entry in section.value:
            fields = {k.value: v for k, v in entry.value}
            # A block mapping's end mark may point to the next sibling.
            end = entry.end_mark.index if entry.flow_style else max(v.end_mark.index for v in fields.values())
            tail = source.find('\n', end)
            last = len(source) if tail < 0 else tail + 1
            if key.value not in self.locations:
                edits.append((key.start_mark.index - key.start_mark.column, last, ''))
                continue
            for field in FIELDS:
                before, after = self.saved[key.value][field], self.locations[key.value][field]
                if before != after:
                    node = fields[field]
                    edits.append((node.start_mark.index, node.end_mark.index, repr(float(after))))
        added = {name: entry for name, entry in self.locations.items() if name not in self.saved}
        if added:
            lines = yaml.safe_dump(added, allow_unicode=True, sort_keys=False, default_flow_style=None).splitlines()
            if not section.value:
                block = '\n' + ''.join('  ' + line + '\n' for line in lines)
                edits.append((section.start_mark.index, section.end_mark.index, block.rstrip('\n')))
            else:
                block = ''.join(' ' * indent + line + '\n' for line in lines)
                prefix = '\n' if last and source[last - 1] != '\n' else ''
                edits.append((last, last, prefix + block))
        if not self.locations and section.value:
            key = next(key for key, _ in tree.value if key.value == 'locations')
            edits.append((key.end_mark.index + 1, key.end_mark.index + 1, ' {}'))
        for start, end, value in sorted(edits, reverse=True):
            source = source[:start] + value + source[end:]
        expected = {**self.document, 'locations': self.locations}
        if yaml.safe_load(source) != expected:
            raise ValueError('변경 사항이 기존 YAML 구조와 일치하지 않아 저장을 중단했습니다.')
        return source

    def save(self):
        if self.path.read_text(encoding='utf-8') != self.original:
            raise ValueError('다른 프로그램에서 파일을 수정했습니다. 다시 불러온 뒤 저장하세요.')
        content = self.rendered()
        timestamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        backup = self.path.with_name(f'{self.path.name}.{timestamp}.bak')
        shutil.copy2(self.path, backup)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.path.parent,
                                             prefix=f'.{self.path.name}.', delete=False) as stream:
                temporary = Path(stream.name)
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
            shutil.copymode(self.path, temporary)
            os.replace(temporary, self.path)
        finally:
            if temporary is not None and temporary.exists():
                temporary.unlink()
        self.load()
        return backup


class MapView(QtWidgets.QGraphicsView):
    selected = QtCore.pyqtSignal(QtCore.QPointF)
    heading = QtCore.pyqtSignal(QtCore.QPointF, QtCore.QPointF)

    def __init__(self, image):
        super().__init__()
        self.setScene(QtWidgets.QGraphicsScene(self))
        self.scene().addPixmap(QtGui.QPixmap.fromImage(image))
        self.start = None
        self.start_pixel = None
        self.pan_pixel = None
        self.setTransformationAnchor(self.AnchorUnderMouse)
        self.setRenderHint(QtGui.QPainter.Antialiasing)
        self.setFocusPolicy(QtCore.Qt.StrongFocus)

    def mousePressEvent(self, event):
        if event.button() == QtCore.Qt.MiddleButton:
            self.pan_pixel = event.pos()
            self.viewport().setCursor(QtCore.Qt.ClosedHandCursor)
            event.accept()
            return
        if event.button() == QtCore.Qt.LeftButton:
            point = self.mapToScene(event.pos())
            if self.sceneRect().contains(point):
                self.start, self.start_pixel = point, event.pos()
                self.selected.emit(point)
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self.pan_pixel is not None:
            delta = event.pos() - self.pan_pixel
            self.pan_pixel = event.pos()
            horizontal, vertical = self.horizontalScrollBar(), self.verticalScrollBar()
            horizontal.setValue(horizontal.value() - delta.x())
            vertical.setValue(vertical.value() - delta.y())
            return
        if self.start is not None:
            if (event.pos() - self.start_pixel).manhattanLength() >= 4:
                self.heading.emit(self.start, self.mapToScene(event.pos()))
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == QtCore.Qt.MiddleButton:
            self.pan_pixel = None
            self.viewport().unsetCursor()
            return
        if event.button() == QtCore.Qt.LeftButton:
            if self.start is not None and (event.pos() - self.start_pixel).manhattanLength() >= 4:
                self.heading.emit(self.start, self.mapToScene(event.pos()))
            self.start = self.start_pixel = None
            return
        super().mouseReleaseEvent(event)

    def wheelEvent(self, event):
        factor = 1.25 if event.angleDelta().y() > 0 else .8
        if .15 <= self.transform().m11() * factor <= 15:
            self.scale(factor, factor)


class Editor(QtWidgets.QMainWindow):
    def __init__(self, location_file, map_image, footprint):
        super().__init__()
        self.setWindowTitle('정차 좌표 편집기[*]')
        self.resize(1120, 700)
        self.file, self.map, self.footprint = location_file, map_image, footprint
        self.active = None
        self.overlay = []
        self.view = MapView(self.map.image)
        self.view.setSceneRect(0, 0, self.map.image.width(), self.map.image.height())
        self.view.selected.connect(self.set_point)
        self.view.heading.connect(self.set_heading)
        for name, x, y in self.map.facilities:
            self.add_label(self.map.to_image(x, y), name, facility=True)
        self.list = QtWidgets.QListWidget()
        self.list.currentTextChanged.connect(self.select)
        self.coords = {}
        form = QtWidgets.QFormLayout()
        for field in FIELDS:
            widget = QtWidgets.QDoubleSpinBox()
            widget.setDecimals(6)
            widget.setRange(-math.pi if field == 'yaw' else -1e6, math.pi if field == 'yaw' else 1e6)
            widget.setSingleStep(.01 if field == 'yaw' else .05)
            widget.setKeyboardTracking(True)
            widget.valueChanged.connect(lambda value, key=field: self.edit_pose({key: value}))
            form.addRow(f'{field.upper()} ({"rad" if field == "yaw" else "m"})', widget)
            self.coords[field] = widget
        panel = QtWidgets.QVBoxLayout()
        panel.addWidget(QtWidgets.QLabel('위치 ID'))
        panel.addWidget(self.list)
        panel.addLayout(form)
        for label, callback in (('새 위치', self.add), ('선택 위치 삭제', self.remove),
                                ('파일 다시 불러오기', self.reload), ('백업 후 저장', self.save)):
            button = QtWidgets.QPushButton(label)
            button.clicked.connect(callback)
            panel.addWidget(button)
        help_text = QtWidgets.QLabel('지도 클릭으로 위치 선택\n클릭 후 드래그로 전방 지정\n'
                                     '휠로 확대·축소 · 가운데 버튼 드래그로 이동\n'
                                     '남색 설비 · 주황색 정차 목표 · 청록색 선택')
        panel.addWidget(help_text)
        side = QtWidgets.QWidget()
        side.setLayout(panel)
        layout = QtWidgets.QHBoxLayout()
        layout.addWidget(self.view, 1)
        layout.addWidget(side)
        central = QtWidgets.QWidget()
        central.setLayout(layout)
        self.setCentralWidget(central)
        self.populate()

    def populate(self, selected=None):
        self.list.blockSignals(True)
        self.list.clear()
        names = list(self.file.locations)
        if selected is not None and selected not in names:
            names.append(selected)
        self.list.addItems(names)
        self.list.blockSignals(False)
        self.list.setCurrentRow(names.index(selected) if selected in names else (0 if names else -1))
        self.select(self.list.currentItem().text() if self.list.currentItem() else '')

    def select(self, name):
        self.active = name or None
        value = self.file.locations.get(name)
        for field, widget in self.coords.items():
            widget.setEnabled(self.active is not None)
            with QtCore.QSignalBlocker(widget):
                widget.setValue(value[field] if value else 0.)
        self.redraw()

    def edit_pose(self, values):
        if self.active is None:
            return
        entry = self.file.locations.setdefault(
            self.active, {field: widget.value() for field, widget in self.coords.items()})
        entry.update(values)
        self.redraw()

    def update_controls(self, values):
        for field, value in values.items():
            widget = self.coords[field]
            with QtCore.QSignalBlocker(widget):
                widget.setValue(value)
        self.edit_pose(values)

    def set_point(self, point):
        x, y = self.map.to_map(point.x(), point.y())
        self.update_controls({'x': x, 'y': y})

    def set_heading(self, start, end):
        sx, sy = self.map.to_map(start.x(), start.y())
        ex, ey = self.map.to_map(end.x(), end.y())
        self.update_controls({'yaw': math.atan2(ey - sy, ex - sx)})

    def add_label(self, anchor, caption, *, facility=False, active=False):
        # The item's origin is in map-image coordinates. Only the text and
        # its small offset keep a constant size on the screen as zoom changes.
        badge = QtWidgets.QGraphicsRectItem()
        badge.setPos(anchor)
        badge.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations)
        badge.setZValue(3 if active else 2 if facility else 1)
        badge.setAcceptedMouseButtons(QtCore.Qt.NoButton)
        text = QtWidgets.QGraphicsSimpleTextItem(caption, badge)
        text.setAcceptedMouseButtons(QtCore.Qt.NoButton)
        font = QtGui.QFont()
        font.setPointSize(10 if facility else 8)
        font.setBold(facility or active)
        text.setFont(font)
        w, h = text.boundingRect().width(), text.boundingRect().height()
        x, y = (-w / 2, -h - 7) if facility else (7, 5)
        if anchor.x() + x + w + 5 > self.map.image.width():
            x = -w - 7
        if anchor.y() + y < 0:
            y = 7
        text.setPos(x, y)
        badge.setRect(x - 3, y - 1, w + 6, h + 2)
        badge.setPen(QtGui.QPen(QtCore.Qt.NoPen))
        if facility:
            badge.setBrush(QtGui.QColor('#243b53'))
            text.setBrush(QtGui.QColor('#ffffff'))
        else:
            badge.setBrush(QtGui.QColor(255, 255, 255, 225))
            text.setBrush(QtGui.QColor('#147d92' if active else '#9c400c'))
        self.view.scene().addItem(badge)
        return badge

    def redraw(self):
        for item in self.overlay:
            self.view.scene().removeItem(item)
        self.overlay.clear()
        scene = self.view.scene()
        for name, location in self.file.locations.items():
            x, y = location['x'], location['y']
            point = self.map.to_image(x, y)
            color = QtGui.QColor('#147d92' if name == self.active else '#c65d17')
            pen = QtGui.QPen(color)
            pen.setCosmetic(True)
            self.overlay.append(scene.addEllipse(point.x()-3, point.y()-3, 6, 6, pen, QtGui.QBrush(color)))
            if re.search(r'_park_\d+$', name):
                caption = f'{name} · 작업장 대기 칸'
            elif name.endswith('_wait'):
                caption = f'{name} · 대기 위치'
            else:
                caption = name
            self.overlay.append(self.add_label(point, caption, active=name == self.active))
            if name != self.active:
                continue
            c, s = math.cos(location['yaw']), math.sin(location['yaw'])
            def local_to_image(a, b):
                return self.map.to_image(x + a*c - b*s, y + a*s + b*c)
            polygon = QtGui.QPolygonF([local_to_image(a, b) for a, b in self.footprint])
            self.overlay.append(scene.addPolygon(polygon, pen, QtGui.QBrush(QtGui.QColor(20, 125, 146, 85))))
            arrow_tip = max(a for a, _ in self.footprint) + .25
            self.overlay.append(scene.addLine(QtCore.QLineF(point, local_to_image(arrow_tip, 0)), pen))
            self.overlay.append(scene.addPolygon(QtGui.QPolygonF([
                local_to_image(arrow_tip, 0), local_to_image(arrow_tip-.15, .07),
                local_to_image(arrow_tip-.15, -.07),
            ]), pen, QtGui.QBrush(color)))
        self.setWindowModified(self.file.changed)
        self.statusBar().showMessage('저장할 변경 사항 있음' if self.file.changed else str(self.file.path))

    def add(self):
        name, accepted = QtWidgets.QInputDialog.getText(self, '새 위치', '위치 ID')
        if not accepted:
            return
        name = name.strip()
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]*', name) or name in self.file.locations:
            QtWidgets.QMessageBox.warning(self, '위치 ID', '사용할 수 없거나 이미 존재하는 위치 ID입니다.')
            return
        self.populate(name)
        self.statusBar().showMessage('지도에서 위치를 선택하거나 좌표를 입력하세요.')

    def remove(self):
        if self.active is None:
            return
        if self.file.referenced(self.active):
            QtWidgets.QMessageBox.warning(self, '위치 삭제', '팀 설정에서 참조하는 위치입니다.')
            return
        self.file.locations.pop(self.active, None)
        self.populate()

    def discard_confirmed(self):
        return not self.file.changed or QtWidgets.QMessageBox.question(
            self, '저장하지 않은 변경 사항', '저장하지 않은 변경 사항을 버릴까요?',
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No,
        ) == QtWidgets.QMessageBox.Yes

    def reload(self):
        if self.discard_confirmed():
            try:
                location_file = LocationsFile(self.file.path)
            except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
                QtWidgets.QMessageBox.warning(self, '불러오기 실패', str(error))
            else:
                self.file = location_file
                self.populate()

    def closeEvent(self, event):
        if self.discard_confirmed():
            event.accept()
        else:
            event.ignore()

    def save(self):
        if not self.file.changed:
            return
        try:
            backup = self.file.save()
        except (OSError, ValueError, yaml.YAMLError) as error:
            QtWidgets.QMessageBox.warning(self, '저장 실패', str(error))
            return
        self.redraw()
        self.statusBar().showMessage(f'저장 완료 · 백업 {backup.name}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, default=SHOP_MAP)
    parser.add_argument('--locations', type=Path, default=REPO / 'repair_common/config/locations.yaml')
    args = parser.parse_args()
    app = QtWidgets.QApplication(sys.argv[:1])
    params = yaml.safe_load((REPO / 'repair_navigation/params/nav2_params.yaml').read_text(encoding='utf-8'))
    footprint = yaml.safe_load(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    window = Editor(LocationsFile(args.locations), MapImage(args.map), footprint)
    window.show()
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
