"""관리자 GUI 크기 배율 (한 곳에서만 정의).

코드와 스타일에는 기준 크기(px)를 쓰고 화면에 그릴 때 px() · css() 로 키운다.
배율 = BASE × 화면 크기 비율(1920×1080 = 1) × 환경변수 REPAIR_GUI_SCALE(기본 1) · 1 아래로는 줄이지 않는다.
"""
import os
import re
import tempfile

BASE = 1.35                     # 1920×1080 에서 본문 13 → 18 px
REF_W, REF_H = 1920, 1080
_k = BASE
_icons = None                   # 임시 폴더 (프로그램이 끝나면 지워진다)


def factor(width, height, user='') -> float:
    """화면 크기(px) · 사용자 배율 → 배율. 잘못된 사용자 값은 무시한다."""
    try:
        u = float(user or 1)
    except ValueError:
        u = 1.0
    if not 0.5 <= u <= 3:
        u = 1.0
    return max(1.0, BASE * min(width / REF_W, height / REF_H) * u)


def setup(width, height):
    global _k
    _k = factor(width, height, os.environ.get('REPAIR_GUI_SCALE', ''))
    return _k


def px(n) -> int:
    return round(n * _k)


def css(text: str) -> str:
    """스타일 문자열의 N px 를 배율만큼 키운다. 1 ~ 2 px 선 굵기는 그대로 둔다."""
    return re.sub(r'(?<![\w.#-])(\d+)px', lambda m: m[0] if int(m[1]) <= 2 else f'{px(int(m[1]))}px', text)


def icon(name: str, color: str) -> str:
    """'down'(드롭다운 화살표) · 'check'(체크 표시) PNG 경로. 배율에 맞춰 그려 스타일시트 image:url() 에 쓴다."""
    from PyQt5 import QtCore, QtGui
    global _icons
    if _icons is None:
        _icons = tempfile.TemporaryDirectory(prefix='repair_gui_')
    pts = {'down': ((.18, .36), (.5, .68), (.82, .36)), 'check': ((.2, .52), (.42, .74), (.8, .28))}[name]
    s = px(14)
    img = QtGui.QImage(s, s, QtGui.QImage.Format_ARGB32_Premultiplied)
    img.fill(QtCore.Qt.transparent)
    p = QtGui.QPainter(img)
    p.setRenderHint(QtGui.QPainter.Antialiasing)
    p.setPen(QtGui.QPen(QtGui.QColor(color), s * .14, QtCore.Qt.SolidLine, QtCore.Qt.RoundCap, QtCore.Qt.RoundJoin))
    p.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(x * s, y * s) for x, y in pts]))
    p.end()
    path = os.path.join(_icons.name, f'{name}.png')
    img.save(path)
    return path.replace(os.sep, '/')
