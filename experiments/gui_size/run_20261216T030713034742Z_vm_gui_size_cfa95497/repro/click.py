"""실제 관제(Fake)에 붙은 관리자 GUI 의 버튼을 마우스 이벤트로 누른다. 화면 = 오프스크린 1920×1080 배율."""
import sys, threading, time, rclpy
from PyQt5 import QtCore, QtGui, QtTest, QtWidgets
from rclpy.executors import SingleThreadedExecutor
from repair_gui import ui_scale, worker_gui as g
o = ui_scale.setup; ui_scale.setup = lambda w, h: o(1920, 1080)
rclpy.init(); n = g.GuiNode(); ex = SingleThreadedExecutor(); ex.add_node(n)
threading.Thread(target=g._spin, args=(ex,), daemon=True).start()
app = QtWidgets.QApplication(sys.argv[:1]); app.setFont(QtGui.QFont('Noto Sans CJK KR', 10))
w = g.MainWindow(n); w.resize(1850, 1010); w.show(); bad = 0
def wait(cond, sec):
    t = time.time()
    while time.time() - t < sec:
        app.processEvents(); time.sleep(.02)
        if cond(): return True
    return False
def check(name, ok):
    global bad
    bad += not ok; print('PASS' if ok else 'FAIL', name, flush=True)
def click(tab, text, group=None):
    w.control_tabs.setCurrentIndex(tab); app.processEvents()
    root = w.control_tabs.widget(tab)
    if group: root = next(x for x in root.findChildren(QtWidgets.QGroupBox) if x.title() == group)
    b = next(x for x in root.findChildren(QtWidgets.QPushButton) if x.text() == text)
    vis = b.visibleRegion().boundingRect().size() == b.size()
    QtTest.QTest.mouseClick(b, QtCore.Qt.LeftButton); print(f'  click {group or ""} {text} · {b.width()}x{b.height()}px · 전부 보임={vis}', flush=True)
    return vis
eq = lambda i: next((e for e in n.status.equipment if e.equipment_id == i), None)
bay = lambda i: next(b for b in n.status.bays if b.workplace == i)
check('관제 연결', wait(lambda: n.status is not None and eq('car_1') is not None, 20))
wait(lambda: False, 2)
v = click(1, '범퍼 공급')
check('범퍼 공급 성공', wait(lambda: any(t.state == g.TaskState.SUCCESS and t.items[0].item == 'front_bumper' for t in n.status.tasks if t.items), 60) and v)
v = click(3, '입고', '차량 1'); check('차량 1 움직임', wait(lambda: eq('car_1').state == g.EquipmentState.BUSY, 5) and v)
v = click(3, '정지', '차량 1'); check('차량 1 실패 · 입고 아님', wait(lambda: eq('car_1').state == g.EquipmentState.FAILED and bay('lift_1').state == g.BayState.MOVING, 5) and v)
grp = next(x for x in w.control_tabs.widget(3).findChildren(QtWidgets.QGroupBox) if x.title() == '차량 1')
grp.findChildren(QtWidgets.QComboBox)[2].setCurrentText('parking_1')
v = click(3, '위치 확인', '차량 1'); check('위치 확인 → 공실', wait(lambda: eq('car_1').state == g.EquipmentState.IDLE and bay('lift_1').state == g.BayState.EMPTY, 5) and v)
v = click(3, '입고', '차량 1'); check('다시 입고 → 만실', wait(lambda: bay('lift_1').state == g.BayState.PARKED, 15) and v)
w.item_rows[1][1].setChecked(True); v = click(0, '작업 요청'); check('작업 요청 접수', wait(lambda: any(t.items and t.items[0].item == 'toolbox_B' for t in n.status.tasks), 5) and v)
w.refresh(); app.processEvents(); w.grab().save('/tmp/gm/live.png'); print('실패', bad); sys.stdout.flush(); import os; os._exit(bool(bad))
