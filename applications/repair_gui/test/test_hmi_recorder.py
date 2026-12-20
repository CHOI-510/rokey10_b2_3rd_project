import os
from pathlib import Path
import sys

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PyQt5 import QtCore, QtWidgets  # noqa: E402
from repair_gui.hmi_recorder import HmiVideoRecorder, hmi_video_filename, should_capture_frame  # noqa: E402


def test_hmi_filename_and_sim_time_sampling():
    assert hmi_video_filename('01', '리프트1 차량 입고') == '01_리프트1_차량_입고_HMI.mp4'
    do0, mark0 = should_capture_frame(None, 10.0, 15.0)
    assert do0 is True and mark0 == 10.0
    do1, mark1 = should_capture_frame(mark0, 10.02, 15.0)
    assert do1 is False and mark1 == 10.0
    do2, mark2 = should_capture_frame(mark0, 10.07, 15.0)
    assert do2 is True and abs(mark2 - (10.0 + 1.0 / 15.0)) < 1e-6


def test_hmi_recorder_saves_on_success_and_deletes_on_discard(tmp_path):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    win = QtWidgets.QMainWindow()
    win.setFixedSize(320, 180)
    lbl = QtWidgets.QLabel('HMI Test', win)
    lbl.setGeometry(20, 20, 120, 40)
    win.show()
    app.processEvents()

    sim_clock = [1.0]
    rec = HmiVideoRecorder(win, lambda: sim_clock[0], video_fps=15.0, resolution=(320, 180))
    rec.overlay.cursor_pos = QtCore.QPointF(60.0, 40.0)
    rec.overlay.hover_widget = lbl
    rec.overlay.ripples.append((QtCore.QPointF(60.0, 40.0), 1.0))
    rec.overlay.caption = ('관리자 조작 테스트', 2.5)

    # Save path
    target = rec.start(tmp_path, '01', '테스트')
    for k in range(5):
        sim_clock[0] = 1.0 + k * 0.1
        rec.tick()
    ok, saved, frames = rec.finish(save=True)
    assert ok and frames == 5 and Path(saved) == target and target.exists() and target.stat().st_size > 0

    # Discard path preserves partial file without index prefix and never writes 02_ final target
    target_fail = rec.start(tmp_path, '02', '실패보존')
    sim_clock[0] = 2.0
    rec.tick()
    ok2, saved2, _ = rec.finish(save=False)
    assert not ok2 and not target_fail.exists()
    assert Path(saved2).exists() and Path(saved2).name.startswith('미완료_실패보존_HMI_')
    assert not list(tmp_path.glob('.__*'))
    win.close()
