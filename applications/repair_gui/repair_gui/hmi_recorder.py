"""관리자 HMI 화면 시뮬레이션 시간(1.0x sim_time) 동기화 녹화기 및 조작 드라이버.

- Isaac Sim 의 SimVideoRecorder 와 동일한 sim_time 샘플링(기본 15.0 fps)으로
  탑뷰 · 로봇 팔로우뷰와 1:1 재생 속도가 일치하는 *_HMI.mp4 를 생성한다.
- X11 창 가림(Isaac Sim GUI 등)의 영향을 받지 않도록 QWidget.render() 로 오프스크린 렌더링하며,
  실제 Qt 위젯으로 이동해 클릭하는 관리자 커서 · 호버 강조 · 클릭 파동 애니메이션을 합성한다.
- 검증 실패(stop_discard) 시 임시 녹화 파일을 즉시 삭제한다.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import time

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
from std_msgs.msg import String


HMI_VIEW_LABEL = 'HMI'
HMI_RESOLUTION = (1600, 900)


def hmi_video_filename(index: str, description: str, ext: str = '.mp4') -> str:
    idx = str(index).strip()
    desc = str(description).strip().replace('/', '_').replace(' ', '_')
    return f'{idx}_{desc}_{HMI_VIEW_LABEL}{ext}'


def should_capture_frame(
    last_write_sim: float | None,
    sim_time: float,
    video_fps: float,
) -> tuple[bool, float]:
    """Sample frames strictly by simulation time so playback matches 1.0x real robot speed."""
    interval = 1.0 / max(1.0, float(video_fps))
    if last_write_sim is None or sim_time < last_write_sim:
        return True, float(sim_time)
    elapsed = sim_time - last_write_sim
    if elapsed < interval - 1e-6:
        return False, last_write_sim
    next_mark = float(sim_time) if elapsed >= 2.0 * interval else last_write_sim + interval
    return True, next_mark


def _ease_in_out(t: float) -> float:
    t = min(max(float(t), 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


class HmiOverlayState:
    """커서 위치 · 호버 대상 위젯 · 클릭 파동 상태."""

    def __init__(self):
        self.cursor_pos = QtCore.QPointF(800.0, 450.0)
        self.cursor_visible = True
        self.hover_widget: QtWidgets.QWidget | None = None
        self.ripples: list[tuple[QtCore.QPointF, float]] = []   # (pos, start_time_s)
        self.caption: tuple[str, float] | None = None           # (text, expire_time_s)


class HmiVideoRecorder:
    """QMainWindow 오프스크린 렌더링 + 커서 오버레이 + sim_time 동기화 MP4 저장."""

    def __init__(self, window: QtWidgets.QMainWindow, clock_fn, *, video_fps: float = 15.0,
                 resolution: tuple[int, int] = HMI_RESOLUTION):
        import cv2

        self._cv2 = cv2
        self._win = window
        self._clock_fn = clock_fn
        self._fps = float(video_fps)
        self._res = (int(resolution[0]), int(resolution[1]))
        self.overlay = HmiOverlayState()
        self._active: dict | None = None

    @property
    def is_recording(self) -> bool:
        return self._active is not None

    def current_time_s(self) -> float:
        sim_t = self._clock_fn()
        if sim_t is not None and sim_t > 0.0:
            return float(sim_t)
        return time.monotonic()

    def start(self, out_dir: str | Path, index: str, label: str, cmd_id: str = '') -> Path:
        if self._active is not None:
            self.finish(save=False)
        out_path = Path(out_dir)
        out_path.mkdir(parents=True, exist_ok=True)
        final_name = hmi_video_filename(index, label, '.mp4')
        final_path = out_path / final_name
        tmp_path = out_path / f'.__rec_{os.getpid()}_{final_name}'
        if tmp_path.exists():
            tmp_path.unlink()
        fourcc = self._cv2.VideoWriter_fourcc(*'mp4v')
        writer = self._cv2.VideoWriter(str(tmp_path), fourcc, self._fps, self._res)
        if not writer.isOpened():
            raise RuntimeError(f'HMI VideoWriter failed to open {tmp_path}')
        self._active = {
            'id': cmd_id,
            'index': str(index),
            'label': str(label),
            'writer': writer,
            'tmp_path': tmp_path,
            'final_path': final_path,
            'last_sim_write': None,
            'frames': 0,
        }
        return final_path

    def finish(self, *, save: bool) -> tuple[bool, str, int]:
        if self._active is None:
            return False, '', 0
        st = self._active
        self._active = None
        writer = st['writer']
        tmp_path: Path = st['tmp_path']
        final_path: Path = st['final_path']
        frames = int(st['frames'])
        try:
            writer.release()
        except Exception:
            pass
        saved_path = ''
        if tmp_path.exists():
            if save and frames > 0:
                if final_path.exists():
                    final_path.unlink()
                os.replace(tmp_path, final_path)
                saved_path = str(final_path)
            elif frames > 0:
                desc = str(st['label']).strip().replace('/', '_').replace(' ', '_')
                partial_path = final_path.parent / f'미완료_{desc}_HMI_{int(time.time())}.mp4'
                os.replace(tmp_path, partial_path)
                saved_path = str(partial_path)
            else:
                tmp_path.unlink(missing_ok=True)
        return bool(save and saved_path), saved_path, frames

    def render_frame_bgr(self) -> np.ndarray:
        """MainWindow 를 지정 해상도 QImage 로 오프스크린 렌더링하고 관리자 커서/클릭 효과를 합성한다."""
        w, h = self._res
        win_sz = self._win.size()
        ww, wh = max(1, win_sz.width()), max(1, win_sz.height())
        raw = QtGui.QImage(ww, wh, QtGui.QImage.Format_RGB888)
        raw.fill(QtGui.QColor('#eef2f6'))
        self._win.render(raw)

        now_s = self.current_time_s()
        p = QtGui.QPainter(raw)
        p.setRenderHint(QtGui.QPainter.Antialiasing)

        # 1. 호버 위젯 하이라이트 테두리
        hw = self.overlay.hover_widget
        if hw is not None and hw.isVisible():
            tl = hw.mapTo(self._win, QtCore.QPoint(0, 0))
            r = QtCore.QRectF(tl.x() - 2, tl.y() - 2, hw.width() + 4, hw.height() + 4)
            p.setPen(QtGui.QPen(QtGui.QColor(37, 99, 235, 220), 2.5))
            p.setBrush(QtGui.QColor(37, 99, 235, 24))
            p.drawRoundedRect(r, 7, 7)

        # 2. 클릭 파동(Ripple) 애니메이션
        alive_ripples = []
        for pos, t0 in self.overlay.ripples:
            dt = now_s - t0
            if 0.0 <= dt <= 0.50:
                prog = dt / 0.50
                rad = 6.0 + 28.0 * prog
                alpha = int(220 * (1.0 - prog))
                p.setPen(QtGui.QPen(QtGui.QColor(37, 99, 235, alpha), 2.8))
                p.setBrush(QtGui.QColor(59, 130, 246, int(65 * (1.0 - prog))))
                p.drawEllipse(pos, rad, rad)
                alive_ripples.append((pos, t0))
        self.overlay.ripples = alive_ripples

        # 3. 조작 안내 토스트 캡션 (하단 중앙)
        if self.overlay.caption is not None:
            cap_txt, exp_s = self.overlay.caption
            if now_s <= exp_s:
                f = QtGui.QFont(self._win.font())
                f.setPixelSize(14)
                f.setBold(True)
                p.setFont(f)
                fm = p.fontMetrics()
                tw = fm.horizontalAdvance(cap_txt) + 32
                th = 34
                box = QtCore.QRectF((ww - tw) / 2, wh - th - 36, tw, th)
                p.setPen(QtGui.QPen(QtGui.QColor('#3b82f6'), 1.5))
                p.setBrush(QtGui.QColor(15, 23, 42, 225))
                p.drawRoundedRect(box, 17, 17)
                p.setPen(QtGui.QColor('#ffffff'))
                p.drawText(box, QtCore.Qt.AlignCenter, cap_txt)
            else:
                self.overlay.caption = None

        # 4. 벡터 마우스 포인터 커서
        if self.overlay.cursor_visible:
            _draw_cursor(p, self.overlay.cursor_pos)

        p.end()

        if (ww, wh) != (w, h):
            raw = raw.scaled(w, h, QtCore.Qt.IgnoreAspectRatio, QtCore.Qt.SmoothTransformation)

        ptr = raw.bits()
        ptr.setsize(raw.height() * raw.bytesPerLine())
        arr = np.frombuffer(ptr, dtype=np.uint8).reshape((raw.height(), raw.bytesPerLine()))
        rgb = arr[:, :w * 3].reshape((h, w, 3))
        return self._cv2.cvtColor(rgb, self._cv2.COLOR_RGB2BGR)

    def tick(self):
        if self._active is None:
            return
        now_s = self.current_time_s()
        do_write, next_mark = should_capture_frame(self._active['last_sim_write'], now_s, self._fps)
        if not do_write:
            return
        self._active['last_sim_write'] = next_mark
        bgr = self.render_frame_bgr()
        self._active['writer'].write(bgr)
        self._active['frames'] += 1


def _draw_cursor(p: QtGui.QPainter, pos: QtCore.QPointF):
    x, y = pos.x(), pos.y()
    arrow = QtGui.QPolygonF([
        QtCore.QPointF(x, y),
        QtCore.QPointF(x, y + 21),
        QtCore.QPointF(x + 5.5, y + 16.2),
        QtCore.QPointF(x + 9.5, y + 24.5),
        QtCore.QPointF(x + 12.8, y + 23.0),
        QtCore.QPointF(x + 8.8, y + 14.8),
        QtCore.QPointF(x + 15.2, y + 14.8),
    ])
    # 그림자
    shadow = arrow.translated(1.6, 2.0)
    p.setPen(QtCore.Qt.NoPen)
    p.setBrush(QtGui.QColor(15, 23, 42, 95))
    p.drawPolygon(shadow)
    # 본체
    p.setPen(QtGui.QPen(QtGui.QColor('#0f172a'), 1.6, QtCore.Qt.SolidLine, QtCore.Qt.RoundCap, QtCore.Qt.RoundJoin))
    p.setBrush(QtGui.QColor('#ffffff'))
    p.drawPolygon(arrow)


class HmiOperatorDriver(QtCore.QObject):
    """ROS /hmi/record_cmd 명령을 받아 녹화 및 실제 관리자 UI 클릭 시퀀스를 수행한다."""

    _cmd_signal = QtCore.pyqtSignal(dict)

    def __init__(self, node, window, recorder: HmiVideoRecorder):
        super().__init__(window)
        self._node = node
        self._win = window
        self._rec = recorder
        self._ack_pub = node.create_publisher(String, '/hmi/record_ack', 10)
        node.create_subscription(String, '/hmi/record_cmd', self._on_ros_cmd, 10)
        self._cmd_signal.connect(self._handle_cmd_on_ui_thread)

        self._task_queue: list[dict] = []
        self._active_seq: dict | None = None

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._on_tick)
        self._timer.start(25)

    def _on_ros_cmd(self, msg: String):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict) and data.get('cmd'):
                self._cmd_signal.emit(data)
        except Exception:
            pass

    def _publish_ack(self, payload: dict):
        self._ack_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _handle_cmd_on_ui_thread(self, cmd: dict):
        kind = cmd.get('cmd')
        cid = str(cmd.get('id', ''))
        if kind == 'start':
            try:
                out = self._rec.start(cmd['out_dir'], str(cmd.get('index', '00')), str(cmd.get('label', 'hmi')), cid)
                self._publish_ack({'cmd': 'start', 'id': cid, 'ok': True, 'file': str(out)})
            except Exception as exc:
                self._publish_ack({'cmd': 'start', 'id': cid, 'ok': False, 'error': str(exc)})
        elif kind in ('stop_save', 'stop_discard'):
            ok, saved, frames = self._rec.finish(save=(kind == 'stop_save'))
            self._publish_ack({'cmd': kind, 'id': cid, 'ok': ok if kind == 'stop_save' else True,
                               'file': saved, 'frames': frames})
        elif kind == 'operate':
            self._task_queue.append({'id': cid, 'steps': list(cmd.get('steps') or [])})

    def _resolve_step_target(self, step: dict) -> tuple[QtWidgets.QWidget | None, str, callable]:
        """step 정의로부터 (클릭할 위젯, 캡션 문구, 실행 콜백) 반환."""
        stype = step.get('type')
        w = self._win
        if stype == 'select_workplace':
            wp = str(step['workplace'])
            btn = w.bay_select_btns.get(wp)
            kor = '리프트 1 (왼쪽)' if wp == 'lift_1' else '리프트 2 (오른쪽)'
            return btn, f'관리자 조작 · 대상 정비구역 [{kor}] 선택', (lambda: btn.click() if btn else w.set_workplace(wp))

        if stype == 'vehicle_cmd':
            veh = str(step['vehicle'])
            op = str(step.get('op', 'enter'))
            target = str(step.get('target', 'lift_1'))
            w.control_tabs.setCurrentIndex(0)
            btn = w.quick_vehicle_btns.get((veh, op, target))
            v_kor = '차량 1' if veh == 'car_1' else '차량 2'
            t_kor = '리프트 1 (왼쪽)' if target == 'lift_1' else ('리프트 2 (오른쪽)' if target == 'lift_2' else target)
            op_kor = '입고' if op == 'enter' else '출고'
            return (btn,
                    f'관리자 조작 · {v_kor} → {t_kor} {op_kor} 지시',
                    (lambda: btn.click() if btn else w.on_equipment(veh, op, target)))

        if stype == 'toggle_item':
            item = str(step['item'])
            checked = bool(step.get('checked', True))
            robot = str(step.get('robot', '') or '')
            w.control_tabs.setCurrentIndex(0)
            iw = w.item_widgets.get(item) or {}
            chk = iw.get('chk')
            rob = iw.get('rob')
            if rob is not None and robot:
                idx = rob.findText(robot)
                if idx >= 0:
                    rob.setCurrentIndex(idx)
            elif rob is not None and 'robot' in step and not robot:
                rob.setCurrentIndex(0)
            item_name = (w.locs['items'].get(item) or {}).get('name', item)
            r_txt = f' ({robot})' if robot else ''
            return (chk,
                    f'관리자 조작 · [{item_name}]{r_txt} 품목 선택',
                    (lambda: chk.setChecked(checked) if chk else None))

        if stype == 'set_item_qty':
            item = str(step['item'])
            qty_val = int(step.get('qty', 1))
            robot = str(step.get('robot', '') or '')
            w.control_tabs.setCurrentIndex(0)
            iw = w.item_widgets.get(item) or {}
            plus_btn = iw.get('plus') or iw.get('qty') or iw.get('chk')
            qty_spin = iw.get('qty')
            rob = iw.get('rob')
            if rob is not None and robot:
                idx = rob.findText(robot)
                if idx >= 0:
                    rob.setCurrentIndex(idx)
            item_name = (w.locs['items'].get(item) or {}).get('name', item)
            return (plus_btn,
                    f'관리자 조작 · [{item_name}] 수량 {qty_val}개 지정',
                    (lambda: qty_spin.setValue(qty_val) if qty_spin is not None else None))

        if stype == 'click_request':
            w.control_tabs.setCurrentIndex(0)
            btn = w.request_btn
            return btn, '관리자 조작 · 선택 부품 공급 작업 요청 전송', (lambda: btn.click())

        if stype == 'click_ops':
            cmd_name = str(step['command'])
            w.control_tabs.setCurrentIndex(0)
            btn = w.ops_btn_by_key.get(cmd_name)
            labels = {
                'CLEANUP': '선택 정비구역 정리 · 공구 회수(CLEANUP) 지시',
                'front_bumper': '2대 협동 앞 범퍼 공급 요청 전송',
                'WAIT': '작업장 대기 명령 전송',
                'RETURN_HOME': '충전소 복귀 명령 전송',
            }
            return btn, f'관리자 조작 · {labels.get(cmd_name, cmd_name)}', (lambda: btn.click() if btn else None)

        return None, '', (lambda: None)

    def _on_tick(self):
        now_s = self._rec.current_time_s()

        # UI 조작 애니메이션 상태머신 진행
        if self._active_seq is None and self._task_queue:
            job = self._task_queue.pop(0)
            self._active_seq = {'id': job['id'], 'steps': list(job['steps']), 'phase': 'next_step'}

        if self._active_seq is not None:
            seq = self._active_seq
            phase = seq['phase']
            if phase == 'next_step':
                if not seq['steps']:
                    done_id = seq['id']
                    self._active_seq = None
                    self._rec.overlay.hover_widget = None
                    self._publish_ack({'cmd': 'operate', 'id': done_id, 'ok': True})
                else:
                    step = seq['steps'].pop(0)
                    if step.get('type') == 'wait_sim':
                        seq['phase'] = 'pause'
                        seq['until'] = now_s + float(step.get('duration_s', 0.5))
                    else:
                        self._win.refresh()
                        QtWidgets.QApplication.processEvents()
                        wdg, caption, action_fn = self._resolve_step_target(step)
                        seq['widget'] = wdg
                        seq['caption'] = caption
                        seq['action_fn'] = action_fn
                        seq['start_pos'] = QtCore.QPointF(self._rec.overlay.cursor_pos)
                        if wdg is not None:
                            QtWidgets.QApplication.processEvents()
                            center = wdg.mapTo(self._win, wdg.rect().center())
                            seq['end_pos'] = QtCore.QPointF(float(center.x()), float(center.y()))
                        else:
                            seq['end_pos'] = QtCore.QPointF(self._rec.overlay.cursor_pos)
                        seq['t0'] = now_s
                        seq['glide_s'] = float(step.get('glide_s', 0.55))
                        seq['hover_s'] = float(step.get('hover_s', 0.18))
                        seq['after_s'] = float(step.get('after_s', 0.25))
                        self._rec.overlay.hover_widget = None
                        seq['phase'] = 'glide'

            elif phase == 'glide':
                dur = max(0.05, seq['glide_s'])
                u = _ease_in_out((now_s - seq['t0']) / dur)
                p0, p1 = seq['start_pos'], seq['end_pos']
                self._rec.overlay.cursor_pos = QtCore.QPointF(
                    p0.x() + (p1.x() - p0.x()) * u,
                    p0.y() + (p1.y() - p0.y()) * u,
                )
                if now_s - seq['t0'] >= dur:
                    self._rec.overlay.cursor_pos = p1
                    self._rec.overlay.hover_widget = seq.get('widget')
                    seq['until'] = now_s + seq['hover_s']
                    seq['phase'] = 'hover'

            elif phase == 'hover':
                if now_s >= seq['until']:
                    pos = QtCore.QPointF(self._rec.overlay.cursor_pos)
                    self._rec.overlay.ripples.append((pos, now_s))
                    if seq.get('caption'):
                        self._rec.overlay.caption = (seq['caption'], now_s + 1.8)
                    try:
                        seq['action_fn']()
                    except Exception as exc:
                        self._publish_ack({'cmd': 'operate', 'id': seq['id'], 'ok': False, 'error': str(exc)})
                        self._active_seq = None
                        return
                    self._win.refresh()
                    seq['until'] = now_s + seq['after_s']
                    seq['phase'] = 'pause'

            elif phase == 'pause':
                if now_s >= seq['until']:
                    self._rec.overlay.hover_widget = None
                    seq['phase'] = 'next_step'

        # 녹화 프레임 캡처
        self._rec.tick()
