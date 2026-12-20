"""CPU unit tests for verification video naming & wall-safe follow camera math."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from video_recorder import (  # noqa: E402
    choose_safe_follow_eye, point_inside_shop, segment_hits_aabb, should_capture_frame, video_filename,
)


def test_video_filename_convention():
    assert video_filename('01', '차량구역정지', '탑뷰') == '01_차량구역정지_탑뷰.mp4'
    assert video_filename('02', '흡착 다중 적재', '흡착') == '02_흡착_다중_적재_흡착.mp4'


def test_sim_time_cadence_yields_realtime_playback():
    # 60 Hz physics (--render-every 1 or 2) -> 15 fps sim-time sampling = 1.0x playback duration
    last = None
    captured = 0
    for step_idx in range(60 * 10):
        if step_idx % 2 != 0:
            continue
        t_sim = step_idx / 60.0
        ok, last = should_capture_frame(last, t_sim, 15.0)
        if ok:
            captured += 1
    assert captured == 150  # 10.0s * 15 fps = 150 frames -> 10.0s playback at 15 fps


def test_follow_cam_never_exits_walls_or_clips_aabb():
    # Wall AABB near x = -7.8 blocking direct west view behind robot1 facing east at stock
    rack_box = (-8.6, -3.0, 0.0, -7.8, 1.5, 3.2)
    # Robot at (-7.1, -1.5) facing east (yaw=0): rear is (-9.5, -1.5) which violates both wall & rack_box!
    eye = choose_safe_follow_eye((-7.1, -1.5, 0.0), None, [rack_box])
    assert point_inside_shop(*eye)
    assert not segment_hits_aabb((-7.1, -1.5, 0.95), eye, rack_box, margin=0.32)

    # Robot near top-left corner (-9.0, 6.0) facing north-east
    corner_eye = choose_safe_follow_eye((-9.0, 6.0, 0.7), None, [])
    assert point_inside_shop(*corner_eye)
