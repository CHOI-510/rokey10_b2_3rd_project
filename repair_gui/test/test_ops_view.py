import sys
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from repair_gui import ops_view as v  # noqa: E402


def ev(level, robot='', cat='', msg=''):
    return NS(level=level, robot_id=robot, category=cat, message=msg)


def test_camera_follows_control_choice_and_unsubscribes_otherwise():
    assert v.camera_topic('robot1', 'nav_cam') == '/robot1/nav_cam/rgb'
    assert v.camera_topic('robot2', 'wrist_cam') == '/robot2/wrist_cam/rgb'
    assert v.camera_topic('robot3', '') == ''                 # 충전 · 대기 → 구독 해제
    assert v.camera_topic('robot4', 'nav_cam') == ''          # 대상 밖


def test_event_filters_level_robot_category_newest_first():
    events = [ev('info', 'robot1', 'control', 'a'), ev('warn', 'robot2', 'rmf', 'b'), ev('error', 'robot1', 'zone', 'c')]
    assert [e.message for e in v.filter_events(events)] == ['c', 'b', 'a']
    assert [e.message for e in v.filter_events(events, level='warn')] == ['c', 'b']
    assert [e.message for e in v.filter_events(events, robot='robot1')] == ['c', 'a']
    assert [e.message for e in v.filter_events(events, category='rmf')] == ['b']


def test_button_state_reads_capabilities():
    caps = v.caps_map([NS(name='feature.assist', enabled=False), NS(name='feature.cleanup', enabled=True)])
    assert v.button_state('feature.assist', caps)[0] is False
    assert v.button_state('feature.cleanup', caps) == (True, '')
    assert v.button_state('', caps) == (True, '')
