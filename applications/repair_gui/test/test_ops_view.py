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


def test_camera_plan_covers_three_robots_and_turns_off_idle():
    robots = [NS(robot_id='robot1', camera='nav_cam'), NS(robot_id='robot2', camera='wrist_cam'),
              NS(robot_id='robot3', camera=''), NS(robot_id='robot4', camera='nav_cam')]
    assert v.camera_plan(robots) == {'robot1': '/robot1/nav_cam/rgb', 'robot2': '/robot2/wrist_cam/rgb', 'robot3': ''}
    assert v.camera_plan([]) == {'robot1': '', 'robot2': '', 'robot3': ''}   # 상태 전이면 전부 꺼짐


def test_event_log_accumulates_beyond_status_window_without_duplicates():
    log = v.EventLog(maxlen=3)
    e = [NS(stamp=float(i), level='info', robot_id='', task_id='', message=f'm{i}', category='') for i in range(5)]
    assert log.add(e[:2]) == 2 and log.add(e[:3]) == 1                # 겹치는 창 → 새것만
    assert log.add(e[2:]) == 2 and [x.message for x in log.rows] == ['m2', 'm3', 'm4']   # 최대 개수 유지
    assert log.add([e[0]]) == 1                                         # 밀려난 건 다시 들어올 수 있음


def test_event_text_search_matches_message_or_task():
    events = [NS(level='info', robot_id='r', category='', message='booking 확정', task_id='T1'),
              NS(level='info', robot_id='r', category='', message='교통 대기', task_id='T2')]
    assert [e.task_id for e in v.filter_events(events, text='BOOKING')] == ['T1']
    assert [e.task_id for e in v.filter_events(events, text='t2')] == ['T2']
