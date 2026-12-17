"""알림 로그: ROS 로그 + DB(events) + 상태판(최근 N개) 에 한 번에 남긴다.

  node.events.info('메시지', robot_id='robot1', task_id='T001')
  node.events.warn(...) / node.events.error(...)
"""
import time
from collections import deque

LEVELS = ('info', 'warn', 'error')


class EventLog:
    def __init__(self, logger, db=None, keep=30):
        self.logger = logger
        self.db = db
        self.recent = deque(maxlen=keep)
        if db is not None:
            for e in db.recent_events(keep):
                self.recent.append(e)

    def _add(self, level, message, robot_id='', task_id='', category=''):
        # rclpy 로거는 '호출하는 줄'마다 심각도가 고정이라 줄을 나눠 부른다 (한 줄에서 바꾸면 ValueError)
        if level == 'error':
            self.logger.error(message)
        elif level == 'warn':
            self.logger.warning(message)
        else:
            self.logger.info(message)
        e = {'ts': time.time(), 'level': level, 'robot_id': robot_id, 'task_id': task_id, 'message': message, 'category': category}
        self.recent.append(e)
        if self.db is not None:
            try:
                self.db.event(level, message, robot_id, task_id, category)
            except Exception as ex:                     # DB 문제로 관제가 멈추면 안 된다
                self.logger.error(f'DB 기록 실패: {ex}')

    def info(self, message, robot_id='', task_id='', category=''):
        self._add('info', message, robot_id, task_id, category)

    def warn(self, message, robot_id='', task_id='', category=''):
        self._add('warn', message, robot_id, task_id, category)

    def error(self, message, robot_id='', task_id='', category=''):
        self._add('error', message, robot_id, task_id, category)
