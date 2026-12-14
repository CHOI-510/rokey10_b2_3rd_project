"""Opt-in D10 controller for a dedicated Fake RMF fleet.

The transport supplies send/response/status and booking_state (RMF task API), and its action
callback calls deliver with the current booking and the action description.
Drive tick and deliver from the same event loop.
"""
import math
from queue import SimpleQueue
import threading
import time
import uuid

from repair_interfaces.msg import TaskState

from .equipment import EquipmentManager

CATEGORY = 'fake_equipment'
TERMINAL = {'completed', 'failed', 'canceled', 'killed'}


class FakeEquipmentClient:
    def __init__(self, outcome, delay, timeout):
        self.outcome, self.delay, self.timeout = outcome, delay, timeout
        self.stopped = threading.Event()
        self.unknown = False
        self.starts = 0

    def ready(self):
        return self.outcome != 'offline'

    def begin(self):
        self.stopped.clear()
        self.unknown = False

    def cancel(self):
        self.stopped.set()

    def send(self, op, target, on_phase):
        self.starts += 1
        on_phase('IN_PROGRESS')
        wait = self.timeout if self.outcome == 'missing' else min(self.delay, self.timeout)
        if self.stopped.wait(wait):
            return False, 'FAKE_CANCELED'
        if self.outcome == 'missing' or self.delay >= self.timeout:
            self.unknown = True
            return False, 'TIMEOUT'
        if self.outcome == 'failure':
            return False, 'FAKE_FAILED'
        return True, 'COMPLETE'


class FakeEquipmentExecutor:
    """One task per fixture run. RMF and equipment terminals are independent."""

    def __init__(self, node, io, config, *, fleet, authorized_robots, outcome='success', delay=0.05, timeout=1.0, rmf_timeout=20.0):
        if outcome not in {'success', 'failure', 'offline', 'missing'}:
            raise ValueError('invalid Fake outcome')
        if not (0 <= delay < math.inf and 0 < timeout < math.inf and 0 < rmf_timeout < math.inf):
            raise ValueError('invalid Fake timing')
        self.node, self.io, self.rmf_timeout = node, io, rmf_timeout
        self.fleet = fleet
        self.authorized_robots = frozenset(authorized_robots)
        if not self.fleet or not self.authorized_robots or '' in self.authorized_robots:
            raise ValueError('a Fake fleet and equipment-authorized robot IDs are required')
        self.clients = {eid: FakeEquipmentClient(outcome, delay, timeout)
                        for eid in config['equipment']}
        self.manager = EquipmentManager(node, config, self.clients.__getitem__)
        self.task = self.booking = self.request = self.command = None
        self.execution = None
        self.result = self.stop_reason = None
        self.results = SimpleQueue()
        self.deadline = None
        self.rmf_unconfirmed = False
        self.cancel_sent = False

    def submit(self, workplace, equipment_id, operation, target=''):
        if self.task is not None:
            raise RuntimeError('this fixture already owns a task')
        if workplace not in self.node.tasks.locs['workplaces']:
            raise ValueError('unknown workplace')
        equipment = self.manager.items.get(equipment_id)
        if equipment is None or operation not in equipment.ops:
            raise ValueError('unsupported equipment command')
        targets = equipment.ops[operation]
        if (targets and target not in targets) or (not targets and target):
            raise ValueError('invalid equipment target')
        task = self.node.tasks.create([], workplace, [])
        try:
            self.node.db.task_created(task, task.seq)
        except Exception:
            self.node.tasks.discard(task.id)
            raise
        self.task = task
        self.command = (equipment_id, operation, target)
        self.request = f'd10-{uuid.uuid4()}'
        self.description = {'owner': self.request, 'task_id': task.id}
        self.deadline = time.monotonic() + self.rmf_timeout
        self.io.send({
            'type': 'dispatch_task_request',
            'request': {'fleet_name': self.fleet, 'category': 'compose', 'description': {
                'category': CATEGORY, 'phases': [{'activity': {
                    'category': 'perform_action', 'description': {
                        'category': CATEGORY, 'description': self.description,
                        'unix_millis_action_duration_estimate': 1000,
                        'use_tool_sink': False,
                    },
                }}],
            }},
        }, self.request)
        return task

    def deliver(self, booking, category, description, execution, *, robot_id=''):
        """Return False for premature, foreign, replayed or stopped deliveries."""
        if (not self.booking or booking != self.booking or category != CATEGORY
                or description != self.description or self.execution is not None
                or self.stop_reason or self.task.finished() or self.task.cancel_event.is_set()
                or time.monotonic() >= self.deadline or robot_id not in self.authorized_robots
                or not execution.okay()):
            return False
        # The callback supplies a claimed identity. Authorize only against the
        # current RMF relay snapshot for the exact booking accepted at submit.
        if self.io.booking_state(booking) != ('underway', self.fleet, robot_id):
            return False
        self.execution = execution
        self.task.robot_ids.append(robot_id)
        accepted, reason = self.manager.command(*self.command, on_result=self.results.put)
        if not accepted:
            client = self.clients[self.command[0]]
            self.result = ('OFFLINE' if not client.ready() else 'FAILED', reason)
            self._stop_rmf()
        return True

    def cancel(self):
        if self.task and not self.task.finished() and self.stop_reason is None:
            self.stop_reason = 'CANCELED'
            self._stop_equipment()
            self._stop_rmf()

    def _stop_equipment(self):
        if self.execution is not None and self.result is None:
            self.clients[self.command[0]].cancel()

    def _stop_rmf(self):
        if self.booking and not self.cancel_sent:
            self.io.send({'type': 'cancel_task_request', 'task_id': self.booking})
            self.cancel_sent = True

    def tick(self):
        if self.task is None or self.task.finished():
            return
        if self.task.cancel_event.is_set():
            self.cancel()
        if not self.booking:
            reply = self.io.response(self.request)
            if reply is not None:
                self.booking = (reply.get('state') or {}).get('booking', {}).get('id') if reply.get('success') else None
                if not self.booking:
                    self._finish('FAILED', 'RMF_REJECTED', reply.get('errors', 'missing booking'))
                    return
                self.task.step = 'RMF_ACCEPTED'
                if self.stop_reason:
                    self._stop_rmf()
        status = self.io.status(self.booking) if self.booking else ''
        if status in TERMINAL and status != 'completed':
            self._stop_equipment()
        if time.monotonic() >= self.deadline and status not in TERMINAL:
            self.stop_reason = self.stop_reason or 'TIMEOUT'
            self.rmf_unconfirmed = True
            self._stop_equipment()
            self._stop_rmf()
        if self.execution is not None and self.result is None:
            equipment = self.manager.items[self.command[0]]
            if equipment.phase == 'IN_PROGRESS':
                self.task.state, self.task.step = TaskState.WORKING, 'IN_PROGRESS'
            if not self.results.empty():
                ok, message = self.results.get_nowait()
                self.result = ('COMPLETE' if ok else
                               message if message in {'TIMEOUT', 'FAKE_CANCELED'} else 'FAILED', message)
                if ok and not self.stop_reason and status not in TERMINAL and self.execution.okay():
                    self.execution.finished()
                elif not ok:
                    self._stop_rmf()
        if self.execution is not None and self.result is None:
            return
        if status not in TERMINAL and not self.rmf_unconfirmed:
            return
        outcome, message = self.result or ('FAILED', 'equipment action was never delivered')
        if self.stop_reason:
            outcome = self.stop_reason
        elif status in {'canceled', 'killed'} and not self.cancel_sent:
            outcome = 'CANCELED'
        elif outcome == 'COMPLETE' and status != 'completed':
            outcome = 'FAILED'
        state = {'COMPLETE': 'SUCCESS', 'CANCELED': 'CANCELED'}.get(outcome, 'FAILED')
        self._finish(state, outcome, message, status)

    def _finish(self, state, outcome, message, rmf_status=''):
        if self.node.db.task_finished(
                self.task, state, f'{outcome}; booking={self.booking}; rmf={rmf_status}; {message}'):
            self.task.step = outcome
            self.task.state = getattr(TaskState, state)
