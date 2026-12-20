"""작업 요청 → 로봇별 단계 목록 · 작업 상태 보관.

흐름 (locations.yaml 의 scenario.after_deliver)
  stay (원래 설계 · 1차)
    1) 운반: 품목마다 로봇 1대 — 가지러 감 → 인식 · 집기 → 작업장 트레이에 놓기 → 작업장 대기 칸(park)에서 WAITING
    2) 정비: 작업자 작업 · 로봇은 옆에서 대기 (동기화 ①) → GUI 정비 완료
    3) 회수: 같은 로봇이 트레이에서 집기 → 반납 · 폐기 → 충전소 복귀 (동기화 ②)
  return (0.5차 축소판)
    1) 운반 후 바로 충전소 복귀 → 3) 회수는 그때 비어 있는 로봇을 새로 배정
  회수할 게 없는 품목을 나른 로봇은 stay 여도 바로 복귀한다.

단계는 locations.yaml 의 items 정의로 만들어진다 (데이터 기반).
"""
import itertools
import threading
from dataclasses import dataclass, field

from repair_interfaces.msg import ItemRequest, TaskState


@dataclass
class Step:
    kind: str          # move | detect_pick | place | restock | home | park | supply | manip
    target: str = ''   # 장소 이름 또는 품목 ID
    arg: str = ''      # place preset · manip 이면 skill
    loc: str = ''      # manip 이면 ManipTask.location

    def describe(self) -> str:
        return {
            'move': f'{self.target}(으)로 이동',
            'toolbox_batch_pick': f'{self.target} 사선 관측 · 전용 홈 적재',
            'toolbox_batch_return': f'{self.target} 홈 재파지 · 정리대 원위치 반환',
            'toolbox_scan_pick': f'{self.target} 정면 스캔·접근·집기',
            'detect_pick': f'{self.target} 인식 · 집기',
            'stock_pick': f'{self.target} 선반 관측 · 흡착 적재',
            'retail_pick': f'{self.target} 윗면 관측 · 집기',
            'retail_place': f'{self.target} 작업대 배치 ({self.arg})',
            'place': f'{self.target} 놓기 ({self.arg})',
            'restock': f'{self.target} 반납 기록',
            'home': '충전소 복귀',
            'park': f'작업장 옆 대기 ({self.target})',
            'supply': f'{self.target} 공급 ({self.arg})',
            'manip': f'{self.arg} {self.target}'.strip(),
        }.get(self.kind, self.kind)


@dataclass
class Task:
    id: str
    items: list
    workplace: str
    robot_ids: list
    state: int = TaskState.PREPARING
    step: str = '접수'
    done_event: threading.Event = field(default_factory=threading.Event)
    cancel_event: threading.Event = field(default_factory=threading.Event)
    seq: int = 0
    task_type: str = 'SUPPLY'
    session_id: str = ''
    toolbox_slots: dict = field(default_factory=dict)
    disposed_items: list = field(default_factory=list)
    bid_requires: str = ''     # RMF 입찰 하드웨어 조건 (작업유형 기준 · 비면 품목 requires)

    def finished(self) -> bool:
        return self.state in (TaskState.SUCCESS, TaskState.FAILED, TaskState.CANCELED)

    def to_msg(self) -> TaskState:
        m = TaskState()
        m.task_id = self.id
        m.state = self.state
        m.workplace = self.workplace
        m.items = [ItemRequest(item=i, count=1) for i in self.items]
        m.robots = list(self.robot_ids)
        m.step = self.step
        return m


class TaskManager:
    KEEP = 20   # GUI 에 보낼 최근 작업 수

    def __init__(self, locs: dict, start_seq: int = 1):
        self.locs = locs
        self.tasks = {}
        self._seq = itertools.count(start_seq)       # DB 가 있으면 이어서 (T001 중복 방지)
        self.default_workplace = next(iter(locs['workplaces']))

    def create(self, items, workplace, robots) -> Task:
        seq = next(self._seq)
        task = Task(f'T{seq:03d}', list(items), workplace, [r.id for r in robots], seq=seq)
        self.tasks[task.id] = task
        return task

    def active_in(self, workplace: str) -> str:
        """그 작업장에서 아직 안 끝난 작업 ID · 없으면 ''. (1차: 정비구역당 진행 중 작업 1건)"""
        for t in list(self.tasks.values()):
            if t.workplace == workplace and not t.finished():
                return t.id
        return ''

    def discard(self, tid: str):
        """DB 등록에 실패한 작업을 목록에서 뺀다 (번호는 건너뛴다)."""
        self.tasks.pop(tid, None)

    def get(self, tid: str):
        return self.tasks.get(tid)

    def to_msgs(self):
        return [t.to_msg() for t in list(self.tasks.values())[-self.KEEP:]]

    def tray(self, task: Task) -> str:
        return self.locs['workplaces'][task.workplace]['tray']

    def _from(self, task, place):
        return self.tray(task) if place == 'workplace' else place

    def after_deliver(self) -> str:
        """stay (작업장 옆 대기) | return (바로 복귀)."""
        mode = (self.locs.get('scenario') or {}).get('after_deliver', 'return')
        return mode if mode in ('stay', 'return') else 'return'

    def parks(self, task: Task) -> list:
        """그 작업장의 대기 칸 목록."""
        return list(self.locs['workplaces'][task.workplace].get('park', []))

    def plan_deliver(self, task: Task, item: str, robot, park: str = None) -> list:
        """park 를 주면 놓은 뒤 그 대기 칸으로, 없으면 충전소로."""
        c = self.locs['items'][item]
        slot = task.toolbox_slots.get(item)
        source = slot.rsplit('_', 1)[0] if slot else c['pick_from']
        return [
            Step('move', self._from(task, source)),
            Step('detect_pick', item),
            Step('move', self.tray(task)),
            Step('place', item, c['place_preset']),
            Step('park', park) if park else Step('home', robot.home),
        ]

    def plan_toolbox_delivery(self, task, item, robot, park=None):
        """Keep the surveyed scan and reserved approach distinct from arm alignment."""
        config = self.locs['items'][item]
        slot = task.toolbox_slots.get(item)
        approach = self._from(task, slot.rsplit('_', 1)[0] if slot else config['pick_from'])
        return [
            Step('move', 'toolbox_scan'),
            Step('toolbox_scan_pick', item, approach),
            Step('move', self.tray(task)),
            Step('place', item, config['place_preset']),
            Step('park', park) if park else Step('home', robot.home),
        ]

    def plan_suction_delivery(self, task: Task, items: list, robot) -> list:
        """One-trip multi-box suction supply: pick L first (-Y packing), unload S first (LIFO +Y)."""
        source = self.locs['items'][items[0]]['pick_from']
        picks = sorted(items, key=lambda item: 0 if item == 'stock_box_l' else 1)
        places = list(reversed(picks))
        steps = []
        for item in picks:
            steps.append(Step('move', source))
            steps.append(Step('stock_pick', item, source))
        steps.append(Step('move', self.tray(task)))
        for item in places:
            steps.append(Step('place', item, self.locs['items'][item]['place_preset']))
        steps.append(Step('home', robot.home))
        return steps

    def plan_deliver_manip(self, task: Task, item: str, robot, park: str = None) -> list:
        """ManipTask 공급: 공급처 skill → 트레이 적재(table_place) → 작업장 대기 칸. (정리는 별도 명령)"""
        c = self.locs['items'][item]
        src = c['pick_from']
        return [
            Step('move', src),
            Step('supply', item, c['supply_skill'], src),
            Step('move', self.tray(task)),
            Step('manip', item, 'table_place', self.tray(task)),
            Step('park', park) if park else Step('home', robot.home),
        ]

    def return_item_of(self, item: str):
        """그 품목을 운반한 뒤 회수할 품목 (부품A → 폐부품, 드라이버 → 드라이버) · 없으면 None."""
        c = self.locs['items'][item]
        return c.get('return_item') or (item if c.get('return_to') else None)

    def return_items(self, task: Task) -> list:
        """정비 후 회수할 품목 (부품A → 폐부품, 드라이버 → 드라이버)."""
        return [ret for ret in map(self.return_item_of, task.items) if ret]

    def plan_return(self, task: Task, item: str, robot, *, workbench_toolbox=False) -> list:
        c = self.locs['items'][item]
        slot = task.toolbox_slots.get(item)
        return [
            Step('move', self.tray(task)),
            Step('toolbox_return_pick' if workbench_toolbox else 'detect_pick', item),
            Step('move', slot.rsplit('_', 1)[0] if slot else c['return_to']),
            Step('place', item, f'rack_slot:{slot}' if slot else c['return_preset']),
            Step('restock', item),
            Step('home', robot.home),
        ]
