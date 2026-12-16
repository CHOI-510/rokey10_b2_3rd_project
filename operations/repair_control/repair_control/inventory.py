"""재고 관리. 작업 접수 시 출고, 반납형 품목은 반납 완료 시 입고, 집기 전에 끝나면 되돌림.
on_change(item, count) 를 주면 바뀔 때마다 불린다 (DB 저장용).
"""
import threading
from collections import Counter

from repair_interfaces.msg import InventoryItem


class Inventory:
    def __init__(self, cfg: dict, on_change=None):
        self.items = {k: dict(v) for k, v in (cfg.get('inventory') or {}).items()}
        self.on_change = on_change
        self._lock = threading.Lock()

    def _set(self, item, count):
        self.items[item]['count'] = count
        if self.on_change:
            try:
                self.on_change(item, count)
            except Exception:
                pass                                   # 저장 실패가 관제를 멈추면 안 된다

    def lacking(self, items):
        """부족한 품목 이름, 충분하면 None. 재고 관리 대상이 아닌 품목은 무시."""
        for item, n in Counter(items).items():
            if item in self.items and self.items[item]['count'] < n:
                return item
        return None

    def take(self, item, n=1):
        with self._lock:
            if item in self.items:
                self._set(item, self.items[item]['count'] - n)

    def take_all(self, items, persist=None) -> dict:
        """여러 품목을 한 번에 출고. persist(바뀔 수량 dict) 가 성공해야 메모리에 반영한다 → 바뀐 수량.
        persist 가 예외를 던지면 재고는 그대로 (DB 와 메모리가 어긋나지 않게). on_change 는 부르지 않는다
        (persist 가 저장을 맡는다)."""
        with self._lock:
            counts = {}
            for item, n in Counter(items).items():
                if item in self.items:
                    counts[item] = self.items[item]['count'] - n
            if persist:
                persist(counts)                        # 실패하면 여기서 예외 → 아래 반영 안 함
            for item, c in counts.items():
                self.items[item]['count'] = c
            return counts

    def put(self, item, n=1, persist=None):
        with self._lock:
            if item in self.items:
                count = self.items[item]['count'] + n
                if persist is None:
                    self._set(item, count)
                else:
                    persist({item: count})
                    self.items[item]['count'] = count

    def adjust(self, item, delta):
        with self._lock:
            if item not in self.items:
                return None
            new = self.items[item]['count'] + delta
            if new < 0:
                return None
            self._set(item, new)
            return new

    def apply_demo(self, demo: dict):
        """시연 설정값을 반영 (명시 호출 전용 · 시작 시 자동 덮어쓰기 금지). → [(item, 이전, 이후)] 바뀐 것만."""
        changes = []
        with self._lock:
            for item, spec in (demo or {}).items():
                cur = self.items.setdefault(item, {'location': spec.get('location', ''), 'count': 0, 'min': 0})
                if 'location' in spec:
                    cur['location'] = spec['location']
                if 'min' in spec:
                    cur['min'] = int(spec['min'])
                new = int(spec['count'])
                changes.append((item, cur['count'], new))
                self._set(item, new)
        return changes

    def low(self):
        """min 이하인 품목 (알림 표시용)."""
        return [k for k, v in self.items.items() if v.get('min', 0) > 0 and v['count'] <= v['min']]

    def to_msgs(self):
        return [InventoryItem(item=k, location=v.get('location', ''),
                              count=int(v['count']), min_count=int(v.get('min', 0)))
                for k, v in self.items.items()]
