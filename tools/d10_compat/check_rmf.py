"""Drive the baseline RMF/Fake harness with extra boundary observations."""
import json

import verify_live
from repair_control.fake_equipment_executor import FakeEquipmentExecutor


def record(case, **observed):
    row = dict(case=case, **observed)
    print(json.dumps(row))
    with open('boundary_observations.jsonl', 'a') as output:
        output.write(json.dumps(row) + '\n')


class BoundaryProbe(FakeEquipmentExecutor):
    """Change test inputs at the real callback; run the inherited behavior."""

    def deliver(self, booking, category, description, execution, *, robot_id=''):
        if self.node.db.path == 'complete.db':
            for wrong in ('', 'unrelated-booking'):
                assert not super().deliver(wrong, category, description, execution, robot_id=robot_id)
            assert not self.node.db.equipment_locks()
            assert self.clients['forklift'].starts == 0
            record('invalid_booking', booking=booking, rejected=['empty', 'unrelated'], starts=0)
        return super().deliver(booking, category, description, execution, robot_id=robot_id)

    def tick(self):
        super().tick()
        if self.node.db.path != 'offline_during_run.db' or self.task.step != 'IN_PROGRESS':
            return
        client = self.clients['forklift']
        if client.ready():
            with self.manager.lock:
                assert self.node.db.equipment_locks()
                assert self.node.reservations.zone_snapshot() == {'forklift_area': 'forklift'}
                client.outcome = 'offline'
                assert not client.ready()
                record('offline_during_run', booking=self.booking, executor_ready=False,
                       observed_route_lock='held', classification='no_inflight_offline_contract')


def main():
    verify_live.FakeEquipmentExecutor = BoundaryProbe
    verify_live.SCENARIOS.append(
        ('offline_during_run', 'success', .80, 'COMPLETE', 'completed', 1, False))
    verify_live.main()


if __name__ == '__main__':
    main()
