"""Capture committed DB and Fake endpoint state at test-only fault boundaries."""
import copy
import json
import os
import sqlite3
import threading
from contextlib import closing
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from fakes import FakeNode, wait_until
from repair_common.config_loader import load_equipment, location_xyyaw
from repair_control import rmf_backend
from repair_control.equipment import EquipmentClient, EquipmentManager
from repair_control.reservations import Reservations
from repair_control.scenario_fsm import ScenarioRunner
from repair_database.db import RepairDB
from repair_interfaces.msg import EquipmentState, RobotState, TaskState
from repair_rmf.ownership import owned
from test_equipment import BAYS, FakeClient


WINDOWS = [
    "01_task_accepted",
    "02_booking_created",
    "03_executor_dispatched",
    "04_equipment_running",
    "05_task_completed",
    "06_db_committed",
    "07_before_booking_release",
]


class FakeRmf:
    def __init__(self, node):
        self.poses = {rid: location_xyyaw(node.locs, robot.home)[:2]
                      for rid, robot in node.robots.items()}
        self.locs = node.locs
        self.bookings = {}
        self.submissions = []
        self.motion_cancels = []
        self.hook = lambda _point: None
        self.auto_finish = True
        self.deliver_responses = True
        self.motion_cancel_confirmed = True

    def ready(self):
        return True

    def send(self, payload, request_id=None):
        if payload["type"] == "cancel_task_request":
            booking = self.bookings.get(payload["task_id"])
            if booking and booking["status"] not in rmf_backend.TERMINAL:
                booking["status"] = "canceled"
            return None

        rid = payload["robot"]
        waypoint = payload["request"]["description"]["phases"][0]["activity"]["description"]["one_of"][0]["waypoint"]
        self.submissions.append(request_id)
        assert request_id not in self.bookings
        booking = self.bookings[request_id] = dict(
            robot=rid, waypoint=waypoint, status="queued", executions=0, active=False,
            labels=payload["request"]["labels"],
        )
        self.hook(WINDOWS[1])
        booking.update(status="underway", executions=1, active=True)
        self.hook(WINDOWS[2])
        if self.auto_finish:
            self.finish(request_id)
        return request_id

    def finish(self, request_id):
        booking = self.bookings[request_id]
        self.poses[booking["robot"]] = location_xyyaw(self.locs, booking["waypoint"])[:2]
        booking.update(status="completed", active=False)

    def response(self, request_id):
        if self.deliver_responses and request_id in self.bookings:
            return {"success": True, "state": {"booking": {"id": request_id}}}
        return None

    def labeled(self, request_id, label):
        return label in self.bookings.get(request_id, {}).get("labels", ())

    def status(self, request_id):
        return self.bookings.get(request_id, {}).get("status")

    def pose(self, rid):
        return self.poses[rid]

    def action_active(self, rid):
        return any(b["robot"] == rid and b["active"] for b in self.bookings.values())

    def cancel_motion(self, rid):
        self.motion_cancels.append(rid)
        for booking in self.bookings.values():
            if booking["robot"] == rid and self.motion_cancel_confirmed:
                booking["active"] = False


class EquipmentEndpoint(FakeClient):
    """Fake action status and cancellation endpoint which outlives a controller."""

    def __init__(self):
        super().__init__()
        self.active = True
        self.online = False
        self.cancel_calls = 0
        self.action = EquipmentClient.__new__(EquipmentClient)
        self.action.ready = self.ready
        self.action._observed_active = None
        self.action._cancel_at = 0.0
        self.action._CancelGoal = SimpleNamespace(Request=object)
        self.action._cancel_service = SimpleNamespace(
            service_is_ready=self.ready, call_async=self.request_cancel)

    def request_cancel(self, _request):
        self.cancel_calls += 1

    def recover_orphan(self):
        return self.action.recover_orphan()

    def publish(self, status):
        self.action._observe_status(SimpleNamespace(status_list=[SimpleNamespace(status=status)]))


class FaultSnapshot:
    def __init__(self, point, path):
        self.point = point
        self.path = path
        self.io = None
        self.equipment_active = False
        self.observed = None

    def inject(self, point, node, io):
        if point != self.point:
            return
        assert self.io is None, f"fault boundary visited twice: {point}"
        with closing(sqlite3.connect(node.db.path)) as source:
            with closing(sqlite3.connect(self.path)) as destination:
                source.backup(destination)
        self.observed = state(node, io)
        self.io = FakeRmf(node)
        self.io.poses = dict(io.poses)
        self.io.bookings = copy.deepcopy(io.bookings)
        self.io.deliver_responses = False  # API replies belonged to the old control process.
        self.io.submissions = list(io.submissions)
        self.io.motion_cancels = list(io.motion_cancels)


@pytest.fixture(autouse=True)
def fast(monkeypatch):
    for name, value in {"POLL": .002, "STILL_SEC": .01, "STOP_CONFIRM_SEC": .12}.items():
        monkeypatch.setattr(rmf_backend, name, value)
    # Run only the orphan-cancel worker synchronously. The recovery algorithm
    # and its SQLite operations stay unchanged, with deterministic teardown.
    class RecoveryThread:
        def __init__(self, *, target, daemon):
            self.target = target

        def start(self):
            self.target()

    monkeypatch.setattr(rmf_backend, "threading", SimpleNamespace(Thread=RecoveryThread))


def evidence(name, data):
    directory = Path(os.environ["RECOVERY_QA_EVIDENCE"])
    (directory / f"{name}.json").write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")


def state(node, io):
    return {
        "requests": node.db._all(
            "SELECT request_id, wire_request_id, phase, booking_id, robot_id, final_status, "
            "released_at IS NOT NULL AS released FROM rmf_requests ORDER BY request_id"
        ),
        "tasks": {row["task_id"]: row["state"] for row in node.db.tasks()},
        "zones": node.reservations.zone_snapshot(),
        "equipment_locks": node.db.equipment_locks(),
        "reservations": node.reservations.snapshot(),
        "transit": sorted(node.reservations.transit),
        "bookings": copy.deepcopy(io.bookings),
        "submissions": list(io.submissions),
        "motion_cancels": list(io.motion_cancels),
        "fake_pose": dict(io.poses),
        "reported_robot_state": {rid: r.state for rid, r in node.robots.items()},
        "reported_location": {rid: r.location for rid, r in node.robots.items()},
    }


def control(db):
    node = FakeNode(db=db)
    node.reservations = Reservations(node.locs.get("zones"))
    for robot in node.robots.values():
        assert node.reservations.try_acquire(robot.home, robot.id)
    return node


def accept(node, rid, workplace):
    robot = node.robots[rid]
    task = node.tasks.create(["driver"], workplace, [robot])
    node.db.task_created(task, task.seq)
    robot.task_id = task.id
    return task


def equipment(node, client):
    return EquipmentManager(node, load_equipment(), lambda _eid: client, BAYS)


@pytest.mark.parametrize("point", WINDOWS)
def test_restart_boundaries(point, tmp_path, monkeypatch):
    fault = FaultSnapshot(point, tmp_path / "restart.db")
    original = control(RepairDB(str(tmp_path / "original.db")))
    io = FakeRmf(original)
    original.mover = rmf_backend.RmfBackend(original, io)
    io.hook = lambda name: fault.inject(name, original, io)
    first = original.robots["robot1"]
    task = accept(original, first.id, original.tasks.default_workplace)
    client = FakeClient(hold=True)

    try:
        io.hook(WINDOWS[0])
        if point == WINDOWS[3]:
            manager = equipment(original, client)
            target = manager.items["forklift"].ops["goto"][0]
            try:
                assert manager.command("forklift", "goto", target)[0]
                assert wait_until(lambda: bool(client.calls))
                assert manager.items["forklift"].busy()
                fault.equipment_active = not client.gate.is_set()
                io.hook(WINDOWS[3])
            finally:
                client.release()
                assert wait_until(lambda: not manager.items["forklift"].busy())
        else:
            release = original.mover.ledger.release

            def release_booking(*args):
                io.hook(WINDOWS[6])
                return release(*args)

            monkeypatch.setattr(original.mover.ledger, "release", release_booking)
            assert original.mover.go(first, "stock")
        persist = original.db.task_finished

        def persist_completion(*args):
            committed = persist(*args)
            assert committed and not task.finished()
            io.hook(WINDOWS[4])  # durable result, before in-memory terminal publication
            return committed

        monkeypatch.setattr(original.db, "task_finished", persist_completion)
        ScenarioRunner(original, task, [first])._finish(TaskState.SUCCESS, "Fake work complete")
        assert task.finished()
        io.hook(WINDOWS[5])
    finally:
        original.mover.close()
        original.db.close()

    assert fault.io is not None
    restarted = control(RepairDB(str(fault.path)))
    io = fault.io
    try:
        before = state(restarted, io)
        aborted = restarted.db.abort_unfinished()
        recovery_client = EquipmentEndpoint() if point == WINDOWS[3] else FakeClient()
        if point == WINDOWS[2]:
            io.motion_cancel_confirmed = False
        restarted.mover = rmf_backend.RmfBackend(restarted, io)
        try:
            manager = equipment(restarted, recovery_client)
            restored = state(restarted, io)
            equipment_recovery = None
            if point == WINDOWS[3]:
                target = manager.items["forklift"].ops["goto"][0]
                recovery_client.online = True
                manager.recover_orphans()
                assert "forklift" in manager.recovering and not recovery_client.cancel_calls
                recovery_client.publish(2)
                manager.recover_orphans()
                assert not manager.command("forklift", "goto", target)[0]
                assert "forklift" in manager.recovering
                recovery_client.publish(3)
                manager.recover_orphans()
                assert "forklift" in manager.recovering
                recovery_client.publish(5)
                manager.recover_orphans()
                equipment_recovery = {
                    "cancel_requests": recovery_client.cancel_calls,
                    "terminal_confirmed": "forklift" not in manager.recovering,
                    "new_commands": recovery_client.calls,
                }
            restarted.mover.recover_positions()
            if point == WINDOWS[2]:
                pending = restarted.mover._unconfirmed["robot1"]
                assert not restarted.mover._confirm_stop(restarted.robots["robot1"], pending)
                waiting_for_stop = state(restarted, io)
                assert waiting_for_stop["transit"] == ["robot1"]
                assert not waiting_for_stop["requests"][0]["released"]
                assert io.action_active("robot1")
                io.motion_cancel_confirmed = True
                io.cancel_motion("robot1")  # Fake endpoint acknowledges the earlier cancels.
            else:
                waiting_for_stop = None
            restarted.mover.recover_startup()
            assert not restarted.mover._unconfirmed
            after = state(restarted, io)
            # Reopen the same recovered DB to verify repeated startup is idempotent.
            restarted.mover.close()
            with closing(RepairDB(str(fault.path))) as reopened_db:
                repeated = control(reopened_db)
                repeated_aborted = reopened_db.abort_unfinished()
                repeated.mover = rmf_backend.RmfBackend(repeated, io)
                try:
                    repeated.mover.recover_positions()
                    repeated_state = state(repeated, io)
                finally:
                    repeated.mover.close()

            booking_before = next(iter(before["bookings"].values()), None)
            expected_status = {
                WINDOWS[1]: "queued", WINDOWS[2]: "underway", WINDOWS[4]: "completed",
                WINDOWS[5]: "completed", WINDOWS[6]: "completed",
            }.get(point)
            checks = {
                "boundary_status": (booking_before and booking_before["status"]) == expected_status,
                "booking_identity_intact": all(row["booking_id"] == row["wire_request_id"]
                                               and row["booking_id"] in after["bookings"]
                                               for row in after["requests"]),
                "request_released_after_confirmation": all(row["released"] for row in after["requests"])
                and not after["transit"],
                "retired_booking_denied_by_ownership_guard": all(
                    not owned(restarted.db.path, row["wire_request_id"], row["robot_id"])[0]
                    for row in after["requests"]
                ),
                "second_restart_keeps_recovery": not repeated_aborted
                and repeated_state["requests"] == after["requests"]
                and repeated_state["submissions"] == after["submissions"]
                and repeated_state["motion_cancels"] == after["motion_cancels"],
                "no_restart_resubmit": after["submissions"] == before["submissions"],
                "canceled_booking_matches_stopped_ledger": all(
                    after["bookings"][row["booking_id"]]["status"] == "canceled"
                    and row["final_status"] == "stopped" for row in after["requests"]
                ) if point in (WINDOWS[1], WINDOWS[2]) else True,
                "no_second_execution": [b["executions"] for b in after["bookings"].values()]
                == [b["executions"] for b in before["bookings"].values()],
                "fake_actions_terminal": all(b["status"] in rmf_backend.TERMINAL and not b["active"]
                                             for b in after["bookings"].values()),
                "robot2_state_unchanged": after["fake_pose"]["robot2"] == before["fake_pose"]["robot2"]
                and after["reported_location"]["robot2"] == before["reported_location"]["robot2"]
                and "robot2" not in after["motion_cancels"],
                "outer_task_completion_preserved": after["tasks"][task.id] == (
                    "SUCCESS" if point in (WINDOWS[4], WINDOWS[5]) else "CANCELED"),
                "completed_booking_outcome_preserved": all(
                    row["final_status"] == "completed" for row in after["requests"]
                ) if expected_status == "completed" else True,
                "completed_pose_location_restored": after["reported_location"]["robot1"] == "stock"
                if expected_status == "completed" else True,
                "equipment_hold_restored_without_resend": (
                    manager.items["forklift"].state == EquipmentState.FAILED
                    and "forklift" in after["zones"].values() and not recovery_client.calls
                ) if point == WINDOWS[3] else True,
                "active_equipment_reconciled": (
                    equipment_recovery["cancel_requests"] == 1 and equipment_recovery["terminal_confirmed"]
                    and not equipment_recovery["new_commands"]
                ) if point == WINDOWS[3] else True,
            }
            evidence(point, {"model": "committed SQLite snapshot + Fake endpoint state", "boundary": point,
                             "fault_observation": fault.observed, "before": before,
                             "restored": restored, "after": after,
                             "waiting_for_stop": waiting_for_stop, "second_start": repeated_state,
                             "equipment": {
                                 "active_at_fault": fault.equipment_active,
                                 **equipment_recovery,
                                 "reported_failed": manager.items["forklift"].state == EquipmentState.FAILED,
                             } if point == WINDOWS[3] else None,
                             "aborted_task_ids": aborted, "checks": checks,
                             "status": "PASS" if all(checks.values()) else "FAIL"})
            assert all(checks.values()), [name for name, ok in checks.items() if not ok]
        finally:
            restarted.mover.close()
    finally:
        restarted.db.close()


def test_robot1_offline_cancel_does_not_interrupt_robot2(tmp_path):
    node = control(RepairDB(str(tmp_path / "control.db")))
    io = FakeRmf(node)
    io.auto_finish = False
    node.mover = rmf_backend.RmfBackend(node, io)
    robot1, robot2 = node.robots["robot1"], node.robots["robot2"]
    robot1.state = RobotState.OFFLINE
    io.poses["robot1"] = None
    task1 = accept(node, robot1.id, "lift_1")
    task2 = accept(node, robot2.id, "lift_2")
    node.mover.timeout = 3.0
    result = {}
    dispatched = threading.Event()
    io.hook = lambda point: dispatched.set() if point == WINDOWS[2] else None
    worker = threading.Thread(target=lambda: result.update(arrived=node.mover.go(robot2, "stock")))
    worker.start()
    try:
        assert dispatched.wait(2)
        before = state(node, io)
        booking, = io.submissions
        assert io.bookings[booking]["active"]

        # Inject the task-local cancellation signal consumed by ScenarioRunner.
        task1.cancel_event.set()
        robot1.cancel()
        ScenarioRunner(node, task1, [robot1])._finish(TaskState.CANCELED, "Fake cancel")
        node.reservations.release_all(robot1.id)
        during = state(node, io)

        io.finish(booking)
        worker.join(2)
        assert not worker.is_alive()
        after = state(node, io)
        checks = {
            "robot1_offline_and_canceled": robot1.state == RobotState.OFFLINE
            and after["tasks"][task1.id] == "CANCELED" and io.pose(robot1.id) is None,
            "robot2_reservations_unchanged_during_cancel": {
                k: v for k, v in before["reservations"].items() if v == robot2.id
            } == {k: v for k, v in during["reservations"].items() if v == robot2.id},
            "only_robot1_reservations_released": robot1.id not in during["reservations"].values(),
            "robot2_action_uninterrupted": during["bookings"][booking] == before["bookings"][booking]
            and during["transit"] == [robot2.id] and not after["motion_cancels"],
            "robot2_arrived": result.get("arrived") is True and robot2.location == "stock"
            and after["bookings"][booking]["status"] == "completed"
            and after["fake_pose"][robot2.id] == location_xyyaw(node.locs, "stock")[:2]
            and after["tasks"][task2.id] == "WORKING",
        }
        evidence("d7_offline_cancel", {"before": before, "during": during, "after": after,
                                      "checks": checks, "status": "PASS" if all(checks.values()) else "FAIL"})
        assert all(checks.values()), checks
    finally:
        if worker.is_alive():
            for request in io.submissions:
                io.finish(request)
            worker.join(2)
        node.mover.close()
        node.db.close()


def test_unconfirmed_robot1_transit_serializes_robot2(tmp_path):
    node = control(RepairDB(str(tmp_path / "control.db")))
    try:
        node.robots["robot1"].state = RobotState.OFFLINE
        node.reservations.hold_transit("robot1")
        can_start = node.reservations.start_transit("robot2")
        evidence("d7_shared_transit", {"status": "SAFE_HOLD" if not can_start else "FAIL",
                                     "robot2_can_start": can_start, "transit": sorted(node.reservations.transit)})
        assert not can_start and node.reservations.transit == {"robot1"}
    finally:
        node.db.close()


def test_duplicate_terminal_events_preserve_first_result(tmp_path):
    with closing(RepairDB(str(tmp_path / "task.db"))) as db:
        node = control(db)
        task = accept(node, "robot1", "lift_1")
        runner = ScenarioRunner(node, task, [node.robots["robot1"]])
        runner._finish(TaskState.SUCCESS, "first result")
        first, = db.tasks()
        assert db.task_finished(task, "SUCCESS", "duplicate")
        assert not db.task_finished(task, "CANCELED", "contradictory late result")
        runner._finish(TaskState.SUCCESS, "duplicate")
        runner._finish(TaskState.CANCELED, "contradictory late result")
        assert db.abort_unfinished() == []
        final, = db.tasks()
        assert final == first and final["note"] == "first result"
        assert task.state == TaskState.SUCCESS
        evidence("duplicate_completion", {"status": "PASS", "db_state": final["state"],
                                          "first_note_preserved": final["note"] == first["note"],
                                          "finished_at_unchanged": final["finished_at"] == first["finished_at"]})


def test_completed_booking_conflict_keeps_hold(tmp_path):
    with closing(RepairDB(str(tmp_path / "conflict.db"))) as db:
        node = control(db)
        io = FakeRmf(node)
        node.mover = rmf_backend.RmfBackend(node, io)
        try:
            assert node.mover.go(node.robots["robot1"], "stock")
        finally:
            node.mover.close()
        booking, = io.submissions
        io.bookings[booking]["status"] = "canceled"
        restarted = control(db)
        restarted.mover = rmf_backend.RmfBackend(restarted, io)
        try:
            restarted.mover.recover_positions()
            assert not restarted.mover.go(restarted.robots["robot1"], "tool_rack")
            conflict = state(restarted, io)
            assert conflict["reported_location"]["robot1"] == ""
            assert conflict["transit"] == ["robot1:position"]
            assert conflict["requests"][0]["final_status"] == "completed"
            assert not restarted.reservations.start_transit("robot2")
            io.bookings[booking]["status"] = "completed"
            pose_at_stock = io.poses["robot1"]
            io.poses["robot1"] = io.poses["robot2"]
            restarted.mover.recover_positions()
            pose_conflict = state(restarted, io)
            assert pose_conflict["transit"] == ["robot1:position"]
            io.poses["robot1"] = pose_at_stock
            restarted.mover.recover_positions()
            reconciled = state(restarted, io)
            assert reconciled["reported_location"]["robot1"] == "stock"
            assert not reconciled["transit"] and len(io.submissions) == 1
            evidence("booking_conflict", {"status": "SAFE_HOLD", "booking_conflict": conflict,
                                          "pose_conflict": pose_conflict, "reconciled": reconciled})
        finally:
            restarted.mover.close()


def test_precommit_work_result_is_not_inferred_from_booking(tmp_path):
    with closing(RepairDB(str(tmp_path / "task.db"))) as db:
        node = control(db)
        io = FakeRmf(node)
        node.mover = rmf_backend.RmfBackend(node, io)
        try:
            task = accept(node, "robot1", "lift_1")
            assert node.mover.go(node.robots["robot1"], "stock")
            # An independently completed move cannot prove the whole work task finished.
            assert db.abort_unfinished() == [task.id]
            assert db.abort_unfinished() == []
            assert db.tasks()[0]["state"] == "CANCELED"
            assert len(io.submissions) == 1
            evidence("work_result_before_commit", {"status": "SAFE_HOLD", "state": state(node, io)})
        finally:
            node.mover.close()


def test_synthetic_disjoint_lanes_do_not_bypass_unconfirmed_stop(tmp_path):
    graph_path = Path(__file__).resolve().parents[2] / "config" / "fake2.graph.yaml"
    level = yaml.safe_load(graph_path.read_text())["levels"]["L1"]
    vertices = level["vertices"]
    lanes = {(start, end) for start, end, _ in level["lanes"]}
    assert lanes == {(0, 1), (1, 0), (2, 3), (3, 2)}
    assert vertices[0][0] == vertices[1][0] and vertices[2][0] == vertices[3][0]
    separation = abs(vertices[0][0] - vertices[2][0])
    assert separation == pytest.approx(3.0)
    assert max(vertices[0][1], vertices[1][1]) == max(vertices[2][1], vertices[3][1])

    with closing(RepairDB(str(tmp_path / "routes.db"))) as db:
        node = control(db)
        io = FakeRmf(node)
        node.mover = rmf_backend.RmfBackend(node, io)
        robot1, robot2 = node.robots["robot1"], node.robots["robot2"]
        robot1.state = RobotState.OFFLINE
        node.reservations.release_all("robot4")  # The two-robot fixture does not run robot4.
        try:
            assert node.mover.go(robot2, "charge_D")
            assert io.pose("robot2") == tuple(vertices[3][:2])
            assert node.reservations.snapshot()["charge_A"] == "robot1"
            node.reservations.hold_transit("robot1")
            can_depart_with_uncertainty = node.reservations.start_transit("robot2")
            assert not can_depart_with_uncertainty
            evidence("synthetic_independent_routes", {
                "status": "PASS", "lane_centerline_separation_m": separation,
                "shared_lane_count": 0, "robot2_arrived_with_robot1_offline": True,
                "unconfirmed_robot1_departure": "SAFE_HOLD",
                "state": state(node, io),
            })
        finally:
            node.mover.close()
