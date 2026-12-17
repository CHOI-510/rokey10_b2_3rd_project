"""데모 장면(repair_world_12.11.usd)에서 차량 리프트 설정 · 상승 검증 (Isaac Script Editor 에서 실행) · 상엽

설정 코드(조인트 · drive · 패드 · 차량)는 isaacpjt/repair_shop/lift_setup.py 로 옮겨 통합 장면과 같이 쓴다.
통합 장면에서는 run_sim.py 가 이 장면의 리프트를 Station1 · Station2 에 불러오고 관제 GUI 로 올리기 · 내리기 한다.
결과: /tmp/carlift_result.txt"""

import asyncio
import traceback
from pathlib import Path

import omni.kit.app
import omni.timeline
from omni.physx import get_physx_interface
from isaacsim.core.utils.viewports import set_camera_view
import omni.usd
from pxr import Sdf, Usd, UsdGeom

LIFT = Sdf.Path("/World/car_lift/car_lift")
CAR = Sdf.Path("/World/LiftSonata")
JOINT = LIFT.AppendChild("LiftPrismaticJoint")
TRAVEL = 0.45


def configure(stage):
    """설정 코드는 isaacpjt/repair_shop/lift_setup.py 로 옮김 (통합 장면의 lift_1 · lift_2 와 같은 코드).
    이 스크립트는 데모 장면에서 리프트 1대를 설정 · 저장하고 상승을 검증하는 용도로 남긴다."""
    import sys
    repo = Path(stage.GetRootLayer().realPath).resolve().parent.parent
    sys.path.insert(0, str(repo / "isaacpjt" / "repair_shop"))
    from lift_setup import configure as configure_lift
    return configure_lift(stage, LIFT, CAR, TRAVEL)


async def run():
    report = Path("/tmp/carlift_result.txt")
    context = omni.usd.get_context()
    stage = context.get_stage()
    assert Path(stage.GetRootLayer().realPath).name == "repair_world_12.11.usd"
    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()
    if not timeline.is_stopped():
        timeline.stop()
        await app.next_update_async()
    with Usd.EditContext(stage, stage.GetRootLayer()):
        carriage, drive = configure(stage)
        drive.GetTargetPositionAttr().Set(TRAVEL)
    assert stage.GetRootLayer().Save()
    set_camera_view(eye=(-10.0, -6.8, 4.0), target=(-4.2, 0.5, 1.35))
    context.get_selection().set_selected_prim_paths([str(JOINT)], True)

    def heights():
        cache = UsdGeom.XformCache()
        return tuple(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
                     .ExtractTranslation()[2] for path in (carriage, CAR))

    initial = heights()
    elapsed = 0.0

    def on_step(dt):
        nonlocal elapsed
        elapsed += dt

    subscription = get_physx_interface().subscribe_physics_step_events(on_step)
    timeline.play()
    try:
        for _ in range(720):
            await app.next_update_async()
            if elapsed >= 3.0:
                break
        assert elapsed >= 3.0, elapsed
    finally:
        subscription = None
        timeline.pause()
    poses = [get_physx_interface().get_rigidbody_transformation(str(path))
             for path in (carriage, CAR)]
    assert all(pose["ret_val"] for pose in poses), poses
    raised = tuple(pose["position"][2] for pose in poses)
    travel = tuple(end - start for start, end in zip(initial, raised))
    report.write_text(f"initial={initial}\nraised={raised}\ntravel={travel}\n")
    assert all(0.32 < delta < 0.47 for delta in travel), travel


async def run_and_report():
    try:
        await run()
    except Exception:
        with open("/tmp/carlift_result.txt", "a") as report:
            report.write(traceback.format_exc())
        raise


asyncio.ensure_future(run_and_report())
