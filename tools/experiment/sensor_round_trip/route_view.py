import asyncio
import omni.kit.app
import omni.usd
from isaacsim.core.utils.viewports import set_camera_view

async def setup_route_view():
    for _ in range(2400):
        await omni.kit.app.get_app().next_update_async()
        stage = omni.usd.get_context().get_stage()
        if stage and stage.GetPrimAtPath('/World/robot1/chassis_link').IsValid():
            for _ in range(45):
                await omni.kit.app.get_app().next_update_async()
            set_camera_view(eye=[-5.5,-15.,26.], target=[-5.5,-2.5,0.])
            print('[route_view] GUI route overview configured', flush=True)
            return
asyncio.ensure_future(setup_route_view())
