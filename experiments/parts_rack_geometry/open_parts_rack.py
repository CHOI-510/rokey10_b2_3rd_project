"""Open the edited shop USD in Isaac Sim without running robot/equipment spawners."""
from pathlib import Path

from isaacsim import SimulationApp


ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / 'isaacpjt/repair_shop/assets/environment_setting_robot1_nav_05.usd'

app = SimulationApp({
    'headless': False,
    'width': 1440,
    'height': 900,
    'extra_args': ['--/app/useFabricSceneDelegate=false'],
})
try:
    from isaacsim.core.utils.stage import get_current_stage, open_stage
    from isaacsim.core.utils.viewports import set_camera_view

    if not open_stage(str(SCENE)):
        raise RuntimeError(f'Failed to open USD scene: {SCENE}')
    for _ in range(45):
        app.update()

    stage = get_current_stage()
    forklift = stage.GetPrimAtPath('/World/ForkliftRuntime/forklift')
    if forklift:
        raise RuntimeError('Unexpected forklift prim in the source scene')

    set_camera_view(
        eye=[-9.5, 5.6, 3.6],
        target=[-7.0, 10.5, 1.25],
        camera_prim_path='/OmniverseKit_Persp',
    )
    print(f'Opened edited stock rack scene: {SCENE}', flush=True)
    print('Focus: /World/PartsRack · forklift prim absent · press close to exit', flush=True)
    while app.is_running():
        app.update()
finally:
    app.close()
