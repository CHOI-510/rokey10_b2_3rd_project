"""Dispatch existing Isaac skills without importing ROS application packages."""

from arm_link import ArmTask


def create_task(executor, cid, operation, item, pose, *, held=None, occupied_slot=None):
    if held is None:
        held = executor.held
    if operation == 'pick' and not executor.local_only:
        from shop_config import load_common

        if load_common('locations.yaml')['items'].get(item, {}).get('legacy'):
            raise ValueError('retired_item')
    cfg = executor.cfg
    if operation in ('pick', 'toolbox_approach') and ':' in item:
        from shop_config import resolve_toolbox_slot

        item, _, slot_id = item.partition(':')
        slot = resolve_toolbox_slot(item, slot_id)
        if executor.rcfg.get('hardware') != 'gripper':
            raise ValueError('toolbox_slot_requires_gripper')
        spec = {**cfg['items'][item], 'prim': slot['prim'], 'reserved_slot': slot_id,
                'reserved_xy': slot['xy']}
        spec.pop('prim_by_robot', None)
        cfg = {**cfg, 'items': {**cfg['items'], item: spec}}
    if operation == 'place' and item.startswith('rack_slot:'):
        from shop_config import resolve_toolbox_slot

        slot = resolve_toolbox_slot(held.get('item_id'), item.partition(':')[2])
        if held.get('item') != slot['prim']:
            raise ValueError('toolbox_slot_load_mismatch')
    args = (cid, operation, item, executor.motion, executor.rcfg, cfg, held)
    if executor.rcfg.get('hardware') == 'suction':
        if operation in ('pick', 'place'):
            from arm_skills.suction_transfer import SuctionTransfer

            return SuctionTransfer(*args, executor=executor, cv_pose=pose)
        if operation in ('grasp', 'tray_load', 'tray_retrieve', 'workbench_place'):
            raise ValueError('suction_operation_requires_pick_place')
    if cfg.get('retail_tray_demo_active'):
        from retail_tray_demo import BOTTLES, RetailTask

        if operation != 'pick' or item not in BOTTLES or not executor.readiness()['stowed']:
            raise ValueError('retail_demo_requires_stowed_bottle_pick')
        return RetailTask(*args, cv_pose=pose)
    retail_items = ('engine_oil', 'washer_fluid', 'bulb_box')
    if operation in ('pick', 'grasp', 'retail_pick') and item in retail_items:
        if operation != 'retail_pick':
            raise ValueError('retail_pick_requires_surveyed_dock_and_top_observation')
        if (pose is None or not executor.readiness()['stowed']
                or cfg.get('tray_profile') != 'pocket'):
            raise ValueError('retail_pick_requires_stow_and_recorded_top_pose')
        from retail_grasp.retail_runtime import RetailPick
        return RetailPick(*args, cv_pose=pose, world=executor.world, camera=None)
    if operation == 'place' and item.startswith('retail_place:'):
        from retail_grasp import retail_plan
        from retail_grasp.retail_place import RetailReplayPlace

        workplace = item.partition(':')[2]
        retail_cfg = retail_plan.load_config()
        tray = retail_cfg['worker_tray']['tray_prim_by_workplace'].get(workplace)
        if (executor.local_only or executor.toolbox_camera is None or not tray
                or held.get('item_id') not in retail_items
                or not held.get('in_base_tray') or not executor.readiness()['stowed']):
            raise ValueError('retail_place_requires_registered_workbench')
        place_args = (cid, operation, retail_cfg['worker_tray']['preset'],
                      executor.motion, executor.rcfg, cfg, held)
        return RetailReplayPlace(*place_args, world=executor.world, camera=None,
                                 cam_path=executor.toolbox_camera.cam_prim,
                                 config=retail_cfg, tray_prim=tray)
    if held.get('item_id') in retail_items and operation in ('retail_place', 'place'):
        if operation != 'retail_place' or not executor.local_only or not executor.toolbox_camera:
            raise ValueError('retail_place_requires_verified_receiving_path_and_observation')
        from arm_link import q_rot, robot_base_path, world_pose
        from arm_skills.worker_tray import worker_tray_surface
        from retail_grasp.retail_place import RetailReplayPlace

        base = world_pose(robot_base_path(executor.rcfg))
        target = executor.cfg['place_targets'].get(item)
        if base is None or not target or 'offset' not in target:
            raise ValueError('retail_place_requires_registered_workbench')
        worker_tray_surface(base[0] + q_rot(base[1], target['offset']))
        return RetailReplayPlace(*args, world=executor.world, camera=None,
                                 cam_path=executor.toolbox_camera.cam_prim)
    if operation == 'tray_load' and (suspended := executor.held.pop('suspended_toolbox', None)):
        return suspended.resume(cid, operation)
    if operation == 'toolbox_approach':
        if item not in ('toolbox_A', 'toolbox_B') or not executor.readiness()['stowed']:
            raise ValueError('toolbox_approach_requires_stow')
    if operation in ('toolbox_approach', 'pick', 'grasp', 'precision_observe', 'precision_recognize', 'near_align') and item in ('toolbox_A', 'toolbox_B'):
        from toolbox_grasp.runtime import ToolboxPick

        print(f'[toolbox] TOOLBOX_PICK_START {executor.rcfg["name"]} {item}', flush=True)
        return ToolboxPick(*args, cv_pose=pose, world=executor.world, camera=executor.toolbox_camera,
                           occupied_slot=occupied_slot,
                           node=executor.link.node if operation == "toolbox_approach" else None)
    mobile = None
    if operation == 'place' and item.startswith('worker_tray_mobile:'):
        from shop_config import load_common

        place = item.partition(':')[2]
        profile = load_common('manipulation/observation_profiles.yaml')['profiles']['workbench_empty_slot']
        setup = profile.get('mobile_approaches', {}).get(place)
        if not setup:
            raise ValueError('worker_tray_mobile_calibration_missing')
        mobile = executor.link.node, {**profile.get('mobile_approach_defaults', {}), **setup}, place
        item = 'tray'
        args = (cid, operation, item, executor.motion, executor.rcfg, executor.cfg, held)
    if (operation == 'place' and (item == 'rack' or item.startswith('rack_slot:'))
            and executor.cfg.get('tray_profile') == 'pocket'
            and held.get('item_id') in ('toolbox_A', 'toolbox_B')
            and held.get('in_base_tray')):
        from arm_skills.toolbox_return import ToolboxRackReturn

        return ToolboxRackReturn(*args, cv_pose=pose)
    if (operation == 'place' and item == 'tray' and executor.cfg.get('tray_profile') == 'pocket'
            and executor.held.get('item_id') in ('toolbox_A', 'toolbox_B')
            and executor.held.get('in_base_tray')):
        from arm_skills.worker_tray import WorkerTrayPlace

        return WorkerTrayPlace(*args, cv_pose=pose, mobile=mobile)
    if mobile:
        raise ValueError('worker_tray_mobile_requires_seated_toolbox')
    return ArmTask(*args, cv_pose=pose)
