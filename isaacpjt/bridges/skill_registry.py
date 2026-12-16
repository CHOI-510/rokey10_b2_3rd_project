"""Dispatch existing Isaac skills without importing ROS application packages."""

from arm_link import ArmTask


def create_task(executor, cid, operation, item, pose):
    args = (cid, operation, item, executor.motion, executor.rcfg, executor.cfg, executor.held)
    if operation == 'tray_load' and (suspended := executor.held.pop('suspended_toolbox', None)):
        return suspended.resume_insertion(cid)
    if operation in ('pick', 'grasp') and item in ('toolbox_A', 'toolbox_B'):
        from toolbox_grasp.runtime import ToolboxPick

        print(f'[toolbox] TOOLBOX_PICK_START {executor.rcfg["name"]} {item}', flush=True)
        return ToolboxPick(*args, cv_pose=pose, world=executor.world, camera=executor.toolbox_camera)
    return ArmTask(*args, cv_pose=pose)
