"""SurfaceGripper attachment checks shared by the runtime and suction trial."""


def read_attachment(view):
    status = str(view.get_surface_gripper_status()[0])
    targets = tuple(str(path) for path in view.get_gripped_objects()[0] if path)
    return status, targets


def is_attached(status, targets, expected):
    return (status in ('2', 'Closed') and bool(targets)
            and all(path == expected or path.startswith(expected + '/') for path in targets))


def is_released(status, targets):
    return status in ('0', 'Open') and not targets
