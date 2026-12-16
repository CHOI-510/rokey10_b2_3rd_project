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


class SuctionCommand:
    """One physical action and a matching attachment ACK, reusable in any sequencer."""

    def __init__(self, view, expected, close):
        self.view, self.expected, self.close = view, expected, close
        self.sent = False

    def step(self):
        if not self.sent:
            self.view.apply_gripper_action([1.0 if self.close else -1.0])
            self.sent = True
        status, targets = read_attachment(self.view)
        if self.close and targets and any(
                path != self.expected and not path.startswith(self.expected + '/') for path in targets):
            return 'unexpected_target', status, targets
        ok = is_attached(status, targets, self.expected) if self.close else is_released(status, targets)
        return ('done' if ok else 'running'), status, targets
