from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from suction.grip_state import SuctionCommand


class View:
    def __init__(self):
        self.status = 'Open'
        self.targets = []
        self.actions = []

    def apply_gripper_action(self, action):
        self.actions.append(action)

    def get_surface_gripper_status(self):
        return [self.status]

    def get_gripped_objects(self):
        return [self.targets]


def test_physical_attachment_waits_for_expected_target():
    view = View()
    close = SuctionCommand(view, '/World/box', True)
    assert close.step()[0] == 'running'
    view.status = 'Closed'
    view.targets = ['/World/other']
    assert close.step()[0] == 'unexpected_target'
    view.targets = ['/World/box/collision']
    assert close.step()[0] == 'done'
    assert view.actions == [[1.0]]


def test_physical_release_requires_open_and_no_targets():
    view = View()
    release = SuctionCommand(view, '/World/box', False)
    view.targets = ['/World/box']
    assert release.step()[0] == 'running'
    view.targets = []
    assert release.step()[0] == 'done'
    assert view.actions == [[-1.0]]
