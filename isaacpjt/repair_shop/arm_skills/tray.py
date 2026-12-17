"""Onboard loading and retrieval motion plans."""

def load_top(self, _TABLE_CLEAR_Q, _BASE_TRAY_VIA_Q):
    return [
        ('lift_clear', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
        ('tray_via', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
        ('base_tray_high', lambda: self._goto_base_tray(0.55)),
        ('base_tray_above', lambda: self._goto_base_tray(0.14)),
        ('base_tray_down', lambda: self._goto_base_tray(self._tray_release_height())),
        ('base_tray_open', lambda: self.m.gripper(False)),
        ('base_tray_up', lambda: self._goto_base_tray(0.15)),
        ('tray_return_via', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
        ('mark_base_tray', self._mark_in_base_tray),
    ]


def load_side(self, _SIDE_FRONT_VIA_Q, _SIDE_REAR_VIA_Q):
    return [
        ('side_lift_clear', lambda: self.m.goto_joints(_SIDE_FRONT_VIA_Q)),
        ('side_tray_via', lambda: self.m.goto_joints(_SIDE_REAR_VIA_Q)),
        ('side_tray_above', lambda: self._goto_side_base_tray(0.0, 0.15)),
        ('side_tray_down', lambda: self._goto_side_base_tray(0.0, 0.015)),
        ('side_tray_open', lambda: self.m.gripper(False)),
        ('side_tray_back', lambda: self._goto_side_base_tray(-0.13, 0.015)),
        ('side_tray_up', lambda: self._goto_side_base_tray(-0.13, 0.16)),
        ('side_return_via', lambda: self.m.goto_joints(_SIDE_REAR_VIA_Q)),
        ('mark_base_tray', self._mark_in_base_tray),
    ]


def retrieve_top(self, _BASE_TRAY_VIA_Q):
    return [
        ('open_pre', lambda: self.m.gripper(False)),
        ('tray_pick_via', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
        ('tray_pick_above', lambda: self._goto_base_tray_item(0.14)),
        ('tray_pick_down', lambda: self._goto_base_tray_item(0.0)),
        ('tray_pick_close', lambda: self.m.gripper(True)),
        ('tray_pick_grab', self._grab_from_tray),
        ('tray_pick_lift', lambda: self._goto_base_tray_item(0.18)),
        ('tray_pick_check', self._check_toolbox_regrasp),
        ('tray_pick_clear', lambda: self.m.goto_joints(_BASE_TRAY_VIA_Q)),
    ]


def retrieve_side(self, _SIDE_REAR_VIA_Q):
    return [
        ('open_pre', lambda: self.m.gripper(False)),
        ('tray_side_via', lambda: self.m.goto_joints(_SIDE_REAR_VIA_Q)),
        ('tray_side_pre_high', lambda: self._goto_side_tray_item(-0.13, 0.13)),
        ('tray_side_pre', lambda: self._goto_side_tray_item(-0.13, 0.0)),
        ('tray_side_in', lambda: self._goto_side_tray_item(0.0, 0.0)),
        ('tray_side_close', lambda: self.m.gripper(True)),
        ('tray_side_grab', self._grab_from_tray),
        ('tray_side_lift', lambda: self._goto_side_tray_item(0.0, 0.20)),
        ('tray_side_clear', lambda: self.m.goto_joints(_SIDE_REAR_VIA_Q)),
    ]
