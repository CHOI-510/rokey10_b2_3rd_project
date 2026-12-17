"""Top and side grasp plans using the existing physical grasp primitives."""

def top_grasp(self, _TABLE_CLEAR_Q):
    return [
        ('open_pre', lambda: self.m.gripper(False)),
        ('table_clear', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
        ('above', lambda: self._goto_item(self.arm['approach_height'])),
        ('down', lambda: self._goto_item(0.0)),
        ('close', lambda: self.m.gripper(True)),
        ('grab', self._grab),
        ('lift', lambda: self._goto_item(self.arm['lift_height'])),
        ('check', self._check_grasp),
    ]


def side_grasp(self, _SIDE_FRONT_VIA_Q):
    return [
        ('open_pre', lambda: self.m.gripper(False)),
        ('side_clear', lambda: self.m.goto_joints(_SIDE_FRONT_VIA_Q)),
        ('side_pre_high', lambda: self._goto_side_item(-0.15, 0.10)),
        ('side_pre', lambda: self._goto_side_item(-0.15, 0.0)),
        ('side_in', lambda: self._goto_side_item(0.0, 0.0)),
        ('close', lambda: self.m.gripper(True)),
        ('grab', self._grab_side),
        ('lift', lambda: self._goto_side_item(0.0, 0.16)),
        ('check', self._check_grasp),
    ]
