"""Workstation discharge motion and settling checks."""

def place_side(self, _SIDE_FRONT_VIA_Q):
    return [
        ('table_side_fwd', lambda: self.m.goto_joints(_SIDE_FRONT_VIA_Q)),
        ('place_side_above', lambda: self._goto_side_place(0.0, 0.14)),
        ('place_side_down', lambda: self._goto_side_place(0.0, 0.015)),
        ('open', lambda: self.m.gripper(False)),
        ('release', self._release),
        ('place_side_back', lambda: self._goto_side_place(-0.14, 0.015)),
        ('place_side_up', lambda: self._goto_side_place(-0.14, 0.15)),
        ('verify_place', self._verify_place),
        ('table_side_end', lambda: self.m.goto_joints(_SIDE_FRONT_VIA_Q)),
        ('home', self.m.home),
    ]


def place_top(self, _TABLE_CLEAR_Q):
    return [
        ('table_clear_fwd', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
        ('above', lambda: self._goto_place(self.arm['approach_height'])),
        ('down', lambda: self._goto_place(0.0)),
        ('open', lambda: self.m.gripper(False)),
        ('release', self._release),
        ('up', lambda: self._goto_place(self.arm['approach_height'])),
        ('verify_place', self._verify_place),
        ('table_clear_end', lambda: self.m.goto_joints(_TABLE_CLEAR_Q)),
        ('home', self.m.home),
    ]


def place_direct(self):
    return [
        ('above', lambda: self._goto_place(self.arm['approach_height'])),
        ('down', lambda: self._goto_place(0.0)),
        ('open', lambda: self.m.gripper(False)),
        ('release', self._release),
        ('up', lambda: self._goto_place(self.arm['approach_height'])),
        ('verify_place', self._verify_place),
        ('home', self.m.home),
    ]
