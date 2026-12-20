"""Stock survey and #79 dock geometry in the shared map frame."""
import math


def offset_xy(x, y, yaw, forward, left=0.):
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * forward - s * left, y + s * forward + c * left


def stock_dock(center_xy, yaw, arm_forward, reach):
    """Keep the shelf normal and place the arm one working reach from the box."""
    x, y = offset_xy(*center_xy, yaw, -(arm_forward + reach))
    return x, y, yaw


def stock_front_camera(base_xy, center_xy, reach, height):
    dx, dy = (center_xy[i] - base_xy[i] for i in range(2))
    yaw = math.atan2(dy, dx)
    return (*offset_xy(*base_xy, yaw, reach), height), yaw


def stock_retreat(dock):
    """#79 withdrawal target, with heading unchanged."""
    x, y, yaw = dock
    return (*offset_xy(x, y, yaw, -0.70), yaw)


SUCTION_KIND = {'stock_box_l': 'L', 'stock_box_s': 'S'}


def suction_fits_trip(items, capacity):
    """Return True if all suction box items fit inside one trip template."""
    kinds = [SUCTION_KIND.get(item, item) for item in items]
    if not kinds or any(kind not in ('L', 'S') for kind in kinds):
        return False
    need_l, need_s = kinds.count('L'), kinds.count('S')
    return any(need_l <= list(tpl).count('L') and need_s <= list(tpl).count('S') for tpl in capacity)
