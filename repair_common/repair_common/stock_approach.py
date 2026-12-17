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
