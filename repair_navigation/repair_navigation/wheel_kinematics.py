"""Generic mecanum forward kinematics; robot coefficients are supplied externally.

``wheel_rate_matrix`` maps body twist [vx, vy, wz] in m/s,m/s,rad/s to
ordered wheel angular rates in rad/s. Four wheel rows and rank three are
required. No geometry or wheel order is assumed by this module.
"""
import math

import numpy as np


WHEEL_COUNT = 4


def validate_wheel_names(names):
    names = tuple(str(name) for name in names)
    if len(names) != WHEEL_COUNT or any(not name for name in names):
        raise ValueError('wheel_names must contain exactly four non-empty joint names')
    if len(set(names)) != WHEEL_COUNT:
        raise ValueError('wheel_names must be unique')
    return names


def reorder_joint_values(joint_names, values, wheel_names):
    """Return the four values in configured wheel order or raise on bad input."""
    wheel_names = validate_wheel_names(wheel_names)
    if len(joint_names) != len(values) or len(set(joint_names)) != len(joint_names):
        raise ValueError('JointState names/values lengths differ or names are duplicated')
    index = {name: i for i, name in enumerate(joint_names)}
    missing = [name for name in wheel_names if name not in index]
    if missing:
        raise ValueError(f'missing wheel joints: {missing}')
    result = np.asarray([values[index[name]] for name in wheel_names], dtype=float)
    if not np.all(np.isfinite(result)):
        raise ValueError('wheel joint values must be finite')
    return result


class MecanumKinematics:
    """Pseudoinverse solver for an externally calibrated wheel-rate matrix."""

    def __init__(self, wheel_rate_matrix):
        matrix = np.asarray(wheel_rate_matrix, dtype=float)
        # ROS 2 parameters support primitive arrays, not nested arrays. Accept a
        # row-major flat 12-vector from YAML and reshape it to the 4x3 Jacobian.
        if matrix.shape == (WHEEL_COUNT * 3,):
            matrix = matrix.reshape((WHEEL_COUNT, 3))
        if matrix.shape != (WHEEL_COUNT, 3) or not np.all(np.isfinite(matrix)):
            raise ValueError('wheel_rate_matrix must be a finite 4x3 matrix or row-major 12-value vector')
        if np.linalg.matrix_rank(matrix) < 3:
            raise ValueError('wheel_rate_matrix must have rank 3')
        self.matrix = matrix
        self.inverse = np.linalg.pinv(matrix)

    def forward(self, wheel_rates):
        rates = np.asarray(wheel_rates, dtype=float)
        if rates.shape != (WHEEL_COUNT,) or not np.all(np.isfinite(rates)):
            raise ValueError('wheel_rates must contain four finite rad/s values')
        twist = self.inverse @ rates
        if not np.all(np.isfinite(twist)):
            raise ValueError('kinematics produced a non-finite body twist')
        return tuple(float(value) for value in twist)  # vx m/s, vy m/s, wz rad/s

    def inverse_kinematics(self, vx, vy, wz):
        twist = np.asarray([vx, vy, wz], dtype=float)
        if not np.all(np.isfinite(twist)):
            raise ValueError('body twist must be finite')
        return self.matrix @ twist


def interval_seconds(previous_stamp, current_stamp, max_dt):
    """Validate stamps in seconds. Return None for first/backward/large intervals."""
    if previous_stamp is None:
        return None
    previous_stamp, current_stamp, max_dt = map(float, (previous_stamp, current_stamp, max_dt))
    if not all(map(math.isfinite, (previous_stamp, current_stamp, max_dt))) or max_dt <= 0:
        raise ValueError('timestamps must be finite and max_dt must be positive')
    dt = current_stamp - previous_stamp
    return dt if 0 < dt <= max_dt else None


def classify_interval(previous_stamp, current_stamp, max_dt):
    """Classify an encoder timestamp interval for safe integration."""
    if previous_stamp is None:
        if not math.isfinite(float(current_stamp)) or float(current_stamp) <= 0:
            raise ValueError('current timestamp must be finite and positive')
        return 'first', None
    previous_stamp, current_stamp, max_dt = map(float, (previous_stamp, current_stamp, max_dt))
    if not all(map(math.isfinite, (previous_stamp, current_stamp, max_dt))) or max_dt <= 0:
        raise ValueError('timestamps must be finite and max_dt must be positive')
    dt = current_stamp - previous_stamp
    if dt <= 0:
        return 'backward', None
    if dt > max_dt:
        return 'excessive', dt
    return 'valid', dt


def integrate_body_twist(x, y, yaw, vx, vy, wz, dt):
    """Integrate one constant body-frame twist sample into a planar world pose."""
    values = tuple(map(float, (x, y, yaw, vx, vy, wz, dt)))
    if not all(map(math.isfinite, values)) or dt < 0:
        raise ValueError('pose, twist and non-negative dt must be finite')
    c, s = math.cos(yaw), math.sin(yaw)
    next_x = x + (c * vx - s * vy) * dt
    next_y = y + (s * vx + c * vy) * dt
    next_yaw = math.atan2(math.sin(yaw + wz * dt), math.cos(yaw + wz * dt))
    return next_x, next_y, next_yaw
