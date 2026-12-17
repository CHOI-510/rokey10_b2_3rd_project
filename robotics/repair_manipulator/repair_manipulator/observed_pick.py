"""Validate the unchanged PickPlace goal before handing off a camera observation."""
import math
import re

from repair_common.names import base_frame

_ITEM = re.compile(r'[a-zA-Z][a-zA-Z0-9_]*\Z')


def observed_pick_command(item, pose, robot_id, now_ns, max_age_s):
    if not _ITEM.fullmatch(item):
        raise ValueError('invalid_item')
    if not robot_id or pose.header.frame_id != base_frame(robot_id):
        raise ValueError('wrong_pose_frame')
    stamp = pose.header.stamp
    age_s = (now_ns - stamp.sec * 10**9 - stamp.nanosec) / 1e9
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 10**9 or (stamp.sec == 0 and stamp.nanosec == 0):
        raise ValueError('missing_observation_stamp')
    if not math.isfinite(max_age_s) or not 0 <= age_s <= max_age_s:
        raise ValueError('stale_or_future_observation')
    p = pose.pose.position
    q = pose.pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('nonfinite_pose')
    if not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=1e-3):
        raise ValueError('invalid_pose_quaternion')
    return f'pick_cv {item} {stamp.sec} {stamp.nanosec} ' + ' '.join(map(str, values))
