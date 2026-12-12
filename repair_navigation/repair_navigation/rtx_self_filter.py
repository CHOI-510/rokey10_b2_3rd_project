"""Filter an RTX LaserScan using object paths resolved for the same beams."""

from copy import deepcopy
from dataclasses import dataclass
from math import isfinite, nan
from typing import Optional, Sequence, Tuple


@dataclass(frozen=True)
class BeamReturns:
    """RTX returns in LaserScan index order, from one sensor and one scan.

    The producer must resolve paths from the same RTX returns that generated
    the scan. An unknown object is represented by None. The ROS frame alone
    cannot distinguish robots because their TF frame names are identical.
    """

    namespace: str
    stamp: Tuple[int, int]
    frame_id: str
    ranges: Sequence[float]
    prim_paths: Sequence[Optional[str]]


class RtxSelfFilter:
    def __init__(self, namespace: str, robot_prim: str):
        self.namespace = namespace.strip('/')
        self.robot_prim = robot_prim.rstrip('/')
        if not self.namespace or not self.robot_prim.startswith('/') or not self.robot_prim[1:]:
            raise ValueError('A robot namespace and absolute robot prim path are required')
        self.prim_prefix = self.robot_prim + '/'

    def apply(self, scan, returns: BeamReturns):
        """Keep the raw scan intact and mark verified self hits as unknown."""
        stamp = scan.header.stamp
        count = len(scan.ranges)
        if (
            returns.namespace.strip('/') != self.namespace
            or returns.stamp != (stamp.sec, stamp.nanosec)
            or returns.frame_id != scan.header.frame_id
            or len(returns.ranges) != count
            or len(returns.prim_paths) != count
        ):
            return scan

        masked_ranges = list(scan.ranges)
        changed = False
        for index, (distance, measured, prim) in enumerate(
            zip(scan.ranges, returns.ranges, returns.prim_paths)
        ):
            if (
                prim is not None
                and (prim == self.robot_prim or prim.startswith(self.prim_prefix))
                and isfinite(distance)
                and scan.range_min <= distance <= scan.range_max
                and distance == measured
            ):
                # Infinity would imply a clear ray through the occluding link.
                masked_ranges[index] = nan
                changed = True

        if not changed:
            return scan
        filtered = deepcopy(scan)
        filtered.ranges = masked_ranges
        return filtered
