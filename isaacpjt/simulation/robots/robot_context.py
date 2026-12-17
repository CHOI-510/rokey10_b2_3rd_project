"""Runtime references for a robot in the composed stage."""

from dataclasses import dataclass


@dataclass(frozen=True)
class RobotContext:
    world: object
    robot_config: dict
    scene_config: dict
