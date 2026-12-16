"""Bind a robot controller to its existing World and configuration."""

from .robot_context import RobotContext


def robot_contexts(world, scene_config):
    return [RobotContext(world, robot, scene_config) for robot in scene_config['robots']]
