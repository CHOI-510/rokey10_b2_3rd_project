"""Independent image inputs, diagnostics and reserved outputs for visual consumers."""


from repair_common import names


def navigation_inputs(robots, image_suffix):
    return {robot_id: names.ns(robot_id, image_suffix) for robot_id in robots}


def surveillance_inputs(cctv):
    return {camera['id']: camera['topic'] for camera in cctv['cameras']}


OUTPUT_CONTRACTS = {
    'navigation': ('/vision/navigation/obstacles', 'vision_msgs/msg/Detection3DArray', 'robot base frame'),
    'surveillance': ('/vision/surveillance/tracks', 'vision_msgs/msg/Detection3DArray', 'map'),
}
