"""Subscribe to role-specific cameras and expose honest model availability."""

import os

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from repair_common.config_loader import ConfigLoader, load_cctv, load_robots
from .role_contracts import OUTPUT_CONTRACTS, navigation_inputs, surveillance_inputs


class RoleStatus(Node):
    def __init__(self, role, inputs):
        super().__init__(f'{role}_vision', namespace='/vision')
        self.role = role
        self.inputs = inputs
        config = ConfigLoader().load('vision/streams.yaml')[role]
        model = self.declare_parameter('weights', os.getenv(config['model_env'], '')).value
        self.model_state = 'BACKEND NOT IMPLEMENTED' if os.path.isfile(model) else 'MODEL MISSING'
        self.latest = {}
        self.status = self.create_publisher(DiagnosticArray, f'/vision/{role}/status', 10)
        for camera, topic in inputs.items():
            self.create_subscription(Image, topic, self._receiver(camera), qos_profile_sensor_data)
        self.create_timer(1.0, self.publish_status)

    def _receiver(self, camera):
        def record(image):
            self.latest[camera] = image.header
        return record

    def publish_status(self):
        report = DiagnosticArray()
        report.header.stamp = self.get_clock().now().to_msg()
        output, message, frame = OUTPUT_CONTRACTS[self.role]
        for camera, topic in self.inputs.items():
            header = self.latest.get(camera)
            sample = f'{header.stamp.sec}.{header.stamp.nanosec:09d}' if header else 'unseen'
            report.status.append(DiagnosticStatus(
                level=DiagnosticStatus.ERROR, name=f'{self.role}/{camera}', hardware_id=camera,
                message=self.model_state, values=[
                    KeyValue(key='image_topic', value=topic),
                    KeyValue(key='last_capture_stamp', value=sample),
                    KeyValue(key='input_frame', value=header.frame_id if header else ''),
                    KeyValue(key='reserved_output_topic', value=output),
                    KeyValue(key='output_type', value=message),
                    KeyValue(key='output_frame', value=frame),
                ]))
        self.status.publish(report)


def run(role):
    rclpy.init()
    node = None
    try:
        if role == 'navigation':
            suffix = ConfigLoader().load('vision/streams.yaml')['navigation']['image_suffix']
            inputs = navigation_inputs(load_robots()['active'], suffix)
        else:
            inputs = surveillance_inputs(load_cctv())
        node = RoleStatus(role, inputs)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
