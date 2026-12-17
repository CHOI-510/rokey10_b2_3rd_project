"""ROS heartbeat transport for the isolated three-host demo profile."""

import json
import time

from std_msgs.msg import String

LEASE_SECONDS = 4.0
TOPIC = '/repair_demo/session'


class SessionLink:
    def __init__(self, node, role, *, callback_group=None):
        self.role = role
        self.state = None
        self.peers = {}
        self.publisher = node.create_publisher(String, f'{TOPIC}/{role}', 10)
        self.subscriptions = [
            node.create_subscription(
                String, f'{TOPIC}/{peer}', lambda message, peer=peer: self._receive(peer, message),
                10, callback_group=callback_group,
            )
            for peer in ('gpu', 'ops', 'vision') if peer != role
        ]

    def _receive(self, peer, message):
        try:
            epoch, phase = json.loads(message.data)
            if not isinstance(epoch, str) or not isinstance(phase, str):
                return
        except (TypeError, ValueError):
            return
        self.peers[peer] = (epoch, phase, time.monotonic())

    def get(self, peer):
        packet = self.peers.get(peer)
        if packet is not None and time.monotonic() - packet[2] < LEASE_SECONDS:
            return packet[:2]
        return None

    def send(self, epoch, phase):
        self.state = (epoch, phase)

    def heartbeat(self):
        state = self.state
        if state is not None:
            self.publisher.publish(String(data=json.dumps(state)))
