"""Validate all Common destinations and L1 stop/release through actual ROS and RMF."""

import json
import math
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from repair_common.rmf_graph import load
from repair_interfaces.msg import SystemStatus
from repair_interfaces.srv import Summon
from std_srvs.srv import SetBool


def main():
    run = Path(sys.argv[1])
    locations = load(run / 'common/locations.yaml')['locations']
    rclpy.init()
    node = rclpy.create_node('l1_fake_all')
    seen = {'robot': None, 'pose': None, 'active': False}

    def pose(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        seen['pose'] = p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def wait(predicate, label, seconds=75):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return
        raise TimeoutError(f'{label}: {seen}')

    def call(client, msg):
        if not client.wait_for_service(timeout_sec=8):
            raise RuntimeError(f'{client.srv_name} absent')
        future = client.call_async(msg)
        wait(future.done, client.srv_name, 10)
        return future.result()

    def set_speed(speed):
        response = call(params, SetParameters.Request(parameters=[
            Parameter('speed', value=float(speed)).to_parameter_msg()]))
        assert all(item.successful for item in response.results)

    def go(place):
        end = time.monotonic() + 15
        while True:
            answer = call(summon, Summon.Request(robot_id='robot1', location=place))
            if answer.accepted:
                return
            if '작업 중' not in answer.message or time.monotonic() > end:
                raise AssertionError(answer.message)
            rclpy.spin_once(node, timeout_sec=0.1)

    def arrived(place):
        robot = seen['robot']
        p = seen['pose']
        wanted = locations[place]
        return (p is not None and robot is not None and robot.location == place and not seen['active']
                and math.dist(p[:2], (wanted['x'], wanted['y'])) < 0.15
                and abs(math.remainder(p[2] - wanted['yaw'], math.tau)) < 0.15)

    def record(record):
        print(json.dumps(record), flush=True)
        with (run / 'measurements.jsonl').open('a') as stream:
            stream.write(json.dumps(record) + '\n')

    node.create_subscription(PoseWithCovarianceStamped, '/robot1/amcl_pose', pose, 10)
    node.create_subscription(SystemStatus, '/control/status',
                             lambda msg: seen.update(robot=next(iter(msg.robots), None)), 10)
    qos = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(GoalStatusArray, '/robot1/move_to/_action/status', lambda msg: seen.update(
        active=any(goal.status in (1, 2, 3) for goal in msg.status_list)), qos)
    summon = node.create_client(Summon, '/robot/summon')
    estop = node.create_client(SetBool, '/control/estop')
    params = node.create_client(SetParameters, '/robot1/fake_move_to_server/set_parameters')
    try:
        wait(lambda: arrived('charge_A'), 'initial charger')
        set_speed(25)
        for place in ['charge_B', *[n for n in locations if n not in ('charge_B', 'charge_A')], 'charge_A']:
            start = time.monotonic()
            go(place)
            wait(lambda: arrived(place), place)
            record({'case': 'arrived', 'place': place, 'elapsed_wall_s': time.monotonic() - start,
                    'pose_m_m_rad': seen['pose']})

        set_speed(0.25)
        go('charge_B')
        wait(lambda: seen['active'] and math.dist(seen['pose'][:2], (-15.5, -7.7)) > 0.1, 'moving to cancel')
        assert call(estop, SetBool.Request(data=True)).success
        wait(lambda: not seen['active'], 'MoveTo canceled')
        held = seen['pose']
        until = time.monotonic() + 1.5
        wait(lambda: time.monotonic() >= until, 'stationary window')
        drift = math.dist(held[:2], seen['pose'][:2])
        assert drift < 0.03
        assert call(estop, SetBool.Request(data=False)).success
        set_speed(25)
        go('charge_A')
        wait(lambda: arrived('charge_A'), 'resume to charger')
        record({'case': 'estop_resume', 'stop_observation_wall_s': 1.5, 'drift_m': drift})
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
