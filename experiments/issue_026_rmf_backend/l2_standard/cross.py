import json
import math
import sqlite3
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from repair_interfaces.srv import Summon
from rmf_traffic_msgs.msg import NegotiationNotice, NegotiationConclusion, NegotiationAck, ItinerarySet
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict

run = Path(sys.argv[1])
rclpy.init()
node = rclpy.create_node('l2_standard_motion_probe')
client = node.create_client(Summon, '/robot/summon')
database = sqlite3.connect(f'{(run / "control.db").as_uri()}?mode=ro', uri=True)
latest = {}
traffic = []
robots = ('robot1', 'robot2')
phase = ''
with (run/'measurements.jsonl').open('w', buffering=1) as output:
    def event(kind, **values):
        output.write(json.dumps(dict(kind=kind, phase=phase, wall=time.monotonic(), **values), default=list) + '\n')

    def odom(msg, rid):
        v = msg.twist.twist.linear
        latest[rid] = time.monotonic(), math.hypot(v.x, v.y)
        event('odom', robot=rid, ros_s=msg.header.stamp.sec + msg.header.stamp.nanosec/1e9,
              speed_m_s=latest[rid][1], xy=[msg.pose.pose.position.x, msg.pose.pose.position.y])

    def schedule(msg, kind):
        traffic.append((phase, kind))
        event(kind, data=message_to_ordereddict(msg))

    for rid in robots:
        node.create_subscription(Odometry, f'/{rid}/odometry/filtered', lambda m,rid=rid: odom(m,rid), qos_profile_sensor_data)
    for kind, cls in [('negotiation_notice', NegotiationNotice), ('negotiation_conclusion', NegotiationConclusion),
                      ('negotiation_ack', NegotiationAck), ('itinerary_set', ItinerarySet)]:
        node.create_subscription(cls, f'/rmf_traffic/{kind}', lambda m,kind=kind: schedule(m,kind), 100)

    def execute(label, requests):
        global phase
        phase = label
        floor = database.execute('SELECT COALESCE(MAX(rowid),0) FROM rmf_requests').fetchone()[0]
        assert client.wait_for_service(timeout_sec=15)
        # Registration precedes commissioning and the DDS Control Action clients.
        until = time.monotonic() + 2
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        names = node.get_node_names_and_namespaces()
        assert all(names.count(('move_to_server', f'/{rid}')) == 1 for rid in robots), names
        futures = [client.call_async(Summon.Request(robot_id=rid, location=loc)) for rid,loc in requests]
        for future in futures:
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            assert future.done() and future.result().accepted, str(future.result())
        event('submitted', pair=requests)
        end = time.monotonic() + 165
        prior = time.monotonic()
        overlap = 0.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if all(r in latest and now-latest[r][0] < .35 and latest[r][1] > .03 for r in robots):
                overlap += min(now-prior, .1)
            prior = now
            rows = database.execute('SELECT robot_id,destination,phase,final_status,released_at FROM rmf_requests WHERE rowid>?', (floor,)).fetchall()
            if len(rows) == len(requests) and all(row[4] is not None for row in rows):
                result = dict(bookings=rows, simultaneous_wall_s=overlap,
                              notices=traffic.count((label,'negotiation_notice')),
                              conclusions=traffic.count((label,'negotiation_conclusion')),
                              acks=traffic.count((label,'negotiation_ack')))
                event('result', **result)
                print(label, json.dumps(result), flush=True)
                assert all(row[3] == 'completed' for row in rows), rows
                return overlap
        event('timeout', bookings=rows, simultaneous_wall_s=overlap)
        raise TimeoutError((label, rows))

    overlap = execute('T2_short', [('robot1','charge_C'), ('robot2','charge_D')])
    assert overlap > 0, 'No simultaneous measured movement'
    execute('T3', [('robot1','charge_B'), ('robot2','charge_A')])
    assert ('T3','negotiation_notice') in traffic and ('T3','negotiation_conclusion') in traffic
