from test_rmf_backend import setup
from repair_control import rmf_backend

node, robot, io = setup()
rmf_backend.POLL = 0.005
assert node.reservations.lock_zones(['lane_lift_1'], 'car_1', [])[0]

def stop_during_wait(_seconds):
    with node.lock:
        node.estop = True
        node.reservations.unlock_zones('car_1')

rmf_backend.time.sleep = stop_during_wait
assert not node.mover.go(robot, 'charge_B')
assert not io.requests(), f'E-stop allowed a new RMF request: {len(io.requests())}'
assert not node.reservations.transit, 'Request was never published but transit remains'
print('PASS: E-stop during zone wait inhibits request after unlock')
