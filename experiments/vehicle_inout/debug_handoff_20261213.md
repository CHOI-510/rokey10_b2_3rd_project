# Vehicle in/out handoff · updated 2026-12-14

- Branch: `feat-vehicle-inout` tracking `origin/main`; no commits or pushes.
- Vehicle feature changes remain uncommitted. On 2026-12-13 the shutdown handoff made no code changes; changes were made in this 2026-12-14 continuation.
- Isaac Sim and the ROS fake equipment bridges started for our 2026-12-14 tests are stopped. No Isaac process remains active.
- User report: Isaac closed after pressing car entry. `/tmp/run_sim.log` for the GUI run ends with normal `Simulation App Shutting Down`, with no Python traceback. ROS history records `car_1 enter lift_1` followed by an Isaac response timeout.
- A controlled headless entry attempt also ended without a Kit crash dump or Python traceback. `/tmp/vehicle_crash_repro.log` and Kit log `~/isaacsim/kit/logs/Kit/Isaac-Sim Python/5.1/kit_20261213_175741.log` end at app shutdown. The timing coincided with sending `car_1 enter lift_1`, but the cause is not established.
- Older crash report `crash_2026-12-13_14-59-56_11836.txt` predates these attempts; its `lastCommand` concerns RTX ROS2 LaserScan graph creation and is not evidence for this vehicle failure.
- Previous feature checks: `py_compile`, `./test.sh` (106 passed), and offline USD route check (0 swept-AABB overlaps). No PhysX vehicle motion has passed.

## 2026-12-14 continuation results

- Fixed the entry shutdown: `_spawn()` used `Usd.PrimRange` without importing `Usd`. Added the missing import and exception containment with traceback logging for vehicle `start()` / `step()`.
- To provide a drivable lift entrance, both configured lift spawns now request a runtime lower target at 8 mm pad-bottom clearance. The source USD remains untouched and all four pad colliders remain enabled. Measured offline pad Z is 0.008–0.048 m for both lifts.
- Headless PhysX, `ROS_DOMAIN_ID=137`: `car_1 enter lift_1` completed at `(-2.004, 7.037)`, yaw `88.96°`. The equipment bridge returned `ok` for lift_1 raise and lower while the car was on the lift. This verifies command completion; continuous car pose/tilt during lift travel was not recorded.
- `car_1 exit parking_1` began but the bridge returned its 120 s wall timeout without an Isaac completion response. The car’s final pose and route phase were not captured, so the exit failure cause is unresolved. Do not increase the timeout as a workaround.
- Later read-only inspection of the still-running earlier GUI session recovered a bad reverse trace from `/tmp/vehicle_reverse_bad_heading_20261214.log`: its exit goal was `(17,-3)` (pre-reverse-entry route); it wandered to `(7.941,4.387)`, yaw `-104.62°`, then stopped. The reverse controller had treated `_angle_delta(yaw, yaw + pi)` as the absolute travel heading; that expression is always `-pi`. It is now changed to `yaw + pi`, and the latest source builds exit from `reversed(entry)`.
- Neither that controller correction nor reverse-entry exit has been tested in PhysX yet. The active older Isaac process must be closed and restarted to load them.
- A follow-up Isaac startup using `run_isaac.sh --headless --robots robot1 --play-on-start` did not finish scene initialization after 3 minutes and was stopped. Log: `/tmp/vehicle_motion_diag_20261214.log` (45,594 bytes, local only). No second Isaac instance remains running.
- Static Python/regression run on 2026-12-14: `py_compile`, `./test.sh` (106 passed), and `git diff --check` passed. Run: `experiments/vehicle_inout/run_20261214T005426375488Z_IsaacSim01_vehicle_inout_239c6eb9/`.
- Raw PhysX log: `/tmp/vehicle_entry_lowpads_20261214.log` (48,850 bytes, local only). It contains entry, raise/lower, and exit start records. It does not contain a sampled exit pose.

## Resume here

1. Restart exactly one Isaac Sim GUI with `ROS_DOMAIN_ID=137` to load the new settings. The current `VehicleMotion` prints pose/speed/phase/progress every 5 simulation seconds.
2. Verify that exit retraces entry waypoints in reverse gear, lift_1/lift_2 stop at the outside spawn, and there are no collisions or bridge timeouts.
3. Test lift_2 entry/exit, stop behavior, car tilt and clearance, then the existing GUI action flow. Until those pass, do not claim the feature complete or open a PR.
4. Keep source USDs and other owners' code untouched; preserve new logs outside the repository and add reviewed run reports and measured data to the issue comparison.

Diagnostic logs remain local at `/tmp/run_sim.log`, `/tmp/vehicle_crash_repro.log`, and `~/isaacsim/kit/logs/Kit/Isaac-Sim Python/5.1/kit_20261213_{174857,175209,175741}.log`; preserve them before another run overwrites `/tmp/run_sim.log`.
