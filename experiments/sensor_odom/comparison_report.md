# P1 sensor odometry workstream

| Run ID | Coverage | Result | Limitation |
|---|---|---|---|
| `run_20261212T142559424139Z_jeong-xps_sensor_odom_1e3f5e37` | Gaussian range-noise helper, synthetic scan | PASS: 6 CPU tests | No Isaac/PhysX measurement |
| `run_20261212T142653578020Z_jeong-xps_sensor_odom_1cf89851` | Python compile + synthetic scan | PASS: 6 CPU tests and py_compile | No ROS graph or simulation run |
| `run_20261212T150824855217Z_jeong-xps_sensor_odom_679d26f3` | P0 regression + mecanum kinematics + odom comparator | PASS: P0 106, P1 20 CPU tests, py_compile | Synthetic coefficients/data only; run artifact had duplicate snapshot basename, source copy added with recovery note |
| `run_20261212T151056304670Z_jeong-xps_sensor_odom_5e6dba51` | CPU colcon build and install | PASS: build and both console entrypoints installed | No Isaac runtime |
| `run_20261212T150131598695Z_jeong-xps_sensor_odom_ec6439ae` | sensor launch with unset robot coefficients | PASS: rejected with explicit configuration error | Runtime graph not started |

Noise test uses a seeded synthetic RNG; no real sensor data or tuning values are represented. Sigma is configured by `--physics-lidar-noise-sigma` in meters and defaults to 0. Runtime publication remains GPU_VALIDATION_PENDING.

Generic pseudoinverse mecanum kinematics and the `wheel_states` to `wheel/odom` CPU node are implemented; the wheel node never publishes TF. Synthetic tests cover straight, lateral, rotation, diagonal, inverse-kinematics round trip, joint mapping/missing data, timestamp handling, and integration. **Real robot joint names and matrix coefficients remain unconfirmed and intentionally unset** in `params/wheel_kinematics.yaml`; sensor launch rejects this incomplete config.

`sensor_odom:=false` remains default. Sensor mode uses separate `ekf_sensor.yaml`; EKF alone publishes `odom→base_link`, and GT odom is excluded from sensor fusion. The odometry comparison tool supports common-time interpolation/alignment and CSV/JSON/PNG output. CPU colcon build/install passed.

Not implemented: Isaac IMU graph/publication, simulator `JointState` publication from wheel joints, per-robot sensor graph runtime validation, and P2 four-robot review. The odometry node consumes `JointState`, but the simulator source graph is pending. GPU_VALIDATION_PENDING: inspect actual USD wheel parameters and validate sensors, timestamps/QoS, EKF, TF/Nav2 and multi-robot operation. No tuning or real/simulated physics result is claimed.
