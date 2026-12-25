Author: Sanat Konda
Date: 2026-12-25
Purpose: Document the 2027_Improvements changes, verification evidence, design rationale, and remaining physical validation requirements.

# 2027 Improvements

Baseline: SpinMove, commit `1f9908601fb013673095ece1417d8aab69a5d518`. The arm and legacy vendor code are unchanged.

## Design changes

- **Locomotion:** tested quaternion mounting and freshness checks, continuous bounded foot transitions, physically consistent tripod and wave stance travel, actual loop timestamps, strict IK feasibility and invalid-pose odometry rejection. Raw gait odometry remains a model estimate, not measured motion. Default absolute IMU heading is disabled pending calibration; optional relative gyro integration avoids yaw jumps.
- **Hardware:** all 18 servo targets must be complete, finite, fresh, and inside calibrated joint bounds. Positions on `/servo_targets` are now radians; calibration and PWM conversion remain in degrees internally. I2C register writes use one auto-increment block per channel, with unchanged commands suppressed. The timeout latches a fault and holds the last pose; an operator can reset it with `ros2 service call /servo_driver/reset_fault std_srvs/srv/Trigger {}`. Automatically removing power may collapse the robot, so it does not do that.
- **Navigation:** weighted Dijkstra replaces BFS/DFS, with obstacle inflation, no diagonal corner cutting, suppression memory, corner-preserving paths, current-map segment validation and a common LiDAR footprint/staleness guard for every autonomous explorer command. Missing or invalid directional measurements prevent motion. Explicit manual or scripted `cmd_vel` publishers are not covered by the explorer's guard.
- **Mission:** QR spin and automatic return-home are opt-in, with a measured gyro angle, no-progress/stale-feedback abort and SLAM left active. Text detections remain available; map marking now requires time-aligned LiDAR, calibrated camera intrinsics, optical-frame TF and a corresponding QR bearing. This prevents fabricating a marker from an unrelated forward ray.
- **Bringup:** hardware output defaults to dry-run, including calibration. The RPLIDAR submodule points to its existing pinned upstream ROS 2 commit and initializes with a clean recursive clone.

## Verification

The tests are deterministic simulations of production callbacks and protocol behavior with fake ROS messages, clocks, TF, and hardware; they do not substitute for a real ROS graph, Gazebo dynamics, or hardware-in-loop validation.

```bash
git submodule update --init --recursive
python3 -m venv /tmp/hexapod-test
source /tmp/hexapod-test/bin/activate
pip install pytest pyyaml pyflakes numpy opencv-python-headless
PYTHONPATH=ros2/hexapod_locomotion python -m pytest -q ros2/hexapod_locomotion/test/test_{gait_math,yaw_control,yaw_filter,robustness}.py
python -m pyflakes ros2/hexapod_locomotion ros2/hexapod_bringup ros2/hexapod_description ros2/hexapod_interfaces
```

Result: 68 tests passed on Python 3.12; pyflakes, compileall, and git whitespace validation passed. The RPLIDAR submodule was initialized successfully at its pinned commit.

Coverage: both gaits and six motion profiles (3,000 controller ticks); 100 reproducibly randomized grids and weighted path checks; negative/rotated grid coordinates; frontier suppression and map invalidation; scan blockage, missing/stale TF, rear/rotated-sensor hazards and invalid commands; calibrated IMU transforms, stale/replayed samples, raw UART retries and BNO055 units; impossible IK; atomic target validation, watchdog/reset and I2C failures; QR bearing association and real OpenCV decoding; an explorer-to-locomotion-to-servo callback-chain simulation with sudden obstacle appearance.

The cloud test environment does not have ROS 2 or the physical robot. Treat this branch as a verified software baseline, not a certified or guaranteed physical safety system.

## First hardware validation

1. Build using the robot's ROS 2 distribution and run `ros2 launch hexapod_bringup exploration_stack.launch.py servo_dry_run:=true`. Check TF trees, scan timestamps, command/odometry topics and target positions before enabling motion.
2. Measure the 18 joint endpoints, actual I2C timing, maximum swept footprint, stopping latency, calibrated servo pulse limits and physical gait displacement. Configure joint limits and collision radius to those measurements; start with the robot supported, with an accessible independent emergency stop.
3. Verify the IMU mounting transform and magnetic calibration. Recorded magnetometer fields exceed the normal Earth-field range; absolute heading must stay disabled until independently verified. For QR spin, explicitly enable the IMU bringup and verify relative gyro, safe rotation clearance and acquisition timestamps.
4. Calibrate the camera with valid CameraInfo, publish measured camera optical-frame extrinsics, and compare projected QR positions with ground truth. Without these inputs marker localization deliberately fails closed.

## References

- [PCA9685 datasheet](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf): PWM register auto-increment and output-on-STOP behavior.
- [Bosch BNO055 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf): UART, scaling and absolute/relative fusion modes.
- [NOAA geomagnetic FAQ](https://www.ncei.noaa.gov/products/geomagnetism-frequently-asked-questions): terrestrial field intensity.
- [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst), [REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst), [JointState](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/JointState.msg), [LaserScan](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg): frames, units, timestamp and measurement semantics.
- [Bloesch et al., RSS 2012](https://www.roboticsproceedings.org/rss08/p03.html): contact-aided legged state estimation. A future upgrade requires measured joint/contact feedback, not additional open-loop filters.
- [Yamauchi, 1997](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/yamauchi_frontiers.pdf): frontier exploration and obstacle avoidance.
- [Nav2 Collision Monitor](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/): footprint-based motion gating; the implemented guard uses a conservative circular swept footprint, not a safety-certified monitor.
- [OpenCV calibration/PnP](https://docs.opencv.org/4.13.0/d5/d1f/calib3d_solvePnP.html): calibrated image geometry. This branch performs bearing-to-LiDAR association rather than claiming full tag pose from unknown physical tag size.
