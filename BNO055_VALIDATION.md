Author: Sanat Konda  
Date: 2026-12-25  
Purpose: Document sensor fault injection results, IMU contribution to odometry, and remaining physical validation.

# BNO055 validation

## Findings and minimal fixes

- BNO055 UART decoding matches the Bosch datasheet: acceleration is 100 LSB/(m/s²), gyro is 16 LSB/(°/s), magnetic field is 16 LSB/µT, quaternion is 2¹⁴ LSB/unit. ROS publishes SI units and x/y/z/w quaternion order.
- Previously, NDOF trusted the calibrated fusion output whenever magnetic field magnitude was within 15–80 µT. A nearby magnetic source can rotate a 50 µT field without changing its magnitude, so that test alone cannot establish heading. The publisher now cross-checks fused orientation against gyro quaternion propagation and additionally uses the existing 25% reference-field and acceleration-consistency thresholds. A rejected sample does not reset the reference; the gyro continues propagating the prior accepted quaternion, and magnetic heading remains untrusted until agreement returns.
- Gyro calibration is distinct from magnetic calibration. An unavailable/uncalibrated gyro is advertised through the ROS covariance sentinel and excluded from locomotion's heading and odometry correction. Both arrival and sensor timestamp must remain fresh; replay is rejected. A cached calibration read is forced on the first measurement. The magnetic covariance remains independent of valid gyro data.
- With `use_imu=true` and `use_imu_for_odom=true`, gyro-measured yaw rate replaces gait-model yaw rate in odometry. This detects physical rotations even when the gait commands zero yaw. It cannot measure steady translational foot slippage: x/y odometry still integrates gait velocity and therefore needs SLAM/localization correction. Absolute magnetometer yaw is not injected into odometry.
- The exploration launch keeps IMU hardware opt-in (`locomotion_use_imu:=true`), but relative gyro odometry now defaults on whenever that IMU is enabled; set `locomotion_use_imu_for_odom:=false` for a comparison. Keep magnetic heading hold out of autonomous navigation until hardware verification establishes its reliability. The maze planner should use LiDAR/map-relative navigation.
- The 15–80 µT range is only a coarse engineering screen (Earth's typical field is 25–65 µT). The 25° innovation and 25% reference thresholds are engineering parameters requiring validation, not guaranteed Bosch limits. A slowly rotating field, distorted field present at startup, long disruption, gyro bias, incorrect quaternion convention or mounting can still degrade the estimate. A finite timestamp also cannot diagnose every possible sensor register freeze.

## Reproducible tests

`PYTHONPATH=ros2/hexapod_locomotion python -m pytest -q ros2/hexapod_locomotion/test/test_bno055_stress.py` passed all 22 deterministic cases (ROS messages/hardware mocked, production callbacks executed).

- Five signed yaw rates from -0.5 to +0.5 rad/s, 200 clean and 100 corrupted samples each, plus recovery. Every persistent 90° equal-norm magnetic jump rejected, the simulated true yaw tracked within 1e-7 rad (idealized gyro), clean conditions reacquired. Reference-norm excursions, out-of-range fields, excessive acceleration and calibration loss rejected.
- Raw AMG complementary mode was also tested with ±0.5 rad/s rotations through the ±π wrap, 700 clean plus 100 equal-norm corrupted observations per direction. Both tests passed; invalid startup magnetic readings no longer initialize the absolute reference, an unavailable gyro cannot advance relative yaw, and invalid horizontal magnetic information or insufficient accelerometer/magnetometer calibration removes magnetic trust. Raw-mode calibration availability depends on sensor mode/configuration; these tests emulate calibrated register data, not physical calibration in AMG.
- 15 combinations of real body yaw (-0.35 to +0.35 rad/s) and gyro bias (-0.01, 0, +0.01 rad/s), 500 cycles each. Ideal gyro yaw error zero within floating-point tolerance; ±0.01 rad/s bias gives 0.1 rad (5.73°) error over 10 seconds. Gait-only estimate stays zero without commanded motion, missing the entire rotation. Replay, delayed samples and unavailable gyro do not drive odometry.
- Real ROS 2 Jazzy graph with UART pseudo-terminal emulating BNO055 registers: the expanded `test_bno055_on_real_ros_graph_with_uart_emulator` (1 pass, 6 deselected) verified burst decoding, transport retry after bus overrun, odometry rate, 90° equal-norm disturbance rejection, gyro calibration loss/fallback and recovery. This uses real ROS DDS/messages and actual serial protocol code, but generated sensor registers.
- Integrated verification: 170 unit/callback tests (including the 22 BNO055 stress cases), 36 closed-loop maze tests and eight real ROS 2 integration tests passed. The five packages rebuilt. No physical IMU, servo, foot contact or real LiDAR measurements were collected.

## Physical acceptance before relying on the IMU

Rigidly mount the sensor, verify REP-103/145 axes and a known clockwise/counterclockwise turn, keep wiring and high-current motors away from the sensor, calibrate with the assembled robot and measure bias over repeated stationary periods. Compare logged IMU/odometry against LiDAR scan matching and independently known yaw in motors-off/on trials, inclines, sustained slip and deliberate magnetic perturbations; record yaw error and yaw-trust states over time. The quaternion gate conservatively rejects inconsistent full 3D orientation; its threshold and orientation convention require this physical check. Keep a safe LiDAR-only fallback: magnetic north differs from true north, and planar body-z gyro is an approximation to world yaw rate when tilted. An external reference is necessary for long-term heading/position accuracy.

## Primary sources

- [Bosch BNO055 datasheet, rev. 1.8](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf), sections 3.6 (output units/orientation), 3.10 (calibration), 4.3.54 (CALIB_STAT) and 4.7 (UART).
- [ROS REP-145: IMU sensor conventions](https://github.com/ros-infrastructure/rep/blob/master/rep-0145.rst), including frame alignment, units and unavailable data covariance.
- [NOAA NCEI geomagnetism FAQ](https://www.ncei.noaa.gov/products/geomagnetism-frequently-asked-questions), typical Earth field magnitude and declination.
- [Bloesch et al., Robotics: Science and Systems 2012, State Estimation for Legged Robots](https://www.roboticsproceedings.org/rss08/p03.html), experimental state estimator fusing joint kinematics and IMU with explicit ground-contact constraints; demonstrates why neither an unaided gyro nor commanded gait alone establishes full pose.
