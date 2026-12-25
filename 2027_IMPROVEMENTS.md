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

### Follow-up: real ROS 2 Jazzy

Built all five packages (`hexapod_interfaces`, `hexapod_locomotion`, `hexapod_description`, `hexapod_bringup`, `rplidar_ros`) in an isolated [RoboStack Jazzy](https://robostack.github.io/GettingStarted.html) environment on Linux. All eight project launch descriptions parsed. Real ROS 2 middleware, executables, topic serialization, TF, and SLAM Toolbox were exercised with synthetic sensor inputs and hardware permanently in dry-run.

Live testing reproduced the following issues and led to additional changes:

- The frontier planner selected a goal only 0.08 m from the robot, already inside its 0.18 m goal tolerance. It cleared and selected the same goal repeatedly. The planner now excludes visited or already-reached viewpoints, ranks inexpensive geometry before performing at most 12 information-gain raycasts per frontier by default, and retains the cached inflation map when occupancy is unchanged.
- The exploration launch overrode map freshness with a 60 s timeout. The default is now 5 s (approximately two SLAM map update periods plus margin). With reactive fallback disabled, missing, stale or future-dated maps stop frontier motion.
- A servo process once hung during concurrent ROS launch shutdown. The driver now closes hardware and destroys its node before shutting down the ROS context using ordinary Python signal handling; subsequent live suites shut down cleanly. The cloud runtime also reports restricted network-interface enumeration; Fast DDS local communication nevertheless worked.

Run the reusable integration tests separately from the mocked tests:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --merge-install --base-paths ros2 --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ROS_DOMAIN_ID=176 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RUN_HEXAPOD_ROS_TESTS=1 \
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -s ros2/hexapod_locomotion/test/test_ros2_live.py
```

Seven live tests cover locomotion command/odometry, malformed commands and timeout; a real SLAM map generated from synthetic LaserScan messages and obstacle/scan-loss stops; frontier movement and stale-map stop; QR image transport and calibrated observations; BNO055 register traffic and retry over an emulated UART; independent servo watchdog/reset; and timestamped QR-to-wall projection using real TF (the test marker mapped to approximately (2.00, 0.00) m).

These tests exercise ROS 2 integration, not Gazebo contact dynamics or real motors, wiring, LiDAR, camera and IMU. Treat the branch as a verified software baseline, not a certified or guaranteed physical safety system.

### Closed-loop maze navigation (ROS 2 Jazzy)

The earlier live suite exercised individual interfaces, not complete maze traversal. This follow-up runs the production explorer in a real local ROS 2 graph, with actual DDS LaserScan, OccupancyGrid, TF and Twist messages. A deterministic planar simulator computes ground-truth ray hits, updates an initially unknown grid from visible cells, and integrates the resulting Twist into the next pose. It advances the ROS clock and calls one control tick per simulated second; the earlier live suite validates the real timer/launch path. The simulator uses ideal odometry, not a SLAM estimator or a leg contact model. Grid resolution is 0.10 m, standard corridor width 1.50 m, ray range 4 m, and normal command limits are 0.018 m/s longitudinal and 0.012 m/s lateral. Exit success means coming within 0.40 m of the independently specified exit center; the exploration node is **not** told that coordinate.

On the previous revision (`e6e2d9e`), default launch-like settings reached only 2 of 7 connected test exits (straight and four-way) within 1,600 simulated seconds, and the four-way maze did not visit every branch. The corner and complex branch tests deadlocked, even though paths existed. The fixes are small:

- Progress detection now requires 0.03 m in 20 s instead of 0.08 m in 5 s (the latter demands 0.016 m/s, which exceeds the minimum and lateral walking speeds). A blocked scan can time out and replan.
- Reverse crab walking is enabled by default with the existing full-direction LiDAR guard; when reverse is explicitly disabled, a rear waypoint is no longer skipped and the robot turns toward it. Reactive wandering is opt-in in frontier mode, so it cannot indefinitely override an exhausted or blocked plan.
- Path suppression is applied to failed targets rather than blocking the common corridor of unrelated routes. Optional path-overlap memory expires and is restricted to nearby endpoints; it is disabled by default.
- Dijkstra's path begins at the start cell center, and a corner waypoint is only skipped within tolerance if the next segment is also safe from the **actual** robot pose. This fixed a repeated plan/clear loop in the multi-branch maze; the same check is used for return-home.

| Initially unknown maze | Exit reached | Time to exit (sim s) | Free space observed | Minimum wall clearance (m) |
|---|---:|---:|---:|---:|
| Straight | Yes | 184 | 100% | 0.639 |
| 90° corner | Yes | 405 | 100% | 0.453 |
| U-shaped return | Yes | 571 | 100% | 0.461 |
| T-junction with dead ends | Yes | 305 | 100% | 0.485 |
| Four-way junction | Yes | 329 | 100% | 0.505 |
| Closed loop | Yes | 405 | 100% | 0.453 |
| Complex multi-branch | Yes | 620 | 100% | 0.452 |
| Loop, active route blocked after 60 s | Yes | 600 | 100% | 0.448 |

All eight reachable cases passed the exit and map-coverage criteria; the complex maze visited all 13 corridor-tile centers after 2,079 simulated seconds. Total travel for the complex maze was 31.07 m; time-to-exit is not a shortest-path guarantee because an unknown maze must be explored. With a 90° initial heading, 12 mm Gaussian scan noise and five invalid beams per 180-beam scan, T-junction, loop and diagonal corridor all reached the exit and observed 100% of free cells. A disconnected exit and a 0.80 m corridor did not reach the exit; both returned zero Twist for the final 30 ticks. The narrow corridor is expected to be rejected by the 0.30 m modeled robot radius and 0.10 m safety margin (actual required width depends on map resolution, swept footprint, and localization uncertainty). The four known-map marker-goal tests separately verified arrival and stop at a 0.79–0.81 m standoff for corner, U-shaped and loop maps; the disconnected marker was rejected without motion. These inject the marker and initiate the existing return-home state; they do not test QR discovery in these simulated mazes. Exploration without a recognized target can continue after passing an exit.

Reproduce using a sourced ROS 2 Jazzy workspace with NumPy and pytest:

```bash
ROS_DOMAIN_ID=192 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RUN_HEXAPOD_MAZE_TESTS=1 \
  PYTHONPATH=ros2/hexapod_locomotion PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -m pytest -q -s ros2/hexapod_locomotion/test/test_ros2_mazes.py
```

All 17 maze regressions passed in 97.65 seconds of wall time. All five packages rebuilt, all eight project launch descriptions parsed, and the existing 68 mocked/unit tests and seven live ROS 2 integration tests passed again (25.81 s for the live suite). These are finite, repeatable cases, not a proof of solving arbitrary mazes. Actual SLAM loop closure, unreliable scans, changing map origin, foot slip, terrain, hardware stopping distance and nonplanar geometry need further validation. Frontier exploration is motivated by [Yamauchi's 1997 study](https://ieeexplore.ieee.org/document/613851); [Nav2 footprint and inflation guidance](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/inflation/) supports conservatively rejecting a corridor based on footprint clearance.

### Collision, stall, slip and yaw-drift stress testing

**What changed.** The earlier guard only checked a directional half-plane for translation. The updated guard validates an approximately 360° scan, consistent angle metadata, range bounds, timestamps and scan-to-body TF, with at least 90% valid beams and no invalid arc greater than 10°. It checks every transformed return against the circular swept footprint, including a conservative arc-deviation bound for simultaneous translation and yaw. Invalid data or out-of-limit commands stop motion; a return inside the modeled 0.30 m body radius latches a navigation fault. This is a proximity/contact-risk detector, not a physical bumper or force sensor. A return inside the 0.40 m inflated clearance but outside the actual body permits only a monotonically clearance-increasing, map-checked recovery. A hardware measurement of the full swept leg footprint is still required.

Stall recovery uses actual map-frame pose change rather than accepting commanded displacement. Translation and rotation are checked separately: 0.18 m commanded with less than 0.025 m observed displacement, or 0.30 rad commanded pure rotation with less than 0.12 rad of correctly signed rotation, triggers recovery; a command blocked by the footprint guard for three seconds also triggers it. The robot stops first, then selects a verified reverse/lateral direction (respecting configured motion limits), tries at most two movements at at most 0.012 m/s for at most 12 s each, and replans only after at least 0.04 m observed motion in the selected direction. New obstructions or lost pose/scan/map feedback stop recovery; no valid retreat or exhausted retries latch a stop. Reset with:

```bash
ros2 service call /lidar_open_space_explorer/reset_navigation_fault std_srvs/srv/Trigger '{}'
```

A reset requires a fresh valid scan and a clear modeled body footprint. It does not bypass map/pose/scan checks or the independent servo-driver watchdog. A localization jump invalidates active routes and visited/suppression memory before replanning. The unvisited-space search now considers reachable cells beyond the previous 3 m hard cutoff, preventing a premature end in a long branching maze.

**Slip and heading.** Gait odometry integrates commanded foot motion and can falsely report translation when feet slip. When SLAM Toolbox is enabled by the exploration launch, the explorer subscribes to its timestamped `/pose` scan-matching estimates for recovery progress, while current map-to-base TF still provides the body-frame vector to each waypoint. Missing initial scan pose prevents autonomous motion; stale scan-matching feedback prevents recovery and eventually stops unverified commanded motion. Scan matching is not independent ground truth and may itself be ambiguous in symmetric or featureless corridors. In crab mode, a bounded proportional heading correction uses `reference - measured map yaw` with a 0.02 rad deadband and 0.04 rad/s maximum correction; beyond 0.35 rad of error, translation pauses while attempting to reorient. Correction passes through the same LiDAR guard; if adding yaw would block an otherwise safe translation, that correction is deferred. The exploration launch sets locomotion's `external_heading_control` so its optional IMU PID cannot inject unguarded rotation after the explorer. Manual/core launch behavior is unchanged. Calibrated relative gyro odometry can separately be enabled with `locomotion_use_imu:=true locomotion_use_imu_for_odom:=true`; do not trust absolute magnetic yaw until validated.

**Measured stress results.** The closed-loop ROS 2 simulator uses real DDS messages and idealized raycast mapping plus simulated traction, yaw disturbance and scan-matched feedback sampled every three simulated seconds. The model integrates actual rather than commanded displacement, including cross-axis slip and missed movement. It also injects an odometry estimate that falsely moves while the robot is jammed. These are numerical stress tests, not Gazebo leg/contact dynamics or a measured physical friction profile.

| Case | Traction / cross-axis slip | Yaw drift (rad/s) | Outcome |
|---|---|---:|---|
| Straight | 60% / 0 | +0.015 | Exit reached; max yaw error 2.86° |
| Corner | 65% / +15% | -0.015 | Exit reached; max yaw error 2.86° |
| U-shaped | 70% / -12% | +0.012 | Exit reached; max yaw error 5.73°, one recovery |
| T-junction | 55% / +18% | +0.018 | Exit reached; max yaw error 3.44° |
| Loop | 65% / -12%, intermittent freeze | -0.015 | Exit reached; max yaw error 2.86° |
| Diagonal | 45% / +12% | +0.012 | Exit reached; max yaw error 2.29° |
| Temporary jam | 0 until reverse recovery, then 100% | 0 | One recovery; exit reached |
| T-junction, rotated start, noisy scan | 70% / +15% | -0.020 | Exit reached; max yaw error 3.82° |
| Diagonal, reversed start, noisy scan | 55% / -15% | +0.018 | Exit reached; max yaw error 3.44° |
| Active loop branch blocked, noisy scan | 70% / +12% | +0.015 | Rerouted to exit; max yaw error 2.86° |
| Permanent jam, spin without translation, false moving odometry | Complete translation loss | 0 or +0.012 | Bounded retries; latched zero velocity |
| Missing scan-matched feedback | 100% until feedback loss | 0 | Safe stop, no blind recovery |
| Drift exceeding control authority (both signs) | 90% | ±0.070 | Safe latched stop, no exit claim |

Every reachable disturbance case observed 100% of the visible free-space map and reached the independently specified exit; not every corridor center had to be visited. The isolated temporary jam reached the exit in 206 simulated seconds versus 184 seconds without jam. All positive disturbance cases retained at least 0.424 m modeled wall clearance. Severe yaw disturbance exceeds the configured 0.04 rad/s turn authority and cannot be guaranteed correctable. No finite test proves all real outcomes.

The final regression passed **140 unit/callback tests, 33 closed-loop ROS 2 maze/stress tests, and seven live ROS 2 integration tests**. All five packages built and all eight launch descriptions parsed. The deterministic fault suite additionally tests malformed, missing, stale and future scans and maps; full-circle/rear/rotated sensor collision geometry, invalid range gaps at scan seams, invalid TF and occupancy origin, command saturation, pose jumps, manual reset, bounded retry budget, recovery interruption and high yaw error. It includes 5,760 all-bearing/body-intrusion checks plus 3,000 randomized translational and 2,000 curved swept-footprint comparisons against independently sampled motion. The real SLAM Toolbox launch regression verifies the scan-matched pose topic, heading-controller ownership and navigation fault reset; software tests cannot certify physical collision safety. For technical context see [Nav2 PoseProgressChecker](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/controller_server_plugins/pose_progress_checker/), [Nav2 Collision Monitor](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/), [SLAM Toolbox source](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_common.cpp) and [Macenski and Jambrecic (2021)](https://doi.org/10.21105/joss.02783). For the real robot, measure the actual yaw bias, calibrated foot placement, contact slip, scan-matching reliability and stopping distance using marked reference locations and independent video/pose measurements before increasing speed or tightening the clearance.

### Continuous maze motion and command smoothness

The earlier explorer stopped at the end of each frontier target even when another safe target was immediately available. A zero Twist resets the locomotion gait state, so these short artificial pauses can repeatedly return the legs toward their neutral stance. The navigator now performs at most one immediate replanning handoff per control tick, continues directly along a valid next route, and retains a return-home path until it actually becomes invalid. It does not skip a corner without validating the next segment.

The outgoing velocity vector is limited to 0.025 m/s² translational acceleration and 0.12 rad/s² rotational acceleration using the elapsed control time (startup parameters `max_linear_accel_mps2` and `max_turn_accel_rad_s2`). The map-heading controller uses a continuous angular deadband. Both the requested and smoothed motions are checked against the LiDAR swept footprint, and interpolated frontier motion is also checked against the current map over the next control interval. Invalid feedback, an obstacle, a navigation fault, an exhausted plan or a completed mission still stops immediately; smoothing never delays an emergency stop. The existing locomotion gait phase runs continuously while a nonzero command persists, and its foot-speed limiter still bounds foot position changes.

A controlled comparison used the same initially unknown mazes, raycast world, configured speeds, and 5 Hz simulation tick on the prior recovery revision and the smoothed revision. A stop/start event counts a moving-to-zero transition before first exit arrival (not deliberate final stopping); peak acceleration is the largest change of consecutive nonzero-command output velocities divided by the tick time, including startup from zero and excluding deliberate safety deceleration.

| Maze | Stops before exit, previous → new | Peak commanded acceleration, previous → new | Time to exit, previous → new |
|---|---:|---:|---:|
| Straight | 17 → 0 | 0.090 → 0.025 m/s² | 177.8 → 176.4 s |
| T-junction | 18 → 0 | 0.090 → 0.025 m/s² | 266.0 → 263.2 s |

The new motion commands reduce the observed acceleration peak by 72.2% and eliminate those unnecessary stop/start transitions, while maintaining the simulated footprint clearance. At the actual 10 Hz controller rate, both cases again recorded zero pre-exit stop/start events and 0.025 m/s² peak acceleration (176.2 s and 263.1 s to exit). All 35 closed-loop maze cases, 142 unit/callback tests and seven live ROS 2 integration tests passed again after smoothing; all ten recoverable slip/drift cases still reached the exit, with at least 0.425 m modeled clearance and at most 9.17° heading deviation. Extreme disturbances still safely latched a stop. Tight corners, real hazards, and recovery may still require stops; no software-only test can guarantee a physically jitter-free robot. Repeat on hardware at low speed with a controlled maze and a ROS bag of `/cmd_vel`, `/odom`, `/scan`, `/pose`, `/imu/data_raw` and `/servo_targets`; compare actual body motion to commands before increasing speed or reducing the safety margin.

### Navigation status LEDs

The existing seven-pixel WS2812-compatible LED matrix now consumes a navigation-state heartbeat (`/explorer/navigation_state`) and the actual guarded `cmd_vel` topic, including manual velocity commands. The exploration launch enables this behavior by default and leaves the legacy QR/arm-command behavior unchanged; navigation state takes precedence over QR color changes.

- **Yellow:** idle, disabled, blocked/faulted, missing or stale status/command, or unresolved goals. A stopped robot is not automatically complete.
- **Pulsing red:** nonzero commanded velocity, including recovery and manual motion. Red intensity varies between 20% and 100% in a full 500 ms cycle, evaluated every 25 ms; the configured global brightness still applies.
- **Green:** the verified return-home mission is done, or fresh mapping/localization has exhausted reachable frontier and eligible unvisited goals for two seconds without suppressed goals. This is completion of the **reachable** map, not a claim that an unknown disconnected exit was found. Actual movement overrides green. A changed map invalidates the completion evidence and is rechecked before green resumes.

The existing LED hardware backend and GRB conversion are reused ([Worldsemi WS2812B datasheet](https://www.world-semi.com/web/userfiles/productfile/WS2812B_V5WDatasheet_V6.1_EN.pdf)); at seven pixels, updating at 40 Hz is well within the data transmission timing. The launch respects `servo_dry_run` for LED output. The `/led_matrix/rgb` topic publishes the commanded RGB bytes for inspection even in dry-run mode. Real DDS tests observed yellow, a repeated 0.5 s red pulse, green, manual-motion override, and stale-heartbeat fallback. In a closed-loop straight maze the exit was reached at 171 simulated seconds, and complete status was asserted at 209 seconds only after reachable exploration exhausted. No actual LED electrical output or optical color was measured.

The separate [BNO055 validation](BNO055_VALIDATION.md) distinguishes relative gyroscope contribution from absolute magnetic heading and documents the 22 sensor stress cases, corrections and physical acceptance criteria. With the IMU hardware explicitly enabled, calibrated relative gyro yaw odometry is now enabled by default in the exploration launch; magnetic heading is not used by the autonomous map-heading controller. The combined regression passed 170 unit/callback tests, 36 closed-loop maze tests and eight real ROS 2 integration tests (214 total). All five packages rebuilt.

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
