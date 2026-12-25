# Author: Sanat Konda
# Date: 2026-12-25
# Purpose: Validate real ROS 2 launch files, DDS topics, TF and sensor interfaces with hardware disabled.
import contextlib
import math
import os
import signal
import subprocess
import tempfile
import time

import pytest

pytestmark = pytest.mark.skipif(os.environ.get('RUN_HEXAPOD_ROS_TESTS') != '1',
                                reason='Set RUN_HEXAPOD_ROS_TESTS=1 in a built ROS 2 workspace.')
rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster


@contextlib.contextmanager
def launch(package, file, **arguments):
    env = dict(os.environ)
    with tempfile.TemporaryFile(mode='w+') as log:
        args = [f'{key}:={str(value).lower() if isinstance(value, bool) else value}'
                for key, value in arguments.items()]
        if file.endswith('.launch.py'):
            command = ['ros2', 'launch', package, file, *args]
        else:
            from ament_index_python.packages import get_package_prefix
            executable = os.path.join(get_package_prefix(package), 'lib', package, file)
            command = [executable, '--ros-args', *[part for arg in args for part in ('-p', arg)]]
        process = subprocess.Popen(command,
                                   stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True, env=env)
        try:
            yield process
            assert process.poll() is None, 'Launch exited before test completed'
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            log.seek(0)
            output = log.read()
            print(output[-10000:])
            assert 'process has died' not in output and 'Traceback (most recent call last)' not in output, output[-10000:]


@pytest.fixture
def probe():
    rclpy.init()
    node = rclpy.create_node('hexapod_live_test')
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def wait(node, predicate, seconds=15, publish=None):
    end = time.monotonic() + seconds
    next_publish = 0.0
    while time.monotonic() < end:
        if publish and time.monotonic() >= next_publish:
            publish()
            next_publish = time.monotonic() + .1
        rclpy.spin_once(node, timeout_sec=.05)
        if predicate():
            return
    pytest.fail('Timed out waiting for expected real ROS 2 graph/behavior')


def listen(node, msg_type, topic, qos=10):
    messages = []
    node.create_subscription(msg_type, topic, messages.append, qos)
    return messages


def graph_has(node, *names):
    return set(names).issubset({n for n, _ in node.get_node_names_and_namespaces()})


def moving(command):
    return abs(command.linear.x) + abs(command.linear.y) + abs(command.angular.z) > 1e-5


def synthetic_scan(node, obstacle=False, room=False):
    msg = LaserScan()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = 'laser'
    msg.angle_min = -math.pi
    msg.angle_increment = 2 * math.pi / 360
    msg.angle_max = msg.angle_min + 359 * msg.angle_increment
    msg.range_min, msg.range_max = .15, 8.
    msg.scan_time = .1
    if obstacle:
        msg.ranges = [.25] * 360
    elif room:
        # Closed rectangular room at origin, not claimed as a physics simulator.
        msg.ranges = [min(2.4 / max(abs(math.cos(a)), 1e-6),
                          1.8 / max(abs(math.sin(a)), 1e-6))
                      for a in (msg.angle_min + i*msg.angle_increment for i in range(360))]
    else:
        msg.ranges = [math.inf] * 360
    return msg


def test_core_real_topics_and_timeout(probe):
    with launch('hexapod_locomotion', 'hexapod_core.launch.py',
                servo_dry_run=True, use_imu=False):
        targets = listen(probe, JointState, '/servo_targets')
        odom = listen(probe, Odometry, '/odom')
        cmd = probe.create_publisher(Twist, '/cmd_vel', 10)
        wait(probe, lambda: graph_has(probe, 'locomotion', 'servo_driver') and targets and odom)
        neutral = list(targets[-1].position)
        assert len(neutral) == 18 and all(0 <= p <= math.pi for p in neutral)
        velocity = Twist()
        velocity.linear.x = .025
        wait(probe, lambda: odom[-1].pose.pose.position.x > .01 and
             any(math.dist(neutral, m.position) > .01 for m in targets[-20:]),
             publish=lambda: cmd.publish(velocity))
        bad = Twist()
        bad.linear.x = math.nan
        cmd.publish(bad)
        wait(probe, lambda: not moving(odom[-1].twist.twist)
             and math.dist(neutral, targets[-1].position) < .01)
        assert all(math.isfinite(p) for m in targets for p in m.position)
        # A separate real service exists even when hardware output is disabled.
        client = probe.create_client(Trigger, '/servo_driver/reset_fault')
        wait(probe, client.service_is_ready)
        future = client.call_async(Trigger.Request())
        wait(probe, future.done)
        assert future.result().success


def test_exploration_real_scan_and_slam(probe):
    from std_msgs.msg import UInt8MultiArray
    with launch('hexapod_bringup', 'exploration_stack.launch.py',
                servo_dry_run=True, launch_lidar=False, launch_camera=False,
                launch_led_matrix=True, launch_qr_wall_marker=False,
                enable_slam_toolbox=True, locomotion_use_imu=False,
                explorer_mode='reactive'):
        commands = listen(probe, Twist, '/cmd_vel')
        rgb = listen(probe, UInt8MultiArray, '/led_matrix/rgb')
        targets = listen(probe, JointState, '/servo_targets')
        maps = listen(probe, OccupancyGrid, '/map')
        scan_poses = listen(probe, PoseWithCovarianceStamped, '/pose')
        publisher = probe.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        wait(probe, lambda: graph_has(probe, 'lidar_open_space_explorer', 'locomotion',
                                      'servo_driver', 'slam_toolbox','led_matrix') and commands and targets)
        wait(probe,lambda: rgb and tuple(rgb[-1].data)==(255,255,0))
        for node_name, parameter in [('locomotion','external_heading_control'),
                                     ('locomotion','use_imu_for_odom'),
                                     ('lidar_open_space_explorer','require_scan_pose_feedback'),
                                     ('led_matrix','dry_run')]:
            params = probe.create_client(GetParameters, f'/{node_name}/get_parameters')
            wait(probe, params.service_is_ready)
            result = params.call_async(GetParameters.Request(names=[parameter]))
            wait(probe, result.done)
            assert result.result().values[0].bool_value
        wait(probe, lambda: bool(scan_poses and maps and maps[-1].info.width > 0 and
                                any(v >= 65 for v in maps[-1].data) and
                                any(v == 0 for v in maps[-1].data)),
             seconds=35, publish=lambda: publisher.publish(synthetic_scan(probe, room=True)))
        wait(probe, lambda: any(moving(c) for c in commands[-5:]),
             publish=lambda: publisher.publish(synthetic_scan(probe, room=True)))
        wait(probe,lambda: rgb and rgb[-1].data[0]>0 and tuple(rgb[-1].data[1:])==(0,0),
             publish=lambda:publisher.publish(synthetic_scan(probe)))
        wait(probe, lambda: len(commands) >= 5 and not any(moving(c) for c in commands[-5:]),
             publish=lambda: publisher.publish(synthetic_scan(probe, obstacle=True)))
        wait(probe,lambda: rgb and tuple(rgb[-1].data)==(255,255,0),
             publish=lambda:publisher.publish(synthetic_scan(probe, obstacle=True)))
        # Intrusion inside the modeled body latches a stop until an operator clears it.
        reset = probe.create_client(Trigger, '/lidar_open_space_explorer/reset_navigation_fault')
        wait(probe, reset.service_is_ready)
        future = reset.call_async(Trigger.Request())
        wait(probe, future.done, publish=lambda: publisher.publish(synthetic_scan(probe, obstacle=True)))
        assert not future.result().success
        wait(probe, lambda: len(commands) >= 10 and not any(moving(c) for c in commands[-5:]),
             publish=lambda: publisher.publish(synthetic_scan(probe)))
        for _ in range(3):
            publisher.publish(synthetic_scan(probe))
            rclpy.spin_once(probe, timeout_sec=.1)
        future = reset.call_async(Trigger.Request())
        wait(probe, future.done, publish=lambda: publisher.publish(synthetic_scan(probe)))
        assert future.result().success
        # Resume only after reset, then stop publishing to exercise timeout.
        wait(probe, lambda: moving(commands[-1]), publish=lambda: publisher.publish(synthetic_scan(probe)))
        wait(probe, lambda: len(commands) >= 5 and not any(moving(c) for c in commands[-5:]))
        assert all(len(m.position) == 18 for m in targets)


def test_frontier_with_real_map_and_tf(probe):
    with launch('hexapod_bringup', 'exploration_stack.launch.py',
                servo_dry_run=True, launch_lidar=False, launch_camera=False,
                launch_led_matrix=False, launch_qr_wall_marker=False,
                enable_slam_toolbox=False, locomotion_use_imu=False,
                explorer_mode='frontier', explorer_reactive_fallback=False):
        commands = listen(probe, Twist, '/cmd_vel')
        scan_pub = probe.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        map_pub = probe.create_publisher(OccupancyGrid, '/map', 10)
        broadcaster = StaticTransformBroadcaster(probe)
        transform = TransformStamped()
        transform.header.stamp = probe.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        transform.transform.translation.x = 1.
        transform.transform.translation.y = 1.
        transform.transform.rotation.w = 1.
        broadcaster.sendTransform(transform)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = 60
        grid.info.resolution = .05
        grid.info.origin.orientation.w = 1.
        grid.data = [0 if x < 40 else -1 for y in range(60) for x in range(60)]

        def publish_map():
            grid.header.stamp = probe.get_clock().now().to_msg()
            map_pub.publish(grid)
            scan_pub.publish(synthetic_scan(probe))

        wait(probe, lambda: graph_has(probe, 'lidar_open_space_explorer') and commands)
        wait(probe, lambda: any(moving(c) for c in commands[-5:]), seconds=8, publish=publish_map)
        # No fresh map: even excellent scans may not override disabled fallback.
        wait(probe, lambda: len(commands) >= 5 and not any(moving(c) for c in commands[-5:]),
             seconds=12, publish=lambda: scan_pub.publish(synthetic_scan(probe)))


def test_qr_real_ros_image_transport(probe):
    import cv2
    from cv_bridge import CvBridge
    from sensor_msgs.msg import CameraInfo, Image

    with launch('hexapod_locomotion', 'qr_detection.launch.py',
                start_camera=False, republish_same_text=True):
        texts = listen(probe, String, '/qr_code/text')
        observations = listen(probe, String, '/qr_code/observation')
        image_pub = probe.create_publisher(Image, '/image_raw', qos_profile_sensor_data)
        info_pub = probe.create_publisher(CameraInfo, '/camera_info', qos_profile_sensor_data)
        encoded = cv2.QRCodeEncoder_create().encode('red')
        encoded = cv2.copyMakeBorder(encoded, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        image = cv2.resize(encoded, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)
        message = CvBridge().cv2_to_imgmsg(cv2.cvtColor(image, cv2.COLOR_GRAY2BGR), encoding='bgr8')
        info = CameraInfo()
        info.width, info.height = message.width, message.height
        info.k = [200., 0., info.width/2, 0., 200., info.height/2, 0., 0., 1.]
        info.d = [0.] * 5
        info.distortion_model = 'plumb_bob'

        def publish():
            info.header.frame_id = message.header.frame_id = 'camera_optical'
            info.header.stamp = message.header.stamp = probe.get_clock().now().to_msg()
            info_pub.publish(info)
            image_pub.publish(message)

        wait(probe, lambda: graph_has(probe, 'qr_code_detector'))
        wait(probe, lambda: any(m.data == 'red' for m in texts) and observations, publish=publish)
        import json
        state = json.loads(observations[-1].data)
        assert state['text'] == 'red' and state['frame_id'] == 'camera_optical'
        assert abs(state['ray'][0]) < .1 and abs(state['ray'][1]) < .1


def test_bno055_on_real_ros_graph_with_uart_emulator(probe):
    import pty
    import select
    import struct
    import threading
    import tty
    from sensor_msgs.msg import Imu

    master, slave = pty.openpty()
    tty.setraw(slave)
    done = threading.Event()
    requests = []
    retry = [False]
    registers = bytearray(256)
    registers[0] = 0xA0
    registers[8:26] = struct.pack('<hhhhhhhhh', 0, 0, 981, 800, 0, 0, 0, 0, 16)
    registers[32:40] = struct.pack('<hhhh', 16384, 0, 0, 0)
    registers[0x35] = 0xFF

    def emulator():
        pending = bytearray()
        while not done.is_set():
            if not select.select([master], [], [], .05)[0]:
                continue
            pending.extend(os.read(master, 256))
            while len(pending) >= 4:
                if pending[0] != 0xAA:
                    del pending[0]
                    continue
                _, op, reg, length = pending[:4]
                size = 4 if op == 1 else 4 + length
                if len(pending) < size:
                    break
                packet = bytes(pending[:size])
                del pending[:size]
                requests.append((op, reg, length))
                if op == 0:
                    registers[reg:reg+length] = packet[4:]
                    os.write(master, b'\xee\x01')
                elif reg == 8 and not retry[0]:
                    retry[0] = True
                    os.write(master, b'\xee\x07')
                else:
                    os.write(master, bytes([0xBB, length]) + registers[reg:reg+length])

    thread = threading.Thread(target=emulator, daemon=True)
    thread.start()
    try:
        with launch('hexapod_locomotion', 'hexapod_core.launch.py',
                    servo_dry_run=True, use_imu=True, use_imu_for_odom=True,
                    imu_uart_port=os.ttyname(slave), imu_startup_still_time_sec=0.,
                    show_imu_data=False):
            messages = listen(probe, Imu, '/imu/data_raw')
            odom = listen(probe, Odometry, '/odom')
            wait(probe, lambda: len(messages) >= 5 and len(odom) >= 5, seconds=25)
            assert retry[0] and requests.count((1, 8, 18)) >= 2
            assert messages[-1].linear_acceleration.z == pytest.approx(9.81)
            assert messages[-1].angular_velocity.z == pytest.approx(math.radians(1))
            assert messages[-1].orientation.w == pytest.approx(1.)
            wait(probe, lambda: abs(odom[-1].twist.twist.angular.z - math.radians(1)) < .001)
            # Same field magnitude, 90-degree heading jump, and unchanged gyro.
            wait(probe, lambda: messages[-1].orientation_covariance[8] < .1)
            registers[14:20] = struct.pack('<hhh', 0, 800, 0)
            registers[32:40] = struct.pack('<hhhh', 11585, 0, 0, 11585)
            wait(probe, lambda: messages[-1].orientation_covariance[8] >= .1)
            assert abs(messages[-1].orientation.z) < .1
            assert odom[-1].twist.twist.angular.z == pytest.approx(math.radians(1), abs=.001)
            registers[0x35] = 0xC3  # System/mag calibrated, gyro/accel not.
            wait(probe, lambda: messages[-1].angular_velocity_covariance[0] == -1.)
            wait(probe, lambda: abs(odom[-1].twist.twist.angular.z) < .001)
            registers[14:20] = struct.pack('<hhh', 800, 0, 0)
            registers[32:40] = struct.pack('<hhhh', 16384, 0, 0, 0)
            registers[0x35] = 0xFF
            wait(probe, lambda: messages[-1].orientation_covariance[8] < .1)
            wait(probe, lambda: abs(odom[-1].twist.twist.angular.z - math.radians(1)) < .001)
    finally:
        done.set()
        thread.join(2)
        os.close(master)
        os.close(slave)


def test_real_servo_watchdog_latch_and_reset(probe):
    from rcl_interfaces.msg import Log
    from hexapod_locomotion.calibration_store import JOINT_NAMES

    with launch('hexapod_locomotion', 'servo_driver', dry_run=True, apply_offsets=False):
        logs = listen(probe, Log, '/rosout')
        pub = probe.create_publisher(JointState, '/servo_targets', 10)
        reset = probe.create_client(Trigger, '/servo_driver/reset_fault')
        wait(probe, lambda: graph_has(probe, 'servo_driver') and pub.get_subscription_count() > 0)
        msg = JointState()
        msg.name = list(JOINT_NAMES)
        msg.position = [math.pi/2] * 18

        def publish():
            msg.header.stamp = probe.get_clock().now().to_msg()
            pub.publish(msg)

        def faults():
            return sum('Servo command timeout' in m.msg for m in logs)

        publish()
        wait(probe, lambda: faults() == 1, seconds=5)
        publish()  # stale fault remains latched despite fresh data
        wait(probe, reset.service_is_ready)
        future = reset.call_async(Trigger.Request())
        wait(probe, future.done)
        assert future.result().success
        publish()
        wait(probe, lambda: faults() == 2, seconds=5)


def test_live_qr_marker_time_and_frame_association(probe):
    import json

    with launch('hexapod_bringup', 'exploration_stack.launch.py',
                servo_dry_run=True, launch_lidar=False, launch_camera=False,
                launch_led_matrix=False, launch_qr_wall_marker=True,
                enable_slam_toolbox=False, locomotion_use_imu=False, explorer_enabled=False):
        states = listen(probe, String, '/qr_code/marker_state')
        text_pub = probe.create_publisher(String, '/qr_code/text', 10)
        obs_pub = probe.create_publisher(String, '/qr_code/observation', 10)
        scan_pub = probe.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        static = StaticTransformBroadcaster(probe)
        map_tf = TransformStamped()
        map_tf.header.stamp = probe.get_clock().now().to_msg()
        map_tf.header.frame_id, map_tf.child_frame_id = 'map', 'odom'
        map_tf.transform.rotation.w = 1.
        camera_tf = TransformStamped()
        camera_tf.header.stamp = map_tf.header.stamp
        camera_tf.header.frame_id, camera_tf.child_frame_id = 'laser', 'camera_optical'
        # Camera optical Z points along laser +Y, i.e. body +X for the sideways mount.
        camera_tf.transform.rotation.x = -.5
        camera_tf.transform.rotation.y = .5
        camera_tf.transform.rotation.z = .5
        camera_tf.transform.rotation.w = .5
        static.sendTransform([map_tf, camera_tf])
        wait(probe, lambda: graph_has(probe, 'qr_wall_marker', 'qr_code_detector') and states
             and probe.count_subscribers('/image_raw') > 0)
        assert json.loads(states[-1].data)['markers'] == {}
        text_pub.publish(String(data='red'))

        def publish():
            scan = synthetic_scan(probe)
            scan.ranges[270] = 2.
            scan_pub.publish(scan)
            stamp = scan.header.stamp
            obs_pub.publish(String(data=json.dumps({
                'text': 'red', 'frame_id': 'camera_optical', 'ray': [0., 0., 1.],
                'stamp_ns': stamp.sec*10**9 + stamp.nanosec,
            })))

        wait(probe, lambda: bool(states and 'red' in json.loads(states[-1].data)['markers']),
             seconds=20, publish=publish)
        point = json.loads(states[-1].data)['markers']['red']
        assert point['x'] == pytest.approx(2., abs=.05)
        assert point['y'] == pytest.approx(0., abs=.05)


def test_navigation_led_pulse_and_state_watchdog(probe):
    from std_msgs.msg import UInt8MultiArray
    with launch('hexapod_interfaces','led_matrix',dry_run=True,navigation_state_topic='/explorer/navigation_state'):
        rgb = []
        probe.create_subscription(UInt8MultiArray,'/led_matrix/rgb',
                                  lambda m: rgb.append((time.monotonic(),tuple(m.data))),10)
        status = probe.create_publisher(String,'/explorer/navigation_state',10)
        velocity = probe.create_publisher(Twist,'/cmd_vel',10)
        def emit(state, moving=False):
            status.publish(String(data=state))
            cmd = Twist()
            cmd.linear.x = .018 if moving else 0.
            velocity.publish(cmd)
        wait(probe,lambda: rgb and rgb[-1][1] == (255,255,0),publish=lambda:emit('idle'))
        start = len(rgb)
        wait(probe, lambda: len(rgb)-start >= 45, seconds=5,publish=lambda:emit('moving',True))
        red = [(t,c[0]) for t,c in rgb[start:] if c[1:]==(0,0) and c[0]>0]
        assert min(v for _,v in red) <= 65 and max(v for _,v in red) >= 245
        peaks = []
        for t,v in red:
            if v >= 235 and (not peaks or t-peaks[-1] > .2):
                peaks.append(t)
        assert len(peaks) >= 2 and all(.35 <= b-a <= .65 for a,b in zip(peaks,peaks[1:]))
        wait(probe,lambda: rgb[-1][1]==(0,255,0),publish=lambda:emit('complete'))
        # Manual motion must override previously completed navigation.
        wait(probe,lambda: rgb[-1][1][0]>0 and rgb[-1][1][1:]==(0,0),
             publish=lambda:emit('complete',True))
        wait(probe,lambda: rgb[-1][1]==(0,255,0),publish=lambda:emit('complete'))
        # No heartbeat: even a completed mission must not display stale green forever.
        wait(probe,lambda: rgb[-1][1]==(255,255,0),seconds=3)
