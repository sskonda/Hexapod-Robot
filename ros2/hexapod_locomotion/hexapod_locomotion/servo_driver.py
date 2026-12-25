#!/usr/bin/env python3

import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_share_directory

from .calibration import ServoController
from .calibration_store import (
    JOINT_CHANNELS,
    JOINT_NAMES,
    load_offsets,
    normalize_offsets_for_locomotion,
)


class ServoDriver(Node):
    def __init__(self):
        super().__init__('servo_driver')

        share_dir = Path(get_package_share_directory('hexapod_locomotion'))
        default_yaml = str(share_dir / 'config' / 'servo_calibration.yaml')

        self.declare_parameter('calibration_file', default_yaml)
        self.declare_parameter('apply_offsets', True)
        self.declare_parameter('dry_run', True)
        self.declare_parameter('relax_on_exit', False)
        self.declare_parameter('enable_power_control', True)
        self.declare_parameter('servo_power_disable_gpio', 4)
        self.declare_parameter('disable_power_on_exit', False)
        self.declare_parameter('target_timeout_sec', 0.5)
        self.declare_parameter('joint_min_deg', [0.0] * len(JOINT_NAMES))
        self.declare_parameter('joint_max_deg', [180.0] * len(JOINT_NAMES))

        self.calibration_file = self.get_parameter('calibration_file').value
        self.apply_offsets = bool(self.get_parameter('apply_offsets').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.relax_on_exit = bool(self.get_parameter('relax_on_exit').value)
        self.enable_power_control = bool(self.get_parameter('enable_power_control').value)
        self.servo_power_disable_gpio = int(self.get_parameter('servo_power_disable_gpio').value)
        self.disable_power_on_exit = bool(self.get_parameter('disable_power_on_exit').value)
        self.dry_run_reason = 'dry_run parameter enabled' if self.dry_run else ''
        self.timeout = max(0.05, float(self.get_parameter('target_timeout_sec').value))
        self.limits = list(zip(self.get_parameter('joint_min_deg').value,
                               self.get_parameter('joint_max_deg').value))
        if len(self.limits) != len(JOINT_NAMES) or any(
                not 0 <= low < high <= 180 for low, high in self.limits):
            raise ValueError('Invalid joint limits')
        self.last_target_time = None
        self.last_stamp_ns = None
        self.last_angles = {}
        self.fault = False
        self.power_enabled = False

        if not self.dry_run and not Path(self.calibration_file).is_file():
            raise ValueError('Live output requires a calibration file')
        raw_offsets = load_offsets(self.calibration_file)
        self.offsets = normalize_offsets_for_locomotion(raw_offsets)
        self.servo_power_disable = None
        self.configure_power_control()
        self.servo = self._create_servo()

        self.subscription = self.create_subscription(
            JointState,
            '/servo_targets',
            self.target_callback,
            10
        )

        self.create_timer(0.05, self.watchdog)
        self.create_service(Trigger, '~/reset_fault', self.reset_fault)
        self.get_logger().info('servo_driver listening on /servo_targets')
        self.get_logger().info(f'calibration_file={self.calibration_file}')
        self.get_logger().info(f'apply_offsets={self.apply_offsets}, dry_run={self.dry_run}')
        if any(abs(self.offsets[name] - raw_offsets[name]) > 1e-6 for name in JOINT_NAMES):
            self.get_logger().info(
                'Loaded calibration looks like a neutral-pose YAML; applying offsets relative to '
                'the locomotion default stance.'
            )
        if self.dry_run:
            self.get_logger().warn(
                'servo_driver is in DRY RUN mode, so the robot will not move. '
                'Set dry_run:=false or launch with servo_dry_run:=false for hardware output.'
            )
            if self.dry_run_reason:
                self.get_logger().warn(f'dry-run reason: {self.dry_run_reason}')

    def configure_power_control(self):
        if not self.enable_power_control or self.dry_run:
            return

        try:
            from gpiozero import OutputDevice

            self.servo_power_disable = OutputDevice(self.servo_power_disable_gpio, initial_value=True)
            # Active-low enable; keep power off until the first valid full pose.
            self.get_logger().info(
                f'Servo power interlock configured on GPIO {self.servo_power_disable_gpio}'
            )
        except Exception as exc:
            self.get_logger().warn(
                f'Unable to configure servo power GPIO {self.servo_power_disable_gpio}: {exc}'
            )

    def _create_servo(self):
        if self.dry_run:
            return None

        try:
            return ServoController()
        except Exception as exc:
            self.dry_run_reason = f'hardware init failed: {exc}'
            self.get_logger().error(
                'Hardware init failed, falling back to dry-run mode. '
                'Check I2C access, the PCA9685 boards, and Python hardware dependencies. '
                f'Original error: {exc}'
            )
            self.dry_run = True
            return None

    def watchdog(self):
        if (not self.fault and self.last_target_time is not None
                and time.monotonic() - self.last_target_time > self.timeout):
            self.fault = True
            self.get_logger().error('Servo command timeout; holding last pose. Reset fault to resume.')

    def reset_fault(self, request, response):
        self.fault = False
        self.last_target_time = None
        self.last_stamp_ns = None
        self.last_angles = {}
        response.success = True
        response.message = 'Ready for a fresh complete target'
        return response

    def target_callback(self, msg: JointState):
        self.watchdog()
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if self.fault or not 0 <= age <= self.timeout:
            return
        if self.last_stamp_ns is not None and stamp <= self.last_stamp_ns:
            return
        if (len(msg.name) != len(JOINT_NAMES) or len(msg.position) != len(JOINT_NAMES)
                or set(msg.name) != set(JOINT_NAMES)):
            self.get_logger().error('Rejecting incomplete/duplicate joint target', throttle_duration_sec=1.0)
            return
        commanded = dict(zip(msg.name, msg.position))
        applied = {name: math.degrees(commanded[name]) +
                   (self.offsets[name] if self.apply_offsets else 0.0) for name in JOINT_NAMES}
        if any(not math.isfinite(applied[name]) or not low <= applied[name] <= high
               for name, (low, high) in zip(JOINT_NAMES, self.limits)):
            self.get_logger().error('Rejecting out-of-range joint target', throttle_duration_sec=1.0)
            return
        try:
            if not self.dry_run:
                self.write_hardware(applied)
                if self.servo_power_disable is not None and not self.power_enabled:
                    self.servo_power_disable.off()
                    self.power_enabled = True
            if self.dry_run:
                self.last_angles = applied
            self.last_stamp_ns = stamp
            self.last_target_time = time.monotonic()
        except Exception as exc:
            self.fault = True
            self.get_logger().error(f'Servo I2C failure; holding output: {exc}')

    def write_hardware(self, applied_targets):
        if self.servo is None:
            raise RuntimeError('Servo controller unavailable')
        for joint, angle in applied_targets.items():
            if abs(angle - self.last_angles.get(joint, math.inf)) >= 0.1:
                self.servo.set_servo_angle(JOINT_CHANNELS[joint], angle)
                self.last_angles[joint] = angle

    def destroy_node(self):
        if self.servo is not None:
            self.servo.close(relax=self.relax_on_exit)
            self.servo = None
        if self.servo_power_disable is not None and self.disable_power_on_exit:
            self.servo_power_disable.on()
        self.servo_power_disable = None
        return super().destroy_node()


def main(args=None):
    import signal
    from rclpy.signals import SignalHandlerOptions

    # Close PWM/GPIO before shutting down the ROS context; avoid concurrent
    # context teardown by rclpy's deferred signal handler.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = ServoDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
