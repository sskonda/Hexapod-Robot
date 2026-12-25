#!/usr/bin/env python3

"""Project detected QR colors onto the mapped front wall using LiDAR."""

import json
import math
from typing import Dict, Optional, Tuple

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .yaw_control import rotate_vector_by_quaternion, normalize_angle


COLOR_TABLE: Dict[str, Tuple[int, Tuple[float, float, float, float]]] = {
    'red': (1, (1.0, 0.1, 0.1, 0.95)),
    'blue': (2, (0.1, 0.35, 1.0, 0.95)),
    'green': (3, (0.1, 0.9, 0.2, 0.95)),
    'yellow': (4, (1.0, 0.9, 0.1, 0.95)),
    'orange': (5, (1.0, 0.5, 0.05, 0.95)),
}


def quaternion_to_yaw(x_value: float, y_value: float, z_value: float, w_value: float) -> float:
    siny_cosp = 2.0 * (w_value * z_value + x_value * y_value)
    cosy_cosp = 1.0 - 2.0 * (y_value * y_value + z_value * z_value)
    return math.atan2(siny_cosp, cosy_cosp)


class QrWallMarkerNode(Node):
    def __init__(self):
        super().__init__('qr_wall_marker')

        self.declare_parameter('qr_text_topic', '/qr_code/text')  # Legacy text-only topic.
        self.declare_parameter('qr_observation_topic', '/qr_code/observation')
        self.declare_parameter('observation_tolerance_sec', 0.15)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('marker_topic', '/qr_code/markers')
        self.declare_parameter('marker_state_topic', '/qr_code/marker_state')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('scan_timeout_sec', 0.75)
        self.declare_parameter('front_search_half_width_deg', 8.0)
        self.declare_parameter('front_direction_offset_deg', 90.0)
        self.declare_parameter('marker_size_m', 0.12)
        self.declare_parameter('marker_height_m', 0.18)
        self.declare_parameter('label_height_m', 0.34)
        self.declare_parameter('marker_lifetime_sec', 0.0)
        self.declare_parameter('startup_clear_duration_sec', 8.0)
        self.declare_parameter('startup_clear_period_sec', 0.5)

        self.qr_observation_topic = str(self.get_parameter('qr_observation_topic').value)
        self.observation_tolerance_sec = max(0.01, float(self.get_parameter('observation_tolerance_sec').value))
        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.marker_topic = str(self.get_parameter('marker_topic').value)
        self.marker_state_topic = str(self.get_parameter('marker_state_topic').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.scan_timeout_sec = max(0.05, float(self.get_parameter('scan_timeout_sec').value))
        self.front_search_half_width_rad = math.radians(
            max(0.0, float(self.get_parameter('front_search_half_width_deg').value))
        )
        self.front_direction_offset_rad = math.radians(
            float(self.get_parameter('front_direction_offset_deg').value)
        )
        self.marker_size_m = max(0.02, float(self.get_parameter('marker_size_m').value))
        self.marker_height_m = max(0.02, float(self.get_parameter('marker_height_m').value))
        self.label_height_m = max(self.marker_height_m, float(self.get_parameter('label_height_m').value))
        self.marker_lifetime_sec = max(
            0.0,
            float(self.get_parameter('marker_lifetime_sec').value),
        )
        self.startup_clear_duration_sec = max(
            0.0,
            float(self.get_parameter('startup_clear_duration_sec').value),
        )
        self.startup_clear_period_sec = max(
            0.1,
            float(self.get_parameter('startup_clear_period_sec').value),
        )

        self.latest_scan: Optional[LaserScan] = None
        self.latest_scan_stamp = None
        self.detected_markers: Dict[str, Tuple[float, float]] = {}
        self.startup_clear_started_sec = self.now_sec()
        self.startup_clear_timer = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        state_qos = QoSProfile(depth=1)
        state_qos.reliability = ReliabilityPolicy.RELIABLE
        state_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        marker_qos = QoSProfile(depth=1)
        marker_qos.reliability = ReliabilityPolicy.RELIABLE
        marker_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.marker_pub = self.create_publisher(MarkerArray, self.marker_topic, marker_qos)
        self.marker_state_pub = self.create_publisher(String, self.marker_state_topic, state_qos)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(String, self.qr_observation_topic, self.observation_callback, 10)

        self.get_logger().info(
            f'Projecting calibrated QR observations from {self.qr_observation_topic} onto {self.marker_topic}'
        )
        self.publish_markers()
        self.publish_marker_state()
        if self.startup_clear_duration_sec > 0.0:
            self.startup_clear_timer = self.create_timer(
                self.startup_clear_period_sec,
                self.startup_clear_callback,
            )
            self.get_logger().info(
                f'Clearing stale QR markers on {self.marker_topic} for '
                f'{self.startup_clear_duration_sec:.1f} seconds after startup.'
            )

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def startup_clear_callback(self):
        self.publish_markers()
        self.publish_marker_state()

        clear_elapsed_sec = self.now_sec() - self.startup_clear_started_sec
        if clear_elapsed_sec < self.startup_clear_duration_sec:
            return

        if self.startup_clear_timer is not None:
            self.startup_clear_timer.cancel()
            self.startup_clear_timer = None
        self.get_logger().info('Finished startup QR marker clear window.')

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg
        self.latest_scan_stamp = self.get_clock().now()

    def observation_callback(self, msg):
        try:
            observation = json.loads(msg.data)
            color = observation['text'].strip().lower()
            frame = str(observation['frame_id'])
            stamp = Time(nanoseconds=int(observation['stamp_ns']), clock_type=self.get_clock().clock_type)
            ray = tuple(float(v) for v in observation['ray'])
            if color not in COLOR_TABLE or len(ray) != 3 or not all(math.isfinite(v) for v in ray):
                return
        except (KeyError, TypeError, ValueError, AttributeError):
            return
        scan = self.latest_scan
        if scan is None or not 0 <= (self.get_clock().now() - stamp).nanoseconds * 1e-9 <= self.scan_timeout_sec:
            return
        scan_time = Time.from_msg(scan.header.stamp)
        if abs((scan_time - stamp).nanoseconds) * 1e-9 > self.observation_tolerance_sec:
            return
        point = self.project_observation(scan, frame, stamp, ray)
        if point is not None:
            self.detected_markers[color] = point
            self.publish_markers()
            self.publish_marker_state()

    def project_observation(self, scan, frame, stamp, ray):
        try:
            camera = self.tf_buffer.lookup_transform(scan.header.frame_id, frame, stamp).transform
        except TransformException:
            return None
        c = camera.translation
        q = camera.rotation
        direction = rotate_vector_by_quaternion(ray, (q.x, q.y, q.z, q.w))
        if math.hypot(*direction[:2]) < 1e-6:
            return None
        bearing = math.atan2(direction[1], direction[0])
        best = None
        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
                continue
            angle = scan.angle_min + i*scan.angle_increment
            x, y = distance*math.cos(angle), distance*math.sin(angle)
            error = abs(normalize_angle(math.atan2(y-c.y, x-c.x) - bearing))
            if error <= self.front_search_half_width_rad and (best is None or error < best[0]):
                best = error, i, x, y
        if best is None:
            return None
        _, i, x, y = best
        beam_ns = Time.from_msg(scan.header.stamp).nanoseconds + int(i*scan.time_increment*1e9)
        if abs(beam_ns - stamp.nanoseconds)*1e-9 > self.observation_tolerance_sec:
            return None
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, scan.header.frame_id, Time(nanoseconds=beam_ns, clock_type=self.get_clock().clock_type)).transform
        except TransformException:
            return None
        q, t = transform.rotation, transform.translation
        dx, dy, _ = rotate_vector_by_quaternion((x, y, 0.0), (q.x, q.y, q.z, q.w))
        return t.x + dx, t.y + dy

    def publish_markers(self):
        now = self.get_clock().now().to_msg()
        markers = MarkerArray()
        markers.markers.append(self.delete_all_marker(now))
        for marker_id, _ in COLOR_TABLE.values():
            markers.markers.append(self.delete_marker('qr_wall', marker_id, now))
            markers.markers.append(
                self.delete_marker('qr_wall_label', marker_id + 100, now)
            )
        marker_lifetime = self.duration_message(self.marker_lifetime_sec)

        for color_name, (x_pos, y_pos) in sorted(self.detected_markers.items()):
            marker_id, rgba = COLOR_TABLE[color_name]

            wall_marker = Marker()
            wall_marker.header.frame_id = self.map_frame
            wall_marker.header.stamp = now
            wall_marker.ns = 'qr_wall'
            wall_marker.id = marker_id
            wall_marker.type = Marker.CUBE
            wall_marker.action = Marker.ADD
            wall_marker.pose.position.x = x_pos
            wall_marker.pose.position.y = y_pos
            wall_marker.pose.position.z = self.marker_height_m * 0.5
            wall_marker.pose.orientation.w = 1.0
            wall_marker.scale.x = self.marker_size_m
            wall_marker.scale.y = self.marker_size_m
            wall_marker.scale.z = self.marker_height_m
            wall_marker.lifetime = marker_lifetime
            self.set_marker_color(wall_marker, rgba)
            markers.markers.append(wall_marker)

            label_marker = Marker()
            label_marker.header.frame_id = self.map_frame
            label_marker.header.stamp = now
            label_marker.ns = 'qr_wall_label'
            label_marker.id = marker_id + 100
            label_marker.type = Marker.TEXT_VIEW_FACING
            label_marker.action = Marker.ADD
            label_marker.pose.position.x = x_pos
            label_marker.pose.position.y = y_pos
            label_marker.pose.position.z = self.label_height_m
            label_marker.pose.orientation.w = 1.0
            label_marker.scale.z = self.marker_size_m
            label_marker.text = color_name
            label_marker.lifetime = marker_lifetime
            self.set_marker_color(label_marker, rgba)
            markers.markers.append(label_marker)

        self.marker_pub.publish(markers)

    def delete_all_marker(self, stamp):
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = stamp
        marker.action = Marker.DELETEALL
        return marker

    def delete_marker(self, namespace, marker_id, stamp):
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = stamp
        marker.ns = namespace
        marker.id = marker_id
        marker.action = Marker.DELETE
        return marker

    def publish_marker_state(self):
        state = {
            'frame_id': self.map_frame,
            'markers': {
                color_name: {
                    'x': coordinates[0],
                    'y': coordinates[1],
                }
                for color_name, coordinates in sorted(self.detected_markers.items())
            },
        }
        self.marker_state_pub.publish(String(data=json.dumps(state, sort_keys=True)))

    def set_marker_color(self, marker: Marker, color: Tuple[float, float, float, float]):
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = color[3]

    def duration_message(self, duration_sec: float) -> Duration:
        seconds = max(0.0, float(duration_sec))
        whole_seconds = int(seconds)
        nanoseconds = int(round((seconds - whole_seconds) * 1_000_000_000))
        if nanoseconds >= 1_000_000_000:
            whole_seconds += 1
            nanoseconds -= 1_000_000_000
        return Duration(sec=whole_seconds, nanosec=nanoseconds)


def main(args=None):
    rclpy.init(args=args)
    node = QrWallMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
