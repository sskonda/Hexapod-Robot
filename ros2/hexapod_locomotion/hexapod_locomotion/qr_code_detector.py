#!/usr/bin/env python3

"""Decode QR codes from a camera image stream and publish their text."""

import json
import time
from typing import List, Sequence, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


Point = Tuple[int, int]


class QrCodeDetectorNode(Node):
    def __init__(self):
        super().__init__('qr_code_detector')

        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('text_topic', '/qr_code/text')
        self.declare_parameter('camera_info_topic', '/camera_info')
        self.declare_parameter('observation_topic', '/qr_code/observation')
        self.declare_parameter('seen_text_topic', '')
        self.declare_parameter('annotated_image_topic', '/qr_code/image')
        self.declare_parameter('publish_annotated_image', True)
        self.declare_parameter('qos_depth', 10)
        self.declare_parameter('log_throttle_sec', 2.0)
        self.declare_parameter('republish_same_text', False)
        self.declare_parameter('processing_fps', 10.0)
        self.declare_parameter('output_image_width', 320)
        self.declare_parameter('output_image_height', 240)
        self.declare_parameter('output_image_grayscale', True)
        self.declare_parameter('image_watchdog_period_sec', 5.0)
        self.declare_parameter('no_qr_log_period_sec', 5.0)

        image_topic = str(self.get_parameter('image_topic').value)
        text_topic = str(self.get_parameter('text_topic').value)
        seen_text_topic = str(self.get_parameter('seen_text_topic').value).strip()
        annotated_image_topic = str(self.get_parameter('annotated_image_topic').value)
        qos_depth = int(self.get_parameter('qos_depth').value)

        self.publish_annotated_image = bool(
            self.get_parameter('publish_annotated_image').value
        )
        self.republish_same_text = bool(self.get_parameter('republish_same_text').value)
        self.processing_fps = max(
            0.0,
            float(self.get_parameter('processing_fps').value),
        )
        self.processing_period_sec = (
            0.0 if self.processing_fps <= 0.0 else 1.0 / self.processing_fps
        )
        self.output_image_width = max(
            1,
            int(self.get_parameter('output_image_width').value),
        )
        self.output_image_height = max(
            1,
            int(self.get_parameter('output_image_height').value),
        )
        self.output_image_grayscale = bool(
            self.get_parameter('output_image_grayscale').value
        )
        self.image_watchdog_period_sec = max(
            0.0,
            float(self.get_parameter('image_watchdog_period_sec').value),
        )
        self.no_qr_log_period_sec = max(
            0.0,
            float(self.get_parameter('no_qr_log_period_sec').value),
        )
        self.log_throttle_ns = int(
            float(self.get_parameter('log_throttle_sec').value) * 1_000_000_000
        )
        self.last_log_ns = -self.log_throttle_ns
        self.image_topic = image_topic
        self.last_image_received_monotonic = None
        self.first_image_logged = False
        self.image_count = 0
        self.decoded_qr_count = 0
        self.last_no_qr_log_monotonic = -self.no_qr_log_period_sec
        self.last_published_texts = set()
        self.last_processed_monotonic = 0.0

        self.bridge = CvBridge()
        self.detector = cv2.QRCodeDetector()

        self.image_sub = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )
        self.text_pub = self.create_publisher(String, text_topic, qos_depth)
        self.camera_info = None
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.camera_info_callback, qos_profile_sensor_data)
        self.observation_pub = self.create_publisher(
            String, self.get_parameter('observation_topic').value, qos_depth)
        self.seen_text_pub = None
        if seen_text_topic:
            self.seen_text_pub = self.create_publisher(
                String,
                seen_text_topic,
                qos_depth,
            )
        self.image_pub = None
        if self.publish_annotated_image:
            self.image_pub = self.create_publisher(
                Image,
                annotated_image_topic,
                qos_depth,
            )
        self.image_watchdog_timer = None
        if self.image_watchdog_period_sec > 0.0:
            self.image_watchdog_timer = self.create_timer(
                self.image_watchdog_period_sec,
                self.image_watchdog_callback,
            )

        self.get_logger().info(f'Subscribed to {image_topic}')
        self.get_logger().info(f'Publishing QR text on {text_topic}')
        if self.seen_text_pub is not None:
            self.get_logger().info(
                f'Publishing visible QR text heartbeat on {seen_text_topic}'
            )
        if self.publish_annotated_image:
            self.get_logger().info(
                f'Publishing annotated QR images on {annotated_image_topic}'
            )

    def image_callback(self, msg):
        now = time.monotonic()
        self.last_image_received_monotonic = now
        self.image_count += 1
        if not self.first_image_logged:
            self.first_image_logged = True
            self.get_logger().info(
                f'Receiving camera images on {self.image_topic}: '
                f'{msg.width}x{msg.height}, encoding={msg.encoding!r}.'
            )

        if (
            self.processing_period_sec > 0.0
            and now - self.last_processed_monotonic < self.processing_period_sec
        ):
            return

        self.last_processed_monotonic = now

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'Failed to convert image: {exc}')
            return

        decoded_texts, polygons = self._decode_qr_codes(frame)
        texts_to_publish = [text for text in decoded_texts if text]
        for text, polygon in zip(decoded_texts, polygons):
            if text:
                self.publish_observation(msg, text, polygon)

        if texts_to_publish:
            self.decoded_qr_count += len(texts_to_publish)
            self._log_detected_texts(texts_to_publish)

            if self.seen_text_pub is not None:
                for text in texts_to_publish:
                    self.seen_text_pub.publish(String(data=text))

            if self.republish_same_text:
                publishable_texts = texts_to_publish
            else:
                publishable_texts = [
                    text
                    for text in texts_to_publish
                    if text not in self.last_published_texts
                ]
                self.last_published_texts = set(texts_to_publish)

            for text in publishable_texts:
                self.text_pub.publish(String(data=text))
        else:
            self.last_published_texts.clear()
            self._log_no_qr(frame)

        if self.image_pub is not None:
            annotated = frame.copy()
            self._draw_annotations(annotated, decoded_texts, polygons)
            output_frame, output_encoding = self._prepare_output_frame(annotated)
            out_msg = self.bridge.cv2_to_imgmsg(output_frame, encoding=output_encoding)
            out_msg.header = msg.header
            self.image_pub.publish(out_msg)

    def camera_info_callback(self, msg):
        self.camera_info = msg

    def publish_observation(self, image, text, polygon):
        info = self.camera_info
        if (info is None or len(polygon) != 4 or info.k[0] <= 0 or info.k[4] <= 0
                or info.header.frame_id != image.header.frame_id
                or (info.width, info.height) != (image.width, image.height)
                or info.distortion_model not in ('plumb_bob', 'rational_polynomial', '')):
            return
        try:
            center = np.mean(polygon, axis=0).reshape(1, 1, 2).astype(float)
            ray = cv2.undistortPoints(center, np.array(info.k).reshape(3, 3),
                                      np.array(info.d) if len(info.d) else None).ravel()
            if not np.isfinite(ray).all():
                return
            stamp = image.header.stamp
            self.observation_pub.publish(String(data=json.dumps({
                'text': text, 'frame_id': image.header.frame_id,
                'stamp_ns': stamp.sec * 10**9 + stamp.nanosec,
                'ray': [float(ray[0]), float(ray[1]), 1.0],
            })))
        except (ValueError, cv2.error):
            self.get_logger().warn('Invalid camera calibration; skipping QR localization.',
                                   throttle_duration_sec=2.0)

    def _decode_qr_codes(self, frame) -> Tuple[List[str], List[List[Point]]]:
        try:
            detected, decoded_info, points, _ = self.detector.detectAndDecodeMulti(frame)
        except Exception:
            detected, decoded_info, points = False, [], None

        if detected and decoded_info:
            return (
                [str(text).strip() for text in decoded_info],
                self._normalize_polygons(points),
            )

        text, points, _ = self.detector.detectAndDecode(frame)
        if text:
            polygons = [points] if points is not None else []
            return [str(text).strip()], self._normalize_polygons(polygons)

        return [], []

    def _normalize_polygons(self, points: Sequence) -> List[List[Point]]:
        if points is None:
            return []

        points_array = np.asarray(points)
        if points_array.size == 0:
            return []

        if points_array.ndim == 2 and points_array.shape[-1] == 2:
            polygon_arrays = [points_array]
        else:
            polygon_arrays = [np.asarray(polygon) for polygon in points_array]

        polygons = []
        for polygon in polygon_arrays:
            if polygon is None:
                continue

            polygon = np.asarray(polygon)
            if polygon.size == 0:
                continue

            polygon = np.squeeze(polygon)
            if polygon.ndim == 1:
                if polygon.shape[0] < 2:
                    continue
                polygon = polygon.reshape(1, -1)
            elif polygon.ndim > 2:
                polygon = polygon.reshape(-1, polygon.shape[-1])

            normalized = []
            for point in polygon:
                if len(point) < 2:
                    continue
                normalized.append(
                    (int(round(float(point[0]))), int(round(float(point[1]))))
                )

            if normalized:
                polygons.append(normalized)
        return polygons

    def _draw_annotations(
        self,
        frame,
        decoded_texts: Sequence[str],
        polygons: Sequence[Sequence[Point]],
    ):
        for index, polygon in enumerate(polygons):
            if len(polygon) < 2:
                continue

            for point_index, start in enumerate(polygon):
                end = polygon[(point_index + 1) % len(polygon)]
                cv2.line(frame, start, end, (0, 255, 0), 2)

            text = decoded_texts[index] if index < len(decoded_texts) else ''
            if text:
                origin_x, origin_y = polygon[0]
                cv2.putText(
                    frame,
                    text,
                    (origin_x, max(20, origin_y - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )

    def _prepare_output_frame(self, frame):
        resized = cv2.resize(
            frame,
            (self.output_image_width, self.output_image_height),
            interpolation=cv2.INTER_AREA,
        )
        if self.output_image_grayscale:
            return cv2.cvtColor(resized, cv2.COLOR_BGR2GRAY), 'mono8'
        return resized, 'bgr8'

    def _log_detected_texts(self, texts: Sequence[str]):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_log_ns < self.log_throttle_ns:
            return

        joined = ', '.join(repr(text) for text in texts)
        self.get_logger().info(f'QR scan decoded text: {joined}')
        self.last_log_ns = now_ns

    def _log_no_qr(self, frame):
        if self.no_qr_log_period_sec <= 0.0:
            return

        now = time.monotonic()
        if now - self.last_no_qr_log_monotonic < self.no_qr_log_period_sec:
            return

        height, width = frame.shape[:2]
        self.get_logger().info(
            f'Camera frames are arriving on {self.image_topic}, but no QR '
            f'code has decoded yet ({width}x{height}, '
            f'{self.image_count} frames received).'
        )
        self.last_no_qr_log_monotonic = now

    def image_watchdog_callback(self):
        now = time.monotonic()
        if self.last_image_received_monotonic is None:
            self.get_logger().warn(
                f'No camera images received on {self.image_topic}; QR detection '
                f'is idle. Launch usb_cam with launch_camera:=true or publish '
                f'a camera stream to {self.image_topic}.'
            )
            return

        idle_sec = now - self.last_image_received_monotonic
        if idle_sec >= self.image_watchdog_period_sec:
            self.get_logger().warn(
                f'No camera images received on {self.image_topic} for '
                f'{idle_sec:.1f} seconds; QR detection is idle.'
            )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = QrCodeDetectorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
