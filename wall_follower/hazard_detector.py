#!/usr/bin/env python3

import math
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node

from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from vision_msgs.msg import Detection2DArray
from tf2_ros import Buffer, TransformListener

import tf2_geometry_msgs  # noqa: F401


class HazardDetector(Node):
    def __init__(self):
        super().__init__('hazard_detector')

        self.map_frame = 'map'
        self.base_frame = 'base_footprint'

        self.detection_topic = '/detections'
        self.scan_topic = '/scan'

        self.camera_hfov = math.radians(60.0)
        self.camera_yaw_offset = 0.0
        self.min_score = 0.50
        self.duplicate_distance = 0.35
        self.angle_window = math.radians(4.0)

        self.status_pub = self.create_publisher(String, '/snc_status', 10)

        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            10
        )

        self.detect_sub = self.create_subscription(
            Detection2DArray,
            self.detection_topic,
            self.detection_callback,
            10
        )

        self.start_sub = self.create_subscription(
            Empty,
            '/trigger_start',
            self.start_callback,
            10
        )

        self.home_sub = self.create_subscription(
            Empty,
            '/trigger_home',
            self.home_callback,
            10
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.started = False
        self.latest_scan: Optional[LaserScan] = None
        self.detected_hazards: Dict[int, Tuple[float, float]] = {}

        self.publish_status('Hazard detector ready')

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def start_callback(self, _msg: Empty) -> None:
        self.started = True
        self.publish_status('Hazard detection started')
        self.get_logger().info('Start trigger received for hazard detector')

    def home_callback(self, _msg: Empty) -> None:
        self.started = False
        self.publish_status('Hazard detection paused during return-home')
        self.get_logger().info('Home trigger received for hazard detector')

    def scan_callback(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    @staticmethod
    def clean_label(label: str) -> str:
        return label.strip().lower().replace('-', ' ').replace('_', ' ')

    def label_to_hazard_id(self, label: str) -> Optional[int]:
        label = self.clean_label(label)

        mapping = {
            'unknown': 0,
            'explosive': 1,
            'flammable gas': 2,
            'non flammable gas': 3,
            'dangerous when wet': 4,
            'flammable solid': 5,
            'spontaneously combustible': 6,
            'oxidizer': 7,
            'organic peroxide': 8,
            'inhalation hazard': 9,
            'poison': 10,
            'radioactive': 11,
            'corrosive': 12,
        }
        return mapping.get(label)

    @staticmethod
    def detection_score(det) -> float:
        if not det.results:
            return 0.0

        hyp = det.results[0].hypothesis
        if hasattr(hyp, 'score'):
            return float(hyp.score)
        if hasattr(det.results[0], 'score'):
            return float(det.results[0].score)
        return 1.0

    @staticmethod
    def detection_label(det) -> str:
        if not det.results:
            return ''

        hyp = det.results[0].hypothesis
        if hasattr(hyp, 'class_id'):
            return str(hyp.class_id)
        if hasattr(hyp, 'id'):
            return str(hyp.id)
        return ''

    @staticmethod
    def detection_center_x(det) -> Optional[float]:
        if not hasattr(det, 'bbox'):
            return None

        bbox = det.bbox
        center = getattr(bbox, 'center', None)
        if center is None:
            return None

        if hasattr(center, 'x'):
            return float(center.x)
        if hasattr(center, 'position') and hasattr(center.position, 'x'):
            return float(center.position.x)

        return None

    @staticmethod
    def detection_image_width(det) -> Optional[float]:
        if hasattr(det, 'source_img') and hasattr(det.source_img, 'width'):
            return float(det.source_img.width)
        if hasattr(det, 'image_width'):
            return float(det.image_width)
        return None

    def image_x_to_angle(self, center_x: float, image_width: float) -> float:
        offset_ratio = (center_x - (image_width / 2.0)) / (image_width / 2.0)
        return offset_ratio * (self.camera_hfov / 2.0) + self.camera_yaw_offset

    @staticmethod
    def valid_range(value: float, scan: LaserScan) -> bool:
        return (
            not math.isnan(value)
            and not math.isinf(value)
            and scan.range_min <= value <= scan.range_max
        )

    def laser_distance_at_angle(self, angle: float) -> Optional[float]:
        scan = self.latest_scan
        if scan is None or not scan.ranges:
            return None

        samples = []

        start_angle = angle - self.angle_window
        end_angle = angle + self.angle_window

        start_idx = int((start_angle - scan.angle_min) / scan.angle_increment)
        end_idx = int((end_angle - scan.angle_min) / scan.angle_increment)

        start_idx = max(0, start_idx)
        end_idx = min(len(scan.ranges) - 1, end_idx)

        for i in range(start_idx, end_idx + 1):
            r = scan.ranges[i]
            if self.valid_range(r, scan):
                samples.append(r)

        if not samples:
            return None

        samples.sort()
        return samples[len(samples) // 2]

    def transform_point_to_map(self, x_base: float, y_base: float) -> Optional[Tuple[float, float]]:
        pt = PointStamped()
        pt.header.frame_id = self.base_frame
        pt.header.stamp = self.get_clock().now().to_msg()
        pt.point.x = x_base
        pt.point.y = y_base
        pt.point.z = 0.0

        try:
            pt_map = self.tf_buffer.transform(
                pt,
                self.map_frame,
                timeout=Duration(seconds=0.2)
            )
            return pt_map.point.x, pt_map.point.y
        except Exception as e:
            self.get_logger().warn(
                f'Failed to transform hazard point to map: {e}',
                throttle_duration_sec=2.0
            )
            return None

    @staticmethod
    def distance_2d(x1: float, y1: float, x2: float, y2: float) -> float:
        return math.hypot(x2 - x1, y2 - y1)

    def is_duplicate(self, hazard_id: int, x: float, y: float) -> bool:
        if hazard_id not in self.detected_hazards:
            return False

        old_x, old_y = self.detected_hazards[hazard_id]
        return self.distance_2d(old_x, old_y, x, y) < self.duplicate_distance

    def record_hazard(self, hazard_id: int, x: float, y: float, label: str) -> None:
        self.detected_hazards[hazard_id] = (x, y)
        self.publish_status(f'Hazard detected: {label} at ({x:.2f}, {y:.2f})')
        self.get_logger().info(
            f'Hazard detected: {label} | id={hazard_id} | map_x={x:.2f} | map_y={y:.2f}'
        )

    def detection_callback(self, msg: Detection2DArray) -> None:
        if not self.started:
            return

        if self.latest_scan is None:
            self.publish_status('Waiting for scan data for hazard detection')
            return

        for det in msg.detections:
            score = self.detection_score(det)
            if score < self.min_score:
                continue

            label = self.detection_label(det)
            hazard_id = self.label_to_hazard_id(label)

            if hazard_id is None:
                continue

            if self.clean_label(label) == 'start marker':
                continue

            center_x = self.detection_center_x(det)
            if center_x is None:
                self.get_logger().warn('Detection does not include bbox center x')
                continue

            image_width = self.detection_image_width(det)
            if image_width is None or image_width <= 0.0:
                image_width = 640.0

            angle = self.image_x_to_angle(center_x, image_width)
            distance = self.laser_distance_at_angle(angle)

            if distance is None:
                self.publish_status(f'No laser distance for detected {label}')
                continue

            x_base = distance * math.cos(angle)
            y_base = distance * math.sin(angle)

            point_map = self.transform_point_to_map(x_base, y_base)
            if point_map is None:
                self.publish_status(f'Could not transform detected {label} into map frame')
                continue

            x_map, y_map = point_map

            if self.is_duplicate(hazard_id, x_map, y_map):
                self.publish_status(f'Duplicate hazard ignored: {label}')
                continue

            self.record_hazard(hazard_id, x_map, y_map, label)


def main(args=None):
    rclpy.init(args=args)
    node = HazardDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()