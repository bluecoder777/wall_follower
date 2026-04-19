#!/usr/bin/env python3

import math
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node

from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from visualization_msgs.msg import Marker
from find_object_2d.msg import ObjectsStamped
from tf2_ros import Buffer, TransformListener

import tf2_geometry_msgs  # noqa: F401


class HazardDetector(Node):
    def __init__(self):
        super().__init__('hazard_detector')

        # Frames
        self.map_frame = 'map'
        self.base_frame = 'base_link'

        # Topics
        self.objects_topic = '/objectsStamped'
        self.scan_topic = '/scan'

        # Camera geometry — OAK-D Pro RGB at default profile has ~69 deg HFOV.
        # Tune this if you confirm a different value from /oak/rgb/camera_info.
        self.camera_hfov = math.radians(69.0)
        self.camera_yaw_offset = 0.0

        # Image width used when computing bearing from pixel x.
        # OAK-D at 1280x720 default → 1280. Adjust if you change resolution.
        self.image_width = 1280.0

        # Hazard-handling tuning
        self.duplicate_distance = 0.50  # metres — closer than this, treat as same detection
        self.angle_window = math.radians(4.0)

        # ID used by your find_object_2d training set for the Start Marker.
        # Must match the filename you used in objects/ (e.g. 99.png → 99).
        self.start_marker_id = 99

        # Valid spec hazard IDs per Section 3.3 of the assignment.
        self.valid_hazard_ids = set(range(1, 13))

        # Publishers
        self.hazard_pub = self.create_publisher(Marker, '/hazards', 10)
        self.status_pub = self.create_publisher(String, '/snc_status', 10)
        self.start_pub = self.create_publisher(Empty, '/trigger_start', 10)

        # Subscribers
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            10
        )
        self.objects_sub = self.create_subscription(
            ObjectsStamped,
            self.objects_topic,
            self.objects_callback,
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

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # State
        self.started = False
        self.latest_scan: Optional[LaserScan] = None
        self.detected_hazards: Dict[int, Tuple[float, float]] = {}
        self.start_triggered = False

        self.publish_status('Hazard detector ready, waiting for start marker')

    # ---------- Utility publishers ----------

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    # ---------- Callbacks ----------

    def start_callback(self, _msg: Empty) -> None:
        self.started = True
        self.start_triggered = True
        self.publish_status('Hazard detection active')
        self.get_logger().info('Start trigger received for hazard detector')

    def home_callback(self, _msg: Empty) -> None:
        self.started = False
        self.publish_status('Hazard detection paused during return-home')
        self.get_logger().info('Home trigger received for hazard detector')

    def scan_callback(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    # ---------- find_object_2d homography math ----------

    @staticmethod
    def apply_homography(h: Tuple[float, ...], x: float, y: float) -> Tuple[float, float]:
        """Apply a 3x3 homography (row-major, 9 floats) to point (x, y)."""
        u = h[0] * x + h[1] * y + h[2]
        v = h[3] * x + h[4] * y + h[5]
        w = h[6] * x + h[7] * y + h[8]
        if abs(w) < 1e-9:
            return u, v
        return u / w, v / w

    def image_x_to_angle(self, pixel_x: float) -> float:
        """Convert pixel x in camera image to bearing angle in base frame."""
        centred = (pixel_x - (self.image_width / 2.0)) / (self.image_width / 2.0)
        # Positive pixel_x (right in image) → negative yaw in robot frame
        return -centred * (self.camera_hfov / 2.0) + self.camera_yaw_offset

    # ---------- Laser ----------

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

        start_angle = angle - self.angle_window
        end_angle = angle + self.angle_window

        start_idx = int((start_angle - scan.angle_min) / scan.angle_increment)
        end_idx = int((end_angle - scan.angle_min) / scan.angle_increment)

        start_idx = max(0, start_idx)
        end_idx = min(len(scan.ranges) - 1, end_idx)

        samples = [
            r for r in scan.ranges[start_idx:end_idx + 1]
            if self.valid_range(r, scan)
        ]
        if not samples:
            return None

        samples.sort()
        return samples[len(samples) // 2]

    # ---------- TF ----------

    def transform_point_to_map(
        self, x_base: float, y_base: float
    ) -> Optional[Tuple[float, float]]:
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

    # ---------- Hazard bookkeeping ----------

    @staticmethod
    def distance_2d(x1: float, y1: float, x2: float, y2: float) -> float:
        return math.hypot(x2 - x1, y2 - y1)

    def is_duplicate(self, hazard_id: int, x: float, y: float) -> bool:
        if hazard_id not in self.detected_hazards:
            return False
        old_x, old_y = self.detected_hazards[hazard_id]
        return self.distance_2d(old_x, old_y, x, y) < self.duplicate_distance

    def publish_hazard_marker(self, hazard_id: int, x: float, y: float) -> None:
        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'hazards'
        marker.id = hazard_id
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 0.1
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.2

        marker.color.r = 1.0
        marker.color.g = 0.2
        marker.color.b = 0.2
        marker.color.a = 1.0

        # Lifetime 0 = forever
        marker.lifetime.sec = 0

        self.hazard_pub.publish(marker)

    def record_hazard(self, hazard_id: int, x: float, y: float) -> None:
        self.detected_hazards[hazard_id] = (x, y)
        self.publish_hazard_marker(hazard_id, x, y)
        self.publish_status(f'Hazard {hazard_id} placed at ({x:.2f}, {y:.2f})')
        self.get_logger().info(
            f'Hazard detected | id={hazard_id} | map_x={x:.2f} | map_y={y:.2f}'
        )

    # ---------- Main detection callback ----------

    def handle_start_marker(self) -> None:
        """Publish /trigger_start once, when we see the start marker."""
        if self.start_triggered:
            return
        self.start_triggered = True
        self.start_pub.publish(Empty())
        self.publish_status('Start marker detected, triggering start')
        self.get_logger().info('Start marker detected visually')

    def process_object(self, object_id: int, homography: Tuple[float, ...],
                       tpl_width: float, tpl_height: float) -> None:
        # Start marker → fire /trigger_start, NOT a hazard
        if object_id == self.start_marker_id:
            self.handle_start_marker()
            return

        # Not a start marker and not a valid hazard ID → ignore
        if object_id not in self.valid_hazard_ids:
            return

        # Must be started before placing hazards
        if not self.started:
            return

        # Need laser data to compute distance
        if self.latest_scan is None:
            self.publish_status('Waiting for scan data for hazard detection')
            return

        # Center of template image, projected through homography → pixel in camera image
        tpl_cx = tpl_width / 2.0
        tpl_cy = tpl_height / 2.0
        img_cx, _ = self.apply_homography(homography, tpl_cx, tpl_cy)

        # Bearing → distance → base-frame point
        angle = self.image_x_to_angle(img_cx)
        distance = self.laser_distance_at_angle(angle)
        if distance is None:
            self.publish_status(f'No laser distance for hazard {object_id}')
            return

        x_base = distance * math.cos(angle)
        y_base = distance * math.sin(angle)

        # base → map
        point_map = self.transform_point_to_map(x_base, y_base)
        if point_map is None:
            self.publish_status(f'Could not transform hazard {object_id} into map frame')
            return
        x_map, y_map = point_map

        if self.is_duplicate(object_id, x_map, y_map):
            return

        self.record_hazard(object_id, x_map, y_map)

    def objects_callback(self, msg: ObjectsStamped) -> None:
        data = msg.objects.data
        if not data:
            return

        # Each detected object occupies 12 floats in the flat array
        stride = 12
        n = len(data) // stride

        for i in range(n):
            base = i * stride
            object_id = int(data[base + 0])
            tpl_width = float(data[base + 1])
            tpl_height = float(data[base + 2])
            homography = tuple(float(x) for x in data[base + 3: base + 12])

            self.process_object(object_id, homography, tpl_width, tpl_height)


def main(args=None):
    rclpy.init(args=args)
    node = HazardDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()