#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener


class PathTracker(Node):
    def __init__(self):
        super().__init__('path_tracker')

        self.status_pub = self.create_publisher(String, '/snc_status', 10)
        self.path_explore_pub = self.create_publisher(Path, '/path_explore', 10)
        self.path_return_pub = self.create_publisher(Path, '/path_return', 10)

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

        self.map_frame = 'map'
        self.base_frame = 'base_footprint'

        self.started = False
        self.return_mode = False

        self.explore_path = Path()
        self.explore_path.header.frame_id = self.map_frame

        self.return_path = Path()
        self.return_path.header.frame_id = self.map_frame

        self.explore_poses = []
        self.last_x = None
        self.last_y = None

        self.timer = self.create_timer(0.5, self.update_path)

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def start_callback(self, _msg: Empty) -> None:
        self.started = True
        self.return_mode = False

        self.explore_poses = []
        self.last_x = None
        self.last_y = None

        self.explore_path = Path()
        self.explore_path.header.frame_id = self.map_frame

        self.return_path = Path()
        self.return_path.header.frame_id = self.map_frame

        self.publish_status('Path tracking started')

    def home_callback(self, _msg: Empty) -> None:
        if not self.explore_poses:
            self.publish_status('No explore path recorded yet')
            return

        self.return_mode = True
        self.publish_return_path()
        self.publish_status('Return path publishing started')

    @staticmethod
    def distance(x1: float, y1: float, x2: float, y2: float) -> float:
        return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

    def make_pose_stamped(self, transform) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        return pose

    def update_path(self) -> None:
        if not self.started:
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time()
            )
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed: {e}', throttle_duration_sec=2.0)
            return

        pose = self.make_pose_stamped(transform)
        x = pose.pose.position.x
        y = pose.pose.position.y

        if self.return_mode:
            if self.explore_poses:
                self.publish_return_path()
                self.publish_status('Publishing /path_return')
            return

        if self.last_x is not None:
            dist = self.distance(self.last_x, self.last_y, x, y)
            if dist < 0.02:
                self.publish_explore_path()
                return

        self.last_x = x
        self.last_y = y

        self.explore_poses.append(pose)
        self.publish_explore_path()
        self.publish_status('Publishing /path_explore')

    def publish_explore_path(self) -> None:
        self.explore_path.header.stamp = self.get_clock().now().to_msg()
        self.explore_path.poses = self.explore_poses
        self.path_explore_pub.publish(self.explore_path)

    def publish_return_path(self) -> None:
        self.return_path.header.stamp = self.get_clock().now().to_msg()
        self.return_path.poses = list(reversed(self.explore_poses))
        self.path_return_pub.publish(self.return_path)


def main(args=None):
    rclpy.init(args=args)
    node = PathTracker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()