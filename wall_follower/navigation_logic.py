#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Empty
from tf2_ros import Buffer, TransformListener


class NavigationLogic(Node):
    def __init__(self):
        super().__init__('navigation_logic')

        self.cmd_vel_topic = '/cmd_vel_nav'
        self.scan_topic = '/scan'

        self.cmd_pub = self.create_publisher(TwistStamped, self.cmd_vel_topic, 10)
        self.status_pub = self.create_publisher(String, '/snc_status', 10)

        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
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

        self.teleop_sub = self.create_subscription(
            Empty,
            '/trigger_teleop',
            self.teleop_callback,
            10
        )

        self.return_path_sub = self.create_subscription(
            Path,
            '/path_return',
            self.return_path_callback,
            10
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map_frame = 'map'
        self.base_frame = 'base_link'

        self.started = False
        self.return_home = False
        self.teleop_mode = False
        self.scan_ready = False

        self.laser_ranges = []

        self.state = 'WAITING'

        self.return_path = []
        self.current_goal_index = 0
        self.goal_tolerance = 0.15

        self.timer = self.create_timer(0.1, self.control_loop)

        self.publish_status('Waiting for start trigger')

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def start_callback(self, _msg: Empty) -> None:
        self.started = True
        self.return_home = False
        self.teleop_mode = False
        self.state = 'EXPLORE'
        self.current_goal_index = 0
        self.publish_status('Start trigger received, starting exploration')
        self.get_logger().info('Start trigger received')

    def home_callback(self, _msg: Empty) -> None:
        self.return_home = True
        self.teleop_mode = False
        self.state = 'RETURN_HOME'
        self.current_goal_index = 0
        self.publish_status('Home trigger received')
        self.get_logger().info('Home trigger received')

    def teleop_callback(self, _msg: Empty) -> None:
        self.teleop_mode = True
        self.state = 'TELEOP'
        self.publish_status('Teleop contingency triggered')
        self.get_logger().info('Teleop trigger received')

    def return_path_callback(self, msg: Path) -> None:
        if not msg.poses:
            return
        self.return_path = msg.poses

    @staticmethod
    def clean_range(value: float) -> float:
        if math.isnan(value) or math.isinf(value):
            return 10.0
        return value

    def scan_callback(self, msg: LaserScan) -> None:
        if not msg.ranges:
            return
        self.laser_ranges = [self.clean_range(r) for r in msg.ranges]
        self.scan_ready = True

    def publish_cmd(self, linear: float = 0.0, angular: float = 0.0) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        self.cmd_pub.publish(msg)

    def stop_robot(self) -> None:
        self.publish_cmd(0.0, 0.0)

    def min_region(self, start_ratio: float, end_ratio: float) -> float:
        if not self.laser_ranges:
            return 10.0

        n = len(self.laser_ranges)
        start_idx = int(start_ratio * n)
        end_idx = int(end_ratio * n)

        values = self.laser_ranges[start_idx:end_idx]
        return min(values) if values else 10.0

    def get_front(self) -> float:
        if not self.laser_ranges:
            return 10.0

        n = len(self.laser_ranges)
        front_width = max(1, int(0.05 * n))

        return min(
            min(self.laser_ranges[0:front_width]),
            min(self.laser_ranges[n - front_width:n])
        )

    def get_right(self) -> float:
        return self.min_region(0.70, 0.80)

    @staticmethod
    def normalize_angle(angle: float) -> float:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time()
            )
            x = transform.transform.translation.x
            y = transform.transform.translation.y

            q = transform.transform.rotation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)

            return x, y, yaw
        except Exception as e:
            self.get_logger().warn(f'Pose lookup failed: {e}', throttle_duration_sec=2.0)
            return None

    def follow_return_path(self) -> None:
        if not self.return_path:
            self.publish_status('Waiting for return path...')
            self.stop_robot()
            return

        pose = self.get_robot_pose()
        if pose is None:
            self.publish_status('Waiting for TF pose for return-home')
            self.stop_robot()
            return

        robot_x, robot_y, robot_yaw = pose

        while self.current_goal_index < len(self.return_path):
            target_pose = self.return_path[self.current_goal_index].pose.position
            dx = target_pose.x - robot_x
            dy = target_pose.y - robot_y
            distance = math.sqrt(dx * dx + dy * dy)

            if distance >= self.goal_tolerance:
                break

            self.current_goal_index += 1

        if self.current_goal_index >= len(self.return_path):
            self.publish_status('Reached home!')
            self.stop_robot()
            self.return_home = False
            self.state = 'WAITING'
            self.started = False
            return

        target_pose = self.return_path[self.current_goal_index].pose.position
        dx = target_pose.x - robot_x
        dy = target_pose.y - robot_y

        target_angle = math.atan2(dy, dx)
        angle_error = self.normalize_angle(target_angle - robot_yaw)

        if abs(angle_error) > 0.6:
            linear = 0.0
            angular = 0.2 if angle_error > 0.0 else -0.2
        else:
            linear = 0.05
            angular = max(-0.15, min(0.15, 0.5 * angle_error))

        self.publish_cmd(linear, angular)
        self.publish_status(
            f'Returning home: waypoint {self.current_goal_index + 1}/{len(self.return_path)}'
        )

    def wall_follow_explore(self) -> None:
        front = self.get_front()
        right = self.get_right()

        desired_wall_distance = 0.4
        front_limit = 0.55

        if front < front_limit:
            self.publish_status('Obstacle ahead, turning left')
            self.publish_cmd(0.02, 0.25)
        elif right > 0.8:
            self.publish_status('Searching for right wall')
            self.publish_cmd(0.05, -0.12)
        elif right > desired_wall_distance + 0.1:
            self.publish_status('Approaching right wall')
            self.publish_cmd(0.05, -0.10)
        elif right < desired_wall_distance - 0.1:
            self.publish_status('Too close to wall, correcting left')
            self.publish_cmd(0.04, 0.10)
        else:
            self.publish_status('Exploring by wall following')
            self.publish_cmd(0.06, 0.0)

    def control_loop(self) -> None:
        if not self.started:
            self.stop_robot()
            return

        if self.teleop_mode:
            self.publish_status('Teleop mode active, autonomous navigation paused')
            self.stop_robot()
            return

        if not self.scan_ready:
            self.publish_status('Waiting for scan data')
            self.stop_robot()
            return

        if self.state == 'RETURN_HOME' or self.return_home:
            self.follow_return_path()
            return

        if self.state == 'EXPLORE':
            self.wall_follow_explore()
        else:
            self.publish_status('Unknown navigation state')
            self.stop_robot()


def main(args=None):
    rclpy.init(args=args)
    node = NavigationLogic()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()