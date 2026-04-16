#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

from wall_follower.srv import FindWall
from wall_follower.action import OdomRecord


class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.find_wall_client = self.create_client(FindWall, '/find_wall')
        self.odom_action_client = ActionClient(self, OdomRecord, '/record_odom')

        self.following_enabled = False
        self.find_wall_called = False
        self.odom_called = False

        self.get_logger().info('Waiting for /find_wall service...')
        while not self.find_wall_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('/find_wall not available, waiting again...')

        self.get_logger().info('Waiting for /record_odom action...')
        self.odom_action_client.wait_for_server()

        self.call_find_wall()

    def call_find_wall(self):
        if self.find_wall_called:
            return

        self.find_wall_called = True
        req = FindWall.Request()
        future = self.find_wall_client.call_async(req)
        future.add_done_callback(self.find_wall_response_callback)
        self.get_logger().info('Called /find_wall service')

    def find_wall_response_callback(self, future):
        try:
            response = future.result()
            if response.wallfound:
                self.get_logger().info('Wall found successfully')
                self.call_record_odom()
            else:
                self.get_logger().warn('Wall finder returned False')
        except Exception as e:
            self.get_logger().error(f'Find wall service failed: {e}')

    def call_record_odom(self):
        if self.odom_called:
            return

        self.odom_called = True

        goal_msg = OdomRecord.Goal()
        goal_msg.start_recording = True

        self.get_logger().info('Sending odom recording action goal...')
        send_goal_future = self.odom_action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)

        self.following_enabled = True

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Odom action goal rejected')
            return

        self.get_logger().info('Odom action goal accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        current_total = feedback_msg.feedback.current_total
        self.get_logger().info(
            f'Total distance travelled: {current_total:.2f} m',
            throttle_duration_sec=2.0
        )

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Odom recording complete. Recorded {len(result.list_of_odoms)} points.')

    def clean(self, value):
        if math.isinf(value) or math.isnan(value):
            return 10.0
        return value

    def min_region(self, ranges, start, end):
        vals = [self.clean(r) for r in ranges[start:end]]
        return min(vals) if vals else 10.0

    def scan_callback(self, msg):
        if not self.following_enabled:
            return

        ranges = msg.ranges
        if len(ranges) < 360:
            return

        front = min(
            self.min_region(ranges, 0, 20),
            self.min_region(ranges, 340, 360)
        )
        right = self.min_region(ranges, 250, 290)

        twist = Twist()

        if front < 0.35:
            twist.linear.x = 0.05
            twist.angular.z = 0.6
        elif right > 0.6:
            twist.linear.x = 0.05
            twist.angular.z = -0.4
        elif right > 0.3:
            twist.linear.x = 0.08
            twist.angular.z = -0.2
        elif right < 0.2:
            twist.linear.x = 0.06
            twist.angular.z = 0.25
        else:
            twist.linear.x = 0.10
            twist.angular.z = 0.0

        self.publisher_.publish(twist)

        self.get_logger().info(
            f'front={front:.2f}, right={right:.2f}',
            throttle_duration_sec=1.0
        )


def main(args=None):
    rclpy.init(args=args)
    node = WallFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()