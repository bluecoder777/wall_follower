#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

from wall_follower.srv import FindWall


class WallFinder(Node):
    def __init__(self):
        super().__init__('wall_finder')

        self.cb_group = ReentrantCallbackGroup()

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10,
            callback_group=self.cb_group
        )

        self.srv = self.create_service(
            FindWall,
            '/find_wall',
            self.find_wall_callback,
            callback_group=self.cb_group
        )

        self.laser_ranges = []

    def scan_callback(self, msg):
        cleaned = []
        for x in msg.ranges:
            if math.isinf(x) or math.isnan(x):
                cleaned.append(10.0)
            else:
                cleaned.append(x)
        self.laser_ranges = cleaned

    def publish_cmd(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.publisher_.publish(msg)

    def stop_robot(self):
        self.publish_cmd(0.0, 0.0)

    def get_front(self):
        if len(self.laser_ranges) < 360:
            return 10.0
        return min(min(self.laser_ranges[0:10]), min(self.laser_ranges[350:360]))

    def get_right(self):
        if len(self.laser_ranges) < 360:
            return 10.0
        return min(self.laser_ranges[270:280])

    def get_min_index(self):
        if not self.laser_ranges:
            return None
        return self.laser_ranges.index(min(self.laser_ranges))

    def find_wall_callback(self, request, response):
        self.get_logger().info('Finding wall...')

        while len(self.laser_ranges) == 0 and rclpy.ok():
            time.sleep(0.1)

        # Step 1: rotate until nearest wall is roughly in front
        while rclpy.ok():
            min_index = self.get_min_index()
            if min_index is None:
                time.sleep(0.05)
                continue

            if min_index < 30 or min_index > 330:
                break

            self.publish_cmd(0.0, 0.3)
            time.sleep(0.05)

        self.stop_robot()
        time.sleep(0.3)

        # Step 2: move forward until close to wall
        while rclpy.ok():
            front = self.get_front()
            if front <= 0.30:
                break

            self.publish_cmd(0.05, 0.0)
            time.sleep(0.05)

        self.stop_robot()
        time.sleep(0.3)

        # Step 3: rotate until wall is on the right
        while rclpy.ok():
            right = self.get_right()
            if right <= 0.35:
                break

            self.publish_cmd(0.0, -0.3)
            time.sleep(0.05)

        self.stop_robot()

        response.wallfound = True
        self.get_logger().info('Wall found!')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = WallFinder()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()