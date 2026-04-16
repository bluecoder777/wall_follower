#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry

from wall_follower.action import OdomRecord


class OdomRecorder(Node):
    def __init__(self):
        super().__init__('odom_recorder')

        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self._action_server = ActionServer(
            self,
            OdomRecord,
            '/record_odom',
            self.execute_callback
        )

        self.last_odom = Point()
        self.last_odom_received = False

    def odom_callback(self, msg):
        self.last_odom.x = msg.pose.pose.position.x
        self.last_odom.y = msg.pose.pose.position.y
        self.last_odom.z = 0.0
        self.last_odom_received = True

    def distance(self, p1, p2):
        return math.sqrt((p1.x - p2.x) ** 2 + (p1.y - p2.y) ** 2)

    def execute_callback(self, goal_handle):
        self.get_logger().info('Recording odometry...')

        while rclpy.ok() and not self.last_odom_received:
            time.sleep(0.1)

        first_odom = Point()
        first_odom.x = self.last_odom.x
        first_odom.y = self.last_odom.y
        first_odom.z = 0.0

        prev_odom = Point()
        prev_odom.x = self.last_odom.x
        prev_odom.y = self.last_odom.y
        prev_odom.z = 0.0

        odom_record = []
        total_distance = 0.0
        start_time = time.time()

        feedback_msg = OdomRecord.Feedback()

        while rclpy.ok():
            current = Point()
            current.x = self.last_odom.x
            current.y = self.last_odom.y
            current.z = 0.0

            odom_record.append(current)

            step_distance = self.distance(prev_odom, current)
            total_distance += step_distance

            feedback_msg.current_total = float(total_distance)
            goal_handle.publish_feedback(feedback_msg)

            prev_odom = current

            if time.time() - start_time > 10.0:
                if self.distance(current, first_odom) < 0.05:
                    break

            time.sleep(1.0)

        goal_handle.succeed()

        result = OdomRecord.Result()
        result.list_of_odoms = odom_record

        self.get_logger().info(f'Odom recording finished. Points recorded: {len(odom_record)}')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = OdomRecorder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()