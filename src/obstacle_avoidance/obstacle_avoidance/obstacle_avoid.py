#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class ObstacleAvoid(Node):

    def __init__(self):

        super().__init__("obstacle_avoid")

        self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            10)

        self.cmd_pub = self.create_publisher(
            Twist,
            "/cmd_vel",
            10)

    def get_min(self, ranges, start, end):

        values = []

        if start < end:

            idx = range(start, end)

        else:

            idx = list(range(start,360)) + list(range(0,end))

        for i in idx:

            d = ranges[i]

            if math.isfinite(d):
                values.append(d)

        if len(values)==0:
            return 10.0

        return min(values)

    def scan_callback(self, msg):

        min_distance = min([r for r in msg.ranges if math.isfinite(r)])
        min_index = msg.ranges.index(min_distance)

        self.get_logger().info(
            f"Closest obstacle: {min_distance:.2f} m at index {min_index}"
        )

        front = self.get_min(msg.ranges, 150, 210)
        left = self.get_min(msg.ranges, 240, 330)
        right = self.get_min(msg.ranges,30, 120)

        self.get_logger().info(
            f"Front={front:.2f} Left={left:.2f} Right={right:.2f}"
        )

        cmd = Twist()

        if front < 0.50:
            cmd.linear.x = 0.0

            if left > right:
                cmd.angular.z = 0.8
            else:
                cmd.angular.z = -0.8
        else:
            cmd.linear.x = 0.20
            cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)


def main():

    rclpy.init()

    node = ObstacleAvoid()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__=="__main__":
    main()