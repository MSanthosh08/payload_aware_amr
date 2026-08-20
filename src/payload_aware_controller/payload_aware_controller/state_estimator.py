#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from data_interface.msg import MotionState


class StateEstimator(Node):

    def __init__(self):

        super().__init__("state_estimator")

        self.prev_velocity = None
        self.prev_time = None

        self.filtered_acceleration = 0.0
        self.declare_parameter("alpha", 0.2) #low pass filter
        self.alpha = self.get_parameter("alpha").value
        self.state_pub = self.create_publisher(
            MotionState,
            "/motion_state",
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            10
        )

        self.get_logger().info("State Estimator Started")

    def odom_callback(self, msg):

        current_velocity = msg.twist.twist.linear.x
        yaw_rate = msg.twist.twist.angular.z

        # Remove numerical noise
        if abs(current_velocity) < 1e-5:
            current_velocity = 0.0

        if abs(yaw_rate) < 1e-5:
            yaw_rate = 0.0

        current_time = (
            msg.header.stamp.sec +
            msg.header.stamp.nanosec * 1e-9
        )

        # First odometry message
        if self.prev_time is None:

            self.prev_time = current_time
            self.prev_velocity = current_velocity

            state = MotionState()
            state.stamp = msg.header.stamp
            state.velocity = current_velocity
            state.acceleration = 0.0
            state.yaw_rate = yaw_rate

            self.state_pub.publish(state)
            return

        # Compute dt
        dt = current_time - self.prev_time

        acceleration = 0.0

        if dt > 1e-6:

            acceleration = (
                current_velocity - self.prev_velocity
            ) / dt

            # Low-pass filter
            self.filtered_acceleration = (
                self.alpha * acceleration +
                (1.0 - self.alpha) * self.filtered_acceleration
            )

            if abs(self.filtered_acceleration) < 1e-5:
                self.filtered_acceleration = 0.0

        # Update previous values
        self.prev_time = current_time
        self.prev_velocity = current_velocity

        # Publish
        state = MotionState()

        state.stamp = msg.header.stamp
        state.velocity = current_velocity
        state.acceleration = self.filtered_acceleration
        state.yaw_rate = yaw_rate

        self.state_pub.publish(state)


def main(args=None):

    rclpy.init(args=args)

    node = StateEstimator()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()