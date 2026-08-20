#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from data_interface.msg import MotionState


class StateEstimator(Node):

    def __init__(self):
        super().__init__("state_estimator")

        # ----------------------------------------------------------
        # Parameters
        # ----------------------------------------------------------
        self.declare_parameter("velocity_alpha", 0.40)
        self.declare_parameter("acceleration_alpha", 0.20)
        self.declare_parameter("max_acceleration_measurement", 10.0)
        self.declare_parameter("zero_velocity_threshold", 1e-4)
        self.declare_parameter("zero_yaw_rate_threshold", 1e-4)
        self.declare_parameter("max_dt", 0.5)

        self.velocity_alpha = float(
            self.get_parameter("velocity_alpha").value
        )
        self.acceleration_alpha = float(
            self.get_parameter("acceleration_alpha").value
        )
        self.max_acceleration_measurement = float(
            self.get_parameter("max_acceleration_measurement").value
        )
        self.zero_velocity_threshold = float(
            self.get_parameter("zero_velocity_threshold").value
        )
        self.zero_yaw_rate_threshold = float(
            self.get_parameter("zero_yaw_rate_threshold").value
        )
        self.max_dt = float(
            self.get_parameter("max_dt").value
        )

        # ----------------------------------------------------------
        # State
        # ----------------------------------------------------------
        self.prev_time = None
        self.filtered_velocity = None
        self.filtered_acceleration = 0.0

        # ----------------------------------------------------------
        # ROS interfaces
        # ----------------------------------------------------------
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

        self.get_logger().info("State Estimator V2 Started")

    def odom_callback(self, msg):

        raw_velocity = float(msg.twist.twist.linear.x)
        yaw_rate = float(msg.twist.twist.angular.z)

        if abs(raw_velocity) < self.zero_velocity_threshold:
            raw_velocity = 0.0

        if abs(yaw_rate) < self.zero_yaw_rate_threshold:
            yaw_rate = 0.0

        current_time = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec * 1e-9
        )

        # ----------------------------------------------------------
        # First measurement
        # ----------------------------------------------------------
        if self.prev_time is None:
            self.prev_time = current_time
            self.filtered_velocity = raw_velocity
            self.prev_filtered_velocity = raw_velocity
            self.filtered_acceleration = 0.0

            self.publish_state(
                msg.header.stamp,
                self.filtered_velocity,
                0.0,
                yaw_rate
            )
            return

        dt = current_time - self.prev_time

        # ----------------------------------------------------------
        # Invalid timestamp: reset derivative calculation
        # ----------------------------------------------------------
        if dt <= 1e-6 or dt > self.max_dt:
            self.prev_time = current_time
            self.filtered_velocity = raw_velocity
            self.filtered_acceleration = 0.0

            self.publish_state(
                msg.header.stamp,
                self.filtered_velocity,
                0.0,
                yaw_rate
            )
            return

        # ----------------------------------------------------------
        # Velocity low-pass filter
        # ----------------------------------------------------------
        self.filtered_velocity = (
            self.velocity_alpha * raw_velocity
            + (1.0 - self.velocity_alpha)
            * self.filtered_velocity
        )

        # ----------------------------------------------------------
        # Acceleration from filtered velocity
        # ----------------------------------------------------------
        raw_acceleration = (
            self.filtered_velocity
            - self.prev_filtered_velocity
        ) / dt if hasattr(self, "prev_filtered_velocity") else 0.0

        # Protect against numerical spikes.
        raw_acceleration = max(
            -self.max_acceleration_measurement,
            min(
                raw_acceleration,
                self.max_acceleration_measurement
            )
        )

        self.filtered_acceleration = (
            self.acceleration_alpha * raw_acceleration
            + (1.0 - self.acceleration_alpha)
            * self.filtered_acceleration
        )

        if abs(self.filtered_velocity) < self.zero_velocity_threshold:
            self.filtered_velocity = 0.0

        if abs(self.filtered_acceleration) < 1e-5:
            self.filtered_acceleration = 0.0

        # ----------------------------------------------------------
        # Update history
        # ----------------------------------------------------------
        self.prev_time = current_time
        self.prev_filtered_velocity = self.filtered_velocity

        self.publish_state(
            msg.header.stamp,
            self.filtered_velocity,
            self.filtered_acceleration,
            yaw_rate
        )

    def publish_state(
        self,
        stamp,
        velocity,
        acceleration,
        yaw_rate
    ):

        state = MotionState()

        state.stamp = stamp
        state.velocity = velocity
        state.acceleration = acceleration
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