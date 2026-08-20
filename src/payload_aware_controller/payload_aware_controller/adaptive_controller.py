#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from data_interface.msg import MotionState, PayloadState


class AdaptiveController(Node):

    def __init__(self):

        super().__init__("adaptive_controller")

        # ==========================================================
        # Parameters
        # ==========================================================

        self.declare_parameter(
            "base_mass",
            32.057665
        )

        self.declare_parameter(
            "reference_acceleration",
            1.0
        )

        self.declare_parameter(
            "reference_braking_acceleration",
            1.0
        )

        self.declare_parameter(
            "safe_stopping_distance",
            0.50
        )

        self.declare_parameter(
            "max_angular_velocity",
            1.0
        )

        # ==========================================================
        # Read parameters
        # ==========================================================

        self.base_mass = float(
            self.get_parameter(
                "base_mass"
            ).value
        )

        self.reference_acceleration = float(
            self.get_parameter(
                "reference_acceleration"
            ).value
        )

        self.reference_braking_acceleration = float(
            self.get_parameter(
                "reference_braking_acceleration"
            ).value
        )

        self.safe_stopping_distance = float(
            self.get_parameter(
                "safe_stopping_distance"
            ).value
        )

        self.max_angular_velocity = float(
            self.get_parameter(
                "max_angular_velocity"
            ).value
        )

        # ==========================================================
        # Initial mass
        #
        # Until payload sensor data arrives, use base mass only.
        # ==========================================================

        self.measured_payload_mass = 0.0

        self.total_mass = self.base_mass

        self.payload_received = False

        # ==========================================================
        # Equivalent drive and braking force
        #
        # These represent the maximum force that the robot
        # should use while adapting to payload.
        # ==========================================================

        self.drive_force = (
            self.base_mass *
            self.reference_acceleration
        )

        self.braking_force = (
            self.base_mass *
            self.reference_braking_acceleration
        )

        # ==========================================================
        # Initial safe acceleration
        # ==========================================================

        self.safe_acceleration = (
            self.drive_force /
            self.total_mass
        )

        self.safe_braking_acceleration = (
            self.braking_force /
            self.total_mass
        )

        # ==========================================================
        # Initial safe velocity
        # ==========================================================

        self.safe_velocity = math.sqrt(
            2.0 *
            self.safe_braking_acceleration *
            self.safe_stopping_distance
        )

        # ==========================================================
        # Motion feedback
        # ==========================================================

        self.current_velocity = 0.0
        self.current_acceleration = 0.0
        self.current_yaw_rate = 0.0

        self.motion_received = False

        # ==========================================================
        # Requested command
        # ==========================================================

        self.target_linear_velocity = 0.0
        self.target_angular_velocity = 0.0

        # ==========================================================
        # Actual controller output
        # ==========================================================

        self.output_linear_velocity = 0.0
        self.output_angular_velocity = 0.0

        # ==========================================================
        # Publishers
        # ==========================================================

        self.cmd_pub = self.create_publisher(
            Twist,
            "/cmd_vel",
            10
        )

        # ==========================================================
        # Subscribers
        # ==========================================================

        self.cmd_sub = self.create_subscription(
            Twist,
            "/cmd_vel_raw",
            self.cmd_callback,
            10
        )

        self.motion_sub = self.create_subscription(
            MotionState,
            "/motion_state",
            self.motion_callback,
            10
        )

        self.payload_sub = self.create_subscription(
            PayloadState,
            "/payload_state",
            self.payload_callback,
            10
        )

        # ==========================================================
        # Control loop
        # ==========================================================

        self.control_period = 0.02

        self.timer = self.create_timer(
            self.control_period,
            self.control_loop
        )

        # ==========================================================
        # Startup information
        # ==========================================================

        self.get_logger().info(
            "========================================"
        )

        self.get_logger().info(
            "Adaptive Controller Started"
        )

        self.get_logger().info(
            f"Base mass        : "
            f"{self.base_mass:.4f} kg"
        )

        self.get_logger().info(
            f"Drive force      : "
            f"{self.drive_force:.4f} N"
        )

        self.get_logger().info(
            f"Braking force    : "
            f"{self.braking_force:.4f} N"
        )

        self.get_logger().info(
            "Waiting for payload sensor..."
        )

        self.get_logger().info(
            "========================================"
        )

    # ==============================================================
    # Command callback
    # ==============================================================

    def cmd_callback(self, msg):

        self.target_linear_velocity = (
            msg.linear.x
        )

        self.target_angular_velocity = (
            msg.angular.z
        )

    # ==============================================================
    # Motion-state callback
    # ==============================================================

    def motion_callback(self, msg):

        self.current_velocity = (
            msg.velocity
        )

        self.current_acceleration = (
            msg.acceleration
        )

        self.current_yaw_rate = (
            msg.yaw_rate
        )

        self.motion_received = True

    # ==============================================================
    # Payload-state callback
    # ==============================================================

    def payload_callback(self, msg):

        # ----------------------------------------------------------
        # Ignore invalid sensor measurements
        # ----------------------------------------------------------

        if not msg.valid:
            return

        if msg.payload_mass < 0.0:
            return

        if msg.total_mass <= self.base_mass:
            total_mass = self.base_mass
        else:
            total_mass = msg.total_mass

        # ----------------------------------------------------------
        # Store measured payload
        # ----------------------------------------------------------

        self.measured_payload_mass = (
            msg.payload_mass
        )

        self.total_mass = total_mass

        self.payload_received = True

        # ----------------------------------------------------------
        # Recalculate acceleration limit
        # ----------------------------------------------------------

        self.safe_acceleration = (
            self.drive_force /
            self.total_mass
        )

        # ----------------------------------------------------------
        # Recalculate braking limit
        # ----------------------------------------------------------

        self.safe_braking_acceleration = (
            self.braking_force /
            self.total_mass
        )

        # ----------------------------------------------------------
        # Recalculate safe velocity
        # ----------------------------------------------------------

        self.safe_velocity = math.sqrt(
            2.0 *
            self.safe_braking_acceleration *
            self.safe_stopping_distance
        )

    # ==============================================================
    # Adaptive control loop
    # ==============================================================

    def control_loop(self):

        dt = self.control_period

        # ----------------------------------------------------------
        # Wait for motion feedback
        # ----------------------------------------------------------

        if not self.motion_received:

            cmd = Twist()

            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

            self.cmd_pub.publish(cmd)

            return

        # ----------------------------------------------------------
        # Wait for valid payload measurement
        # ----------------------------------------------------------

        if not self.payload_received:

            cmd = Twist()

            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

            self.cmd_pub.publish(cmd)

            return

        # ----------------------------------------------------------
        # Limit requested velocity
        # ----------------------------------------------------------

        target_velocity = (
            self.target_linear_velocity
        )

        if target_velocity > self.safe_velocity:

            target_velocity = self.safe_velocity

        elif target_velocity < -self.safe_velocity:

            target_velocity = -self.safe_velocity

        # ----------------------------------------------------------
        # Calculate velocity error
        # ----------------------------------------------------------

        velocity_error = (
            target_velocity -
            self.output_linear_velocity
        )

        # ----------------------------------------------------------
        # Acceleration limiting
        # ----------------------------------------------------------

        if velocity_error > 0.0:

            max_velocity_change = (
                self.safe_acceleration *
                dt
            )

            self.output_linear_velocity += min(
                velocity_error,
                max_velocity_change
            )

        else:

            max_velocity_change = (
                self.safe_braking_acceleration *
                dt
            )

            self.output_linear_velocity += max(
                velocity_error,
                -max_velocity_change
            )

        # ----------------------------------------------------------
        # Feedback safety check
        #
        # If measured velocity is above the safe velocity,
        # force the controller to brake.
        # ----------------------------------------------------------

        if abs(self.current_velocity) > self.safe_velocity:

            braking_change = (
                self.safe_braking_acceleration *
                dt
            )

            if self.current_velocity > 0.0:

                self.output_linear_velocity -= (
                    braking_change
                )

            else:

                self.output_linear_velocity += (
                    braking_change
                )

        # ----------------------------------------------------------
        # Final velocity clamp
        # ----------------------------------------------------------

        self.output_linear_velocity = max(
            -self.safe_velocity,
            min(
                self.output_linear_velocity,
                self.safe_velocity
            )
        )

        # ----------------------------------------------------------
        # Angular velocity limiting
        # ----------------------------------------------------------

        self.output_angular_velocity = max(
            -self.max_angular_velocity,
            min(
                self.target_angular_velocity,
                self.max_angular_velocity
            )
        )

        # ----------------------------------------------------------
        # Publish command
        # ----------------------------------------------------------

        cmd = Twist()

        cmd.linear.x = (
            self.output_linear_velocity
        )

        cmd.angular.z = (
            self.output_angular_velocity
        )

        self.cmd_pub.publish(cmd)

    # ==============================================================
    # Shutdown
    # ==============================================================

    def destroy_node(self):

        self.get_logger().info(
            "Adaptive Controller Stopped"
        )

        super().destroy_node()


# ==============================================================
# Main
# ==============================================================

def main(args=None):

    rclpy.init(args=args)

    node = AdaptiveController()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":

    main()