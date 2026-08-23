#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped
from data_interface.msg import MotionState, PayloadState


class AdaptiveController(Node):

    def __init__(self):

        super().__init__("adaptive_controller")

        # ----------------------------------------------------------
        # Parameters
        # ----------------------------------------------------------
        self.declare_parameter("base_mass", 32.057665)

        self.declare_parameter("reference_acceleration", 1.0)
        self.declare_parameter("reference_braking_acceleration", 1.0)

        self.declare_parameter("safe_stopping_distance", 0.50)
        self.declare_parameter("max_angular_velocity", 1.0)

        # Velocity feedback gain.
        # Units are approximately 1/s because error is m/s and
        # feedback contribution is m/s^2.
        self.declare_parameter("velocity_kp", 1.5)

        # Deadband prevents small measurement noise from creating
        # continuous command changes.
        self.declare_parameter("velocity_deadband", 0.01)

        # Maximum adaptive acceleration requested from the command
        # generator. Safety limits are still applied afterwards.
        self.declare_parameter("max_adaptive_acceleration", 1.5)

        # ----------------------------------------------------------
        # Read parameters
        # ----------------------------------------------------------
        self.base_mass = float(
            self.get_parameter("base_mass").value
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

        self.velocity_kp = float(
            self.get_parameter("velocity_kp").value
        )

        self.velocity_deadband = float(
            self.get_parameter(
                "velocity_deadband"
            ).value
        )

        self.max_adaptive_acceleration = float(
            self.get_parameter(
                "max_adaptive_acceleration"
            ).value
        )

        # ----------------------------------------------------------
        # Payload / mass state
        # ----------------------------------------------------------
        self.measured_payload_mass = 0.0
        self.total_mass = self.base_mass
        self.payload_received = False

        # Equivalent force capability based on the original
        # reference acceleration.
        self.drive_force = (
            self.base_mass
            * self.reference_acceleration
        )

        self.braking_force = (
            self.base_mass
            * self.reference_braking_acceleration
        )

        self.safe_acceleration = (
            self.drive_force
            / self.total_mass
        )

        self.safe_braking_acceleration = (
            self.braking_force
            / self.total_mass
        )

        self.safe_velocity = self.calculate_safe_velocity()

        # ----------------------------------------------------------
        # Motion feedback
        # ----------------------------------------------------------
        self.current_velocity = 0.0
        self.current_acceleration = 0.0
        self.current_yaw_rate = 0.0
        self.motion_received = False

        # ----------------------------------------------------------
        # Requested command
        # ----------------------------------------------------------
        self.target_linear_velocity = 0.0
        self.target_angular_velocity = 0.0

        # ----------------------------------------------------------
        # Controller output
        # ----------------------------------------------------------
        self.output_linear_velocity = 0.0
        self.output_angular_velocity = 0.0

        # ----------------------------------------------------------
        # ROS interfaces
        # ----------------------------------------------------------
        self.cmd_pub = self.create_publisher(
            TwistStamped,
            "diff_drive_controller/cmd_vel",
            10
        )

        self.cmd_sub = self.create_subscription(
            TwistStamped,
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

        self.control_period = 0.02

        self.timer = self.create_timer(
            self.control_period,
            self.control_loop
        )

        self.get_logger().info(
            "========================================"
        )
        self.get_logger().info(
            "Adaptive Controller V2 Started"
        )
        self.get_logger().info(
            f"Base mass: {self.base_mass:.4f} kg"
        )
        self.get_logger().info(
            f"Velocity Kp: {self.velocity_kp:.3f}"
        )
        self.get_logger().info(
            "Using actual velocity feedback"
        )
        self.get_logger().info(
            "Using payload-adaptive acceleration limits"
        )
        self.get_logger().info(
            "========================================"
        )

    def calculate_safe_velocity(self):

        return math.sqrt(
            max(
                0.0,
                2.0
                * self.safe_braking_acceleration
                * self.safe_stopping_distance
            )
        )

    def cmd_callback(self, msg):

        self.target_linear_velocity = float(
            msg.twist.linear.x
        )

        self.target_angular_velocity = float(
            msg.twist.angular.z
        )

    def motion_callback(self, msg):

        self.current_velocity = float(msg.velocity)
        self.current_acceleration = float(msg.acceleration)
        self.current_yaw_rate = float(msg.yaw_rate)

        self.motion_received = True

    def payload_callback(self, msg):

        if not msg.valid:
            return

        if msg.payload_mass < 0.0:
            return

        if msg.total_mass < self.base_mass:
            total_mass = self.base_mass
        else:
            total_mass = float(msg.total_mass)

        self.measured_payload_mass = float(
            msg.payload_mass
        )

        self.total_mass = total_mass
        self.payload_received = True

        # ----------------------------------------------------------
        # Payload-aware safe acceleration
        #
        # The available force is kept fixed. Therefore a heavier
        # robot receives a lower safe acceleration limit.
        # ----------------------------------------------------------
        self.safe_acceleration = (
            self.drive_force
            / self.total_mass
        )

        self.safe_braking_acceleration = (
            self.braking_force
            / self.total_mass
        )

        self.safe_velocity = self.calculate_safe_velocity()

    def control_loop(self):

        dt = self.control_period

        # ----------------------------------------------------------
        # Wait for feedback
        # ----------------------------------------------------------
        if not self.motion_received:
            self.publish_zero()
            return

        if not self.payload_received:
            self.publish_zero()
            return

        # ----------------------------------------------------------
        # Limit target velocity according to payload
        # ----------------------------------------------------------
        target_velocity = max(
            -self.safe_velocity,
            min(
                self.target_linear_velocity,
                self.safe_velocity
            )
        )

        # ----------------------------------------------------------
        # IMPORTANT V2 CHANGE:
        #
        # Feedback error is based on ACTUAL measured velocity,
        # not on the controller's own previous command.
        # ----------------------------------------------------------
        velocity_error = (
            target_velocity
            - self.current_velocity
        )

        # ----------------------------------------------------------
        # Adaptive feedback acceleration
        #
        # The measured payload changes the allowable acceleration
        # envelope:
        #
        #     a_max = F_available / m_total
        #
        # The velocity controller then uses the ACTUAL measured
        # velocity to determine how much acceleration is required.
        # ----------------------------------------------------------
        if abs(velocity_error) <= self.velocity_deadband:

            acceleration_command = 0.0

        else:

            feedback_acceleration = (
                self.velocity_kp
                * velocity_error
            )

            acceleration_command = max(
                -self.safe_braking_acceleration,
                min(
                    feedback_acceleration,
                    self.safe_acceleration
                )
            )

        # ----------------------------------------------------------
        # Additional absolute command-generation limit
        # ----------------------------------------------------------
        acceleration_command = max(
            -self.max_adaptive_acceleration,
            min(
                acceleration_command,
                self.max_adaptive_acceleration
            )
        )

        # ----------------------------------------------------------
        # Integrate acceleration into velocity command.
        #
        # This creates a smooth velocity command while the actual
        # velocity feedback determines how aggressively the command
        # is adapted.
        # ----------------------------------------------------------
        self.output_linear_velocity += (
            acceleration_command * dt
        )

        # ----------------------------------------------------------
        # Final target and safety clamp
        # ----------------------------------------------------------
        self.output_linear_velocity = max(
            -self.safe_velocity,
            min(
                self.output_linear_velocity,
                self.safe_velocity
            )
        )

        # ----------------------------------------------------------
        # If the actual robot is already beyond the safe velocity,
        # force the command toward zero.
        # ----------------------------------------------------------
        if abs(self.current_velocity) > self.safe_velocity:

            if self.current_velocity > 0.0:
                self.output_linear_velocity = max(
                    0.0,
                    self.output_linear_velocity
                    - self.safe_braking_acceleration * dt
                )
            else:
                self.output_linear_velocity = min(
                    0.0,
                    self.output_linear_velocity
                    + self.safe_braking_acceleration * dt
                )

        # ----------------------------------------------------------
        # Prevent command from moving away from a zero target while
        # the target is zero.
        # ----------------------------------------------------------
        if abs(target_velocity) < self.velocity_deadband:

            if abs(self.current_velocity) < self.velocity_deadband:
                self.output_linear_velocity = 0.0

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
        # Publish
        # ----------------------------------------------------------
        cmd = TwistStamped()
        
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.twist.linear.x = self.output_linear_velocity
        cmd.twist.angular.z = self.output_angular_velocity

        self.cmd_pub.publish(cmd)

    def publish_zero(self):

        cmd = TwistStamped()

        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.twist.linear.x = 0.0
        cmd.twist.angular.z = 0.0

        self.cmd_pub.publish(cmd)

    def destroy_node(self):

        self.get_logger().info(
            "Adaptive Controller V2 Stopped"
        )

        super().destroy_node()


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