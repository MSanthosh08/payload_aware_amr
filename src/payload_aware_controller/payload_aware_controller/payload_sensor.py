#!/usr/bin/env python3

from collections import deque
from statistics import median

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Wrench
from data_interface.msg import PayloadState, MotionState


class PayloadSensor(Node):

    def __init__(self):
        super().__init__("payload_sensor")

        # ----------------------------------------------------------
        # Parameters
        # ----------------------------------------------------------
        self.declare_parameter("robot_mass", 32.057665)
        self.declare_parameter("platform_mass", 0.5)
        self.declare_parameter("gravity", 9.81)

        self.declare_parameter("filter_alpha", 0.15)
        self.declare_parameter("mass_alpha", 0.15)

        self.declare_parameter("median_window", 5)
        self.declare_parameter("max_payload_mass", 50.0)

        self.declare_parameter("min_force", 0.1)

        # Payload mass is allowed to change only at this maximum rate.
        self.declare_parameter("max_mass_rate", 8.0)

        # Payload estimation is held during strong motion.
        self.declare_parameter("motion_acceleration_threshold", 0.15)
        self.declare_parameter("motion_yaw_rate_threshold", 0.15)

        # ----------------------------------------------------------
        # Parameters
        # ----------------------------------------------------------
        self.robot_mass = float(
            self.get_parameter("robot_mass").value
        )
        self.platform_mass = float(
            self.get_parameter("platform_mass").value
        )
        self.gravity = float(
            self.get_parameter("gravity").value
        )

        self.force_alpha = float(
            self.get_parameter("filter_alpha").value
        )
        self.mass_alpha = float(
            self.get_parameter("mass_alpha").value
        )

        self.median_window = int(
            self.get_parameter("median_window").value
        )
        self.max_payload_mass = float(
            self.get_parameter("max_payload_mass").value
        )
        self.min_force = float(
            self.get_parameter("min_force").value
        )
        self.max_mass_rate = float(
            self.get_parameter("max_mass_rate").value
        )

        self.motion_acceleration_threshold = float(
            self.get_parameter(
                "motion_acceleration_threshold"
            ).value
        )
        self.motion_yaw_rate_threshold = float(
            self.get_parameter(
                "motion_yaw_rate_threshold"
            ).value
        )

        # ----------------------------------------------------------
        # Filter state
        # ----------------------------------------------------------
        self.force_history = deque(
            maxlen=self.median_window
        )

        self.filtered_force = None
        self.filtered_payload_mass = None
        self.last_time = None

        # ----------------------------------------------------------
        # Motion state
        # ----------------------------------------------------------
        self.current_acceleration = 0.0
        self.current_yaw_rate = 0.0
        self.motion_received = False

        # ----------------------------------------------------------
        # ROS interfaces
        # ----------------------------------------------------------
        self.wrench_sub = self.create_subscription(
            Wrench,
            "/payload_load",
            self.wrench_callback,
            10
        )

        self.motion_sub = self.create_subscription(
            MotionState,
            "/motion_state",
            self.motion_callback,
            10
        )

        self.publisher = self.create_publisher(
            PayloadState,
            "/payload_state",
            10
        )

        self.get_logger().info("Payload Sensor V2 Started")

    def motion_callback(self, msg):

        self.current_acceleration = float(msg.acceleration)
        self.current_yaw_rate = float(msg.yaw_rate)
        self.motion_received = True

    def motion_is_valid_for_payload_update(self):

        if not self.motion_received:
            # At startup, allow the estimator to establish its
            # initial value. Once motion feedback exists, gating
            # becomes active.
            return True

        return (
            abs(self.current_acceleration)
            <= self.motion_acceleration_threshold
            and
            abs(self.current_yaw_rate)
            <= self.motion_yaw_rate_threshold
        )

    def wrench_callback(self, msg):

        now = self.get_clock().now()
        now_seconds = now.nanoseconds * 1e-9

        if self.last_time is None:
            dt = 0.02
        else:
            dt = now_seconds - self.last_time
            if dt <= 0.0 or dt > 1.0:
                dt = 0.02

        self.last_time = now_seconds

        # ----------------------------------------------------------
        # Raw vertical force
        # ----------------------------------------------------------
        raw_force = abs(float(msg.force.z))

        # Remove very small sensor noise.
        if raw_force < self.min_force:
            raw_force = 0.0

        # ----------------------------------------------------------
        # Median filter: rejects short spikes before low-pass
        # ----------------------------------------------------------
        self.force_history.append(raw_force)

        median_force = median(self.force_history)

        # ----------------------------------------------------------
        # Low-pass filter
        # ----------------------------------------------------------
        if self.filtered_force is None:
            self.filtered_force = median_force
        else:
            self.filtered_force = (
                self.force_alpha * median_force
                + (1.0 - self.force_alpha)
                * self.filtered_force
            )

        force = max(self.filtered_force, 0.0)

        # ----------------------------------------------------------
        # Force -> payload mass
        # ----------------------------------------------------------
        measured_mass = force / self.gravity

        payload_candidate = (
            measured_mass - self.platform_mass
        )

        payload_candidate = max(
            payload_candidate,
            0.0
        )

        payload_candidate = min(
            payload_candidate,
            self.max_payload_mass
        )

        # ----------------------------------------------------------
        # Motion gating
        #
        # During strong acceleration/turning, hold the last
        # trusted payload estimate instead of interpreting dynamic
        # force changes as real payload changes.
        # ----------------------------------------------------------
        motion_valid = self.motion_is_valid_for_payload_update()

        if self.filtered_payload_mass is None:
            self.filtered_payload_mass = payload_candidate

        elif motion_valid:

            candidate = (
                self.mass_alpha * payload_candidate
                + (1.0 - self.mass_alpha)
                * self.filtered_payload_mass
            )

            # ------------------------------------------------------
            # Rate limiter: prevents unrealistic instantaneous
            # changes in physical payload mass.
            # ------------------------------------------------------
            max_mass_change = (
                self.max_mass_rate * dt
            )

            delta_mass = (
                candidate - self.filtered_payload_mass
            )

            delta_mass = max(
                -max_mass_change,
                min(
                    delta_mass,
                    max_mass_change
                )
            )

            self.filtered_payload_mass += delta_mass

        # ----------------------------------------------------------
        # Validity
        # ----------------------------------------------------------
        valid = (
            self.filtered_payload_mass >= 0.0
            and
            self.filtered_payload_mass <= self.max_payload_mass
        )

        total_mass = (
            self.robot_mass
            + self.filtered_payload_mass
        )

        # ----------------------------------------------------------
        # Publish
        # ----------------------------------------------------------
        state = PayloadState()

        state.header.stamp = now.to_msg()
        state.force = force
        state.payload_mass = self.filtered_payload_mass
        state.total_mass = total_mass
        state.valid = valid

        self.publisher.publish(state)


def main(args=None):

    rclpy.init(args=args)

    node = PayloadSensor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()