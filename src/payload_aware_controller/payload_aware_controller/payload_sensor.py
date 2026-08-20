#!/usr/bin/env python3

from collections import deque
from statistics import median, pstdev

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Wrench
from data_interface.msg import PayloadState, MotionState


class PayloadSensor(Node):

    def __init__(self):
        super().__init__("payload_sensor")

        self.declare_parameter("robot_mass", 32.057665)
        self.declare_parameter("platform_mass", 0.5)
        self.declare_parameter("gravity", 9.81)

        self.declare_parameter("filter_alpha", 0.15)
        self.declare_parameter("mass_alpha", 0.15)
        self.declare_parameter("median_window", 5)

        self.declare_parameter("max_payload_mass", 50.0)
        self.declare_parameter("min_force", 0.1)
        self.declare_parameter("max_mass_rate", 8.0)

        self.declare_parameter("motion_acceleration_threshold", 0.15)
        self.declare_parameter("motion_yaw_rate_threshold", 0.15)

        self.declare_parameter("force_stability_window", 25)
        self.declare_parameter("force_std_threshold", 1.0)
        self.declare_parameter("settling_time", 1.5)

        self.robot_mass = float(self.get_parameter("robot_mass").value)
        self.platform_mass = float(self.get_parameter("platform_mass").value)
        self.gravity = float(self.get_parameter("gravity").value)

        self.force_alpha = float(self.get_parameter("filter_alpha").value)
        self.mass_alpha = float(self.get_parameter("mass_alpha").value)
        self.median_window = int(self.get_parameter("median_window").value)

        self.max_payload_mass = float(self.get_parameter("max_payload_mass").value)
        self.min_force = float(self.get_parameter("min_force").value)
        self.max_mass_rate = float(self.get_parameter("max_mass_rate").value)

        self.motion_acceleration_threshold = float(
            self.get_parameter("motion_acceleration_threshold").value
        )
        self.motion_yaw_rate_threshold = float(
            self.get_parameter("motion_yaw_rate_threshold").value
        )

        self.force_stability_window = int(
            self.get_parameter("force_stability_window").value
        )
        self.force_std_threshold = float(
            self.get_parameter("force_std_threshold").value
        )
        self.settling_time = float(
            self.get_parameter("settling_time").value
        )

        self.force_history = deque(maxlen=self.median_window)
        self.force_stability_history = deque(maxlen=self.force_stability_window)

        self.filtered_force = None
        self.filtered_payload_mass = None
        self.last_time = None

        self.current_acceleration = 0.0
        self.current_yaw_rate = 0.0
        self.motion_received = False

        # Latched dynamic-event state. Once entered, the payload
        # estimate is held until motion and force have settled.
        self.dynamic_hold = False
        self.stable_since = None

        self.wrench_sub = self.create_subscription(
            Wrench, "/payload_load", self.wrench_callback, 10
        )
        self.motion_sub = self.create_subscription(
            MotionState, "/motion_state", self.motion_callback, 10
        )
        self.publisher = self.create_publisher(
            PayloadState, "/payload_state", 10
        )

        self.get_logger().info("Payload Sensor V2.1 Started")
        self.get_logger().info(
            f"Force stability: {self.force_stability_window} samples, "
            f"std <= {self.force_std_threshold:.2f} N"
        )
        self.get_logger().info(
            f"Settling time: {self.settling_time:.2f} s"
        )

    def motion_callback(self, msg):
        self.current_acceleration = float(msg.acceleration)
        self.current_yaw_rate = float(msg.yaw_rate)
        self.motion_received = True

    def dynamic_motion_detected(self):
        return (
            abs(self.current_acceleration) > self.motion_acceleration_threshold
            or abs(self.current_yaw_rate) > self.motion_yaw_rate_threshold
        )

    def force_is_stable(self):
        if len(self.force_stability_history) < self.force_stability_window:
            return False
        return pstdev(self.force_stability_history) <= self.force_std_threshold

    def update_dynamic_state(self, now_seconds):
        # Any new dynamic motion immediately re-enters HOLD.
        if self.dynamic_motion_detected():
            if not self.dynamic_hold:
                self.get_logger().debug(
                    "Dynamic event detected: holding payload estimate"
                )
            self.dynamic_hold = True
            self.stable_since = None
            self.force_stability_history.clear()
            return False

        if not self.dynamic_hold:
            return True

        # Still holding until force becomes stable.
        if not self.force_is_stable():
            self.stable_since = None
            return False

        if self.stable_since is None:
            self.stable_since = now_seconds
            return False

        if now_seconds - self.stable_since < self.settling_time:
            return False

        self.dynamic_hold = False
        self.stable_since = None
        self.get_logger().debug(
            "Dynamic event settled: payload estimation resumed"
        )
        return True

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

        raw_force = abs(float(msg.force.z))
        if raw_force < self.min_force:
            raw_force = 0.0

        # Median filter for short spikes.
        self.force_history.append(raw_force)
        median_force = median(self.force_history)

        # Low-pass filter.
        if self.filtered_force is None:
            self.filtered_force = median_force
        else:
            self.filtered_force = (
                self.force_alpha * median_force
                + (1.0 - self.force_alpha) * self.filtered_force
            )

        force = max(self.filtered_force, 0.0)

        # Only collect force-stability samples while not in a dynamic
        # event. Dynamic-event entry clears this history.
        if not self.dynamic_hold:
            self.force_stability_history.append(force)

        allow_mass_update = self.update_dynamic_state(now_seconds)

        # Force -> payload mass.
        measured_mass = force / self.gravity
        payload_candidate = measured_mass - self.platform_mass
        payload_candidate = max(
            0.0, min(payload_candidate, self.max_payload_mass)
        )

        # Initial estimate.
        if self.filtered_payload_mass is None:
            self.filtered_payload_mass = payload_candidate

        # Update only after the complete stability conditions pass.
        elif allow_mass_update:
            candidate = (
                self.mass_alpha * payload_candidate
                + (1.0 - self.mass_alpha) * self.filtered_payload_mass
            )

            max_mass_change = self.max_mass_rate * dt
            delta_mass = candidate - self.filtered_payload_mass
            delta_mass = max(
                -max_mass_change,
                min(delta_mass, max_mass_change)
            )
            self.filtered_payload_mass += delta_mass

        payload_mass = max(
            0.0,
            min(self.filtered_payload_mass, self.max_payload_mass)
        )
        total_mass = self.robot_mass + payload_mass

        state = PayloadState()
        state.header.stamp = now.to_msg()
        state.force = force
        state.payload_mass = payload_mass
        state.total_mass = total_mass
        state.valid = True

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