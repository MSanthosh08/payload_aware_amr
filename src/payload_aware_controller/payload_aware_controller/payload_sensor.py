import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Wrench
from data_interface.msg import PayloadState


class PayloadSensor(Node):

    def __init__(self):
        super().__init__('payload_sensor')

        # Parameters
        self.declare_parameter('robot_mass', 32.057665)
        self.declare_parameter('platform_mass', 0.5)
        self.declare_parameter('gravity', 9.81)
        self.declare_parameter('filter_alpha', 0.15)
        self.declare_parameter('max_payload_mass', 50.0)
        self.declare_parameter('min_force', 0.1)

        self.robot_mass = self.get_parameter(
            'robot_mass').value

        self.platform_mass = self.get_parameter(
            'platform_mass').value

        self.gravity = self.get_parameter(
            'gravity').value

        self.alpha = self.get_parameter(
            'filter_alpha').value

        self.max_payload_mass = self.get_parameter(
            'max_payload_mass').value

        self.min_force = self.get_parameter(
            'min_force').value

        # Filter state
        self.filtered_force = None

        # Subscriber
        self.subscription = self.create_subscription(
            Wrench,
            '/payload_load',
            self.wrench_callback,
            10
        )

        # Publisher
        self.publisher = self.create_publisher(
            PayloadState,
            '/payload_state',
            10
        )

        self.get_logger().info(
            'Payload sensor started'
        )

        self.get_logger().info(
            f'Robot mass: {self.robot_mass:.3f} kg'
        )

        self.get_logger().info(
            f'Platform mass: {self.platform_mass:.3f} kg'
        )

    def wrench_callback(self, msg):

        # Raw vertical force
        raw_force = abs(msg.force.z)

        # --------------------------------------------------
        # LOW-PASS FILTER
        # --------------------------------------------------

        if self.filtered_force is None:
            self.filtered_force = raw_force
        else:
            self.filtered_force = (
                self.alpha * raw_force
                + (1.0 - self.alpha) * self.filtered_force
            )

        force = self.filtered_force

        # --------------------------------------------------
        # FORCE -> MASS
        # --------------------------------------------------

        measured_mass = force / self.gravity

        # Remove platform mass
        payload_mass = (
            measured_mass
            - self.platform_mass
        )

        # Prevent negative payload
        payload_mass = max(
            payload_mass,
            0.0
        )

        # --------------------------------------------------
        # TOTAL MASS
        # --------------------------------------------------

        total_mass = (
            self.robot_mass
            + payload_mass
        )

        # --------------------------------------------------
        # VALIDITY
        # --------------------------------------------------

        valid = (
            force > self.min_force
            and payload_mass <= self.max_payload_mass
        )

        # --------------------------------------------------
        # PUBLISH
        # --------------------------------------------------

        state = PayloadState()

        state.header.stamp = (
            self.get_clock().now().to_msg()
        )

        state.force = force

        state.payload_mass = payload_mass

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


if __name__ == '__main__':
    main()