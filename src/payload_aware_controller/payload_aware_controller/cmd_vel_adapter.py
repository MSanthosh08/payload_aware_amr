import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TwistStamped


class CmdVelAdapter(Node):

    def __init__(self):
        super().__init__("cmd_vel_adapter")

        self.subscription = self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cmd_vel_callback,
            10,
        )

        self.publisher = self.create_publisher(
            TwistStamped,
            "/diff_drive_controller/cmd_vel",
            10,
        )

        self.get_logger().info(
            "Cmd Vel Adapter: /cmd_vel -> /diff_drive_controller/cmd_vel"
        )

    def cmd_vel_callback(self, msg):

        output = TwistStamped()

        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = "base_link"

        output.twist = msg

        self.publisher.publish(output)


def main(args=None):

    rclpy.init(args=args)

    node = CmdVelAdapter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
