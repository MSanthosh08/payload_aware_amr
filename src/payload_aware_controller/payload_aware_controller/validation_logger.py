#!/usr/bin/env python3

import csv
import os
import math
from datetime import datetime

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

from data_interface.msg import PayloadState
from data_interface.msg import MotionState


class ValidationLogger(Node):

    def __init__(self):

        super().__init__('validation_logger')

        # ----------------------------------------------------------
        # Latest payload values
        # ----------------------------------------------------------

        self.payload_force = 0.0
        self.payload_mass = 0.0
        self.total_mass = 0.0
        self.payload_valid = False

        # ----------------------------------------------------------
        # Latest motion values
        # ----------------------------------------------------------

        self.velocity = 0.0
        self.acceleration = 0.0
        self.yaw_rate = 0.0

        # ----------------------------------------------------------
        # Latest command values
        # ----------------------------------------------------------

        self.reference_velocity = 0.0
        self.reference_angular = 0.0
        self.cmd_velocity = 0.0
        self.cmd_angular = 0.0

        # ----------------------------------------------------------
        # Latest odometry values
        # ----------------------------------------------------------

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0

        # ----------------------------------------------------------
        # CSV directory
        # ----------------------------------------------------------

        self.log_directory = os.path.expanduser(
            '~/kkr_ros2_ws/validation_logs'
        )

        os.makedirs(
            self.log_directory,
            exist_ok=True
        )

        timestamp = datetime.now().strftime(
            '%Y%m%d_%H%M%S'
        )

        self.csv_path = os.path.join(
            self.log_directory,
            f'validation_{timestamp}.csv'
        )

        # ----------------------------------------------------------
        # CSV file
        # ----------------------------------------------------------

        self.csv_file = open(
            self.csv_path,
            'w',
            newline=''
        )

        self.csv_writer = csv.writer(
            self.csv_file
        )

        self.csv_writer.writerow([
            'time',
            'payload_force',
            'payload_mass',
            'total_mass',
            'payload_valid',
            'velocity',
            'acceleration',
            'yaw_rate',
            'reference_velocity',
            'reference_angular',
            'cmd_velocity',
            'cmd_angular',
            'odom_x',
            'odom_y',
            'odom_yaw'
        ])

        self.csv_file.flush()

        # ----------------------------------------------------------
        # Payload subscription
        # ----------------------------------------------------------

        self.payload_sub = self.create_subscription(
            PayloadState,
            '/payload_state',
            self.payload_callback,
            10
        )

        # ----------------------------------------------------------
        # Motion subscription
        # ----------------------------------------------------------

        self.motion_sub = self.create_subscription(
            MotionState,
            '/motion_state',
            self.motion_callback,
            10
        )

        # ----------------------------------------------------------
        # Command subscription
        # ----------------------------------------------------------

        self.reference_cmd_sub = self.create_subscription(
        TwistStamped,
        '/cmd_vel_raw',
        self.reference_cmd_callback,
        10 )

        self.controller_cmd_sub = self.create_subscription(
        TwistStamped,
        '/diff_drive_controller/cmd_vel',
        self.controller_cmd_callback,
        10 )

        # ----------------------------------------------------------
        # Odometry subscription
        # ----------------------------------------------------------

        self.odom_sub = self.create_subscription(
            Odometry,
            '/diff_drive_controller/odom',
            self.odom_callback,
            10
        )

        # ----------------------------------------------------------
        # Logging timer
        # ----------------------------------------------------------

        self.start_time = self.get_clock().now()

        self.timer = self.create_timer(
            0.1,
            self.log_data
        )

        # ----------------------------------------------------------
        # Display timer
        # ----------------------------------------------------------

        self.display_timer = self.create_timer(
            1.0,
            self.display_status
        )
        self.get_logger().info('========================================')
        self.get_logger().info('Payload Validation Logger Started')
        self.get_logger().info(f'CSV file: {self.csv_path}')
        self.get_logger().info('Odometry logging enabled')
        self.get_logger().info('========================================')

    # ==============================================================
    # Payload callback
    # ==============================================================

    def payload_callback(self, msg):

        self.payload_force = msg.force
        self.payload_mass = msg.payload_mass
        self.total_mass = msg.total_mass
        self.payload_valid = msg.valid

    # ==============================================================
    # Motion callback
    # ==============================================================

    def motion_callback(self, msg):

        self.velocity = msg.velocity
        self.acceleration = msg.acceleration
        self.yaw_rate = msg.yaw_rate

    # ==============================================================
    # Command callback
    # ==============================================================

    def reference_cmd_callback(self, msg):
        self.reference_velocity = msg.twist.linear.x
        self.reference_angular = msg.twist.angular.z

    def controller_cmd_callback(self, msg):
        self.cmd_velocity = msg.twist.linear.x
        self.cmd_angular = msg.twist.angular.z

    # ==============================================================
    # Odometry callback
    # ==============================================================

    def odom_callback(self, msg):

        # Position
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y

        # Quaternion
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w

        # Quaternion -> yaw
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)

        self.odom_yaw = math.atan2(
            siny_cosp,
            cosy_cosp
        )

    # ==============================================================
    # Log data
    # ==============================================================

    def log_data(self):

        elapsed = (
            self.get_clock().now() -
            self.start_time
        ).nanoseconds / 1e9

        self.csv_writer.writerow([
            f'{elapsed:.3f}',
            f'{self.payload_force:.6f}',
            f'{self.payload_mass:.6f}',
            f'{self.total_mass:.6f}',
            self.payload_valid,
            f'{self.velocity:.6f}',
            f'{self.acceleration:.6f}',
            f'{self.yaw_rate:.6f}',
            f'{self.reference_velocity:.6f}',
            f'{self.reference_angular:.6f}',
            f'{self.cmd_velocity:.6f}',
            f'{self.cmd_angular:.6f}',
            f'{self.odom_x:.6f}',
            f'{self.odom_y:.6f}',
            f'{self.odom_yaw:.6f}'
        ])

        self.csv_file.flush()

    # ==============================================================
    # Display live status
    # ==============================================================

    def display_status(self):

        print()
        print('============================================================')
        print('             PAYLOAD-AWARE AMR LIVE STATUS')
        print('============================================================')

        print(
            f'Payload Force       : '
            f'{self.payload_force:.3f} N'
        )

        print(
            f'Payload Mass        : '
            f'{self.payload_mass:.3f} kg'
        )

        print(
            f'Total Mass          : '
            f'{self.total_mass:.3f} kg'
        )

        print(
            f'Sensor Valid        : '
            f'{self.payload_valid}'
        )

        print('------------------------------------------------------------')

        print(
            f'Velocity            : '
            f'{self.velocity:.3f} m/s'
        )

        print(
            f'Acceleration        : '
            f'{self.acceleration:.3f} m/s²'
        )

        print(
            f'Yaw Rate            : '
            f'{self.yaw_rate:.3f} rad/s'
        )

        print('------------------------------------------------------------')

        print(
            f'Command Velocity    : '
            f'{self.cmd_velocity:.3f} m/s'
        )

        print(
            f'Command Angular     : '
            f'{self.cmd_angular:.3f} rad/s'
        )

        print('------------------------------------------------------------')

        print(
            f'Odometry X          : '
            f'{self.odom_x:.3f} m'
        )

        print(
            f'Odometry Y          : '
            f'{self.odom_y:.3f} m'
        )

        print(
            f'Odometry Yaw        : '
            f'{self.odom_yaw:.3f} rad'
        )

        print('============================================================')

        print(
            f'Logging to: {self.csv_path}'
        )

        print('============================================================')

    # ==============================================================
    # Shutdown
    # ==============================================================

    def destroy_node(self):

        if hasattr(self, 'csv_file'):

            self.csv_file.flush()
            self.csv_file.close()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = ValidationLogger()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()