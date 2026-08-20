#!/usr/bin/env python3

import csv
import os
from datetime import datetime

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from data_interface.msg import PayloadState
from data_interface.msg import MotionState


class ValidationLogger(Node):

    def __init__(self):

        super().__init__('validation_logger')

        # ----------------------------------------------------------
        # Latest sensor values
        # ----------------------------------------------------------

        self.payload_force = 0.0
        self.payload_mass = 0.0
        self.total_mass = 0.0
        self.payload_valid = False

        self.velocity = 0.0
        self.acceleration = 0.0
        self.yaw_rate = 0.0

        self.cmd_velocity = 0.0
        self.cmd_angular = 0.0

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
            'cmd_velocity',
            'cmd_angular'
        ])

        self.csv_file.flush()

        # ----------------------------------------------------------
        # Subscribers
        # ----------------------------------------------------------

        self.payload_sub = self.create_subscription(
            PayloadState,
            '/payload_state',
            self.payload_callback,
            10
        )

        self.motion_sub = self.create_subscription(
            MotionState,
            '/motion_state',
            self.motion_callback,
            10
        )

        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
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

        self.get_logger().info(
            '========================================'
        )

        self.get_logger().info(
            'Payload Validation Logger Started'
        )

        self.get_logger().info(
            f'CSV file: {self.csv_path}'
        )

        self.get_logger().info(
            '========================================'
        )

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

    def cmd_callback(self, msg):

        self.cmd_velocity = msg.linear.x
        self.cmd_angular = msg.angular.z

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
            f'{self.cmd_velocity:.6f}',
            f'{self.cmd_angular:.6f}'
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
