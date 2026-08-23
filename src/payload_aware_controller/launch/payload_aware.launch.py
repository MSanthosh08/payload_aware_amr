from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    # =========================================================
    # Payload mass
    # =========================================================

    payload_mass = LaunchConfiguration('payload_mass')

    payload_mass_arg = DeclareLaunchArgument(
        'payload_mass',
        default_value='5.0',
        description='Payload mass in kilograms'
    )

    # =========================================================
    # Robot description package
    # =========================================================

    robot_description_dir = get_package_share_directory(
        'robot_description'
    )
    robot_bringup_dir = get_package_share_directory(
        'robot_bringup'
    )

    # =========================================================
    # Start Gazebo + Robot + RViz + Bridges
    #
    # Pass payload_mass to spawn.launch.py
    # =========================================================

    spawn_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                robot_bringup_dir,
                'launch',
                'simulation.launch.py'
            )
        ),
        launch_arguments={
            'payload_mass': payload_mass
        }.items()
    )

    # =========================================================
    # Payload sensor
    # =========================================================

    payload_sensor = Node(
        package='payload_aware_controller',
        executable='payload_sensor',
        name='payload_sensor',
        output='screen'
    )

    # =========================================================
    # State estimator
    # =========================================================

    state_estimator = Node(
        package='payload_aware_controller',
        executable='state_estimator',
        name='state_estimator',
        output='screen',
        remappings=[
            ('/odom', '/diff_drive_controller/odom'),
        ],
    )

    # =========================================================
    # Adaptive controller
    # =========================================================

    adaptive_controller = Node(
        package='payload_aware_controller',
        executable='adaptive_controller',
        name='adaptive_controller',
        output='screen'
    )
    # =========================================================
    # cmd_vel adapter
    # =========================================================

    cmd_vel_adapter = Node(
        package="payload_aware_controller",
        executable="cmd_vel_adapter",
        name="cmd_vel_adapter",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    # =========================================================
    # Validation logger
    # =========================================================

    validation_logger = Node(
        package='payload_aware_controller',
        executable='validation_logger',
        name='validation_logger',
        output='screen'
    )

    # =========================================================
    # Launch everything
    # =========================================================

    return LaunchDescription([

        # Launch argument
        payload_mass_arg,

        # Gazebo + robot + RViz + bridge
        spawn_launch,

        # Payload measurement
        payload_sensor,

        # Motion estimation
        state_estimator,

        # Adaptive control
        adaptive_controller,

        #cmd_vel_adapter
        cmd_vel_adapter,

        # Experiment logger
        #validation_logger,
    ])