from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    package_name = "robot_bringup"

    pkg_bringup = get_package_share_directory(package_name)

    # =========================================================
    # Map
    # =========================================================

    map_file = LaunchConfiguration("map")

    default_map = os.path.join(
        pkg_bringup,
        "maps",
        "map.yaml"
    )

    # =========================================================
    # Nav2 Parameters
    # =========================================================

    params_file = os.path.join(
        pkg_bringup,
        "config",
        "nav2_params.yaml"
    )

    # =========================================================
    # Launch
    # =========================================================

    return LaunchDescription([

        DeclareLaunchArgument(
            "map",
            default_value=default_map,
            description="Full path to map yaml file"
        ),

        # -----------------------------------------------------
        # Map Server
        # -----------------------------------------------------

        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[
                {
                    "yaml_filename": map_file,
                    "use_sim_time": True
                }
            ]
        ),

        # -----------------------------------------------------
        # AMCL
        # -----------------------------------------------------

        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            output="screen",
            parameters=[
                params_file,
                {
                    "use_sim_time": True
                }
            ]
        ),

        # -----------------------------------------------------
        # Localization Lifecycle Manager
        # -----------------------------------------------------

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[
                {
                    "use_sim_time": True,
                    "autostart": True,
                    "node_names": [
                        "map_server",
                        "amcl"
                    ]
                }
            ]
        ),

        # -----------------------------------------------------
        # BT Navigator
        # -----------------------------------------------------

        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[
                params_file
            ]
        ),

        # -----------------------------------------------------
        # Controller Server
        # -----------------------------------------------------

        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[
                params_file
            ],
            remappings=[
                ("/cmd_vel", "/cmd_vel_raw")
            ],
        ),

        # -----------------------------------------------------
        # Planner Server
        # -----------------------------------------------------

        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[
                params_file
            ]
        ),

        # -----------------------------------------------------
        # Behavior Server
        # -----------------------------------------------------

        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[
                params_file
            ]
        ),

        # -----------------------------------------------------
        # Navigation Lifecycle Manager
        # -----------------------------------------------------

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[
                {
                    "use_sim_time": True,
                    "autostart": True,
                    "node_names": [
                        "controller_server",
                        "planner_server",
                        "behavior_server",
                        "bt_navigator"
                    ]
                }
            ]
        ),
    ])
