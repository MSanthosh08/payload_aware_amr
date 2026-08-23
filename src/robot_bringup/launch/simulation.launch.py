import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node


def generate_launch_description():

    package_name = "robot_description"

    pkg_robot_description = get_package_share_directory(package_name)

    # =========================================================
    # Launch Arguments
    # =========================================================

    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="True",
        description="Launch RViz"
    )

    sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation time"
    )

    world_arg = DeclareLaunchArgument(
        "world",
        default_value="world.sdf",
        description="Gazebo world file"
    )

    model_arg = DeclareLaunchArgument(
        "model",
        default_value="robot.xacro",
        description="Robot Xacro file"
    )

    payload_mass_arg = DeclareLaunchArgument(
        "payload_mass",
        default_value="5.0",
        description="Payload mass in kilograms"
    )

    # =========================================================
    # Launch Configurations
    # =========================================================

    world = LaunchConfiguration("world")
    model = LaunchConfiguration("model")
    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz_enabled = LaunchConfiguration("rviz")
    payload_mass = LaunchConfiguration("payload_mass")

    # =========================================================
    # Robot Xacro
    # =========================================================

    xacro_file = PathJoinSubstitution([
        pkg_robot_description,
        "urdf",
        model
    ])

    # =========================================================
    # Gazebo Sim
    # =========================================================

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_args": [
                PathJoinSubstitution([
                pkg_robot_description,
                "worlds",
                world
            ])]
        }.items()
    )

    # =========================================================
    # Robot State Publisher
    # =========================================================

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",

        parameters=[
            {
                "robot_description": Command([
                    "xacro ",
                    xacro_file,
                    " payload_mass:=",
                    payload_mass
                ]),

                "use_sim_time": use_sim_time
            }
        ]
    )

    # =========================================================
    # Spawn Robot in Gazebo
    # =========================================================

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",

        arguments=[
            "-name",
            "robot",

            "-topic",
            "robot_description",

            "-x",
            "0.0",

            "-y",
            "0.0",

            "-z",
            "0.2",

            "-Y",
            "0.0"
        ]
    )

    # =========================================================
    # Joint State Broadcaster
    # =========================================================

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager"
        ],
        output="screen"
    )

    # =========================================================
    # Differential Drive Controller
    # =========================================================

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager",
            "/controller_manager"
        ],
        output="screen"
    )

    # =========================================================
    # Gazebo ↔ ROS 2 Bridge
    # =========================================================

    bridge_config = os.path.join(
        pkg_robot_description,
        "config",
        "gz_bridge.yaml"
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",

        arguments=[
            "--ros-args",
            "-p",
            f"config_file:={bridge_config}"
        ],

        output="screen"
    )

    # =========================================================
    # RViz
    # =========================================================

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",

        arguments=[
            "-d",
            os.path.join(
                pkg_robot_description,
                "config",
                "display.rviz"
            )
        ],

        condition=IfCondition(rviz_enabled),

        parameters=[
            {
                "use_sim_time": use_sim_time
            }
        ]
    )

    # =========================================================
    # Launch Description
    # =========================================================

    return LaunchDescription([

        # Arguments
        rviz_arg,
        sim_time_arg,
        world_arg,
        model_arg,
        payload_mass_arg,

        # Gazebo
        gazebo,

        # Robot
        robot_state_publisher,
        spawn_robot,

        # Controllers
        joint_state_broadcaster_spawner,
        diff_drive_controller_spawner,

        # ROS-Gazebo bridge
        gz_bridge,

        # RViz
        rviz,
    ])