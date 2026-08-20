import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction

def generate_launch_description():

    package_name = "obstacle_avoidance"
    pkg_robot_description = get_package_share_directory(package_name)

    # Launch Arguments
    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Launch RViz"
    )

    sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use Simulation Time"
    )

    world_arg = DeclareLaunchArgument(
        "world",
        default_value="world.sdf",
        description="Gazebo World"
    )

    model_arg = DeclareLaunchArgument(
        "model",
        default_value="robot.xacro",
        description="Robot Xacro File"
    )

    # Xacro File Path
    xacro_file = PathJoinSubstitution([
        pkg_robot_description,
        "urdf",
        LaunchConfiguration("model")
    ])

    # Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_args": PathJoinSubstitution([
                pkg_robot_description,
                "worlds",
                LaunchConfiguration("world")
            ])
        }.items()
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": Command([
                    "xacro ",
                    xacro_file
                ]),
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    # Spawn Robot in Gazebo
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", "robot",
            "-topic", "robot_description",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.2",
            "-Y", "1.5708"
        ]
    )

    # Gazebo Bridge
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

    # RViz
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d",
            os.path.join(
                pkg_robot_description,
                "rviz",
                "rviz.rviz"
            )
        ],
        condition=IfCondition(
            LaunchConfiguration("rviz")
        ),
        parameters=[
            {
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    return LaunchDescription([
        rviz_arg,
        sim_time_arg,
        world_arg,
        model_arg,

        gazebo,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,
        rviz,
    ])