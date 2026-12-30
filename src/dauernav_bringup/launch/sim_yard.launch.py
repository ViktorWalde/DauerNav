"""Launches the DauerNav Ackermann vehicle in the Gazebo Harmonic yard world with observability."""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _build_gazebo_action(context):
    world_path = LaunchConfiguration("world").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower() in {"true", "1", "yes"}
    gz_args = (
        f"-r -s --headless-rendering -v 2 {world_path}"
        if headless
        else f"-r -v 2 {world_path}"
    )

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
                )
            ),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    bringup_share = FindPackageShare("dauernav_bringup")
    description_share = FindPackageShare("dauernav_description")

    default_world = PathJoinSubstitution([bringup_share, "worlds", "dauernav_yard.sdf"])
    controllers_yaml = PathJoinSubstitution([bringup_share, "config", "ackermann_controllers.yaml"])
    bridge_yaml = PathJoinSubstitution([bringup_share, "config", "ros_gz_bridge.yaml"])
    rviz_config = PathJoinSubstitution([bringup_share, "config", "rviz_m1.rviz"])
    xacro_file = PathJoinSubstitution([description_share, "urdf", "ackermann_vehicle.urdf.xacro"])

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                xacro_file,
                " controllers_yaml:=",
                controllers_yaml,
            ]
        ),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"use_sim_time": True, "robot_description": robot_description}],
    )

    spawn_vehicle = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name",
            "dauernav_vehicle",
            "-topic",
            "robot_description",
            "-x",
            LaunchConfiguration("spawn_x"),
            "-y",
            LaunchConfiguration("spawn_y"),
            "-z",
            LaunchConfiguration("spawn_z"),
            "-Y",
            LaunchConfiguration("spawn_yaw"),
        ],
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="dauernav_gz_bridge",
        output="screen",
        parameters=[{"config_file": bridge_yaml, "use_sim_time": True}],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    ackermann_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "ackermann_steering_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-ros-args",
            "-r /ackermann_steering_controller/odometry:=/wheel_odom",
            "--controller-ros-args",
            "-r /ackermann_steering_controller/tf_odometry:=/tf",
            "--controller-ros-args",
            "-r /ackermann_steering_controller/reference:=/cmd_vel",
        ],
    )

    spawn_jsb_after_vehicle = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_vehicle,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    spawn_ackermann_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[ackermann_controller_spawner],
        )
    )

    foxglove_bridge = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_foxglove")),
        parameters=[
            {
                "port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
                "address": "0.0.0.0",
                "use_sim_time": True,
                "send_buffer_limit": 10000000,
            }
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("use_foxglove", default_value="true"),
            DeclareLaunchArgument("foxglove_port", default_value="8765"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument("spawn_x", default_value="0.0"),
            DeclareLaunchArgument("spawn_y", default_value="0.0"),
            DeclareLaunchArgument("spawn_z", default_value="0.02"),
            DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
            OpaqueFunction(function=_build_gazebo_action),
            robot_state_publisher,
            gz_bridge,
            spawn_vehicle,
            spawn_jsb_after_vehicle,
            spawn_ackermann_after_jsb,
            foxglove_bridge,
            rviz_node,
        ]
    )
