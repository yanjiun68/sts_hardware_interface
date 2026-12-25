#!/usr/bin/env python3
"""Launch the gimbal hardware stack and the live two-axis knob UI."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start the gimbal launch and its manual slider UI together."""
    package_share = FindPackageShare("sts_hardware_interface")
    gimbal_launch_path = PathJoinSubstitution(
        [package_share, "launch", "gimbal.launch.py"]
    )

    arguments = [
        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/ttyACM0",
            description="Serial device connected to the shared STS servo bus.",
        ),
        DeclareLaunchArgument(
            "baud_rate",
            default_value="1000000",
            description="Serial bus rate in baud for both servos.",
        ),
        DeclareLaunchArgument(
            "motor_id_1",
            default_value="2",
            description="Bus ID from 1 to 253 for the outer roll axis.",
        ),
        DeclareLaunchArgument(
            "motor_id_2",
            default_value="1",
            description="Bus ID from 1 to 253 for the inner pitch axis.",
        ),
        DeclareLaunchArgument(
            "use_mock",
            default_value="true",
            choices=["true", "false"],
            description="Simulate the servos when true or connect to hardware when false.",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="false",
            choices=["true", "false"],
            description="Open RViz to visualize the gimbal when true.",
        ),
        DeclareLaunchArgument(
            "controller_topic",
            default_value="/arm_controller/joint_trajectory",
            description="JointTrajectory topic used by the live knob UI.",
        ),
        DeclareLaunchArgument(
            "joint_states_topic",
            default_value="/joint_states",
            description="JointState topic used for feedback and hold position.",
        ),
        DeclareLaunchArgument(
            "publish_rate",
            default_value="20.0",
            description="Knob target publication rate in Hz, from 1 to 100.",
        ),
    ]

    gimbal = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gimbal_launch_path),
        launch_arguments={
            "serial_port": LaunchConfiguration("serial_port"),
            "baud_rate": LaunchConfiguration("baud_rate"),
            "motor_id_1": LaunchConfiguration("motor_id_1"),
            "motor_id_2": LaunchConfiguration("motor_id_2"),
            "use_mock": LaunchConfiguration("use_mock"),
            "use_rviz": LaunchConfiguration("use_rviz"),
        }.items(),
    )

    knob_ui = Node(
        package="sts_hardware_interface",
        executable="gimbal_knob",
        name="gimbal_knob_ui",
        output="screen",
        arguments=[
            "--controller-topic",
            LaunchConfiguration("controller_topic"),
            "--joint-states-topic",
            LaunchConfiguration("joint_states_topic"),
            "--publish-rate",
            LaunchConfiguration("publish_rate"),
        ],
    )

    return LaunchDescription(arguments + [gimbal, knob_ui])
