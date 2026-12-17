#!/usr/bin/env python3
"""Launch two STS gimbal axes on a shared serial bus."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the gimbal trajectory controller and joint state broadcaster."""
    package = FindPackageShare('sts_hardware_interface')
    model = PathJoinSubstitution([package, 'urdf', 'gimbal.urdf.xacro'])
    controllers = PathJoinSubstitution([package, 'config', 'gimbal_controllers.yaml'])

    arguments = [
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyACM0',
            description='Serial device connected to the shared STS bus.'),
        DeclareLaunchArgument(
            'baud_rate', default_value='1000000',
            description='Serial bus rate in baud, matching both motors.'),
        DeclareLaunchArgument(
            'motor_id_1', default_value='2',
            description='Bus ID (1–253) of the outer axis, roll_joint.'),
        DeclareLaunchArgument(
            'motor_id_2', default_value='1',
            description='Bus ID (1–253) of the inner axis, pitch_joint.'),
        DeclareLaunchArgument(
            'use_mock', default_value='true', choices=['true', 'false'],
            description='Simulate both motors when true or use the serial bus when false.'),
    ]

    xacro_command = [FindExecutable(name='xacro'), ' ', model]
    for argument in arguments:
        xacro_command.extend([' ', argument.name, ':=', LaunchConfiguration(argument.name)])
    robot_description = {
        'robot_description': ParameterValue(Command(xacro_command), value_type=str),
    }

    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen', parameters=[robot_description],
    )
    controller_manager = Node(
        package='controller_manager', executable='ros2_control_node',
        output='screen', parameters=[robot_description, controllers],
    )
    joint_state_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', '--param-file', controllers],
    )
    arm_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['arm_controller', '--param-file', controllers],
    )
    return LaunchDescription(arguments + [
        state_publisher, controller_manager, joint_state_spawner, arm_spawner,
    ])
