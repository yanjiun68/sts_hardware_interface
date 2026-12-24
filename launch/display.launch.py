"""Display the STS gimbal model in RViz with optional joint sliders."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Publish the gimbal description and joint transforms for visualization."""
    share = Path(get_package_share_directory('sts_hardware_interface'))
    model = share / 'urdf' / 'gimbal.urdf.xacro'
    default_rviz_config = share / 'config' / 'gimbal.rviz'

    # Display options
    arguments = [
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Show joint sliders when true or publish neutral joint positions.'),
        DeclareLaunchArgument(
            'rviz', default_value='true', choices=['true', 'false'],
            description='Open RViz when true or run the publishers alone.'),
        DeclareLaunchArgument(
            'rviz_config', default_value=str(default_rviz_config),
            description='Path to the RViz display configuration.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', choices=['true', 'false'],
            description='Use the ROS clock topic when true or wall time when false.'),
    ]
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    clock_parameters = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
    }
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' "', str(model), '"']),
        value_type=str,
    )
    description_remappings = [('robot_description', '/gimbal_description')]

    return LaunchDescription(arguments + [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            output='screen',
            parameters=[clock_parameters, {'robot_description': robot_description}],
            remappings=description_remappings,
        ),
        Node(
            package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
            output='screen', parameters=[clock_parameters], condition=IfCondition(gui),
            remappings=description_remappings,
        ),
        Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            output='screen', parameters=[clock_parameters], condition=UnlessCondition(gui),
            remappings=description_remappings,
        ),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', rviz_config], parameters=[clock_parameters],
            condition=IfCondition(rviz),
        ),
    ])
