from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', description='Path of the configuration file'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Show the result and wait for accept/reject'),
        DeclareLaunchArgument('output_file', default_value='',
                              description='Write the result to this YAML file'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='multi_robot_lidar_registration',
            executable='registration_node',
            name='multi_robot_lidar_registration',
            output='screen',
            parameters=[{
                'config_file': LaunchConfiguration('config'),
                'gui': ParameterValue(LaunchConfiguration('gui'), value_type=bool),
                'output_file': LaunchConfiguration('output_file'),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool),
            }],
        ),
    ])
