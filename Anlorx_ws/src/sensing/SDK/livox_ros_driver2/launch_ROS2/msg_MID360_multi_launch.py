# SPDX-License-Identifier: MIT
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('livox_ros_driver2'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument('user_config_path', default_value=os.path.join(config_dir, 'MID360_multi_config.json')),
        DeclareLaunchArgument('lidar_output_config_path', default_value=os.path.join(config_dir, 'MID360_multi_output.json')),
        DeclareLaunchArgument('xfer_format', default_value='0', description='0: PointCloud2; 1: CustomMsg'),
        DeclareLaunchArgument('publish_freq', default_value='10.0'),
        DeclareLaunchArgument('realtime_pointcloud', default_value='false'),
        Node(
            package='livox_ros_driver2',
            executable='livox_ros_driver2_node',
            name='livox_lidar_publisher',
            output='screen',
            parameters=[{
                'xfer_format': ParameterValue(LaunchConfiguration('xfer_format'), value_type=int),
                'multi_topic': 1,
                'data_src': 0,
                'publish_freq': ParameterValue(LaunchConfiguration('publish_freq'), value_type=float),
                'realtime_pointcloud': ParameterValue(
                    LaunchConfiguration('realtime_pointcloud'), value_type=bool),
                'output_data_type': 0,
                'frame_id': 'livox_frame',
                'user_config_path': LaunchConfiguration('user_config_path'),
                'lidar_output_config_path': LaunchConfiguration('lidar_output_config_path'),
            }],
        ),
    ])
