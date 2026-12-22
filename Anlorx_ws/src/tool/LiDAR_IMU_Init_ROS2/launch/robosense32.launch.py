import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('lidar_imu_init')
    config = LaunchConfiguration('config')
    imu_topic = LaunchConfiguration('imu_topic')
    lidar_topic = LaunchConfiguration('lidar_topic')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'robosense32.yaml')),
        DeclareLaunchArgument('imu_topic', default_value='/sensing/imu/imu_raw'),
        DeclareLaunchArgument('lidar_topic', default_value='/sensing/lidar/top/points_raw'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='lidar_imu_init', executable='li_init', name='laser_mapping', output='screen',
             parameters=[config, {'common.imu_topic': imu_topic, 'common.lid_topic': lidar_topic,
                                  'point_filter_num': 3, 'max_iteration': 5, 'cube_side_length': 2000.0}]),
        Node(package='rviz2', executable='rviz2', name='rviz', output='screen',
             arguments=['-d', os.path.join(share, 'rviz_cfg', 'airy.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
