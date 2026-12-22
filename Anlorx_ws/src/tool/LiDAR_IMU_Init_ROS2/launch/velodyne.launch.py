import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    package_dir = get_package_share_directory(
        'lidar_imu_init'
    )

    config_file = os.path.join(
        package_dir, 'config', 'velodyne.yaml'
    )

    rviz_enable = LaunchConfiguration('rviz')

    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Enable RViz2'
    )

    mapping_node = Node(
        package='lidar_imu_init',
        executable='li_init',
        name='laser_mapping',
        output='screen',
        parameters=[
            {
                'point_filter_num': 3,
                'max_iteration': 5,
                'cube_side_length': 1000.0
            },
            config_file
        ]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(rviz_enable)
    )

    return LaunchDescription([
        rviz_arg,
        mapping_node,
        rviz_node
    ])
