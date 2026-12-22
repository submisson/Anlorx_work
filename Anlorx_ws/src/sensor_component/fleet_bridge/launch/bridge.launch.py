from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os

def generate_launch_description():
    default = os.path.join(get_package_share_directory("fleet_bridge"), "config", "vehicle.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default, description="本车参数文件的绝对路径"),
        Node(package="fleet_bridge", executable="fleet_bridge_node", name="fleet_bridge",
             output="screen", parameters=[LaunchConfiguration("config")]),
    ])
