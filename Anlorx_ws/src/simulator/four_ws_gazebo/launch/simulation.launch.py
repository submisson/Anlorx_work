from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.actions import EmitEvent, RegisterEventHandler
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from four_ws_gazebo.model import configure


def share(package):
    return Path(get_package_share_directory(package))


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    sim = share('four_ws_gazebo')
    path = arg('pattern_csv')
    sync_initialpose_to_gazebo = arg('sync_initialpose_to_gazebo').lower() in ('true', '1', 'yes')
    if path:
        path = Path(path).expanduser().resolve(strict=True)
    world = Path(arg('world')).expanduser().resolve(strict=True)
    description = configure(sim/'urdf/four_ws.urdf', share('four_ws_sensor_kit_description')/'config',
                            share('four_ws_vehicle_description'), share('four_ws_sensor_kit_launch')/'config',
                            int(arg('points_per_frame')), path,
                            sync_initialpose_to_gazebo=sync_initialpose_to_gazebo)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share('gazebo_ros')/'launch/gazebo.launch.py')),
        launch_arguments={'world': str(world), 'gui': arg('gui'), 'verbose': 'true',
                          'params_file': str(sim/'config/gazebo.yaml')}.items())
    state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': ParameterValue(description, value_type=str),
                              'use_sim_time': True, 'publish_frequency': 50.0}])
    spawn = Node(executable=sys.executable, output='screen',
                 parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
                 arguments=['-m', 'four_ws_gazebo.spawn_four_ws', arg('x'), arg('y'),
                            arg('z'), arg('yaw')])
    def spawn_exit(event, _context):
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason=f'Gazebo spawn failed (exit {event.returncode})'))]
        return []
    return [gazebo, state, RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=spawn_exit)), spawn]


def generate_launch_description():
    defaults = dict(world=str(share('four_ws_gazebo')/'worlds/yard.world'), gui='true',
                    points_per_frame='2400', pattern_csv='', x='0', y='0', z='0.205', yaw='0',
                    sync_initialpose_to_gazebo='false')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
                             + [OpaqueFunction(function=start)])
